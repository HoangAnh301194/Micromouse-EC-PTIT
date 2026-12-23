#if defined(MODE_MENU_ONLY)
#include "front_align.h"
#if defined(USE_MPROF_CONTROLLER)
#include "front_align_motion_core.h"
#endif
#include "double_wall.h"
#include "drive_base.h"
#include "turn_arc.h"
#include "diag_straight.h"
#include "encoder_onebox.h"
#include "mode_test_resources.h"
#include "flash_storage.h"
#include "control.h"
#include "ir_sensor.h"
#include "motor.h"
#include "encoder.h"
#include "board.h"
#include "system_timer.h"
#include "bt_debug.h"
#include "stm32f4xx.h"
#include <math.h>
#include <string.h>

#define FA_ARM_DELAY_MS     3000U
#define FA_ARM_RETRY_MS     500U
#define FA_ARM_STABLE_MS    20U
#define FA_SETTLE_TIMEOUT_TICKS 6000U

static FA_Config cfg;
static uint8_t cfg_init;
static MPU6050_Handle_t *fa_mpu = 0;
static DriveWheel_Pair fa_wheels;
static FA_Core pid;
static Flash_FACenter center;
static volatile uint8_t phase, key_latch, result_pending, center_valid;
static const char *reason;
static uint32_t result_ms;
static uint8_t result_aligned;
static int32_t result_ed,result_ey;
static uint32_t started, lease, ticks, last_log, last_scan, last_cal, stage_started, arm_good_since;
static uint16_t samples[2][FA_CAL_SAMPLES], n, stall_l, stall_r, missing, debounce_l, debounce_r;
static uint8_t wall_l90, wall_r90, arm_good_mask, arm_wait_reported, countdown_last;
static int32_t start_l, start_r, last_l, last_r;
static IR_WallSnapshot ir;
#if defined(USE_MPROF_CONTROLLER)
static uint16_t fa_open_l90, fa_open_r90;
static float fa_start_yaw;
#endif

static uint32_t lock(void) { uint32_t x = __get_PRIMASK(); __disable_irq(); return x; }
static void unlock(uint32_t x) { if (!x) __enable_irq(); }

static void ensure_cfg(void) {
    if (!cfg_init) {
        cfg = FA_Default;
        cfg_init = 1U;
    }
}

const FA_Config *FA_GetConfig(void) {
    ensure_cfg();
    return &cfg;
}

void FA_ReadMotionConfig(FA_Config *out) {
    if (!out) return;
    uint32_t x=lock();
    ensure_cfg();
    *out=FA_ConfigValid(&cfg)?cfg:FA_Default;
    out->hold=0U;
    unlock(x);
}

uint8_t FA_Busy(void) { return phase != 0U; }

static uint8_t selected(const ModeMenu *m) {
    return m && m->page == MODE_MENU_PAGE_FA &&
           (m->active_encoder_option == MODE_MENU_FA_CAL_RUN ||
            m->active_encoder_option == MODE_MENU_FA_SAVED);
}

void FA_ResetSession(void) {
    if (phase) return;
    center_valid = 0U;
    memset(&center, 0, sizeof(center));
}

static uint8_t load_flash_center(Flash_FACenter *out) {
    return Flash_LoadFrontCenter(out) == FLASH_OK;
}

void FA_Live(void) {
    IR_WallSnapshot v = {0};
    Flash_FACenter disp = center;
    uint8_t has_ref = center_valid;
    if (!has_ref && !phase) {
        has_ref = load_flash_center(&disp);
    }
    IR_WallStatus st = Control_GetWallIRSnapshot(&v);
    BT_Printf("FA_IR,valid=%u,L0=%u,L45=%u,L90=%u,R0=%u,R45=%u,R90=%u,l90_raw=%u,r90_raw=%u,ref_l90=%u,ref_r90=%u,on_l=%u,on_r=%u,scan=%lu\r\n",
              (unsigned)(st == IR_WALL_VALID),
              v.ema10_adc[IR_WALL_L0], v.ema10_adc[IR_WALL_L45], v.ema10_adc[IR_WALL_L90],
              v.ema10_adc[IR_WALL_R0], v.ema10_adc[IR_WALL_R45], v.ema10_adc[IR_WALL_R90],
              v.raw_adc[IR_WALL_L90], v.raw_adc[IR_WALL_R90],
              has_ref ? disp.l90 : 0U, has_ref ? disp.r90 : 0U,
              has_ref ? disp.wall_on_l90 : 0U, has_ref ? disp.wall_on_r90 : 0U,
              (unsigned long)v.scan_count);
}

void FA_Report(void) {
    Flash_FACenter disp = center;
    uint8_t saved = center_valid;
    ensure_cfg();
    if (!saved && !phase) {
        saved = load_flash_center(&disp);
    }
    BT_Printf("FA,VALUES,kp_d100=%lu,ki_d100=%lu,kd_d100=%lu,kp_y100=%lu,kd_y100=%lu,kg100=%lu,max_pps=%u,max_pwm=%u,hold=%u,saved=%u,l90_ref=%u,r90_ref=%u,on_l=%u,on_r=%u,busy=%u\r\n",
              (unsigned long)(cfg.kp_dist * 100.0f), (unsigned long)(cfg.ki_dist * 100.0f),
              (unsigned long)(cfg.kd_dist * 100.0f), (unsigned long)(cfg.kp_yaw * 100.0f),
              (unsigned long)(cfg.kd_yaw * 100.0f), (unsigned long)(cfg.kg * 100.0f),
              (unsigned)cfg.max_pps, (unsigned)cfg.max_pwm, (unsigned)cfg.hold,
              (unsigned)saved, saved ? disp.l90 : 0U, saved ? disp.r90 : 0U,
              saved ? disp.wall_on_l90 : 0U, saved ? disp.wall_on_r90 : 0U,
              (unsigned)phase);
}

static void stop(const char *why, uint8_t brake) {
    reason = why;
    result_ms=(uint32_t)(millis()-started);
    result_aligned=pid.aligned;
    result_ed=(int32_t)(pid.err_dist*10000.0f);
    result_ey=(int32_t)(pid.err_yaw*10000.0f);
    FA_Reset(&pid);
    DriveBase_ResetWheels(&fa_wheels);
    if (brake) {
        Motor_Brake();
        phase = 3U;
        ticks = 0U;
    } else {
        Motor_LockOutputs();
        phase = 0U;
        result_pending = 1U;
    }
}

void FA_Abort(void) {
    uint32_t x = lock();
    if (phase) stop("STOP", 0U);
    unlock(x);
}

void FA_Ping(void) {
    uint32_t x = lock();
    lease = millis();
    unlock(x);
}

uint8_t FA_SuppressKey(void) {
    if (!key_latch) return 0U;
    if (!Board_ButtonPressed()) key_latch = 0U;
    return 1U;
}

static uint8_t fresh(void) { return Control_GetWallIRSnapshot(&ir) == IR_WALL_VALID; }

static uint8_t front_wall_mask(const IR_WallSnapshot *v, const Flash_FACenter *c) {
    return DriveWall_Mask(v->ema10_adc[IR_WALL_L90], v->ema10_adc[IR_WALL_R90],
                          c->wall_on_l90, c->wall_on_r90);
}

static const char *hard_guard(uint32_t now) {
    if (Board_ButtonPressed()) return "KEY";
    if (Board_GetClockFault()) return "CLOCK_FAULT";
    if (!Control_IsRunning()) return "CONTROL_STOPPED";
    if (EncoderOneBox_IsRunning()) return "ENCODER_BUSY";
    if (!Motor_OutputsLocked()) return "MOTOR_NOT_LOCKED";
    if ((uint32_t)(now - lease) >= ONEBOX_LEASE_TICKS) return "HOST_LOST";
    if (!center_valid) return "CAL_INVALID";
    if (!FA_ConfigValid(&cfg)) return "CONFIG";
    return 0;
}

static void guard_report(const char *why, IR_WallStatus st, const IR_WallSnapshot *v, uint8_t mask) {
    BT_Printf("FA,GUARD,reason=%s,ir_status=%u,age_us=%lu,L90=%u,R90=%u,on_l=%u,on_r=%u,off_l=%u,off_r=%u,mask=%u\r\n",
              why, (unsigned)st, (unsigned long)v->age_us,
              v->ema10_adc[IR_WALL_L90], v->ema10_adc[IR_WALL_R90],
              center.wall_on_l90, center.wall_on_r90,
              center.wall_off_l90, center.wall_off_r90, (unsigned)mask);
}

static uint16_t fa_wall_on(uint16_t p10) {
    uint32_t on = p10 / 6U;
    if (on < 110U) on = 110U;
    if (on > 220U) on = 220U;
    if (on > (uint32_t)p10 * 2U / 3U) on = (uint32_t)p10 * 2U / 3U;
    return (uint16_t)on;
}

static uint16_t fa_wall_off(uint16_t on) {
    uint32_t off = on / 2U;
    if (off < 45U) off = 45U;
    if (off >= on) off = (on > 1U) ? (uint32_t)(on - 1U) : 0U;
    return (uint16_t)off;
}

static uint8_t arm_run(uint32_t now) {
    IR_WallSnapshot v = {0};
    uint32_t x = lock();
    if (phase != 4U) { unlock(x); return 0U; }
    const char *why = hard_guard(now);
    IR_WallStatus st = Control_GetWallIRSnapshot(&v);
    uint8_t mask = (st == IR_WALL_VALID) ? front_wall_mask(&v, &center) : 0U;
    if (why) {
        stop(why, 0U);
        unlock(x);
        guard_report(why, st, &v, mask);
        return 0U;
    }
    if (mask != arm_good_mask) { arm_good_mask = mask; arm_good_since = now; }
    if (!mask || (uint32_t)(now - arm_good_since) < FA_ARM_STABLE_MS) {
        if ((uint32_t)(now - stage_started) >= (FA_ARM_DELAY_MS + FA_ARM_RETRY_MS)) {
            why = (st != IR_WALL_VALID) ? "START_IR_NOT_READY" : !mask ? "START_NO_FRONT_WALL" : "START_IR_UNSTABLE";
            stop(why, 0U);
            unlock(x);
            guard_report(why, st, &v, mask);
            return 0U;
        }
        uint8_t report = !arm_wait_reported;
        arm_wait_reported = 1U;
        unlock(x);
        if (report) BT_SendString("FA,GUARD_WAIT,ms=500,action=WAIT_CLEAR_HANDS\r\n");
        return 0U;
    }
#if defined(USE_MPROF_CONTROLLER)
    if (!cfg.hold) {
        float gz=0.0f;
        if (!DriveBase_ReadIMU(fa_mpu,&fa_start_yaw,&gz) ||
            !FA_MotionFrontVisible(v.ema10_adc[IR_WALL_L90],v.ema10_adc[IR_WALL_R90],
                                  center.l90,center.r90,fa_open_l90,fa_open_r90,
                                  center.wall_off_l90,center.wall_off_r90)) {
            stop("START_FA_INVALID",0U); unlock(x); return 0U;
        }
    }
#endif
    ir = v;
    if (!Motor_OneBoxUnlockOutputs()) { stop("MOTOR", 0U); unlock(x); return 0U; }
    FA_Reset(&pid);
    DriveBase_ResetWheels(&fa_wheels);
    start_l = last_l = Encoder_GetLeftCount();
    start_r = last_r = Encoder_GetRightCount();
    stall_l = stall_r = missing = debounce_l = debounce_r = 0U;
    wall_l90 = (v.ema10_adc[IR_WALL_L90] >= center.wall_on_l90) ? 1U : 0U;
    wall_r90 = (v.ema10_adc[IR_WALL_R90] >= center.wall_on_r90) ? 1U : 0U;
    ticks = 0U;
    started = last_log = now;
    phase = 2U;
    unlock(x);
    BT_Printf("FA,START,hold=%u,l90_ref=%u,r90_ref=%u,kp_d=%ld,ki_d=%ld,kd_d=%ld,kp_y=%ld,kd_y=%ld,kg=%ld,max_pps=%u,max_pwm=%u\r\n",
              (unsigned)cfg.hold, center.l90, center.r90,
              (long)(cfg.kp_dist * 100.0f), (long)(cfg.ki_dist * 100.0f), (long)(cfg.kd_dist * 100.0f),
              (long)(cfg.kp_yaw * 100.0f), (long)(cfg.kd_yaw * 100.0f), (long)(cfg.kg * 100.0f),
              (unsigned)cfg.max_pps, (unsigned)cfg.max_pwm);
    return 1U;
}

void FA_Start(const ModeMenu *m, uint8_t resources, uint32_t now) {
    ensure_cfg();
    if (!selected(m) || phase || result_pending || EncoderOneBox_IsRunning() || DW_Busy() || TA_Busy() || DIAG_Busy() ||
        !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() ||
        !Control_IsRunning() ||
        resources != (TEST_RES_IR | TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR) ||
        !FA_ConfigValid(&cfg)) {
        BT_SendString("FA,REJECT,reason=NOT_IDLE_OR_CONFIG\r\n");
        return;
    }
#if defined(USE_MPROF_CONTROLLER)
    if (!cfg.hold) {
        IR_Simple_Calib_t cal={0};
        if (Flash_LoadIRCalibChecked(&cal)!=FLASH_OK || !cal.has_open_calib) {
            BT_SendString("FA,REJECT,reason=NEED_IR_OPEN_CALIB\r\n");
            return;
        }
        fa_open_l90=cal.open_l90;fa_open_r90=cal.open_r90;
    }
#endif
    if (m->active_encoder_option == MODE_MENU_FA_SAVED) {
        Flash_FACenter loaded = {0};
        if (!load_flash_center(&loaded)) {
            BT_SendString("FA,REJECT,reason=NO_FLASH_CALIB\r\n");
            return;
        }
        uint32_t x = lock();
        center = loaded;
        center_valid = 1U;
        started = stage_started = lease = now;
        countdown_last = 0U;
        arm_good_mask = 0U;
        arm_good_since = now;
        arm_wait_reported = 0U;
        start_l = last_l = Encoder_GetLeftCount();
        start_r = last_r = Encoder_GetRightCount();
        phase = 4U;
        unlock(x);
        BT_Printf("FA,LOAD_FLASH,l90=%u,r90=%u,on_l=%u,off_l=%u,on_r=%u,off_r=%u,delay_ms=%lu\r\n",
                  loaded.l90, loaded.r90, loaded.wall_on_l90, loaded.wall_off_l90,
                  loaded.wall_on_r90, loaded.wall_off_r90, (unsigned long)FA_ARM_DELAY_MS);
        return;
    }

    uint32_t x = lock();
    FA_ResetSession();
    n = 0U;
    last_scan = 0U;
    last_cal = now;
    started = stage_started = lease = now;
    start_l = last_l = Encoder_GetLeftCount();
    start_r = last_r = Encoder_GetRightCount();
    phase = 1U;
    unlock(x);
    BT_SendString("FA,CAL_START,samples=150,channels=L90_R90,save=FLASH,action=PLACE_AT_CELL_CENTER_KEEP_STILL\r\n");
}

void FA_Tick(void) {
    if (!phase) return;
    if (Board_ButtonPressed()) { key_latch = 1U; stop("KEY", 0U); return; }
    if (phase == 1U || phase == 4U) {
        if (Board_GetClockFault() || !Motor_OutputsLocked()) { stop("MOTOR", 0U); return; }
        if ((uint32_t)(millis() - lease) >= ONEBOX_LEASE_TICKS) { stop("HOST_LOST", 0U); return; }
        return;
    }
    if (phase == 3U) {
        if (++ticks >= 100U) {
            Motor_LockOutputs();
            phase = 0U;
            result_pending = 1U;
        }
        return;
    }
    if (Board_GetClockFault() || Motor_OutputsLocked()) { stop("MOTOR", 0U); return; }
    if ((uint32_t)(millis() - lease) >= ONEBOX_LEASE_TICKS) { stop("HOST_LOST", 0U); return; }
    ++ticks;
    if (!cfg.hold && ticks >= FA_SETTLE_TIMEOUT_TICKS) { stop("TIMEOUT", 1U); return; }

    int32_t l = Encoder_GetLeftCount(), r = Encoder_GetRightCount();
    stall_l = (fabsf(pid.left_ref) >= 120.0f && l == last_l) ? (stall_l + 1U) : 0U;
    stall_r = (fabsf(pid.right_ref) >= 120.0f && r == last_r) ? (stall_r + 1U) : 0U;
    last_l = l;
    last_r = r;
    if (stall_l >= ONEBOX_STALL_TICKS || stall_r >= ONEBOX_STALL_TICKS) { stop("STALL", 0U); return; }
    if (!fresh()) { stop("IR_STALE", 0U); return; }

#if defined(USE_MPROF_CONTROLLER)
    /* Finite test executes MazeRun's motion; Hold remains an explicit
       interactive tuning mode with wall reacquisition and no deadline. */
    if (!cfg.hold) {
        float yaw=0.0f,gz=0.0f;
        if (!DriveBase_ReadIMU(fa_mpu,&yaw,&gz)) { stop("IMU_INVALID",0U); return; }
        FA_MotionResult res=FA_MotionStep(&pid,&cfg,ticks,
             ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],
             center.l90,center.r90,fa_open_l90,fa_open_r90,
             center.wall_off_l90,center.wall_off_r90,gz,
             l-start_l,r-start_r,DriveHeading_WrapDeg(fa_start_yaw-yaw));
        if(res==FA_MOTION_SETTLED){stop("DONE",1U);return;}
        if(res!=FA_MOTION_ACTIVE){
            stop(res==FA_MOTION_WALL_LOST?"WALL_LOST":
                 res==FA_MOTION_TIMEOUT?"TIMEOUT":
                 res==FA_MOTION_RANGE?"RANGE":"IR_INVALID",0U);return;
        }
        DriveBase_StepFrontAlign(&fa_wheels,pid.left_ref,pid.right_ref,(float)cfg.max_pwm);
        return;
    }
#endif
    if (ticks == 1U || (ticks % 2U) == 0U) {
        wall_l90 = DriveWall_PresenceStep(wall_l90, ir.ema10_adc[IR_WALL_L90],
                                          center.wall_on_l90, center.wall_off_l90,
                                          &debounce_l, DRIVE_WALL_DEBOUNCE_DEFAULT);
        wall_r90 = DriveWall_PresenceStep(wall_r90, ir.ema10_adc[IR_WALL_R90],
                                          center.wall_on_r90, center.wall_off_r90,
                                          &debounce_r, DRIVE_WALL_DEBOUNCE_DEFAULT);
        if (!wall_l90 && !wall_r90) {
            if (++missing >= 25U) FA_Reset(&pid);
            if (missing >= FA_LOSS_TICKS) { stop("WALL_LOST", 1U); return; }
        } else {
            missing = 0U;
            if (!FA_Step(&pid, &cfg, ir.ema10_adc[IR_WALL_L90], ir.ema10_adc[IR_WALL_R90],
                         center.l90, center.r90, DriveBase_ReadGyroZ(fa_mpu), FA_DT)) {
                stop("IR_INVALID", 0U);
                return;
            }
            if (!cfg.hold && pid.settle_ticks >= FA_SETTLE_TICKS) {
                stop("DONE", 1U);
                return;
            }
        }
    }

    if (missing > 0U) {
        DriveBase_ResetWheels(&fa_wheels);
        Motor_SetPairPermille(0, 0);
        return;
    }

    DriveBase_StepFrontAlign(&fa_wheels, pid.left_ref, pid.right_ref, (float)cfg.max_pwm);
}

void FA_Service(uint32_t now, MPU6050_Handle_t *mpu) {
    fa_mpu = mpu;

    if (phase == 1U) {
        if ((uint32_t)(now - stage_started) > 5000U) {
            uint32_t x = lock();
            if (phase == 1U) stop("CAL_TIMEOUT", 0U);
            unlock(x);
            return;
        }
        if ((uint32_t)(now - last_cal) >= 20U && fresh() && ir.scan_count != last_scan) {
            last_cal = now;
            last_scan = ir.scan_count;
            if (ir.ema10_adc[IR_WALL_L90] >= 4090U || ir.ema10_adc[IR_WALL_R90] >= 4090U) {
                uint32_t x = lock();
                if (phase == 1U) stop("CAL_SATURATED", 0U);
                unlock(x);
                return;
            }
            samples[0][n] = ir.ema10_adc[IR_WALL_L90];
            samples[1][n] = ir.ema10_adc[IR_WALL_R90];
            n++;
            BT_Printf("FA,CAL_SAMPLE,ms=%lu,scan=%lu,n=%u,l90_raw=%u,r90_raw=%u,l90=%u,r90=%u,age=%lu\r\n",
                      (unsigned long)(now - started), (unsigned long)last_scan, (unsigned)n,
                      ir.raw_adc[IR_WALL_L90], ir.raw_adc[IR_WALL_R90],
                      ir.ema10_adc[IR_WALL_L90], ir.ema10_adc[IR_WALL_R90], (unsigned long)ir.age_us);
            if (n == FA_CAL_SAMPLES) {
                uint16_t med[2], p10[2], p90[2];
                uint8_t ok = 1U;
                for (unsigned k = 0U; k < 2U; k++) {
                    if (!DriveCal_Summarize(samples[k], FA_CAL_SAMPLES, FA_CENTER_MIN_ADC,
                                            &med[k], &p10[k], &p90[k])) {
                        ok = 0U;
                    }
                }
                BT_Printf("FA,CAL_RESULT,valid=%u,l90=%u,r90=%u,p10_l=%u,p10_r=%u,p90_l=%u,p90_r=%u\r\n",
                          (unsigned)ok, med[0], med[1], p10[0], p10[1], p90[0], p90[1]);
                if (!ok) {
                    uint32_t x = lock();
                    if (phase == 1U) stop("CAL_SIGNAL_QUALITY", 0U);
                    unlock(x);
                    return;
                }

                uint16_t on_l = fa_wall_on(p10[0]);
                uint16_t on_r = fa_wall_on(p10[1]);
                Flash_FACenter cand = {
                    med[0], med[1],
                    on_l, fa_wall_off(on_l),
                    on_r, fa_wall_off(on_r)
                };
                IR_Stop();
                Control_Stop();
                Motor_LockOutputs();
                Flash_Status_t fst = Flash_SaveFrontCenter(&cand);
                Control_Start();
                IR_StartScan();

                uint32_t x = lock();
                lease = millis();
                if (phase != 1U) { unlock(x); return; }
                if (fst != FLASH_OK) {
                    stop("FLASH_SAVE", 0U);
                    unlock(x);
                    BT_Printf("FA,CAL_SAVE_FAIL,status=%u\r\n", (unsigned)fst);
                    return;
                }
                center = cand;
                center_valid = 1U;
                last_scan = 0U;
                stage_started = millis();
                countdown_last = 0U;
                arm_good_mask = 0U;
                arm_good_since = stage_started;
                arm_wait_reported = 0U;
                phase = 4U;
                unlock(x);
                BT_Printf("FA,CAL_SAVED,flash=OK,l90=%u,r90=%u,on_l=%u,off_l=%u,on_r=%u,off_r=%u\r\n",
                          cand.l90, cand.r90, cand.wall_on_l90, cand.wall_off_l90,
                          cand.wall_on_r90, cand.wall_off_r90);
                BT_Printf("FA,CAL_STAGE,COMPLETE,channels=L90_R90,l90=%u,r90=%u,delay_ms=%lu,action=CLEAR_HANDS\r\n",
                          cand.l90, cand.r90, (unsigned long)FA_ARM_DELAY_MS);
            }
        }
    }

    if (phase == 4U) {
        uint32_t elapsed = (uint32_t)(millis() - stage_started);
        if (elapsed >= FA_ARM_DELAY_MS) {
            (void)arm_run(millis());
            now = millis();
        } else {
            uint8_t remaining = (uint8_t)((FA_ARM_DELAY_MS - elapsed + 999U) / 1000U);
            if (remaining != countdown_last) {
                countdown_last = remaining;
                BT_Printf("FA,COUNTDOWN,seconds=%u,locked=1\r\n", (unsigned)remaining);
            }
        }
    }

    if (phase == 2U && (uint32_t)(now - last_log) >= 50U) {
        FA_Core p;
        IR_WallSnapshot s;
        int16_t pwm_l, pwm_r;
        uint32_t x = lock();
        p = pid;
        s = ir;
        Motor_GetAppliedPairPermille(&pwm_l, &pwm_r);
        unlock(x);
        last_log = now;
        float yaw_deg = 0.0f, gz_dps = 0.0f;
        uint8_t valid = DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps);
        BT_Printf("FA_CSV,ms=%lu,l90_ref=%u,r90_ref=%u,lraw=%u,rraw=%u,l90=%u,r90=%u,ed=%ld,ey=%ld,v=%ld,w=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,aligned=%u,settle=%u,age=%lu,imu=%u,yaw=%ld,gz=%ld\r\n",
                  (unsigned long)(now - started), center.l90, center.r90,
                  s.raw_adc[IR_WALL_L90], s.raw_adc[IR_WALL_R90],
                  s.ema10_adc[IR_WALL_L90], s.ema10_adc[IR_WALL_R90],
                  (long)(p.err_dist * 10000.0f), (long)(p.err_yaw * 10000.0f),
                  (long)p.v_ref, (long)p.w_ref,
                  (long)p.left_ref, (long)p.right_ref,
                  (long)Encoder_GetLeftSpeedPPS(), (long)Encoder_GetRightSpeedPPS(),
                  pwm_l, pwm_r, (unsigned)p.aligned, (unsigned)p.settle_ticks,
                  (unsigned long)s.age_us, (unsigned)valid,
                  valid ? (long)(yaw_deg * 100.0f) : 0L,
                  valid ? (long)(gz_dps * 100.0f) : 0L);
    }

    if (result_pending) {
        uint32_t x = lock();
        result_pending = 0U;
        unlock(x);
        BT_Printf("FA,RESULT,reason=%s,ms=%lu,aligned=%u,ed=%ld,ey=%ld,dl=%ld,dr=%ld,locked=%u\r\n",
                  reason ? reason : "NONE", (unsigned long)result_ms,
                  (unsigned)result_aligned, (long)result_ed, (long)result_ey,
                  (long)(Encoder_GetLeftCount() - start_l), (long)(Encoder_GetRightCount() - start_r),
                  (unsigned)Motor_OutputsLocked());
    }
}

uint8_t FA_Consume(char c, const ModeMenu *m, uint32_t now) {
    static uint8_t active, count, bad;
    static uint32_t values[9], begin;
    ensure_cfg();
    if (c == 'P' || c == 'N' || c == 'K' || c == '?' || c == 'H' || c == 'G') { active = 0U; return 0U; }
    if (c == 'f') {
        active = 1U; count = bad = 0U; begin = now;
        for (unsigned j = 0U; j < 9U; j++) values[j] = 0U;
        return 1U;
    }
    if (!active) return 0U;
    if ((uint32_t)(now - begin) > 1000U) { active = 0U; return 1U; }
    if (c == ';') {
        active = 0U;
        FA_Config next = {
            values[0] / 100.0f, values[1] / 100.0f, values[2] / 100.0f,
            values[3] / 100.0f, values[4] / 100.0f, values[5] / 100.0f,
            (uint16_t)values[6], (uint16_t)values[7], (uint8_t)values[8]
        };
        if (!bad && count == 54U && selected(m) && !phase && !result_pending &&
            Motor_OutputsLocked() && values[8] <= 1U && FA_ConfigValid(&next)) {
            cfg = next;
            FA_Report();
        } else {
            BT_SendString("FA,REJECT,reason=CONFIG\r\n");
        }
    } else if (c >= '0' && c <= '9' && count < 54U) {
        values[count / 6U] = values[count / 6U] * 10U + (uint32_t)(c - '0');
        count++;
    } else {
        bad = 1U;
    }
    return 1U;
}
#endif
