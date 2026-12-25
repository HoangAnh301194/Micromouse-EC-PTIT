#if defined(MODE_MENU_ONLY)
#include "double_wall.h"
#include "double_wall_core.h"
#if defined(USE_MPROF_CONTROLLER)
#include "straight_motion_core.h"
#include "front_align_motion_core.h"
#endif
#include "drive_base.h"
#include "front_align.h"
#include "longitudinal_cal_core.h"
#include "turn_arc.h"
#include "diag_straight.h"
#include "encoder_onebox.h"
#include "mode_test_resources.h"
#include "flash_storage.h"
#include "control.h"
#include "motor.h"
#include "encoder.h"
#include "board.h"
#include "system_timer.h"
#include "bt_debug.h"
#include "stm32f4xx.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static DW_Config cfg = {1100.0f, 0.0f, 15.0f, 300.0f, 1130U, 5U, 4.5f};
static uint8_t dw_rounds = 3U;
static uint8_t dw_profile=0U,dw_flash_verified=0U;
static MPU6050_Handle_t *dw_mpu = 0;
static DriveWheel_Pair dw_wheels;
#define DW_WHEEL_LIMIT_PPS 8000.0f
#define DW_WHEEL_MIN_PPS   200.0f
static DW_Core pid;
#if defined(USE_MPROF_CONTROLLER)
static StraightMotion_State dw_straight;
static uint32_t dw_lc_scan;
static volatile uint8_t dw_steer_pending;
static uint8_t dw_steer_prev,dw_steer_now,dw_steer_round,dw_steer_leg;
static uint32_t dw_steer_ms;
static int32_t dw_steer_pps10,dw_steer_yaw10;
static uint8_t dw_lc_reject;
static uint16_t dw_lc_signal_l,dw_lc_signal_r;
#endif
static Flash_DWCenter center;
static IR_Simple_Calib_t thresholds;
static volatile uint8_t phase, key_latch, result_pending, leg_done_pending;
static const char *reason;
static uint32_t started, lease, ticks, timeout, last_log, last_scan, last_cal;
static uint16_t samples[2][DW_CAL_SAMPLES], n, stall_l, stall_r, missing, debounce_l, debounce_r;
static uint8_t wall_l, wall_r, center_valid;
static uint8_t round_idx, leg_id, next_act;
static uint8_t leg_done_round, leg_done_id;
static int32_t leg_done_dl, leg_done_dr;

/* Minimum signal and spread are provisional ADC quality guards, not a distance calibration. */
#define DW_CENTER_MIN_ADC 96U
#define DW_ARM_DELAY_MS 3000U
#define DW_ARM_RETRY_MS 500U
#define DW_ARM_STABLE_MS 20U
#define DW_SETTLE_MS 80U
#define DW_MAX_ROUNDS 10U

enum {
    DW_ACT_FINISH = 0U,
    DW_ACT_PIVOT_TO_RET = 1U,
    DW_ACT_PIVOT_TO_FWD = 2U,
    DW_ACT_PIVOT_TO_DONE = 3U
};

static uint32_t arm_good_since;
static uint8_t arm_good_mask, arm_wait_reported;
static uint8_t countdown_last;
static uint32_t stage_started;
static int32_t start_l, start_r, last_l, last_r, dl, dr;
static float loss_base, loss_output;
static IR_WallSnapshot ir;
static uint8_t dw_front_align = 1U;
static uint8_t dw_gyro_fallback = 1U;
static float dw_heading_kp = 45.0f;
static float leg_target_yaw = 0.0f;
static uint8_t leg_yaw_valid = 0U;
static FA_Core fa_pid;
#if defined(USE_MPROF_CONTROLLER)
static FA_Config dw_fa_cfg;
static uint16_t dw_fa_open_l90,dw_fa_open_r90;
static int32_t dw_fa_start_l,dw_fa_start_r;
#endif
static Flash_FACenter fa_center;
static uint8_t fa_center_valid;
static volatile uint8_t fa_begin_pending, fa_end_pending;
static uint8_t fa_end_aligned;
static uint16_t fa_ticks, fa_end_ticks;
#if !defined(USE_MPROF_CONTROLLER)
static uint8_t fa_wall_l, fa_wall_r;
static uint16_t fa_missing, fa_deb_l, fa_deb_r;
#endif
static uint16_t fa_start_l90, fa_start_r90, fa_end_l90, fa_end_r90;
static int32_t fa_end_ed, fa_end_ey;
static const char *fa_end_why;
static LC_Config lc_cfg;
static uint8_t lc_config_active,lc_flash_status;
static LC_State lc_state;
static uint8_t dw_lc_enabled = 1U, lc_yaw_valid = 0U;
static float lc_yaw_origin = 0.0f;
static volatile uint8_t lc_event_pending;
static int32_t lc_ev_cell, lc_ev_dx100, lc_ev_cum100;
static uint8_t lc_ev_edge, lc_ev_side, lc_ev_round, lc_ev_leg;

static uint32_t lock(void) { uint32_t x = __get_PRIMASK(); __disable_irq(); return x; }
static void unlock(uint32_t x) { if (!x) __enable_irq(); }

uint8_t DW_Busy(void) { return phase != 0U; }
static uint8_t selected(const ModeMenu *m) {
    return m->page == MODE_MENU_PAGE_DW && m->active_encoder_option == 0U;
}

/* Session-local calibration: do not overwrite Mode 1 or historical DW Flash. */
void DW_ResetCalibration(void) { center_valid = 0U; center.left = center.right = 0U; }

void DW_Live(void) {
    IR_WallSnapshot v = {0};
    IR_WallStatus st = Control_GetWallIRSnapshot(&v);
    BT_Printf("DW_IR,valid=%u,L0=%u,L45=%u,L90=%u,R0=%u,R45=%u,R90=%u,lraw=%u,rraw=%u,on_l=%u,on_r=%u,scan=%lu\r\n",
              (unsigned)(st == IR_WALL_VALID),
              v.ema10_adc[IR_WALL_L0], v.ema10_adc[IR_WALL_L45], v.ema10_adc[IR_WALL_L90],
              v.ema10_adc[IR_WALL_R0], v.ema10_adc[IR_WALL_R45], v.ema10_adc[IR_WALL_R90],
              v.raw_adc[IR_WALL_L0], v.raw_adc[IR_WALL_R0],
              center_valid ? thresholds.wall_on_l0 : 0U,
              center_valid ? thresholds.wall_on_r0 : 0U,
              (unsigned long)v.scan_count);
}

static uint8_t dw_load_profile(const DW_ProfileBank *bank,uint8_t profile) {
    if(profile>=DW_PROFILE_COUNT || !DW_ProfileDecode(bank->field[profile],&cfg,&dw_rounds,&dw_front_align,&dw_gyro_fallback))return 0U;
    dw_profile=profile;return 1U;
}
static void dw_report_values(void) {
    Flash_FACenter tmp;
    uint8_t fa_saved = (!phase) ? (Flash_LoadFrontCenter(&tmp) == FLASH_OK ? 1U : 0U) : fa_center_valid;
    BT_Printf("DW,VALUES,kp100=%lu,ki100=%lu,kd100=%lu,kg100=%lu,cap=%lu,speed_pps=%u,cells=%u,rounds=%u,valid=%u,lr=%u,rr=%u,busy=%u,front_align=%u,fa_saved=%u,gyro_fb=%u,lc_en=%u,profile=%u,flash=%u\r\n",
              (unsigned long)lroundf(cfg.kp * 100), (unsigned long)lroundf(cfg.ki * 100), (unsigned long)lroundf(cfg.kd * 100),
              (unsigned long)lroundf(cfg.kg * 100), (unsigned long)cfg.cap, (unsigned)cfg.speed_pps,
              (unsigned)cfg.cells, (unsigned)dw_rounds, (unsigned)center_valid,
              (unsigned)center.left, (unsigned)center.right, (unsigned)phase,
              (unsigned)dw_front_align, (unsigned)fa_saved, (unsigned)dw_gyro_fallback,
              (unsigned)dw_lc_enabled,(unsigned)dw_profile,(unsigned)dw_flash_verified);
}

void DW_Report(void) {
    if(!phase && !result_pending){
        DW_ProfileBank bank;
        dw_flash_verified=(Flash_LoadDWProfiles(&bank)==FLASH_OK && dw_load_profile(&bank,dw_profile));
    }
    dw_report_values();
}
static Flash_Status_t dw_save_bank(const DW_ProfileBank *bank,uint8_t resources) {
    if(!Motor_OutputsLocked())return FLASH_ERR_UNSAFE_STATE;
    uint8_t running=Control_IsRunning();
    if(running){Control_SetTestResources(0U);IR_Stop();Control_Stop();}
    Motor_LockOutputs();
    Flash_Status_t st=Flash_SaveDWProfiles(bank);
    if(running){Control_Start();Control_SetTestResources(resources);}
    return st;
}
static void dw_profile_request(uint8_t profile,const uint32_t *values,uint8_t resources) {
    DW_ProfileBank bank,verified;
    DW_Config checked;
    if(profile>=DW_PROFILE_COUNT || (values && !DW_ProfileDecode(values,&checked,0,0,0))){
        BT_SendString("DW,REJECT,reason=PROFILE_CONFIG\r\n");return;
    }
    Flash_Status_t st=Flash_LoadDWProfiles(&bank);
    uint8_t changed=0U;
    if(st==FLASH_ERR_NOT_FOUND){DW_ProfileDefaults(&bank);changed=1U;}
    else if(st!=FLASH_OK){BT_Printf("DW,REJECT,reason=PROFILE_FLASH,code=%u\r\n",(unsigned)st);return;}
    if(values && memcmp(bank.field[profile],values,sizeof bank.field[profile])){
        memcpy(bank.field[profile],values,sizeof bank.field[profile]);changed=1U;
    }
    if(changed)st=dw_save_bank(&bank,resources);
    if(st==FLASH_OK)st=Flash_LoadDWProfiles(&verified);
    if(st!=FLASH_OK || memcmp(&verified,&bank,sizeof bank) || !dw_load_profile(&verified,profile)){
        BT_Printf("DW,REJECT,reason=PROFILE_FLASH,code=%u\r\n",(unsigned)(st==FLASH_OK?FLASH_ERR_VERIFY:st));return;
    }
    dw_flash_verified=1U;dw_report_values();
}

static void stop(const char *why, uint8_t brake) {
    reason = why;
    next_act = DW_ACT_FINISH;
    DW_Reset(&pid);
    FA_Reset(&fa_pid);
    LC_Reset(&lc_state);
    lc_event_pending = 0U;
    DriveBase_ResetWheels(&dw_wheels);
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

void DW_Abort(void) {
    uint8_t was_pivot;
    uint32_t x = lock();
    was_pivot = (phase == 6U);
    if (phase) stop("STOP", 0U);
    unlock(x);
    if (was_pivot) EncoderOneBox_Abort();
}

void DW_Ping(void) {
    uint32_t x = lock();
    lease = millis();
    unlock(x);
    if (phase == 6U) EncoderOneBox_HostPing();
}

uint8_t DW_SuppressKey(void) {
    if (!key_latch) return 0U;
    if (!Board_ButtonPressed()) key_latch = 0U;
    return 1U;
}

static uint8_t fresh(void) { return Control_GetWallIRSnapshot(&ir) == IR_WALL_VALID; }

/* Hard guards cannot be retried. IR readiness may be retried while locked. */
static const char *hard_guard(uint32_t now) {
    if (Board_ButtonPressed()) return "KEY";
    if (Board_GetClockFault()) return "CLOCK_FAULT";
    if (!Control_IsRunning()) return "CONTROL_STOPPED";
    if (EncoderOneBox_IsRunning()) return "ENCODER_BUSY";
    if (FA_Busy()) return "FA_BUSY";
    if (!Motor_OutputsLocked()) return "MOTOR_NOT_LOCKED";
    if ((uint32_t)(now - lease) >= ONEBOX_LEASE_TICKS) return "HOST_LOST";
    if (!center_valid) return "CAL_INVALID";
    if (!DW_ConfigValid(&cfg)) return "CONFIG";
    return 0;
}

static uint8_t start_wall_mask(const IR_WallSnapshot *v, uint8_t use_off) {
    uint16_t th_l = use_off ? thresholds.wall_off_l0 : thresholds.wall_on_l0;
    uint16_t th_r = use_off ? thresholds.wall_off_r0 : thresholds.wall_on_r0;
    return DriveWall_Mask(v->ema10_adc[IR_WALL_L0], v->ema10_adc[IR_WALL_R0], th_l, th_r);
}

static void guard_report(const char *why, IR_WallStatus st, const IR_WallSnapshot *v, uint8_t mask) {
    BT_Printf("DW,GUARD,reason=%s,ir_status=%u,age_us=%lu,L0=%u,R0=%u,on_l=%u,on_r=%u,off_l=%u,off_r=%u,mask=%u\r\n",
              why, (unsigned)st, (unsigned long)v->age_us,
              v->ema10_adc[IR_WALL_L0], v->ema10_adc[IR_WALL_R0],
              thresholds.wall_on_l0, thresholds.wall_on_r0,
              thresholds.wall_off_l0, thresholds.wall_off_r0, (unsigned)mask);
}

static uint8_t arm_leg_run(uint32_t now, uint8_t expected_phase, uint8_t *mask_out) {
    IR_WallSnapshot v = {0};
    uint32_t x = lock();
    if (phase != expected_phase) { unlock(x); return 0U; }
    const char *why = hard_guard(now);
    IR_WallStatus st = Control_GetWallIRSnapshot(&v);
    uint8_t mask = (st == IR_WALL_VALID) ? start_wall_mask(&v, expected_phase == 7U) : 0U;
    if (why) {
        stop(why, 0U);
        unlock(x);
        guard_report(why, st, &v, mask);
        return 0U;
    }
    float yaw_deg = 0.0f, gz_dps = 0.0f;
    uint8_t imu_ok = (dw_mpu && dw_mpu->calibrated && DriveBase_ReadIMU(dw_mpu, &yaw_deg, &gz_dps)) ? 1U : 0U;
    uint8_t mask_ok = (mask != 0U) || (dw_gyro_fallback && imu_ok && st == IR_WALL_VALID);
    if (mask != arm_good_mask) { arm_good_mask = mask; arm_good_since = now; }
    if (!mask_ok || (expected_phase == 4U && (uint32_t)(now - arm_good_since) < DW_ARM_STABLE_MS)) {
        uint32_t limit = (expected_phase == 4U) ? (DW_ARM_DELAY_MS + DW_ARM_RETRY_MS) : (DW_SETTLE_MS + DW_ARM_RETRY_MS);
        if ((uint32_t)(now - stage_started) >= limit) {
            why = (st != IR_WALL_VALID) ? "START_IR_NOT_READY" :
                  (!mask && dw_gyro_fallback && !imu_ok) ? "START_MPU_NOT_READY" :
                  !mask ? "START_NO_WALL" : "START_IR_UNSTABLE";
            stop(why, 0U);
            unlock(x);
            guard_report(why, st, &v, mask);
            return 0U;
        }
        uint8_t report = !arm_wait_reported;
        arm_wait_reported = 1U;
        unlock(x);
        if (report) BT_SendString("DW,GUARD_WAIT,ms=500,action=WAIT_CLEAR_HANDS\r\n");
        return 0U;
    }
    ir = v;
    if (!Motor_OneBoxUnlockOutputs()) { stop("MOTOR", 0U); unlock(x); return 0U; }
    DW_Reset(&pid);
    LC_Reset(&lc_state);
    lc_yaw_valid = imu_ok;
    lc_yaw_origin = imu_ok ? yaw_deg : 0.0f;
    lc_event_pending = 0U;
    DriveBase_ResetWheels(&dw_wheels);
    start_l = last_l = Encoder_GetLeftCount();
    start_r = last_r = Encoder_GetRightCount();
    dl = dr = 0;
    stall_l = stall_r = missing = debounce_l = debounce_r = 0U;
    wall_l = (mask & 1U) != 0U;
    wall_r = (mask & 2U) != 0U;
#if defined(USE_MPROF_CONTROLLER)
    StraightMotion_Reset(&dw_straight,0.0f);
    wall_l=wall_r=0U;dw_lc_scan=0U;dw_steer_pending=0U;dw_lc_reject=0U;
#endif
    leg_yaw_valid = imu_ok;
    if (imu_ok) leg_target_yaw = yaw_deg;
    ticks = 0U;
    last_log = now;
    timeout = 4000U + 2U * ONEBOX_TARGET_L * cfg.cells * 1000U / (uint32_t)cfg.speed_pps;
    if (expected_phase == 7U) {
        if (next_act == DW_ACT_PIVOT_TO_RET) {
            leg_id = 3U;
        } else {
            round_idx++;
            leg_id = 1U;
        }
        next_act = DW_ACT_FINISH;
    }
    phase = 2U;
    if (mask_out) *mask_out = mask;
    unlock(x);
    return 1U;
}

static void begin_run(uint32_t now) {
    uint8_t mask = 0U;
    round_idx = 1U;
    leg_id = 1U;
    next_act = DW_ACT_FINISH;
    if (!arm_leg_run(now, 4U, &mask)) return;
    started = now;
    BT_Printf("DW,START,cells=%u,rounds=%u,speed_pps=%u,pwm_max=%d,target=%ld,wheel_pid=1,mpu_pid=1,wall_pid=1,wall_mask=%u,fa_en=%u,fa_saved=%u,gyro_fb=%u\r\n",
              (unsigned)cfg.cells, (unsigned)dw_rounds, (unsigned)cfg.speed_pps,
              (int)DW_MAX_PWM, (long)cfg.cells * ONEBOX_TARGET_L, (unsigned)mask,
              (unsigned)dw_front_align, (unsigned)fa_center_valid, (unsigned)dw_gyro_fallback);
#if defined(USE_MPROF_CONTROLLER)
    BT_Printf("DW,STRAIGHT_CFG,law=SHARED_MPROF_V1,profile=%u,cap=%ld,speed_pps=%u,lc=%u,gyro_fb=%u,ramp_ms=%u,accel_pps2=%lu,decel_pps2=%lu\r\n",
              dw_profile,(long)lroundf(StraightMotion_ProfileCap(&cfg,dw_profile)),cfg.speed_pps,
              (unsigned)(dw_lc_enabled && lc_config_active),dw_gyro_fallback,
              StraightMotion_RampMs(dw_profile,0U),
              (unsigned long)StraightMotion_AccelPps2(dw_profile),(unsigned long)StraightMotion_DecelPps2(dw_profile));
    BT_Printf("DW,LC_CONFIG,src=%s,status=%u,enabled=%u\r\n",lc_config_active?"FLASH":"DISABLED",
              lc_flash_status,(unsigned)(dw_lc_enabled && lc_config_active));
#endif
}

void DW_Start(const ModeMenu *m, uint8_t resources, uint32_t now) {
    if (!selected(m) || phase || result_pending || EncoderOneBox_IsRunning() || FA_Busy() || TA_Busy() || DIAG_Busy() ||
        !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() ||
        !Control_IsRunning() ||
        resources != (TEST_RES_IR | TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR) ||
        !DW_ConfigValid(&cfg)) {
        BT_SendString("DW,REJECT,reason=NOT_IDLE_OR_CONFIG\r\n");
        return;
    }
    LC_GetDefaultConfig(&lc_cfg);
    Flash_Status_t lc_st=Flash_LoadLCConfig(&lc_cfg);
    lc_config_active=(lc_st==FLASH_OK);lc_flash_status=(uint8_t)lc_st;
    BT_Printf("DW,LC_CONFIG,src=%s,status=%u\r\n",lc_st==FLASH_OK?"FLASH":lc_config_active?"BASELINE":"DISABLED",lc_st);
    Flash_FACenter loaded_fa = {0};
    uint8_t has_fa = (Flash_LoadFrontCenter(&loaded_fa) == FLASH_OK) ? 1U : 0U;
#if defined(USE_MPROF_CONTROLLER)
    IR_Simple_Calib_t fa_open={0};
    if (dw_front_align && has_fa &&
        (Flash_LoadIRCalibChecked(&fa_open)!=FLASH_OK || !fa_open.has_open_calib)) {
        BT_SendString("DW,REJECT,reason=NEED_IR_OPEN_CALIB\r\n");return;
    }
    FA_ReadMotionConfig(&dw_fa_cfg);
    dw_fa_open_l90=fa_open.open_l90;dw_fa_open_r90=fa_open.open_r90;
#endif
    uint32_t x = lock();
    DW_ResetCalibration();
    fa_center_valid = has_fa;
    if (has_fa) fa_center = loaded_fa;
    fa_begin_pending = fa_end_pending = 0U;
    n = 0U; last_scan = 0U; last_cal = now;
    started = stage_started = lease = now;
    round_idx = 1U; leg_id = 1U; next_act = DW_ACT_FINISH; leg_done_pending = 0U;
    start_l = Encoder_GetLeftCount(); start_r = Encoder_GetRightCount();
    dl = dr = 0;
    phase = 1U;
    unlock(x);
    BT_Printf("DW,CAL_START,samples=150,stage=WALL,auto_run=1,channels=L0_R0,action=KEEP_CENTERED_CLEAR_HANDS,fa_en=%u,fa_saved=%u\r\n",
              (unsigned)dw_front_align, (unsigned)has_fa);
}

void DW_OnPivotResult(uint8_t p_reason, int32_t pivot_dl, int32_t pivot_dr) {
    uint32_t x = lock();
    if (phase != 6U) { unlock(x); return; }
    if (p_reason != ONEBOX_REASON_DONE && p_reason != ONEBOX_REASON_TOLERANCE) {
        const char *why = (p_reason == ONEBOX_REASON_STALL) ? "PIVOT_STALL" :
                          (p_reason == ONEBOX_REASON_HOST_LOST) ? "PIVOT_HOST_LOST" :
                          (p_reason == ONEBOX_REASON_ENCODER) ? "PIVOT_ENCODER" :
                          (p_reason == ONEBOX_REASON_IMU) ? "PIVOT_IMU" :
                          (p_reason == ONEBOX_REASON_MOTOR) ? "PIVOT_MOTOR" :
                          (p_reason == ONEBOX_REASON_USER_STOP) ? "PIVOT_STOP" :
                          (p_reason == ONEBOX_REASON_NO_PROGRESS) ? "PIVOT_NO_PROG" :
                          (p_reason == ONEBOX_REASON_TIMEOUT) ? "PIVOT_TIMEOUT" : "PIVOT_FAIL";
        stop(why, 0U);
        unlock(x);
        return;
    }
    leg_done_round = round_idx;
    leg_done_id = (next_act == DW_ACT_PIVOT_TO_RET) ? 2U : 4U;
    leg_done_dl = pivot_dl;
    leg_done_dr = pivot_dr;
    leg_done_pending = 1U;
    if (next_act == DW_ACT_PIVOT_TO_DONE) {
        /* Final 180 deg turn complete: robot is back at initial heading, ready for next run. */
        next_act = DW_ACT_FINISH;
        stop("DONE", 1U);
        unlock(x);
        return;
    }
    stage_started = millis();
    arm_good_mask = 0xFFU;
    arm_good_since = stage_started;
    arm_wait_reported = 0U;
    phase = 7U;
    unlock(x);
}

static void finish_corridor_leg(void) {
    if (dw_rounds <= 1U) {
        stop("DONE", 1U);
        return;
    }
    leg_done_round = round_idx;
    leg_done_id = leg_id;
    leg_done_dl = dl;
    leg_done_dr = dr;
    leg_done_pending = 1U;
    if (leg_id == 1U) {
        next_act = DW_ACT_PIVOT_TO_RET;
    } else if (round_idx < dw_rounds) {
        next_act = DW_ACT_PIVOT_TO_FWD;
    } else {
        /* Turn 180 deg back to initial heading at the end of the final round. */
        next_act = DW_ACT_PIVOT_TO_DONE;
    }
    DW_Reset(&pid);
    FA_Reset(&fa_pid);
    DriveBase_ResetWheels(&dw_wheels);
    Motor_Brake();
    phase = 3U;
    ticks = 0U;
}

void DW_Tick(void) {
    if (!phase) return;
    if (Board_ButtonPressed()) { key_latch = 1U; stop("KEY", 0U); return; }
    if (phase == 1U || phase == 4U || phase == 5U || phase == 6U || phase == 7U) {
        if (phase != 6U && (Board_GetClockFault() || !Motor_OutputsLocked())) { stop("MOTOR", 0U); return; }
        if ((uint32_t)(millis() - lease) >= ONEBOX_LEASE_TICKS) { stop("HOST_LOST", 0U); return; }
        return;
    }
    if (phase == 3U) {
        uint16_t wait_ticks = 100U;
        if (++ticks >= wait_ticks) {
            Motor_LockOutputs();
            if (next_act == DW_ACT_FINISH) {
                phase = 0U;
                result_pending = 1U;
            } else {
                stage_started = millis();
                phase = 5U;
            }
        }
        return;
    }
    if (Board_GetClockFault() || Motor_OutputsLocked()) { stop("MOTOR", 0U); return; }
    if ((uint32_t)(millis() - lease) >= ONEBOX_LEASE_TICKS) { stop("HOST_LOST", 0U); return; }

    if (phase == 8U) {
#if defined(USE_MPROF_CONTROLLER)
        ++fa_ticks;
        int32_t l=Encoder_GetLeftCount(),r=Encoder_GetRightCount();
        dl=l-start_l; dr=r-start_r;
        stall_l=(fabsf(fa_pid.left_ref)>=120.0f && l==last_l)?stall_l+1U:0U;
        stall_r=(fabsf(fa_pid.right_ref)>=120.0f && r==last_r)?stall_r+1U:0U;
        last_l=l;last_r=r;
        if(stall_l>=ONEBOX_STALL_TICKS || stall_r>=ONEBOX_STALL_TICKS){stop("FA_STALL",0U);return;}
        if(!fresh()){stop("IR_STALE",0U);return;}
        float yaw=0.0f,gz=0.0f;
        if(!leg_yaw_valid || !DriveBase_ReadIMU(dw_mpu,&yaw,&gz)){stop("IMU_INVALID",0U);return;}
        FA_MotionResult res=FA_MotionStep(&fa_pid,&dw_fa_cfg,fa_ticks,
            ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],
            fa_center.l90,fa_center.r90,dw_fa_open_l90,dw_fa_open_r90,
            fa_center.wall_off_l90,fa_center.wall_off_r90,gz,
            l-dw_fa_start_l,r-dw_fa_start_r,DriveHeading_WrapDeg(leg_target_yaw-yaw));
        if(res!=FA_MOTION_ACTIVE){
            fa_end_ticks=fa_ticks;
            fa_end_aligned=(res==FA_MOTION_SETTLED);
            fa_end_l90=ir.ema10_adc[IR_WALL_L90];fa_end_r90=ir.ema10_adc[IR_WALL_R90];
            fa_end_ed=(int32_t)(fa_pid.err_dist*10000.0f);
            fa_end_ey=(int32_t)(fa_pid.err_yaw*10000.0f);
            fa_end_why=res==FA_MOTION_SETTLED?"SETTLED":
                       res==FA_MOTION_WALL_LOST?"WALL_LOST":
                       res==FA_MOTION_TIMEOUT?"TIMEOUT":
                       res==FA_MOTION_RANGE?"RANGE":"INVALID";
            fa_end_pending=1U;
            if(res==FA_MOTION_SETTLED)finish_corridor_leg();
            else stop(fa_end_why,0U);
            return;
        }
        DriveBase_StepFrontAlign(&dw_wheels,fa_pid.left_ref,fa_pid.right_ref,(float)dw_fa_cfg.max_pwm);
        return;
#else
        FA_Config fc = *FA_GetConfig();
        fc.hold = 0U;
        if (fc.max_pwm > DW_MAX_PWM) fc.max_pwm = DW_MAX_PWM;
        ++fa_ticks;
        int32_t l = Encoder_GetLeftCount(), r = Encoder_GetRightCount();
        dl = l - start_l;
        dr = r - start_r;
        stall_l = (fabsf(fa_pid.left_ref) >= 120.0f && l == last_l) ? (stall_l + 1U) : 0U;
        stall_r = (fabsf(fa_pid.right_ref) >= 120.0f && r == last_r) ? (stall_r + 1U) : 0U;
        last_l = l;
        last_r = r;
        if (stall_l >= ONEBOX_STALL_TICKS || stall_r >= ONEBOX_STALL_TICKS) { stop("FA_STALL", 0U); return; }
        if (fa_ticks >= 3500U) {
            fa_end_ticks=fa_ticks;
            fa_end_aligned = fa_pid.aligned;
            fa_end_l90 = ir.ema10_adc[IR_WALL_L90];
            fa_end_r90 = ir.ema10_adc[IR_WALL_R90];
            fa_end_ed = (int32_t)(fa_pid.err_dist * 10000.0f);
            fa_end_ey = (int32_t)(fa_pid.err_yaw * 10000.0f);
            fa_end_why = "TIMEOUT";
            fa_end_pending = 1U;
            finish_corridor_leg();
            return;
        }
        if (!fresh()) { stop("IR_STALE", 0U); return; }
        if (fa_ticks == 1U || (fa_ticks % 2U) == 0U) {
            fa_wall_l = DriveWall_PresenceStep(fa_wall_l, ir.ema10_adc[IR_WALL_L90],
                                               fa_center.wall_on_l90, fa_center.wall_off_l90,
                                               &fa_deb_l, DRIVE_WALL_DEBOUNCE_DEFAULT);
            fa_wall_r = DriveWall_PresenceStep(fa_wall_r, ir.ema10_adc[IR_WALL_R90],
                                               fa_center.wall_on_r90, fa_center.wall_off_r90,
                                               &fa_deb_r, DRIVE_WALL_DEBOUNCE_DEFAULT);
            if (!fa_wall_l && !fa_wall_r) {
                if (++fa_missing >= 25U) FA_Reset(&fa_pid);
                if (fa_missing >= FA_LOSS_TICKS) {
                    fa_end_ticks=fa_ticks;
                    fa_end_aligned = 0U;
                    fa_end_l90 = ir.ema10_adc[IR_WALL_L90];
                    fa_end_r90 = ir.ema10_adc[IR_WALL_R90];
                    fa_end_ed = 0; fa_end_ey = 0;
                    fa_end_why = "WALL_LOST";
                    fa_end_pending = 1U;
                    finish_corridor_leg();
                    return;
                }
            } else {
                fa_missing = 0U;
                if (!FA_Step(&fa_pid, &fc, ir.ema10_adc[IR_WALL_L90], ir.ema10_adc[IR_WALL_R90],
                             fa_center.l90, fa_center.r90, DriveBase_ReadGyroZ(dw_mpu), FA_DT)) {
                    stop("IR_INVALID", 0U);
                    return;
                }
                if (fa_pid.settle_ticks >= FA_SETTLE_TICKS) {
                    fa_end_ticks=fa_ticks;
                    fa_end_aligned = 1U;
                    fa_end_l90 = ir.ema10_adc[IR_WALL_L90];
                    fa_end_r90 = ir.ema10_adc[IR_WALL_R90];
                    fa_end_ed = (int32_t)(fa_pid.err_dist * 10000.0f);
                    fa_end_ey = (int32_t)(fa_pid.err_yaw * 10000.0f);
                    fa_end_why = "SETTLED";
                    fa_end_pending = 1U;
                    finish_corridor_leg();
                    return;
                }
            }
        }
        if (fa_missing > 0U) {
            DriveBase_ResetWheels(&dw_wheels);
            Motor_SetPairPermille(0, 0);
            return;
        }
        DriveBase_StepFrontAlign(&dw_wheels, fa_pid.left_ref, fa_pid.right_ref, (float)fc.max_pwm);
        return;
#endif
    }

    if (++ticks >= timeout) { stop("TIMEOUT", 0U); return; }

    int32_t l = Encoder_GetLeftCount(), r = Encoder_GetRightCount();
    dl = l - start_l;
    dr = r - start_r;
    stall_l = (l == last_l) ? (stall_l + 1U) : 0U;
    stall_r = (r == last_r) ? (stall_r + 1U) : 0U;
    last_l = l;
    last_r = r;
    if (dl < -30 || dr < -30) { stop("ENCODER", 0U); return; }
    if (stall_l >= ONEBOX_STALL_TICKS || stall_r >= ONEBOX_STALL_TICKS) { stop("STALL", 0U); return; }
    if (!fresh()) { stop("IR_STALE", 0U); return; }
#if defined(USE_MPROF_CONTROLLER)
    int32_t nominal_counts=(int32_t)ONEBOX_TARGET_L*cfg.cells;
    int32_t avg_d=(dl+dr)/2;
    int32_t corr_counts=(dw_lc_enabled && lc_config_active)?
        (int32_t)lroundf(lc_state.cumulative_corr_mm/MOTION_MM_PER_COUNT):0L;
    int32_t target_counts=nominal_counts-corr_counts;
    int32_t rem=target_counts-avg_d;
    float yaw_deg=0.0f,gz_dps=0.0f;
    if(!DriveBase_ReadIMU(dw_mpu,&yaw_deg,&gz_dps) || !leg_yaw_valid){stop("IMU_INVALID",0U);return;}
    float yaw_err=DriveHeading_WrapDeg(leg_target_yaw-yaw_deg);
    if(fabsf(yaw_err)>35.0f || labs(dl-dr)>800L){stop("STRAIGHT_POSE",0U);return;}
    StraightMotion_Front front=StraightMotion_FrontGate(rem,ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],
              fa_center_valid?fa_center.l90:0U,fa_center_valid?fa_center.r90:0U,
              dw_front_align && fa_center_valid,dw_profile!=0U);
    if(front==STRAIGHT_FRONT_FAULT){stop("FRONT_TOO_CLOSE",0U);return;}
    if(front==STRAIGHT_FRONT_END){
        DW_Reset(&pid);FA_Reset(&fa_pid);DriveBase_ResetWheels(&dw_wheels);
        fa_ticks=0U;dw_fa_start_l=l;dw_fa_start_r=r;
        stall_l=stall_r=0U;last_l=l;last_r=r;
        fa_start_l90=ir.ema10_adc[IR_WALL_L90];fa_start_r90=ir.ema10_adc[IR_WALL_R90];
        fa_begin_pending=1U;phase=8U;return;
    }
    uint8_t mask=StraightMotion_WallMask(&wall_l,&wall_r,&debounce_l,&debounce_r,
              ir.ema10_adc[IR_WALL_L0],ir.ema10_adc[IR_WALL_R0],
              thresholds.wall_on_l0,thresholds.wall_off_l0,thresholds.wall_on_r0,thresholds.wall_off_r0);
    if((ticks==1U || ticks%2U==0U) && dw_lc_enabled && lc_config_active){
        LC_Input in={0};LC_StepResult out;float previous;
        in.s_left=ir.raw_adc[IR_WALL_L0];in.s_right=ir.raw_adc[IR_WALL_R0];
        in.x_enc_mm=(float)avg_d*MOTION_MM_PER_COUNT+90.0f;
        in.velocity_mm_s=0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT;
        in.yaw_deg=-yaw_err;in.yaw_valid=1U;
        if(StraightMotion_LCStep(&lc_state,&lc_cfg,&in,ir.scan_count,&dw_lc_scan,&out,&previous)){
            if(out.correction_valid || out.rejected_reason!=LC_REJECT_NO_EDGE){
                lc_ev_round=round_idx;lc_ev_leg=leg_id;lc_ev_cell=out.cell_index;
                lc_ev_edge=(uint8_t)out.edge_kind;lc_ev_side=(uint8_t)out.side_used;
                lc_ev_dx100=(int32_t)lroundf(out.dx_err_mm*100.0f);
                lc_ev_cum100=(int32_t)lroundf(lc_state.cumulative_corr_mm*100.0f);
                dw_lc_reject=out.correction_valid?0U:(uint8_t)out.rejected_reason;
                dw_lc_signal_l=out.left_signal;dw_lc_signal_r=out.right_signal;lc_event_pending=1U;
            }
        }
        corr_counts=(int32_t)lroundf(lc_state.cumulative_corr_mm/MOTION_MM_PER_COUNT);
        target_counts=nominal_counts-corr_counts;rem=target_counts-avg_d;
    }
    if(rem<=0){finish_corridor_leg();return;}
    /* Gyro-off is an explicit standalone loss diagnostic, not MazeRun parity. */
    uint8_t prev=dw_straight.signature;
    if(!mask && !dw_gyro_fallback){
        if(!missing){loss_base=pid.base;loss_output=pid.output;missing=1U;}
        else if(ticks%2U==0U)missing++;
        if(missing>=DW_LOSS_TICKS){stop("WALL_LOST",1U);return;}
        DW_LossRamp(&pid,loss_base,loss_output,missing);
        dw_straight.signature=0U;dw_straight.steer_pps=pid.output;
    }else{
        missing=0U;
        if(!StraightMotion_Steer(&dw_straight,&pid,&cfg,dw_profile,mask,0U,0U,
                 ir.ema10_adc[IR_WALL_L0],ir.ema10_adc[IR_WALL_R0],center.left,center.right,
                 leg_target_yaw,yaw_deg,gz_dps)){stop("STRAIGHT_PID",0U);return;}
    }
    if(prev!=0xFFU && prev!=dw_straight.signature){
        dw_steer_prev=prev;dw_steer_now=dw_straight.signature;
        dw_steer_ms=millis()-started;dw_steer_round=round_idx;dw_steer_leg=leg_id;
        dw_steer_pps10=(int32_t)lroundf(dw_straight.steer_pps*10.0f);
        dw_steer_yaw10=(int32_t)lroundf(yaw_err*10.0f);dw_steer_pending=1U;
    }
    StraightMotion_References(&dw_straight,dw_profile,ticks,rem,pid.base,dw_straight.steer_pps,
                               0U,&pid.left,&pid.right);
    /* Log actual reference after cap/ramp, not raw PID output. */
    DriveBase_StepStraightPPS(pid.left,pid.right,gz_dps,0.0f,0U,DW_MAX_PWM);
#else
    int32_t nominal_counts = (int32_t)ONEBOX_TARGET_L * (int32_t)cfg.cells;
    int32_t max_corr_counts = (int32_t)cfg.cells * (int32_t)(ONEBOX_TARGET_L / 6L);
    int32_t corr_counts = dw_lc_enabled
        ? (int32_t)lroundf(lc_state.cumulative_corr_mm / MOTION_MM_PER_COUNT)
        : 0L;
    if (corr_counts > max_corr_counts) corr_counts = max_corr_counts;
    if (corr_counts < -max_corr_counts) corr_counts = -max_corr_counts;
    int32_t target_counts = nominal_counts - corr_counts;
    if (target_counts < (int32_t)(ONEBOX_TARGET_L / 2L)) {
        target_counts = (int32_t)(ONEBOX_TARGET_L / 2L);
    }
    int32_t avg_d = (dl + dr) / 2;
    int32_t rem = target_counts - avg_d;
    uint8_t front_near = (dw_front_align && fa_center_valid &&
                          rem <= (int32_t)(ONEBOX_TARGET_L / 2L) &&
                          ir.ema10_adc[IR_WALL_L90] >= (uint16_t)(fa_center.l90 / 2U) &&
                          ir.ema10_adc[IR_WALL_R90] >= (uint16_t)(fa_center.r90 / 2U)) ? 1U : 0U;
    uint8_t front_at_end = (dw_front_align && fa_center_valid &&
                            avg_d >= target_counts &&
                            ir.ema10_adc[IR_WALL_L90] >= fa_center.wall_on_l90 &&
                            ir.ema10_adc[IR_WALL_R90] >= fa_center.wall_on_r90) ? 1U : 0U;
    if (front_near || front_at_end) {
        DW_Reset(&pid);
        FA_Reset(&fa_pid);
        DriveBase_ResetWheels(&dw_wheels);
        fa_ticks = 0U;
        fa_missing = fa_deb_l = fa_deb_r = 0U;
        fa_wall_l = 1U;
        fa_wall_r = 1U;
        stall_l = stall_r = 0U;
        last_l = l;
        last_r = r;
        fa_start_l90 = ir.ema10_adc[IR_WALL_L90];
        fa_start_r90 = ir.ema10_adc[IR_WALL_R90];
        fa_begin_pending = 1U;
        phase = 8U;
        return;
    }
    if (avg_d >= target_counts) {
        finish_corridor_leg();
        return;
    }
    if (ticks == 1U || ticks % 2U == 0U) {
        wall_l = DriveWall_PresenceStep(wall_l, ir.ema10_adc[IR_WALL_L0],
                                        thresholds.wall_on_l0, thresholds.wall_off_l0,
                                        &debounce_l, DRIVE_WALL_DEBOUNCE_DEFAULT);
        wall_r = DriveWall_PresenceStep(wall_r, ir.ema10_adc[IR_WALL_R0],
                                        thresholds.wall_on_r0, thresholds.wall_off_r0,
                                        &debounce_r, DRIVE_WALL_DEBOUNCE_DEFAULT);
        uint8_t mask = (wall_l ? 1U : 0U) | (wall_r ? 2U : 0U);
        float yaw_deg = 0.0f, gz_dps = 0.0f;
        uint8_t imu_ok = DriveBase_ReadIMU(dw_mpu, &yaw_deg, &gz_dps);
        if (dw_lc_enabled && lc_config_active) {
            if (!lc_yaw_valid && imu_ok) {
                lc_yaw_origin = yaw_deg;
                lc_yaw_valid = 1U;
            }
            LC_Input lc_in;
            LC_StepResult lc_res;
            lc_in.s_left = ir.raw_adc[IR_WALL_L0];
            lc_in.s_right = ir.raw_adc[IR_WALL_R0];
            lc_in.x_enc_mm = (float)avg_d * MOTION_MM_PER_COUNT + 0.5f * lc_cfg.cell_length_mm;
            lc_in.velocity_mm_s = 0.5f * (Encoder_GetLeftSpeedPPS() + Encoder_GetRightSpeedPPS()) * MOTION_MM_PER_COUNT;
            lc_in.yaw_deg = lc_yaw_valid ? DriveHeading_WrapDeg(yaw_deg - lc_yaw_origin) : 0.0f;
            lc_in.yaw_valid = lc_yaw_valid && imu_ok;
            lc_in.lateral_err_l_mm = 0.0f;
            lc_in.lateral_err_r_mm = 0.0f;
            if (LC_Step(&lc_state, &lc_cfg, &lc_in, &lc_res) && lc_res.correction_valid) {
                lc_ev_round = round_idx;
                lc_ev_leg = leg_id;
                lc_ev_cell = lc_res.cell_index;
                lc_ev_edge = (uint8_t)lc_res.edge_kind;
                lc_ev_side = (uint8_t)lc_res.side_used;
                lc_ev_dx100 = (int32_t)lroundf(lc_res.dx_err_mm * 100.0f);
                lc_ev_cum100 = (int32_t)lroundf(lc_state.cumulative_corr_mm * 100.0f);
                lc_event_pending = 1U;
            }
        }
        if (!mask) {
            if (dw_gyro_fallback && imu_ok) {
                if (!leg_yaw_valid) {
                    leg_target_yaw = yaw_deg;
                    leg_yaw_valid = 1U;
                }
                missing = 0U;
                if (!DW_StepHeading(&pid, &cfg, leg_target_yaw, yaw_deg, gz_dps, dw_heading_kp)) {
                    stop("IMU_INVALID", 0U);
                    return;
                }
            } else {
                if (!missing) { loss_base = pid.base; loss_output = pid.output; }
                if (++missing >= DW_LOSS_TICKS) { stop("WALL_LOST", 1U); return; }
                DW_LossRamp(&pid, loss_base, loss_output, missing);
            }
        } else {
            missing = 0U;
            if (!DW_StepFusion(&pid, &cfg, ir.ema10_adc[IR_WALL_L0], ir.ema10_adc[IR_WALL_R0],
                               center.left, center.right, imu_ok ? gz_dps : 0.0f, DW_DT, mask)) {
                stop("IR_INVALID", 0U);
                return;
            }
            if (mask == 3U && imu_ok && fabsf(pid.error) < 0.08f && fabsf(gz_dps) < 15.0f) {
                if (!leg_yaw_valid) {
                    leg_target_yaw = yaw_deg;
                    leg_yaw_valid = 1U;
                } else {
                    leg_target_yaw = DriveHeading_WrapDeg(
                        leg_target_yaw + 0.04f * DriveHeading_WrapDeg(yaw_deg - leg_target_yaw));
                }
            }
        }
    }
    DriveBase_StepCorridor(&dw_wheels, &DriveWheel_CorridorDefault, &DriveProfile_CorridorDefault,
                           ticks, target_counts, rem, pid.base, pid.output,
                           DW_WHEEL_LIMIT_PPS, DW_WHEEL_MIN_PPS);
#endif
}

void DW_Service(uint32_t now, MPU6050_Handle_t *mpu) {
    dw_mpu = mpu;
#if defined(USE_MPROF_CONTROLLER)
    if(dw_steer_pending){
        uint32_t x=lock();dw_steer_pending=0U;
        uint8_t prev=dw_steer_prev,mask=dw_steer_now,r_id=dw_steer_round,l_id=dw_steer_leg;
        uint32_t ms=dw_steer_ms;
        int32_t u=dw_steer_pps10,y=dw_steer_yaw10;unlock(x);
        BT_Printf("DW,STEER_SWITCH,ms=%lu,round=%u,leg=%u,mask=%u,prev=%u,fusion=%u,u10=%ld,yaw_err10=%ld\r\n",
                  (unsigned long)ms,r_id,l_id,mask&3U,prev&3U,(mask&4U)!=0U,(long)u,(long)y);
    }
#endif
    if (fa_begin_pending) {
        uint8_t r_id, l_id;
        uint16_t l90, r90;
        uint32_t x = lock();
        fa_begin_pending = 0U;
        r_id = round_idx; l_id = leg_id;
        l90 = fa_start_l90; r90 = fa_start_r90;
        unlock(x);
        BT_Printf("DW,FA_BEGIN,round=%u,leg=%u,l90=%u,r90=%u,ref_l90=%u,ref_r90=%u\r\n",
                  (unsigned)r_id, (unsigned)l_id, l90, r90, fa_center.l90, fa_center.r90);
    }

    if (fa_end_pending) {
        uint8_t r_id, l_id, al;
        uint16_t l90, r90, dur;
        int32_t ed, ey;
        const char *why;
        uint32_t x = lock();
        fa_end_pending = 0U;
        r_id = round_idx; l_id = leg_id; al = fa_end_aligned;
        l90 = fa_end_l90; r90 = fa_end_r90; dur=fa_end_ticks;
        ed = fa_end_ed; ey = fa_end_ey; why = fa_end_why;
        unlock(x);
        BT_Printf("DW,FA_END,reason=%s,round=%u,leg=%u,aligned=%u,l90=%u,r90=%u,ed=%ld,ey=%ld,dur_ms=%u\r\n",
                  why ? why : "NONE", (unsigned)r_id, (unsigned)l_id, (unsigned)al,
                  l90, r90, (long)ed, (long)ey, (unsigned)dur);
    }

    if (lc_event_pending) {
        uint8_t r_id, l_id, edge_k, side_m;
        int32_t c_idx, dx100, cum100;
        uint32_t x = lock();
        lc_event_pending = 0U;
        r_id = lc_ev_round; l_id = lc_ev_leg;
        c_idx = lc_ev_cell; edge_k = lc_ev_edge; side_m = lc_ev_side;
        dx100 = lc_ev_dx100; cum100 = lc_ev_cum100;
#if defined(USE_MPROF_CONTROLLER)
        uint8_t reject=dw_lc_reject;uint16_t sl=dw_lc_signal_l,sr=dw_lc_signal_r;
#endif
        unlock(x);
#if defined(USE_MPROF_CONTROLLER)
        if(reject)BT_Printf("DW,LC_REJECT,round=%u,leg=%u,cell=%ld,reason=%u,l=%u,r=%u\r\n",
                            r_id,l_id,(long)c_idx,reject,sl,sr);
        else
#endif
        {
        const char *edge_s = (edge_k == LC_EDGE_POST) ? "POST" :
                             (edge_k == LC_EDGE_WALL) ? "WALL" :
                             (edge_k == LC_EDGE_WALL_ENTER) ? "WALL_ENTER" : "NONE";
        const char *side_s = (side_m == LC_SIDE_BOTH) ? "BOTH" : (side_m == LC_SIDE_LEFT) ? "L" : (side_m == LC_SIDE_RIGHT) ? "R" : "NONE";
        BT_Printf("DW,LC,round=%u,leg=%u,cell=%ld,edge=%s,side=%s,dx100=%ld,cum100=%ld\r\n",
                  (unsigned)r_id, (unsigned)l_id, (long)c_idx, edge_s, side_s, (long)dx100, (long)cum100);
        }
    }

    if (leg_done_pending) {
        uint8_t r_id, l_id;
        int32_t l_dl, l_dr;
        uint32_t x = lock();
        leg_done_pending = 0U;
        r_id = leg_done_round; l_id = leg_done_id;
        l_dl = leg_done_dl; l_dr = leg_done_dr;
        unlock(x);
        BT_Printf("DW,LEG,round=%u,leg=%u,dl=%ld,dr=%ld\r\n",
                  (unsigned)r_id, (unsigned)l_id, (long)l_dl, (long)l_dr);
    }

    if (phase == 1U) {
        if (now - stage_started > 5000U) {
            uint32_t x = lock();
            if (phase == 1U) stop("CAL_TIMEOUT", 0U);
            unlock(x);
            return;
        }
        if (now - last_cal >= 20U && fresh() && ir.scan_count != last_scan) {
            last_cal = now;
            last_scan = ir.scan_count;
            if (ir.ema10_adc[IR_WALL_L0] >= 4090U || ir.ema10_adc[IR_WALL_R0] >= 4090U) {
                uint32_t x = lock();
                if (phase == 1U) stop("CAL_SATURATED", 0U);
                unlock(x);
                return;
            }
            samples[0][n] = ir.ema10_adc[IR_WALL_L0];
            samples[1][n] = ir.ema10_adc[IR_WALL_R0];
            n++;
            BT_Printf("DW,CAL_SAMPLE,ms=%lu,scan=%lu,n=%u,lraw=%u,rraw=%u,l=%u,r=%u,age=%lu,stage=0\r\n",
                      (unsigned long)(now - started), (unsigned long)last_scan, (unsigned)n,
                      ir.raw_adc[IR_WALL_L0], ir.raw_adc[IR_WALL_R0],
                      ir.ema10_adc[IR_WALL_L0], ir.ema10_adc[IR_WALL_R0], (unsigned long)ir.age_us);
            if (n == DW_CAL_SAMPLES) {
                uint16_t med[2] = {0}, p10[2] = {0}, p90[2] = {0};
                uint8_t ok_l = DriveCal_Summarize(samples[0], DW_CAL_SAMPLES, DW_CENTER_MIN_ADC,
                                                  &med[0], &p10[0], &p90[0]);
                uint8_t ok_r = DriveCal_Summarize(samples[1], DW_CAL_SAMPLES, DW_CENTER_MIN_ADC,
                                                  &med[1], &p10[1], &p90[1]);
                uint8_t ok = (ok_l && ok_r) ? 1U : 0U;
                uint8_t gyro_cal_ok = (!ok && dw_gyro_fallback && mpu && mpu->calibrated) ? 1U : 0U;
                if (gyro_cal_ok) ok = 1U;
                /* Session-local thresholds: independent of Mode 1 Flash. */
                uint32_t x = lock();
                if (phase != 1U) { unlock(x); return; }
                if (ok) {
                    if (ok_l && ok_r) {
                        center.left = med[0]; center.right = med[1];
                        thresholds.wall_on_l0 = p10[0] * 2U / 3U; thresholds.wall_off_l0 = p10[0] / 3U;
                        thresholds.wall_on_r0 = p10[1] * 2U / 3U; thresholds.wall_off_r0 = p10[1] / 3U;
                    } else if (ok_l) {
                        center.left = med[0]; center.right = med[0];
                        thresholds.wall_on_l0 = thresholds.wall_on_r0 = p10[0] * 2U / 3U;
                        thresholds.wall_off_l0 = thresholds.wall_off_r0 = p10[0] / 3U;
                    } else if (ok_r) {
                        center.left = med[1]; center.right = med[1];
                        thresholds.wall_on_l0 = thresholds.wall_on_r0 = p10[1] * 2U / 3U;
                        thresholds.wall_off_l0 = thresholds.wall_off_r0 = p10[1] / 3U;
                    } else {
                        center.left = 600U; center.right = 600U;
                        thresholds.wall_on_l0 = thresholds.wall_on_r0 = 4096U;
                        thresholds.wall_off_l0 = thresholds.wall_off_r0 = 4096U;
                    }
                    center_valid = 1U;
                    stage_started = millis();
                    countdown_last = 0U;
                    arm_good_mask = 0xFFU;
                    arm_good_since = stage_started;
                    arm_wait_reported = 0U;
                    phase = 4U;
                } else {
                    stop("CAL_SIGNAL_QUALITY", 0U);
                }
                unlock(x);
                BT_Printf("DW,CAL_RESULT,valid=%u,lr=%u,rr=%u,p10_l=%u,p10_r=%u,p90_l=%u,p90_r=%u,auto_run=%u\r\n",
                          (unsigned)ok, center.left, center.right, p10[0], p10[1], p90[0], p90[1], (unsigned)ok);
                if (ok) BT_Printf("DW,CAL_STAGE,COMPLETE,channels=L0_R0,lr=%u,rr=%u,delay_ms=%lu,action=CLEAR_HANDS\r\n",
                                  center.left, center.right, (unsigned long)DW_ARM_DELAY_MS);
            }
        }
    }

    if (phase == 4U) {
        uint32_t elapsed = millis() - stage_started;
        if (elapsed >= DW_ARM_DELAY_MS) {
            begin_run(millis());
            now = millis();
        } else {
            uint8_t remaining = (uint8_t)((DW_ARM_DELAY_MS - elapsed + 999U) / 1000U);
            if (remaining != countdown_last) {
                countdown_last = remaining;
                BT_Printf("DW,COUNTDOWN,seconds=%u,locked=1\r\n", (unsigned)remaining);
            }
        }
    }

    if (phase == 5U) {
        if (mpu && EncoderOneBox_StartFastPivot(mpu, 180, 1000U)) {
            uint32_t x = lock();
            if (phase == 5U) phase = 6U;
            unlock(x);
        } else if (!mpu || (uint32_t)(now - stage_started) >= 300U) {
            uint32_t x = lock();
            if (phase == 5U) stop("PIVOT_START", 0U);
            unlock(x);
        }
    }

    if (phase == 7U && (uint32_t)(millis() - stage_started) >= DW_SETTLE_MS) {
        (void)arm_leg_run(millis(), 7U, 0);
        now = millis();
    }

    if (phase == 8U && now - last_log >= 50U) {
        FA_Core fp;
        IR_WallSnapshot s;
        int16_t pwm_l, pwm_r;
        uint32_t x = lock();
        fp = fa_pid; s = ir;
        Motor_GetAppliedPairPermille(&pwm_l, &pwm_r);
        unlock(x);
        last_log = now;
        float yaw_deg = 0.0f, gz_dps = 0.0f;
        uint8_t valid = DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps);
        BT_Printf("FA_CSV,ms=%lu,l90_ref=%u,r90_ref=%u,lraw=%u,rraw=%u,l90=%u,r90=%u,ed=%ld,ey=%ld,v=%ld,w=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,aligned=%u,settle=%u,age=%lu,imu=%u,yaw=%ld,gz=%ld\r\n",
                  (unsigned long)(now - started), fa_center.l90, fa_center.r90,
                  s.raw_adc[IR_WALL_L90], s.raw_adc[IR_WALL_R90],
                  s.ema10_adc[IR_WALL_L90], s.ema10_adc[IR_WALL_R90],
                  (long)(fp.err_dist * 10000.0f), (long)(fp.err_yaw * 10000.0f),
                  (long)fp.v_ref, (long)fp.w_ref,
                  (long)fp.left_ref, (long)fp.right_ref,
                  (long)Encoder_GetLeftSpeedPPS(), (long)Encoder_GetRightSpeedPPS(),
                  pwm_l, pwm_r, (unsigned)fp.aligned, (unsigned)fp.settle_ticks,
                  (unsigned long)s.age_us, (unsigned)valid,
                  valid ? (long)(yaw_deg * 100.0f) : 0L,
                  valid ? (long)(gz_dps * 100.0f) : 0L);
    }

    if (phase == 2U && now - last_log >= 50U) {
        DW_Core p;
        IR_WallSnapshot s;
        int32_t l, r;
        uint8_t wl, wr, r_id, l_id;
        int16_t pwm_l, pwm_r;
        uint32_t x = lock();
        p = pid; s = ir; l = dl; r = dr; wl = wall_l; wr = wall_r;
        r_id = round_idx; l_id = leg_id;
        Motor_GetAppliedPairPermille(&pwm_l, &pwm_r);
        unlock(x);
        last_log = now;
        float yaw_deg = 0.0f, gz_dps = 0.0f;
        uint8_t valid = DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps);
        BT_Printf("DW_CSV,ms=%lu,round=%u,leg=%u,lr=%u,rr=%u,lraw=%u,rraw=%u,l=%u,r=%u,e=%ld,p=%ld,i=%ld,d=%ld,u=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,dl=%ld,dr=%ld,wl=%u,wr=%u,age=%lu,imu=%u,yaw=%ld,gz=%ld\r\n",
                  (unsigned long)(now - started), (unsigned)r_id, (unsigned)l_id,
                  center.left, center.right,
                  s.raw_adc[IR_WALL_L0], s.raw_adc[IR_WALL_R0],
                  s.ema10_adc[IR_WALL_L0], s.ema10_adc[IR_WALL_R0],
                  (long)(p.error * 10000), (long)(p.p * 100), (long)(p.i * 100), (long)(p.d * 100), (long)(p.output * 100),
                  (long)p.left, (long)p.right,
                  (long)Encoder_GetLeftSpeedPPS(), (long)Encoder_GetRightSpeedPPS(),
                  pwm_l, pwm_r, (long)l, (long)r, wl, wr, (unsigned long)s.age_us,
                  valid, valid ? (long)(yaw_deg * 100) : 0L, valid ? (long)(gz_dps * 100) : 0L);
    }

    if (result_pending) {
        uint32_t x = lock();
        result_pending = 0U;
        unlock(x);
        BT_Printf("DW,RESULT,reason=%s,ms=%lu,rounds=%u,dl=%ld,dr=%ld,locked=%u\r\n",
                  reason, (unsigned long)(now - started), (unsigned)round_idx,
                  (long)(Encoder_GetLeftCount() - start_l),
                  (long)(Encoder_GetRightCount() - start_r),
                  (unsigned)Motor_OutputsLocked());
    }
}

uint8_t DW_Consume(char c, const ModeMenu *m, uint32_t now,uint8_t resources,uint8_t other_busy) {
    static uint8_t active, count, bad;
    static uint32_t values[11], begin;
    if (c == 'P' || c == 'N' || c == 'K' || c == '?' || c == 'H' || c == 'G') { active = 0U; return 0U; }
    if (c == 'w') {
        active = 1U; count = bad = 0U; begin = now;
        for (unsigned j = 0; j < 11; j++) values[j] = 0U;
        return 1U;
    }
    if (!active) return 0U;
    if (now - begin > 1000U) { active = 0U; return 1U; }
    if (c == ';') {
        active = 0U;
        /* w + 6 digits selects/reads a bank slot, w + 66 digits saves
         * ten existing fields plus explicit slot. Old w36..60 remain RAM only. */
        if(count==6U || count==66U){
            uint32_t profile=values[count==6U?0U:10U];
            if(bad || profile>=DW_PROFILE_COUNT || !selected(m) || phase || result_pending ||
               other_busy || m->stream_running || !Motor_OutputsLocked()){
                BT_SendString("DW,REJECT,reason=PROFILE_GUARD\r\n");return 1U;
            }
            dw_profile_request((uint8_t)profile,count==66U?values:0,resources);return 1U;
        }
        float kg = (count >= 48U) ? (values[7] / 100.f) : cfg.kg;
        DW_Config next = { values[0] / 100.f, values[1] / 100.f, values[2] / 100.f,
                           (float)values[3], (uint16_t)values[4], (uint8_t)values[5], kg };
        uint8_t rounds = (count >= 42U) ? (uint8_t)values[6] : 1U;
        uint8_t front_align = (count >= 54U) ? (uint8_t)values[8] : dw_front_align;
        uint8_t gyro_fb = (count == 60U) ? (uint8_t)values[9] : dw_gyro_fallback;
        if (!bad && (count == 36U || count == 42U || count == 48U || count == 54U || count == 60U) &&
            selected(m) && !phase && !result_pending &&
            Motor_OutputsLocked() && values[4] >= DW_SPEED_MIN_PPS && values[4] <= DW_SPEED_MAX_PPS &&
            values[5] <= 15U && rounds >= 1U && rounds <= DW_MAX_ROUNDS &&
            front_align <= 1U && gyro_fb <= 1U && DW_ConfigValid(&next)) {
            cfg = next;
            dw_rounds = rounds;
            dw_front_align = front_align;
            dw_gyro_fallback = gyro_fb;
            dw_flash_verified=0U;dw_report_values();
        } else {
            BT_SendString("DW,REJECT,reason=CONFIG\r\n");
        }
    } else if (c >= '0' && c <= '9' && count < 66U) {
        values[count / 6U] = values[count / 6U] * 10U + (uint32_t)(c - '0');
        count++;
    } else {
        bad = 1U;
    }
    return 1U;
}
#endif
