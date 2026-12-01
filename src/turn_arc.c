#if defined(MODE_MENU_ONLY)
#include "turn_arc.h"
#include "turn_arc_core.h"
#include "drive_base.h"
#include "double_wall.h"
#include "front_align.h"
#include "diag_straight.h"
#include "encoder_onebox.h"
#include "mode_test_resources.h"
#include "control.h"
#include "encoder.h"
#include "motor.h"
#include "board.h"
#include "system_timer.h"
#include "bt_debug.h"
#include "stm32f4xx.h"
#include <math.h>
#include <string.h>

static TurnArc_Config cfg;
static uint8_t cfg_init;
static TurnArc_State arc;
static DriveWheel_Pair ta_wheels;
static MPU6050_Handle_t *ta_mpu = 0;

static volatile uint8_t phase; /* 0 idle, 2 driving, 3 braking */
static volatile uint8_t key_latch, result_pending;
static const char *reason;
static uint32_t started, lease, ticks, last_log;
static int32_t start_l, start_r, last_l, last_r, dl, dr;
static uint16_t stall_l, stall_r;

static uint32_t lock(void) { uint32_t x = __get_PRIMASK(); __disable_irq(); return x; }
static void unlock(uint32_t x) { if (!x) __enable_irq(); }

static void ensure_cfg(void)
{
    if (!cfg_init) {
        TurnArc_GetPreset(TURN_ARC_SS90E, 1, &cfg);
        cfg_init = 1U;
    }
}

uint8_t TA_Busy(void) { return phase != 0U; }

static uint8_t selected(const ModeMenu *m)
{
    return m && m->page == MODE_MENU_PAGE_TURN &&
           m->active_encoder_option < MODE_MENU_TURN_DIAG;
}

void TA_SelectPreset(uint8_t kind)
{
    uint32_t x = lock();
    ensure_cfg();
    if (!phase && kind < TURN_ARC_KIND_COUNT && cfg.kind != kind) {
        TurnArc_GetPreset(kind, cfg.dir, &cfg);
    }
    unlock(x);
}

void TA_Report(void)
{
    ensure_cfg();
    BT_Printf("TURN,VALUES,kind=%u,name=%s,dir=%d,speed10=%u,max_w10=%u,alpha=%u,entry10=%u,exit10=%u,akp100=%u,gkp100=%u,hkp100=%u,max_pwm=%u,busy=%u\r\n",
              (unsigned)cfg.kind, TurnArc_KindName(cfg.kind), (int)cfg.dir,
              (unsigned)(cfg.speed_mm_s * 10.0f + 0.5f),
              (unsigned)(cfg.max_w_dps * 10.0f + 0.5f),
              (unsigned)(cfg.alpha_dps2 + 0.5f),
              (unsigned)(cfg.entry_mm * 10.0f + 0.5f),
              (unsigned)(cfg.exit_mm * 10.0f + 0.5f),
              (unsigned)(cfg.angle_kp * 100.0f + 0.5f),
              (unsigned)(cfg.gyro_rate_kp * 100.0f + 0.5f),
              (unsigned)(cfg.heading_kp * 100.0f + 0.5f),
              (unsigned)cfg.max_pwm, (unsigned)phase);
}

static void stop(const char *why, uint8_t brake)
{
    reason = why;
    arc.phase = TURN_ARC_PHASE_IDLE;
    arc.v_ref_mm_s = 0.0f;
    arc.w_target_dps = 0.0f;
    arc.w_cmd_dps = 0.0f;
    arc.left_ref_pps = 0.0f;
    arc.right_ref_pps = 0.0f;
    DriveBase_ResetWheels(&ta_wheels);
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

void TA_Abort(void)
{
    uint32_t x = lock();
    if (phase) stop("STOP", 0U);
    unlock(x);
}

void TA_Ping(void)
{
    uint32_t x = lock();
    lease = millis();
    unlock(x);
}

uint8_t TA_SuppressKey(void)
{
    if (!key_latch) return 0U;
    if (!Board_ButtonPressed()) key_latch = 0U;
    return 1U;
}

void TA_Start(const ModeMenu *menu, uint8_t resources, uint32_t now)
{
    ensure_cfg();
    if (!selected(menu) || phase || result_pending ||
        EncoderOneBox_IsRunning() || DW_Busy() || FA_Busy() || DIAG_Busy() ||
        !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() ||
        !Control_IsRunning() ||
        resources != (TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR) ||
        !TurnArc_ConfigValid(&cfg)) {
        BT_SendString("TURN,REJECT,reason=NOT_IDLE_OR_CONFIG\r\n");
        return;
    }

    float yaw_deg = 0.0f, gz_dps = 0.0f;
    if (!ta_mpu || !ta_mpu->calibrated || !DriveBase_ReadIMU(ta_mpu, &yaw_deg, &gz_dps)) {
        BT_SendString("TURN,REJECT,reason=MPU_NOT_READY\r\n");
        return;
    }
    if (fabsf(gz_dps) > 3.0f) {
        BT_SendString("TURN,REJECT,reason=MPU_NOT_STILL\r\n");
        return;
    }

    uint32_t x = lock();
    if (cfg.kind != menu->active_encoder_option) {
        TurnArc_GetPreset(menu->active_encoder_option, cfg.dir, &cfg);
    }
    if (!Motor_OneBoxUnlockOutputs()) {
        unlock(x);
        BT_SendString("TURN,REJECT,reason=MOTOR_UNLOCK_FAILED\r\n");
        return;
    }
    DriveBase_ResetWheels(&ta_wheels);
    TurnArc_Start(&arc, &cfg, yaw_deg);
    start_l = last_l = Encoder_GetLeftCount();
    start_r = last_r = Encoder_GetRightCount();
    dl = dr = 0;
    stall_l = stall_r = 0U;
    started = lease = last_log = now;
    ticks = 0U;
    phase = 2U;
    unlock(x);

    BT_Printf("TURN,START,kind=%u,name=%s,dir=%d,speed_mm_s=%u,max_w_dps=%u,alpha_dps2=%u,entry_mm=%u,exit_mm=%u,target_deg=%d,max_pwm=%u\r\n",
              (unsigned)cfg.kind, TurnArc_KindName(cfg.kind), (int)cfg.dir,
              (unsigned)(cfg.speed_mm_s + 0.5f), (unsigned)(cfg.max_w_dps + 0.5f),
              (unsigned)(cfg.alpha_dps2 + 0.5f), (unsigned)(cfg.entry_mm + 0.5f),
              (unsigned)(cfg.exit_mm + 0.5f), (int)arc.target_angle_deg,
              (unsigned)cfg.max_pwm);
}

void TA_Tick(void)
{
    if (!phase) return;
    if (Board_ButtonPressed()) { key_latch = 1U; stop("KEY", 0U); return; }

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

    float yaw_deg = 0.0f, gz_dps = 0.0f;
    if (!DriveBase_ReadIMU(ta_mpu, &yaw_deg, &gz_dps)) { stop("MPU_STALE", 1U); return; }

    int32_t l = Encoder_GetLeftCount();
    int32_t r = Encoder_GetRightCount();
    dl = l - start_l;
    dr = r - start_r;
    stall_l = (fabsf(arc.left_ref_pps) >= 180.0f && l == last_l) ? (stall_l + 1U) : 0U;
    stall_r = (fabsf(arc.right_ref_pps) >= 180.0f && r == last_r) ? (stall_r + 1U) : 0U;
    last_l = l;
    last_r = r;
    if (stall_l >= ONEBOX_STALL_TICKS || stall_r >= ONEBOX_STALL_TICKS) { stop("STALL", 0U); return; }

    float dist_mm = 0.5f * (float)(dl + dr) / TURN_ARC_COUNTS_PER_MM;
    if (!TurnArc_Step(&arc, &cfg, dist_mm, yaw_deg, gz_dps, TURN_ARC_DT_S)) {
        stop("MATH_FAULT", 0U);
        return;
    }
    if (arc.timed_out) {
        stop("TIMEOUT", 1U);
        return;
    }
    if (arc.done) {
        stop("DONE", 1U);
        return;
    }

    DriveWheel_Config wcfg = DriveWheel_CorridorDefault;
    wcfg.max_pwm = (float)cfg.max_pwm;
    int16_t pwm_l = 0, pwm_r = 0;
    DriveWheel_StepSigned(&ta_wheels, &wcfg,
                          arc.left_ref_pps, arc.right_ref_pps,
                          Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                          &pwm_l, &pwm_r);
    Motor_SetPairPermille(pwm_l, pwm_r);
}

void TA_Service(uint32_t now, MPU6050_Handle_t *mpu)
{
    ta_mpu = mpu;
    ensure_cfg();

    if (phase == 2U && (uint32_t)(now - last_log) >= 20U) {
        TurnArc_State st;
        int32_t l, r;
        int16_t pwm_l = 0, pwm_r = 0;
        uint32_t x = lock();
        st = arc;
        l = dl; r = dr;
        Motor_GetAppliedPairPermille(&pwm_l, &pwm_r);
        unlock(x);
        last_log = now;

        float yaw_deg = 0.0f, gz_dps = 0.0f;
        uint8_t valid = DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps);
        int32_t dist10 = (int32_t)(5.0f * (float)(l + r) / TURN_ARC_COUNTS_PER_MM);
        BT_Printf("TURN_CSV,ms=%lu,kind=%u,dir=%d,phase=%u,target_cd=%ld,yaw_cd=%ld,err_cd=%ld,gz_cd=%ld,dist10=%ld,v10=%ld,w10=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,dl=%ld,dr=%ld,imu=%u\r\n",
                  (unsigned long)(now - started), (unsigned)cfg.kind, (int)cfg.dir,
                  (unsigned)st.phase,
                  (long)(st.target_angle_deg * 100.0f),
                  (long)(st.rel_yaw_deg * 100.0f),
                  (long)(st.angle_error_deg * 100.0f),
                  valid ? (long)(gz_dps * 100.0f) : 0L,
                  (long)dist10,
                  (long)(st.v_ref_mm_s * 10.0f),
                  (long)(st.w_cmd_dps * 10.0f),
                  (long)st.left_ref_pps, (long)st.right_ref_pps,
                  (long)Encoder_GetLeftSpeedPPS(), (long)Encoder_GetRightSpeedPPS(),
                  pwm_l, pwm_r, (long)l, (long)r, (unsigned)valid);
    }

    if (result_pending) {
        TurnArc_State st;
        const char *why;
        int32_t l, r;
        uint32_t x = lock();
        result_pending = 0U;
        st = arc;
        why = reason;
        l = Encoder_GetLeftCount() - start_l;
        r = Encoder_GetRightCount() - start_r;
        unlock(x);
        int32_t dist10 = (int32_t)(5.0f * (float)(l + r) / TURN_ARC_COUNTS_PER_MM);
        BT_Printf("TURN,RESULT,reason=%s,kind=%u,name=%s,dir=%d,ms=%lu,yaw_cd=%ld,target_cd=%ld,err_cd=%ld,dist10=%ld,dl=%ld,dr=%ld,locked=%u\r\n",
                  why ? why : "NONE", (unsigned)cfg.kind, TurnArc_KindName(cfg.kind), (int)cfg.dir,
                  (unsigned long)(now - started),
                  (long)(st.rel_yaw_deg * 100.0f),
                  (long)(st.target_angle_deg * 100.0f),
                  (long)(st.angle_error_deg * 100.0f),
                  (long)dist10, (long)l, (long)r, (unsigned)Motor_OutputsLocked());
    }
}

uint8_t TA_Consume(char c, const ModeMenu *m, uint32_t now)
{
    /* Protocol: 'a' + 11 x 6-digit unsigned ints + ';' (66 digits total)
     * slots: [0]kind, [1]dir(1=L,0=R), [2]speed*10, [3]max_w*10, [4]alpha,
     *        [5]entry*10, [6]exit*10, [7]angle_kp*100, [8]gyro_kp*100,
     *        [9]heading_kp*100, [10]max_pwm */
    static uint8_t active, count, bad;
    static uint32_t values[11], begin;
    ensure_cfg();
    if (c == 'P' || c == 'N' || c == 'K' || c == '?' || c == 'H' || c == 'G') { active = 0U; return 0U; }
    if (c == 'a') {
        active = 1U; count = bad = 0U; begin = now;
        for (unsigned j = 0U; j < 11U; j++) values[j] = 0U;
        return 1U;
    }
    if (!active) return 0U;
    if ((uint32_t)(now - begin) > 1000U) { active = 0U; return 1U; }
    if (c == ';') {
        active = 0U;
        TurnArc_Config next = {
            (uint8_t)values[0],
            (values[1] != 0U) ? 1 : -1,
            values[2] / 10.0f,
            values[3] / 10.0f,
            (float)values[4],
            values[5] / 10.0f,
            values[6] / 10.0f,
            values[7] / 100.0f,
            values[8] / 100.0f,
            values[9] / 100.0f,
            (uint16_t)values[10]
        };
        if (!bad && count == 66U && selected(m) && !phase && !result_pending &&
            Motor_OutputsLocked() && TurnArc_ConfigValid(&next)) {
            cfg = next;
            TA_Report();
        } else {
            BT_SendString("TURN,REJECT,reason=CONFIG\r\n");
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
