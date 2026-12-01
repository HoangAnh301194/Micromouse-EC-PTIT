#if defined(MODE_MENU_ONLY)
#include "diag_straight.h"
#include "drive_base.h"
#include "double_wall.h"
#include "front_align.h"
#include "turn_arc.h"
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

#define DIAG_HALF_CELL_SCALE 0.70710678f
#define DIAG_WHEEL_LIMIT_PPS 8000.0f
#define DIAG_WHEEL_MIN_PPS   200.0f
#define DIAG_MAX_PWM         1000
#define DIAG_BRAKE_TICKS     100U

typedef struct {
    uint8_t half_cells;
    uint16_t speed_pps;
    float heading_kp;
    float gyro_kd;
    float cap_pps;
    uint8_t post_en;
    uint16_t post_th;
    float post_kp;
} Diag_Config;

static Diag_Config cfg = {
    2U,      /* 2 half-cells = 1 full diagonal cell (~254.6 mm) */
    5500U,   /* speed_pps */
    45.0f,   /* heading_kp (PPS/deg) */
    5.0f,    /* gyro_kd (PPS/(deg/s)) */
    2500.0f, /* cap_pps */
    0U,      /* post_en: 0 = pure MPU+Encoder, 1 = + L45/R45 post avoidance */
    350U,    /* post_th (ADC) */
    1.50f    /* post_kp (PPS/ADC) */
};

static DriveWheel_Pair diag_wheels;
static MPU6050_Handle_t *diag_mpu = 0;

static volatile uint8_t phase; /* 0 idle, 2 driving, 3 braking */
static volatile uint8_t key_latch, result_pending;
static const char *reason;
static uint32_t started, lease, ticks, timeout, last_log;
static int32_t start_l, start_r, last_l, last_r, dl, dr, target_counts;
static uint16_t stall_l, stall_r;
static float start_yaw, last_yaw_err, last_steer_h, last_steer_p, last_steer_u;
static float last_ref_l, last_ref_r;
static uint16_t last_l45, last_r45;

static uint32_t lock(void) { uint32_t x = __get_PRIMASK(); __disable_irq(); return x; }
static void unlock(uint32_t x) { if (!x) __enable_irq(); }

static float clamp_f(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint8_t cfg_valid(const Diag_Config *c)
{
    return c && c->half_cells >= 1U && c->half_cells <= 20U &&
           c->speed_pps >= 357U && c->speed_pps <= 8000U &&
           isfinite(c->heading_kp) && c->heading_kp >= 0.0f && c->heading_kp <= 200.0f &&
           isfinite(c->gyro_kd) && c->gyro_kd >= 0.0f && c->gyro_kd <= 30.0f &&
           isfinite(c->cap_pps) && c->cap_pps >= 0.0f && c->cap_pps <= 3500.0f &&
           c->post_en <= 1U && c->post_th >= 50U && c->post_th <= 3800U &&
           isfinite(c->post_kp) && c->post_kp >= 0.0f && c->post_kp <= 20.0f;
}

static uint8_t selected(const ModeMenu *m)
{
    return m && m->page == MODE_MENU_PAGE_TURN &&
           m->active_encoder_option == MODE_MENU_TURN_DIAG;
}

uint8_t DIAG_Busy(void) { return phase != 0U; }

void DIAG_Report(void)
{
    BT_Printf("DIAG,VALUES,hcells=%u,speed_pps=%u,hkp100=%u,gkd100=%u,cap=%u,post_en=%u,post_th=%u,pkp100=%u,busy=%u\r\n",
              (unsigned)cfg.half_cells, (unsigned)cfg.speed_pps,
              (unsigned)(cfg.heading_kp * 100.0f + 0.5f),
              (unsigned)(cfg.gyro_kd * 100.0f + 0.5f),
              (unsigned)(cfg.cap_pps + 0.5f),
              (unsigned)cfg.post_en, (unsigned)cfg.post_th,
              (unsigned)(cfg.post_kp * 100.0f + 0.5f),
              (unsigned)phase);
}

static void stop(const char *why, uint8_t brake)
{
    reason = why;
    last_ref_l = 0.0f;
    last_ref_r = 0.0f;
    DriveBase_ResetWheels(&diag_wheels);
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

void DIAG_Abort(void)
{
    uint32_t x = lock();
    if (phase) stop("STOP", 0U);
    unlock(x);
}

void DIAG_Ping(void)
{
    uint32_t x = lock();
    lease = millis();
    unlock(x);
}

uint8_t DIAG_SuppressKey(void)
{
    if (!key_latch) return 0U;
    if (!Board_ButtonPressed()) key_latch = 0U;
    return 1U;
}

void DIAG_Start(const ModeMenu *menu, uint8_t resources, uint32_t now)
{
    uint8_t want_res = TEST_RES_IR | TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR;
    if (!selected(menu) || phase || result_pending ||
        EncoderOneBox_IsRunning() || DW_Busy() || FA_Busy() || TA_Busy() ||
        !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() ||
        !Control_IsRunning() || resources != want_res || !cfg_valid(&cfg)) {
        BT_SendString("DIAG,REJECT,reason=NOT_IDLE_OR_CONFIG\r\n");
        return;
    }

    float yaw_deg = 0.0f, gz_dps = 0.0f;
    if (!diag_mpu || !diag_mpu->calibrated || !DriveBase_ReadIMU(diag_mpu, &yaw_deg, &gz_dps)) {
        BT_SendString("DIAG,REJECT,reason=MPU_NOT_READY\r\n");
        return;
    }
    if (fabsf(gz_dps) > 3.0f) {
        BT_SendString("DIAG,REJECT,reason=MPU_NOT_STILL\r\n");
        return;
    }

    if (cfg.post_en) {
        IR_WallSnapshot ir_snap = {0};
        if (Control_GetWallIRSnapshot(&ir_snap) != IR_WALL_VALID) {
            BT_SendString("DIAG,REJECT,reason=IR_NOT_READY\r\n");
            return;
        }
    }

    int32_t tgt = (int32_t)((float)ONEBOX_TARGET_L * DIAG_HALF_CELL_SCALE * (float)cfg.half_cells + 0.5f);
    if (tgt < 100L) tgt = 100L;

    uint32_t x = lock();
    if (!Motor_OneBoxUnlockOutputs()) {
        unlock(x);
        BT_SendString("DIAG,REJECT,reason=MOTOR_UNLOCK_FAILED\r\n");
        return;
    }
    DriveBase_ResetWheels(&diag_wheels);
    start_l = last_l = Encoder_GetLeftCount();
    start_r = last_r = Encoder_GetRightCount();
    dl = dr = 0;
    target_counts = tgt;
    start_yaw = yaw_deg;
    last_yaw_err = last_steer_h = last_steer_p = last_steer_u = 0.0f;
    last_ref_l = last_ref_r = 0.0f;
    last_l45 = last_r45 = 0U;
    stall_l = stall_r = 0U;
    started = lease = last_log = now;
    ticks = 0U;
    timeout = 4000U + (uint32_t)(2L * tgt * 1000L) / (uint32_t)cfg.speed_pps;
    phase = 2U;
    unlock(x);

    unsigned target_mm = (unsigned)((float)cfg.half_cells * 180.0f * DIAG_HALF_CELL_SCALE + 0.5f);
    BT_Printf("DIAG,START,hcells=%u,speed_pps=%u,target_counts=%ld,target_mm=%u,post_en=%u,post_th=%u,pwm_max=%d\r\n",
              (unsigned)cfg.half_cells, (unsigned)cfg.speed_pps, (long)tgt, target_mm,
              (unsigned)cfg.post_en, (unsigned)cfg.post_th, (int)DIAG_MAX_PWM);
}

void DIAG_Tick(void)
{
    if (!phase) return;
    if (Board_ButtonPressed()) { key_latch = 1U; stop("KEY", 0U); return; }
    if (phase == 3U) {
        if (++ticks >= DIAG_BRAKE_TICKS) {
            Motor_LockOutputs();
            phase = 0U;
            result_pending = 1U;
        }
        return;
    }
    if (Board_GetClockFault() || Motor_OutputsLocked()) { stop("MOTOR", 0U); return; }
    if ((uint32_t)(millis() - lease) >= ONEBOX_LEASE_TICKS) { stop("HOST_LOST", 0U); return; }
    if (++ticks >= timeout) { stop("TIMEOUT", 0U); return; }

    float yaw_deg = 0.0f, gz_dps = 0.0f;
    if (!DriveBase_ReadIMU(diag_mpu, &yaw_deg, &gz_dps)) { stop("MPU_STALE", 1U); return; }

    int32_t l = Encoder_GetLeftCount(), r = Encoder_GetRightCount();
    dl = l - start_l;
    dr = r - start_r;
    stall_l = (l == last_l) ? (uint16_t)(stall_l + 1U) : 0U;
    stall_r = (r == last_r) ? (uint16_t)(stall_r + 1U) : 0U;
    last_l = l;
    last_r = r;
    if (dl < -30 || dr < -30) { stop("ENCODER", 0U); return; }
    if (stall_l >= ONEBOX_STALL_TICKS || stall_r >= ONEBOX_STALL_TICKS) { stop("STALL", 0U); return; }

    int32_t avg_d = (dl + dr) / 2;
    int32_t rem = target_counts - avg_d;
    if (avg_d >= target_counts) {
        stop("DONE", 1U);
        return;
    }

    float cap = clamp_f(cfg.cap_pps, 0.0f, 0.55f * (float)cfg.speed_pps);
    float yaw_err = DriveHeading_WrapDeg(yaw_deg - start_yaw);
    if (fabsf(yaw_err) > 35.0f) { stop("YAW_DEV", 1U); return; }

    float steer_h = (cap > 0.0f)
                        ? DriveHeading_Steer(start_yaw, yaw_deg, gz_dps, cfg.heading_kp, cfg.gyro_kd, cap)
                        : 0.0f;
    float steer_p = 0.0f;
    IR_WallSnapshot ir_snap = {0};
    if (Control_GetWallIRSnapshot(&ir_snap) == IR_WALL_VALID) {
        last_l45 = ir_snap.ema10_adc[IR_WALL_L45];
        last_r45 = ir_snap.ema10_adc[IR_WALL_R45];
        if (cfg.post_en && cap > 0.0f) {
            steer_p = DriveDiag_PostSteer(last_l45, last_r45, cfg.post_th, cfg.post_th,
                                          cfg.post_kp, cap * 0.5f);
        }
    }
    float steer_u = clamp_f(steer_h + steer_p, -cap, cap);
    last_yaw_err = yaw_err;
    last_steer_h = steer_h;
    last_steer_p = steer_p;
    last_steer_u = steer_u;

    float scale = DriveProfile_Ramp(&DriveProfile_CorridorDefault, ticks, target_counts, rem, (float)cfg.speed_pps);
    DriveBase_DesaturateDiff((float)cfg.speed_pps * scale, steer_u * scale,
                             DIAG_WHEEL_LIMIT_PPS, DIAG_WHEEL_MIN_PPS * scale,
                             &last_ref_l, &last_ref_r);
    DriveBase_StepForward(&diag_wheels, &DriveWheel_CorridorDefault, last_ref_l, last_ref_r);
}

void DIAG_Service(uint32_t now, MPU6050_Handle_t *mpu)
{
    diag_mpu = mpu;

    if (phase == 2U && (uint32_t)(now - last_log) >= 20U) {
        int32_t l, r, rem;
        int16_t pwm_l = 0, pwm_r = 0;
        float err, sh, sp, su, rl, rr;
        uint16_t l45, r45;
        uint32_t x = lock();
        l = dl; r = dr;
        rem = target_counts - (l + r) / 2;
        err = last_yaw_err; sh = last_steer_h; sp = last_steer_p; su = last_steer_u;
        rl = last_ref_l; rr = last_ref_r;
        l45 = last_l45; r45 = last_r45;
        Motor_GetAppliedPairPermille(&pwm_l, &pwm_r);
        unlock(x);
        last_log = now;

        float yaw_deg = 0.0f, gz_dps = 0.0f;
        uint8_t valid = DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps);
        float rel_yaw = valid ? DriveHeading_WrapDeg(yaw_deg - start_yaw) : err;
        BT_Printf("DIAG_CSV,ms=%lu,hcells=%u,yaw_cd=%ld,err_cd=%ld,gz_cd=%ld,l45=%u,r45=%u,steer_h=%ld,steer_p=%ld,u=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,dl=%ld,dr=%ld,rem=%ld,imu=%u\r\n",
                  (unsigned long)(now - started), (unsigned)cfg.half_cells,
                  (long)(rel_yaw * 100.0f), (long)(err * 100.0f),
                  valid ? (long)(gz_dps * 100.0f) : 0L,
                  (unsigned)l45, (unsigned)r45,
                  (long)sh, (long)sp, (long)su,
                  (long)rl, (long)rr,
                  (long)Encoder_GetLeftSpeedPPS(), (long)Encoder_GetRightSpeedPPS(),
                  pwm_l, pwm_r, (long)l, (long)r, (long)rem, (unsigned)valid);
    }

    if (result_pending) {
        int32_t l, r, tgt;
        const char *why;
        float err;
        uint32_t x = lock();
        result_pending = 0U;
        l = Encoder_GetLeftCount() - start_l;
        r = Encoder_GetRightCount() - start_r;
        tgt = target_counts;
        why = reason;
        err = last_yaw_err;
        unlock(x);

        float yaw_deg = 0.0f, gz_dps = 0.0f;
        if (DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps)) {
            err = DriveHeading_WrapDeg(yaw_deg - start_yaw);
        }
        BT_Printf("DIAG,RESULT,reason=%s,ms=%lu,hcells=%u,err_cd=%ld,dl=%ld,dr=%ld,target=%ld,locked=%u\r\n",
                  why ? why : "NONE", (unsigned long)(now - started),
                  (unsigned)cfg.half_cells, (long)(err * 100.0f),
                  (long)l, (long)r, (long)tgt, (unsigned)Motor_OutputsLocked());
    }
}

uint8_t DIAG_Consume(char c, const ModeMenu *m, uint32_t now)
{
    /* Protocol: 'd' + 8 x 6-digit unsigned ints + ';' (48 digits total)
     * slots: [0]half_cells, [1]speed_pps, [2]hkp100, [3]gkd100,
     *        [4]cap_pps, [5]post_en, [6]post_th, [7]pkp100 */
    static uint8_t active, count, bad;
    static uint32_t values[8], begin;
    if (c == 'P' || c == 'N' || c == 'K' || c == '?' || c == 'H' || c == 'G') { active = 0U; return 0U; }
    if (c == 'd') {
        active = 1U; count = bad = 0U; begin = now;
        for (unsigned j = 0U; j < 8U; j++) values[j] = 0U;
        return 1U;
    }
    if (!active) return 0U;
    if ((uint32_t)(now - begin) > 1000U) { active = 0U; return 1U; }
    if (c == ';') {
        active = 0U;
        if (!bad && count == 48U && selected(m) && !phase && !result_pending && Motor_OutputsLocked()) {
            Diag_Config next;
            next.half_cells = (uint8_t)values[0];
            next.speed_pps = (uint16_t)values[1];
            next.heading_kp = (float)values[2] / 100.0f;
            next.gyro_kd = (float)values[3] / 100.0f;
            next.cap_pps = (float)values[4];
            next.post_en = (uint8_t)values[5];
            next.post_th = (uint16_t)values[6];
            next.post_kp = (float)values[7] / 100.0f;
            if (cfg_valid(&next)) {
                cfg = next;
                DIAG_Report();
                return 1U;
            }
        }
        BT_SendString("DIAG,REJECT,reason=CONFIG\r\n");
    } else if (c >= '0' && c <= '9' && count < 48U) {
        values[count / 6U] = values[count / 6U] * 10U + (uint32_t)(c - '0');
        count++;
    } else {
        bad = 1U;
    }
    return 1U;
}
#endif
