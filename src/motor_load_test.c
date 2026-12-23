#include "motor_load_test.h"
#if defined(MODE_MENU_ONLY)
#include <math.h>
#include <stdio.h>
#include "board.h"
#include "bt_debug.h"
#include "encoder.h"
#include "encoder_onebox.h"
#include "encoder_onebox_core.h"
#include "inverse_dynamics_ctrl.h"
#include "ir_sensor.h"
#include "mode_test_resources.h"
#include "motion_profile_ctrl.h"
#include "motion_profiles.h"
#include "motor.h"
#include "system_timer.h"
#include "vm_comp.h"
#include "stm32f4xx.h"

#define MTEST_MODE_PWM_STEP       0U
#define MTEST_MODE_SPEED_PID      1U
#define MTEST_MODE_PWM_RAMP       2U
#define MTEST_MODE_PID_TRANSITION 3U
#define MTEST_MODE_PWM_UPDOWN     4U
#define MTEST_MODE_STRAIGHT_HOLD  5U
/* 1 kHz RAM-buffered high-rate modes (dumped after motor stops) */
#define MTEST_MODE_HR_BASE        10U
#define MTEST_MODE_HR_STEP_COAST  10U
#define MTEST_MODE_HR_REVERSE     11U
#define MTEST_MODE_HR_PID_TRANS   12U
#define MTEST_MODE_HR_PWM_UPDOWN  13U
#define MTEST_MODE_HR_STAIR       14U
#define MTEST_MODE_HR_SHORT_BRAKE 15U
#define MTEST_MODE_HR_INVDYN      16U
#define MTEST_MODE_HR_MPROF       17U
#define MTEST_MODE_HR_CHAIN       18U
#define MTEST_MODE_HR_MAX         18U
#define MTEST_HR_CAP              1200U

#define MTEST_MIN_DUR_MS          200U
#define MTEST_MAX_DUR_MS          4000U
#define MTEST_MAX_RAMP_MS         2000U
#define MTEST_MAX_PWM_PM          1000L   /* Full 100% MAX PWM */
#define MTEST_MAX_PPS             20000L  /* Covers full 100% MAX speed + margin */
#define MTEST_MAX_TARGET_COUNTS   8000L
#define MTEST_MIN_ACCEL_PPS2      500U
#define MTEST_MAX_ACCEL_PPS2      35000U
#define MTEST_STRAIGHT_TIMEOUT_MS 3800U
#define MTEST_STALL_TICKS         600U
#define MTEST_LEASE_TICKS         1500U
#define MTEST_SAMPLE_PERIOD       10U     /* 100 Hz telemetry */
#define MTEST_QUEUE_CAP           64U

typedef struct {
    uint16_t t_ms;
    int16_t pwm_l;
    int16_t pwm_r;
    int32_t pps_l;
    int32_t pps_r;
    int32_t cnt_l;
    int32_t cnt_r;
    int32_t ref_l;
    int32_t ref_r;
    int16_t yaw_cd;
    uint16_t vbat_mv;
} MTestSample;

typedef struct {
    uint16_t t_ms;
    int16_t pwm_l;
    int16_t pwm_r;
    int16_t pps_l;
    int16_t pps_r;
    int32_t cnt_l;
    int32_t cnt_r;
    int16_t ref_l;
    int16_t ref_r;
    int16_t yaw_cd;
    uint16_t vbat_mv;
} MTestHRSample;

static MTestHRSample hr_buf[MTEST_HR_CAP];
static volatile uint16_t hr_count = 0U;
static volatile uint16_t hr_dump_idx = 0U;
static volatile uint8_t hr_dumping = 0U;
static volatile uint8_t hr_coasting = 0U;

static MPU6050_Handle_t *mtest_mpu = 0;
static volatile uint8_t active = 0U;
static volatile uint8_t done_pending = 0U;
static volatile uint8_t start_pending = 0U;
static volatile uint8_t test_mode = 0U;
static volatile uint8_t test_wheel = 0U; /* Modes 0..4: 0=both,1=L,2=R; Mode 5: 1=MPU+Enc,0=Enc */
static volatile int32_t target_l = 0;
static volatile int32_t target_r = 0;
static volatile uint16_t dur_ms = 1000U;
static volatile uint16_t ramp_ms = 0U;
static volatile uint16_t tick_ms = 0U;
static volatile uint16_t host_age_ms = 0U;
static volatile uint16_t stall_ticks_l = 0U;
static volatile uint16_t stall_ticks_r = 0U;
static volatile int32_t start_cnt_l = 0;
static volatile int32_t start_cnt_r = 0;
static volatile int32_t last_cnt_l = 0;
static volatile int32_t last_cnt_r = 0;
static volatile uint8_t end_reason = 0U; /* 1=DONE,2=STOP,3=STALL,4=HOST_LOST,5=MOTOR,6=IMU,7=TIMEOUT */

/* Mode 5 Straight Position + MPU Heading Hold state */
static float prev_yaw_deg = 0.0f;
static float rel_yaw_deg = 0.0f;
static float straight_v_ref = 0.0f;
static uint8_t straight_settle = 0U;
static uint16_t settle_ok_ticks = 0U;
static uint16_t settle_total_ticks = 0U;

/* Summary metrics */
static volatile int32_t peak_pps_l = 0;
static volatile int32_t peak_pps_r = 0;
static volatile int64_t steady_sum_l = 0;
static volatile int64_t steady_sum_r = 0;
static volatile uint16_t steady_n = 0U;
static volatile int16_t rise_ms_l = -1;
static volatile int16_t rise_ms_r = -1;
static volatile int32_t end_cnt_l = 0;
static volatile int32_t end_cnt_r = 0;
static volatile int16_t max_abs_yaw_cd = 0;
static volatile int16_t end_yaw_cd = 0;
static volatile uint16_t last_vbat_mv = 0U;
static volatile uint16_t min_vbat_mv = 0U;

static OneBoxSpeedPid pid_l;
static OneBoxSpeedPid pid_r;
static VMCompState inv_vm;
static InvDynState inv_ctrl;
static MProfState mprof_ctrl;
static float inv_v_ref_m_s = 0.0f;
static float inv_w_ref_rad_s = 0.0f;
static volatile uint8_t hr_compact = 0U;
static volatile uint8_t hr_stride = 1U;
static uint8_t chain_step = 0U;
static uint8_t chain_pattern = 0U;
static uint8_t chain_preset_id = 0U;
static float chain_cell_m = 0.180f;
static float chain_yaw0_rad = 0.0f;
static int16_t chain_last_pwm_l = 0;
static int16_t chain_last_pwm_r = 0;

/* Tuned 1500 RPM inner loop gains for Mode 5 high-speed straight & active brake */
static const OneBoxGains straight_gains = {1400U, 11000U, 0U};
static const WheelFF straight_ff = {55.0f, 0.108f};

static MTestSample queue[MTEST_QUEUE_CAP];
static volatile uint8_t q_head = 0U;
static volatile uint8_t q_tail = 0U;

static uint8_t rx_active = 0U;
static uint8_t rx_bad = 0U;
static uint8_t rx_field = 0U;
static uint8_t rx_neg = 0U;
static uint8_t rx_has_digit = 0U;
static int32_t rx_vals[6];
static uint32_t rx_started_ms = 0U;

static uint32_t LockIRQ(void)
{
    uint32_t p = __get_PRIMASK();
    __disable_irq();
    return p;
}
static void UnlockIRQ(uint32_t p) { if (!p) __enable_irq(); }

static int32_t Abs32(int32_t v) { return v < 0 ? -v : v; }
static float ClampF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float WrapDeg(float d)
{
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

static void QueuePushFromISR(const MTestSample *s)
{
    uint8_t next = (uint8_t)((q_head + 1U) % MTEST_QUEUE_CAP);
    if (next == q_tail) return;
    queue[q_head] = *s;
    q_head = next;
}

static void FinishISR(uint8_t reason)
{
    Motor_Stop();
    Motor_LockOutputs();
    Motor_SetSlewRates(20U, 30U);
    end_cnt_l = Encoder_GetLeftCount() - start_cnt_l;
    end_cnt_r = Encoder_GetRightCount() - start_cnt_r;
    end_yaw_cd = (int16_t)(ClampF(rel_yaw_deg * 100.0f, -32000.0f, 32000.0f));
    end_reason = reason;
    active = 0U;
    hr_coasting = 0U;
    if (test_mode >= MTEST_MODE_HR_BASE && hr_count > 0U) {
        hr_dump_idx = 0U;
        hr_dumping = 1U;
    }
    done_pending = 1U;
}

static const char *ReasonName(uint8_t r)
{
    switch (r) {
    case 1U: return "DONE";
    case 2U: return "STOP";
    case 3U: return "STALL";
    case 4U: return "HOST_LOST";
    case 5U: return "MOTOR";
    case 6U: return "IMU_FAULT";
    case 7U: return "TIMEOUT";
    default: return "UNKNOWN";
    }
}

void MTEST_Init(MPU6050_Handle_t *mpu)
{
    uint32_t p = LockIRQ();
    mtest_mpu = mpu;
    active = 0U;
    done_pending = 0U;
    start_pending = 0U;
    q_head = q_tail = 0U;
    hr_count = 0U;
    hr_dump_idx = 0U;
    hr_dumping = 0U;
    hr_coasting = 0U;
    rx_active = 0U;
    Motor_SetSlewRates(20U, 30U);
    UnlockIRQ(p);
}

uint8_t MTEST_Busy(void) { return (active || hr_dumping) ? 1U : 0U; }

void MTEST_HostPing(void)
{
    uint32_t p = LockIRQ();
    host_age_ms = 0U;
    UnlockIRQ(p);
}

void MTEST_Abort(void)
{
    uint32_t p = LockIRQ();
    if (active) FinishISR(2U);
    else if (hr_dumping) {
        hr_dumping = 0U;
        done_pending = 1U;
    }
    UnlockIRQ(p);
}

static uint8_t StartRun(uint8_t mode, int32_t vl, int32_t vr,
                        uint16_t p3, uint16_t p4, uint8_t wheel)
{
    uint32_t p;
    float init_yaw = 0.0f;

    if (mode > MTEST_MODE_STRAIGHT_HOLD &&
        (mode < MTEST_MODE_HR_BASE || mode > MTEST_MODE_HR_MAX)) return 0U;

    if (mode == MTEST_MODE_STRAIGHT_HOLD) {
        /* vl=target_counts, vr=cruise_pps, p3=accel_pps2, p4=decel_pps2, wheel=use_mpu(0|1) */
        if (vl == 0 || vl < -MTEST_MAX_TARGET_COUNTS || vl > MTEST_MAX_TARGET_COUNTS ||
            vr < 100L || vr > MTEST_MAX_PPS ||
            p3 < MTEST_MIN_ACCEL_PPS2 || p3 > MTEST_MAX_ACCEL_PPS2 ||
            p4 < MTEST_MIN_ACCEL_PPS2 || p4 > MTEST_MAX_ACCEL_PPS2 ||
            wheel > 1U) {
            return 0U;
        }
        if (wheel == 1U) {
            MPU6050_Snapshot_t snap;
            if (!mtest_mpu || !mtest_mpu->calibrated ||
                !MPU6050_GetSnapshot(mtest_mpu, &snap) || !snap.valid ||
                (uint32_t)(micros() - snap.completed_us) > 5000U) {
                return 0U;
            }
            init_yaw = snap.yaw_deg;
        }
    } else {
        MPU6050_Snapshot_t snap;
        uint16_t max_dur = (mode == MTEST_MODE_HR_CHAIN) ? 6000U :
                           ((mode >= MTEST_MODE_HR_BASE) ? MTEST_HR_CAP : MTEST_MAX_DUR_MS);
        uint8_t max_wheel = (mode >= MTEST_MODE_HR_BASE) ? 250U : 2U;
        if (wheel > max_wheel || p3 < MTEST_MIN_DUR_MS || p3 > max_dur || p4 > MTEST_MAX_RAMP_MS) {
            return 0U;
        }
        if (mode == MTEST_MODE_SPEED_PID || mode == MTEST_MODE_PID_TRANSITION ||
            mode == MTEST_MODE_HR_PID_TRANS) {
            if (vl < -MTEST_MAX_PPS || vl > MTEST_MAX_PPS ||
                vr < -MTEST_MAX_PPS || vr > MTEST_MAX_PPS) return 0U;
        } else if (mode == MTEST_MODE_HR_INVDYN) {
            /* vl = target_v_mm_s (-1200..1200), vr = target_w_dps (-900..900) */
            if (vl < -1200L || vl > 1200L || vr < -900L || vr > 900L) return 0U;
            if (!mtest_mpu || !mtest_mpu->calibrated ||
                !MPU6050_GetSnapshot(mtest_mpu, &snap) || !snap.valid ||
                (uint32_t)(micros() - snap.completed_us) > 5000U) {
                return 0U;
            }
            init_yaw = snap.yaw_deg;
        } else if (mode == MTEST_MODE_HR_MPROF) {
            /* wheel=0: Straight (vl=dist_mm, vr=v_max_mm_s, p3=timeout_ms, p4=accel_cm_s2)
             * wheel=1: Pivot    (vl=angle_deg, vr=w_max_dps, p3=timeout_ms, p4=alpha_10dps2)
             * wheel=2: Slalom   (vl=v_turn_mm_s, vr=angle_deg, p3=timeout_ms, p4=r_min_mm) */
            if (wheel > 2U || vl == 0 || vr == 0) return 0U;
            if (wheel == 0U && (vl < -1500L || vl > 1500L || vr < 50L || vr > 1500L)) return 0U;
            if (wheel == 1U && (vl < -360L || vl > 360L || vr < 45L || vr > 1080L)) return 0U;
            if (wheel == 2U && (vl < 80L || vl > 1200L || vr < -180L || vr > 180L || p4 < 30U || p4 > 400U)) return 0U;
            if (!mtest_mpu || !mtest_mpu->calibrated ||
                !MPU6050_GetSnapshot(mtest_mpu, &snap) || !snap.valid ||
                (uint32_t)(micros() - snap.completed_us) > 5000U) {
                return 0U;
            }
            init_yaw = snap.yaw_deg;
        } else if (mode == MTEST_MODE_HR_CHAIN) {
            /* vl=pattern(0=square,1=uturn,2=carry_slalom,3=ss90_square), vr=preset(0=SEARCH,1=FAST,2=SPEED),
             * p3=timeout_ms(<=6000), p4=cell_mm(60..250), wheel=compact_dump(0|1) */
            if (vl < 0L || vl > 3L || vr < 0L || vr > 2L ||
                p4 < 60U || p4 > 250U || wheel > 1U) {
                return 0U;
            }
            if (!mtest_mpu || !mtest_mpu->calibrated ||
                !MPU6050_GetSnapshot(mtest_mpu, &snap) || !snap.valid ||
                (uint32_t)(micros() - snap.completed_us) > 5000U) {
                return 0U;
            }
            init_yaw = snap.yaw_deg;
        } else {
            if (vl < -MTEST_MAX_PWM_PM || vl > MTEST_MAX_PWM_PM ||
                vr < -MTEST_MAX_PWM_PM || vr > MTEST_MAX_PWM_PM) return 0U;
        }
        if (mode < MTEST_MODE_HR_BASE && mode != MTEST_MODE_PID_TRANSITION) {
            if (wheel == 1U) vr = 0;
            if (wheel == 2U) vl = 0;
        }
        if (mode != MTEST_MODE_HR_CHAIN && vl == 0 && vr == 0) return 0U;
        if (mtest_mpu && MPU6050_GetSnapshot(mtest_mpu, &snap) && snap.valid) {
            init_yaw = snap.yaw_deg;
        }
    }

    p = LockIRQ();
    if (active || hr_dumping || !Motor_OneBoxUnlockOutputs()) {
        UnlockIRQ(p);
        return 0U;
    }
    if (mode == MTEST_MODE_HR_STAIR || mode == MTEST_MODE_HR_INVDYN ||
        mode == MTEST_MODE_HR_MPROF || mode == MTEST_MODE_HR_CHAIN) {
        Motor_SetSlewRates(1000U, 1000U);
    } else if ((mode == MTEST_MODE_HR_STEP_COAST ||
                mode == MTEST_MODE_HR_REVERSE ||
                mode == MTEST_MODE_HR_SHORT_BRAKE) && wheel >= 1U) {
        uint16_t sr = (wheel == 1U) ? 1000U : (uint16_t)wheel;
        Motor_SetSlewRates(sr, sr);
    } else {
        Motor_SetSlewRates(20U, 30U);
    }
    hr_compact = 0U;
    hr_stride = 1U;
    if (mode == MTEST_MODE_HR_INVDYN) {
        InvDynParams ip;
        InvDyn_DefaultParams(&ip);
        if (wheel == 1U) {
            /* wheel=1: open-loop FF-only A/B diagnostic */
            ip.kp_v = 0.0f;
            ip.ki_v = 0.0f;
            ip.kp_w = 0.0f;
            ip.ki_w = 0.0f;
        }
        InvDyn_Init(&inv_ctrl, &ip);
        VMComp_Init(&inv_vm, 0.05f, 7.40f);
        inv_v_ref_m_s = 0.0f;
        inv_w_ref_rad_s = 0.0f;
    } else if (mode == MTEST_MODE_HR_MPROF) {
        int32_t cl0 = Encoder_GetLeftCount();
        int32_t cr0 = Encoder_GetRightCount();
        float yaw0_rad = 0.0f; /* matches unwrapped rel_yaw_deg * MPROF_GYRO_Z_SCALE */
        uint8_t ok = 0U;
        MProf_Init(&mprof_ctrl, 0, 0);
        VMComp_Init(&inv_vm, 0.05f, 7.40f);
        if (wheel == 0U) {
            float acc = (p4 >= 20U) ? ((float)p4 * 0.01f) : 2.50f;
            ok = MProf_StartStraight(&mprof_ctrl, cl0, cr0, yaw0_rad,
                                     (float)vl * 0.001f, 0.0f, (float)vr * 0.001f, 0.0f,
                                     acc, acc);
        } else if (wheel == 1U) {
            float al_rad = ((p4 >= 20U) ? ((float)p4 * 10.0f) : 2200.0f) * (3.14159265f / 180.0f);
            ok = MProf_StartPivot(&mprof_ctrl, cl0, cr0, yaw0_rad,
                                  (float)vl * (3.14159265f / 180.0f),
                                  (float)vr * (3.14159265f / 180.0f),
                                  al_rad, al_rad);
        } else if (wheel == 2U) {
            ok = MProf_StartArc(&mprof_ctrl, cl0, cr0, yaw0_rad,
                                0.025f,
                                (float)vr * (3.14159265f / 180.0f),
                                (float)p4 * 0.001f,
                                0.035f,
                                (float)vl * 0.001f,
                                2.50f,
                                1U);
        }
        if (!ok) {
            Motor_LockOutputs();
            Motor_SetSlewRates(20U, 30U);
            UnlockIRQ(p);
            return 0U;
        }
    } else if (mode == MTEST_MODE_HR_CHAIN) {
        const MProfSpeedPreset *pr = MProf_GetPreset((MotionProfileId)vr);
        int32_t cl0 = Encoder_GetLeftCount();
        int32_t cr0 = Encoder_GetRightCount();
        float yaw0_rad = init_yaw * (3.14159265f / 180.0f);
        uint8_t ok = 0U;
        chain_pattern = (uint8_t)vl;
        chain_preset_id = (uint8_t)vr;
        chain_cell_m = (float)p4 * 0.001f;
        chain_yaw0_rad = yaw0_rad;
        chain_last_pwm_l = 0;
        chain_last_pwm_r = 0;
        chain_step = 0U;
        hr_compact = wheel;
        hr_stride = 4U; /* 250 Hz -> covers up to 4.8 s full chained motion in 1200 RAM slots */
        MProf_Init(&mprof_ctrl, 0, 0);
        VMComp_Init(&inv_vm, 0.05f, 7.40f);
        if (chain_pattern == 3U) {
            /* Closed SS90 Square starting at side-1 midpoint:
             * step 0: Straight(cell/2, 0 -> v_turn, constant cap v_turn)
             * step 1,3,5,7: ChainArc(+90 deg, carry v_turn, global heading ref)
             * step 2,4,6: ChainStraight(cell, v_turn -> v_turn, zero mid-side brake)
             * step 8: ChainStraight(cell/2, v_turn -> 0, close square at origin) */
            ok = MProf_StartStraight(&mprof_ctrl, cl0, cr0, yaw0_rad,
                                     chain_cell_m * 0.5f, 0.0f, pr->v_turn_m_s, pr->v_turn_m_s,
                                     pr->a_acc_m_s2, pr->a_dec_m_s2);
        } else if (chain_pattern == 2U) {
            ok = MProf_StartStraight(&mprof_ctrl, cl0, cr0, yaw0_rad,
                                     chain_cell_m, 0.0f, pr->v_max_m_s, pr->v_turn_m_s,
                                     pr->a_acc_m_s2, pr->a_dec_m_s2);
        } else {
            ok = MProf_StartStraight(&mprof_ctrl, cl0, cr0, yaw0_rad,
                                     chain_cell_m, 0.0f, pr->v_max_m_s, 0.0f,
                                     pr->a_acc_m_s2, pr->a_dec_m_s2);
        }
        if (!ok) {
            Motor_LockOutputs();
            Motor_SetSlewRates(20U, 30U);
            UnlockIRQ(p);
            return 0U;
        }
    }
    OneBoxSpeedPid_Reset(&pid_l);
    OneBoxSpeedPid_Reset(&pid_r);
    test_mode = mode;
    test_wheel = wheel;
    target_l = vl;
    target_r = vr;
    dur_ms = p3;
    ramp_ms = p4;
    tick_ms = 0U;
    host_age_ms = 0U;
    stall_ticks_l = stall_ticks_r = 0U;
    start_cnt_l = last_cnt_l = Encoder_GetLeftCount();
    start_cnt_r = last_cnt_r = Encoder_GetRightCount();
    prev_yaw_deg = init_yaw;
    rel_yaw_deg = 0.0f;
    straight_v_ref = 140.0f;
    straight_settle = 0U;
    settle_ok_ticks = 0U;
    settle_total_ticks = 0U;
    peak_pps_l = peak_pps_r = 0;
    steady_sum_l = steady_sum_r = 0;
    steady_n = 0U;
    rise_ms_l = rise_ms_r = -1;
    end_cnt_l = end_cnt_r = 0;
    max_abs_yaw_cd = 0;
    end_yaw_cd = 0;
    last_vbat_mv = IR_GetVbatInstantMv();
    if (last_vbat_mv == 0U) last_vbat_mv = IR_GetVbatMv();
    min_vbat_mv = last_vbat_mv;
    end_reason = 0U;
    q_head = q_tail = 0U;
    hr_count = 0U;
    hr_dump_idx = 0U;
    hr_dumping = 0U;
    hr_coasting = 0U;
    done_pending = 0U;
    start_pending = 1U;
    active = 1U;
    UnlockIRQ(p);
    return 1U;
}

uint8_t MTEST_Consume(char c, const ModeMenu *menu, uint8_t resources,
                      uint32_t now_ms, uint8_t other_busy)
{
    if (c == 'P' || c == 'N' || c == 'K' || c == '?' || c == 'H' || c == 'G') {
        rx_active = 0U;
        return 0U;
    }
    if (c == 'v') {
        uint8_t i;
        rx_active = 1U;
        rx_bad = 0U;
        rx_field = 0U;
        rx_neg = 0U;
        rx_has_digit = 0U;
        rx_started_ms = now_ms;
        for (i = 0U; i < 6U; ++i) rx_vals[i] = 0;
        return 1U;
    }
    if (!rx_active) return 0U;
    if ((uint32_t)(now_ms - rx_started_ms) > 1000U) {
        rx_active = 0U;
        BT_SendString("MTEST,REJECT,reason=FRAME_TIMEOUT\r\n");
        return 1U;
    }
    if (c == ';') {
        rx_active = 0U;
        if (rx_neg) rx_vals[rx_field] = -rx_vals[rx_field];
        if (rx_bad || !rx_has_digit || rx_field != 5U ||
            rx_vals[3] < 0 || rx_vals[3] > 60000L || rx_vals[4] < 0 || rx_vals[4] > 60000L) {
            BT_SendString("MTEST,REJECT,reason=BAD_ARGS\r\n");
            return 1U;
        }
        if (!menu || (menu->page != MODE_MENU_PAGE_ENCODER &&
                      menu->page != MODE_MENU_PAGE_FORWARD &&
                      menu->page != MODE_MENU_PAGE_MULTI)) {
            BT_SendString("MTEST,REJECT,reason=NOT_ENCODER_TEST\r\n");
            return 1U;
        }
        if ((resources & (TEST_RES_ENCODER | TEST_RES_MOTOR)) != (TEST_RES_ENCODER | TEST_RES_MOTOR)) {
            BT_SendString("MTEST,REJECT,reason=RESOURCES_LOCKED\r\n");
            return 1U;
        }
        if (other_busy || active) {
            BT_SendString("MTEST,REJECT,reason=BUSY\r\n");
            return 1U;
        }
        if (!StartRun((uint8_t)rx_vals[0], rx_vals[1], rx_vals[2],
                      (uint16_t)rx_vals[3], (uint16_t)rx_vals[4], (uint8_t)rx_vals[5])) {
            BT_SendString("MTEST,REJECT,reason=INVALID_RANGE_OR_MPU\r\n");
        }
        return 1U;
    }
    if (c == ',') {
        if (!rx_has_digit || rx_field >= 5U) {
            rx_bad = 1U;
        } else {
            if (rx_neg) rx_vals[rx_field] = -rx_vals[rx_field];
            rx_field++;
            rx_neg = 0U;
            rx_has_digit = 0U;
        }
        return 1U;
    }
    if (c == '-' && !rx_has_digit && !rx_neg) {
        rx_neg = 1U;
        return 1U;
    }
    if (c >= '0' && c <= '9') {
        if (rx_vals[rx_field] > 100000L) rx_bad = 1U;
        else {
            rx_vals[rx_field] = rx_vals[rx_field] * 10L + (int32_t)(c - '0');
            rx_has_digit = 1U;
        }
        return 1U;
    }
    rx_bad = 1U;
    return 1U;
}

void MTEST_Tick(void)
{
    int32_t cl, cr, dl, dr, pps_l, pps_r, ref_l = 0, ref_r = 0;
    int16_t pwm_l = 0, pwm_r = 0, yaw_cd = 0;
    float sl_f, sr_f, gz_dps = 0.0f;
    uint8_t mpu_ok = 0U;
    uint16_t cur_vbat_mv;
    MPU6050_Snapshot_t snap;
    OneBoxGains gl, gr;

    if (!active) return;

    cur_vbat_mv = (test_mode >= MTEST_MODE_HR_BASE) ? IR_GetVbatInstantMv() : IR_GetVbatMv();
    if (cur_vbat_mv > 0U) {
        last_vbat_mv = cur_vbat_mv;
        if (min_vbat_mv == 0U || cur_vbat_mv < min_vbat_mv) min_vbat_mv = cur_vbat_mv;
    }

    if (Board_ButtonPressed()) { FinishISR(2U); return; }
    if (Motor_OutputsLocked()) { FinishISR(5U); return; }
    if (++host_age_ms >= MTEST_LEASE_TICKS) { FinishISR(4U); return; }

    tick_ms++;
    cl = Encoder_GetLeftCount();
    cr = Encoder_GetRightCount();
    dl = cl - start_cnt_l;
    dr = cr - start_cnt_r;
    sl_f = Encoder_GetLeftSpeedPPS();
    sr_f = Encoder_GetRightSpeedPPS();
    pps_l = (int32_t)sl_f;
    pps_r = (int32_t)sr_f;

    if (mtest_mpu && MPU6050_GetSnapshot(mtest_mpu, &snap) && snap.valid &&
        (uint32_t)(micros() - snap.completed_us) <= 5000U) {
        rel_yaw_deg += WrapDeg(snap.yaw_deg - prev_yaw_deg);
        prev_yaw_deg = snap.yaw_deg;
        gz_dps = snap.gyro_z_dps;
        mpu_ok = 1U;
    }
    if (test_mode == MTEST_MODE_HR_CHAIN) {
        /* 0.1 deg/LSB gives +-3200.0 deg range in int16_t without extra RAM (prevents +-320 deg clip). */
        yaw_cd = (int16_t)ClampF(rel_yaw_deg * 10.0f, -32000.0f, 32000.0f);
    } else {
        yaw_cd = (int16_t)ClampF(rel_yaw_deg * 100.0f, -32000.0f, 32000.0f);
    }
    if (Abs32(yaw_cd) > Abs32(max_abs_yaw_cd)) max_abs_yaw_cd = yaw_cd;

    if (Abs32(pps_l) > Abs32(peak_pps_l)) peak_pps_l = pps_l;
    if (Abs32(pps_r) > Abs32(peak_pps_r)) peak_pps_r = pps_r;

    if (test_mode == MTEST_MODE_STRAIGHT_HOLD) {
        float dir_sign = (target_l >= 0) ? 1.0f : -1.0f;
        float D = (float)Abs32(target_l);
        float cruise = (float)target_r;
        float accel = (float)dur_ms;
        float decel = (float)ramp_ms;
        float prog = 0.5f * (float)(dl + dr) * dir_sign;
        float rem = D - prog;
        float v_meas = 0.5f * (sl_f + sr_f) * dir_sign;
        float v_cmd, v_signed, u_steer, rl_f, rr_f;

        if (test_wheel == 1U && (!mpu_ok || fabsf(rel_yaw_deg) > 45.0f)) {
            FinishISR(6U);
            return;
        }
        if (tick_ms >= MTEST_STRAIGHT_TIMEOUT_MS) {
            FinishISR(7U);
            return;
        }

        if (!straight_settle && rem > 8.0f) {
            /* Velocity lookahead 22 ms compensates EMA + motor inductance before overshooting */
            float rem_eff = rem - (v_meas > 0.0f ? v_meas * 0.022f : 0.0f);
            float v_dec, v_acc;
            if (rem_eff < 0.0f) rem_eff = 0.0f;
            v_dec = sqrtf(2.0f * decel * rem_eff);
            if (v_dec < 90.0f) v_dec = 90.0f;
            v_acc = straight_v_ref + accel * 0.001f;
            if (v_acc > cruise) v_acc = cruise;
            v_cmd = (v_acc < v_dec) ? v_acc : v_dec;
            straight_v_ref = v_cmd;
        } else {
            /* Active Position + Heading Lock at target endpoint */
            straight_settle = 1U;
            settle_total_ticks++;
            v_cmd = ClampF(8.5f * rem - 0.22f * v_meas, -900.0f, 900.0f);
            straight_v_ref = fabsf(v_cmd);
        }

        v_signed = dir_sign * v_cmd;
        if (test_wheel == 1U) {
            u_steer = 14.0f * rel_yaw_deg + 0.85f * gz_dps + 0.50f * (float)(dr - dl);
        } else {
            u_steer = 2.50f * (float)(dr - dl);
        }
        u_steer = ClampF(u_steer, -1800.0f, 1800.0f);

        rl_f = v_signed + u_steer;
        rr_f = v_signed - u_steer;
        /* Preserve differential steering authority even at 100% max speed */
        if (rl_f > (float)MTEST_MAX_PPS) {
            rr_f -= (rl_f - (float)MTEST_MAX_PPS);
            rl_f = (float)MTEST_MAX_PPS;
        } else if (rl_f < -(float)MTEST_MAX_PPS) {
            rr_f -= (rl_f + (float)MTEST_MAX_PPS);
            rl_f = -(float)MTEST_MAX_PPS;
        }
        if (rr_f > (float)MTEST_MAX_PPS) {
            rl_f -= (rr_f - (float)MTEST_MAX_PPS);
            rr_f = (float)MTEST_MAX_PPS;
        } else if (rr_f < -(float)MTEST_MAX_PPS) {
            rl_f -= (rr_f + (float)MTEST_MAX_PPS);
            rr_f = -(float)MTEST_MAX_PPS;
        }
        rl_f = ClampF(rl_f, -(float)MTEST_MAX_PPS, (float)MTEST_MAX_PPS);
        rr_f = ClampF(rr_f, -(float)MTEST_MAX_PPS, (float)MTEST_MAX_PPS);

        ref_l = (int32_t)rl_f;
        ref_r = (int32_t)rr_f;

        if (straight_settle && fabsf(rem) <= 2.0f && fabsf(v_meas) <= 45.0f && fabsf(u_steer) <= 18.0f) {
            pwm_l = 0;
            pwm_r = 0;
        } else {
            pwm_l = (ref_l == 0) ? 0 :
                OneBoxSpeedPid_StepSignedFFCap(&pid_l, &straight_gains, &straight_ff,
                                               rl_f, sl_f, (float)MTEST_MAX_PWM_PM);
            pwm_r = (ref_r == 0) ? 0 :
                OneBoxSpeedPid_StepSignedFFCap(&pid_r, &straight_gains, &straight_ff,
                                               rr_f, sr_f, (float)MTEST_MAX_PWM_PM);
        }

        if (rise_ms_l < 0 && fabsf(sl_f) >= 0.9f * cruise) rise_ms_l = (int16_t)tick_ms;
        if (rise_ms_r < 0 && fabsf(sr_f) >= 0.9f * cruise) rise_ms_r = (int16_t)tick_ms;

        if (!straight_settle && fabsf(v_meas) >= 0.5f * cruise) {
            steady_sum_l += pps_l;
            steady_sum_r += pps_r;
            steady_n++;
        }

        Motor_SetPairPermille(pwm_l, pwm_r);

        /* Stall protection during cruise */
        if (!straight_settle && Abs32(pwm_l) >= 280L && Abs32(cl - last_cnt_l) < 3L) {
            if (++stall_ticks_l >= MTEST_STALL_TICKS) { FinishISR(3U); return; }
        } else { stall_ticks_l = 0U; last_cnt_l = cl; }
        if (!straight_settle && Abs32(pwm_r) >= 280L && Abs32(cr - last_cnt_r) < 3L) {
            if (++stall_ticks_r >= MTEST_STALL_TICKS) { FinishISR(3U); return; }
        } else { stall_ticks_r = 0U; last_cnt_r = cr; }

        if (straight_settle) {
            uint8_t pos_ok = (fabsf(rem) <= 4.0f && fabsf(sl_f) <= 65.0f && fabsf(sr_f) <= 65.0f);
            uint8_t yaw_ok = (test_wheel == 0U || fabsf(rel_yaw_deg) <= 1.2f);
            if (pos_ok && yaw_ok) {
                if (++settle_ok_ticks >= 90U) {
                    MTestSample s = {tick_ms, pwm_l, pwm_r, pps_l, pps_r, dl, dr, ref_l, ref_r, yaw_cd, cur_vbat_mv};
                    QueuePushFromISR(&s);
                    FinishISR(1U);
                    return;
                }
            } else {
                settle_ok_ticks = 0U;
            }
            if (settle_total_ticks >= 480U) {
                MTestSample s = {tick_ms, pwm_l, pwm_r, pps_l, pps_r, dl, dr, ref_l, ref_r, yaw_cd, cur_vbat_mv};
                QueuePushFromISR(&s);
                FinishISR(1U);
                return;
            }
        }

        if (tick_ms == 1U || (tick_ms % MTEST_SAMPLE_PERIOD) == 0U) {
            MTestSample s = {tick_ms, pwm_l, pwm_r, pps_l, pps_r, dl, dr, ref_l, ref_r, yaw_cd, cur_vbat_mv};
            QueuePushFromISR(&s);
        }
        return;
    }

    if (test_mode == MTEST_MODE_SPEED_PID || test_mode == MTEST_MODE_PID_TRANSITION ||
        test_mode == MTEST_MODE_HR_PID_TRANS) {
        if (test_mode == MTEST_MODE_PID_TRANSITION || test_mode == MTEST_MODE_HR_PID_TRANS) {
            uint16_t q = (uint16_t)(dur_ms / 4U);
            int32_t cmd_pps;
            if (q == 0U || tick_ms <= q) cmd_pps = target_l;
            else if (tick_ms <= (uint16_t)(2U * q)) cmd_pps = target_r;
            else if (tick_ms <= (uint16_t)(3U * q)) cmd_pps = target_l;
            else cmd_pps = -target_l;
            ref_l = (test_mode == MTEST_MODE_PID_TRANSITION && test_wheel == 2U) ? 0 : cmd_pps;
            ref_r = (test_mode == MTEST_MODE_PID_TRANSITION && test_wheel == 1U) ? 0 : cmd_pps;
        } else {
            ref_l = target_l;
            ref_r = target_r;
        }
        EncoderOneBox_GetGains(&gl, &gr);
        pwm_l = (ref_l == 0) ? 0 :
            OneBoxSpeedPid_StepSignedFFCap(&pid_l, &gl, &motion_ff_l,
                                           (float)ref_l, sl_f, (float)MTEST_MAX_PWM_PM);
        pwm_r = (ref_r == 0) ? 0 :
            OneBoxSpeedPid_StepSignedFFCap(&pid_r, &gr, &motion_ff_r,
                                           (float)ref_r, sr_f, (float)MTEST_MAX_PWM_PM);
        if (rise_ms_l < 0 && ref_l != 0 &&
            ((ref_l > 0 && pps_l >= (ref_l * 9L) / 10L) ||
             (ref_l < 0 && pps_l <= (ref_l * 9L) / 10L))) {
            rise_ms_l = (int16_t)tick_ms;
        }
        if (rise_ms_r < 0 && ref_r != 0 &&
            ((ref_r > 0 && pps_r >= (ref_r * 9L) / 10L) ||
             (ref_r < 0 && pps_r <= (ref_r * 9L) / 10L))) {
            rise_ms_r = (int16_t)tick_ms;
        }
    } else if (test_mode == MTEST_MODE_PWM_UPDOWN || test_mode == MTEST_MODE_HR_PWM_UPDOWN) {
        uint16_t half = (uint16_t)(dur_ms / 2U);
        if (half == 0U) half = 1U;
        if (tick_ms <= half) {
            pwm_l = (int16_t)((target_l * (int32_t)tick_ms) / (int32_t)half);
            pwm_r = (int16_t)((target_r * (int32_t)tick_ms) / (int32_t)half);
        } else {
            uint16_t rem_t = (tick_ms < dur_ms) ? (uint16_t)(dur_ms - tick_ms) : 0U;
            pwm_l = (int16_t)((target_l * (int32_t)rem_t) / (int32_t)half);
            pwm_r = (int16_t)((target_r * (int32_t)rem_t) / (int32_t)half);
        }
        ref_l = pwm_l;
        ref_r = pwm_r;
    } else if (test_mode == MTEST_MODE_HR_STEP_COAST && ramp_ms > 0U && tick_ms > ramp_ms) {
        if (!hr_coasting) {
            hr_coasting = 1U;
            Motor_Stop();
        }
        pwm_l = 0;
        pwm_r = 0;
        ref_l = 0;
        ref_r = 0;
    } else if (test_mode == MTEST_MODE_HR_SHORT_BRAKE && ramp_ms > 0U && tick_ms > ramp_ms) {
        if (!hr_coasting) {
            hr_coasting = 1U;
            Motor_Brake();
        }
        pwm_l = 0;
        pwm_r = 0;
        ref_l = 0;
        ref_r = 0;
    } else if (test_mode == MTEST_MODE_HR_REVERSE && ramp_ms > 0U && tick_ms > ramp_ms) {
        pwm_l = (int16_t)(-target_l);
        pwm_r = (int16_t)(-target_r);
        ref_l = pwm_l;
        ref_r = pwm_r;
    } else if (test_mode == MTEST_MODE_HR_STAIR) {
        static const int16_t low_asc[6]  = {10, 20, 30, 40, 50, 75};
        static const int16_t mid_asc[5]  = {100, 150, 200, 300, 400};
        static const int16_t low_desc[6] = {75, 50, 40, 30, 20, 10};
        static const int16_t mid_desc[5] = {400, 300, 200, 150, 100};
        uint16_t step_ms = (ramp_ms >= 20U) ? ramp_ms : 200U;
        uint16_t idx = (uint16_t)((tick_ms - 1U) / step_ms);
        int16_t mag = 0;
        int16_t sgn = (target_r < 0) ? -1 : 1;
        if (target_l == 1) mag = low_asc[idx < 6U ? idx : 5U];
        else if (target_l == 2) mag = mid_asc[idx < 5U ? idx : 4U];
        else if (target_l == 3) mag = low_desc[idx < 6U ? idx : 5U];
        else if (target_l == 4) mag = mid_desc[idx < 5U ? idx : 4U];
        mag = (int16_t)(mag * sgn);
        pwm_l = (test_wheel == 2U) ? 0 : mag;
        pwm_r = (test_wheel == 1U) ? 0 : mag;
        ref_l = pwm_l;
        ref_r = pwm_r;
    } else if (test_mode == MTEST_MODE_HR_INVDYN) {
        float t_ramp = (ramp_ms >= 20U) ? ((float)ramp_ms * 0.001f) : 0.15f;
        float t_tot = (float)dur_ms * 0.001f;
        float t_now = (float)tick_ms * 0.001f;
        float v_tgt = (float)target_l * 0.001f;                 /* m/s */
        float w_tgt = (float)target_r * (3.14159265f / 180.0f); /* rad/s */
        float v_a = 0.0f, w_a = 0.0f;
        float v_meas_m_s = 0.5f * (sl_f + sr_f) * 0.000397079f; /* D=34mm, 269 PPR */
        float w_meas_rad_s = (gz_dps * MPROF_GYRO_Z_SCALE) * (3.14159265f / 180.0f);
        InvDynRef iref;
        InvDynOutput iout;

        if (2.0f * t_ramp > t_tot) t_ramp = 0.5f * t_tot;
        if (t_now <= t_ramp) {
            v_a = v_tgt / t_ramp;
            w_a = w_tgt / t_ramp;
        } else if (t_now >= (t_tot - t_ramp)) {
            v_a = -v_tgt / t_ramp;
            w_a = -w_tgt / t_ramp;
        }
        inv_v_ref_m_s += v_a * 0.001f;
        inv_w_ref_rad_s += w_a * 0.001f;
        if ((v_tgt >= 0.0f && inv_v_ref_m_s < 0.0f) || (v_tgt < 0.0f && inv_v_ref_m_s > 0.0f)) inv_v_ref_m_s = 0.0f;
        if ((w_tgt >= 0.0f && inv_w_ref_rad_s < 0.0f) || (w_tgt < 0.0f && inv_w_ref_rad_s > 0.0f)) inv_w_ref_rad_s = 0.0f;
        if (fabsf(inv_v_ref_m_s) > fabsf(v_tgt)) inv_v_ref_m_s = v_tgt;
        if (fabsf(inv_w_ref_rad_s) > fabsf(w_tgt)) inv_w_ref_rad_s = w_tgt;

        if (cur_vbat_mv > 0U) {
            VMComp_UpdateMv(&inv_vm, cur_vbat_mv, tick_ms);
        }
        iref.v_ref_m_s = inv_v_ref_m_s;
        iref.a_ref_m_s2 = v_a;
        iref.omega_ref_rad_s = inv_w_ref_rad_s;
        iref.alpha_ref_rad_s2 = w_a;
        InvDyn_Step(&inv_ctrl, &iref, v_meas_m_s, w_meas_rad_s, &inv_vm, tick_ms, 0.001f, &iout);
        pwm_l = iout.pwm_l;
        pwm_r = iout.pwm_r;
        /* Log references inside ref_l (mm/s) and ref_r (deg/s) for debug analysis. */
        ref_l = (int32_t)(inv_v_ref_m_s * 1000.0f);
        ref_r = (int32_t)(inv_w_ref_rad_s * (180.0f / 3.14159265f));
    } else if (test_mode == MTEST_MODE_HR_MPROF) {
        float v_meas_m_s = 0.5f * (sl_f + sr_f) * 0.000397079f;
        float w_meas_rad_s = (gz_dps * MPROF_GYRO_Z_SCALE) * (3.14159265f / 180.0f);
        float cur_yaw_rad = (rel_yaw_deg * MPROF_GYRO_Z_SCALE) * (3.14159265f / 180.0f);
        MProfOutput mout;

        if (!mpu_ok) {
            FinishISR(6U);
            return;
        }
        if (cur_vbat_mv > 0U) {
            VMComp_UpdateMv(&inv_vm, cur_vbat_mv, tick_ms);
        }
        MProf_Step(&mprof_ctrl, cl, cr, v_meas_m_s, cur_yaw_rad, w_meas_rad_s,
                   &inv_vm, tick_ms, 0.001f, &mout);
        pwm_l = mout.inner_out.pwm_l;
        pwm_r = mout.inner_out.pwm_r;
        /* Log ref_l = s_ref (0.1 mm), ref_r = theta_ref (0.01 deg = centi-deg) */
        ref_l = (int32_t)(mout.s_ref_m * 10000.0f);
        ref_r = (int32_t)(mout.theta_ref_rad * (18000.0f / 3.14159265f));

        if (mout.status == MPROF_STATUS_FAULT_STALL || mout.status == MPROF_STATUS_FAULT_ARG) {
            FinishISR(3U);
            return;
        }
        if (mout.status == MPROF_STATUS_DONE) {
            Motor_SetPairPermille(0, 0);
            if (hr_count < MTEST_HR_CAP) {
                MTestHRSample *hs = &hr_buf[hr_count++];
                hs->t_ms = tick_ms;
                hs->pwm_l = 0;
                hs->pwm_r = 0;
                hs->pps_l = (int16_t)ClampF(sl_f, -32000.0f, 32000.0f);
                hs->pps_r = (int16_t)ClampF(sr_f, -32000.0f, 32000.0f);
                hs->cnt_l = dl;
                hs->cnt_r = dr;
                hs->ref_l = (int16_t)ClampF((float)ref_l, -32000.0f, 32000.0f);
                hs->ref_r = (int16_t)ClampF((float)ref_r, -32000.0f, 32000.0f);
                hs->yaw_cd = yaw_cd;
                hs->vbat_mv = cur_vbat_mv;
            }
            FinishISR(1U);
            return;
        }
    } else if (test_mode == MTEST_MODE_HR_CHAIN) {
        const MProfSpeedPreset *pr = MProf_GetPreset((MotionProfileId)chain_preset_id);
        float v_meas_m_s = 0.5f * (sl_f + sr_f) * 0.000397079f;
        float w_meas_rad_s = (gz_dps * MPROF_GYRO_Z_SCALE) * (3.14159265f / 180.0f);
        float cur_yaw_rad = chain_yaw0_rad + (rel_yaw_deg * MPROF_GYRO_Z_SCALE) * (3.14159265f / 180.0f);
        MProfOutput mout;

        if (!mpu_ok) {
            FinishISR(6U);
            return;
        }
        if (cur_vbat_mv > 0U) {
            VMComp_UpdateMv(&inv_vm, cur_vbat_mv, tick_ms);
        }
        MProf_Step(&mprof_ctrl, cl, cr, v_meas_m_s, cur_yaw_rad, w_meas_rad_s,
                   &inv_vm, tick_ms, 0.001f, &mout);
        pwm_l = mout.inner_out.pwm_l;
        pwm_r = mout.inner_out.pwm_r;
        chain_last_pwm_l = pwm_l;
        chain_last_pwm_r = pwm_r;
        /* Log ref_l = chain_step (0..8), ref_r = phase + status*10 */
        ref_l = (int32_t)chain_step;
        ref_r = (int32_t)(mout.phase + mout.status * 10U);

        if (mout.status == MPROF_STATUS_FAULT_STALL || mout.status == MPROF_STATUS_FAULT_ARG) {
            FinishISR(3U);
            return;
        }
        if (mout.status == MPROF_STATUS_DONE) {
            uint8_t next_ok = 0U;
            chain_step++;
            if (chain_pattern == 0U) {
                if (chain_step < 8U) {
                    if ((chain_step & 1U) == 0U) {
                        next_ok = MProf_StartStraight(&mprof_ctrl, cl, cr, cur_yaw_rad,
                                                      chain_cell_m, 0.0f, pr->v_max_m_s, 0.0f,
                                                      pr->a_acc_m_s2, pr->a_dec_m_s2);
                    } else {
                        next_ok = MProf_StartPivot(&mprof_ctrl, cl, cr, cur_yaw_rad,
                                                   0.5f * 3.14159265f, pr->w_max_rad_s,
                                                   pr->alpha_rad_s2, pr->alpha_rad_s2);
                    }
                }
            } else if (chain_pattern == 1U) {
                if (chain_step == 1U || chain_step == 3U) {
                    next_ok = MProf_StartPivot(&mprof_ctrl, cl, cr, cur_yaw_rad,
                                               3.14159265f, pr->w_max_rad_s,
                                               pr->alpha_rad_s2, pr->alpha_rad_s2);
                } else if (chain_step == 2U) {
                    next_ok = MProf_StartStraight(&mprof_ctrl, cl, cr, cur_yaw_rad,
                                                  chain_cell_m, 0.0f, pr->v_max_m_s, 0.0f,
                                                  pr->a_acc_m_s2, pr->a_dec_m_s2);
                }
            } else if (chain_pattern == 2U) {
                if (chain_step == 1U) {
                    next_ok = MProf_StartArc(&mprof_ctrl, cl, cr, cur_yaw_rad,
                                             pr->arc_entry_m, 0.5f * 3.14159265f,
                                             pr->r_min_m, pr->arc_exit_m,
                                             pr->v_turn_m_s, pr->a_acc_m_s2, 0U);
                } else if (chain_step == 2U) {
                    next_ok = MProf_StartStraight(&mprof_ctrl, cl, cr, cur_yaw_rad,
                                                  chain_cell_m, pr->v_turn_m_s, pr->v_max_m_s, 0.0f,
                                                  pr->a_acc_m_s2, pr->a_dec_m_s2);
                }
            } else if (chain_pattern == 3U) {
                /* Continuous closed SS90 Square (9 segments, midpoint start & end):
                 * preserves InvDyn PI integrators and aligns to global k*90 deg heading. */
                float corner_idx = (float)(chain_step >> 1U);
                float ref_yaw = chain_yaw0_rad + corner_idx * (0.5f * 3.14159265f);
                if (chain_step < 8U) {
                    if ((chain_step & 1U) == 1U) {
                        next_ok = MProf_ChainArc(&mprof_ctrl, cl, cr, cur_yaw_rad, ref_yaw,
                                                 pr->arc_entry_m, 0.5f * 3.14159265f,
                                                 pr->r_min_m, pr->arc_exit_m,
                                                 pr->v_turn_m_s, pr->a_acc_m_s2, 0U);
                    } else {
                        next_ok = MProf_ChainStraight(&mprof_ctrl, cl, cr, cur_yaw_rad, ref_yaw,
                                                      chain_cell_m, pr->v_turn_m_s, pr->v_turn_m_s,
                                                      pr->v_turn_m_s, pr->a_acc_m_s2, pr->a_dec_m_s2);
                    }
                } else if (chain_step == 8U) {
                    next_ok = MProf_ChainStraight(&mprof_ctrl, cl, cr, cur_yaw_rad, ref_yaw,
                                                  chain_cell_m * 0.5f, pr->v_turn_m_s, pr->v_turn_m_s,
                                                  0.0f, pr->a_acc_m_s2, pr->a_dec_m_s2);
                }
            }
            if (!next_ok) {
                Motor_SetPairPermille(0, 0);
                if (hr_count < MTEST_HR_CAP) {
                    MTestHRSample *hs = &hr_buf[hr_count++];
                    hs->t_ms = tick_ms;
                    hs->pwm_l = 0;
                    hs->pwm_r = 0;
                    hs->pps_l = (int16_t)ClampF(sl_f, -32000.0f, 32000.0f);
                    hs->pps_r = (int16_t)ClampF(sr_f, -32000.0f, 32000.0f);
                    hs->cnt_l = dl;
                    hs->cnt_r = dr;
                    hs->ref_l = (int16_t)chain_step;
                    hs->ref_r = 99;
                    hs->yaw_cd = yaw_cd;
                    hs->vbat_mv = cur_vbat_mv;
                }
                FinishISR(1U);
                return;
            }
            pwm_l = chain_last_pwm_l;
            pwm_r = chain_last_pwm_r;
        }
    } else if (test_mode == MTEST_MODE_PWM_RAMP && ramp_ms > 0U && tick_ms < ramp_ms) {
        pwm_l = (int16_t)((target_l * (int32_t)tick_ms) / (int32_t)ramp_ms);
        pwm_r = (int16_t)((target_r * (int32_t)tick_ms) / (int32_t)ramp_ms);
        ref_l = pwm_l;
        ref_r = pwm_r;
    } else {
        pwm_l = (int16_t)target_l;
        pwm_r = (int16_t)target_r;
        ref_l = pwm_l;
        ref_r = pwm_r;
    }

    if (!hr_coasting) {
        Motor_SetPairPermille(pwm_l, pwm_r);
    } else if (test_mode == MTEST_MODE_HR_SHORT_BRAKE) {
        Motor_KeepAlive();
    }

    if ((uint32_t)tick_ms * 10UL >= (uint32_t)dur_ms * 7UL) {
        steady_sum_l += pps_l;
        steady_sum_r += pps_r;
        steady_n++;
    }

    if (!hr_coasting) {
        if (Abs32(pwm_l) >= 250L && Abs32(cl - last_cnt_l) < 3L) {
            if (++stall_ticks_l >= MTEST_STALL_TICKS) { FinishISR(3U); return; }
        } else { stall_ticks_l = 0U; last_cnt_l = cl; }
        if (Abs32(pwm_r) >= 250L && Abs32(cr - last_cnt_r) < 3L) {
            if (++stall_ticks_r >= MTEST_STALL_TICKS) { FinishISR(3U); return; }
        } else { stall_ticks_r = 0U; last_cnt_r = cr; }
    }

    if (test_mode >= MTEST_MODE_HR_BASE) {
        if (hr_count < MTEST_HR_CAP && (hr_stride <= 1U || (tick_ms % hr_stride) == 0U)) {
            int16_t app_l = 0, app_r = 0;
            MTestHRSample *hs = &hr_buf[hr_count++];
            Motor_GetAppliedPairPermille(&app_l, &app_r);
            hs->t_ms = tick_ms;
            hs->pwm_l = app_l;
            hs->pwm_r = app_r;
            hs->pps_l = (int16_t)ClampF(sl_f, -32000.0f, 32000.0f);
            hs->pps_r = (int16_t)ClampF(sr_f, -32000.0f, 32000.0f);
            hs->cnt_l = dl;
            hs->cnt_r = dr;
            hs->ref_l = (int16_t)ClampF((float)ref_l, -32000.0f, 32000.0f);
            hs->ref_r = (int16_t)ClampF((float)ref_r, -32000.0f, 32000.0f);
            hs->yaw_cd = yaw_cd;
            hs->vbat_mv = cur_vbat_mv;
        }
    } else if (tick_ms == 1U || (tick_ms % MTEST_SAMPLE_PERIOD) == 0U || tick_ms >= dur_ms) {
        MTestSample s = {tick_ms, pwm_l, pwm_r, pps_l, pps_r, dl, dr, ref_l, ref_r, yaw_cd, cur_vbat_mv};
        QueuePushFromISR(&s);
    }

    if (tick_ms >= dur_ms) {
        FinishISR(1U);
    }
}

void MTEST_Service(uint32_t now_ms)
{
    (void)now_ms;
    if (active) {
        IR_SampleVbat();
    }
    if (start_pending) {
        start_pending = 0U;
        BT_Printf("MTEST,START,mode=%u,val_l=%ld,val_r=%ld,dur_ms=%u,ramp_ms=%u,wheel=%u,mass_g=%u\r\n",
                  (unsigned)test_mode, (long)target_l, (long)target_r,
                  (unsigned)dur_ms, (unsigned)ramp_ms, (unsigned)test_wheel,
                  (unsigned)InvDyn_GetMassG());
    }
    while (q_tail != q_head) {
        MTestSample s = queue[q_tail];
        q_tail = (uint8_t)((q_tail + 1U) % MTEST_QUEUE_CAP);
        BT_Printf("MTEST,DATA,t_ms=%u,pwm_l=%d,pwm_r=%d,pps_l=%ld,pps_r=%ld,cnt_l=%ld,cnt_r=%ld,ref_l=%ld,ref_r=%ld,yaw_cd=%d,vbat_mv=%u\r\n",
                  (unsigned)s.t_ms, (int)s.pwm_l, (int)s.pwm_r,
                  (long)s.pps_l, (long)s.pps_r,
                  (long)s.cnt_l, (long)s.cnt_r,
                  (long)s.ref_l, (long)s.ref_r,
                  (int)s.yaw_cd, (unsigned)s.vbat_mv);
    }
    while (hr_dumping && hr_dump_idx < hr_count) {
        char line_buf[160];
        const MTestHRSample *hs = &hr_buf[hr_dump_idx];
        int n = hr_compact
                    ? snprintf(
                          line_buf, sizeof(line_buf),
                          "D,%u,%d,%d,%d,%d,%ld,%ld,%d,%d,%d,%u\r\n",
                          (unsigned)hs->t_ms, (int)hs->pwm_l, (int)hs->pwm_r,
                          (int)hs->pps_l, (int)hs->pps_r,
                          (long)hs->cnt_l, (long)hs->cnt_r,
                          (int)hs->ref_l, (int)hs->ref_r,
                          (int)hs->yaw_cd, (unsigned)hs->vbat_mv)
                    : snprintf(
                          line_buf, sizeof(line_buf),
                          "MTEST,DATA,t_ms=%u,pwm_l=%d,pwm_r=%d,pps_l=%d,pps_r=%d,cnt_l=%ld,cnt_r=%ld,ref_l=%d,ref_r=%d,yaw_cd=%d,vbat_mv=%u\r\n",
                          (unsigned)hs->t_ms, (int)hs->pwm_l, (int)hs->pwm_r,
                          (int)hs->pps_l, (int)hs->pps_r,
                          (long)hs->cnt_l, (long)hs->cnt_r,
                          (int)hs->ref_l, (int)hs->ref_r,
                          (int)hs->yaw_cd, (unsigned)hs->vbat_mv);
        if (n <= 0 || (size_t)n >= sizeof(line_buf)) {
            hr_dump_idx++;
            continue;
        }
        if (!BT_TrySendData((const uint8_t *)line_buf, (uint16_t)n)) {
            break;
        }
        hr_dump_idx++;
    }
    if (hr_dumping && hr_dump_idx >= hr_count) {
        hr_dumping = 0U;
    }
    if (done_pending && !hr_dumping) {
        int32_t st_l = steady_n ? (int32_t)(steady_sum_l / (int64_t)steady_n) : 0;
        int32_t st_r = steady_n ? (int32_t)(steady_sum_r / (int64_t)steady_n) : 0;
        char end_buf[224];
        int n = snprintf(
            end_buf, sizeof(end_buf),
            "MTEST,END,reason=%s,t_ms=%u,peak_l=%ld,peak_r=%ld,steady_l=%ld,steady_r=%ld,rise_ms_l=%d,rise_ms_r=%d,cnt_l=%ld,cnt_r=%ld,max_yaw_cd=%d,end_yaw_cd=%d,vbat_mv=%u,vbat_min_mv=%u\r\n",
            ReasonName(end_reason), (unsigned)tick_ms,
            (long)peak_pps_l, (long)peak_pps_r,
            (long)st_l, (long)st_r,
            (int)rise_ms_l, (int)rise_ms_r,
            (long)end_cnt_l, (long)end_cnt_r,
            (int)max_abs_yaw_cd, (int)end_yaw_cd,
            (unsigned)last_vbat_mv, (unsigned)min_vbat_mv);
        if (n <= 0 || (size_t)n >= sizeof(end_buf) ||
            BT_TrySendData((const uint8_t *)end_buf, (uint16_t)n)) {
            done_pending = 0U;
        }
    }
}
#endif
