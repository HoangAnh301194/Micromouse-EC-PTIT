#include "motor_load_test.h"
#if defined(MODE_MENU_ONLY)
#include "board.h"
#include "bt_debug.h"
#include "encoder.h"
#include "encoder_onebox.h"
#include "encoder_onebox_core.h"
#include "mode_test_resources.h"
#include "motor.h"
#include "stm32f4xx.h"

#define MTEST_MODE_PWM_STEP  0U
#define MTEST_MODE_SPEED_PID 1U
#define MTEST_MODE_PWM_RAMP  2U

#define MTEST_MIN_DUR_MS     200U
#define MTEST_MAX_DUR_MS     4000U
#define MTEST_MAX_RAMP_MS    2000U
#define MTEST_MAX_PWM_PM     900L
#define MTEST_MAX_PPS        15000L
#define MTEST_STALL_TICKS    600U
#define MTEST_LEASE_TICKS    1500U
#define MTEST_SAMPLE_PERIOD  20U   /* 50 Hz telemetry */
#define MTEST_QUEUE_CAP      32U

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
} MTestSample;

static volatile uint8_t active = 0U;
static volatile uint8_t done_pending = 0U;
static volatile uint8_t start_pending = 0U;
static volatile uint8_t test_mode = 0U;
static volatile uint8_t test_wheel = 0U; /* 0=both, 1=left, 2=right */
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
static volatile uint8_t end_reason = 0U; /* 1=DONE,2=STOP,3=STALL,4=HOST_LOST,5=MOTOR */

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

static OneBoxSpeedPid pid_l;
static OneBoxSpeedPid pid_r;

static MTestSample queue[MTEST_QUEUE_CAP];
static volatile uint8_t q_head = 0U;
static volatile uint8_t q_tail = 0U;

/* Command parser for v<mode>,<val_l>,<val_r>,<dur_ms>,<ramp_ms>,<wheel>; */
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

static void QueuePushFromISR(const MTestSample *s)
{
    uint8_t next = (uint8_t)((q_head + 1U) % MTEST_QUEUE_CAP);
    if (next == q_tail) return; /* drop oldest-preserve / non-blocking */
    queue[q_head] = *s;
    q_head = next;
}

static void FinishISR(uint8_t reason)
{
    Motor_Stop();
    Motor_LockOutputs();
    end_cnt_l = Encoder_GetLeftCount() - start_cnt_l;
    end_cnt_r = Encoder_GetRightCount() - start_cnt_r;
    end_reason = reason;
    active = 0U;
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
    default: return "UNKNOWN";
    }
}

void MTEST_Init(void)
{
    uint32_t p = LockIRQ();
    active = 0U;
    done_pending = 0U;
    start_pending = 0U;
    q_head = q_tail = 0U;
    rx_active = 0U;
    UnlockIRQ(p);
}

uint8_t MTEST_Busy(void) { return active ? 1U : 0U; }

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
    UnlockIRQ(p);
}

static uint8_t StartRun(uint8_t mode, int32_t vl, int32_t vr,
                        uint16_t dur, uint16_t ramp, uint8_t wheel)
{
    uint32_t p;
    if (mode > MTEST_MODE_PWM_RAMP || wheel > 2U ||
        dur < MTEST_MIN_DUR_MS || dur > MTEST_MAX_DUR_MS ||
        ramp > MTEST_MAX_RAMP_MS) {
        return 0U;
    }
    if (mode == MTEST_MODE_SPEED_PID) {
        if (vl < -MTEST_MAX_PPS || vl > MTEST_MAX_PPS ||
            vr < -MTEST_MAX_PPS || vr > MTEST_MAX_PPS) return 0U;
    } else {
        if (vl < -MTEST_MAX_PWM_PM || vl > MTEST_MAX_PWM_PM ||
            vr < -MTEST_MAX_PWM_PM || vr > MTEST_MAX_PWM_PM) return 0U;
    }
    if (wheel == 1U) vr = 0;
    if (wheel == 2U) vl = 0;
    if (vl == 0 && vr == 0) return 0U;

    p = LockIRQ();
    if (active || !Motor_OneBoxUnlockOutputs()) {
        UnlockIRQ(p);
        return 0U;
    }
    OneBoxSpeedPid_Reset(&pid_l);
    OneBoxSpeedPid_Reset(&pid_r);
    test_mode = mode;
    test_wheel = wheel;
    target_l = vl;
    target_r = vr;
    dur_ms = dur;
    ramp_ms = ramp;
    tick_ms = 0U;
    host_age_ms = 0U;
    stall_ticks_l = stall_ticks_r = 0U;
    start_cnt_l = last_cnt_l = Encoder_GetLeftCount();
    start_cnt_r = last_cnt_r = Encoder_GetRightCount();
    peak_pps_l = peak_pps_r = 0;
    steady_sum_l = steady_sum_r = 0;
    steady_n = 0U;
    rise_ms_l = rise_ms_r = -1;
    end_cnt_l = end_cnt_r = 0;
    end_reason = 0U;
    q_head = q_tail = 0U;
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
        if (rx_bad || !rx_has_digit || rx_field != 5U) {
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
            BT_SendString("MTEST,REJECT,reason=INVALID_RANGE_OR_LOCKED\r\n");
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
    int32_t cl, cr, pps_l, pps_r, ref_l = 0, ref_r = 0;
    int16_t pwm_l = 0, pwm_r = 0;
    OneBoxGains gl, gr;

    if (!active) return;

    if (Board_ButtonPressed()) { FinishISR(2U); return; }
    if (Motor_OutputsLocked()) { FinishISR(5U); return; }
    if (++host_age_ms >= MTEST_LEASE_TICKS) { FinishISR(4U); return; }

    tick_ms++;
    cl = Encoder_GetLeftCount();
    cr = Encoder_GetRightCount();
    pps_l = (int32_t)Encoder_GetLeftSpeedPPS();
    pps_r = (int32_t)Encoder_GetRightSpeedPPS();

    if (Abs32(pps_l) > Abs32(peak_pps_l)) peak_pps_l = pps_l;
    if (Abs32(pps_r) > Abs32(peak_pps_r)) peak_pps_r = pps_r;

    if (test_mode == MTEST_MODE_SPEED_PID) {
        ref_l = target_l;
        ref_r = target_r;
        EncoderOneBox_GetGains(&gl, &gr);
        pwm_l = (target_l == 0) ? 0 :
            OneBoxSpeedPid_StepSignedFFCap(&pid_l, &gl, &motion_ff_l,
                                           (float)ref_l, Encoder_GetLeftSpeedPPS(),
                                           (float)MTEST_MAX_PWM_PM);
        pwm_r = (target_r == 0) ? 0 :
            OneBoxSpeedPid_StepSignedFFCap(&pid_r, &gr, &motion_ff_r,
                                           (float)ref_r, Encoder_GetRightSpeedPPS(),
                                           (float)MTEST_MAX_PWM_PM);
        /* Track rise time to 90% of target PPS */
        if (rise_ms_l < 0 && target_l != 0 &&
            ((target_l > 0 && pps_l >= (target_l * 9L) / 10L) ||
             (target_l < 0 && pps_l <= (target_l * 9L) / 10L))) {
            rise_ms_l = (int16_t)tick_ms;
        }
        if (rise_ms_r < 0 && target_r != 0 &&
            ((target_r > 0 && pps_r >= (target_r * 9L) / 10L) ||
             (target_r < 0 && pps_r <= (target_r * 9L) / 10L))) {
            rise_ms_r = (int16_t)tick_ms;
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

    Motor_SetPairPermille(pwm_l, pwm_r);

    /* Accumulate steady-state over final 30% of run */
    if ((uint32_t)tick_ms * 10UL >= (uint32_t)dur_ms * 7UL) {
        steady_sum_l += pps_l;
        steady_sum_r += pps_r;
        steady_n++;
    }

    /* Stall / encoder disconnect protection */
    if (Abs32(pwm_l) >= 250L && Abs32(cl - last_cnt_l) < 3L) {
        if (++stall_ticks_l >= MTEST_STALL_TICKS) { FinishISR(3U); return; }
    } else {
        stall_ticks_l = 0U;
        last_cnt_l = cl;
    }
    if (Abs32(pwm_r) >= 250L && Abs32(cr - last_cnt_r) < 3L) {
        if (++stall_ticks_r >= MTEST_STALL_TICKS) { FinishISR(3U); return; }
    } else {
        stall_ticks_r = 0U;
        last_cnt_r = cr;
    }

    if (tick_ms == 1U || (tick_ms % MTEST_SAMPLE_PERIOD) == 0U || tick_ms >= dur_ms) {
        MTestSample s;
        s.t_ms = tick_ms;
        s.pwm_l = pwm_l;
        s.pwm_r = pwm_r;
        s.pps_l = pps_l;
        s.pps_r = pps_r;
        s.cnt_l = cl - start_cnt_l;
        s.cnt_r = cr - start_cnt_r;
        s.ref_l = ref_l;
        s.ref_r = ref_r;
        QueuePushFromISR(&s);
    }

    if (tick_ms >= dur_ms) {
        FinishISR(1U);
    }
}

void MTEST_Service(uint32_t now_ms)
{
    (void)now_ms;
    if (start_pending) {
        start_pending = 0U;
        BT_Printf("MTEST,START,mode=%u,val_l=%ld,val_r=%ld,dur_ms=%u,ramp_ms=%u,wheel=%u\r\n",
                  (unsigned)test_mode, (long)target_l, (long)target_r,
                  (unsigned)dur_ms, (unsigned)ramp_ms, (unsigned)test_wheel);
    }
    while (q_tail != q_head) {
        MTestSample s = queue[q_tail];
        q_tail = (uint8_t)((q_tail + 1U) % MTEST_QUEUE_CAP);
        BT_Printf("MTEST,DATA,t_ms=%u,pwm_l=%d,pwm_r=%d,pps_l=%ld,pps_r=%ld,cnt_l=%ld,cnt_r=%ld,ref_l=%ld,ref_r=%ld\r\n",
                  (unsigned)s.t_ms, (int)s.pwm_l, (int)s.pwm_r,
                  (long)s.pps_l, (long)s.pps_r,
                  (long)s.cnt_l, (long)s.cnt_r,
                  (long)s.ref_l, (long)s.ref_r);
    }
    if (done_pending) {
        int32_t st_l = steady_n ? (int32_t)(steady_sum_l / (int64_t)steady_n) : 0;
        int32_t st_r = steady_n ? (int32_t)(steady_sum_r / (int64_t)steady_n) : 0;
        done_pending = 0U;
        BT_Printf("MTEST,END,reason=%s,t_ms=%u,peak_l=%ld,peak_r=%ld,steady_l=%ld,steady_r=%ld,rise_ms_l=%d,rise_ms_r=%d,cnt_l=%ld,cnt_r=%ld\r\n",
                  ReasonName(end_reason), (unsigned)tick_ms,
                  (long)peak_pps_l, (long)peak_pps_r,
                  (long)st_l, (long)st_r,
                  (int)rise_ms_l, (int)rise_ms_r,
                  (long)end_cnt_l, (long)end_cnt_r);
    }
}
#endif
