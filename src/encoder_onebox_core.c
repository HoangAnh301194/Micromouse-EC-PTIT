#include "encoder_onebox_core.h"

static int32_t Abs32(int32_t x) { return x < 0 ? -x : x; }
static float ClampF(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}
float motion_heading_kp=35.0f, motion_heading_kd=2.0f;
MotionConfig motion_config = {850,220,2200,450,300,220,4000,200};
uint8_t MotionConfig_Valid(const MotionConfig *c)
{
    return c && c->cruise>=350 && c->cruise<=1100 &&
           c->minimum>=100 && c->minimum<=c->cruise &&
           c->acceleration>=500 && c->acceleration<=4000 &&
           c->decel_counts>=100 && c->decel_counts<=1200 &&
           c->sync_p_x100<=1000 && c->sync_max<=400 &&
           c->angle_p_x100>=500 && c->angle_p_x100<=10000 &&
           c->angle_d_x100<=1000;
}
float Motion_Base(float previous, float desired, float limit)
{
    /* Slew only upward; distance/angle braking cap takes precedence. */
    return ClampF(desired, 0.0f, ClampF(previous+((float)motion_config.acceleration)*ONEBOX_PID_DT_S,0.0f,limit));
}
float Motion_DistanceDesired(float remaining)
{
    return ClampF(((float)motion_config.cruise)*remaining/((float)motion_config.decel_counts), ((float)motion_config.minimum), ((float)motion_config.cruise));
}
float Motion_AngleDesired(float remaining, float gyro)
{
    return ClampF(((float)motion_config.angle_p_x100/100.0f)*remaining-((float)motion_config.angle_d_x100/100.0f)*gyro, ((float)motion_config.minimum), ((float)motion_config.cruise));
}
const WheelFF motion_ff_l={70.0f,0.093f}, motion_ff_r={65.0f,0.088f};
void Motion_SyncPD(float base, int32_t error, float rate, float heading_correction,
                   float *left, float *right)
{
    /* Slow the leading wheel, do not demand more from a saturated lagging wheel.
     * Keep both references positive during drive (no one-wheel catch-up stop). */
    float u=ClampF(((float)motion_config.sync_p_x100/100.0f)*(float)error+MOTION_SYNC_KD*rate+heading_correction,-((float)motion_config.sync_max),((float)motion_config.sync_max));
    float cap=base*0.45f;
    u=ClampF(u,-cap,cap);
    *left=base-(u>0.0f?u:0.0f);
    *right=base+(u<0.0f?u:0.0f);
}
void Motion_Sync(float base, int32_t error, float *left, float *right)
{
    Motion_SyncPD(base,error,0.0f,0.0f,left,right);
}
uint8_t OneBoxGains_Valid(const OneBoxGains *g)
{
    return g && g->p <= ONEBOX_PID_P_MAX && g->i <= ONEBOX_PID_I_MAX &&
           g->d <= ONEBOX_PID_D_MAX;
}
void OneBoxSpeedPid_Reset(OneBoxSpeedPid *s)
{
    *s = (OneBoxSpeedPid){0};
}
int16_t OneBoxSpeedPid_StepFFCap(OneBoxSpeedPid *s, const OneBoxGains *g,
                                const WheelFF *model, float reference, float measured, float max_pwm)
{
    float error, p, d, candidate, output, ki, ff;
    if (!OneBoxGains_Valid(g) || !(reference > 0.0f) || !(max_pwm > 0.0f) ||
        !(measured >= -100000.0f && measured <= 100000.0f)) {
        OneBoxSpeedPid_Reset(s);
        return 0;
    }
    error = reference - measured;
    p = (float)g->p / ONEBOX_GAIN_SCALE * error;
    ki = (float)g->i / ONEBOX_GAIN_SCALE;
    ff = model->ks + model->kv * reference;
    d = s->initialized ? -(float)g->d / ONEBOX_GAIN_SCALE *
             (measured - s->previous_speed) / ONEBOX_PID_DT_S : 0.0f;
    s->previous_speed = measured;
    s->initialized = 1U;
    s->last_dir = 1;
    /* Do not let leftover negative deceleration integral fight breakaway at rest. */
    if (s->integral < 0.0f && measured <= 30.0f && error > 0.0f) s->integral = 0.0f;
    candidate = ki > 0.0f ? ClampF(s->integral + error * ONEBOX_PID_DT_S,
                                 -ONEBOX_INTEGRAL_LIMIT, ONEBOX_INTEGRAL_LIMIT) : 0.0f;
    output = ff + p + ki * candidate + d;
    /* Conditional integration against the FINAL actuator saturation. */
    if (!((output > max_pwm && error > 0.0f) ||
          (output < 0.0f && error < 0.0f))) s->integral = candidate;
    output = ff + p + ki * s->integral + d;
    return (int16_t)(ClampF(output, 0.0f, max_pwm) + 0.5f);
}

int16_t OneBoxSpeedPid_StepSignedFFCap(OneBoxSpeedPid *s, const OneBoxGains *g,
                                      const WheelFF *model, float reference,
                                      float measured, float max_pwm)
{
    int8_t dir;
    int16_t mag;
    if (!s || !model || !OneBoxGains_Valid(g) || !(max_pwm > 0.0f) ||
        !(reference >= -100000.0f && reference <= 100000.0f) ||
        !(measured >= -100000.0f && measured <= 100000.0f) ||
        (reference > -1.0f && reference < 1.0f)) {
        if (s) OneBoxSpeedPid_Reset(s);
        return 0;
    }
    dir = (reference > 0.0f) ? 1 : -1;
    /* Clear derivative/integral history on direction flip to avoid a spike. */
    if (s->last_dir != 0 && s->last_dir != dir) OneBoxSpeedPid_Reset(s);
    mag = OneBoxSpeedPid_StepFFCap(s, g, model,
                                   dir > 0 ? reference : -reference,
                                   dir > 0 ? measured : -measured,
                                   max_pwm);
    s->last_dir = dir;
    return (int16_t)(dir * mag);
}

int16_t OneBoxSpeedPid_StepFF(OneBoxSpeedPid *s, const OneBoxGains *g,
                            const WheelFF *model, float reference, float measured)
{
    return OneBoxSpeedPid_StepFFCap(s, g, model, reference, measured, (float)ONEBOX_MAX_PWM);
}

int16_t OneBoxSpeedPid_Step(OneBoxSpeedPid *s, const OneBoxGains *g,
                            float reference, float measured)
{
    const WheelFF legacy={ONEBOX_KS_PM,ONEBOX_KV_PM_PER_PPS};
    return OneBoxSpeedPid_StepFF(s,g,&legacy,reference,measured);
}
void OneBoxCore_Start(OneBoxCore *s, int32_t left, int32_t right)
{
    if (!s) return;
    s->start_l = s->last_l = left;
    s->start_r = s->last_r = right;
    s->delta_l = s->delta_r = 0;
    s->ticks = 0U;
    s->target_counts=ONEBOX_TARGET_L;
    s->timeout_ticks=ONEBOX_MAX_TICKS;
    s->stale_ticks = 0U;
    s->host_age_ticks = 0U;
    s->reason = ONEBOX_REASON_NONE;
    s->reached_l = s->reached_r = 0U;
    s->running = 1U;
}
uint8_t OneBoxCore_StartCells(OneBoxCore *s, int32_t left, int32_t right, uint8_t cells, uint32_t cruise)
{
    if (!s || cells<1U || cells>15U || cruise<350U || cruise>1100U) return 0U;
    OneBoxCore_Start(s,left,right);
    s->target_counts=ONEBOX_TARGET_L*(int32_t)cells;
    /* Conservative twice nominal travel plus startup/brake allowance. */
    s->timeout_ticks=4000U+2U*(uint32_t)s->target_counts*1000U/cruise;
    if (s->timeout_ticks<ONEBOX_MAX_TICKS) s->timeout_ticks=ONEBOX_MAX_TICKS;
    return 1U;
}
void OneBoxCore_HostPing(OneBoxCore *s)
{
    if (s && s->running) s->host_age_ticks = 0U;
}
void OneBoxCore_Stop(OneBoxCore *s, uint8_t reason)
{
    if (!s || !s->running) return;
    s->running = 0U;
    s->reason = reason;
}
OneBoxOutput OneBoxCore_Step(OneBoxCore *s, int32_t left, int32_t right)
{
    OneBoxOutput out = {0,0,ONEBOX_REASON_NONE};
    int32_t dl,dr,average,imbalance;
    if (!s || !s->running) return out;

    s->ticks++;
    s->host_age_ticks++;
    dl = left - s->start_l;
    dr = right - s->start_r;
    s->delta_l = dl;
    s->delta_r = dr;

    if (left != s->last_l || right != s->last_r) {
        s->stale_ticks = 0U;
        s->last_l = left;
        s->last_r = right;
    } else if (s->stale_ticks < 65535U) {
        s->stale_ticks++;
    }

    if (s->host_age_ticks >= ONEBOX_LEASE_TICKS)
        out.reason = ONEBOX_REASON_HOST_LOST;
    else if (s->ticks >= s->timeout_ticks)
        out.reason = ONEBOX_REASON_TIMEOUT;
    else if (dl < -30L || dr < -30L)
        out.reason = ONEBOX_REASON_ENCODER;
    else if (dl > s->target_counts + 170L || dr > s->target_counts + 170L)
        out.reason = ONEBOX_REASON_ENCODER;
    else if (s->stale_ticks >= ONEBOX_STALL_TICKS)
        out.reason = ONEBOX_REASON_STALL;

    average = (dl + dr) / 2L;
    imbalance = dl-dr; /* equal wheel targets; no multiplication overflow */
    if (!out.reason && average > 300L &&
        Abs32(imbalance) > ONEBOX_DIVERGENCE_COUNT)
        out.reason = ONEBOX_REASON_ENCODER;

    /* A shared endpoint: never drive one wheel alone to make up counts.
     * Final accuracy is checked after bounded braking in the runtime. */
    if (!out.reason && average >= s->target_counts-MOTION_STOP_COUNTS)
        out.reason = ONEBOX_REASON_DONE;

    if (out.reason) {
        OneBoxCore_Stop(s, out.reason);
        return out;
    }

    /* Distance core owns only stop/fault decisions. Fixed nominal output
     * is a compatibility indicator; actual PWM is produced by wheel PID. */
    out.pwm_l = (int16_t)(ONEBOX_KS_PM + ONEBOX_KV_PM_PER_PPS * ONEBOX_SPEED_PPS + 0.5f);
    out.pwm_r = (int16_t)(ONEBOX_KS_PM + ONEBOX_KV_PM_PER_PPS * ONEBOX_SPEED_PPS + 0.5f);
    return out;
}
