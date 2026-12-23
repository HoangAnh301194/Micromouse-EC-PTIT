#include "front_align_core.h"
#include <math.h>

/* Tuned for enc-269 (453 counts/180 mm = 0.39735 mm/cnt, 130 g):
 * brisk 1350 PPS (~0.54 m/s) approach + firm corner settle to avoid 4s ALIGN_TIMEOUT. */
#if defined(USE_MPROF_CONTROLLER)
/* Accepted interactive Hold baseline, 2026-12-23 15:49, enc-269.
 * MazeRun explicitly requests hold=0; keep that termination policy. */
const FA_Config FA_Default = {2200.0f, 110.0f, 15.0f, 1100.0f, 11.0f, 0.90f, 1600U, 650U, 1U};
#else
const FA_Config FA_Default = {1150.0f, 110.0f, 15.0f, 750.0f, 11.0f, 0.90f, 1350U, 650U, 1U};
#endif

static float clip(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

uint8_t FA_ConfigValid(const FA_Config *c)
{
    return c &&
           isfinite(c->kp_dist) && c->kp_dist >= 0.0f && c->kp_dist <= 9500.0f &&
           isfinite(c->ki_dist) && c->ki_dist >= 0.0f && c->ki_dist <= 4000.0f &&
           isfinite(c->kd_dist) && c->kd_dist >= 0.0f && c->kd_dist <= 500.0f &&
           isfinite(c->kp_yaw)  && c->kp_yaw  >= 0.0f && c->kp_yaw  <= 9500.0f &&
           isfinite(c->kd_yaw)  && c->kd_yaw  >= 0.0f && c->kd_yaw  <= 500.0f &&
           isfinite(c->kg)      && c->kg      >= 0.0f && c->kg      <= 30.0f &&
           c->max_pps >= 200U && c->max_pps <= 6000U &&
           c->max_pwm >= 150U && c->max_pwm <= 850U &&
           c->hold <= 1U;
}

void FA_Reset(FA_Core *s)
{
    if (s) *s = (FA_Core){0};
}

uint8_t FA_Step(FA_Core *s, const FA_Config *c,
                uint16_t l90, uint16_t r90,
                uint16_t ref_l90, uint16_t ref_r90,
                float gz_dps, float dt)
{
    float cap, v_cmd = 0.0f, w_cmd = 0.0f, v_lim;
    uint8_t dist_ok, yaw_ok;

    if (!s) return 0U;
    if (!FA_ConfigValid(c) || l90 > 4095U || r90 > 4095U ||
        !ref_l90 || !ref_r90 || ref_l90 > 4095U || ref_r90 > 4095U ||
        !isfinite(gz_dps) || !(dt >= 0.001f && dt <= 0.02f)) {
        FA_Reset(s);
        return 0U;
    }

    /* Per-channel relative error handles L90/R90 optical gain asymmetry. */
    s->err_l = ((float)l90 - (float)ref_l90) / ((float)l90 + (float)ref_l90 + 32.0f);
    s->err_r = ((float)r90 - (float)ref_r90) / ((float)r90 + (float)ref_r90 + 32.0f);
    /* Too far (lower ADC) -> err_dist > 0 -> drive forward (+v). */
    s->err_dist = -0.5f * (s->err_l + s->err_r);
    /* Nose rotated right (L90 closer > R90) -> err_yaw > 0 -> turn left (+w). */
    s->err_yaw = s->err_l - s->err_r;

    if (s->initialized) {
        s->d_dist = 0.75f * s->d_dist + 0.25f * ((s->err_dist - s->prev_dist) / dt);
        s->d_yaw  = 0.75f * s->d_yaw  + 0.25f * ((s->err_yaw  - s->prev_yaw)  / dt);
    } else {
        s->d_dist = 0.0f;
        s->d_yaw  = 0.0f;
    }
    s->prev_dist = s->err_dist;
    s->prev_yaw  = s->err_yaw;
    s->initialized = 1U;

    cap = (float)c->max_pps;
    float tol_d = s->aligned ? FA_TOL_DIST_EXIT : FA_TOL_DIST;
    float tol_y = s->aligned ? FA_TOL_YAW_EXIT  : FA_TOL_YAW;
    float tol_g = s->aligned ? FA_TOL_GYRO_EXIT_DPS : FA_TOL_GYRO_DPS;
    dist_ok = (fabsf(s->err_dist) <= tol_d) ? 1U : 0U;
    yaw_ok  = (fabsf(s->err_yaw)  <= tol_y && fabsf(gz_dps) <= tol_g) ? 1U : 0U;

    if (dist_ok) {
        s->i_dist = 0.0f;
        v_cmd = 0.0f;
    } else {
#if defined(USE_MPROF_CONTROLLER)
        float p_d = FA_ApproachDistP(c->kp_dist, s->err_dist);
#else
        float p_d = c->kp_dist * s->err_dist;
#endif
        float d_d = c->kd_dist * s->d_dist;
        float next_i = (c->ki_dist > 0.0f)
                           ? clip(s->i_dist + c->ki_dist * s->err_dist * dt, -cap, cap)
                           : 0.0f;
        float trial = p_d + next_i + d_d;
        if (!((trial > cap && s->err_dist > 0.0f) || (trial < -cap && s->err_dist < 0.0f))) {
            s->i_dist = next_i;
        }
        v_cmd = clip(p_d + s->i_dist + d_d, -cap, cap);
    }

    if (yaw_ok) {
        w_cmd = 0.0f;
    } else {
        /* +gz_dps is CCW/left rotation; subtract kg*gz_dps to damp overshoot. */
        float raw_w = c->kp_yaw * s->err_yaw + c->kd_yaw * s->d_yaw - c->kg * gz_dps;
        w_cmd = clip(raw_w, -cap, cap);
    }

    if (dist_ok && yaw_ok) {
        s->aligned = 1U;
        if (s->settle_ticks < 65535U) s->settle_ticks++;
    } else {
        s->aligned = 0U;
        s->settle_ticks = 0U;
    }

#if defined(USE_MPROF_CONTROLLER)
    /* A new distant target must not jump directly to the full boosted PPS.
     * Bound increasing forward demand at ~3.18 m/s² on enc-269; braking
     * or reducing demand remains immediate. Reverse remains unchanged. */
    if (v_cmd > 0.0f) {
        float rise_limit=fmaxf(0.0f,s->v_ref)+8000.0f*dt;
        v_cmd=fminf(v_cmd,rise_limit);
    }
#endif
    /* Steering-priority desaturation keeps both wheel commands within +/-max_pps. */
    v_lim = cap - fabsf(w_cmd);
    if (v_lim < 0.0f) {
        v_cmd = 0.0f;
    } else {
        v_cmd = clip(v_cmd, -v_lim, v_lim);
    }
    s->v_ref = v_cmd;
    s->w_ref = w_cmd;
    s->left_ref  = v_cmd - w_cmd;
    s->right_ref = v_cmd + w_cmd;
    return 1U;
}

float FA_ApproachDistP(float kp_dist, float err_dist)
{
    if (!isfinite(kp_dist) || !isfinite(err_dist) || kp_dist < 0.0f) return 0.0f;
    /* Sensor error is normalized ADC, not calibrated distance (mm).
     * Increase far-approach urgency smoothly from e=0.10 to e=0.50.
     * Preserve the near-center and reverse response, and leave D/I intact. */
    float t=clip((err_dist-0.10f)/0.40f,0.0f,1.0f);
    float boost=1.0f+0.80f*t*t*(3.0f-2.0f*t);
    return kp_dist*err_dist*boost;
}

uint8_t FA_ResetAxisIntegral(float ref_pps, float meas_pps, int8_t *last_sign)
{
    if (!last_sign || !isfinite(ref_pps) || !isfinite(meas_pps)) return 0U;
    if (fabsf(ref_pps) < 1.0f && fabsf(meas_pps) < 30.0f) {
        *last_sign = 0;
        return 1U;
    }
    if (fabsf(ref_pps) < 40.0f) return 0U;
    int8_t sign = ref_pps > 0.0f ? 1 : -1;
    uint8_t reset = *last_sign && sign != *last_sign;
    *last_sign = sign;
    return reset;
}

int16_t FA_BreakawayAssist(float ref_pps, float meas_pps, int16_t pwm,
                           float vm_v, float max_pwm)
{
    if (!isfinite(ref_pps) || !isfinite(meas_pps) ||
        !isfinite(vm_v) || !isfinite(max_pwm) ||
        vm_v < 1.0f || max_pwm <= 0.0f) return pwm;
    /* 0.95 V approximates the measured 125-permille unloaded breakaway at
     * around 7.7 V. Taper to zero as speed rises; cap added assist at 150‰. */
    float ref_blend = clip((fabsf(ref_pps)-55.0f)/85.0f, 0.0f, 1.0f);
    float speed_blend = clip((90.0f-fabsf(meas_pps))/60.0f, 0.0f, 1.0f);
    float floor_pwm = fminf(fminf(150.0f,max_pwm),
                             950.0f/vm_v*ref_blend*speed_blend);
    if (floor_pwm <= 0.0f) return pwm;
    float sign = ref_pps > 0.0f ? 1.0f : -1.0f;
    if (sign*(float)pwm >= floor_pwm) return pwm;
    return (int16_t)lroundf(sign*floor_pwm);
}

int16_t FA_StepWheelPid(OneBoxSpeedPid *s, float reference, float measured, float max_pwm)
{
    static const OneBoxGains gains = {1500U, 5000U, 25U};
    float abs_ref = fabsf(reference);
    /* Taper breakaway KS below FA_FF_KNEE_PPS so tiny corrections do not slap the chassis. */
    float ks = (abs_ref < FA_FF_KNEE_PPS) ? (FA_FF_KS * (abs_ref / FA_FF_KNEE_PPS)) : FA_FF_KS;
    WheelFF ff = {ks, FA_FF_KV};
    return OneBoxSpeedPid_StepSignedFFCap(s, &gains, &ff, reference, measured, max_pwm);
}
