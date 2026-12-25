#include "inverse_dynamics_ctrl.h"

#include <math.h>
#include <string.h>

/* Treat the 119 g floor measurement as the nominal 120 g preset to
 * preserve the validated feedforward exactly at power-up. */
#define NOMINAL_MASS_G 120U
static volatile uint16_t robot_mass_g = NOMINAL_MASS_G;

uint8_t InvDyn_SetMassG(uint16_t grams)
{
    if (grams != NOMINAL_MASS_G && grams != 130U) return 0U;
    robot_mass_g = grams;
    return 1U;
}

uint16_t InvDyn_GetMassG(void)
{
    return robot_mass_g;
}

static float ClampF(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float SafeTanh(float x, float eps)
{
    if (eps <= 1e-6f) {
        return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
    }
    return tanhf(x / eps);
}

void InvDyn_DefaultParams(InvDynParams *p)
{
    if (!p) return;
    p->wheel_radius_m = 0.017f;
    p->track_width_m = 0.084f;

    /* Phase 1.1 kV + Phase 2 constrained floor fit (tuned +0.06 V on kS_long from v16 A/B cruise log). */
    p->kS_long_v = 0.30f;
    p->kV_wheel_v_s_rad = 0.03509f;
    /* Phase 1.1 mean no-load kA stays fixed. Only the extra inertia
     * reflected by translation scales with mass (constant drivetrain loss).
     * Battery position is unknown, so retain the measured yaw fit. */
    const float ka_motor = (0.001474f + 0.001495f) * 0.5f;
    const float ka_floor = 0.01204f;
    const float delta = ((float)InvDyn_GetMassG() - NOMINAL_MASS_G) / NOMINAL_MASS_G;
    p->kA_long_v_s2_rad = ka_floor + (ka_floor - ka_motor) * delta;
    p->v_eps_m_s = 0.04f;

    /* Phase 2.2 unclipped IMU yaw fit + Phase 2.3 rolling-turn scrub reduction. */
    p->kS_yaw_v = 0.459f;
    p->kS_yaw_rolling_v = 0.220f;
    p->kA_yaw_v_s2_rad = 0.01857f;
    p->w_eps_rad_s = 0.50f;

    /* Smoothed SI PI gains (eliminated ±1.5 deg straight/settle wobble from v18 log). */
    p->kp_v = 2.8f;
    p->ki_v = 14.0f;
    p->kp_w = 0.25f;
    p->ki_w = 1.40f;

    p->max_wheel_voltage_v = 0.0f; /* 0 = clamp dynamically at measured VM */
    p->max_integrator_v = 2.50f;
}

void InvDyn_Init(InvDynState *st, const InvDynParams *params)
{
    if (!st) return;
    if (params) {
        st->params = *params;
    } else {
        InvDyn_DefaultParams(&st->params);
    }
    InvDyn_Reset(st);
}

void InvDyn_Reset(InvDynState *st)
{
    if (!st) return;
    st->int_v_v = 0.0f;
    st->int_w_v = 0.0f;
}

void InvDyn_Step(InvDynState *st,
                 const InvDynRef *ref,
                 float v_meas_m_s,
                 float omega_meas_rad_s,
                 const VMCompState *vm_state,
                 uint32_t now_ms,
                 float dt_s,
                 InvDynOutput *out)
{
    const InvDynParams *p;
    float vm_eff;
    float v_limit;
    float wheel_w_long;
    float wheel_a_long;
    float wheel_w_yaw;
    float roll_blend;
    float ks_yaw_eff;
    float u_ff_long;
    float u_ff_yaw;
    float u_ff_r;
    float u_ff_l;
    float fb_headroom;
    float err_v;
    float err_w;
    float int_cap;
    float u_fb_long;
    float u_fb_yaw;
    float u_long_tot;
    float u_yaw_tot;
    float u_r;
    float u_l;
    float peak;
    uint8_t saturated = 0U;

    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!st || !ref || !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f ||
        !isfinite(ref->v_ref_m_s) || !isfinite(ref->a_ref_m_s2) ||
        !isfinite(ref->omega_ref_rad_s) || !isfinite(ref->alpha_ref_rad_s2) ||
        !isfinite(v_meas_m_s) || !isfinite(omega_meas_rad_s)) {
        out->fault = 1U;
        return;
    }

    p = &st->params;
    if (p->wheel_radius_m <= 1e-4f || p->track_width_m <= 1e-4f) {
        out->fault = 1U;
        return;
    }

    vm_eff = vm_state ? VMComp_GetEffectiveV(vm_state, now_ms) : VM_COMP_DEFAULT_NOMINAL_V;
    v_limit = (p->max_wheel_voltage_v > 0.0f && p->max_wheel_voltage_v < vm_eff)
                  ? p->max_wheel_voltage_v
                  : vm_eff;

    /* 1. Inverse Dynamics Feedforward (pure SI -> Volt per wheel) */
    wheel_w_long = ref->v_ref_m_s / p->wheel_radius_m;
    wheel_a_long = ref->a_ref_m_s2 / p->wheel_radius_m;
    wheel_w_yaw = (0.5f * p->track_width_m / p->wheel_radius_m) * ref->omega_ref_rad_s;

    u_ff_long = p->kS_long_v * SafeTanh(ref->v_ref_m_s, p->v_eps_m_s)
              + p->kV_wheel_v_s_rad * wheel_w_long
              + p->kA_long_v_s2_rad * wheel_a_long;

    /* Smoothly blend static pivot scrub (kS_yaw_v) -> rolling scrub (kS_yaw_rolling_v)
     * as forward speed increases, eliminating the ~5% tight-radius bias seen in Phase 2.3
     * while keeping v_ref == 0 pivot feedforward 100% identical. */
    roll_blend = SafeTanh(fabsf(ref->v_ref_m_s), 0.12f);
    roll_blend *= roll_blend;
    ks_yaw_eff = p->kS_yaw_v * (1.0f - roll_blend)
               + ((p->kS_yaw_rolling_v > 0.0f) ? p->kS_yaw_rolling_v : p->kS_yaw_v) * roll_blend;

    u_ff_yaw = ks_yaw_eff * SafeTanh(ref->omega_ref_rad_s, p->w_eps_rad_s)
             + p->kV_wheel_v_s_rad * wheel_w_yaw
             + p->kA_yaw_v_s2_rad * ref->alpha_ref_rad_s2;

    u_ff_r = u_ff_long + u_ff_yaw;
    u_ff_l = u_ff_long - u_ff_yaw;

    /* 2. Type6-style available feedback voltage headroom for anti-windup */
    fb_headroom = VMComp_AvailableFeedbackV(v_limit, u_ff_l, u_ff_r);
    int_cap = (p->max_integrator_v > 0.0f && p->max_integrator_v < fb_headroom)
                  ? p->max_integrator_v
                  : fb_headroom;

    /* 3. Longitudinal & Yaw PI Feedback with conditional integration + clamp */
    err_v = ref->v_ref_m_s - v_meas_m_s;
    err_w = ref->omega_ref_rad_s - omega_meas_rad_s;

    if (fb_headroom > 0.01f) {
        float ki_v_eff = p->ki_v;
        /* P0: Rapidly unwind stored longitudinal integral when it opposes
         * active deceleration or pushes the robot above reference speed
         * (prevents high-speed drag windup +0.6..+1.1 V from causing
         * v_in overspeed into turns and terminal stop overshoot). */
        if (st->int_v_v * err_v < 0.0f &&
            (fabsf(err_v) > 0.025f || ref->a_ref_m_s2 * st->int_v_v < -0.02f ||
             fabsf(ref->v_ref_m_s) < 0.04f)) {
            float decay = fmaxf(0.0f, 1.0f - 45.0f * dt_s);
            st->int_v_v *= decay;
            ki_v_eff = 3.5f * p->ki_v;
        }
        st->int_v_v = ClampF(st->int_v_v + ki_v_eff * err_v * dt_s, -int_cap, int_cap);
        st->int_w_v = ClampF(st->int_w_v + p->ki_w * err_w * dt_s, -int_cap, int_cap);
    } else {
        /* Back off slightly when completely saturated by FF (no windup). */
        st->int_v_v *= 0.99f;
        st->int_w_v *= 0.99f;
    }

    u_fb_long = ClampF(p->kp_v * err_v + st->int_v_v, -fb_headroom, fb_headroom);
    u_fb_yaw = ClampF(p->kp_w * err_w + st->int_w_v, -fb_headroom, fb_headroom);

    /* 4. Yaw-priority Voltage Mixer (u_r = u_long + u_yaw, u_l = u_long - u_yaw) */
    u_long_tot = u_ff_long + u_fb_long;
    u_yaw_tot = ClampF(u_ff_yaw + u_fb_yaw, -v_limit, v_limit);

    u_r = u_long_tot + u_yaw_tot;
    u_l = u_long_tot - u_yaw_tot;
    peak = fmaxf(fabsf(u_r), fabsf(u_l));
    if (peak > v_limit) {
        /* Preserve yaw command first, reduce longitudinal component to fit within v_limit. */
        float long_cap = v_limit - fabsf(u_yaw_tot);
        u_long_tot = ClampF(u_long_tot, -long_cap, long_cap);
        u_r = u_long_tot + u_yaw_tot;
        u_l = u_long_tot - u_yaw_tot;
        saturated = 1U;
    }

    /* 5. Final single conversion from Volt -> PWM permille with VM compensation */
    out->u_ff_long_v = u_ff_long;
    out->u_ff_yaw_v = u_ff_yaw;
    out->u_fb_long_v = u_fb_long;
    out->u_fb_yaw_v = u_fb_yaw;
    out->u_l_v = u_l;
    out->u_r_v = u_r;
    out->vm_eff_v = vm_eff;
    out->fb_headroom_v = fb_headroom;
    out->pwm_l = VMComp_VoltageToPwm(u_l, vm_eff);
    out->pwm_r = VMComp_VoltageToPwm(u_r, vm_eff);
    out->saturated = saturated;
    out->fault = 0U;
}
