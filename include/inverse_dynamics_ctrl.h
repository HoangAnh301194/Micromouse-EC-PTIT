#ifndef INVERSE_DYNAMICS_CTRL_H
#define INVERSE_DYNAMICS_CTRL_H

#include <stdint.h>
#include "vm_comp.h"

/*
 * Opt-in Type6-style Inverse Dynamics Feedforward + PI + VM Compensation Controller.
 *
 * Units: pure SI internally (m, s, rad, V). Converts to PWM permille ONLY once
 * at the output via VMComp_VoltageToPwm().
 *
 * Sign convention (verified on hardware in Phase 2.2):
 *   +v_ref     : robot forward  -> both u_l, u_r positive
 *   +omega_ref : CCW (left turn)-> right wheel forward (+), left wheel reverse (-)
 *                u_r = u_long + u_yaw,  u_l = u_long - u_yaw
 *
 * Default parameters are derived from:
 *   - Phase 1.1 no-load motor model (kV_wheel = 0.03509 V*s/rad)
 *   - Phase 2 constrained floor fit (kS_long = 0.24 V, kA_long = 0.01204 V*s^2/rad;
 *     already absorbs apparent drivetrain loss eta_app ~63-65% vs 119 g mass)
 *   - Phase 2.2 unclipped IMU yaw fit (a_z = 26.919, c_z = 24.735 ->
 *     kS_yaw = 0.459 V, kA_yaw = 0.01857 V*s^2/rad per wheel)
 *
 * Standalone opt-in module: does NOT alter existing Mode 2..5 controllers.
 */

typedef struct {
    /* Geometry */
    float wheel_radius_m;       /* 0.017 m (D=34 mm) */
    float track_width_m;        /* 0.084 m (B=84 mm) */

    /* Effective longitudinal feedforward (per wheel, SI) */
    float kS_long_v;            /* Coulomb/rolling voltage offset (V) */
    float kV_wheel_v_s_rad;     /* Back-EMF + viscous term (V*s/rad) */
    float kA_long_v_s2_rad;     /* Effective wheel inertia term (V*s^2/rad) */
    float v_eps_m_s;            /* tanh smoothing width near 0 m/s */

    /* Effective yaw feedforward (per wheel diff: u_yaw = (u_r - u_l) / 2) */
    float kS_yaw_v;             /* Static pivot yaw scrub friction voltage per wheel (V) */
    float kS_yaw_rolling_v;     /* Rolling-turn yaw scrub voltage when |v_ref| > 0 (V) */
    float kA_yaw_v_s2_rad;      /* Effective yaw inertia voltage per wheel (V*s^2/rad) */
    float w_eps_rad_s;          /* tanh smoothing width near 0 rad/s */

    /* Closed-loop PI gains (SI -> Volt) */
    float kp_v;                 /* V / (m/s) */
    float ki_v;                 /* V / m */
    float kp_w;                 /* V / (rad/s) */
    float ki_w;                 /* V / rad */

    /* Optional safety clamps (0 = use measured vm_v directly) */
    float max_wheel_voltage_v;
    float max_integrator_v;     /* Hard ceiling for each PI integrator (V) */
} InvDynParams;

typedef struct {
    float v_ref_m_s;
    float a_ref_m_s2;
    float omega_ref_rad_s;
    float alpha_ref_rad_s2;
} InvDynRef;

typedef struct {
    float u_ff_long_v;
    float u_ff_yaw_v;
    float u_fb_long_v;
    float u_fb_yaw_v;
    float u_l_v;
    float u_r_v;
    float vm_eff_v;
    float fb_headroom_v;
    int16_t pwm_l;
    int16_t pwm_r;
    uint8_t saturated;
    uint8_t fault;
} InvDynOutput;

typedef struct {
    InvDynParams params;
    float int_v_v;
    float int_w_v;
} InvDynState;

/* Total robot mass including battery. Set only while idle, before the next
 * controller initialization. Invalid presets leave the current value intact. */
uint8_t InvDyn_SetMassG(uint16_t grams);
uint16_t InvDyn_GetMassG(void);

/* Load default SI parameters from Phase 1.1 / 2 / 2.2 measurements. */
void InvDyn_DefaultParams(InvDynParams *p);

/* Initialize controller state and reset integrators. */
void InvDyn_Init(InvDynState *st, const InvDynParams *params);

/* Reset PI integrators (call on motion start/stop/abort). */
void InvDyn_Reset(InvDynState *st);

/* Execute one control tick (dt_s, e.g. 0.001f at 1 kHz).
 * Uses vm_state (if non-NULL) for filtered VM & freshness guard; otherwise
 * falls back to VM_COMP_DEFAULT_NOMINAL_V. */
void InvDyn_Step(InvDynState *st,
                 const InvDynRef *ref,
                 float v_meas_m_s,
                 float omega_meas_rad_s,
                 const VMCompState *vm_state,
                 uint32_t now_ms,
                 float dt_s,
                 InvDynOutput *out);

#endif /* INVERSE_DYNAMICS_CTRL_H */
