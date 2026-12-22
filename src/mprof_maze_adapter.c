#include "mprof_maze_adapter.h"
#include "motion_profiles.h"
#include <math.h>
#include <string.h>

static float ClampF(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void MProfMaze_Init(MProfMazeAdapter *ad, float nominal_vm_v)
{
    InvDynParams p;
    if (!ad) return;
    memset(ad, 0, sizeof(*ad));

    VMComp_Init(&ad->vm, VM_COMP_DEFAULT_ALPHA,
                (nominal_vm_v > 1.0f) ? nominal_vm_v : VM_COMP_DEFAULT_NOMINAL_V);

    InvDyn_DefaultParams(&p);
    /* Match validated smooth floor gains from include/motion_profiles.h (23/12/2026) */
    p.kp_v = 2.80f;
    p.ki_v = 14.0f;
    p.kp_w = 0.25f;
    p.ki_w = 1.40f;
    InvDyn_Init(&ad->inner, &p);

    ad->e_lat_filt_m = 0.0f;
    ad->kp_lat_rad_m2 = 14.0f;     /* Same Kanayama gain validated in v18 SS90 runs */
    ad->max_w_corr_rad_s = 3.00f;  /* Safe limit inside corridor */
    ad->initialized = 1U;
}

void MProfMaze_Reset(MProfMazeAdapter *ad)
{
    if (!ad) return;
    InvDyn_Reset(&ad->inner);
    ad->e_lat_filt_m = 0.0f;
}

void MProfMaze_UpdateVmMv(MProfMazeAdapter *ad, uint16_t vm_raw_mv, uint32_t now_ms)
{
    if (!ad || !ad->initialized || vm_raw_mv == 0U) return;
    VMComp_UpdateMv(&ad->vm, vm_raw_mv, now_ms);
}

void MProfMaze_StepStraight(MProfMazeAdapter *ad,
                            float v_ref_m_s,
                            float omega_ref_rad_s,
                            float v_meas_m_s,
                            float omega_meas_rad_s,
                            float ir_e_lat_m,
                            uint8_t ir_wall_valid,
                            uint32_t now_ms,
                            float dt_s,
                            int16_t *pwm_l_out,
                            int16_t *pwm_r_out)
{
    InvDynRef ref;
    InvDynOutput out;
    float w_ir_corr = 0.0f;

    if (!pwm_l_out || !pwm_r_out) return;
    if (!ad || !ad->initialized || !isfinite(v_ref_m_s) || !isfinite(omega_ref_rad_s) ||
        !isfinite(v_meas_m_s) || !isfinite(omega_meas_rad_s) ||
        !isfinite(dt_s) || dt_s <= 0.0f || dt_s > 0.05f) {
        *pwm_l_out = 0;
        *pwm_r_out = 0;
        return;
    }

    if (ir_wall_valid && isfinite(ir_e_lat_m)) {
        float clamped = ClampF(ir_e_lat_m, -0.015f, 0.015f);
        ad->e_lat_filt_m += 0.25f * (clamped - ad->e_lat_filt_m);
        w_ir_corr = ClampF(ad->kp_lat_rad_m2 * fabsf(v_ref_m_s) * ad->e_lat_filt_m,
                           -ad->max_w_corr_rad_s, ad->max_w_corr_rad_s);
    } else {
        /* Smoothly bleed out lateral correction when corridor walls open */
        ad->e_lat_filt_m *= 0.85f;
    }

    ref.v_ref_m_s = v_ref_m_s;
    ref.a_ref_m_s2 = 0.0f;
    ref.omega_ref_rad_s = omega_ref_rad_s + w_ir_corr;
    ref.alpha_ref_rad_s2 = 0.0f;

    InvDyn_Step(&ad->inner, &ref, v_meas_m_s, omega_meas_rad_s * MPROF_GYRO_Z_SCALE,
                &ad->vm, now_ms, dt_s, &out);

    *pwm_l_out = out.pwm_l;
    *pwm_r_out = out.pwm_r;
}
