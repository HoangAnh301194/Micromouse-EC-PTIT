#ifndef MPROF_MAZE_ADAPTER_H
#define MPROF_MAZE_ADAPTER_H

#include <stdint.h>
#include "inverse_dynamics_ctrl.h"
#include "vm_comp.h"

/*
 * Opt-in adapter connecting Layer 3-5 (VMComp + InvDyn + Kanayama IR lateral
 * hook) into MazeRun straight-corridor control when USE_MPROF_CONTROLLER is set.
 *
 * Keeps MazeRun's existing cell graph, Floodfill/A*, LC_Step, TurnArc, and all
 * safety guards (FRONT_TOO_CLOSE, IR_STALE, etc.) completely untouched.
 *
 * Active only under -DUSE_MPROF_CONTROLLER=1.
 */

typedef struct {
    VMCompState vm;
    InvDynState inner;
    float e_lat_filt_m;     /* EMA-filtered IR lateral error (m, + = left of center) */
    float kp_lat_rad_m2;    /* Kanayama lateral gain (rad / m^2) */
    float max_w_corr_rad_s; /* Safety clamp on IR lateral yaw correction (rad/s) */
    uint8_t initialized;
} MProfMazeAdapter;

/* Initialize adapter with validated Phase 1.1/2/2.2 InvDyn + Type6 VMComp defaults. */
void MProfMaze_Init(MProfMazeAdapter *ad, float nominal_vm_v);

/* Reset PI integrators and filtered IR lateral error (call at segment/run start). */
void MProfMaze_Reset(MProfMazeAdapter *ad);

/* Update battery voltage EMA filter with raw millivolt reading (e.g. IR_GetVbatInstantMv()). */
void MProfMaze_UpdateVmMv(MProfMazeAdapter *ad, uint16_t vm_raw_mv, uint32_t now_ms);

/* Compute VM-compensated PWM pair from MazeRun's straight speed/heading references
 * and optional IR lateral wall error (ir_e_lat_m in meters, + = need turn left/CCW). */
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
                            int16_t *pwm_r_out);

#endif /* MPROF_MAZE_ADAPTER_H */
