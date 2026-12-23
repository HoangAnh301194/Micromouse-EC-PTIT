#ifndef FRONT_ALIGN_CORE_H
#define FRONT_ALIGN_CORE_H

#include <stdint.h>
#include "encoder_onebox_core.h"

#define FA_DT               0.002f
#define FA_CAL_SAMPLES      150U
#define FA_CENTER_MIN_ADC   96U
#define FA_LOSS_TICKS       150U    /* 300 ms at 500 Hz */
#define FA_SETTLE_TICKS     15U     /* 30 ms at 500 Hz */
#define FA_TOL_DIST         0.035f
#define FA_TOL_DIST_EXIT    0.050f
#define FA_TOL_YAW          0.030f
#define FA_TOL_YAW_EXIT     0.045f
#define FA_TOL_GYRO_DPS     14.0f
#define FA_TOL_GYRO_EXIT_DPS 22.0f
#define FA_FF_KS            115.0f
#define FA_FF_KV            0.095f
#define FA_FF_KNEE_PPS      140.0f

typedef struct {
    float kp_dist;
    float ki_dist;
    float kd_dist;
    float kp_yaw;
    float kd_yaw;
    float kg;
    uint16_t max_pps;
    uint16_t max_pwm;
    uint8_t hold;
} FA_Config;

typedef struct {
    float err_l, err_r;
    float err_dist, err_yaw;
    float i_dist, d_dist, prev_dist;
    float d_yaw, prev_yaw;
    float v_ref, w_ref;
    float left_ref, right_ref;
    uint16_t settle_ticks;
    uint8_t initialized;
    uint8_t aligned;
} FA_Core;

extern const FA_Config FA_Default;

uint8_t FA_ConfigValid(const FA_Config *c);
void FA_Reset(FA_Core *s);
uint8_t FA_Step(FA_Core *s, const FA_Config *c,
                uint16_t l90, uint16_t r90,
                uint16_t ref_l90, uint16_t ref_r90,
                float gz_dps, float dt);
/* MProf approach gain schedule: boost only forward approach far from wall,
 * retain original proportional response near the setpoint and when backing. */
float FA_ApproachDistP(float kp_dist, float err_dist);

/* MProf-only FA helpers; do not change the legacy wheel-PID path.
 * Equivalent wheel PPS on each body axis. Reset after true direction change
 * or settled zero demand, not on small sign jitter. */
uint8_t FA_ResetAxisIntegral(float ref_pps, float meas_pps, int8_t *last_sign);
/* Bounded voltage-domain static-friction assist, tapered by reference and
 * measured speed. Uses existing PWM limit and never assists zero demand. */
int16_t FA_BreakawayAssist(float ref_pps, float meas_pps, int16_t pwm,
                           float vm_v, float max_pwm);

int16_t FA_StepWheelPid(OneBoxSpeedPid *s, float reference, float measured, float max_pwm);

#endif
