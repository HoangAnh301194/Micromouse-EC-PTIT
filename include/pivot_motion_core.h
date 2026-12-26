#ifndef PIVOT_MOTION_CORE_H
#define PIVOT_MOTION_CORE_H

#include <math.h>
#include <stdint.h>

/* Shared MProf maze/standalone pivot reference; caller runs at 1 kHz and
 * owns IMU freshness, travel/translation, stall, deadline and motor guards. */
#define PIVOT_MPROF_MAX_PPS 2500.0f
#define PIVOT_MPROF_PWM_CAP 1000.0f
#define PIVOT_MPROF_ANGLE_TOL_DEG 1.6f
#define PIVOT_MPROF_GYRO_TOL_DPS 20.0f
#define PIVOT_MPROF_SETTLE_TICKS 6U

typedef struct {
    float left_pps, right_pps;
    float p_term, d_term, signed_pps;
    uint8_t in_band, done;
} PivotMotionOutput;

static inline PivotMotionOutput PivotMotion_Step(float error_deg, float gz_dps,
                                                  uint32_t ticks, uint32_t *settle_ticks)
{
    PivotMotionOutput out = {0};
    if (fabsf(error_deg) <= PIVOT_MPROF_ANGLE_TOL_DEG) {
        out.in_band = 1U;
        if (fabsf(gz_dps) < PIVOT_MPROF_GYRO_TOL_DPS) {
            if (*settle_ticks < PIVOT_MPROF_SETTLE_TICKS) ++*settle_ticks;
            out.done = (*settle_ticks >= PIVOT_MPROF_SETTLE_TICKS);
        } else {
            *settle_ticks = 0U;
        }
        return out;
    }
    *settle_ticks = 0U;
    const float sign = error_deg >= 0.0f ? 1.0f : -1.0f;
    const float abs_e = fabsf(error_deg);
    /* Keep full 2500 PPS / 300*sqrt(|e|) pivot speed above 16 deg;
     * use linear zone below 16 deg + stronger D damping to kill ringing. */
    const float p_lin = 75.0f * abs_e;
    const float p_sq = 300.0f * sqrtf(abs_e);
    out.p_term = sign * (p_lin < p_sq ? p_lin : p_sq);
    out.d_term = -1.95f * gz_dps;
    float desired = sign * (out.p_term + out.d_term);
    const float ramp = 320.0f + 16.0f * (float)ticks;
    if (desired > ramp) desired = ramp;
    const float min_v = fabsf(gz_dps) < 20.0f ? 95.0f : -1200.0f;
    if (desired < min_v) desired = min_v;
    if (desired > PIVOT_MPROF_MAX_PPS) desired = PIVOT_MPROF_MAX_PPS;
    out.signed_pps = sign * desired;
    out.left_pps = -out.signed_pps;
    out.right_pps = out.signed_pps;
    return out;
}

#endif
