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
    out.p_term = sign * 300.0f * sqrtf(fabsf(error_deg));
    out.d_term = -1.15f * gz_dps;
    float desired = sign * (out.p_term + out.d_term);
    const float ramp = 320.0f + 16.0f * (float)ticks;
    if (desired > ramp) desired = ramp;
    const float min_v = fabsf(gz_dps) < 20.0f ? 110.0f : -900.0f;
    if (desired < min_v) desired = min_v;
    if (desired > PIVOT_MPROF_MAX_PPS) desired = PIVOT_MPROF_MAX_PPS;
    out.signed_pps = sign * desired;
    out.left_pps = -out.signed_pps;
    out.right_pps = out.signed_pps;
    return out;
}

#endif
