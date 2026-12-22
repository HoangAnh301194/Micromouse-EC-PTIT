#ifndef MAZE_MOTION_LIMITS_H
#define MAZE_MOTION_LIMITS_H
#include <stdint.h>
#include "encoder_onebox_core.h"

/* 269-PPR commissioning limits. Targets are wheel-equivalent physical speeds,
 * not claims of traction or closed-maze hardware qualification. */
#define MAZE_COUNTS_MM(mm) ((int32_t)((mm) / MOTION_MM_PER_COUNT + 0.5f))
#define MAZE_PPS_MM_S(mm_s) ((float)(mm_s) / MOTION_MM_PER_COUNT)
#define MAZE_RUN_SLOW_DEFAULT_PPS 1133U /* ~450 mm/s */
#define MAZE_RUN_FAST_DEFAULT_PPS 1763U /* ~700 mm/s; shared by Mode 3/4/5 */
#define MAZE_RUN_SLOW_MIN_PPS 500U
#define MAZE_RUN_SLOW_MAX_PPS 1500U
#define MAZE_RUN_FAST_MIN_PPS 800U
#define MAZE_RUN_FAST_MAX_PPS 2267U /* ~900 mm/s commissioning ceiling */
#define MAZE_MOTION_WHEEL_MAX_PPS MAZE_PPS_MM_S(1400.0f)
#define MAZE_CENTER_TOL_MM 18.0f
#define MAZE_FRONT_CENTER_TOL_MM 49.0f
#define MAZE_ARC_BRAKE_AT_MM 93.1f
#define MAZE_LOOKAHEAD_MM 120.0f
#define MAZE_ALIGN_RANGE_MM 56.0f
#define MAZE_WHEEL_DIVERGENCE_MM 60.0f
#define MAZE_NEG_TRAVEL_MM 2.3f
#define MAZE_SETTLED_PPS MAZE_PPS_MM_S(15.0f)
/* The old heading/wall gains output PPS. Preserve their physical correction
 * per unit error as a starting point, not a substitute for on-floor tuning. */
#define MAZE_LEGACY_PPS_GAIN_SCALE ((float)ONEBOX_TARGET_L / 2410.0f)
#define MAZE_MAP_SPEED_VERSION 3U

static inline uint8_t MazeMotion_SpeedsValid(uint32_t slow, uint32_t fast)
{
    return slow >= MAZE_RUN_SLOW_MIN_PPS && slow <= MAZE_RUN_SLOW_MAX_PPS &&
           fast >= MAZE_RUN_FAST_MIN_PPS && fast <= MAZE_RUN_FAST_MAX_PPS;
}

/* Version 2 stored untagged PPS values from the old firmware. Preserve the
 * map payload, but never interpret those speeds under the new limits.
 * Version 3 explicitly uses the enc-269 commissioning profile. */
static inline void MazeMotion_DecodeSpeeds(uint8_t version, uint16_t saved_slow,
                                           uint16_t saved_fast,
                                           uint16_t *slow, uint16_t *fast)
{
    *slow = MAZE_RUN_SLOW_DEFAULT_PPS;
    *fast = MAZE_RUN_FAST_DEFAULT_PPS;
    if (version == MAZE_MAP_SPEED_VERSION && MazeMotion_SpeedsValid(saved_slow, saved_fast)) {
        *slow = saved_slow;
        *fast = saved_fast;
    }
}
#endif
