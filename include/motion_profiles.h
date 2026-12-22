#ifndef MOTION_PROFILES_H
#define MOTION_PROFILES_H

#include <stdint.h>

/*
 * Centralized speed-profile presets for Layer 5 (motion_profile_ctrl).
 *
 * Replaces Type6's dozens of per-speed headers (turn_300.h..turn_1600.h) with
 * one compact SI configuration file. Because Inverse Dynamics + VMComp +
 * raised-cosine arcs share one unified set of gains across 0.30..0.90 m/s,
 * presets only specify kinematic limits (velocity, accel, turn radius).
 *
 * All lateral accelerations satisfy a_lat = v_turn^2 / r_min <= 2.70 m/s^2
 * (verified safe on floor in Phase 2.3).
 */

#define MPROF_DEG2RAD(d) ((d) * 0.017453292519943295f)

typedef enum {
    MPROF_PRESET_SEARCH = 0,  /* Run Slow / exploration */
    MPROF_PRESET_FAST   = 1,  /* Run Faster */
    MPROF_PRESET_SPEED  = 2,  /* Speedrun */
    MPROF_PRESET_COUNT  = 3
} MotionProfileId;

typedef struct {
    const char *name;

    /* Straight-line limits (SI) */
    float v_max_m_s;
    float a_acc_m_s2;
    float a_dec_m_s2;

    /* In-place pivot limits (SI) */
    float w_max_rad_s;
    float alpha_rad_s2;

    /* Smooth raised-cosine Slalom / 90 deg arc limits (SI) */
    float v_turn_m_s;
    float r_min_m;
    float arc_entry_m;
    float arc_exit_m;
} MProfSpeedPreset;

static const MProfSpeedPreset MPROF_PRESETS[MPROF_PRESET_COUNT] = {
    /* MPROF_PRESET_SEARCH: Run Slow (v=0.45 m/s, a=2.2 m/s^2, w=540 dps, v_turn=0.40 m/s) */
    {
        "SEARCH",
        0.45f,
        2.20f,
        2.20f,
        MPROF_DEG2RAD(540.0f),
        MPROF_DEG2RAD(2200.0f),
        0.40f,
        0.090f,   /* a_lat = 0.40^2 / 0.090 = 1.78 m/s^2 */
        0.025f,
        0.035f
    },
    /* MPROF_PRESET_FAST: Run Faster (v=0.70 m/s, a=2.8 m/s^2, w=600 dps, v_turn=0.50 m/s) */
    {
        "FAST",
        0.70f,
        2.80f,
        2.60f,
        MPROF_DEG2RAD(600.0f),
        MPROF_DEG2RAD(2400.0f),
        0.50f,
        0.095f,   /* a_lat = 0.50^2 / 0.095 = 2.63 m/s^2 */
        0.020f,
        0.030f
    },
    /* MPROF_PRESET_SPEED: Speedrun (v=0.90 m/s, a=3.2 m/s^2, w=720 dps, v_turn=0.60 m/s) */
    {
        "SPEED",
        0.90f,
        3.20f,
        2.90f,
        MPROF_DEG2RAD(720.0f),
        45.00f,   /* ~2578 dps^2 (matches MProf default max_yaw_accel_rad_s2) */
        0.60f,
        0.135f,   /* a_lat = 0.60^2 / 0.135 = 2.67 m/s^2 */
        0.015f,
        0.025f
    }
};

static inline const MProfSpeedPreset *MProf_GetPreset(MotionProfileId id)
{
    uint8_t idx = ((uint8_t)id < (uint8_t)MPROF_PRESET_COUNT)
                      ? (uint8_t)id
                      : (uint8_t)MPROF_PRESET_SEARCH;
    return &MPROF_PRESETS[idx];
}

#endif /* MOTION_PROFILES_H */
