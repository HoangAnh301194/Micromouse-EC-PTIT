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

/* Empirically calibrated MPU6050 Z-gyro scale correction (2026-12-23):
 * 8x 180 deg manual turns (1440 deg total, zero slip) read 177.44 +/- 0.79 deg
 * per true 180.0 deg => multiply gyro rate & relative yaw by 1.0145 (+1.45%). */
#define MPROF_GYRO_Z_SCALE 1.0145f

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

    /* Validated closed-loop control gains for this speed profile (23/12/2026) */
    float kp_pos;           /* Outer longitudinal P (1/s) */
    float kp_lat;           /* Outer Kanayama lateral gain (rad/m^2) */
    float kp_yaw_straight;  /* Outer heading P during straight/arc (1/s) */
    float kp_yaw_pivot;     /* Outer angle P during pivot (1/s) */
    float kp_pos_pivot;     /* Outer anti-creep lock during pivot (1/s) */
    float kp_v;             /* Inner longitudinal velocity P (V/(m/s)) */
    float ki_v;             /* Inner longitudinal velocity I (V/m) */
    float kp_w;             /* Inner yaw rate P (V/(rad/s)) */
    float ki_w;             /* Inner yaw rate I (V/rad) */
} MProfSpeedPreset;

static const MProfSpeedPreset MPROF_PRESETS[MPROF_PRESET_COUNT] = {
    /* MPROF_PRESET_SEARCH: ~0.30 m side SS90 square with cell_mm=60 mm (a_lat = 1.88 m/s^2). */
    {
        "SEARCH",
        0.45f,
        2.20f,
        2.20f,
        MPROF_DEG2RAD(540.0f),
        MPROF_DEG2RAD(2200.0f),
        0.35f,
        0.065f,   /* raised-cosine 90° arc ≈ 204 mm + 15 + 20 + 60 = 299 mm/side */
        0.015f,
        0.020f,
        9.00f, 14.0f, 5.50f, 7.50f, 5.00f,
        2.80f, 14.0f, 0.25f, 1.40f
    },
    /* MPROF_PRESET_FAST: ~0.30 m side SS90 square with cell_mm=60 mm (a_lat = 2.34 m/s^2). */
    {
        "FAST",
        0.70f,
        2.80f,
        2.60f,
        MPROF_DEG2RAD(600.0f),
        MPROF_DEG2RAD(2400.0f),
        0.39f,
        0.065f,
        0.015f,
        0.020f,
        9.00f, 14.0f, 5.50f, 7.50f, 5.00f,
        2.80f, 14.0f, 0.25f, 1.40f
    },
    /* MPROF_PRESET_SPEED: ~0.30 m side SS90 square with cell_mm=60 mm (a_lat ≈ 2.70 m/s^2). */
    {
        "SPEED",
        0.90f,
        3.20f,
        2.90f,
        MPROF_DEG2RAD(720.0f),
        45.00f,
        0.42f,
        0.065f,
        0.015f,
        0.020f,
        9.00f, 14.0f, 5.50f, 7.50f, 5.00f,
        2.80f, 14.0f, 0.25f, 1.40f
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
