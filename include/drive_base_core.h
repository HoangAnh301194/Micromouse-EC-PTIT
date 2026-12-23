#ifndef DRIVE_BASE_CORE_H
#define DRIVE_BASE_CORE_H

#include "encoder_onebox_core.h"
#include <stdint.h>

#define DRIVE_WALL_DEBOUNCE_DEFAULT 3U

/* Trapezoidal speed-envelope parameters for N-cell corridor segments. */
typedef struct {
    uint16_t ramp_ticks;    /* Startup acceleration ramp length in control ticks. */
    int32_t decel_counts;   /* Maximum deceleration window (encoder counts) before target. */
    int32_t min_decel_win;  /* Minimum deceleration window clamp (encoder counts). */
    float min_start_frac;   /* Initial speed fraction [0..1] at tick 0. */
    float min_end_pps;      /* Minimum target wheel speed (PPS) while braking to end. */
} DriveProfile_Config;

/* Unified symmetric inner wheel PID + feedforward controller config. */
typedef struct {
    OneBoxGains gains;
    WheelFF ff;
    float max_pwm;
} DriveWheel_Config;

/* Persistent inner wheel PID state for left and right wheels. */
typedef struct {
    OneBoxSpeedPid left;
    OneBoxSpeedPid right;
} DriveWheel_Pair;

extern const DriveProfile_Config DriveProfile_CorridorDefault;
extern const DriveWheel_Config DriveWheel_CorridorDefault;

/* Compute trapezoidal speed scaling factor in [0.0f, 1.0f] for current progress. */
float DriveProfile_Ramp(const DriveProfile_Config *cfg,
                        uint32_t ticks,
                        int32_t target_counts,
                        int32_t remaining_counts,
                        float base_pps);

/* Explore corridor longitudinal envelope in PPS. Distance is remaining
 * counts to the current verified stopping target, not cumulative leg length.
 * A newly extended target may relax braking, but upward reference slew
 * remains bounded. Downward safety limits take priority. */
float DriveProfile_ExplorePps(float desired_pps, float end_pps,
                             int32_t remaining_counts, float prev_pps,
                             float accel_pps2, float decel_pps2, float dt_s);

/* Apply steering-priority desaturation when outer wheel exceeds max_wheel_pps,
 * shifting both wheel references down symmetrically while preserving differential. */
void DriveBase_DesaturateDiff(float base_pps,
                              float steer_pps,
                              float max_wheel_pps,
                              float min_wheel_pps,
                              float *left_pps,
                              float *right_pps);

/* Reset both left and right inner wheel PID states. */
void DriveWheel_Reset(DriveWheel_Pair *wheels);

/* Step unidirectional forward inner wheel PIDs (+FF, clamped to [0, max_pwm]). */
void DriveWheel_StepForward(DriveWheel_Pair *wheels,
                            const DriveWheel_Config *cfg,
                            float ref_left_pps,
                            float ref_right_pps,
                            float meas_left_pps,
                            float meas_right_pps,
                            int16_t *pwm_left_out,
                            int16_t *pwm_right_out);

/* Nominal forward PWM cap plus differential-only headroom. The higher
 * speed-reference wheel gets a smoothly increasing reserve (full at
 * 1000 PPS reference difference); the other remains at the nominal cap.
 * Each PID integrates against its own actual cap, at most 1000 permille. */
void DriveWheel_StepForwardReserve(DriveWheel_Pair *wheels,
                                    const DriveWheel_Config *cfg,
                                    float reserve_pwm,
                                    float ref_left_pps, float ref_right_pps,
                                    float meas_left_pps, float meas_right_pps,
                                    int16_t *pwm_left_out, int16_t *pwm_right_out);

/* Step signed bidirectional inner wheel PIDs (+FF, clamped to [-max_pwm, max_pwm]). */
void DriveWheel_StepSigned(DriveWheel_Pair *wheels,
                           const DriveWheel_Config *cfg,
                           float ref_left_pps,
                           float ref_right_pps,
                           float meas_left_pps,
                           float meas_right_pps,
                           int16_t *pwm_left_out,
                           int16_t *pwm_right_out);

/* Debounced wall-presence hysteresis step (bitmask transition requires required_samples). */
uint8_t DriveWall_PresenceStep(uint8_t current,
                               uint16_t adc,
                               uint16_t on_th,
                               uint16_t off_th,
                               uint16_t *debounce_count,
                               uint16_t required_samples);

/* Compute immediate 2-bit wall mask (bit 0 = left, bit 1 = right) against thresholds. */
uint8_t DriveWall_Mask(uint16_t left_adc,
                       uint16_t right_adc,
                       uint16_t th_left,
                       uint16_t th_right);

/* Sort a calibration buffer in place, extract p10/median/p90, and return 1 if quality passes. */
uint8_t DriveCal_Summarize(uint16_t *samples,
                           uint16_t count,
                           uint16_t min_p10_adc,
                           uint16_t *med_out,
                           uint16_t *p10_out,
                           uint16_t *p90_out);

/* Normalize an angle difference in degrees into [-180.0f, +180.0f]. */
float DriveHeading_WrapDeg(float deg);

/* Compute steering differential PPS (left = base + steer, right = base - steer)
 * to hold target_yaw_deg using CCW-positive IMU yaw (deg) and gyro-Z (deg/s). */
float DriveHeading_Steer(float target_yaw_deg,
                         float current_yaw_deg,
                         float gz_dps,
                         float heading_kp,
                         float gyro_kd,
                         float cap_pps);

/* Compute repulsive diagonal post-avoidance steering PPS from L45/R45 excess
 * above thresholds (positive steers right away from L45, negative left from R45). */
float DriveDiag_PostSteer(uint16_t l45_adc,
                          uint16_t r45_adc,
                          uint16_t post_th_l45,
                          uint16_t post_th_r45,
                          float post_kp,
                          float post_cap_pps);

#endif
