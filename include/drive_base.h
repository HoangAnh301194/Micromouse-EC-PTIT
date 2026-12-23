#ifndef DRIVE_BASE_H
#define DRIVE_BASE_H

#include "drive_base_core.h"
#include "mpu6050.h"
#include <stdint.h>

#define DRIVE_IMU_MAX_AGE_US 3000U

/* Read fresh IMU yaw (deg) and gyro-Z (deg/s); returns 1 only when valid and within age bound. */
uint8_t DriveBase_ReadIMU(const MPU6050_Handle_t *mpu, float *yaw_deg_out, float *gz_dps_out);

/* Return fresh gyro-Z (deg/s), or 0.0f if unavailable/stale. */
float DriveBase_ReadGyroZ(const MPU6050_Handle_t *mpu);

/* Reset inner left/right wheel PIDs (does not lock motors). */
void DriveBase_ResetWheels(DriveWheel_Pair *wheels);

/* Step forward wheel speed PIDs using current encoder speeds and apply Motor_SetPairPermille. */
void DriveBase_StepForward(DriveWheel_Pair *wheels,
                           const DriveWheel_Config *cfg,
                           float ref_left_pps,
                           float ref_right_pps);

/* Run trapezoidal envelope + steering-priority desaturation + inner wheel PIDs for a corridor step. */
#if defined(USE_MPROF_CONTROLLER)
void DriveBase_StepStraightPPS(float left_pps,float right_pps,float gz_dps,
                               float lat_m,uint8_t ir_valid,float max_pwm);
#endif

void DriveBase_StepCorridor(DriveWheel_Pair *wheels,
                            const DriveWheel_Config *wcfg,
                            const DriveProfile_Config *pcfg,
                            uint32_t ticks,
                            int32_t target_counts,
                            int32_t remaining_counts,
                            float base_pps,
                            float steer_pps,
                            float max_wheel_pps,
                            float min_wheel_pps);

/* Run bidirectional soft-knee wheel PIDs for front-wall alignment and apply Motor_SetPairPermille. */
void DriveBase_StepFrontAlign(DriveWheel_Pair *wheels,
                              float left_ref_pps,
                              float right_ref_pps,
                              float max_pwm);

#endif
