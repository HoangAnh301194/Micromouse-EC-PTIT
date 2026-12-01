#include "drive_base.h"
#include "encoder.h"
#include "front_align_core.h"
#include "motor.h"
#include "system_timer.h"

uint8_t DriveBase_ReadIMU(const MPU6050_Handle_t *mpu, float *yaw_deg_out, float *gz_dps_out)
{
    MPU6050_Snapshot_t snap;
    if (mpu && MPU6050_GetSnapshot(mpu, &snap) && snap.valid &&
        (uint32_t)(micros() - snap.completed_us) <= DRIVE_IMU_MAX_AGE_US) {
        if (yaw_deg_out) *yaw_deg_out = snap.yaw_deg;
        if (gz_dps_out) *gz_dps_out = snap.gyro_z_dps;
        return 1U;
    }
    if (yaw_deg_out) *yaw_deg_out = 0.0f;
    if (gz_dps_out) *gz_dps_out = 0.0f;
    return 0U;
}

float DriveBase_ReadGyroZ(const MPU6050_Handle_t *mpu)
{
    float gz = 0.0f;
    (void)DriveBase_ReadIMU(mpu, 0, &gz);
    return gz;
}

void DriveBase_ResetWheels(DriveWheel_Pair *wheels)
{
    DriveWheel_Reset(wheels);
}

void DriveBase_StepForward(DriveWheel_Pair *wheels,
                           const DriveWheel_Config *cfg,
                           float ref_left_pps,
                           float ref_right_pps)
{
    int16_t pwm_l = 0;
    int16_t pwm_r = 0;
    DriveWheel_StepForward(wheels, cfg, ref_left_pps, ref_right_pps,
                           Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                           &pwm_l, &pwm_r);
    Motor_SetPairPermille(pwm_l, pwm_r);
}

void DriveBase_StepCorridor(DriveWheel_Pair *wheels,
                            const DriveWheel_Config *wcfg,
                            const DriveProfile_Config *pcfg,
                            uint32_t ticks,
                            int32_t target_counts,
                            int32_t remaining_counts,
                            float base_pps,
                            float steer_pps,
                            float max_wheel_pps,
                            float min_wheel_pps)
{
    float ref_l = 0.0f;
    float ref_r = 0.0f;
    float ramp = DriveProfile_Ramp(pcfg, ticks, target_counts, remaining_counts, base_pps);
    DriveBase_DesaturateDiff(base_pps * ramp, steer_pps * ramp,
                             max_wheel_pps, min_wheel_pps, &ref_l, &ref_r);
    DriveBase_StepForward(wheels, wcfg, ref_l, ref_r);
}

void DriveBase_StepFrontAlign(DriveWheel_Pair *wheels,
                              float left_ref_pps,
                              float right_ref_pps,
                              float max_pwm)
{
    int16_t pwm_l = 0;
    int16_t pwm_r = 0;
    if (wheels) {
        pwm_l = FA_StepWheelPid(&wheels->left, left_ref_pps, Encoder_GetLeftSpeedPPS(), max_pwm);
        pwm_r = FA_StepWheelPid(&wheels->right, right_ref_pps, Encoder_GetRightSpeedPPS(), max_pwm);
    }
    Motor_SetPairPermille(pwm_l, pwm_r);
}
