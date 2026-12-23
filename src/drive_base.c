#include "drive_base.h"
#include "encoder.h"
#include "front_align_core.h"
#include "motor.h"
#include "system_timer.h"
#if defined(USE_MPROF_CONTROLLER)
#include "motion_profiles.h"
#include "mprof_maze_adapter.h"

static const MPU6050_Handle_t *s_last_mpu = 0;
static uint8_t s_yaw_seeded = 0U;
static float s_prev_raw_yaw_deg = 0.0f;
static float s_scaled_yaw_deg = 0.0f;
static float s_last_gz_dps = 0.0f;
static uint32_t s_last_imu_us = 0U;

static float WrapDeg180(float deg)
{
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}
#endif

uint8_t DriveBase_ReadIMU(const MPU6050_Handle_t *mpu, float *yaw_deg_out, float *gz_dps_out)
{
    MPU6050_Snapshot_t snap;
    uint32_t now_us = micros();
    if (mpu && MPU6050_GetSnapshot(mpu, &snap) && snap.valid &&
        (uint32_t)(now_us - snap.completed_us) <= DRIVE_IMU_MAX_AGE_US) {
#if defined(USE_MPROF_CONTROLLER)
        if (!s_yaw_seeded || s_last_mpu != mpu ||
            (uint32_t)(now_us - s_last_imu_us) > 250000U) {
            s_last_mpu = mpu;
            s_prev_raw_yaw_deg = snap.yaw_deg;
            s_scaled_yaw_deg = snap.yaw_deg;
            s_yaw_seeded = 1U;
        } else {
            float dy = WrapDeg180(snap.yaw_deg - s_prev_raw_yaw_deg);
            s_prev_raw_yaw_deg = snap.yaw_deg;
            s_scaled_yaw_deg = WrapDeg180(s_scaled_yaw_deg + dy * MPROF_GYRO_Z_SCALE);
        }
        s_last_gz_dps = snap.gyro_z_dps * MPROF_GYRO_Z_SCALE;
        s_last_imu_us = now_us;
        if (yaw_deg_out) *yaw_deg_out = s_scaled_yaw_deg;
        if (gz_dps_out) *gz_dps_out = s_last_gz_dps;
#else
        if (yaw_deg_out) *yaw_deg_out = snap.yaw_deg;
        if (gz_dps_out) *gz_dps_out = snap.gyro_z_dps;
#endif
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
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_Reset();
#endif
}

void DriveBase_StepForward(DriveWheel_Pair *wheels,
                           const DriveWheel_Config *cfg,
                           float ref_left_pps,
                           float ref_right_pps)
{
    int16_t pwm_l = 0;
    int16_t pwm_r = 0;
#if defined(USE_MPROF_CONTROLLER)
    uint8_t has_gz = (s_yaw_seeded && (uint32_t)(micros() - s_last_imu_us) <= 5000U) ? 1U : 0U;
    float max_pwm = cfg ? cfg->max_pwm : 1000.0f;
    (void)wheels;
    MProfDrive_StepPPS(ref_left_pps, ref_right_pps,
                       Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                       s_last_gz_dps, has_gz, 0.0f, 0U, max_pwm,
                       &pwm_l, &pwm_r);
#else
    DriveWheel_StepForward(wheels, cfg, ref_left_pps, ref_right_pps,
                           Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                           &pwm_l, &pwm_r);
#endif
    Motor_SetPairPermille(pwm_l, pwm_r);
}

#if defined(USE_MPROF_CONTROLLER)
void DriveBase_StepStraightPPS(float left_pps,float right_pps,float gz_dps,
                               float lat_m,uint8_t ir_valid,float max_pwm){
    int16_t pl=0,pr=0;
    MProfDrive_StepPPS(left_pps,right_pps,Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),
                       gz_dps,1U,lat_m,ir_valid,max_pwm,&pl,&pr);
    Motor_SetPairPermille(pl,pr);
}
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
#if defined(USE_MPROF_CONTROLLER)
    uint8_t has_gz = (s_yaw_seeded && (uint32_t)(micros() - s_last_imu_us) <= 5000U) ? 1U : 0U;
    (void)wheels;
    MProfDrive_StepFrontAlignPPS(left_ref_pps, right_ref_pps,
                       Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                       s_last_gz_dps, has_gz, max_pwm, &pwm_l, &pwm_r);
#else
    if (wheels) {
        pwm_l = FA_StepWheelPid(&wheels->left, left_ref_pps, Encoder_GetLeftSpeedPPS(), max_pwm);
        pwm_r = FA_StepWheelPid(&wheels->right, right_ref_pps, Encoder_GetRightSpeedPPS(), max_pwm);
    }
#endif
    Motor_SetPairPermille(pwm_l, pwm_r);
}
