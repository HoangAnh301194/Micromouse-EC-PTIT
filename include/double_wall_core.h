#ifndef DOUBLE_WALL_CORE_H
#define DOUBLE_WALL_CORE_H
#include <stdint.h>
#define DW_SPEED_MIN_PPS 357U
#define DW_SPEED_MAX_PPS 8000U
#define DW_LOSS_TICKS 50U /* 100 ms at 500 Hz */
#define DW_WHEEL_MAX 5500.0f /* ~2.18 m/s ceiling on enc-269 (0.39735 mm/cnt) */
#define DW_MAX_PWM 1000
#define DW_CAL_SAMPLES 150U
#define DW_DT 0.002f
typedef struct {
    float kp, ki, kd, cap;
    uint16_t speed_pps;
    uint8_t cells;
    float kg;
} DW_Config;
typedef struct {
    float integral, derivative, previous, error_l, error_r, error, p, i, d, raw, output, base, left, right;
    uint8_t initialized, wall_mask;
} DW_Core;
extern const DW_Config DW_Default;
uint8_t DW_ConfigValid(const DW_Config *c);
void DW_Reset(DW_Core *s);
uint8_t DW_Step(DW_Core *s, const DW_Config *c, uint16_t l, uint16_t r, uint16_t lr, uint16_t rr, float dt);
/* mask: bit 0 left wall, bit 1 right wall; 0 handled by loss ramp. */
uint8_t DW_StepWalls(DW_Core *s, const DW_Config *c, uint16_t l, uint16_t r, uint16_t lr, uint16_t rr, float dt, uint8_t mask);
/* IR Wall PID + Gyro Z damping fusion. */
uint8_t DW_StepFusion(DW_Core *s, const DW_Config *c, uint16_t l, uint16_t r, uint16_t lr, uint16_t rr, float gz_dps, float dt, uint8_t mask);
/* Gyro Heading Hold step when mask == 0 (no side walls present). */
uint8_t DW_StepHeading(DW_Core *s, const DW_Config *c, float target_yaw_deg, float current_yaw_deg, float gz_dps, float heading_kp);
void DW_LossRamp(DW_Core *s, float initial_base, float initial_output, uint16_t missing);
/* Open-loop PPS-to-PWM conversion, no encoder speed feedback. */
int16_t DW_FeedforwardPWM(float reference, float ks, float kv);
#endif
