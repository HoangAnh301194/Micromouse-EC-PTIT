#ifndef MOTOR_LOAD_TEST_H
#define MOTOR_LOAD_TEST_H

#include <stdint.h>
#include "mode_menu.h"
#include "mpu6050.h"

/* Bounded Motor, Encoder & High-Speed Straight Hold Test for MODE_MENU_ONLY.
 * Modes:
 *   0 = Open-Loop PWM Step (-1000..1000 permille, up to 100% MAX)
 *   1 = Closed-Loop WheelSpeedPid Step (-20000..20000 PPS)
 *   2 = Open-Loop PWM Ramp
 *   3 = Closed-Loop Multi-Step PID Dynamic Transition
 *   4 = Continuous Open-Loop PWM Up/Down Ramp
 *   5 = Straight Position + MPU Heading Hold + Active Braking (target counts) */
void MTEST_Init(MPU6050_Handle_t *mpu);
uint8_t MTEST_Consume(char c, const ModeMenu *menu, uint8_t resources,
                      uint32_t now_ms, uint8_t other_busy);
void MTEST_Tick(void);
void MTEST_Service(uint32_t now_ms);
void MTEST_Abort(void);
void MTEST_HostPing(void);
uint8_t MTEST_Busy(void);

#endif
