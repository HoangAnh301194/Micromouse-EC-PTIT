#ifndef MOTOR_LOAD_TEST_H
#define MOTOR_LOAD_TEST_H

#include <stdint.h>
#include "mode_menu.h"

/* Bounded Motor & Encoder Step/Load Test for MODE_MENU_ONLY.
 * Supports Open-Loop PWM Step, Closed-Loop WheelSpeedPid Step, and PWM Ramp
 * to compare no-load (lifted) vs loaded (on-floor) response. */
void MTEST_Init(void);
uint8_t MTEST_Consume(char c, const ModeMenu *menu, uint8_t resources,
                      uint32_t now_ms, uint8_t other_busy);
void MTEST_Tick(void);
void MTEST_Service(uint32_t now_ms);
void MTEST_Abort(void);
void MTEST_HostPing(void);
uint8_t MTEST_Busy(void);

#endif
