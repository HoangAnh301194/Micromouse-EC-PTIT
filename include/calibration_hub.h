#ifndef CALIBRATION_HUB_H
#define CALIBRATION_HUB_H
#if defined(MODE_MENU_ONLY)
#include "mode_menu.h"
#include "ir_calibration_360.h"
#include "mpu6050.h"
void CalHub_Start(const ModeMenu *m, IRC_Context *irc, MPU6050_Handle_t *mpu, uint32_t now);
void CalHub_Tick(void);
void CalHub_Service(const ModeMenu *m, MPU6050_Handle_t *mpu, uint32_t now);
void CalHub_Abort(IRC_Context *irc);
void CalHub_Retake(const ModeMenu *m, IRC_Context *irc, MPU6050_Handle_t *mpu, uint32_t now);
void CalHub_Report(MPU6050_Handle_t *mpu);
uint8_t CalHub_Consume(char ch, const ModeMenu *m, IRC_Context *irc, MPU6050_Handle_t *mpu);
uint8_t CalHub_Busy(void);
const char *CalHub_StateText(void);
#endif
#endif
