#ifndef TURN_ARC_H
#define TURN_ARC_H

#include "mode_menu.h"
#include "mpu6050.h"

#if defined(MODE_MENU_ONLY)
void TA_Tick(void);
void TA_Service(uint32_t now, MPU6050_Handle_t *mpu);
void TA_Start(const ModeMenu *menu, uint8_t resources, uint32_t now);
void TA_Abort(void);
void TA_Ping(void);
uint8_t TA_Busy(void);
uint8_t TA_SuppressKey(void);
void TA_Report(void);
void TA_SelectPreset(uint8_t kind);
uint8_t TA_Consume(char c, const ModeMenu *menu, uint32_t now);
#endif

#endif
