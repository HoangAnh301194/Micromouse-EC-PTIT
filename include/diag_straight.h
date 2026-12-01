#ifndef DIAG_STRAIGHT_H
#define DIAG_STRAIGHT_H

#include "mode_menu.h"
#include "mpu6050.h"

#if defined(MODE_MENU_ONLY)
void DIAG_Tick(void);
void DIAG_Service(uint32_t now, MPU6050_Handle_t *mpu);
void DIAG_Start(const ModeMenu *menu, uint8_t resources, uint32_t now);
void DIAG_Abort(void);
void DIAG_Ping(void);
uint8_t DIAG_Busy(void);
uint8_t DIAG_SuppressKey(void);
void DIAG_Report(void);
uint8_t DIAG_Consume(char c, const ModeMenu *menu, uint32_t now);
#endif

#endif
