#ifndef FRONT_ALIGN_H
#define FRONT_ALIGN_H
#include "mode_menu.h"
#include "mpu6050.h"
#include "front_align_core.h"
#if defined(MODE_MENU_ONLY)
void FA_Tick(void);
void FA_Service(uint32_t now, MPU6050_Handle_t *mpu);
void FA_Abort(void);
void FA_Ping(void);
uint8_t FA_Busy(void);
uint8_t FA_SuppressKey(void);
void FA_Report(void);
void FA_ResetSession(void);
void FA_Live(void);
void FA_Start(const ModeMenu *menu, uint8_t resources, uint32_t now);
uint8_t FA_Consume(char c, const ModeMenu *menu, uint32_t now);
const FA_Config *FA_GetConfig(void);
/* Snapshot runtime tuning for finite MProf alignment; hold is always zero. */
void FA_ReadMotionConfig(FA_Config *out);
#endif
#endif
