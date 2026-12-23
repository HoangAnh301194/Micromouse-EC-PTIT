#ifndef DOUBLE_WALL_H
#define DOUBLE_WALL_H
#include "mode_menu.h"
#include "mpu6050.h"
#if defined(MODE_MENU_ONLY)
void DW_Tick(void);
void DW_Service(uint32_t now,MPU6050_Handle_t *mpu);
void DW_Abort(void);
void DW_Ping(void);
uint8_t DW_Busy(void);
uint8_t DW_SuppressKey(void);
void DW_Report(void);
void DW_ResetCalibration(void);
void DW_Live(void);
void DW_Start(const ModeMenu *menu,uint8_t resources,uint32_t now);
void DW_OnPivotResult(uint8_t reason,int32_t pivot_dl,int32_t pivot_dr);
uint8_t DW_Consume(char c,const ModeMenu *menu,uint32_t now,uint8_t resources,uint8_t other_busy);
#endif
#endif
