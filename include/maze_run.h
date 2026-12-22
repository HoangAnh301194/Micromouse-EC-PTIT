#ifndef MAZE_RUN_H
#define MAZE_RUN_H
#if defined(MODE_MENU_ONLY)
#include "mode_menu.h"
#include "mpu6050.h"
#include <stdint.h>
#define MAZE_RUN_SLOW_DEFAULT_PPS 1130U /* ~0.45 m/s on enc-269 (0.39735 mm/cnt) */
uint8_t MazeRun_Selected(const ModeMenu *m);
void MazeRun_Init(void);
void MazeRun_Tick(void);
uint8_t MazeRun_Busy(void);
uint8_t MazeRun_SuppressKey(void);
void MazeRun_Abort(void);
void MazeRun_StartKey(const ModeMenu *m, MPU6050_Handle_t *mpu, uint8_t resources, uint32_t now, uint8_t other_busy);
void MazeRun_Start(const ModeMenu *m, MPU6050_Handle_t *mpu, uint8_t resources, uint32_t now, uint8_t other_busy);
uint8_t MazeRun_Consume(char c,const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy);
void MazeRun_Report(void);
void MazeRun_Service(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy);
const char *MazeRun_StateText(void);
#endif
#endif
