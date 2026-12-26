"""Run the actual FD tick code against deterministic motor/sensor stubs."""
from pathlib import Path
import tempfile, subprocess, os
ROOT=Path(__file__).resolve().parents[2]
src=(ROOT/'src/calibration_hub.c').read_text(encoding='utf-8')
tick=src[src.index('#define FD_SPEED_MAX_MM_S'):src.index('static IR_Simple_Calib_t ir_ref;')]
mock=r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "front_distance_core.h"
#define USE_MPROF_CONTROLLER 1
#define MOTION_MM_PER_COUNT 0.4f
#define IR_WALL_L90 0
#define IR_WALL_R90 5
#define IR_WALL_VALID 2
#define IR_WALL_STALE 3
typedef int DriveWheel_Pair;
typedef int MPU6050_Handle_t;
typedef int IR_WallStatus;
typedef struct {uint16_t l90,r90;} Flash_FACenter;
typedef struct {uint16_t ema10_adc[6]; uint32_t scan_count,age_us;} IR_WallSnapshot;
typedef struct {uint32_t sequence,completed_us;} MPU6050_Snapshot_t;
static int32_t l,r; static float sl,sr; static uint32_t tick_id; static int ir_bad,imu_bad,locked,pl,pr;
static uint32_t micros(void){return tick_id*1000;}
static uint8_t Board_ButtonPressed(void){return 0;}
static uint8_t Board_GetClockFault(void){return 0;}
static uint8_t Motor_OutputsLocked(void){return locked;}
static void Motor_LockOutputs(void){locked=1;pl=pr=0;}
static void Motor_SetPairPermille(int a,int b){pl=a;pr=b;}
static int32_t Encoder_GetLeftCount(void){return l;}
static int32_t Encoder_GetRightCount(void){return r;}
static float Encoder_GetLeftSpeedPPS(void){return sl;}
static float Encoder_GetRightSpeedPPS(void){return sr;}
static void DriveWheel_Reset(DriveWheel_Pair *p){*p=0;}
static void MProfDrive_Reset(void){}
static IR_WallStatus Control_GetWallIRSnapshot(IR_WallSnapshot *v){memset(v,0,sizeof *v);v->scan_count=tick_id;v->age_us=ir_bad?4000:500;v->ema10_adc[0]=v->ema10_adc[5]=100;return ir_bad?IR_WALL_STALE:IR_WALL_VALID;}
static uint8_t MPU6050_GetSnapshot(const MPU6050_Handle_t *p, MPU6050_Snapshot_t *m){(void)p;m->sequence=tick_id;m->completed_us=micros()-(imu_bad?4000:500);return 1;}
static uint8_t DriveBase_ReadIMU(const MPU6050_Handle_t *p,float *a,float *g){(void)p;*a=*g=0;return !imu_bad;}
static float DriveHeading_WrapDeg(float a){return a;}
static float DriveHeading_Steer(float a,float b,float c,float d,float e,float f){(void)a;(void)b;(void)c;(void)d;(void)e;return f;}
static void MProfDrive_StepFrontAlignPPS(float a,float b,float c,float d,float g,uint8_t h,float cap,int16_t *x,int16_t *y){(void)c;(void)d;(void)g;(void)h;(void)cap;assert(a<=0&&b<=0);*x=(int16_t)lroundf(a*2);*y=(int16_t)lroundf(b*2);}
'''
main=r'''
static void run_tick(void){tick_id++;CalHub_Tick();}
static void start(void){l=r=0;sl=sr=0;locked=ir_bad=imu_bad=0;fd_running=1;fd_done=fd_pass=0;fd_l0=fd_r0=0;fd_center.l90=fd_center.r90=1000;fd_leg_tick=fd_settle=fd_stall=0;fd_paused=fd_pause_count=fd_fresh_count=fd_bad_mask=0;fd_pause_ms=fd_bad_ms=0;fd_reset_drive();}
int main(void){
 start();for(int i=0;i<20;i++)run_tick();assert(pl<=0&&pr<=0&&pl+pr<0);ir_bad=1;run_tick();assert(pl==0&&pr==0&&fd_paused&&!locked);ir_bad=0;
 for(int i=0;i<3;i++){run_tick();assert(pl==0&&pr==0);}assert(!fd_paused&&!locked);for(int i=0;i<20;i++)run_tick();assert(pl<=0&&pr<=0&&pl+pr<0);
 imu_bad=1;for(int i=0;i<49;i++){run_tick();assert(!locked&&pl==0&&pr==0);}run_tick();assert(locked&&fd_done&&!strcmp(fd_fault,"IMU_STALE"));
 start();l=r=-299;for(int i=0;i<160;i++){run_tick();assert(pl==0&&pr==0);}assert(locked&&fd_done&&!fd_fault&&fd_phase_to==1&&fd_phase_x100==11960);
 start();l=r=-310;run_tick();assert(locked&&!strcmp(fd_fault,"FD_POSITION_LIMIT"));
 puts("FD_ONE_WAY_TICK_RECOVERY_PASS");return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.c').write_text(mock+tick+main);exe=p/('t.exe' if os.name=='nt' else 't')
 subprocess.run(['gcc','-std=c99','-I'+str(ROOT/'include'),str(p/'t.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
