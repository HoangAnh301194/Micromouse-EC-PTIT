#if defined(MODE_MENU_ONLY)
#include "maze_run.h"
#ifdef DIAG_FUSION_SHADOW
#include "diagonal_fusion_core.h"
#endif
#include "maze_core.h"
#include "maze_path.h"
#include "drive_base.h"
#include "double_wall_core.h"
#include "front_align_core.h"
#include "longitudinal_cal_core.h"
#include "turn_arc_approach.h"
#include "turn_arc_core.h"
#include "arc_diag_trace.h"
#include "arc_diag_wire.h"
#include "arc_diag_tune.h"
#include "mode_test_resources.h"
#include "flash_storage.h"
#include "flash_record_format.h"
#include "control.h"
#include "ir_sensor.h"
#include "motor.h"
#include "encoder.h"
#include "board.h"
#include "bt_debug.h"
#include "system_timer.h"
#include "stm32f4xx.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#define RES_ALL (TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER|TEST_RES_MOTOR)
#define SLOW_PWM 1000.0f
#define SLOW_STEER_RESERVE_PWM 0.0f
#define SLOW_PIVOT_PWM 1000.0f
#define MAX_STEPS 512U
#define MAP_RECORD_MAX (MAZE_PERSIST_MAX+4U)
#define OBS_TIMEOUT 1000U
#define CENTER_TOL_COUNTS 240L
#define ARC_APPROACH_LIMIT_MM 110.0f
#define ARC_EXIT_MAX_MM (0.75f * ONEBOX_CELL_MM)
#define FAST_DECEL_PPS2 16000.0f
#define FAST_TURN_PRESET TURN_ARC_SS90F
#define MAZE_ARC_WHEEL_SAFE_PPS TURN_ARC_WHEEL_MAX_PPS
#define MAZE_ARC_SPEED_MM_S 335.0f
#define MAZE_ARC_MAX_W_DPS 280.0f
#define MAZE_ARC_ALPHA_DPS2 6000.0f
#define MAZE_ARC_ENTRY_MM 3.5f
#define MAZE_ARC_EXIT_MM 7.0f
#define MAZE_ARC_ANGLE_KP 13.5f
#define MAZE_ARC_GYRO_RATE_KP 0.55f
#define IR_WALL_CENTER_DIST_MM 42.0f
#define PATH_ACCEL_MM_S2 2000.0f
#define PATH_START_ACCEL_MM_S2 1800.0f
#define PATH_RAD 0.01745329252f
enum { IDLE, COUNTDOWN, OBSERVE, STRAIGHT, PIVOT, ALIGN, BRAKE,
       ARRIVED, TURNED, ALIGNED, PREMOVE, COMPLETE, FAILED, ARC, SMOOTH_PATH, PATH_ARRIVED };
static MazeGrid grid;
static volatile uint8_t phase, key_latch;
static uint8_t smooth_entry_step[MAX_STEPS];
#define MAX_CACHED_PATHS 4U
static MazePath smooth_cache[MAX_CACHED_PATHS];
static uint8_t smooth_cache_count;
static const char * volatile failure;
static uint8_t brake_next, armed_mode, returning, finish_after_turn, next_dir;
static uint8_t endpoint_align_req, side_align_dir, side_align_final, full_map_done;
static uint8_t px,py,dir,flash_ok,mode,seen_goal;
static uint16_t steps,explore_pps=MAZE_RUN_SLOW_DEFAULT_PPS,fast_pps=7000U;
static MazePlannerWorkspace fast_workspace;
static MazeSegment fast_segments[3U*MAX_STEPS];
static uint8_t fast_route[MAX_STEPS];
static uint16_t fast_count, fast_goal_steps;
static volatile uint8_t fast_leg_cells,fast_end_front,fast_end_turn,fast_arc_checked,arc_aborted;
static float fast_terminal_pps;
static uint32_t started,phase_ms,last_log,last_scan,log_drops;
static volatile uint32_t ev_drops;
#define MAZE_EVQ_CAP 32U
#define MAZE_TRACE_CAP 24U
enum { EV_ARC_DEC = 1, EV_ARC_EXIT, EV_STEER_SW, EV_BRAKE_DEC };
typedef struct {
    uint32_t ms;
    uint8_t type, x, y, dir, a, b, c, d;
    int32_t i1, i2, i3, i4;
} MazeDiagEvent;
typedef struct {
    uint32_t ms;
    uint8_t st;
    int32_t dl, dr;
    int32_t sp_l, sp_r;
    int16_t yaw_cd, gz_cd, u10;
} MazeTraceSample;
static volatile MazeDiagEvent evq[MAZE_EVQ_CAP];
static volatile uint8_t evq_head, evq_tail;
static volatile MazeTraceSample trace_buf[MAZE_TRACE_CAP];
static volatile uint8_t trace_head, trace_count, trace_dump_pending;
static uint8_t prev_steer_state, prev_brake_state, arc_defer_logged, steer_slew_ticks;
static float steer_smoothed;
static void evq_push(uint8_t type, uint8_t a, uint8_t b, uint8_t c, uint8_t d,
                     int32_t i1, int32_t i2, int32_t i3, int32_t i4) {
    uint8_t next = (uint8_t)((evq_head + 1U) & (MAZE_EVQ_CAP - 1U));
    if (next == evq_tail) { ev_drops++; return; }
    volatile MazeDiagEvent *e = &evq[evq_head];
    e->ms = millis() - started;
    e->type = type; e->x = px; e->y = py; e->dir = dir;
    e->a = a; e->b = b; e->c = c; e->d = d;
    e->i1 = i1; e->i2 = i2; e->i3 = i3; e->i4 = i4;
    evq_head = next;
}
static void ev_send(const char *s, int n) {
    if (n <= 0 || !BT_TrySendData((const uint8_t *)s, (uint16_t)n)) ev_drops++;
}
static uint32_t ticks,settle_ticks,stall_l,stall_r;
static uint32_t center_sum_l,center_sum_r,center_n,center_scan,center_ms;
static uint16_t center_l,center_r,saved_l,saved_r;
static uint16_t center_min_l,center_max_l,center_min_r,center_max_r;
static uint8_t obs_n,obs_mask,last_countdown,side_l,side_r,imu_stale_ticks;
static uint16_t deb_l,deb_r;
static volatile uint8_t seg_cells_done,seg_continue,seg_decided;
static uint8_t seg_reported_cells,lookahead_obs_n,lookahead_mask;
static uint32_t lookahead_scan;
static volatile int32_t seg_cell_end_counts;
static volatile int32_t straight_offset_counts, seg_last_center_counts;
static uint8_t hand_state,hand_timing,arm_cal_ok;
static uint32_t hand_ms;
static const char *cal_error;
static MPU6050_Handle_t *run_mpu;
static IR_Simple_Calib_t ir_cal;
static Flash_FACenter fa_ref;
static DW_Config dw_cfg;
static FA_Config fa_cfg;
static DW_Core dw;
static FA_Core fa;
static LC_Config lc_cfg;
static uint8_t lc_active;
static LC_State lc;
static DriveWheel_Config wheel_cfg, pivot_cfg;
static DriveWheel_Pair wheels;
static float north_yaw,target_yaw,yaw,gz;
static int32_t start_l,start_r,last_l,last_r,dl,dr,target_counts;
/* Diagnostic-only run-relative hardware counts and arc sequence. */
static int32_t run_origin_l,run_origin_r;
static uint32_t diag_arc_id;
/* Opt-in observer only: no diagnostic output is fed into a control law. */
static AD_Trace diag_trace;
static AD_Export diag_export;
static uint8_t diag_level; /* Reset always OFF. */
/* Experimental Mode 3 geometry grid, RAM only. Default remains bit-equivalent. */
static uint8_t tune_entry10=35U,tune_chain10=25U,tune_exit10=70U;
static uint32_t tune_applied_ms;
static uint8_t tune_armed; /* Explicit supervised trial, including baseline. */
static uint8_t tune_nondefault(void){return tune_entry10!=35U || tune_chain10!=25U || tune_exit10!=70U;}
static volatile uint8_t diag_capture,diag_end_requested,diag_end_fault,diag_export_pending;
static uint8_t diag_has_data,diag_export_started,diag_fault_seen;
static uint8_t diag_frame_active,diag_frame_n;
static char diag_frame[10];
static uint32_t diag_frame_ms,diag_run_id,diag_origin_us,diag_end_ms;
static uint32_t diag_tick,diag_last_arc_tick,diag_last_ir_scan,diag_last_mpu_seq,diag_last_exit_tick;
static uint8_t diag_last_mask,diag_last_sat,diag_tick_ir,diag_tick_imu,diag_ref_valid,diag_steer_valid;
static volatile uint8_t diag_chain_align_pending;
static uint8_t diag_lat_valid;
static float diag_lat,diag_ref_l,diag_ref_r,diag_steer;
static uint32_t diag_lat_us;
static volatile uint8_t diag_perf_on;
static uint32_t diag_perf_n,diag_perf_prev,diag_perf_sum,diag_perf_max,diag_perf_gaps,diag_perf_late;
static BT_Profile_t diag_bt_start;
#define AD_SUM_CAP 8U
typedef struct {
    uint32_t id,start_us,end_us,gap_us;
    uint16_t phase_ticks[6],ir_entry[6],ir_exit[6],sat_l,sat_r;
    uint16_t cfg_entry10,cfg_exit10,cfg_speed10,cfg_w10,cfg_alpha,cfg_kp100,cfg_kg100,cfg_kh100,cfg_pwm;
    int16_t start_fwd10;uint8_t cfg_chain;
    int16_t yaw_entry,yaw_exit,gz_entry,gz_exit,gz_peak,profile_peak,yaw_end_err;
    int16_t pwm_l,pwm_r,fwd10,out10,lat10,raw10,clamp10,applied10;
    int32_t lat_age_ms;
    float ref_yaw_start,ref_rel;
    uint8_t kind,is_path,x,y,h_in,h_out,wall_entry,wall_exit,lat_valid,geom_valid,offset_valid,chain,pose_ok,exit_reason;
    int8_t turn;
    const char *result;
} MazeArcSummary;
static MazeArcSummary diag_summary,diag_summary_queue[AD_SUM_CAP];
static volatile uint8_t diag_summary_active,diag_sum_head,diag_sum_tail;
static uint32_t diag_sum_drops,diag_last_end_us,diag_finish_wait_ms;
static int16_t diag_i16(float v);
static uint8_t diag_wall_mask(void);
static void diag_sum_begin(const TurnArc_State *st,const TurnArc_Config *cfg,uint8_t is_path);
static void diag_sum_tick(const TurnArc_State *st);
static void diag_sum_pwm(uint16_t cap);
static void diag_sum_finish(const TurnArc_State *st,uint8_t pose_ok,const char *why,float raw,float capped,float applied,uint8_t offset_valid);
static uint8_t diag_sum_drain(void);
static void diag_service(uint32_t now,uint8_t other_busy);
static TurnArc_Config arc_cfg;
static uint8_t arc_cfg_chain;
static uint16_t tune_fast_pps;
static uint32_t tune_route_crc;
static TurnArc_State arc;
static TAA_State arc_approach;
static volatile uint8_t arc_armed, arc_started_pending, arc_pose_pending;
static uint8_t arc_dir, arc_front_near, arc_blind_chain;
static uint32_t arc_scan;
static int32_t arc_origin_counts;
static float arc_start_mm, arc_last_mm, arc_forward_mm, arc_outgoing_mm, arc_entry_lat_mm;
static MazePath path;
static TurnArc_Config path_cfg;
static TurnArc_State path_arc;
static volatile uint8_t path_leg;
static uint8_t path_reported,path_front_near;
static uint32_t path_scan;
static float path_x,path_y,path_prev_heading,path_distance,path_ref_speed;
static float path_last_ir_bias,path_last_correction;
static int32_t path_prev_sum;
static volatile uint8_t lc_pending;
static LC_StepResult lc_event;
static int32_t lc_cum100;
static IR_WallSnapshot ir;
static uint8_t frame_active,frame_bad,frame_n;
static uint32_t frame_start,frame[8];
static uint8_t map_blob[MAZE_MAP1_MAX],map_tx,map_row;
static uint32_t map_crc,map_ms;
static const char *map_source;
static const int8_t dx[4]={0,1,0,-1},dy[4]={1,0,-1,0};

static uint32_t irq_lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void irq_unlock(uint32_t p){if(!p)__enable_irq();}
static float clampf(float v,float lo,float hi){return v<lo?lo:v>hi?hi:v;}
static float grid_yaw(uint8_t d){return DriveHeading_WrapDeg(north_yaw-90.0f*d);}
static uint8_t selected_mode(const ModeMenu *m){
    return m && m->page==MODE_MENU_PAGE_MAIN && m->focus==m->selected &&
           m->selected>=1U && m->selected<=5U ? (uint8_t)(m->selected+1U):0U;
}
static uint8_t is_fast_mode(void){return mode==3U || mode==4U || mode==5U;}
uint8_t MazeRun_Selected(const ModeMenu *m){return selected_mode(m)!=0U;}
uint8_t MazeRun_Busy(void){return phase!=IDLE;}
const char *MazeRun_StateText(void){
    switch(phase){
    case COUNTDOWN:return "COUNTDOWN";
    case STRAIGHT:case PIVOT:case ALIGN:case BRAKE:case ARC:case SMOOTH_PATH:return "RUNNING";
    case OBSERVE:case ARRIVED:case TURNED:case ALIGNED:case PREMOVE:case PATH_ARRIVED:return "MAPPING";
    case FAILED:return "STOPPED";
    case COMPLETE:return "SAVING";
    default:return "G / KEY START";
    }
}
static void fail(const char *why){
    uint32_t p=irq_lock();
    if(phase!=IDLE && phase!=FAILED){
        Motor_LockOutputs(); failure=why; phase=FAILED;
    }
    irq_unlock(p);
}
void MazeRun_Abort(void){fail("STOP");}
uint8_t MazeRun_SuppressKey(void){
    if(!key_latch)return 0U;
    if(!Board_ButtonPressed())key_latch=0U;
    return 1U;
}
static void reject(const char *why){BT_Printf("MAZE,REJECT,reason=%s\r\n",why);}
static void defaults(void){(void)Maze_Init(&grid,16U,7U,7U,8U,8U,1U);}
void MazeRun_Init(void){
    uint8_t b[MAP_RECORD_MAX];uint16_t n=0;
    defaults();
    if(Flash_LoadMapData(b,sizeof b,&n)==FLASH_OK){
        uint16_t exp=MAZE_RUN_SLOW_DEFAULT_PPS,fast=7000U;
        if(n>=20U && memcmp(b,"MZP1",4)==0 && b[4]==2U){
            exp=(uint16_t)(b[n-4U]|((uint16_t)b[n-3U]<<8));
            fast=(uint16_t)(b[n-2U]|((uint16_t)b[n-1U]<<8));
            if(exp<1200U || exp>6000U || fast<2000U || fast>8000U)return;
            b[4]=1U;n-=4U;
        }
        if(Maze_DeserializePersist(&grid,b,n)){flash_ok=1U;explore_pps=exp;fast_pps=fast;}
    }
}
static Flash_Status_t save_map(uint8_t resources){
    uint8_t b[MAP_RECORD_MAX];
    size_t n=Maze_SerializePersist(&grid,b,sizeof b);
    Flash_Status_t st=FLASH_ERR_FORMAT;
    if(n && Motor_OutputsLocked() && Control_IsRunning()){
        b[4]=2U; /* v2 runtime extension: v1 payload followed by two LE PPS values. */
        b[n++]=(uint8_t)explore_pps;b[n++]=(uint8_t)(explore_pps>>8);
        b[n++]=(uint8_t)fast_pps;b[n++]=(uint8_t)(fast_pps>>8);
        Control_SetTestResources(0U);
        IR_Stop();Control_Stop();Motor_LockOutputs();
        st=Flash_SaveMapData(b,(uint16_t)n);
        Control_Start();Control_SetTestResources(resources);
    }
    flash_ok=(st==FLASH_OK);
    BT_Printf("MAZE,FLASH,status=%s,code=%u\r\n",flash_ok?"OK":"FAIL",(unsigned)st);
    return st;
}
static void queue_map(const char *src){
    size_t n=Maze_ExportMap1(&grid,map_blob,sizeof map_blob);
    if(!n)return;
    map_crc=Flash_DataCrc32(map_blob,(uint32_t)n);
    map_source=src;map_tx=1U;map_row=0U;map_ms=millis()-35U;
}
static void map_service(uint32_t now){
    if(!map_tx || now-map_ms<35U)return;
    char line[128];int len;uint8_t n=map_blob[4];
    if(map_tx==1U)
        len=snprintf(line,sizeof line,"MAPCFG,w=%u,h=%u,fmt=1,len=%u,crc=%08lX,src=%s\r\n",n,n,8U+n*n,(unsigned long)map_crc,map_source);
    else if(map_tx==2U){
        char row[17];static const char h[]="0123456789ABCDEF";
        for(uint8_t i=0;i<n;i++)row[i]=h[map_blob[8U+map_row*n+i]&15U];
        row[n]=0;len=snprintf(line,sizeof line,"MAPROW,y=%u,hex=%s\r\n",map_row,row);
    }else len=snprintf(line,sizeof line,"MAPEND,crc=%08lX,rows=%u\r\n",(unsigned long)map_crc,n);
    if(len<=0 || len>=(int)sizeof line || !BT_TrySendData((const uint8_t*)line,(uint16_t)len))return;
    map_ms=now;
    if(map_tx==1U)map_tx=2U;
    else if(map_tx==2U){if(++map_row>=n)map_tx=3U;}
    else {map_tx=0U;BT_Printf("MAZE,POSE,x=%u,y=%u,dir=%u\r\n",px,py,dir);}
}
static void values(void){
    unsigned known=0;
    for(uint8_t y=0;y<grid.size;y++)for(uint8_t x=0;x<grid.size;x++)if(grid.known[y][x]==15U)known++;
    BT_Printf("MAZE,VALUES,size=%u,gx1=%u,gy1=%u,gx2=%u,gy2=%u,end_mode=%u,exp_pps=%u,fast_pps=%u,known_cells=%u,solved=%u,flash=%u,busy=%u\r\n",
        grid.size,grid.gx1,grid.gy1,grid.gx2,grid.gy2,grid.end_mode,explore_pps,fast_pps,known,grid.solved_flag,flash_ok,(unsigned)MazeRun_Busy());
}
static void diag_report(void);
static void tune_report(void);
void MazeRun_Report(void){values();if(phase==IDLE){diag_report();tune_report();queue_map("MAZE");}}
static uint8_t pair_ok(uint16_t on,uint16_t off){return on>off && on<=4095U;}
static const char *load_cal(void){
    Flash_DWCenter dc;
    saved_l=saved_r=0;
    if(Flash_LoadIRCalibChecked(&ir_cal)!=FLASH_OK || !ir_cal.has_open_calib ||
       !pair_ok(ir_cal.wall_on_l0,ir_cal.wall_off_l0) || !pair_ok(ir_cal.wall_on_r0,ir_cal.wall_off_r0))return "NEED_IR_CALIB";
    if(Flash_LoadFrontCenter(&fa_ref)!=FLASH_OK ||
       !pair_ok(fa_ref.wall_on_l90,fa_ref.wall_off_l90) || !pair_ok(fa_ref.wall_on_r90,fa_ref.wall_off_r90))return "NEED_FA_CALIB";
    if(Flash_LoadDWCenter(&dc)==FLASH_OK){saved_l=dc.left;saved_r=dc.right;}
    else if(ir_cal.center_l0>=ir_cal.wall_on_l0 && ir_cal.center_r0>=ir_cal.wall_on_r0){
        saved_l=ir_cal.center_l0;saved_r=ir_cal.center_r0;
    }
    if(saved_l<ir_cal.wall_on_l0 || saved_r<ir_cal.wall_on_r0 || saved_l>=4095U || saved_r>=4095U)saved_l=saved_r=0U;
    return 0;
}
static uint8_t fresh_imu(MPU6050_Handle_t *m,float *a,float *g){
    return m && m->calibrated && !m->calibrating && DriveBase_ReadIMU(m,a,g) && isfinite(*a) && isfinite(*g);
}
static uint8_t stopped(void){
    return fabsf(Encoder_GetLeftSpeedPPS())<150.0f && fabsf(Encoder_GetRightSpeedPPS())<150.0f;
}
static uint8_t plan_fast_route(uint8_t use_diag){
    fast_count=0U;fast_goal_steps=0U;
    memset(smooth_entry_step,0,sizeof smooth_entry_step);
    smooth_cache_count=0U;
    if(use_diag){
        uint8_t cx=0U,cy=0U,cdir=0U;
        if(!Maze_FloodFill(&grid,MAZE_FLOOD_VERIFIED,0U))return 0U;
        while(!Maze_InGoal(&grid,cx,cy) && fast_count<MAX_STEPS){
            uint8_t nd=Maze_NextExploreDir(&grid,cx,cy,cdir,0U);
            if(nd>3U || !Maze_CanMove(&grid,cx,cy,nd,MAZE_FLOOD_VERIFIED))return 0U;
            fast_route[fast_count++]=nd;
            cdir=nd;
            cx=(uint8_t)(cx+dx[nd]);cy=(uint8_t)(cy+dy[nd]);
        }
        if(!Maze_InGoal(&grid,cx,cy) || !fast_count)return 0U;
    }else{
        MazeTiming timing={fast_pps*MOTION_MM_PER_COUNT,FAST_DECEL_PPS2*MOTION_MM_PER_COUNT,
                           650U,1100U,700U};
        size_t count=0U;
        uint32_t estimate;
        if(!Maze_PlanCorridorDijkstra(&grid,&timing,&fast_workspace,fast_segments,
                                     sizeof fast_segments/sizeof fast_segments[0],&count,&estimate))return 0U;
        for(size_t i=0;i<count;i++){
            const MazeSegment *segment=&fast_segments[i];
            if(segment->kind!=MAZE_SEG_STRAIGHT)continue;
            if(fast_count+segment->cells>MAX_STEPS)return 0U;
            memset(fast_route+fast_count,segment->dir,segment->cells);
            fast_count+=segment->cells;
        }
        if(!fast_count)return 0U;
    }
    fast_goal_steps=fast_count;
    if(grid.end_mode){
        uint8_t cx=0U,cy=0U,cdir=0U;
        for(uint16_t i=0;i<fast_goal_steps;i++){
            cdir=fast_route[i];
            cx=(uint8_t)(cx+dx[cdir]);cy=(uint8_t)(cy+dy[cdir]);
        }
        if(!Maze_InGoal(&grid,cx,cy) || !Maze_FloodFill(&grid,MAZE_FLOOD_VERIFIED,1U))return 0U;
        while((cx!=0U || cy!=0U) && fast_count<MAX_STEPS){
            uint8_t nd=Maze_NextExploreDir(&grid,cx,cy,cdir,1U);
            if(nd>3U || !Maze_CanMove(&grid,cx,cy,nd,MAZE_FLOOD_VERIFIED))return 0U;
            fast_route[fast_count++]=nd;
            cdir=nd;
            cx=(uint8_t)(cx+dx[nd]);cy=(uint8_t)(cy+dy[nd]);
        }
        if(cx!=0U || cy!=0U)return 0U;
    }
    if(use_diag){
        float diag_mm_s=fast_pps*MOTION_MM_PER_COUNT;
        uint16_t leg_start[2]={0U,fast_goal_steps};
        uint16_t leg_end[2]={fast_goal_steps,fast_count};
        uint8_t legs=grid.end_mode?2U:1U;
        for(uint8_t lg=0U;lg<legs;lg++){
            uint8_t cx=0U,cy=0U;
            for(uint16_t i=0U;i<leg_start[lg];i++){
                uint8_t d=fast_route[i];cx=(uint8_t)(cx+dx[d]);cy=(uint8_t)(cy+dy[d]);
            }
            for(uint16_t s=leg_start[lg];s+2U<leg_end[lg];){
                uint8_t d0=fast_route[s];
                if(fast_route[s+1U]!=d0 && fast_route[s+2U]!=fast_route[s+1U]){
                    uint8_t nlen=(uint8_t)((leg_end[lg]-s>MAZE_PATH_MAX_CELLS)?MAZE_PATH_MAX_CELLS:(leg_end[lg]-s));
                    MazePath probe;
                    if(MazePath_Plan(&grid,cx,cy,d0,&fast_route[s],nlen,diag_mm_s,&probe)){
                        if(smooth_cache_count<MAX_CACHED_PATHS){
                            smooth_cache[smooth_cache_count]=probe;
                            smooth_entry_step[s]=(uint8_t)(smooth_cache_count+1U);
                            smooth_cache_count++;
                        }else smooth_entry_step[s]=0xFFU;
                        for(uint8_t k=0U;k<probe.cells;k++){
                            uint8_t dk=fast_route[s+k];cx=(uint8_t)(cx+dx[dk]);cy=(uint8_t)(cy+dy[dk]);
                        }
                        s+=probe.cells;
                        continue;
                    }
                }
                cx=(uint8_t)(cx+dx[d0]);cy=(uint8_t)(cy+dy[d0]);
                s++;
            }
        }
    }
    return 1U;
}
static uint8_t plan_fast(void){return plan_fast_route(0U);}
/* Mode 4 reuses the verified-route runtime, not the diagonal cache. */
static uint8_t plan_astar(void){
    size_t n=0,back=0;uint32_t cost=0,back_cost=0;
    fast_count=fast_goal_steps=0U;
    memset(smooth_entry_step,0,sizeof smooth_entry_step);smooth_cache_count=0U;
    if(!Maze_PlanAStar(&grid,0U,0U,0U,0U,&fast_workspace,fast_route,MAX_STEPS,&n,&cost) || !n)return 0U;
    if(grid.end_mode){
        uint8_t x=0U,y=0U,d=0U;
        for(size_t i=0;i<n;i++){d=fast_route[i];x=(uint8_t)(x+dx[d]);y=(uint8_t)(y+dy[d]);}
        if(!Maze_InGoal(&grid,x,y) ||
           !Maze_PlanAStar(&grid,x,y,d,1U,&fast_workspace,fast_route+n,MAX_STEPS-n,&back,&back_cost) || !back)return 0U;
    }
    fast_goal_steps=(uint16_t)n;fast_count=(uint16_t)(n+back);
    BT_Printf("MAZE,ASTAR_PLAN,out=%u,back=%u,cost=%lu,back_cost=%lu\r\n",(unsigned)n,(unsigned)back,(unsigned long)cost,(unsigned long)back_cost);
    return 1U;
}
static void start_with_trigger(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy,const char *trigger){
    uint8_t sm=selected_mode(m);IR_WallSnapshot s;
    if(!sm || phase!=IDLE || other_busy || !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() || !Control_IsRunning()){reject("NOT_IDLE");return;}
    if(diag_export_pending){reject("ARC_EXPORT_PENDING");return;}
    if(sm==3U && tune_armed){
        if(strcmp(trigger,"SPP")!=0){reject("ARC_TUNE_REQUIRES_SPP_START");return;}
        if(now-tune_applied_ms>120000U){reject("ARC_TUNE_EXPIRED_REAPPLY");return;}
        if(diag_level!=3U || fast_pps<4500U || fast_pps!=tune_fast_pps){reject("ARC_TUNE_NEEDS_LEVEL3_SPEED");return;}
    }
    if(sm==6U){
        (void)Maze_Init(&grid,grid.size,grid.gx1,grid.gy1,grid.gx2,grid.gy2,grid.end_mode);
        px=py=dir=0U;
        if(save_map(resources)==FLASH_OK)BT_SendString("MAZE,RESET,OK\r\n");
        else reject("FLASH_SAVE");
        values();queue_map("RESET");return;
    }
    if(sm!=2U && sm!=3U && sm!=4U && sm!=5U){reject("MODE_NOT_IMPLEMENTED");return;}
    /* Evaluate the same pre-start guard, but retain the exact measurements
       responsible for a rejection. Never relax stationarity or freshness. */
    MPU6050_Snapshot_t pre={0};
    uint8_t snap_ok=mpu && MPU6050_GetSnapshot(mpu,&pre);
    uint32_t age=snap_ok?(uint32_t)(micros()-pre.completed_us):0xFFFFFFFFU;
    uint8_t cal=mpu?mpu->calibrated:0U,calibrating=mpu?mpu->calibrating:0U;
    float vl=Encoder_GetLeftSpeedPPS(),vr=Encoder_GetRightSpeedPPS();
    uint8_t flags=0U;
    if(resources!=RES_ALL)flags|=1U;
    if(!cal || calibrating)flags|=2U;
    if(!snap_ok || !pre.valid || age>DRIVE_IMU_MAX_AGE_US ||
       !isfinite(pre.yaw_deg) || !isfinite(pre.gyro_z_dps))flags|=4U;
    if(snap_ok && isfinite(pre.gyro_z_dps) && fabsf(pre.gyro_z_dps)>3.0f)flags|=8U;
    if(!(fabsf(vl)<150.0f && fabsf(vr)<150.0f))flags|=16U;
    if(flags){
        BT_Printf("MAZE,START_CHECK,mode=%u,flags=%u,mask=%u,required=%u,cal=%u,calibrating=%u,snap=%u,valid=%u,age_us=%lu,seq=%lu,gz_cd=%ld,sp_l=%ld,sp_r=%ld\r\n",
            sm,flags,resources,RES_ALL,cal,calibrating,snap_ok,pre.valid,
            (unsigned long)age,(unsigned long)pre.sequence,
            (long)(isfinite(pre.gyro_z_dps)?lroundf(pre.gyro_z_dps*100.0f):0),
            (long)(isfinite(vl)?lroundf(vl):0),(long)(isfinite(vr)?lroundf(vr):0));
        reject("MPU_OR_NOT_STILL");return;
    }
    if(Control_GetWallIRSnapshot(&s)!=IR_WALL_VALID){reject("IR_NOT_READY");return;}
    const char *why=load_cal();if(why){reject(why);return;}
    if((sm==3U && !plan_fast()) || (sm==4U && !plan_astar()) || (sm==5U && !plan_fast_route(1U))){reject("NO_VERIFIED_ROUTE");return;}
    if(sm==3U && tune_armed && Flash_DataCrc32(fast_route,fast_count)!=tune_route_crc){reject("ARC_TUNE_ROUTE_CHANGED");return;}
    LC_Config loaded_lc;
    LC_GetDefaultConfig(&loaded_lc);
    Flash_Status_t lc_st=Flash_LoadLCConfig(&loaded_lc);
    lc_active=(lc_st==FLASH_OK);
    BT_Printf("MAZE,LC_CONFIG,src=%s,status=%u\r\n",lc_st==FLASH_OK?"FLASH":lc_active?"BASELINE":"DISABLED",lc_st);
    uint32_t p=irq_lock();
    run_mpu=mpu; mode=sm; returning=seen_goal=finish_after_turn=0U;px=py=dir=0U;steps=0U;
    endpoint_align_req=full_map_done=0U;side_align_dir=side_align_final=0xFFU;
    arc_armed=arc_started_pending=arc_pose_pending=0U;arc_entry_lat_mm=0.0f;arc_blind_chain=0U;
    diag_arc_id=0U;run_origin_l=Encoder_GetLeftCount();run_origin_r=Encoder_GetRightCount();
    AD_Reset(&diag_trace);
    diag_summary_active=diag_sum_head=diag_sum_tail=0U;diag_sum_drops=diag_last_end_us=diag_finish_wait_ms=0U;diag_lat_us=0U;
    diag_run_id=micros();if(!diag_run_id)diag_run_id=1U;
    diag_origin_us=diag_run_id;
    diag_tick=diag_last_arc_tick=diag_last_ir_scan=diag_last_mpu_seq=diag_last_exit_tick=0U;
    diag_last_mask=diag_last_sat=diag_fault_seen=diag_lat_valid=diag_chain_align_pending=0U;
    diag_has_data=diag_export_started=diag_end_requested=diag_end_fault=0U;
    diag_capture=0U; /* Enable only after the normal countdown succeeds. */
    if(sm==2U)memset(grid.visited,0,sizeof grid.visited);
    fast_terminal_pps=fminf(MAZE_ARC_SPEED_MM_S,(float)fast_pps/TURN_ARC_COUNTS_PER_MM)*TURN_ARC_COUNTS_PER_MM;
    uint8_t sm_fast=(sm==3U || sm==4U || sm==5U);
    dw_cfg=DW_Default;dw_cfg.speed_pps=sm_fast?fast_pps:explore_pps;
    dw_cfg.cells=1U;dw_cfg.ki=500.0f;dw_cfg.kd=35.0f;dw_cfg.kg=2.5f;
    dw_cfg.cap=sm_fast?fminf(1800.0f,0.24f*(float)dw_cfg.speed_pps):fminf(1200.0f,0.24f*(float)dw_cfg.speed_pps);
    wheel_cfg=DriveWheel_CorridorDefault;wheel_cfg.max_pwm=SLOW_PWM;
    pivot_cfg=wheel_cfg;pivot_cfg.max_pwm=SLOW_PIVOT_PWM;pivot_cfg.ff.ks=120.0f;pivot_cfg.ff.kv=0.145f;
    fa_cfg=FA_Default;fa_cfg.hold=0U;fa_cfg.max_pwm=750U;fa_cfg.max_pps=4200U;
    fa_cfg.kp_dist=5600.0f;fa_cfg.kd_dist=70.0f;fa_cfg.kp_yaw=3400.0f;fa_cfg.kd_yaw=55.0f;fa_cfg.kg=7.0f;
    lc_cfg=loaded_lc;LC_Reset(&lc);lc_pending=0U;
    uint32_t t0=millis();
    started=phase_ms=t0;last_log=t0;log_drops=0U;ev_drops=0U;
    evq_head=evq_tail=0U;trace_head=trace_count=trace_dump_pending=0U;
    center_n=center_sum_l=center_sum_r=center_scan=0U;center_ms=t0;
    center_min_l=center_min_r=4095U;center_max_l=center_max_r=0U;
    center_l=saved_l;center_r=saved_r;last_countdown=0U;failure=0;
    map_tx=0U;
    phase=COUNTDOWN;
    irq_unlock(p);
    queue_map("RUN_START");
    BT_Printf("MAZE,COUNTDOWN,seconds=3,trigger=%s\r\n",trigger);last_countdown=3U;
}
void MazeRun_Start(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    start_with_trigger(m,mpu,resources,now,other_busy,"SPP");
}
void MazeRun_StartKey(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    start_with_trigger(m,mpu,resources,now,other_busy,"PA0");
}
static void set_wait(uint8_t expect,uint8_t next,uint32_t now){
    uint32_t p=irq_lock();if(phase==expect){phase_ms=now;obs_n=0U;last_scan=0U;phase=next;}irq_unlock(p);
}
static void reset_leg(int32_t l,int32_t r,int32_t offset_counts){
    DW_Reset(&dw);LC_Reset(&lc);
    start_l=last_l=l;start_r=last_r=r;
    dl=dr=0;ticks=settle_ticks=stall_l=stall_r=0U;imu_stale_ticks=0U;
    side_l=side_r=0U;deb_l=deb_r=0U;
    seg_cells_done=seg_reported_cells=seg_continue=seg_decided=0U;
    lookahead_obs_n=lookahead_mask=0U;lookahead_scan=0U;
    straight_offset_counts=offset_counts;
    seg_last_center_counts=0L;
    target_counts=seg_cell_end_counts=ONEBOX_TARGET_L;
    fast_leg_cells=1U;
    fast_end_front=0U;
    fast_end_turn=0U;
    fast_arc_checked=0U;
    arc_aborted=0U;
    arc_armed=0U;
    arc_defer_logged=0U;
    prev_steer_state=0xFFU;
    prev_brake_state=0xFFU;
    steer_slew_ticks=0U;
    steer_smoothed=0.0f;
}
static uint8_t begin_motion(uint8_t expect,uint8_t next,uint8_t heading,uint32_t now){
    uint32_t p=irq_lock();
    if(phase!=expect){irq_unlock(p);return 0U;}
    if(Board_ButtonPressed() || Board_GetClockFault() || !Control_IsRunning() || !Motor_OutputsLocked() ||
       !Motor_OneBoxUnlockOutputs()){
        irq_unlock(p);fail("MOTOR_GUARD");return 0U;
    }
    DriveBase_ResetWheels(&wheels);FA_Reset(&fa);
    reset_leg(Encoder_GetLeftCount(),Encoder_GetRightCount(),0L);
    target_yaw=grid_yaw(heading);
    phase_ms=now;phase=next;irq_unlock(p);return 1U;
}
static void brake(uint8_t next){Motor_Brake();brake_next=next;ticks=0U;phase=BRAKE;}

static int32_t straight_position(void){
    return (dl+dr)/2L+straight_offset_counts;
}
static uint8_t try_start_arc(int32_t avg,float heading_error,uint16_t fl,uint16_t fr){
    float dist_mm=(float)(avg-arc_origin_counts)*MOTION_MM_PER_COUNT;
    uint8_t leg0_start=(uint8_t)(steps==0U && !returning);
    float approach_limit_mm=leg0_start?155.0f:ARC_APPROACH_LIMIT_MM;
    if(dist_mm>approach_limit_mm || seg_decided){
        arc_armed=0U;arc_aborted=1U;
        evq_push(EV_ARC_DEC,0U,dist_mm>approach_limit_mm?1U:2U,0U,0U,
                 (int32_t)lroundf(dist_mm*10.0f),0L,(int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
        trace_dump_pending=1U;
        return 0U;
    }
    float speed=0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT;
    uint8_t fresh=ir.scan_count!=arc_scan;
    arc_scan=ir.scan_count;
    TAA_Input in={dist_mm,speed,-heading_error,ir.raw_adc[IR_WALL_L0],ir.raw_adc[IR_WALL_R0]};
    TAA_Status status=TAA_Step(&arc_approach,&in,fresh);
    if(is_fast_mode() || returning){
        uint16_t turn_adc=(arc_cfg.dir>0)?ir.raw_adc[IR_WALL_L0]:ir.raw_adc[IR_WALL_R0];
        uint16_t turn_fall=(arc_cfg.dir>0)?arc_approach.lc_cfg.left.t_fall:arc_approach.lc_cfg.right.t_fall;
        /* When starting back near the (0,0) bottom wall, follow the walls until edge detection
         * instead of triggering a blind encoder turn inside the corridor at 93.1 mm. */
        uint8_t wait_leg0=(uint8_t)(leg0_start && (arc_approach.event!=LC_EDGE_NONE || turn_adc>=turn_fall));
        float wait_mm=wait_leg0?150.0f:93.1f;
        float min_start_mm=(leg0_start && arc_approach.event!=LC_EDGE_NONE)?fmaxf(88.0f,arc_approach.trigger_mm-5.0f):88.0f;
        if(status!=TAA_START_ARC && dist_mm<wait_mm)return 0U;
        if(status==TAA_START_ARC && dist_mm<min_start_mm)return 0U;
        uint8_t reason=0U;
        if(speed<0.70f*arc_cfg.speed_mm_s)reason=4U;
        else if(speed>1.30f*arc_cfg.speed_mm_s)reason=5U;
        else if(fabsf(gz)>50.0f)reason=6U;
        else if(fabsf(heading_error)>8.0f)reason=7U;
        else if(fl>=fa_ref.l90 && fr>=fa_ref.r90)reason=8U;
        float defer_mm=wait_leg0?fmaxf(93.1f,arc_approach.trigger_mm):93.1f;
        if(reason==5U && status==TAA_START_ARC && dist_mm<defer_mm){
            if(!arc_defer_logged){
                arc_defer_logged=1U;
                evq_push(EV_ARC_DEC,0U,10U,(uint8_t)status,(uint8_t)arc_approach.event,
                         (int32_t)lroundf(dist_mm*10.0f),(int32_t)lroundf(speed*10.0f),
                         (int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
            }
            return 0U;
        }
        arc_armed=0U;
        evq_push(EV_ARC_DEC,reason==0U?1U:0U,reason,(uint8_t)status,(uint8_t)arc_approach.event,
                 (int32_t)lroundf(dist_mm*10.0f),(int32_t)lroundf(speed*10.0f),
                 (int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
        if(reason!=0U){
            arc_aborted=1U;trace_dump_pending=1U;return 0U;
        }
        float leg0_shift_mm=(leg0_start && arc_approach.event!=LC_EDGE_NONE)?clampf(arc_approach.trigger_mm-93.1f,0.0f,55.0f):0.0f;
        arc_origin_counts+=(int32_t)lroundf(leg0_shift_mm/MOTION_MM_PER_COUNT);
        TurnArc_Start(&arc,&arc_cfg,target_yaw);diag_arc_id++;
        arc_start_mm=arc_last_mm=arc_forward_mm=dist_mm-leg0_shift_mm;
        arc_outgoing_mm=0.0f;arc_front_near=0U;
        diag_sum_begin(&arc,&arc_cfg,0U);
        stall_l=stall_r=0U;
        arc_started_pending=1U;
        phase=ARC;
        return 1U;
    }
    if(status==TAA_RUNNING)return 0U;
    arc_armed=0U;
    uint8_t reason=0U;
    if(status!=TAA_START_ARC)reason=3U;
    else if(arc_approach.cell!=0)reason=9U;
    else if(speed<0.75f*arc_cfg.speed_mm_s)reason=4U;
    else if(speed>1.25f*arc_cfg.speed_mm_s)reason=5U;
    else if(fabsf(gz)>25.0f)reason=6U;
    else if(fl>=fa_ref.l90 && fr>=fa_ref.r90)reason=8U;
    evq_push(EV_ARC_DEC,reason==0U?1U:0U,reason,(uint8_t)status,(uint8_t)arc_approach.event,
             (int32_t)lroundf(dist_mm*10.0f),(int32_t)lroundf(speed*10.0f),
             (int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
    if(reason!=0U){arc_aborted=1U;trace_dump_pending=1U;return 0U;}
    float leg0_shift_mm=(leg0_start && arc_approach.event!=LC_EDGE_NONE)?clampf(arc_approach.trigger_mm-93.1f,0.0f,55.0f):0.0f;
    arc_origin_counts+=(int32_t)lroundf(leg0_shift_mm/MOTION_MM_PER_COUNT);
    TurnArc_Start(&arc,&arc_cfg,target_yaw);diag_arc_id++;
    arc_start_mm=arc_last_mm=arc_forward_mm=dist_mm-leg0_shift_mm;
    arc_outgoing_mm=0.0f;arc_front_near=0U;
    diag_sum_begin(&arc,&arc_cfg,0U);
    stall_l=stall_r=0U;
    arc_started_pending=1U;
    phase=ARC;
    return 1U;
}
static void step_arc(int32_t l,int32_t r){
    if(ir.scan_count!=arc_scan){
        arc_scan=ir.scan_count;
        uint16_t fl=ir.ema10_adc[IR_WALL_L90],fr=ir.ema10_adc[IR_WALL_R90];
        uint8_t near=(fl>=(uint32_t)fa_ref.l90*13U/10U &&
                      fr>=(uint32_t)fa_ref.r90*13U/10U) || fl>=3900U || fr>=3900U;
        arc_front_near=near?(uint8_t)(arc_front_near+1U):0U;
        if(arc_front_near>=3U){fail("ARC_FRONT_NEAR");return;}
    }
    float dist_mm=(float)(straight_position()-arc_origin_counts)*MOTION_MM_PER_COUNT;
    float prev_yaw=arc.rel_yaw_deg;
    if(!TurnArc_Step(&arc,&arc_cfg,dist_mm-arc_start_mm,yaw,gz,TURN_ARC_DT_S)){
        fail("ARC_INVALID");return;
    }
    diag_sum_tick(&arc);
    if(arc.timed_out){fail("ARC_TIMEOUT");return;}
    if(arc_cfg.dir*arc.rel_yaw_deg<-8.0f || arc_cfg.dir*arc.angle_error_deg<-8.0f){
        fail("ARC_YAW_LIMIT");return;
    }
    /* Project axle travel onto the old and new maze headings. */
    float ds=dist_mm-arc_last_mm;
    float heading_rad=0.5f*(prev_yaw+arc.rel_yaw_deg)*0.01745329252f;
    arc_forward_mm+=ds*cosf(heading_rad);
    arc_outgoing_mm+=arc_cfg.dir*ds*sinf(heading_rad);
    arc_last_mm=dist_mm;
    float center_tol=CENTER_TOL_COUNTS*MOTION_MM_PER_COUNT;
    if(dist_mm<arc_start_mm-2.0f || arc_forward_mm>ONEBOX_CELL_MM+center_tol ||
       arc_outgoing_mm>ARC_EXIT_MAX_MM){fail("ARC_POSITION");return;}
    if(arc.done){
        uint8_t pose_ok=!(fabsf(DriveHeading_WrapDeg(grid_yaw(arc_dir)-yaw))>5.0f ||
                          fabsf(arc_forward_mm-ONEBOX_CELL_MM)>center_tol || arc_outgoing_mm<=0.0f);
        int32_t lat10=(int32_t)lroundf(arc_entry_lat_mm*10.0f);
        if(lat10<-120L)lat10=-120L;
        else if(lat10>120L)lat10=120L;
        float eff_out_mm=clampf(arc_outgoing_mm+(float)arc_cfg.dir*arc_entry_lat_mm,5.0f,86.0f);
        evq_push(EV_ARC_EXIT,pose_ok,(uint8_t)(int8_t)lat10,arc_dir,0U,
                 (int32_t)lroundf(arc_forward_mm*10.0f),(int32_t)lroundf(eff_out_mm*10.0f),
                 (int32_t)lroundf(DriveHeading_WrapDeg(grid_yaw(arc_dir)-yaw)*10.0f),
                 (int32_t)lroundf(gz*10.0f));
        if(!pose_ok){
            diag_sum_finish(&arc,0U,"ARC_EXIT_POSE",arc_outgoing_mm+(float)arc_cfg.dir*arc_entry_lat_mm,eff_out_mm,0.0f,0U);
            fail("ARC_EXIT_POSE");return;
        }
        if(diag_summary_active)diag_sum_finish(&arc,1U,"DONE",arc_outgoing_mm+(float)arc_cfg.dir*arc_entry_lat_mm,eff_out_mm,(float)lroundf(eff_out_mm/MOTION_MM_PER_COUNT)*MOTION_MM_PER_COUNT,1U);
        reset_leg(l,r,(int32_t)lroundf(eff_out_mm/MOTION_MM_PER_COUNT));
        arc_entry_lat_mm=0.0f;
        if(arc_approach.event==LC_EDGE_NONE){if(arc_blind_chain<255U)arc_blind_chain++;}
        else arc_blind_chain=0U;
        target_yaw=grid_yaw(arc_dir);
        phase_ms=millis();
        arc_pose_pending=1U;
        phase=STRAIGHT;
        return;
    }
    DriveWheel_Config cfg=DriveWheel_CorridorDefault;
    cfg.max_pwm=(float)arc_cfg.max_pwm;
    float ref_l=arc.left_ref_pps,ref_r=arc.right_ref_pps;
    if(ref_l>MAZE_ARC_WHEEL_SAFE_PPS){
        ref_r-=(ref_l-MAZE_ARC_WHEEL_SAFE_PPS);
        ref_l=MAZE_ARC_WHEEL_SAFE_PPS;
    }else if(ref_r>MAZE_ARC_WHEEL_SAFE_PPS){
        ref_l-=(ref_r-MAZE_ARC_WHEEL_SAFE_PPS);
        ref_r=MAZE_ARC_WHEEL_SAFE_PPS;
    }
    ref_l=clampf(ref_l,-MAZE_ARC_WHEEL_SAFE_PPS,MAZE_ARC_WHEEL_SAFE_PPS);
    ref_r=clampf(ref_r,-MAZE_ARC_WHEEL_SAFE_PPS,MAZE_ARC_WHEEL_SAFE_PPS);
    int16_t pl=0,pr=0;
    DriveWheel_StepSigned(&wheels,&cfg,ref_l,ref_r,
                          Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),&pl,&pr);
    if(diag_capture){diag_ref_l=ref_l;diag_ref_r=ref_r;diag_ref_valid=1U;}
    Motor_SetPairPermille(pl,pr);
    diag_sum_pwm(arc_cfg.max_pwm);
}

static void path_odometry(void){
    float heading=DriveHeading_WrapDeg(north_yaw-yaw);
    float mid=path_prev_heading+0.5f*DriveHeading_WrapDeg(heading-path_prev_heading);
    int32_t sum=dl+dr;
    float ds=0.5f*(float)(sum-path_prev_sum)*MOTION_MM_PER_COUNT;
    path_x+=ds*sinf(mid*PATH_RAD);
    path_y+=ds*cosf(mid*PATH_RAD);
    path_distance+=ds;
    path_prev_sum=sum;path_prev_heading=heading;
}
static void path_next_leg(void){
    path_leg++;
    path_distance=0.0f;path_last_ir_bias=path_last_correction=0.0f;
    const MazePathLeg *leg=&path.legs[path_leg];
    target_counts=(int32_t)lroundf(leg->length_mm*TURN_ARC_COUNTS_PER_MM);
    if(leg->kind==MAZE_PATH_STRAIGHT)return;
    TurnArc_GetPreset(leg->kind,leg->turn,&path_cfg);
    path_cfg.speed_mm_s=leg->speed_mm_s;
    TurnArc_Start(&path_arc,&path_cfg,DriveHeading_WrapDeg(north_yaw-leg->heading*45.0f));diag_arc_id++;
    diag_sum_begin(&path_arc,&path_cfg,1U);
}
static void step_smooth_path(void){
    path_odometry();
    if(ticks%5U==0U && !MazePath_ClearPose(&grid,path_x,path_y,path_prev_heading,0.5f)){
        fail("PATH_CLEARANCE");return;
    }
    if(ir.scan_count!=path_scan){
        path_scan=ir.scan_count;
        uint16_t fl=ir.ema10_adc[IR_WALL_L90],fr=ir.ema10_adc[IR_WALL_R90];
        uint8_t near=(fl>=(uint32_t)fa_ref.l90*13U/10U && fr>=(uint32_t)fa_ref.r90*13U/10U) ||
                     fl>=3900U || fr>=3900U;
        path_front_near=near?(uint8_t)(path_front_near+1U):0U;
        if(path_front_near>=3U){fail("PATH_FRONT_NEAR");return;}
    }
    const MazePathLeg *leg=&path.legs[path_leg];
    float speed_l=Encoder_GetLeftSpeedPPS(),speed_r=Encoder_GetRightSpeedPPS();
    float left,right;
    if(leg->kind!=MAZE_PATH_STRAIGHT){
        if(!TurnArc_Step(&path_arc,&path_cfg,path_distance,yaw,gz,TURN_ARC_DT_S) ||
           path_arc.timed_out || path_distance<-2.0f || path_distance>leg->length_mm+30.0f ||
           path_cfg.dir*path_arc.rel_yaw_deg<-8.0f || path_cfg.dir*path_arc.angle_error_deg<-8.0f){
            fail("PATH_ARC_TRACKING");return;
        }
        diag_sum_tick(&path_arc);
        if(path_arc.done){
            float ex=path_x-leg->x,ey=path_y-leg->y;
            float max_err2=(leg->kind==TURN_ARC_SD135 || leg->kind==TURN_ARC_DS135)?900.0f:400.0f;
            if(ex*ex+ey*ey>max_err2 || fabsf(path_arc.angle_error_deg)>6.0f){
                diag_sum_finish(&path_arc,0U,"PATH_ARC_EXIT",0.0f,0.0f,0.0f,0U);
                fail("PATH_ARC_EXIT");return;
            }
            diag_sum_finish(&path_arc,1U,"DONE",0.0f,0.0f,0.0f,0U);
            path_ref_speed=leg->speed_mm_s;
            path_next_leg();
            return;
        }
        left=path_arc.left_ref_pps;right=path_arc.right_ref_pps;
    }else{
        float heading=leg->heading*45.0f;
        float fx=sinf(heading*PATH_RAD),fy=cosf(heading*PATH_RAD);
        float ex=leg->x-path_x,ey=leg->y-path_y;
        float remaining=ex*fx+ey*fy,cross=ey*fx-ex*fy;
        float heading_error=DriveHeading_WrapDeg(path_prev_heading-heading);
        uint8_t last=path_leg+1U==path.count;
        float end_speed=last?0.0f:path.legs[path_leg+1U].speed_mm_s;
        if(fabsf(cross)>15.0f || fabsf(heading_error)>15.0f){
            fail("PATH_STRAIGHT_TRACKING");return;
        }
        if(remaining<=0.0f){
            if(last){phase_ms=millis();brake(PATH_ARRIVED);return;}
            float speed=0.5f*(speed_l+speed_r)*MOTION_MM_PER_COUNT;
            float min_ratio=(path_leg==0U)?0.65f:0.75f;
            if(speed<min_ratio*end_speed || speed>1.25f*end_speed ||
               fabsf(cross)>12.0f || fabsf(heading_error)>5.0f || fabsf(gz)>30.0f){
                fail("PATH_ARC_ENTRY");return;
            }
            path_next_leg();
            return;
        }
        float leg_accel=(path_leg==0U)?PATH_START_ACCEL_MM_S2:PATH_ACCEL_MM_S2;
        float brake_rem=last?remaining:fmaxf(0.0f,remaining-20.0f);
        float limit=sqrtf(end_speed*end_speed+2.0f*leg_accel*brake_rem);
        float target=fmaxf(38.0f,fminf(limit,leg->speed_mm_s));
        float change=leg_accel*TURN_ARC_DT_S;
        path_ref_speed+=clampf(target-path_ref_speed,-change,change);
        float base=path_ref_speed*TURN_ARC_COUNTS_PER_MM;
        float ir_bias=0.0f,cross_gain=0.4f;
        if((leg->heading&1U)!=0U && remaining>90.0f){
            cross_gain=0.15f;
            uint16_t l0=ir.ema10_adc[IR_WALL_L0],r0=ir.ema10_adc[IR_WALL_R0];
            uint16_t l45=ir.ema10_adc[IR_WALL_L45],r45=ir.ema10_adc[IR_WALL_R45];
            uint16_t l45_th=ir_cal.wall_on_l45?ir_cal.wall_on_l45:450U;
            uint16_t r45_th=ir_cal.wall_on_r45?ir_cal.wall_on_r45:400U;
            float ls=fmaxf(l0>320U?(float)(l0-320U):0.0f,l45>l45_th?(float)(l45-l45_th):0.0f);
            float rs=fmaxf(r0>320U?(float)(r0-320U):0.0f,r45>r45_th?(float)(r45-r45_th):0.0f);
            if(ls>rs+40.0f)ir_bias=-clampf((ls-rs)*0.028f,0.0f,7.0f);
            else if(rs>ls+40.0f)ir_bias=clampf((rs-ls)*0.028f,0.0f,7.0f);
        }
        float correction=clampf(cross*cross_gain,-5.0f,5.0f);
        path_last_ir_bias=ir_bias;path_last_correction=correction;
        float steer=DriveHeading_Steer(north_yaw-heading+correction+ir_bias,yaw,gz,45.0f,5.0f,0.4f*base);
        DriveBase_DesaturateDiff(base,steer,TURN_ARC_WHEEL_MAX_PPS,1200.0f,&left,&right);
    }
    int16_t pl=0,pr=0;
    DriveWheel_StepSigned(&wheels,&DriveWheel_CorridorDefault,left,right,speed_l,speed_r,&pl,&pr);
    if(diag_capture){diag_ref_l=left;diag_ref_r=right;diag_ref_valid=1U;}
    Motor_SetPairPermille(pl,pr);
    if(leg->kind!=MAZE_PATH_STRAIGHT)diag_sum_pwm(path_cfg.max_pwm);
}

static uint8_t front_wall_visible(uint16_t fl,uint16_t fr){
    uint16_t f_lost_l=(ir_cal.open_l90<fa_ref.l90)?(uint16_t)(ir_cal.open_l90+(fa_ref.l90-ir_cal.open_l90)/6U):(uint16_t)(fa_ref.wall_off_l90/2U);
    uint16_t f_lost_r=(ir_cal.open_r90<fa_ref.r90)?(uint16_t)(ir_cal.open_r90+(fa_ref.r90-ir_cal.open_r90)/6U):(uint16_t)(fa_ref.wall_off_r90/2U);
    return (uint8_t)(fl>=f_lost_l && fr>=f_lost_r);
}
static void maze_control_tick(void){
    uint8_t st=phase;if(st==IDLE || st==FAILED)return;
    if(Board_ButtonPressed()){key_latch=1U;fail("STOP");return;}
    if(Board_GetClockFault()){fail("CLOCK_FAULT");return;}
    if(st==BRAKE){
        dl=Encoder_GetLeftCount()-start_l;dr=Encoder_GetRightCount()-start_r;
        if(brake_next==PATH_ARRIVED){
            if(!fresh_imu(run_mpu,&yaw,&gz)){if(++imu_stale_ticks>=10U)fail("IMU_STALE");return;}
    imu_stale_ticks=0U;
            path_odometry();
        }
        if(++ticks>=35U){Motor_LockOutputs();phase=brake_next;}
        return;
    }
    if(st!=STRAIGHT && st!=PIVOT && st!=ALIGN && st!=ARC && st!=SMOOTH_PATH){
        if(!Motor_OutputsLocked())fail("UNEXPECTED_UNLOCK");
        return;
    }
    if(Motor_OutputsLocked()){fail("MOTOR_LOCKED");return;}
    if(!fresh_imu(run_mpu,&yaw,&gz)){if(++imu_stale_ticks>=10U)fail("IMU_STALE");return;}
    imu_stale_ticks=0U;
    if(diag_capture)diag_tick_imu=1U;
    if(Control_GetWallIRSnapshot(&ir)!=IR_WALL_VALID){fail("IR_STALE");return;}
    if(diag_capture)diag_tick_ir=1U;
    if(++ticks>30000U){fail("SEGMENT_TIMEOUT");return;}
    int32_t l=Encoder_GetLeftCount(),r=Encoder_GetRightCount();
    dl=l-start_l;dr=r-start_r;
    int16_t pl=0,pr=0;Motor_GetAppliedPairPermille(&pl,&pr);
    uint8_t driving_l=st==ARC?fabsf(arc.left_ref_pps)>=250.0f:abs(pl)>150;
    uint8_t driving_r=st==ARC?fabsf(arc.right_ref_pps)>=250.0f:abs(pr)>150;
    stall_l=(driving_l && l==last_l)?stall_l+1U:0U;
    stall_r=(driving_r && r==last_r)?stall_r+1U:0U;
    last_l=l;last_r=r;
    uint32_t stall_limit=st==ARC?150U:450U;
    if(stall_l>=stall_limit || stall_r>=stall_limit){fail("STALL");return;}
    if(st==ARC){step_arc(l,r);return;}
    if(st==SMOOTH_PATH){step_smooth_path();return;}
    float e=DriveHeading_WrapDeg(target_yaw-yaw);
    if(st==PIVOT){
        if(labs(dl+dr)>CENTER_TOL_COUNTS*2L){fail("PIVOT_TRANSLATION");return;}
        if(fabsf(e)<=1.6f){
            Motor_SetPairPermille(0,0);
            DriveBase_ResetWheels(&wheels);
            if(fabsf(gz)<20.0f){if(++settle_ticks>=6U)brake(TURNED);}else settle_ticks=0U;
        }else{
            settle_ticks=0U;
            float sign=e>=0.0f?1.0f:-1.0f;
            float desired=75.0f*fabsf(e)-1.7f*(sign*gz);
            float ramp=450.0f+35.0f*(float)ticks;
            if(desired>ramp)desired=ramp;
            /* Allow negative D-term braking while spinning; only enforce stiction floor near standstill. */
            float min_v=(fabsf(gz)<25.0f)?260.0f:-1200.0f;
            float v=clampf(desired,min_v,5600.0f);
            if(e<0.0f)v=-v;
            DriveWheel_StepSigned(&wheels,&pivot_cfg,-v,v,Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),&pl,&pr);
            Motor_SetPairPermille(pl,pr);
        }
        return;
    }
    if(st==ALIGN){
        if(labs(dl)>750L || labs(dr)>750L || fabsf(e)>30.0f){fail("ALIGN_RANGE");return;}
        if(!front_wall_visible(ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90])){fail("FRONT_WALL_LOST");return;}
        if(ticks>4000U){fail("ALIGN_TIMEOUT");return;}
        if(ticks==1U || ticks%2U==0U){
            if(!FA_Step(&fa,&fa_cfg,ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],fa_ref.l90,fa_ref.r90,gz,FA_DT)){fail("ALIGN_INVALID");return;}
            if(fa.settle_ticks>=FA_SETTLE_TICKS){brake(ALIGNED);return;}
        }
        DriveBase_StepFrontAlign(&wheels,fa.left_ref,fa.right_ref,(float)fa_cfg.max_pwm);return;
    }
    if(dl<-30L || dr<-30L || labs(dl-dr)>800L){fail("WHEEL_DIVERGENCE");return;}
    if(fabsf(e)>35.0f){fail("YAW_LIMIT");return;}
    int32_t avg=straight_position(),rem=target_counts-avg;
    uint16_t fl=ir.ema10_adc[IR_WALL_L90],fr=ir.ema10_adc[IR_WALL_R90];
    if(!seg_continue && (!is_fast_mode() || fast_end_front) &&
       rem<=(int32_t)(ONEBOX_TARGET_L/2L) && fl>=fa_ref.l90 && fr>=fa_ref.r90 &&
       (!is_fast_mode() || (fl<3900U && fr<3900U))){
        brake(ARRIVED);return;
    }
    /* A front wall at center-reference range before the final half-cell,
       or near physical contact, is unsafe. */
    if(((rem>(int32_t)(ONEBOX_TARGET_L/2L) || (is_fast_mode() && !fast_end_front)) &&
        fl>=fa_ref.l90 && fr>=fa_ref.r90) ||
       (fl>(uint32_t)fa_ref.l90*22U/10U && fr>(uint32_t)fa_ref.r90*22U/10U) ||
       fl>=3900U || fr>=3900U){
        fail("FRONT_TOO_CLOSE");return;
    }
    if(arc_armed && try_start_arc(avg,e,fl,fr)){step_arc(l,r);return;}
    side_l=DriveWall_PresenceStep(side_l,ir.ema10_adc[IR_WALL_L0],ir_cal.wall_on_l0,ir_cal.wall_off_l0,&deb_l,5U);
    side_r=DriveWall_PresenceStep(side_r,ir.ema10_adc[IR_WALL_R0],ir_cal.wall_on_r0,ir_cal.wall_off_r0,&deb_r,5U);
    uint8_t mask=(uint8_t)(side_l|(side_r<<1));
    if(arc_armed && mask && fabsf(e)<6.0f && arc_approach.open_samples==0U &&
       (avg-arc_origin_counts)<(int32_t)lroundf(86.0f/MOTION_MM_PER_COUNT)){
        float lat_sum=0.0f;uint8_t lat_n=0U;
        if(side_l && center_l>ir_cal.open_l0+20U && ir.ema10_adc[IR_WALL_L0]>=ir_cal.wall_on_l0 &&
           ir.ema10_adc[IR_WALL_L0]>ir_cal.open_l0+20U && ir.ema10_adc[IR_WALL_L0]<3950U){
            float d_l=IR_WALL_CENTER_DIST_MM*sqrtf((float)(center_l-ir_cal.open_l0)/(float)(ir.ema10_adc[IR_WALL_L0]-ir_cal.open_l0));
            lat_sum+=IR_WALL_CENTER_DIST_MM-d_l;lat_n++;
        }
        if(side_r && center_r>ir_cal.open_r0+20U && ir.ema10_adc[IR_WALL_R0]>=ir_cal.wall_on_r0 &&
           ir.ema10_adc[IR_WALL_R0]>ir_cal.open_r0+20U && ir.ema10_adc[IR_WALL_R0]<3950U){
            float d_r=IR_WALL_CENTER_DIST_MM*sqrtf((float)(center_r-ir_cal.open_r0)/(float)(ir.ema10_adc[IR_WALL_R0]-ir_cal.open_r0));
            lat_sum+=d_r-IR_WALL_CENTER_DIST_MM;lat_n++;
        }
        if(lat_n){
            float lat_meas=clampf(lat_sum/(float)lat_n,-12.0f,12.0f);
            arc_entry_lat_mm=clampf(arc_entry_lat_mm+0.25f*(lat_meas-arc_entry_lat_mm),-12.0f,12.0f);
            if(diag_level){diag_lat=arc_entry_lat_mm;diag_lat_valid=1U;diag_lat_us=micros();}
        }
    }
    if(ticks==1U || ticks%2U==0U){
        LC_Input in={0};LC_StepResult out;
        in.s_left=ir.raw_adc[IR_WALL_L0];in.s_right=ir.raw_adc[IR_WALL_R0];
        in.x_enc_mm=(float)avg*MOTION_MM_PER_COUNT+90.0f;
        in.velocity_mm_s=0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT;
        in.yaw_deg=-e;in.yaw_valid=1U;
        if(lc_active && LC_Step(&lc,&lc_cfg,&in,&out) && out.correction_valid){
            float correction=clampf(lc.cumulative_corr_mm,-12.0f,12.0f);
            lc_event=out;lc_cum100=(int32_t)lroundf(correction*100.0f);lc_pending=1U;
        }
        int32_t corr_counts=lc_active?(int32_t)lroundf(clampf(lc.cumulative_corr_mm,-12.0f,12.0f)/MOTION_MM_PER_COUNT):0L;
        int32_t nominal_end=(int32_t)(seg_cells_done+1U)*ONEBOX_TARGET_L;
        seg_cell_end_counts=nominal_end-corr_counts;
        if(seg_cell_end_counts<avg-50L)seg_cell_end_counts=avg;
        target_counts=is_fast_mode()?(int32_t)fast_leg_cells*ONEBOX_TARGET_L-corr_counts:
                               seg_cell_end_counts+(seg_continue?ONEBOX_TARGET_L:0L);
    }
    float turn_wall_hold_mm=(steps==0U && !returning && mask==3U)?100.0f:45.0f;
    uint8_t near_turn=(uint8_t)(arc_armed &&
        ((avg-arc_origin_counts)>=(int32_t)lroundf(turn_wall_hold_mm/MOTION_MM_PER_COUNT) ||
         arc_approach.open_samples>0U ||
         arc_approach.event!=LC_EDGE_NONE));
    uint8_t use_fusion=(uint8_t)(mask && !near_turn);
    if(use_fusion){
        if(!DW_StepFusion(&dw,&dw_cfg,ir.ema10_adc[IR_WALL_L0],ir.ema10_adc[IR_WALL_R0],center_l,center_r,gz,0.001f,mask)){fail("WALL_PID");return;}
        /* Looser cap + faster wall pull when off-center; taper yaw counter-pull above |dw.error|>=0.20. */
        float wall_gain=is_fast_mode()?1.6f:1.45f;
        float excess_e=0.0f;
        if(e>1.0f)excess_e=e-1.0f;
        else if(e<-1.0f)excess_e=e+1.0f;
        float pull_scale=fmaxf(0.0f,1.0f-fabsf(dw.error)/0.20f);
        dw.output=clampf(dw.output*wall_gain-55.0f*excess_e*pull_scale,-dw_cfg.cap,dw_cfg.cap);
    }else if(!DW_StepHeading(&dw,&dw_cfg,target_yaw,yaw,gz,45.0f)){fail("HEADING_PID");return;}
    uint8_t sstate=(uint8_t)((mask&3U)|(use_fusion?4U:0U)|(arc_armed?8U:0U));
    if(prev_steer_state==0xFFU){
        steer_smoothed=dw.output;
        steer_slew_ticks=0U;
    }else if(sstate!=prev_steer_state){
        steer_slew_ticks=10U;
        evq_push(EV_STEER_SW,mask,(uint8_t)(prev_steer_state&3U),
                 use_fusion,arc_armed,(int32_t)lroundf(dw.output*10.0f),(int32_t)lroundf(e*10.0f),0L,0L);
    }
    if(sstate!=prev_steer_state)prev_steer_state=sstate;
    if(steer_slew_ticks>0U){
        float delta=clampf(dw.output-steer_smoothed,-120.0f,120.0f);
        steer_smoothed+=delta;
        steer_slew_ticks--;
    }else{
        steer_smoothed=dw.output;
    }
    if(avg>=seg_cell_end_counts && seg_continue){
        seg_last_center_counts=seg_cell_end_counts;
        seg_cells_done++;
        seg_continue=is_fast_mode() && seg_cells_done+1U<fast_leg_cells;
        seg_decided=0U;
        arc_aborted=0U;
        lookahead_obs_n=0U;
        int32_t corr_counts=lc_active?(int32_t)lroundf(clampf(lc.cumulative_corr_mm,-12.0f,12.0f)/MOTION_MM_PER_COUNT):0L;
        seg_cell_end_counts=(int32_t)(seg_cells_done+1U)*ONEBOX_TARGET_L-corr_counts;
        if(seg_cell_end_counts<avg+200L)seg_cell_end_counts=avg+200L;
        if(!is_fast_mode())target_counts=seg_cell_end_counts;
    }
    rem=target_counts-avg;
    if(rem<=0){brake(ARRIVED);return;}
    /* Preserve the existing PPS ramp and steering-priority desaturation.
     * Reserve the last 10% duty for the faster-reference wheel only. */
    float base=dw.base,steer=steer_smoothed;
    uint32_t ramp_ticks=ticks;
    if(is_fast_mode()){
        /* Brake smoothly once to turn speed at 93.1 mm if this leg ends with a turn;
         * if no turn awaits or an arc was skipped, decelerate smoothly to leg end. */
        uint8_t expect_arc=fast_end_turn && !arc_aborted && (arc_armed || !fast_arc_checked);
        int32_t entry_rem=expect_arc?(ONEBOX_TARGET_L-1246L):0L;
        float term_pps=expect_arc?(arc_armed?arc_cfg.speed_mm_s*TURN_ARC_COUNTS_PER_MM:fast_terminal_pps):
                                  1100.0f;
        float approach_counts=fmaxf(0.0f,(float)(rem-entry_rem));
        float limit=sqrtf(term_pps*term_pps+2.0f*FAST_DECEL_PPS2*approach_counts);
        if(arc_aborted && limit>fast_terminal_pps)limit=fast_terminal_pps;
        if(arc_armed && fast_leg_cells==1U && limit>term_pps)limit=term_pps;
        if(!expect_arc && fast_end_front && !seg_continue && rem<=(int32_t)(ONEBOX_TARGET_L/2L) && limit>3200.0f)limit=3200.0f;
        uint8_t bstate=(uint8_t)((expect_arc?1U:0U)|(arc_armed?2U:0U)|(arc_aborted?4U:0U)|
                                 (fast_arc_checked?8U:0U)|(fast_end_front?16U:0U)|((base>limit)?32U:0U));
        if(bstate!=prev_brake_state){
            evq_push(EV_BRAKE_DEC,bstate,expect_arc,arc_armed,arc_aborted,
                     rem,entry_rem,(int32_t)lroundf(term_pps),(int32_t)lroundf(limit));
            prev_brake_state=bstate;
        }
        if(base>limit){steer*=limit/base;base=limit;}
    }else if(arc_armed || arc_aborted){
        float arc_pps=arc_cfg.speed_mm_s*TURN_ARC_COUNTS_PER_MM;
        float limit=arc_pps;
        if(arc_armed){
            float approach_counts=fmaxf(0.0f,(float)((arc_origin_counts+1246L)-avg));
            limit=sqrtf(arc_pps*arc_pps+2.0f*FAST_DECEL_PPS2*approach_counts);
            if(straight_offset_counts && !seg_cells_done && limit>arc_pps)limit=arc_pps;
        }
        uint8_t bstate=(uint8_t)((arc_armed?2U:0U)|(arc_aborted?4U:0U)|((base>limit)?32U:0U));
        if(bstate!=prev_brake_state){
            evq_push(EV_BRAKE_DEC,bstate,0U,arc_armed,arc_aborted,
                     rem,0L,(int32_t)lroundf(arc_pps),(int32_t)lroundf(limit));
            prev_brake_state=bstate;
        }
        if(base>limit){steer*=limit/base;base=limit;}
    }
    if(ticks%5U==1U){
        volatile MazeTraceSample *ts=&trace_buf[trace_head];
        ts->ms=millis()-started;ts->st=STRAIGHT;ts->dl=dl;ts->dr=dr;
        ts->sp_l=Encoder_GetLeftSpeedPPS();ts->sp_r=Encoder_GetRightSpeedPPS();
        ts->yaw_cd=(int16_t)lroundf(yaw*100.0f);ts->gz_cd=(int16_t)lroundf(gz*100.0f);
        ts->u10=(int16_t)lroundf(steer*10.0f);
        trace_head=(uint8_t)((trace_head+1U)%MAZE_TRACE_CAP);
        if(trace_count<MAZE_TRACE_CAP)trace_count++;
    }
    if(straight_offset_counts && !seg_cells_done)ramp_ticks+=DriveProfile_CorridorDefault.ramp_ticks;
    static const DriveProfile_Config maze_stop_profile={180U,420L,150L,0.05f,950.0f};
    const DriveProfile_Config *dp=(mode==2U && !arc_armed)?&maze_stop_profile:&DriveProfile_CorridorDefault;
    int32_t ramp_rem=(arc_armed || is_fast_mode())?target_counts:rem;
    float ramp=DriveProfile_Ramp(dp,ramp_ticks,target_counts,ramp_rem,base);
    float ref_l=0.0f,ref_r=0.0f;
    DriveBase_DesaturateDiff(base*ramp,steer*ramp,DW_WHEEL_MAX,
                             200.0f,&ref_l,&ref_r);
    DriveWheel_StepForwardReserve(&wheels,&wheel_cfg,SLOW_STEER_RESERVE_PWM,ref_l,ref_r,
                                  Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),&pl,&pr);
    if(diag_capture){diag_ref_l=ref_l;diag_ref_r=ref_r;diag_ref_valid=1U;diag_steer=steer;diag_steer_valid=1U;}
    Motor_SetPairPermille(pl,pr);
}

/* Samples are snapshots after the normal control step. No sensor transaction,
 * printf, UART, allocation or flash operation occurs in the observer. */
static uint8_t diag_path_arc(uint8_t st){
    return st==SMOOTH_PATH && path_leg<path.count && path.legs[path_leg].kind!=MAZE_PATH_STRAIGHT;
}
static int16_t diag_i16(float v){
    if(!isfinite(v))return 0;
    v=clampf(v,-32768.0f,32767.0f);
    return (int16_t)v;
}
static uint8_t diag_wall_mask(void){
    return (uint8_t)((ir.ema10_adc[IR_WALL_L0]>=ir_cal.wall_on_l0?1U:0U)|
        (ir.ema10_adc[IR_WALL_R0]>=ir_cal.wall_on_r0?2U:0U)|
        ((ir.ema10_adc[IR_WALL_L90]>=fa_ref.wall_on_l90 &&
          ir.ema10_adc[IR_WALL_R90]>=fa_ref.wall_on_r90)?4U:0U));
}

static void diag_sum_begin(const TurnArc_State *st,const TurnArc_Config *cfg,uint8_t is_path){
    if(!diag_level)return;
    if(diag_summary_active){diag_sum_drops++;diag_summary_active=0U;}
    MazeArcSummary *q=&diag_summary;
    memset(q,0,sizeof *q);
    q->id=diag_arc_id;q->start_us=micros()-diag_origin_us;
    q->gap_us=diag_last_end_us?q->start_us-diag_last_end_us:UINT32_MAX;
    q->kind=cfg->kind;q->turn=cfg->dir;q->is_path=is_path;q->x=px;q->y=py;
    q->cfg_entry10=(uint16_t)lroundf(cfg->entry_mm*10.0f);q->cfg_exit10=(uint16_t)lroundf(cfg->exit_mm*10.0f);
    q->cfg_speed10=(uint16_t)lroundf(cfg->speed_mm_s*10.0f);q->cfg_w10=(uint16_t)lroundf(cfg->max_w_dps*10.0f);
    q->cfg_alpha=(uint16_t)lroundf(cfg->alpha_dps2);q->cfg_kp100=(uint16_t)lroundf(cfg->angle_kp*100.0f);
    q->cfg_kg100=(uint16_t)lroundf(cfg->gyro_rate_kp*100.0f);q->cfg_kh100=(uint16_t)lroundf(cfg->heading_kp*100.0f);
    q->cfg_pwm=cfg->max_pwm;q->cfg_chain=is_path?0U:arc_cfg_chain;
    q->start_fwd10=is_path?0:diag_i16(arc_start_mm*10.0f);
    q->h_in=is_path?path.legs[path_leg].heading:(uint8_t)(dir*2U);
    q->h_out=is_path?(uint8_t)((q->h_in+8-(int)lroundf(st->target_angle_deg/45.0f))&7):(uint8_t)(arc_dir*2U);
    q->yaw_entry=diag_i16(yaw*100.0f);q->gz_entry=diag_i16(gz*10.0f);
    q->ref_yaw_start=st->prev_yaw_deg;q->wall_entry=diag_wall_mask();
    for(unsigned i=0;i<6U;i++)q->ir_entry[i]=ir.ema10_adc[i];
    q->lat_valid=(uint8_t)(!is_path && diag_lat_valid);
    q->lat10=q->lat_valid?diag_i16(diag_lat*10.0f):0;
    q->lat_age_ms=q->lat_valid?(int32_t)((micros()-diag_lat_us)/1000U):-1;
    q->chain=is_path?0U:arc_blind_chain;
    diag_summary_active=1U;
}
static void diag_sum_tick(const TurnArc_State *st){
    if(!diag_summary_active)return;
    MazeArcSummary *q=&diag_summary;
    uint8_t ap=st->done?TURN_ARC_PHASE_EXIT:st->phase;
    if(ap>0U && ap<6U && q->phase_ticks[ap]<UINT16_MAX)q->phase_ticks[ap]++;
    /* Integrate the controller's rate target: diagnostic profile reference,
       not an independent open-loop geometric yaw trajectory. */
    q->ref_rel+=st->w_target_dps*TURN_ARC_DT_S;
    int16_t e=diag_i16(fabsf(st->rel_yaw_deg-q->ref_rel)*100.0f);
    int16_t g=diag_i16(fabsf(gz)*10.0f);
    if(e>q->profile_peak)q->profile_peak=e;
    if(g>q->gz_peak)q->gz_peak=g;
}
static void diag_sum_pwm(uint16_t cap){
    if(!diag_summary_active)return;
    int16_t pl,pr;Motor_GetAppliedPairPermille(&pl,&pr);
    MazeArcSummary *q=&diag_summary;
    int l=abs(pl),r=abs(pr);
    if(l>q->pwm_l)q->pwm_l=(int16_t)l;
    if(r>q->pwm_r)q->pwm_r=(int16_t)r;
    if(l>=cap && q->sat_l<UINT16_MAX)q->sat_l++;
    if(r>=cap && q->sat_r<UINT16_MAX)q->sat_r++;
}
static void diag_sum_finish(const TurnArc_State *st,uint8_t pose_ok,const char *why,float raw,float capped,float applied,uint8_t offset_valid){
    if(!diag_summary_active)return;
    MazeArcSummary *q=&diag_summary;
    q->end_us=micros()-diag_origin_us;diag_last_end_us=q->end_us;
    q->yaw_exit=diag_i16(yaw*100.0f);q->gz_exit=diag_i16(gz*10.0f);
    int16_t g=diag_i16(fabsf(gz)*10.0f);if(g>q->gz_peak)q->gz_peak=g;
    q->yaw_end_err=diag_i16(st->angle_error_deg*100.0f);
    q->wall_exit=diag_wall_mask();
    for(unsigned i=0;i<6U;i++)q->ir_exit[i]=ir.ema10_adc[i];
    q->geom_valid=(uint8_t)!q->is_path;
    if(q->geom_valid){q->fwd10=diag_i16(arc_forward_mm*10.0f);q->out10=diag_i16(arc_outgoing_mm*10.0f);}
    q->raw10=diag_i16(raw*10.0f);q->clamp10=diag_i16(capped*10.0f);q->applied10=diag_i16(applied*10.0f);
    q->offset_valid=offset_valid;q->pose_ok=pose_ok;q->exit_reason=st->exit_reason;q->result=why;
    uint8_t next=(uint8_t)((diag_sum_head+1U)%AD_SUM_CAP);
    if(next==diag_sum_tail)diag_sum_drops++;
    else{diag_summary_queue[diag_sum_head]=*q;__DMB();diag_sum_head=next;}
    diag_summary_active=0U;
}
static void diag_sum_fault(void){
    if(diag_summary_active)diag_sum_finish(diag_summary.is_path?&path_arc:&arc,0U,failure?failure:"FAIL",0.0f,0.0f,0.0f,0U);
}
static uint8_t diag_sum_drain(void){
    if(diag_sum_tail==diag_sum_head)return 1U;
    const MazeArcSummary *q=&diag_summary_queue[diag_sum_tail];
    char line[960];
    int n=snprintf(line,sizeof line,
        "MAZE,ARC_SUMMARY,id=%lu,kind=%u,turn=%d,path=%u,x=%u,y=%u,h_in45=%u,h_out45=%u,start_us=%lu,end_us=%lu,gap_us=%lu,entry_ms=%u,accel_ms=%u,cruise_ms=%u,decel_ms=%u,exit_ms=%u,yaw_in_cd=%d,yaw_out_cd=%d,yaw_end_err_cd=%d,profile_peak_cd=%d,gz_in_d10=%d,gz_out_d10=%d,gz_peak_d10=%d,wall_in=%u,wall_out=%u,ir_in=%u:%u:%u:%u:%u:%u,ir_out=%u:%u:%u:%u:%u:%u,lat10=%d,lat_valid=%u,lat_age_ms=%ld,fwd10=%d,out10=%d,geom_valid=%u,raw10=%d,clamp10=%d,applied10=%d,offset_valid=%u,pwm_l_peak=%d,pwm_r_peak=%d,sat_l_ms=%u,sat_r_ms=%u,chain=%u,pose_ok=%u,exit_reason=%u,result=%s,cfg=%u:%u:%u:%u:%u:%u:%u:%u:%u:%u,start_fwd10=%d\r\n",
        (unsigned long)q->id,q->kind,q->turn,q->is_path,q->x,q->y,q->h_in,q->h_out,
        (unsigned long)q->start_us,(unsigned long)q->end_us,(unsigned long)q->gap_us,
        q->phase_ticks[1],q->phase_ticks[2],q->phase_ticks[3],q->phase_ticks[4],q->phase_ticks[5],
        q->yaw_entry,q->yaw_exit,q->yaw_end_err,q->profile_peak,q->gz_entry,q->gz_exit,q->gz_peak,
        q->wall_entry,q->wall_exit,q->ir_entry[0],q->ir_entry[1],q->ir_entry[2],q->ir_entry[3],q->ir_entry[4],q->ir_entry[5],
        q->ir_exit[0],q->ir_exit[1],q->ir_exit[2],q->ir_exit[3],q->ir_exit[4],q->ir_exit[5],
        q->lat10,q->lat_valid,(long)q->lat_age_ms,q->fwd10,q->out10,q->geom_valid,q->raw10,q->clamp10,q->applied10,q->offset_valid,
        q->pwm_l,q->pwm_r,q->sat_l,q->sat_r,q->chain,q->pose_ok,q->exit_reason,q->result,
        q->cfg_entry10,q->cfg_exit10,q->cfg_speed10,q->cfg_w10,q->cfg_alpha,q->cfg_kp100,q->cfg_kg100,q->cfg_kh100,q->cfg_pwm,q->cfg_chain,q->start_fwd10);
    if(n<=0 || n>=(int)sizeof line){diag_sum_drops++;}
    else{
        BT_Profile_t p;BT_GetProfile(&p);
        if(p.tx_queue>BT_TX_BUF_SIZE-(uint16_t)n-128U)return 0U;
        if(!BT_TrySendData((const uint8_t *)line,(uint16_t)n))return 0U;
    }
    diag_sum_tail=(uint8_t)((diag_sum_tail+1U)%AD_SUM_CAP);
    return diag_sum_tail==diag_sum_head;
}

static uint8_t diag_windows_active(void){
    for(unsigned i=0;i<AD_WINDOWS;i++)if(diag_trace.windows[i].active)return 1U;
    return 0U;
}
static void diag_observer_tick(void){
    if(!diag_capture){maze_control_tick();if(phase==FAILED)diag_sum_fault();return;}
    uint8_t before=phase,was_path=diag_path_arc(before);
    uint8_t was_arc=(uint8_t)(before==ARC || was_path);
    uint32_t prev_id=diag_arc_id;
    diag_tick_imu=diag_tick_ir=diag_ref_valid=diag_steer_valid=0U;
    maze_control_tick();
    uint8_t after=phase,is_path=diag_path_arc(after);
    if(after==FAILED)diag_sum_fault();
    uint8_t in_arc=(uint8_t)(after==ARC || is_path);
    uint8_t entered=(uint8_t)(in_arc && (!was_arc || prev_id!=diag_arc_id));
    uint8_t exited=(uint8_t)(was_arc && (!in_arc || prev_id!=diag_arc_id));
    diag_tick++;
    if(exited)diag_last_exit_tick=diag_tick;
    uint8_t chain=(uint8_t)(entered && diag_last_exit_tick && diag_tick-diag_last_exit_tick<=100U);
    if(was_arc || in_arc)diag_last_arc_tick=diag_tick;
    uint8_t relevant=(uint8_t)(was_arc || in_arc || arc_armed ||
        (diag_last_arc_tick && diag_tick-diag_last_arc_tick<=100U) || diag_chain_align_pending);
    uint8_t fault=(uint8_t)((after==FAILED || diag_end_fault) && !diag_fault_seen);
    if(fault){diag_fault_seen=1U;diag_end_fault=0U;}
    /* A stop outside an arc is not an arc fault, but never loses a prior capture. */
    if(diag_end_requested && !fault && !diag_windows_active()){
        diag_capture=0U;return;
    }
    AD_Sample sample={0};
    sample.timestamp_us=micros()-diag_origin_us;
    sample.enc_l=(int32_t)((uint32_t)Encoder_GetLeftCount()-(uint32_t)run_origin_l);
    sample.enc_r=(int32_t)((uint32_t)Encoder_GetRightCount()-(uint32_t)run_origin_r);
    sample.yaw_cd=diag_i16(yaw*100.0f);sample.gz_d10=diag_i16(gz*10.0f);
    sample.l0=ir.ema10_adc[IR_WALL_L0];sample.r0=ir.ema10_adc[IR_WALL_R0];
    Motor_GetAppliedPairPermille(&sample.pwm_l,&sample.pwm_r);
    uint8_t mask=diag_wall_mask();
    uint32_t imu_seq=run_mpu?run_mpu->published_sequence:0U;
    sample.flags=(uint8_t)(mask|(diag_tick_ir?8U:0U)|(diag_tick_imu?16U:0U)|
        (diag_tick_ir && ir.scan_count!=diag_last_ir_scan?32U:0U)|
        (diag_tick_imu && imu_seq!=diag_last_mpu_seq?64U:0U)|(fault?128U:0U));
    if(diag_tick_ir)diag_last_ir_scan=ir.scan_count;
    if(diag_tick_imu)diag_last_mpu_seq=imu_seq;
    const TurnArc_State *state=in_arc?(is_path?&path_arc:&arc):((was_arc && !was_path)?&arc:0);
    if(state){
        sample.arc_id=(uint16_t)(in_arc?diag_arc_id:prev_id);
        sample.phase=state->done?TURN_ARC_PHASE_EXIT:state->phase;
        sample.w_ref_d10=diag_i16(state->w_target_dps*10.0f);
        sample.w_cmd_d10=diag_i16(state->w_cmd_dps*10.0f);
    }
    if(!state && was_arc){sample.arc_id=(uint16_t)prev_id;sample.phase=TURN_ARC_PHASE_EXIT;}
    uint8_t saturated=(uint8_t)((abs(sample.pwm_l)>=1000?1U:0U)|(abs(sample.pwm_r)>=1000?2U:0U));
    uint16_t reasons=(uint16_t)((exited?1U:0U)|(entered?2U:0U)|
        (diag_tick_ir && mask!=diag_last_mask?4U:0U)|
        ((saturated&~diag_last_sat)?8U:0U)|(diag_chain_align_pending?16U:0U)|(chain?32U:0U));
    diag_last_mask=mask;diag_last_sat=saturated;diag_chain_align_pending=0U;
    if(diag_level>=3U){
        AD_Push(&diag_trace,&sample);
        if(relevant && reasons && !diag_end_requested)(void)AD_Trigger(&diag_trace,reasons,0U);
        if(fault && relevant)(void)AD_Trigger(&diag_trace,(uint16_t)(0x8000U|reasons),1U);
    }
    if(relevant && (!diag_end_requested || fault) && (diag_tick%5U==0U || fault)){
        AD_DebugSample d={0};d.fast=sample;
        d.l45=ir.ema10_adc[IR_WALL_L45];d.r45=ir.ema10_adc[IR_WALL_R45];
        d.l90=ir.ema10_adc[IR_WALL_L90];d.r90=ir.ema10_adc[IR_WALL_R90];
        d.sp_l=diag_i16(Encoder_GetLeftSpeedPPS());d.sp_r=diag_i16(Encoder_GetRightSpeedPPS());
        d.ref_l=diag_i16(diag_ref_l);d.ref_r=diag_i16(diag_ref_r);
        d.fwd_d10=diag_i16(arc_forward_mm*10.0f);d.out_d10=diag_i16(arc_outgoing_mm*10.0f);
        d.lat_d10=diag_i16(diag_lat*10.0f);d.steer_d10=diag_i16(diag_steer*10.0f);
        d.ir_scan=(uint16_t)ir.scan_count;d.imu_seq=(uint16_t)imu_seq;
        d.valid=(uint16_t)((diag_lat_valid && (after==ARC || arc_armed || (was_arc&&!was_path))?1U:0U)|
            ((after==ARC || (was_arc&&!was_path))?2U:0U)|(state?4U:0U)|
            (diag_ref_valid?8U:0U)|(diag_steer_valid?32U:0U)|(saturated<<6));
        if(in_arc && diag_summary_active && diag_summary.id==diag_arc_id){
            d.reserved=(uint16_t)diag_i16(DriveHeading_WrapDeg(diag_summary.ref_yaw_start+diag_summary.ref_rel)*100.0f);d.valid|=16U;
        }
        AD_PushDebug(&diag_trace,&d);
        if(fault)AD_FreezeDebug(&diag_trace,2U);
    }
    if(diag_end_requested && !diag_windows_active())diag_capture=0U;
}
void MazeRun_Tick(void){
    if(!diag_perf_on){diag_observer_tick();return;}
    uint32_t t=micros();
    if(diag_perf_n){uint32_t dt=t-diag_perf_prev;if(dt>1500U)diag_perf_gaps++;if(dt>1050U || dt<950U)diag_perf_late++;}
    diag_perf_prev=t;
    diag_observer_tick();
    uint32_t cost=micros()-t;diag_perf_n++;diag_perf_sum+=cost;
    if(cost>diag_perf_max)diag_perf_max=cost;
}
static void diag_report(void){
    BT_Printf("MAZE,ARC_DIAG,level=%u,pending=%u,run=%lu\r\n",
        diag_level,diag_export_pending,(unsigned long)diag_run_id);
}
static void diag_service(uint32_t now,uint8_t other_busy){
    if(!diag_export_pending || other_busy || !Motor_OutputsLocked())return;
    if(diag_capture){
        if(now-diag_end_ms<100U)return;
        /* If control is no longer scheduled, export explicitly partial windows. */
        uint32_t p=irq_lock();diag_capture=0U;irq_unlock(p);
    }
    if(!diag_export_started){
        AD_ExportStart(&diag_export,diag_run_id);diag_export_started=1U;
    }
    if(!diag_export.stage)return; /* Retain RAM until host ACK or cancel. */
    BT_Profile_t profile;BT_GetProfile(&profile);
    if(profile.tx_queue>512U)return;
    uint8_t packet[AD_WIRE_MAX];AD_Export next;
    uint16_t n=AD_ExportFrame(&diag_trace,&diag_export,&next,packet);
    if(n && BT_TrySendData(packet,n))diag_export=next;
}
static void tune_report(void){
    BT_Printf("MAZE,ARC_TUNE,entry10=%u,chain10=%u,exit10=%u,grid=3,armed=%u,fast_pps=%u,route_crc=%lu\r\n",tune_entry10,tune_chain10,tune_exit10,tune_armed,fast_pps,(unsigned long)tune_route_crc);
}
static void diag_command(uint8_t sm,uint8_t other_busy){
    if(phase!=IDLE || !Motor_OutputsLocked()){reject("ARC_DIAG_BUSY");return;}
    if(diag_frame_n==1U && diag_frame[0]=='Q'){
        if(sm!=3U || other_busy || diag_export_pending){reject("ARC_TUNE_BUSY");return;}
        tune_report();return;
    }
    if(diag_frame_n==1U && diag_frame[0]=='D'){
        if(sm!=3U || other_busy || diag_export_pending){reject("ARC_TUNE_BUSY");return;}
        tune_entry10=35U;tune_chain10=25U;tune_exit10=70U;tune_armed=0U;tune_route_crc=0U;
        tune_report();return;
    }
    if((diag_frame_n==7U || diag_frame_n==8U) && diag_frame[0]=='T'){
        if(sm!=3U || other_busy || diag_export_pending){reject("ARC_TUNE_BUSY");return;}
        uint8_t v[3];
        AD_TuneResult parsed=AD_TuneParse(diag_frame,diag_frame_n,v);
        if(parsed!=AD_TUNE_OK){reject(parsed==AD_TUNE_RANGE?"ARC_TUNE_RANGE":"ARC_TUNE_FORMAT");return;}
        if(diag_level!=3U || fast_pps<4500U){
            reject("ARC_TUNE_NEEDS_LEVEL3_SPEED");return;
        }
        if(!plan_fast()){reject("NO_VERIFIED_ROUTE");return;}
        tune_fast_pps=fast_pps;tune_route_crc=Flash_DataCrc32(fast_route,fast_count);
        tune_entry10=v[0];tune_chain10=v[1];tune_exit10=v[2];tune_applied_ms=millis();tune_armed=1U;
        tune_report();return;
    }
    if(diag_frame_n==1U && diag_frame[0]>='0' && diag_frame[0]<='3'){
        if(diag_export_pending){reject("ARC_EXPORT_PENDING");return;}
        if(tune_armed && diag_frame[0]!='3'){reject("ARC_TUNE_RESTORE_FIRST");return;}
        diag_level=(uint8_t)(diag_frame[0]-'0');
    }else if(diag_frame_n==1U && diag_frame[0]=='C'){
        uint32_t p=irq_lock();diag_capture=0U;diag_export_pending=0U;irq_unlock(p);
        diag_export_started=0U;
    }else if(diag_frame_n==1U && diag_frame[0]=='R' && diag_has_data){
        diag_export_pending=1U;diag_export_started=0U;diag_end_ms=millis();
    }else if(diag_frame_n==9U && diag_frame[0]=='A'){
        uint32_t id=0U;
        for(unsigned i=1;i<9U;i++){
            char c=diag_frame[i];unsigned n=(c>='0'&&c<='9')?(unsigned)(c-'0'):
                (c>='a'&&c<='f')?(unsigned)(c-'a'+10):(c>='A'&&c<='F')?(unsigned)(c-'A'+10):16U;
            if(n>15U){reject("ARC_ACK_FORMAT");return;}id=(id<<4)|n;
        }
        if(!diag_export_started || diag_export.stage || id!=diag_run_id){reject("ARC_ACK_INVALID");return;}
        diag_export_pending=0U;
    }else{reject("ARC_DIAG_FRAME");return;}
    diag_report();
}

static int classify_mid(uint16_t v,uint16_t on,uint16_t off){
    uint16_t mid=(uint16_t)((uint32_t)off+((uint32_t)(on-off)*2U)/5U);
    return v>=mid?1:0;
}
static int sense(const IR_WallSnapshot *s){
    int l=classify_mid(s->ema10_adc[IR_WALL_L0],ir_cal.wall_on_l0,ir_cal.wall_off_l0);
    int r=classify_mid(s->ema10_adc[IR_WALL_R0],ir_cal.wall_on_r0,ir_cal.wall_off_r0);
    uint16_t f_on_l=(fa_ref.l90>=100U && fa_ref.l90<fa_ref.wall_on_l90)?fa_ref.l90:fa_ref.wall_on_l90;
    uint16_t f_on_r=(fa_ref.r90>=100U && fa_ref.r90<fa_ref.wall_on_r90)?fa_ref.r90:fa_ref.wall_on_r90;
    uint16_t f_off_l=(ir_cal.open_l90<f_on_l)?ir_cal.open_l90:((fa_ref.wall_off_l90<f_on_l)?fa_ref.wall_off_l90:0U);
    uint16_t f_off_r=(ir_cal.open_r90<f_on_r)?ir_cal.open_r90:((fa_ref.wall_off_r90<f_on_r)?fa_ref.wall_off_r90:0U);
    uint16_t f_mid_l=(uint16_t)(f_off_l+((uint32_t)(f_on_l-f_off_l))/5U);
    uint16_t f_mid_r=(uint16_t)(f_off_r+((uint32_t)(f_on_r-f_off_r))/5U);
    if(f_mid_l<(uint16_t)(f_off_l+120U))f_mid_l=(uint16_t)(f_off_l+120U);
    if(f_mid_r<(uint16_t)(f_off_r+120U))f_mid_r=(uint16_t)(f_off_r+120U);
    int f1=s->ema10_adc[IR_WALL_L90]>=f_mid_l?1:0;
    int f2=s->ema10_adc[IR_WALL_R90]>=f_mid_r?1:0;
    if(f1!=f2)return -1;
    return l|(r<<1)|(f1<<2);
}
static uint8_t put_wall_at(uint8_t cx,uint8_t cy,uint8_t heading,uint8_t wall){
    uint8_t b=(uint8_t)(1U<<heading);
    if(grid.known[cy][cx]&b)return 1U;
    return Maze_SetEdge(&grid,cx,cy,heading,wall);
}
static uint8_t update_and_flood(uint8_t cx,uint8_t cy,uint8_t mask){
    if(!put_wall_at(cx,cy,(uint8_t)((dir+3U)&3U),mask&1U) ||
       !put_wall_at(cx,cy,(uint8_t)((dir+1U)&3U),(mask>>1)&1U) ||
       !put_wall_at(cx,cy,dir,(mask>>2)&1U)){fail("MAP_CONFLICT");return 0U;}
    grid.visited[cy][cx]=1U;
    BT_Printf("CELL:%u,%u,%X,%u\r\n",cx,cy,grid.walls[cy][cx],dir);
    finish_after_turn=0U;
    if(!seen_goal && Maze_InGoal(&grid,cx,cy)){
        seen_goal=1U;
        endpoint_align_req=1U;
        BT_Printf("MAZE,GOAL_REACHED,x=%u,y=%u,steps=%u,action=%s\r\n",cx,cy,steps,
            grid.end_mode==2U?"EXPLORE_RETURN":(grid.end_mode?"RETURN_START":"SAVE_STOP"));
        if(grid.end_mode)returning=1U;
        else {next_dir=dir;finish_after_turn=1U;}
    }
    if(returning){
        if(grid.end_mode==2U && !full_map_done){
            if((steps+48U)<MAX_STEPS && Maze_FloodFillFrontier(&grid,MAZE_FLOOD_OPTIMISTIC) &&
               grid.flood[cy][cx]!=MAZE_INF && grid.flood[cy][cx]>0U){
                next_dir=Maze_NextExploreDir(&grid,cx,cy,dir,1U);
                if(next_dir<=3U)return 1U;
            }
            full_map_done=1U;
        }else if(grid.end_mode!=2U)full_map_done=1U;
        if(cx==0U && cy==0U){next_dir=0U;finish_after_turn=1U;endpoint_align_req=1U;}
    }
    if(!finish_after_turn){
        if(steps>=MAX_STEPS || !Maze_FloodFill(&grid,MAZE_FLOOD_OPTIMISTIC,returning)){fail("MAX_STEPS_OR_FLOOD");return 0U;}
        next_dir=Maze_NextExploreDir(&grid,cx,cy,dir,returning);
        if(next_dir>3U){fail("NO_VERIFIED_NEXT");return 0U;}
    }
    return 1U;
}
static void arm_arc(void){
    const char *reason="OK";
    uint8_t heading=dir,armed=0U;
    int32_t off=0L;
    if(steps+2U>MAX_STEPS || !Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED)){reason="CANNOT_MOVE";goto done_arm;}
    uint8_t cx=(uint8_t)(px+dx[dir]),cy=(uint8_t)(py+dy[dir]);
    /* An arc skips the stationary observation at this center. */
    if(grid.known[cy][cx]!=15U || (!seen_goal && Maze_InGoal(&grid,cx,cy)) ||
       (returning && (grid.end_mode!=2U || full_map_done) && cx==0U && cy==0U)){reason="UNKNOWN_OR_GOAL";goto done_arm;}
    uint16_t fast_leg_limit=(!seen_goal && grid.end_mode)?fast_goal_steps:fast_count;
    if(is_fast_mode()){
        if(steps+1U>=fast_leg_limit || fast_route[steps]!=dir){reason="ROUTE_MISMATCH";goto done_arm;}
        heading=fast_route[steps+1U];
        if(!Maze_CanMove(&grid,cx,cy,heading,MAZE_FLOOD_VERIFIED)){reason="ROUTE_BLOCKED";goto done_arm;}
    }else heading=Maze_NextExploreDir(&grid,cx,cy,dir,returning);
    if(heading>3U){reason="NO_NEXT_DIR";goto done_arm;}
    if(mode==5U && smooth_entry_step[steps+1U]){
        arc_blind_chain=0U;fast_end_turn=0U;reason="SMOOTH_ENTRY";goto done_arm;
    }
    uint8_t diff=(uint8_t)((heading+4U-dir)&3U);
    if(diff!=1U && diff!=3U){arc_blind_chain=0U;reason="NO_TURN";goto done_arm;}
    if(arc_blind_chain>=5U &&
       (grid.walls[cy][cx]&((1U<<dir)|(1U<<((dir+3U)&3U))|(1U<<((dir+1U)&3U))))!=0U){
        arc_blind_chain=0U;reason="CHAIN_ALIGN";if(diag_capture)diag_chain_align_pending=1U;goto done_arm;
    }
    TurnArc_Config cfg;
    TurnArc_GetPreset(is_fast_mode()?FAST_TURN_PRESET:TURN_ARC_SS90E,diff==3U?1:-1,&cfg);
    float mode_mm_s=(float)(is_fast_mode()?fast_pps:explore_pps)/TURN_ARC_COUNTS_PER_MM;
    if(mode_mm_s<cfg.speed_mm_s){reason="SPEED_LOW";goto done_arm;}
    if(mode_mm_s>=MAZE_ARC_SPEED_MM_S){
        cfg.speed_mm_s=MAZE_ARC_SPEED_MM_S;
        cfg.max_w_dps=MAZE_ARC_MAX_W_DPS;
        cfg.alpha_dps2=MAZE_ARC_ALPHA_DPS2;
        cfg.entry_mm=(straight_offset_counts>0L && !seg_cells_done)?2.5f:MAZE_ARC_ENTRY_MM;
        cfg.exit_mm=MAZE_ARC_EXIT_MM;
        if(mode==3U && tune_nondefault()){
            cfg.entry_mm=(straight_offset_counts>0L && !seg_cells_done)?0.1f*tune_chain10:0.1f*tune_entry10;
            cfg.exit_mm=0.1f*tune_exit10;
        }
        cfg.angle_kp=MAZE_ARC_ANGLE_KP;
        cfg.gyro_rate_kp=MAZE_ARC_GYRO_RATE_KP;
        cfg.heading_kp=9.0f;
    }else{
        float ratio=mode_mm_s/cfg.speed_mm_s;
        float max_w=fminf(600.0f,cfg.max_w_dps*ratio);
        float w_pps_per_dps=0.5f*TURN_ARC_WHEEL_BASE_MM*0.01745329252f*TURN_ARC_COUNTS_PER_MM;
        float wheel_cap_w=(MAZE_ARC_WHEEL_SAFE_PPS-mode_mm_s*TURN_ARC_COUNTS_PER_MM-80.0f)/w_pps_per_dps;
        if(max_w>wheel_cap_w)max_w=wheel_cap_w;
        cfg.speed_mm_s=mode_mm_s;
        cfg.max_w_dps=fmaxf(120.0f,max_w);
        cfg.alpha_dps2=fminf(5500.0f,cfg.alpha_dps2*ratio*ratio);
        cfg.angle_kp=MAZE_ARC_ANGLE_KP;
        cfg.heading_kp=9.0f;
    }
    TAA_Config approach={cfg.dir,TAA_FEATURE_EITHER,0.0f,0.0f};

    uint32_t p=irq_lock();
    off=straight_position()-seg_last_center_counts;
    if(phase==STRAIGHT && !seg_decided && seg_cells_done==seg_reported_cells){
        if(is_fast_mode() && seg_reported_cells+1U>=fast_leg_cells)fast_arc_checked=1U;
        if(off<=ONEBOX_TARGET_L/2L && TAA_Start(&arc_approach,&approach)){
            if(steps==0U && !returning)arc_approach.lc_cfg.w_gate_mm=60.0f;
            arc_cfg=cfg;arc_cfg_chain=(uint8_t)(straight_offset_counts>0L && !seg_cells_done);
            arc_dir=heading;
            arc_origin_counts=seg_last_center_counts;
            arc_scan=0U;
            arc_defer_logged=0U;
            arc_entry_lat_mm=0.0f;diag_lat_valid=0U;diag_lat=0.0f;
            arc_armed=1U;
            armed=1U;
        }else{
            reason=(off>ONEBOX_TARGET_L/2L)?"OFF_GT_HALF":"ARM_GUARD";
        }
    }else{
        reason="ARM_GUARD";
    }
    irq_unlock(p);
done_arm:{
    char line[160];
    int n=snprintf(line,sizeof line,"MAZE,ARC_ARM,ms=%lu,x=%u,y=%u,dir=%u,cells=%u,off=%ld,armed=%u,reason=%s,tdir=%u\r\n",
                   (unsigned long)(millis()-started),px,py,dir,fast_leg_cells,(long)off,armed,reason,heading);
    ev_send(line,n);
}
}
static uint8_t prepare_straight(void){
    if(is_fast_mode()){
        uint8_t x=px,y=py,cells=0U;
        uint16_t leg_limit=(!seen_goal && grid.end_mode)?fast_goal_steps:fast_count;
        for(uint16_t i=steps;i<leg_limit && fast_route[i]==dir;i++){
            if(mode==5U && i>steps && smooth_entry_step[i])break;
            if(!Maze_CanMove(&grid,x,y,dir,MAZE_FLOOD_VERIFIED)){
                fail("FAST_ROUTE_MISMATCH");return 0U;
            }
            x=(uint8_t)(x+dx[dir]);y=(uint8_t)(y+dy[dir]);cells++;
        }
        if(!cells){fail("FAST_ROUTE_MISMATCH");return 0U;}
        uint8_t next_h=(steps+cells<leg_limit)?fast_route[steps+cells]:dir;
        uint8_t diff=(uint8_t)((next_h+4U-dir)&3U);
        float fast_mm_s=(float)fast_pps/TURN_ARC_COUNTS_PER_MM;
        uint8_t will_turn=(uint8_t)(steps+cells+1U<=MAX_STEPS && steps+cells<leg_limit &&
                                    (diff==1U || diff==3U) && grid.known[y][x]==15U &&
                                    !(!seen_goal && Maze_InGoal(&grid,x,y)) &&
                                    !(returning && x==0U && y==0U) &&
                                    fast_mm_s>=230.0f);
        uint32_t p=irq_lock();
        if(phase==STRAIGHT){
            fast_leg_cells=cells;
            fast_end_front=(grid.known[y][x]&grid.walls[y][x]&(1U<<dir))!=0U;
            fast_end_turn=will_turn;
            fast_arc_checked=0U;
            seg_continue=cells>1U;
            target_counts=(int32_t)cells*ONEBOX_TARGET_L;
        }
        irq_unlock(p);
    }
    arm_arc();
    if(is_fast_mode() && fast_leg_cells==1U && !arc_armed)fast_end_turn=0U;
    return 1U;
}
static uint8_t report_arc(void){
    uint32_t p=irq_lock();
    uint8_t started_now=arc_started_pending;
    uint8_t finished=arc_pose_pending;
    arc_started_pending=arc_pose_pending=0U;
    irq_unlock(p);
    if(started_now){
        BT_Printf("MAZE,SEG,kind=ARC,preset=%s,x=%u,y=%u,dir=%u,target=%u,edge=%u,start10=%ld\r\n",
            TurnArc_KindName(arc_cfg.kind),px,py,dir,arc_dir,(unsigned)arc_approach.event,(long)lroundf(arc_start_mm*10.0f));
    }
    if(!finished)return 1U;
    if(!Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED)){fail("POSE_INVALID");return 0U;}
    px=(uint8_t)(px+dx[dir]);py=(uint8_t)(py+dy[dir]);dir=arc_dir;steps++;
    const char *preset=TurnArc_KindName(arc_cfg.kind);
    if(is_fast_mode()){
        if(!prepare_straight())return 0U;
        BT_Printf("MAZE,POSE,x=%u,y=%u,dir=%u\r\n",px,py,dir);
    }else{
        grid.visited[py][px]=1U;
        if(returning)arm_arc();
        BT_Printf("CELL:%u,%u,%X,%u\r\n",px,py,grid.walls[py][px],dir);
    }
    BT_Printf("MAZE,SEG_DONE,kind=ARC,preset=%s,steps=%u,x=%u,y=%u,dir=%u,fwd10=%ld,out10=%ld\r\n",
        preset,steps,px,py,dir,(long)lroundf(arc_forward_mm*10.0f),(long)lroundf(arc_outgoing_mm*10.0f));
    return 1U;
}
static uint8_t pick_side_align_wall(void){
    uint8_t left_d=(uint8_t)((dir+3U)&3U),right_d=(uint8_t)((dir+1U)&3U);
    uint8_t has_l=(uint8_t)((grid.known[py][px]&grid.walls[py][px]&(1U<<left_d))!=0U);
    uint8_t has_r=(uint8_t)((grid.known[py][px]&grid.walls[py][px]&(1U<<right_d))!=0U);
    if(next_dir==left_d && has_l)return left_d;
    if(next_dir==right_d && has_r)return right_d;
    if(has_l)return left_d;
    if(has_r)return right_d;
    return 0xFFU;
}
static void dispatch_cell_action(uint8_t from_phase,uint8_t mask,uint32_t now){
    arc_blind_chain=0U;
    if(endpoint_align_req || (mode==2U && next_dir==((dir+2U)&3U))){
        endpoint_align_req=0U;
        if((mask&4U) || next_dir!=dir){
            uint8_t sw=pick_side_align_wall();
            if(sw!=0xFFU){
                side_align_final=next_dir;
                side_align_dir=sw;
                next_dir=sw;
            }
        }
    }
    if((mask&4U) && (finish_after_turn || next_dir!=dir)){
        if(begin_motion(from_phase,ALIGN,dir,now))BT_Printf("MAZE,SEG,kind=ALIGN,x=%u,y=%u,dir=%u\r\n",px,py,dir);
    }else if(next_dir!=dir){
        if(begin_motion(from_phase,PIVOT,next_dir,now))BT_Printf("MAZE,SEG,kind=PIVOT,x=%u,y=%u,dir=%u,target=%u\r\n",px,py,dir,next_dir);
    }else if(finish_after_turn)set_wait(from_phase,COMPLETE,now);
    else set_wait(from_phase,PREMOVE,now);
}
static void plan_cell(uint32_t now){
    if(phase!=OBSERVE)return;
    if(is_fast_mode()){
        if(!seen_goal && grid.end_mode && steps==fast_goal_steps && Maze_InGoal(&grid,px,py)){
            seen_goal=1U;returning=1U;endpoint_align_req=1U;
            BT_Printf("MAZE,GOAL_REACHED,x=%u,y=%u,steps=%u,action=RETURN_START\r\n",px,py,steps);
        }
        finish_after_turn=(steps==fast_count) && (grid.end_mode?(returning && px==0U && py==0U):Maze_InGoal(&grid,px,py));
        if(!finish_after_turn && (steps>=fast_count ||
           !Maze_CanMove(&grid,px,py,fast_route[steps],MAZE_FLOOD_VERIFIED))){
            fail("FAST_ROUTE_MISMATCH");return;
        }
        next_dir=finish_after_turn?(grid.end_mode?0U:dir):fast_route[steps];
        if(finish_after_turn){
            endpoint_align_req=1U;
            if(!grid.end_mode)BT_Printf("MAZE,GOAL_REACHED,x=%u,y=%u,steps=%u,action=STOP\r\n",px,py,steps);
        }
    }else if(!update_and_flood(px,py,obs_mask))return;
    dispatch_cell_action(OBSERVE,obs_mask,now);
}
static uint8_t try_smooth_path(void){
    if(mode!=5U || !smooth_entry_step[steps])return 0U;
    float a,g;
    if(!fresh_imu(run_mpu,&a,&g) || !stopped())return 0U;
    uint8_t slot=smooth_entry_step[steps];
    if(slot>=1U && slot<=MAX_CACHED_PATHS){
        path=smooth_cache[slot-1U];
    }else{
        uint8_t route[MAZE_PATH_MAX_CELLS],length=0U,x=px,y=py,heading=dir;
        uint16_t leg_limit=(is_fast_mode() && !seen_goal && grid.end_mode)?fast_goal_steps:fast_count;
        while(length<MAZE_PATH_MAX_CELLS && steps+length<MAX_STEPS){
            if(is_fast_mode() && steps+length>=leg_limit)break;
            uint8_t d=is_fast_mode()?fast_route[steps+length]:heading;
            if(!Maze_CanMove(&grid,x,y,d,MAZE_FLOOD_VERIFIED))break;
            route[length++]=d;
            x=(uint8_t)(x+dx[d]);y=(uint8_t)(y+dy[d]);
            if((!seen_goal && Maze_InGoal(&grid,x,y)) || (returning && (is_fast_mode() || grid.end_mode!=2U || full_map_done) && !x && !y))break;
            if(mode==2U){
                /* Preserve the next exploration observation. */
                if(grid.known[y][x]!=15U)break;
                heading=Maze_NextExploreDir(&grid,x,y,d,returning);
            }
        }
        if(!MazePath_Plan(&grid,px,py,dir,route,length,dw_cfg.speed_pps*MOTION_MM_PER_COUNT,&path))return 0U;
    }
    if(fabsf(g)>3.0f){
        if(millis()-phase_ms<250U)return 1U;
        fail("PATH_START_POSE");return 1U;
    }
    float yaw_err=fabsf(DriveHeading_WrapDeg(grid_yaw(dir)-a));
    if(yaw_err>5.0f){
        if(yaw_err<=25.0f && begin_motion(PREMOVE,PIVOT,dir,millis())){
            next_dir=dir;
            BT_Printf("MAZE,SEG,kind=PIVOT,x=%u,y=%u,dir=%u,target=%u\r\n",px,py,dir,dir);
            return 1U;
        }
        fail("PATH_START_POSE");return 1U;
    }
    path_leg=path_reported=0U;
    path_x=px*ONEBOX_CELL_MM;path_y=py*ONEBOX_CELL_MM;
    path_prev_heading=DriveHeading_WrapDeg(north_yaw-a);
    if(!MazePath_ClearPose(&grid,path_x,path_y,path_prev_heading,2.0f)){
        fail("PATH_START_CLEARANCE");return 1U;
    }
    path_prev_sum=0;path_distance=path_ref_speed=0.0f;path_last_ir_bias=path_last_correction=0.0f;
    path_front_near=0U;path_scan=0U;
    if(begin_motion(PREMOVE,SMOOTH_PATH,dir,millis())){
        BT_Printf("MAZE,PATH,legs=%u,cells=%u,x=%u,y=%u,dir=%u\r\n",
                  path.count,path.cells,path.x,path.y,path.dir);
    }
    return 1U;
}
static void report_path(void){
    uint8_t leg=path_leg;
    while(path_reported<leg){
        const MazePathLeg *completed=&path.legs[path_reported++];
        if(completed->kind!=MAZE_PATH_STRAIGHT)
            BT_Printf("MAZE,SEG_DONE,kind=ARC,preset=%s,heading45=%u,turn=%d\r\n",
                      TurnArc_KindName(completed->kind),completed->heading,completed->turn);
        const MazePathLeg *next=&path.legs[path_reported];
        if(next->kind!=MAZE_PATH_STRAIGHT)
            BT_Printf("MAZE,SEG,kind=ARC,preset=%s,heading45=%u,turn=%d,speed10=%ld\r\n",
                      TurnArc_KindName(next->kind),next->heading,next->turn,(long)lroundf(next->speed_mm_s*10.0f));
    }
}
static void finish_path(uint32_t now){
    if(!stopped()){if(now-phase_ms>1000U)fail("NOT_SETTLED");return;}
    float a,g,ex=path_x-path.x*ONEBOX_CELL_MM,ey=path_y-path.y*ONEBOX_CELL_MM;
    if(!fresh_imu(run_mpu,&a,&g) || fabsf(DriveHeading_WrapDeg(grid_yaw(path.dir)-a))>5.0f ||
       ex*ex+ey*ey>225.0f){fail("PATH_END_POSE");return;}
    uint32_t p=irq_lock();
    if(phase!=PATH_ARRIVED){irq_unlock(p);return;}
    px=path.x;py=path.y;dir=path.dir;steps+=path.cells;
    phase_ms=now;obs_n=0U;last_scan=0U;phase=OBSERVE;
    irq_unlock(p);
    BT_Printf("MAZE,PATH_DONE,x=%u,y=%u,dir=%u,steps=%u\r\n",px,py,dir,steps);
    BT_Printf("MAZE,POSE,x=%u,y=%u,dir=%u\r\n",px,py,dir);
}
#ifdef DIAG_FUSION_SHADOW
/* Foreground only, no changes to path odometry, safety checks or motor refs.
 * Shadow output is experimental; not map-anchored or a control input. */
static DiagFusion shadow;
static uint8_t shadow_active,shadow_leg,shadow_disabled;
static uint32_t shadow_start,shadow_ms,shadow_scan,shadow_log,shadow_max_us,shadow_drops,shadow_job_us;
static float shadow_measure_s;
static uint32_t shadow_profile_log,shadow_cpu_us,shadow_job_max_us,shadow_jobs,shadow_valid_jobs,shadow_ready_jobs,shadow_stage_us[6],shadow_irq_max;
static uint8_t shadow_peak_stage;
static void shadow_service(uint32_t now){
    now=millis();
    uint32_t p=irq_lock();
    uint8_t active=(mode==5U && phase==SMOOTH_PATH && path_leg<path.count &&
        path.legs[path_leg].kind==MAZE_PATH_STRAIGHT && (path.legs[path_leg].heading&1U));
    uint8_t leg=path_leg;
    float s=path_distance;
    float h=active?DriveHeading_WrapDeg(yaw-(north_yaw-path.legs[leg].heading*45.0f)):0.0f;
    uint32_t start=started;
    irq_unlock(p);
    if(!active){shadow_active=0;return;}
    /* MPU is serviced in the main loop. Never start optional work on an
       aging snapshot; the motor controller's original stale guard is unchanged. */
    MPU6050_Snapshot_t snap;
    if(!run_mpu || !MPU6050_GetSnapshot(run_mpu,&snap) || !snap.valid ||
       (uint32_t)(micros()-snap.completed_us)>1500U)return;
    if(!shadow_active || leg!=shadow_leg || start!=shadow_start){
        DiagFusion_Reset(&shadow,0.0f);
        shadow_active=1;shadow_leg=leg;shadow_start=start;shadow_disabled=0;
        shadow_ms=now;shadow_scan=0;shadow_log=now-50U;shadow_max_us=0;shadow_drops=0;
        shadow_measure_s=s-2.0f;
        shadow_profile_log=now;shadow_cpu_us=shadow_job_max_us=shadow_jobs=shadow_valid_jobs=shadow_ready_jobs=shadow_irq_max=0;shadow_peak_stage=0;
        memset(shadow_stage_us,0,sizeof shadow_stage_us);
        DiagFusion_Predict(&shadow,s,h,0);
    }
    if(!shadow_disabled && now-shadow_ms>=2U){
        uint32_t dt=now-shadow_ms;shadow_ms=now;
        DiagFusion_Predict(&shadow,s,h,dt*0.001f);
    }
    if(!shadow_disabled && shadow.job_stage &&
       ((uint32_t)(micros()-shadow_job_us)>12000U || s-shadow_measure_s>8.0f)){
        shadow_disabled=3;shadow.out.ir_valid=0;shadow.out.gain=0;
        shadow_log=now-50U;
    }
    if(now-shadow_log>=50U){
        shadow_log=now;
        const DiagFusionOutput *o=&shadow.out;
        char line[256];
        int n=snprintf(line,sizeof line,
            "MAZE,DIAG_SHADOW,ms=%lu,leg=%u,s100=%ld,phi100=%ld,ir100=%ld,ey100=%ld,p100=%ld,k1000=%ld,ready=%u,valid=%u,init=%u,age100=%ld,max_us=%lu,disabled=%u,drops=%lu\r\n",
            (unsigned long)(now-start),leg,(long)lroundf(s*100),(long)lroundf(o->phase_mm*100),
            (long)lroundf(o->ir_mm*100),(long)lroundf(o->estimate_mm*100),
            (long)lroundf(o->variance_mm2*100),(long)lroundf(o->gain*1000),
            (unsigned)(o->phase_ready&&!shadow_disabled),(unsigned)(o->ir_valid&&!shadow_disabled),
            (unsigned)o->initialized,(long)lroundf(o->age_mm*100),
            (unsigned long)shadow_max_us,(unsigned)shadow_disabled,(unsigned long)shadow_drops);
        if(n<=0 || n>=(int)sizeof line || !BT_TrySendData((const uint8_t*)line,(uint16_t)n))shadow_drops++;
        return; /* Never format telemetry and search in the same pass. */
    }
    if((!shadow_disabled && now-shadow_profile_log>=250U) || (shadow_disabled && shadow_profile_log!=0U)){
        shadow_profile_log=shadow_disabled?0U:now;
        char profile[320];
#if defined(__ARM_FP) && (__ARM_FP & 4)
        const unsigned fp=1;
#else
        const unsigned fp=0;
#endif
        int n=snprintf(profile,sizeof profile,"MAZE,DIAG_PROFILE,ms=%lu,leg=%u,s100=%ld,cpu_us=%lu,irq_us=%lu,wall_us=%lu,stage=%u,p1=%lu,p2=%lu,p3=%lu,p4=%lu,p5=%lu,job_us=%lu,jobs=%lu,ready_jobs=%lu,valid_jobs=%lu,fp=%u,cpacr=%lu\r\n",
            (unsigned long)(now-start),leg,(long)lroundf(s*100),(unsigned long)shadow_cpu_us,(unsigned long)shadow_irq_max,(unsigned long)shadow_max_us,shadow_peak_stage,
            (unsigned long)shadow_stage_us[1],(unsigned long)shadow_stage_us[2],(unsigned long)shadow_stage_us[3],(unsigned long)shadow_stage_us[4],(unsigned long)shadow_stage_us[5],
            (unsigned long)shadow_job_max_us,(unsigned long)shadow_jobs,(unsigned long)shadow_ready_jobs,(unsigned long)shadow_valid_jobs,fp,(unsigned long)((SCB->CPACR>>20)&15U));
        if(n<=0 || n>=(int)sizeof profile || !BT_TrySendData((const uint8_t*)profile,(uint16_t)n))shadow_drops++;
        return;
    }
    if(shadow_disabled)return;
    if(shadow.job_stage){
        uint8_t stage=shadow.job_stage;
        uint32_t guard=irq_lock();
        uint32_t irq0=Control_ShadowIrqUs(),t=micros();
        irq_unlock(guard);
        uint8_t finished=DiagFusion_Work(&shadow,&DiagLut_Fomex);
        guard=irq_lock();
        uint32_t us=micros()-t,irq=Control_ShadowIrqUs()-irq0;
        irq_unlock(guard);
        uint32_t cpu=us>irq?us-irq:0U;
        if(us>shadow_max_us){shadow_max_us=us;shadow_peak_stage=stage;}
        if(cpu>shadow_cpu_us)shadow_cpu_us=cpu;
        if(irq>shadow_irq_max)shadow_irq_max=irq;
        if(stage<=5U && cpu>shadow_stage_us[stage])shadow_stage_us[stage]=cpu;
        if(finished){uint32_t job=micros()-shadow_job_us;if(job>shadow_job_max_us)shadow_job_max_us=job;shadow_jobs++;shadow_ready_jobs+=shadow.out.phase_ready;shadow_valid_jobs+=shadow.out.ir_valid;}
        /* Keep the 500us non-TIM11 budget. Also bound wall time and MPU age. */
        uint8_t budget_fault=(cpu>500U || us>1000U)?1U:
            ((uint32_t)(micros()-snap.completed_us)>2500U?4U:0U);
        if(budget_fault){
            shadow_disabled=budget_fault;shadow.out.ir_valid=0;shadow.out.gain=0;
            shadow_log=now-50U;
        }
        return; /* Yield to MPU6050_Update before the next search slice. */
    }
    IR_WallSnapshot v;
    if(s-shadow_measure_s>=2.0f && Control_GetWallIRSnapshot(&v)==IR_WALL_VALID &&
       v.scan_count!=shadow_scan){
        if(s-shadow_measure_s>8.0f){
            shadow_disabled=2;shadow_log=now-50U;return;
        }
        uint16_t a[4]={v.ema10_adc[IR_WALL_L0],v.ema10_adc[IR_WALL_R0],
                       v.ema10_adc[IR_WALL_L45],v.ema10_adc[IR_WALL_R45]};
        /* Align the prediction with the captured IR position. */
        DiagFusion_Predict(&shadow,s,h,(now-shadow_ms)*0.001f);
        shadow_ms=now;
        shadow_measure_s=s;shadow_scan=v.scan_count;
        shadow_job_us=micros();
        (void)DiagFusion_Begin(&shadow,s,a);
    }
}
#endif

static void telemetry(uint32_t now){
    if(now-last_log<50U)return;
    last_log=now;
    IR_WallSnapshot v;float a=0,g=0;int16_t pl=0,pr=0;
    (void)Control_GetWallIRSnapshot(&v);
    (void)DriveBase_ReadIMU(run_mpu,&a,&g);
    Motor_GetAppliedPairPermille(&pl,&pr);
    uint32_t p=irq_lock();int32_t l=dl,r=dr,t=target_counts;uint8_t st=phase;
    uint8_t pending=lc_pending;LC_StepResult ev=lc_event;int32_t cum=lc_cum100;lc_pending=0U;
    int32_t enc_l=(int32_t)((uint32_t)Encoder_GetLeftCount()-(uint32_t)run_origin_l);
    int32_t enc_r=(int32_t)((uint32_t)Encoder_GetRightCount()-(uint32_t)run_origin_r);
    uint8_t in_path_arc=(uint8_t)(st==SMOOTH_PATH && path_leg<path.count && path.legs[path_leg].kind!=MAZE_PATH_STRAIGHT);
    uint8_t arc_phase=st==ARC?arc.phase:in_path_arc?path_arc.phase:0U;
    uint32_t active_arc=(st==ARC || in_path_arc)?diag_arc_id:0U;
    uint8_t steer_mode=(st==STRAIGHT && prev_steer_state!=0xFFU)?((prev_steer_state&4U)?2U:1U):0U;
    irq_unlock(p);
    unsigned wall_mask=(v.ema10_adc[IR_WALL_L0]>=ir_cal.wall_on_l0?1U:0U) | (v.ema10_adc[IR_WALL_R0]>=ir_cal.wall_on_r0?2U:0U) | ((v.ema10_adc[IR_WALL_L90]>=fa_ref.wall_on_l90 && v.ema10_adc[IR_WALL_R90]>=fa_ref.wall_on_r90)?4U:0U);
    char line[448];
    int n=snprintf(line,sizeof line,"MAZE_CSV,ms=%lu,mode=%u,st=%u,x=%u,y=%u,dir=%u,l0=%u,r0=%u,l90=%u,r90=%u,wl=%u,wr=%u,wf=%u,dl=%ld,dr=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,yaw_cd=%ld,gz_cd=%ld,target=%ld,l45=%u,r45=%u,enc_l=%ld,enc_r=%ld,arc_id=%lu,arc_phase=%u,wall_mask=%u,steer_mode=%u\r\n",
        (unsigned long)(now-started),mode,st,px,py,dir,v.ema10_adc[IR_WALL_L0],v.ema10_adc[IR_WALL_R0],v.ema10_adc[IR_WALL_L90],v.ema10_adc[IR_WALL_R90],
        v.ema10_adc[IR_WALL_L0]>=ir_cal.wall_on_l0,v.ema10_adc[IR_WALL_R0]>=ir_cal.wall_on_r0,v.ema10_adc[IR_WALL_L90]>=fa_ref.wall_on_l90 && v.ema10_adc[IR_WALL_R90]>=fa_ref.wall_on_r90,
        (long)l,(long)r,(long)Encoder_GetLeftSpeedPPS(),(long)Encoder_GetRightSpeedPPS(),pl,pr,(long)lroundf(a*100.0f),(long)lroundf(g*100.0f),(long)t,
        v.ema10_adc[IR_WALL_L45],v.ema10_adc[IR_WALL_R45],(long)enc_l,(long)enc_r,(unsigned long)active_arc,arc_phase,wall_mask,steer_mode);
    if(n<=0 || n>=(int)sizeof line || !BT_TrySendData((const uint8_t*)line,(uint16_t)n))log_drops++;
    if(pending)BT_Printf("MAZE,LC,step=%u,edge=%u,side=%u,cell=%ld,dx100=%ld,cum100=%ld\r\n",steps,(unsigned)ev.edge_kind,(unsigned)ev.side_used,(long)ev.cell_index,(long)lroundf(ev.dx_err_mm*100.0f),(long)cum);
}
static void countdown(uint32_t now){
    if((int32_t)(now-phase_ms)<0L)return;
    uint32_t elapsed=now-phase_ms;IR_WallSnapshot s;float a,g;
    Board_StatusLed((uint8_t)((elapsed/(elapsed<2000U?100U:50U))&1U));
    if(elapsed<3000U){
        uint8_t seconds=(uint8_t)(3U-elapsed/1000U);
        if(seconds!=last_countdown){last_countdown=seconds;BT_Printf("MAZE,COUNTDOWN,seconds=%u\r\n",seconds);}
    }
    if(elapsed<2000U)return;
    if(!fresh_imu(run_mpu,&a,&g) || fabsf(g)>3.0f || !stopped() || Control_GetWallIRSnapshot(&s)!=IR_WALL_VALID){fail("COUNTDOWN_NOT_STILL");return;}
    if(now-center_ms>=20U && s.scan_count!=center_scan){
        center_ms=now;center_scan=s.scan_count;
        uint16_t l=s.ema10_adc[IR_WALL_L0],r=s.ema10_adc[IR_WALL_R0];
        if(l>=ir_cal.wall_on_l0 && r>=ir_cal.wall_on_r0 && l<4095U && r<4095U){
            center_n++;center_sum_l+=l;center_sum_r+=r;
            if(l<center_min_l)center_min_l=l;
            if(l>center_max_l)center_max_l=l;
            if(r<center_min_r)center_min_r=r;
            if(r>center_max_r)center_max_r=r;
        }
    }
    if(elapsed<3000U)return;
    if((!saved_l || !saved_r) && center_n>=35U && center_max_l-center_min_l<=80U && center_max_r-center_min_r<=80U){
        center_l=(uint16_t)(center_sum_l/center_n);center_r=(uint16_t)(center_sum_r/center_n);
    }
    if(!center_l || !center_r){fail("NEED_CENTERED_START");return;}
    north_yaw=a;Board_StatusLed(1U);started=now;last_log=now;
    diag_origin_us=micros();diag_capture=(uint8_t)(diag_level>=2U);
    diag_perf_n=diag_perf_prev=diag_perf_sum=diag_perf_max=diag_perf_gaps=diag_perf_late=0U;
    BT_GetProfile(&diag_bt_start);BT_ResetTxQueuePeak();diag_perf_on=1U;
    BT_Printf("MAZE,START,mode=%u,size=%u,end_mode=%u,speed_pps=%u,pwm_max=%u,pwm_reserve=%u,pivot_pwm_max=%u,gx1=%u,gy1=%u,gx2=%u,gy2=%u,lr=%u,rr=%u,fast_pps=%u,arc_safe_pps=%u,arc_speed10=%u\r\n",
       mode,grid.size,grid.end_mode,dw_cfg.speed_pps,(unsigned)wheel_cfg.max_pwm,(unsigned)SLOW_STEER_RESERVE_PWM,(unsigned)SLOW_PIVOT_PWM,grid.gx1,grid.gy1,grid.gx2,grid.gy2,center_l,center_r,fast_pps,(unsigned)MAZE_ARC_WHEEL_SAFE_PPS,(unsigned)lroundf(MAZE_ARC_SPEED_MM_S*10.0f));
    BT_Printf("MAZE,ARC_DIAG_RUN,run=%lu,level=%u,north_yaw_cd=%ld\r\n",(unsigned long)diag_run_id,diag_level,(long)lroundf(north_yaw*100.0f));
    if(mode==3U)BT_Printf("MAZE,ARC_TUNE_RUN,entry10=%u,chain10=%u,exit10=%u,grid=3,armed=%u,profile=%u,route_crc=%lu,route_n=%u,goal_steps=%u\r\n",tune_entry10,tune_chain10,tune_exit10,tune_armed,fast_pps>=4500U?1U:0U,(unsigned long)Flash_DataCrc32(fast_route,fast_count),fast_count,fast_goal_steps);
    if(is_fast_mode())BT_Printf("MAZE,PLAN,cells=%u,fast_pps=%u\r\n",fast_count,fast_pps);
    set_wait(COUNTDOWN,OBSERVE,now);
}
static void hand_service(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    IR_WallSnapshot s;
    if(frame_active || !arm_cal_ok || Control_GetWallIRSnapshot(&s)!=IR_WALL_VALID || other_busy || Board_ButtonPressed()){
        hand_state=hand_timing=0U;return;
    }
    uint8_t condition=hand_state?
        (s.ema10_adc[IR_WALL_L90]<=fa_ref.wall_off_l90 && s.ema10_adc[IR_WALL_R90]<=fa_ref.wall_off_r90):
        (s.ema10_adc[IR_WALL_L90]>(uint32_t)fa_ref.l90*14U/10U || s.ema10_adc[IR_WALL_R90]>(uint32_t)fa_ref.r90*14U/10U);
    if(!condition){hand_timing=0U;return;}
    if(!hand_timing){hand_timing=1U;hand_ms=now;return;}
    if(now-hand_ms<150U)return;
    hand_timing=0U;
    if(!hand_state){hand_state=1U;return;}
    hand_state=0U;start_with_trigger(m,mpu,resources,now,other_busy,"HAND");
}
static void drain_events(void){
    static const char *const arc_reasons[]={
        "OK","LIMIT_MM","DECIDED","TAA_WAIT","SPEED_LOW","SPEED_HIGH","GZ_HIGH","YAW_ERR","FRONT_WALL","TAA_CELL_NZ","DEFER_SPEED_HIGH"
    };
    while(evq_tail!=evq_head){
        MazeDiagEvent e;
        uint32_t p=irq_lock();
        if(evq_tail==evq_head){irq_unlock(p);break;}
        e=evq[evq_tail];
        evq_tail=(uint8_t)((evq_tail+1U)&(MAZE_EVQ_CAP-1U));
        irq_unlock(p);
        char line[192];int n=0;
        if(e.type==EV_ARC_DEC){
            const char *rs=e.b<(sizeof arc_reasons/sizeof arc_reasons[0])?arc_reasons[e.b]:"ERR";
            n=snprintf(line,sizeof line,
                "MAZE,ARC_DECISION,ms=%lu,x=%u,y=%u,dir=%u,ok=%u,reason=%s,taa_st=%u,edge=%u,dist10=%ld,speed10=%ld,gz10=%ld,yaw_err10=%ld\r\n",
                (unsigned long)e.ms,e.x,e.y,e.dir,e.a,rs,e.c,e.d,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
        }else if(e.type==EV_ARC_EXIT){
            n=snprintf(line,sizeof line,
                "MAZE,ARC_EXIT,ms=%lu,x=%u,y=%u,dir=%u,ok=%u,tdir=%u,fwd10=%ld,out10=%ld,yaw_err10=%ld,gz10=%ld,lat10=%d\r\n",
                (unsigned long)e.ms,e.x,e.y,e.dir,e.a,e.c,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4,(int)(int8_t)e.b);
        }else if(e.type==EV_STEER_SW){
            n=snprintf(line,sizeof line,
                "MAZE,STEER_SWITCH,ms=%lu,x=%u,y=%u,dir=%u,mask=%u,prev=%u,fusion=%u,armed=%u,u10=%ld,yaw_err10=%ld\r\n",
                (unsigned long)e.ms,e.x,e.y,e.dir,e.a,e.b,e.c,e.d,(long)e.i1,(long)e.i2);
        }else if(e.type==EV_BRAKE_DEC){
            n=snprintf(line,sizeof line,
                "MAZE,BRAKE_DECISION,ms=%lu,x=%u,y=%u,dir=%u,flags=%u,expect=%u,armed=%u,aborted=%u,rem=%ld,entry_rem=%ld,term_pps=%ld,limit_pps=%ld\r\n",
                (unsigned long)e.ms,e.x,e.y,e.dir,e.a,e.b,e.c,e.d,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
        }
        if(n>0 && n<(int)sizeof line)ev_send(line,n);
    }
    if(trace_dump_pending){
        MazeTraceSample snap[MAZE_TRACE_CAP];
        uint8_t cnt=0U;
        uint32_t p=irq_lock();
        cnt=trace_count;
        if(cnt>16U)cnt=16U;
        uint8_t start=(uint8_t)((trace_head+MAZE_TRACE_CAP-cnt)%MAZE_TRACE_CAP);
        for(uint8_t i=0;i<cnt;i++)snap[i]=trace_buf[(start+i)%MAZE_TRACE_CAP];
        trace_dump_pending=0U;
        irq_unlock(p);
        for(uint8_t i=0;i<cnt;i++){
            char line[160];
            int n=snprintf(line,sizeof line,
                "MAZE,TRACE,ms=%lu,st=%u,dl=%ld,dr=%ld,sp_l=%ld,sp_r=%ld,yaw_cd=%d,gz_cd=%d,u10=%d\r\n",
                (unsigned long)snap[i].ms,snap[i].st,(long)snap[i].dl,(long)snap[i].dr,
                (long)snap[i].sp_l,(long)snap[i].sp_r,(int)snap[i].yaw_cd,(int)snap[i].gz_cd,(int)snap[i].u10);
            if(n>0 && n<(int)sizeof line)ev_send(line,n);
        }
    }
}
void MazeRun_Service(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    uint8_t sm=selected_mode(m);
    if(frame_active && now-frame_start>=1000U)frame_active=0U;
    if(phase==IDLE){
        diag_service(now,other_busy);
        if(sm!=armed_mode){
            if(sm!=3U && tune_armed){tune_entry10=35U;tune_chain10=25U;tune_exit10=70U;tune_armed=0U;tune_route_crc=0U;}
            armed_mode=sm;hand_state=hand_timing=0U;arm_cal_ok=0U;
            if(sm){
                BT_Printf("MAZE,ARMED,mode=%u,name=%s,size=%u,goal=%u_%u_%u_%u,end_mode=%u\r\n",sm,ModeMenu_Name(sm-1U),grid.size,grid.gx1,grid.gy1,grid.gx2,grid.gy2,grid.end_mode);
                MazeRun_Report();
                if(sm==2U){cal_error=load_cal();arm_cal_ok=cal_error==0;if(cal_error)reject(cal_error);}
            }
        }
        map_service(now);
        if(sm==2U && !key_latch && !diag_export_pending)hand_service(m,mpu,resources,now,other_busy);
        return;
    }
    if(sm!=mode || resources!=RES_ALL || other_busy || !Control_IsRunning())fail("RESOURCE_LOST");
    drain_events();
    (void)diag_sum_drain();
    if(!report_arc())return;
    uint8_t st=phase;
    if(st==COUNTDOWN){map_service(now);countdown(now);return;}
    if(st!=FAILED && st!=COMPLETE)telemetry(now);
#ifdef DIAG_FUSION_SHADOW
    shadow_service(now);
#endif
    if(st==SMOOTH_PATH || st==PATH_ARRIVED){
        report_path();
        if(st==PATH_ARRIVED)finish_path(now);
        return;
    }
    if(st==STRAIGHT){
        if(arc_pose_pending)return;
        while(seg_reported_cells<seg_cells_done){
            seg_reported_cells++;
            int nx=px+dx[dir],ny=py+dy[dir];
            if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size){fail("POSE_INVALID");return;}
            px=(uint8_t)nx;py=(uint8_t)ny;steps++;
            arm_arc();
            BT_Printf("MAZE,SEG_DONE,kind=STRAIGHT_CONT,steps=%u,x=%u,y=%u\r\n",steps,px,py);
        }
        if(is_fast_mode())return;
        uint32_t p=irq_lock();
        int32_t cur_pos=straight_position();
        int32_t lookahead_pos=cur_pos-seg_last_center_counts;
        uint8_t lookahead=phase==STRAIGHT && !seg_decided &&
            seg_cells_done==seg_reported_cells && lookahead_pos>=1600L;
        irq_unlock(p);
        if(lookahead){
            IR_WallSnapshot s;
            if(Control_GetWallIRSnapshot(&s)==IR_WALL_VALID && s.scan_count!=lookahead_scan){
                lookahead_scan=s.scan_count;
                if(s.ema10_adc[IR_WALL_L90]>=70U || s.ema10_adc[IR_WALL_R90]>=70U){
                    lookahead_obs_n=0U;
                }else{
                int mask=sense(&s);
                if(mask>=0){
                    if(lookahead_obs_n==0U || lookahead_mask!=(uint8_t)mask){lookahead_mask=(uint8_t)mask;lookahead_obs_n=1U;}
                    else if(lookahead_obs_n<5U)lookahead_obs_n++;
                    if(lookahead_obs_n>=5U){
                        int nx=px+dx[dir],ny=py+dy[dir];
                        if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size || !Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED)){
                            fail("POSE_INVALID");return;
                        }
                        if(!update_and_flood((uint8_t)nx,(uint8_t)ny,lookahead_mask))return;
                        uint32_t p=irq_lock();
                        if(phase==STRAIGHT && seg_cells_done==seg_reported_cells){
                            seg_decided=1U;
                            obs_mask=lookahead_mask;
                            if(!finish_after_turn && !(lookahead_mask&4U) && next_dir==dir && (steps+1U)<MAX_STEPS){
                                seg_continue=1U;
                                target_counts=seg_cell_end_counts+ONEBOX_TARGET_L;
                            }
                        }
                        irq_unlock(p);
                    }
                }
                }
            }
        }
        return;
    }
    if(st==ARRIVED){
        if(!stopped()){if(now-phase_ms>9000U)fail("NOT_SETTLED");return;}
        while(seg_reported_cells<seg_cells_done){
            seg_reported_cells++;
            int nx=px+dx[dir],ny=py+dy[dir];
            if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size){fail("POSE_INVALID");return;}
            px=(uint8_t)nx;py=(uint8_t)ny;steps++;
        }
        dl=Encoder_GetLeftCount()-start_l;dr=Encoder_GetRightCount()-start_r;
        int32_t tol=((seg_decided && (obs_mask&4U)) || (is_fast_mode() && fast_end_front) ||
                     (ir.ema10_adc[IR_WALL_L90]>=fa_ref.l90 && ir.ema10_adc[IR_WALL_R90]>=fa_ref.r90))?650L:CENTER_TOL_COUNTS;
        if(labs(straight_position()-seg_cell_end_counts)>tol){fail("CENTER_OVERSHOOT");return;}
        int nx=px+dx[dir],ny=py+dy[dir];
        if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size || !Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED)){fail("POSE_INVALID");return;}
        px=(uint8_t)nx;py=(uint8_t)ny;steps++;
        BT_Printf("MAZE,SEG_DONE,kind=STRAIGHT,steps=%u,x=%u,y=%u,dl=%ld,dr=%ld,target=%ld\r\n",steps,px,py,(long)dl,(long)dr,(long)seg_cell_end_counts);
        if(is_fast_mode())BT_Printf("MAZE,POSE,x=%u,y=%u,dir=%u\r\n",px,py,dir);
        if(seg_decided)dispatch_cell_action(ARRIVED,obs_mask,now);
        else set_wait(ARRIVED,OBSERVE,now);
    }else if(st==ALIGNED){
        float a,g;
        if(!fresh_imu(run_mpu,&a,&g)){fail("IMU_STALE");return;}
        north_yaw=DriveHeading_WrapDeg(north_yaw+clampf(DriveHeading_WrapDeg(a-grid_yaw(dir)),-3.0f,3.0f));
        BT_Printf("MAZE,ALIGN_DONE,ms=%lu,x=%u,y=%u,dir=%u,yaw_cd=%ld,l90=%u,r90=%u,dl=%ld,dr=%ld,dur_ms=%lu\r\n",
            (unsigned long)(now-started),px,py,dir,(long)lroundf(a*100.0f),
            ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],(long)dl,(long)dr,(unsigned long)(now-phase_ms));
        BT_Printf("MAZE,SEG_DONE,kind=ALIGN,x=%u,y=%u,dir=%u,yaw_cd=%ld\r\n",px,py,dir,(long)lroundf(a*100.0f));
        if(next_dir!=dir){
            if(begin_motion(ALIGNED,PIVOT,next_dir,now))BT_Printf("MAZE,SEG,kind=PIVOT,x=%u,y=%u,dir=%u,target=%u\r\n",px,py,dir,next_dir);
        }else if(finish_after_turn)set_wait(ALIGNED,COMPLETE,now);
        else set_wait(ALIGNED,PREMOVE,now);
    }else if(st==TURNED){
        float a,g;if(!fresh_imu(run_mpu,&a,&g) || fabsf(DriveHeading_WrapDeg(grid_yaw(next_dir)-a))>4.0f){fail("PIVOT_TOLERANCE");return;}
        dir=next_dir;BT_Printf("MAZE,SEG_DONE,kind=PIVOT,x=%u,y=%u,dir=%u,yaw_cd=%ld\r\n",px,py,dir,(long)lroundf(a*100.0f));
        if(side_align_dir!=0xFFU && dir==side_align_dir){
            side_align_dir=0xFFU;next_dir=side_align_final;side_align_final=0xFFU;
            if(begin_motion(TURNED,ALIGN,dir,now))BT_Printf("MAZE,SEG,kind=ALIGN,x=%u,y=%u,dir=%u\r\n",px,py,dir);
        }else if(finish_after_turn)set_wait(TURNED,COMPLETE,now);
        else set_wait(TURNED,PREMOVE,now);
    }else if(st==OBSERVE || st==PREMOVE){
        if(is_fast_mode()){
            if(now-phase_ms>OBS_TIMEOUT){fail("NOT_SETTLED");return;}
            if(now-phase_ms<10U || !stopped())return;
            if(st==OBSERVE){
                uint8_t map_front=(uint8_t)((grid.known[py][px]&grid.walls[py][px]&(1U<<dir))!=0U);
                obs_mask=(map_front && front_wall_visible(ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90]))?4U:0U;
                plan_cell(now);
                return;
            }
            if(!Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED))fail("FAST_ROUTE_MISMATCH");
            else if(try_smooth_path())return;
            else if(begin_motion(PREMOVE,STRAIGHT,dir,now)){
                if(!prepare_straight())return;
                BT_Printf("MAZE,SEG,kind=STRAIGHT,x=%u,y=%u,dir=%u,cells=%u,base_pps=%u\r\n",px,py,dir,fast_leg_cells,dw_cfg.speed_pps);
            }
            return;
        }
        IR_WallSnapshot s;
        if(now-phase_ms>OBS_TIMEOUT){fail("WALL_AMBIGUOUS_OR_NOT_STILL");return;}
        if(now-phase_ms<15U || !stopped() || Control_GetWallIRSnapshot(&s)!=IR_WALL_VALID || s.scan_count==last_scan)return;
        last_scan=s.scan_count;
        int mask=sense(&s);
        if(mask<0){obs_n=0U;return;}
        if(obs_n==0U || obs_mask!=(uint8_t)mask){obs_mask=(uint8_t)mask;obs_n=1U;}else if(obs_n<5U)obs_n++;
        if(obs_n<5U)return;
        if(st==OBSERVE)plan_cell(now);
        else if((obs_mask&4U) && mode==2U){phase=OBSERVE;plan_cell(now);}
        else if((obs_mask&4U) || !Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED))fail("FRONT_NOT_OPEN");
        else if(try_smooth_path())return;
        else if(begin_motion(PREMOVE,STRAIGHT,dir,now)){
            if(!prepare_straight())return;
            BT_Printf("MAZE,SEG,kind=STRAIGHT,x=%u,y=%u,dir=%u,cells=%u,base_pps=%u\r\n",px,py,dir,fast_leg_cells,dw_cfg.speed_pps);
        }
    }else if(st==COMPLETE || st==FAILED){
        Motor_LockOutputs();Board_StatusLed(0U);
        if(st==FAILED && diag_summary_active){uint32_t q=irq_lock();diag_sum_fault();irq_unlock(q);}
        if(!diag_sum_drain()){
            if(!diag_finish_wait_ms)diag_finish_wait_ms=now;
            if(now-diag_finish_wait_ms<200U)return;
            diag_sum_drops+=(diag_sum_head+AD_SUM_CAP-diag_sum_tail)%AD_SUM_CAP;diag_sum_tail=diag_sum_head;
        }
        const char *why=failure?failure:"DONE";
        if(st==COMPLETE){
            if(!stopped()){if(now-phase_ms>1000U)fail("NOT_SETTLED");return;}
            if(mode==2U){
                (void)Maze_IsOptimalConverged(&grid);if(grid.explore_runs<UINT16_MAX)grid.explore_runs++;
                if(phase==COMPLETE && save_map(resources)!=FLASH_OK)why="FLASH_SAVE";
            }
            if(phase==FAILED)why=failure;
        }
        if(mode==5U && failure && strncmp(failure,"PATH_",5)==0 && path_leg<path.count){
            const MazePathLeg *leg=&path.legs[path_leg];
            float hd=leg->heading*45.0f,fx=sinf(hd*PATH_RAD),fy=cosf(hd*PATH_RAD);
            float ex=leg->x-path_x,ey=leg->y-path_y;
            BT_Printf("MAZE,PATH_FAULT,reason=%s,leg=%u,kind=%u,heading45=%u,x100=%ld,y100=%ld,cross100=%ld,heading_err100=%ld,rem100=%ld,ir_bias100=%ld,correction100=%ld,s100=%ld,gz100=%ld\r\n",
                failure,path_leg,leg->kind,leg->heading,(long)lroundf(path_x*100),(long)lroundf(path_y*100),
                (long)lroundf((ey*fx-ex*fy)*100),(long)lroundf(DriveHeading_WrapDeg(path_prev_heading-hd)*100),
                (long)lroundf((ex*fx+ey*fy)*100),(long)lroundf(path_last_ir_bias*100),(long)lroundf(path_last_correction*100),
                (long)lroundf(path_distance*100),(long)lroundf(gz*100));
        }
        if(diag_perf_on){
            uint32_t lock=irq_lock();diag_perf_on=0U;irq_unlock(lock);
            BT_Profile_t b;BT_GetProfile(&b);
            char pline[448];
            int pn=snprintf(pline,sizeof pline,"MAZE,ARC_PERF,level=%u,ticks=%lu,maze_tick_sum_us=%lu,maze_tick_max_us=%lu,interval_gt1500=%lu,interval_outside_50us=%lu,tx_peak=%u,tx_drop=%lu,rx_ore=%lu,rx_overflow=%lu,tx_bytes=%lu\r\n",
                diag_level,(unsigned long)diag_perf_n,(unsigned long)diag_perf_sum,(unsigned long)diag_perf_max,
                (unsigned long)diag_perf_gaps,(unsigned long)diag_perf_late,b.tx_queue_peak,
                (unsigned long)(b.tx_drop-diag_bt_start.tx_drop),(unsigned long)(b.rx_ore-diag_bt_start.rx_ore),
                (unsigned long)(b.rx_overflow-diag_bt_start.rx_overflow),(unsigned long)(b.tx_uart_dr_bytes-diag_bt_start.tx_uart_dr_bytes));
            if(pn>0 && pn<(int)sizeof pline)(void)BT_TrySendData((const uint8_t *)pline,(uint16_t)pn);
        }
        BT_Printf("MAZE,RESULT,reason=%s,mode=%u,ms=%lu,steps=%u,x=%u,y=%u,dir=%u,solved=%u,locked=%u,drops=%lu,ev_drops=%lu,arc_sum_drops=%lu\r\n",
            why,mode,(unsigned long)(now-started),steps,px,py,dir,grid.solved_flag,(unsigned)Motor_OutputsLocked(),(unsigned long)log_drops,(unsigned long)ev_drops,(unsigned long)diag_sum_drops);
        uint32_t p=irq_lock();
        if(diag_capture){diag_has_data=1U;diag_export_pending=1U;diag_export_started=0U;
            diag_end_ms=now;diag_end_fault=(uint8_t)(st==FAILED && !diag_fault_seen);diag_end_requested=1U;}
        phase=IDLE;
        /* One-shot experimental geometry: never carry a trial to a later run. */
        if(mode==3U){tune_entry10=35U;tune_chain10=25U;tune_exit10=70U;tune_armed=0U;tune_route_crc=0U;}
        irq_unlock(p);
        if(mode==3U)tune_report();
        hand_state=hand_timing=0U;values();queue_map("MAZE");
        if(diag_export_pending)diag_report();
    }
}
static void apply_frame(uint8_t resources,uint8_t other_busy){
    if(other_busy || phase!=IDLE || !Motor_OutputsLocked()){reject("BUSY");return;}
    uint32_t n=frame[0],a=frame[1],b=frame[2],c=frame[3],d=frame[4],e=frame[5];
    if(n<2U || n>16U || a>c || b>d || c>=n || d>=n || !(c||d) || e>2U ||
       frame[6]<1200U || frame[6]>6000U || frame[7]<2000U || frame[7]>8000U){reject("CONFIG");return;}
    if(n!=grid.size){(void)Maze_Init(&grid,(uint8_t)n,(uint8_t)a,(uint8_t)b,(uint8_t)c,(uint8_t)d,(uint8_t)e);px=py=dir=0U;}
    else{(void)Maze_SetGoal(&grid,(uint8_t)a,(uint8_t)b,(uint8_t)c,(uint8_t)d);grid.end_mode=(uint8_t)e;(void)Maze_IsOptimalConverged(&grid);}
    explore_pps=(uint16_t)frame[6];fast_pps=(uint16_t)frame[7];
    if(save_map(resources)!=FLASH_OK)reject("FLASH_SAVE");
    values();queue_map("CONFIG");
}
uint8_t MazeRun_Consume(char c,const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    if(c=='P' && (MazeRun_Busy() || frame_active || diag_frame_active || MazeRun_Selected(m))){frame_active=diag_frame_active=0U;MazeRun_Abort();return 1U;}
    if(diag_frame_active){
        if(now-diag_frame_ms>=1000U || c=='G' || c=='N' || c=='K' || c=='?'){
            diag_frame_active=0U;
            if(c=='G'){reject("ARC_DIAG_FRAME_ABORTED");return 1U;}
        }else{
            if(c==';'){diag_frame_active=0U;diag_command(selected_mode(m),other_busy);return 1U;}
            if(diag_frame_n<sizeof diag_frame)diag_frame[diag_frame_n++]=c;
            return 1U;
        }
    }
    if(c=='j' && phase==IDLE && !frame_active && (MazeRun_Selected(m)||diag_export_pending)){
        diag_frame_active=1U;diag_frame_n=0U;diag_frame_ms=now;return 1U;
    }
    if(c=='G' && diag_export_pending){reject("ARC_EXPORT_PENDING");return 1U;}
    if(MazeRun_Busy()){
        frame_active=0U;
        if(c=='N' || c=='K'){MazeRun_Abort();return 1U;}
        if(c=='?')values();
        return 1U;
    }
    if(frame_active){
        if(now-frame_start>=1000U || c=='?' || c=='N' || c=='K' || c=='G'){
            frame_active=0U;
            if(c=='G'){reject("FRAME_ABORTED");return 1U;}
            if(c=='?' || c=='N' || c=='K')return 0U;
            return 1U;
        }
        if(c==';'){frame_active=0U;if(!frame_bad && frame_n==40U && MazeRun_Selected(m))apply_frame(resources,other_busy);else reject("FRAME");return 1U;}
        if(c<'0' || c>'9' || frame_n>=40U){frame_bad=1U;return 1U;}
        frame[frame_n/5U]=frame[frame_n/5U]*10U+(uint32_t)(c-'0');frame_n++;return 1U;
    }
    if(!MazeRun_Selected(m))return 0U;
    if(c=='z'){
        if(tune_armed){reject("ARC_TUNE_RESTORE_FIRST");return 1U;}
        frame_active=1U;frame_bad=frame_n=0U;frame_start=now;memset(frame,0,sizeof frame);return 1U;
    }
    if(c=='G'){MazeRun_Start(m,mpu,resources,now,other_busy);return 1U;}
    return 0U;
}
#endif
