#if defined(MODE_MENU_ONLY)
#include "maze_run.h"
#ifdef DIAG_FUSION_SHADOW
#include "diagonal_fusion_core.h"
#endif
#include "maze_core.h"
#include "maze_path.h"
#if defined(USE_MPROF_CONTROLLER)
#include "maze_path_landmark.h"
#include "maze_front_exit.h"
#endif
#if defined(DIAG_BENCH_METHOD)
#if DIAG_BENCH_METHOD < 0 || DIAG_BENCH_METHOD > 3 || defined(DIAG_FUSION_SHADOW)
#error "Invalid diagonal benchmark profile"
#endif
#define MAZE_DIAG_CONTROLLER 1
#define MAZE_DIAG_METHOD DIAG_BENCH_METHOD
#elif defined(DIAG_TEST_RECOVERY) && !defined(DIAG_FUSION_SHADOW)
#define MAZE_DIAG_CONTROLLER 1
#define MAZE_DIAG_SHARED 1
#define MAZE_DIAG_METHOD 2
#endif
#ifdef MAZE_DIAG_CONTROLLER
#include "diagonal_bench.h"
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
#include "diagonal_type6_core.h"
#endif
#endif
#include "drive_base.h"
#include "double_wall_core.h"
#include "front_align_core.h"
#include "longitudinal_cal_core.h"
#include "turn_arc_approach.h"
#include "turn_arc_core.h"
#include "maze_arc_exit_policy.h"
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
#include "turn_arc_timed_core.h"
#endif
#if defined(USE_MPROF_CONTROLLER)
#include "mprof_maze_adapter.h"
#include "straight_motion_core.h"
#include "pivot_motion_core.h"
#include "front_align_motion_core.h"
#include "front_align.h"
#include "path_motion_core.h"
#endif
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
#define LOCAL_MODE_COUNTS 300
#define LOCAL_HAND_MARGIN 200U
#define LOCAL_HAND_STABLE_MS 30U
#define LOCAL_COUNTDOWN_SEC 2U
#define CENTER_TOL_COUNTS 240L
#define ARC_APPROACH_LIMIT_MM 130.0f
#define ARC_EXIT_MAX_MM TURN_ARC_OUT_MAX_MM
#if defined(USE_MPROF_CONTROLLER)
#define FAST_DECEL_PPS2 STRAIGHT_DECEL_PPS2 /* Mode 3 Dijkstra timing */
#define MAZE_BRAKE_DECEL_PPS2 StraightMotion_DecelPps2(maze_straight_profile)
#define ARC_ENTRY_OFFSET_COUNTS ((int32_t)(115.0f / MOTION_MM_PER_COUNT + 0.5f))
#else
#define FAST_DECEL_PPS2 16000.0f
#define MAZE_BRAKE_DECEL_PPS2 FAST_DECEL_PPS2
#define ARC_ENTRY_OFFSET_COUNTS 1246L
#endif
#define FAST_TURN_PRESET TURN_ARC_SS90F
#define MAZE_ARC_WHEEL_SAFE_PPS TURN_ARC_WHEEL_MAX_PPS
#define MAZE_ARC_SPEED_MM_S TURN_ARC_MAZE_SPEED_MM_S
#define MAX_CHAIN_ARCS 5U
#define ARC_CHAIN_RESIDUAL_LIMIT_MM 18.0f
#define IR_WALL_CENTER_DIST_MM 42.0f
#define PATH_ACCEL_MM_S2 2000.0f
#define PATH_START_ACCEL_MM_S2 1800.0f
#define PATH_RAD 0.01745329252f
enum { IDLE, COUNTDOWN, OBSERVE, STRAIGHT, PIVOT, ALIGN, BRAKE,
       ARRIVED, TURNED, ALIGNED, PREMOVE, COMPLETE, FAILED, ARC, SMOOTH_PATH, PATH_ARRIVED, SIDE_VERIFY };
enum { LOCAL_OFF, LOCAL_SELECT, LOCAL_WAIT_HAND, LOCAL_RUN };
static MazeGrid grid;
static volatile uint8_t phase, key_latch;
static uint8_t local_state, local_hand_ready, local_hand_timing, local_hand_samples;
static uint8_t countdown_seconds, slow_recheck, local_start_attempt;
static const char *local_error;
static uint16_t local_hand_threshold;
static uint32_t local_led_ms, local_left, local_right;
static uint32_t local_hand_ms, local_hand_scan;
static uint8_t smooth_entry_step[MAX_STEPS];
#define MAX_CACHED_PATHS 4U
static MazePath smooth_cache[MAX_CACHED_PATHS];
static uint8_t smooth_cache_count;
static const char * volatile failure;
static uint8_t brake_next, armed_mode, returning, finish_after_turn, next_dir;
static uint8_t endpoint_align_req, side_align_dir, side_align_final, full_map_done;
/* One pre-map alignment per cell/heading; reset the scope each run. */
static uint8_t prealign_pending,prealign_dir;
static uint16_t prealign_step=UINT16_MAX,side_verify_skip_step=UINT16_MAX;
static uint8_t px,py,dir,flash_ok,mode,seen_goal;
static uint16_t steps,explore_pps=MAZE_RUN_SLOW_DEFAULT_PPS,fast_pps=1760U; /* ~0.70 m/s on enc-269 */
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
enum { EV_ARC_DEC = 1, EV_ARC_EXIT, EV_STEER_SW, EV_BRAKE_DEC, EV_PATH_ARC_EXIT, EV_PATH_LC, EV_PATH_RUN_ADAPT, EV_M4_SHADOW, EV_LC_GATE, EV_FRONT_EXIT };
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
static uint8_t prev_brake_state, arc_defer_logged;
#if defined(USE_MPROF_CONTROLLER)
static StraightMotion_State maze_straight;
static uint8_t maze_straight_profile;
#define prev_steer_state maze_straight.signature
#define steer_smoothed maze_straight.steer_pps
#define steer_slew_ticks maze_straight.slew_ticks
#define maze_explore_prev_pps maze_straight.previous_pps
#else
static uint8_t prev_steer_state,steer_slew_ticks;
static float steer_smoothed;
#endif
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
static volatile uint8_t seg_cells_done,seg_continue,seg_decided,seg_tentative,seg_late_revoke;
static uint8_t seg_reported_cells,lookahead_obs_n,lookahead_mask;
static uint8_t early_decided,front_early_warn,front_rise_n,early_obs_n,early_mask;
static uint32_t lookahead_scan,early_scan,front_base_sum_l,front_base_sum_r,front_base_n;
static uint16_t front_prev_sum,front_first_sum;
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
static uint8_t lc_active,lc_flash_status,lc_path_active;
static uint32_t lc_scan;
static LC_State lc;
static DriveWheel_Config wheel_cfg, pivot_cfg;
static DriveWheel_Pair wheels;
static float north_yaw,target_yaw,yaw,gz;
static int32_t start_l,start_r,last_l,last_r,dl,dr,target_counts;
static TurnArc_Config arc_cfg;
static TurnArc_State arc;
static TAA_State arc_approach;
static volatile uint8_t arc_armed, arc_started_pending, arc_pose_pending, smooth_flyin_pending;
static uint8_t arc_dir, arc_front_near;
/* Independent of TAA edge capture: a TAA status can latch. */
static uint8_t arc_side_open_samples;
static volatile uint8_t arc_chain_count;
static float arc_chain_residual_mm;
static uint32_t arc_scan;
static int32_t arc_origin_counts;
static float arc_start_mm, arc_last_mm, arc_forward_mm, arc_outgoing_mm, arc_entry_lat_mm;
static MazePath path;
static TurnArc_Config path_cfg;
static TurnArc_State path_arc;
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
static TurnArc_Timed path_timed_arc;
#endif
static volatile uint8_t path_leg;
static uint8_t path_reported,path_front_near;
static uint32_t path_scan;
static float path_x,path_y,path_prev_heading,path_distance,path_ref_speed;
static float path_last_ir_bias,path_last_correction;
#if defined(USE_MPROF_CONTROLLER)
#ifndef MAZE_M4_SHADOW_POSE
#define MAZE_M4_SHADOW_POSE 1
#endif
#ifndef MAZE_M4_CORR_CLAMP_DEG
#define MAZE_M4_CORR_CLAMP_DEG 3.0f
#endif
static LC_State path_lc;
static uint32_t path_lc_scan, m4_shadow_log_ms;
static uint8_t path_lc_heading=255U, path_lc_leadin_valid=0U, path_lc_leadin_heading=255U;
static float path_lc_axis_corr,path_lc_budget,path_entry_nom,path_exit_nom,path_lc_leadin_delta;
static float path_prev_steer_pps;
static FrontExitState grid_front_exit,path_front_exit;
static FrontDistanceLut maze_fd_lut;static uint8_t maze_fd_valid;
static float grid_front_exit_corr,grid_exit_nom;
typedef struct {
    uint8_t valid, leg, applied, clear_ok, post_mask;
    int32_t ms, raw_dc100, raw_da100, raw_dy100, raw_corr100, app_corr100;
    int32_t xb100, yb100, hb100, xa100, ya100, ha100;
} M4ShadowSnap;
static volatile M4ShadowSnap m4_shadow_snap;
#endif
#ifdef MAZE_DIAG_CONTROLLER
static void db_reset_leg(void);
static DB_State db;
static DB_Recovery db_recovery;
static DB_RecoveryOutput db_rec_out;
static DB_Output db_out;
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
static DiagT6_Calib diag_t6_cal;
static DiagT6_State diag_t6;
#endif
#ifdef DIAG_BENCH_METHOD
static uint8_t db_planned_mask;
#endif
static uint8_t db_resume_ramp;
static float db_corridor_scale;
static float db_ref_l,db_ref_r,db_steer,db_heading_steer;
static float db_cumulative;
static uint32_t db_log,db_event_drops;
static uint8_t db_last_i[2],db_last_j[2];
typedef struct {uint8_t pending,leg,i,j,isolated,unique;uint16_t peak;float edge,peak_s,width,error,applied,cum,lat;} DB_Event;
static DB_Event db_event[2];
#endif
static int32_t path_prev_sum;
static volatile uint8_t lc_pending;
static LC_StepResult lc_event;
static int32_t lc_cum100;
static IR_WallSnapshot ir;
static uint8_t frame_active,frame_bad,frame_n;
static uint32_t frame_start,frame[8];
/* Three edits per character: 0 unchanged, 1 open, 2 wall. Only internal N/E
 * edges are sent, in y/x order. Header and trailer are decimal CRC32 values. */
#define WALL_EDIT_CRC_LEN 10U
#define WALL_EDIT_MAX (2U * WALL_EDIT_CRC_LEN + (2U * MAZE_MAX_SIZE * (MAZE_MAX_SIZE - 1U) + 2U) / 3U)
static const char wall_edit_digits[]="0123456789#$%&()*+,-./:<=>@";
static char wall_edit_frame[WALL_EDIT_MAX];
static uint16_t wall_edit_len;
static uint8_t wall_edit_active;
static uint32_t wall_edit_start;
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
static uint8_t is_smooth_mode(void){return mode==4U || mode==5U;}
uint8_t MazeRun_Selected(const ModeMenu *m){return selected_mode(m)!=0U;}
uint8_t MazeRun_Busy(void){return phase!=IDLE;}
const char *MazeRun_StateText(void){
    switch(phase){
    case COUNTDOWN:return "COUNTDOWN";
    case STRAIGHT:case PIVOT:case ALIGN:case BRAKE:case ARC:case SMOOTH_PATH:return "RUNNING";
    case OBSERVE:case ARRIVED:case TURNED:case ALIGNED:case PREMOVE:case PATH_ARRIVED:case SIDE_VERIFY:return "MAPPING";
    case FAILED:return "STOPPED";
    case COMPLETE:return "SAVING";
    default:
        if((local_state==LOCAL_SELECT || local_state==LOCAL_WAIT_HAND) && local_error)return local_error;
        if(local_state==LOCAL_SELECT)return "ENC / PA0 CONFIRM";
        if(local_state==LOCAL_WAIT_HAND)return "CONFIRMED: L90";
        return "G / KEY START";
    }
}
#if defined(MAZE_MPROF_DEBUG)
static void maze_debug_reset(void);
#endif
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
static void reject(const char *why){
    if(local_start_attempt)local_error=why;
    BT_Printf("MAZE,REJECT,reason=%s\r\n",why);
}
static void defaults(void){(void)Maze_Init(&grid,16U,7U,7U,8U,8U,1U);}
void MazeRun_Init(void){
    uint8_t b[MAP_RECORD_MAX];uint16_t n=0;
    defaults();
    if(Flash_LoadMapData(b,sizeof b,&n)==FLASH_OK){
        uint16_t exp=MAZE_RUN_SLOW_DEFAULT_PPS,fast=1760U;
        if(n>=20U && memcmp(b,"MZP1",4)==0 && b[4]==2U){
            exp=(uint16_t)(b[n-4U]|((uint16_t)b[n-3U]<<8));
            fast=(uint16_t)(b[n-2U]|((uint16_t)b[n-1U]<<8));
            /* Guard against legacy high-PPR Flash values (e.g. 5000/7000 PPS on enc-269). */
            if(exp<600U || exp>4500U) exp=MAZE_RUN_SLOW_DEFAULT_PPS;
            if(fast<800U || fast>4500U) fast=1760U;
            b[4]=1U;n-=4U;
        }
        if(Maze_DeserializePersist(&grid,b,n)){flash_ok=1U;explore_pps=exp;fast_pps=fast;}
    }
}
static Flash_Status_t save_map(const MazeGrid *map,uint8_t resources){
    uint8_t b[MAP_RECORD_MAX];
    size_t n=Maze_SerializePersist(map,b,sizeof b);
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
void MazeRun_Report(void){values();if(phase==IDLE)queue_map("MAZE");}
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
static void local_reset_hand(void){
    local_hand_ready=local_hand_timing=local_hand_samples=0U;
    local_hand_ms=local_hand_scan=0U;
}
static void local_select(uint32_t now){
    Motor_LockOutputs();
    frame_active=0U;
    local_error=0;
    local_reset_hand();
    local_state=LOCAL_SELECT;
    local_left=(uint32_t)Encoder_GetLeftCount();
    local_right=(uint32_t)Encoder_GetRightCount();
    local_led_ms=now;
}
uint8_t MazeRun_LocalPoll(ModeMenu *m,uint32_t now){
    if(!m)return 0U;
    if(local_state==LOCAL_OFF &&
       (m->page!=MODE_MENU_PAGE_MAIN || m->focus!=MODE_MENU_NO_SELECTION ||
        m->selected!=MODE_MENU_NO_SELECTION))return 0U;

    const uint8_t pressed=Board_ButtonPressed();
    if(local_state==LOCAL_RUN){
        if(MazeRun_Busy())return 1U;
        m->raw_pressed=m->stable_pressed=pressed;
        m->armed=!pressed;
        m->raw_changed_ms=now;
        local_select(now);
    }
    if(pressed!=m->raw_pressed){
        m->raw_pressed=pressed;
        m->raw_changed_ms=now;
    }
    if(pressed!=m->stable_pressed && now-m->raw_changed_ms>=MODE_MENU_DEBOUNCE_MS){
        m->stable_pressed=pressed;
        if(!pressed){
            if(!m->armed)m->armed=1U; /* Release after boot, Stop or local action. */
            else if(local_state==LOCAL_OFF){
                m->focus=m->selected=1U;
                local_select(now);
                BT_SendString("MAZE,LOCAL_SELECT,mode=2\r\n");
            }
        }else if(m->armed && local_state!=LOCAL_OFF){
            /* Confirm/cancel on the debounced PRESS, never on both edges.
               Hand activation remains inhibited until the key is released. */
            m->armed=0U;
            if(local_state==LOCAL_SELECT){
                local_error=load_cal();
                if(!local_error && (uint32_t)ir_cal.open_l90+LOCAL_HAND_MARGIN>=4095U)
                    local_error="L90_OPEN_RANGE";
                local_led_ms=now;
                if(local_error){
                    reject(local_error);
                    BT_Printf("MAZE,LOCAL_CONFIRM_REJECT,mode=%u,reason=%s\r\n",m->selected+1U,local_error);
                }else{
                    local_hand_threshold=(uint16_t)(ir_cal.open_l90+LOCAL_HAND_MARGIN);
                    local_reset_hand();
                    local_state=LOCAL_WAIT_HAND;
                    BT_Printf("MAZE,LOCAL_WAIT_HAND,mode=%u,l90_threshold=%u\r\n",m->selected+1U,local_hand_threshold);
                }
            }else if(local_state==LOCAL_WAIT_HAND)local_select(now);
        }
    }
    if(local_state==LOCAL_SELECT && !pressed && !m->stable_pressed){
        uint32_t left=(uint32_t)Encoder_GetLeftCount(),right=(uint32_t)Encoder_GetRightCount();
        int32_t delta_l=(int32_t)(left-local_left),delta_r=(int32_t)(right-local_right);
        uint32_t mag_l=delta_l<0?0U-(uint32_t)delta_l:(uint32_t)delta_l;
        uint32_t mag_r=delta_r<0?0U-(uint32_t)delta_r:(uint32_t)delta_r;
        uint8_t use_left=mag_l>=mag_r;
        int32_t delta=use_left?delta_l:delta_r;
        int32_t change=delta/LOCAL_MODE_COUNTS;
        if(change){
            int32_t index=((int32_t)m->selected-1+change)%4;
            m->focus=m->selected=(uint8_t)(index<0?index+5:index+1);
            int32_t remainder=delta%LOCAL_MODE_COUNTS;
            local_left=use_left?left-(uint32_t)remainder:left;
            local_right=use_left?right:right-(uint32_t)remainder;
            local_led_ms=now;
            local_error=0;
            BT_Printf("MAZE,LOCAL_SELECT,mode=%u\r\n",m->selected+1U);
        }
    }
    if(local_state==LOCAL_SELECT || local_state==LOCAL_WAIT_HAND){
        if(!Motor_OutputsLocked())Motor_LockOutputs();
        uint32_t slot=(now-local_led_ms)%1000U;
        if(local_error)Board_StatusLed((slot/100U)%2U==0U); /* 5 Hz: reject */
        else if(local_state==LOCAL_WAIT_HAND)Board_StatusLed(1U); /* confirmed */
        else Board_StatusLed(slot<(uint32_t)m->selected*100U && slot%100U<50U);
    }
    return 1U;
}
uint8_t MazeRun_LocalExit(ModeMenu *m,uint32_t now){
    if(local_state!=LOCAL_SELECT && local_state!=LOCAL_WAIT_HAND)return 0U;
    local_state=LOCAL_OFF;
    local_error=0;
    local_reset_hand();
    frame_active=armed_mode=0U;
    ModeMenu_Init(m,Board_ButtonPressed(),now);
    Board_StatusLed(0U);
    return 1U;
}
static uint8_t map_has_observations(void){
    for(uint8_t y=0;y<grid.size;y++)for(uint8_t x=0;x<grid.size;x++){
        /* Check each interior edge once. The outer boundary is always known. */
        if((y+1U<grid.size && (grid.known[y][x]&1U)) ||
           (x+1U<grid.size && (grid.known[y][x]&2U)))return 1U;
    }
    return 0U;
}
static uint8_t fresh_imu(MPU6050_Handle_t *m,float *a,float *g){
    return m && m->calibrated && !m->calibrating && DriveBase_ReadIMU(m,a,g) && isfinite(*a) && isfinite(*g);
}
static uint8_t stopped(void){
    return fabsf(Encoder_GetLeftSpeedPPS())<150.0f && fabsf(Encoder_GetRightSpeedPPS())<150.0f;
}
static void cache_smooth_paths(uint8_t allow_diag);
static uint8_t plan_fast_route(uint8_t use_diag){
    fast_count=0U;fast_goal_steps=0U;
#ifdef DIAG_BENCH_METHOD
    db_planned_mask=0U;
#endif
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
    if(use_diag)cache_smooth_paths(1U);
    return 1U;
}
static void cache_smooth_paths(uint8_t allow_diag){
    float diag_mm_s=fast_pps*MOTION_MM_PER_COUNT;
    uint16_t leg_start[2]={0U,fast_goal_steps};
    uint16_t leg_end[2]={fast_goal_steps,fast_count};
    uint8_t legs=grid.end_mode?2U:1U;
    uint16_t diag_legs=0U;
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
                uint8_t planned=allow_diag
                    ?MazePath_Plan(&grid,cx,cy,d0,&fast_route[s],nlen,diag_mm_s,&probe)
                    :MazePath_PlanOrtho180(&grid,cx,cy,d0,&fast_route[s],nlen,diag_mm_s,&probe);
                if(planned){
                    for(uint8_t k=0;k<probe.count;k++)if(probe.legs[k].kind==MAZE_PATH_STRAIGHT && (probe.legs[k].heading&1U))diag_legs++;
#ifdef DIAG_BENCH_METHOD
                    for(uint8_t k=0;k<probe.count;k++)if(probe.legs[k].kind==MAZE_PATH_STRAIGHT && (probe.legs[k].heading&1U))db_planned_mask|=(uint8_t)(1U<<lg);
#endif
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
    BT_Printf("MAZE,PATH_DIAG,allow=%u,cache=%u,diag_legs=%u\r\n",allow_diag,smooth_cache_count,diag_legs);
}
static uint8_t plan_fast(void){return plan_fast_route(0U);}
/* Mode 4 reuses the verified-route runtime and smooth diagonal cache. */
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
    /* Mode 4: orthogonal only (SS90F + SS180), no diagonal turns. */
    cache_smooth_paths(0U);
    BT_Printf("MAZE,ASTAR_PLAN,out=%u,back=%u,cost=%lu,back_cost=%lu\r\n",(unsigned)n,(unsigned)back,(unsigned long)cost,(unsigned long)back_cost);
    return 1U;
}
static void start_with_trigger(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy,const char *trigger,uint8_t seconds,uint8_t recheck){
    (void)now; /* Read millis again after calibration and route planning. */
    uint8_t sm=selected_mode(m);IR_WallSnapshot s;
    if(!sm || phase!=IDLE || other_busy || !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() || !Control_IsRunning()){reject("NOT_IDLE");return;}
    if(sm==6U){
        (void)Maze_Init(&grid,grid.size,grid.gx1,grid.gy1,grid.gx2,grid.gy2,grid.end_mode);
        px=py=dir=0U;
        if(save_map(&grid,resources)==FLASH_OK)BT_SendString("MAZE,RESET,OK\r\n");
        else reject("FLASH_SAVE");
        values();queue_map("RESET");return;
    }
    if(sm!=2U && sm!=3U && sm!=4U && sm!=5U){reject("MODE_NOT_IMPLEMENTED");return;}
#ifdef DIAG_BENCH_METHOD
    if(sm==5U && fast_pps>DB_MAX_PPS){reject("DIAG_BENCH_SPEED_MAX_4000");return;}
    if(sm==5U && fast_pps*MOTION_MM_PER_COUNT<DB_PLANNER_MIN_MM_S){reject("DIAG_SPEED_TOO_LOW");return;}
#endif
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
#ifdef DIAG_BENCH_METHOD
    if(sm==5U && db_planned_mask!=(grid.end_mode?3U:1U)){reject("DIAG_NO_VALID_PATH");return;}
#endif
    LC_Config loaded_lc;
    LC_GetDefaultConfig(&loaded_lc);
    Flash_Status_t lc_st=Flash_LoadLCConfig(&loaded_lc);
    /* Enable LC longitudinal correction when a valid Flash calibration exists. */
    lc_active=(uint8_t)(lc_st==FLASH_OK && (loaded_lc.left.enabled || loaded_lc.right.enabled));
    lc_flash_status=(uint8_t)lc_st;
    /* Enable map-gated path estimator and calibrated TAA. */
    lc_path_active=lc_active;
#if defined(USE_MPROF_CONTROLLER)
    maze_fd_valid=Flash_LoadFrontDistance(&maze_fd_lut)==FLASH_OK;
    BT_Printf("MAZE,FRONT_DISTANCE,valid=%u\r\n",maze_fd_valid);
#endif
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
    DiagT6_BuildCalib(&diag_t6_cal,&ir_cal,saved_l,saved_r,lc_st==FLASH_OK?&loaded_lc:0,fa_ref.l90,fa_ref.r90);
#endif
    BT_Printf("MAZE,LC_CONFIG,src=%s,flash_status=%u,enabled=%u\r\n",
              lc_active?"FLASH":"DISABLED",lc_st,lc_active);
    slow_recheck=sm==2U && recheck;
    if(sm==2U)BT_Printf("MAZE,RECHECK,enabled=%u,known_map=%u\r\n",slow_recheck,map_has_observations());
    uint32_t p=irq_lock();
    run_mpu=mpu; mode=sm; returning=seen_goal=finish_after_turn=0U;px=py=dir=0U;steps=0U;
    endpoint_align_req=full_map_done=0U;side_align_dir=side_align_final=0xFFU;
    prealign_pending=0U;prealign_dir=0xFFU;prealign_step=side_verify_skip_step=UINT16_MAX;
    arc_armed=arc_started_pending=arc_pose_pending=smooth_flyin_pending=0U;arc_entry_lat_mm=0.0f;arc_chain_count=0U;arc_chain_residual_mm=0.0f;
    if(sm==2U)memset(grid.visited,0,sizeof grid.visited);
    fast_terminal_pps=fminf(MAZE_ARC_SPEED_MM_S,(float)fast_pps/TURN_ARC_COUNTS_PER_MM)*TURN_ARC_COUNTS_PER_MM;
    uint8_t sm_fast=(sm==3U || sm==4U || sm==5U);
#if defined(USE_MPROF_CONTROLLER)
    dw_cfg=DW_Default;dw_cfg.speed_pps=sm_fast?fast_pps:explore_pps;
    dw_cfg.cells=1U;
    /* Sync gains, cap, AND speed_pps from the Flash DW profile bank:
     * Mode 2 -> SEARCH (0), Mode 3 -> FAST (1), Mode 4/5 -> SPEED (2). */
    DW_ProfileBank bank;
    if(Flash_LoadDWProfiles(&bank)!=FLASH_OK)DW_ProfileDefaults(&bank);
    uint8_t profile=(sm==5U)?2U:((sm==3U || sm==4U)?1U:0U);
    maze_straight_profile=profile;
    DW_Config profile_cfg;
    if(DW_ProfileDecode(bank.field[profile],&profile_cfg,0,0,0)){
        dw_cfg.kp=profile_cfg.kp;dw_cfg.ki=profile_cfg.ki;dw_cfg.kd=profile_cfg.kd;dw_cfg.kg=profile_cfg.kg;
        dw_cfg.cap=profile_cfg.cap;
        dw_cfg.speed_pps=profile_cfg.speed_pps;
        if(sm_fast){
            fast_pps=profile_cfg.speed_pps;
            fast_terminal_pps=fminf(MAZE_ARC_SPEED_MM_S,(float)fast_pps/TURN_ARC_COUNTS_PER_MM)*TURN_ARC_COUNTS_PER_MM;
        }else{
            explore_pps=profile_cfg.speed_pps;
        }
    }
    wheel_cfg=DriveWheel_CorridorDefault;wheel_cfg.max_pwm=SLOW_PWM;
    pivot_cfg=wheel_cfg;pivot_cfg.max_pwm=SLOW_PIVOT_PWM;pivot_cfg.ff.ks=120.0f;pivot_cfg.ff.kv=0.145f;
    FA_ReadMotionConfig(&fa_cfg);
#else
    dw_cfg=DW_Default;dw_cfg.speed_pps=sm_fast?fast_pps:explore_pps;
    dw_cfg.cells=1U;dw_cfg.ki=500.0f;dw_cfg.kd=35.0f;dw_cfg.kg=2.5f;
    dw_cfg.cap=sm_fast?fminf(1800.0f,0.24f*(float)dw_cfg.speed_pps):fminf(1200.0f,0.24f*(float)dw_cfg.speed_pps);
    wheel_cfg=DriveWheel_CorridorDefault;wheel_cfg.max_pwm=SLOW_PWM;
    pivot_cfg=wheel_cfg;pivot_cfg.max_pwm=SLOW_PIVOT_PWM;pivot_cfg.ff.ks=120.0f;pivot_cfg.ff.kv=0.145f;
    fa_cfg=FA_Default;fa_cfg.hold=0U;fa_cfg.max_pwm=750U;fa_cfg.max_pps=4200U;
    fa_cfg.kp_dist=5600.0f;fa_cfg.kd_dist=70.0f;fa_cfg.kp_yaw=3400.0f;fa_cfg.kd_yaw=55.0f;fa_cfg.kg=7.0f;
#endif
    lc_cfg=loaded_lc;LC_Reset(&lc);lc_pending=0U;
    uint32_t t0=millis();
    started=phase_ms=t0;last_log=t0;log_drops=0U;ev_drops=0U;
    evq_head=evq_tail=0U;trace_head=trace_count=trace_dump_pending=0U;
#ifdef MAZE_DIAG_CONTROLLER
    db_reset_leg();memset(db_event,0,sizeof db_event);db_event_drops=0;db_log=t0;
#endif
    center_n=center_sum_l=center_sum_r=center_scan=0U;center_ms=t0;
    center_min_l=center_min_r=4095U;center_max_l=center_max_r=0U;
    center_l=saved_l;center_r=saved_r;countdown_seconds=last_countdown=seconds;failure=0;
    map_tx=0U;
    #if defined(MAZE_MPROF_DEBUG)
    maze_debug_reset();
    #endif
    phase=COUNTDOWN;
    irq_unlock(p);
    queue_map("RUN_START");
    BT_Printf("MAZE,COUNTDOWN,seconds=%u,trigger=%s\r\n",seconds,trigger);
}
void MazeRun_Start(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    start_with_trigger(m,mpu,resources,now,other_busy,"SPP",3U,0U);
}
void MazeRun_StartKey(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    start_with_trigger(m,mpu,resources,now,other_busy,"PA0",3U,0U);
}
static void set_wait(uint8_t expect,uint8_t next,uint32_t now){
    uint32_t p=irq_lock();if(phase==expect){phase_ms=now;obs_n=0U;last_scan=0U;phase=next;}irq_unlock(p);
}
static void reset_leg(int32_t l,int32_t r,int32_t offset_counts){
    DW_Reset(&dw);LC_Reset(&lc);lc_scan=0U;
#if defined(USE_MPROF_CONTROLLER)
    if(offset_counts==0L)MProfDrive_Reset();
    StraightMotion_Reset(&maze_straight,0.0f);
    maze_explore_prev_pps = offset_counts>0L ? arc_cfg.speed_mm_s*TURN_ARC_COUNTS_PER_MM : 0.0f;
    if(offset_counts>0L && arc_cfg.measured_brake){
        /* Resume continuous straight ramp from measured exit speed, not cruise. */
        maze_explore_prev_pps=clampf(0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS()),
                                     0.0f,maze_explore_prev_pps);
    }
#endif
    start_l=last_l=l;start_r=last_r=r;
    dl=dr=0;ticks=settle_ticks=stall_l=stall_r=0U;imu_stale_ticks=0U;
    side_l=side_r=0U;deb_l=deb_r=0U;
    seg_cells_done=seg_reported_cells=seg_continue=seg_decided=seg_tentative=seg_late_revoke=0U;
    lookahead_obs_n=lookahead_mask=0U;lookahead_scan=0U;
    early_decided=front_early_warn=front_rise_n=early_obs_n=early_mask=0U;
    early_scan=front_base_sum_l=front_base_sum_r=front_base_n=0U;
    front_prev_sum=front_first_sum=0U;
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
static void brake(uint8_t next){
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_Reset();
#endif
    Motor_Brake();brake_next=next;ticks=0U;settle_ticks=0U;phase=BRAKE;
}

static int32_t straight_position(void){
    return (dl+dr)/2L+straight_offset_counts;
}
static uint8_t pack_taa_diag(void){
    return (uint8_t)(((uint8_t)arc_approach.event & 0x03U) |
                     (((uint8_t)arc_approach.last_lc_reject & 0x0FU) << 2) |
                     (((uint8_t)(arc_approach.seen_wall != 0U)) << 6));
}
static uint8_t try_start_arc(int32_t avg,float heading_error,uint16_t fl,uint16_t fr){
    float dist_mm=(float)(avg-arc_origin_counts)*MOTION_MM_PER_COUNT;
    uint8_t leg0_start=(uint8_t)(steps==0U && !returning);
    float approach_limit_mm=leg0_start?155.0f:ARC_APPROACH_LIMIT_MM;
    if(dist_mm>approach_limit_mm || seg_decided){
        arc_armed=0U;arc_aborted=1U;
        uint8_t abort_reason=dist_mm>approach_limit_mm?1U:2U;
#if defined(USE_MPROF_CONTROLLER)
        if(abort_reason==1U && arc_side_open_samples<3U)abort_reason=11U;
#endif
        evq_push(EV_ARC_DEC,0U,abort_reason,0U,pack_taa_diag(),
                 (int32_t)lroundf(dist_mm*10.0f),0L,(int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
        trace_dump_pending=1U;
        return 0U;
    }
    float speed=0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT;
    uint8_t fresh=ir.scan_count!=arc_scan;
    arc_scan=ir.scan_count;
    TAA_Input in={dist_mm,speed,-heading_error,ir.raw_adc[IR_WALL_L0],ir.raw_adc[IR_WALL_R0]};
    TAA_Status status=TAA_Step(&arc_approach,&in,fresh);
#if defined(USE_MPROF_CONTROLLER)
    const uint16_t turn_raw=arc_cfg.dir>0?in.raw_l0:in.raw_r0;
    const uint16_t turn_filtered=ir.ema10_adc[arc_cfg.dir>0?IR_WALL_L0:IR_WALL_R0];
    const uint16_t turn_fall=arc_cfg.dir>0?arc_approach.lc_cfg.left.t_fall:arc_approach.lc_cfg.right.t_fall;
    const uint16_t turn_off=arc_cfg.dir>0?ir_cal.wall_off_l0:ir_cal.wall_off_r0;
    /* The falling edge is optional; a currently open side is not. Require
       fresh side samples. A diagonal beam alone can see past an occupied side. */
    (void)TAA_OpenGateStep(&arc_side_open_samples,fresh,turn_raw,turn_filtered,turn_fall,turn_off);
#endif
    if(is_fast_mode() || returning || (mode==2U && !slow_recheck)){
        uint16_t turn_adc=(arc_cfg.dir>0)?ir.raw_adc[IR_WALL_L0]:ir.raw_adc[IR_WALL_R0];
        uint16_t turn_fall=(arc_cfg.dir>0)?arc_approach.lc_cfg.left.t_fall:arc_approach.lc_cfg.right.t_fall;
        /* When starting back near the (0,0) bottom wall, follow the walls until edge detection
         * instead of triggering a blind encoder turn inside the corridor at 93.1 mm. */
        uint8_t wait_leg0=(uint8_t)(leg0_start && (arc_approach.event!=LC_EDGE_NONE || turn_adc>=turn_fall));
        float wait_mm=wait_leg0?150.0f:94.0f;
        float min_start_mm=(leg0_start && arc_approach.event!=LC_EDGE_NONE)?fmaxf(90.0f,arc_approach.trigger_mm-5.0f):90.0f;
        if(status!=TAA_START_ARC && dist_mm<wait_mm)return 0U;
        if(status==TAA_START_ARC && dist_mm<min_start_mm)return 0U;
#if defined(USE_MPROF_CONTROLLER)
        if(arc_side_open_samples<3U)return 0U;
#endif
        uint8_t reason=0U;
        if(speed<(arc_cfg.measured_brake?0.85f:0.70f)*arc_cfg.speed_mm_s)reason=4U;
        else if(speed>1.30f*arc_cfg.speed_mm_s)reason=5U;
        else if(fabsf(gz)>50.0f)reason=6U;
        else if(fabsf(heading_error)>8.0f)reason=7U;
        else if(fl>=fa_ref.l90 && fr>=fa_ref.r90)reason=8U;
        float defer_mm=wait_leg0?fmaxf(105.0f,arc_approach.trigger_mm):94.0f;
        if(reason==5U && status==TAA_START_ARC && dist_mm<defer_mm){
            if(!arc_defer_logged){
                arc_defer_logged=1U;
                evq_push(EV_ARC_DEC,0U,10U,(uint8_t)status,pack_taa_diag(),
                         (int32_t)lroundf(dist_mm*10.0f),(int32_t)lroundf(speed*10.0f),
                         (int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
            }
            return 0U;
        }
        arc_armed=0U;
        evq_push(EV_ARC_DEC,reason==0U?1U:0U,reason,(uint8_t)status,pack_taa_diag(),
                 (int32_t)lroundf(dist_mm*10.0f),(int32_t)lroundf(speed*10.0f),
                 (int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
        if(reason!=0U){
            arc_aborted=1U;trace_dump_pending=1U;return 0U;
        }
        float leg0_shift_mm=(leg0_start && arc_approach.event!=LC_EDGE_NONE)?clampf(arc_approach.trigger_mm-105.0f,0.0f,55.0f):0.0f;
        arc_origin_counts+=(int32_t)lroundf(leg0_shift_mm/MOTION_MM_PER_COUNT);
        TurnArc_Start(&arc,&arc_cfg,target_yaw);
        arc_start_mm=arc_last_mm=arc_forward_mm=dist_mm-leg0_shift_mm;
        arc_outgoing_mm=0.0f;arc_front_near=0U;
#if defined(USE_MPROF_CONTROLLER)
        FrontExit_Reset(&grid_front_exit);grid_front_exit_corr=0.0f;grid_exit_nom=arc_cfg.exit_mm;
#endif
        stall_l=stall_r=0U;
        arc_started_pending=1U;
        phase=ARC;
        return 1U;
    }
    if(status==TAA_RUNNING)return 0U;
#if defined(USE_MPROF_CONTROLLER)
    if(status==TAA_START_ARC && arc_side_open_samples<3U)return 0U;
#endif
    arc_armed=0U;
    uint8_t reason=0U;
    if(status!=TAA_START_ARC)reason=3U;
    else if(arc_approach.cell!=0)reason=9U;
    else if(speed<(arc_cfg.measured_brake?0.85f:0.75f)*arc_cfg.speed_mm_s)reason=4U;
    else if(speed>1.25f*arc_cfg.speed_mm_s)reason=5U;
    else if(fabsf(gz)>25.0f)reason=6U;
    else if(fl>=fa_ref.l90 && fr>=fa_ref.r90)reason=8U;
    evq_push(EV_ARC_DEC,reason==0U?1U:0U,reason,(uint8_t)status,pack_taa_diag(),
             (int32_t)lroundf(dist_mm*10.0f),(int32_t)lroundf(speed*10.0f),
             (int32_t)lroundf(gz*10.0f),(int32_t)lroundf(heading_error*10.0f));
    if(reason!=0U){arc_aborted=1U;trace_dump_pending=1U;return 0U;}
    float leg0_shift_mm=(leg0_start && arc_approach.event!=LC_EDGE_NONE)?clampf(arc_approach.trigger_mm-105.0f,0.0f,55.0f):0.0f;
    arc_origin_counts+=(int32_t)lroundf(leg0_shift_mm/MOTION_MM_PER_COUNT);
    TurnArc_Start(&arc,&arc_cfg,target_yaw);
    arc_start_mm=arc_last_mm=arc_forward_mm=dist_mm-leg0_shift_mm;
    arc_outgoing_mm=0.0f;arc_front_near=0U;
#if defined(USE_MPROF_CONTROLLER)
        FrontExit_Reset(&grid_front_exit);grid_front_exit_corr=0.0f;grid_exit_nom=arc_cfg.exit_mm;
#endif
    stall_l=stall_r=0U;
    arc_started_pending=1U;
    phase=ARC;
    return 1U;
}
#if defined(USE_MPROF_CONTROLLER)
static float front_exit_candidate(FrontExitState *state,uint8_t d,float x,float y,float he,float v,
    float nominal,float current,float *expected,float *measured){
    if(!maze_fd_valid){state->reason=8U;return 0.0f;}
    float delta=FrontExit_Sample(state,&grid,d,x,y,he,gz,v,ir.scan_count,
        ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],ir_cal.open_l90,ir_cal.open_r90,
        fa_ref.l90,fa_ref.r90,expected,measured,&maze_fd_lut);
    delta=FrontExit_Shorten(nominal,current,delta);
    if(delta>0.0f&&!MazePath_ClearPose(&grid,x+PathLC_DX(d)*delta,y+PathLC_DY(d)*delta,d*90.0f,2.0f)){
        state->reason=7;return 0.0f;
    }
    return delta;
}
static void grid_front_exit_adapt(void){
    if(arc.phase!=TURN_ARC_PHASE_EXIT||arc.terminal_settle||grid_front_exit.used||!arc_cfg.measured_brake)return;
    float out=arc_outgoing_mm+arc_cfg.dir*arc_entry_lat_mm;
    float x=px*180.0f+dx[dir]*arc_forward_mm+dx[arc_dir]*out;
    float y=py*180.0f+dy[dir]*arc_forward_mm+dy[arc_dir]*out;
    float exp=0,meas=0;
    float v=0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT;
    float delta=front_exit_candidate(&grid_front_exit,arc_dir,x,y,DriveHeading_WrapDeg(grid_yaw(arc_dir)-yaw),v,
        grid_exit_nom,arc_cfg.exit_mm,&exp,&meas);
    if(delta<=0.0f)return;
    grid_front_exit.used=1;grid_front_exit_corr=delta;arc_cfg.exit_mm-=delta;
    evq_push(EV_FRONT_EXIT,0U,arc_dir,1U,grid_front_exit.reason,(int32_t)lroundf(exp*100),
        (int32_t)lroundf(meas*100),(int32_t)lroundf(delta*100),(int32_t)lroundf(arc_cfg.exit_mm*100));
}
#endif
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
#if defined(USE_MPROF_CONTROLLER)
    uint8_t was_terminal=arc.terminal_settle;
    grid_front_exit_adapt();
#endif
    if(!TurnArc_Step(&arc,&arc_cfg,dist_mm-arc_start_mm,yaw,gz,TURN_ARC_DT_S)){
        fail("ARC_INVALID");return;
    }
#if defined(USE_MPROF_CONTROLLER)
    if(!was_terminal && arc.terminal_settle)MProfDrive_ResetYawIntegral();
#endif
    if(arc.timed_out){fail("ARC_TIMEOUT");return;}
    if(arc_cfg.dir*arc.rel_yaw_deg<-8.0f || arc_cfg.dir*arc.angle_error_deg<-8.0f){
        fail("ARC_YAW_LIMIT");return;
    }
    /* Project axle travel onto the old and new maze headings. */
    float ds=dist_mm-arc_last_mm;
    TurnArc_ProjectDelta(ds,prev_yaw,arc.rel_yaw_deg,arc_cfg.dir,&arc_forward_mm,&arc_outgoing_mm);
    arc_last_mm=dist_mm;
    float center_tol=CENTER_TOL_COUNTS*MOTION_MM_PER_COUNT;
    if(dist_mm<arc_start_mm-2.0f || arc_forward_mm>ONEBOX_CELL_MM+center_tol ||
       arc_outgoing_mm>ARC_EXIT_MAX_MM){fail("ARC_POSITION");return;}
    if(arc.done){
        float exit_yaw_err=DriveHeading_WrapDeg(grid_yaw(arc_dir)-yaw);
        int32_t lat10=(int32_t)lroundf(arc_entry_lat_mm*10.0f);
        if(lat10<-120L)lat10=-120L;
        else if(lat10>120L)lat10=120L;
        /* Preserve measured outgoing odometry. The old 86 mm cap discarded
         * up to 42.6 mm; arm_arc already refuses late entry beyond half a cell.
         * Keep the raw 135 mm safety guard above; only the bookkeeping cap changes. */
        float eff_out_mm=arc_outgoing_mm+(float)arc_cfg.dir*arc_entry_lat_mm;
#if defined(USE_MPROF_CONTROLLER)
        eff_out_mm+=grid_front_exit_corr;
        if(!grid_front_exit.used)evq_push(EV_FRONT_EXIT,0U,arc_dir,0U,grid_front_exit.reason,(int32_t)lroundf(grid_front_exit.expected*100),(int32_t)lroundf(grid_front_exit.measured*100),0,(int32_t)lroundf(arc_cfg.exit_mm*100));
#endif
        if(!arc_cfg.measured_brake)eff_out_mm=clampf(eff_out_mm,5.0f,86.0f);
        MazeArcExitPolicy exit_policy=MazeArcExit_Check(&arc,&arc_cfg,exit_yaw_err,gz,
            arc_forward_mm,arc_outgoing_mm,eff_out_mm,center_tol);
        uint8_t pose_ok=(uint8_t)(exit_policy==MAZE_ARC_EXIT_NOMINAL || exit_policy==MAZE_ARC_EXIT_TRANSIENT);
        evq_push(EV_ARC_EXIT,pose_ok,(uint8_t)(int8_t)lat10,arc_dir,(uint8_t)(arc.exit_reason | (exit_policy==MAZE_ARC_EXIT_TRANSIENT?0x80U:0U)),
                 (int32_t)lroundf(arc_forward_mm*10.0f),(int32_t)lroundf(eff_out_mm*10.0f),
                 (int32_t)lroundf(DriveHeading_WrapDeg(grid_yaw(arc_dir)-yaw)*10.0f),
                 (int32_t)lroundf(gz*10.0f));
        if(!pose_ok){
            fail(exit_policy==MAZE_ARC_EXIT_POSITION?"ARC_POSITION":
                 exit_policy==MAZE_ARC_EXIT_YAW?"ARC_YAW_LIMIT":"ARC_INVALID");return;
        }
        reset_leg(l,r,(int32_t)lroundf(eff_out_mm/MOTION_MM_PER_COUNT));
        arc_entry_lat_mm=0.0f;
        arc_chain_residual_mm=fabsf(arc_forward_mm-ONEBOX_CELL_MM)+fabsf(exit_yaw_err)*0.01745329252f*fmaxf(0.0f,ONEBOX_CELL_MM-eff_out_mm);
        if(arc_chain_count<MAX_CHAIN_ARCS)arc_chain_count++;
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
#if defined(USE_MPROF_CONTROLLER)
    TurnArc_MProfWheelRefs(&arc_cfg,&ref_l,&ref_r);
    (void)cfg;
    MProfDrive_StepPPS(ref_l,ref_r,
                       Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),
                       gz,1U,0.0f,0U,(float)arc_cfg.max_pwm,&pl,&pr);
#else
    DriveWheel_StepSigned(&wheels,&cfg,ref_l,ref_r,
                          Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),&pl,&pr);
#endif
    Motor_SetPairPermille(pl,pr);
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
#ifdef MAZE_DIAG_CONTROLLER
static void db_reset_leg(void){
    DB_Reset(&db);DB_RecoveryReset(&db_recovery);memset(&db_rec_out,0,sizeof db_rec_out);db_rec_out.speed_scale=1.0f;
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
    DiagT6_Reset(&diag_t6);
#endif
    memset(&db_out,0,sizeof db_out);db_out.speed_scale=1.0f;
    db_ref_l=db_ref_r=db_steer=db_heading_steer=0.0f;
    db_resume_ramp=0U;db_corridor_scale=1.0f;
    db_cumulative=0;db_last_i[0]=db_last_i[1]=255U;db_last_j[0]=db_last_j[1]=255U;
}
/* All four incident edges must be verified open, not just absent in walls. */
static uint8_t db_isolated(int i,int j){
    if(i<=0 || j<=0 || i>=grid.size || j>=grid.size)return 0;
    uint8_t a=grid.known[j][i]&~grid.walls[j][i];
    uint8_t b=grid.known[j-1][i]&~grid.walls[j-1][i];
    uint8_t c=grid.known[j][i-1]&~grid.walls[j][i-1];
    return (a&WALL_W)&&(a&WALL_S)&&(b&WALL_W)&&(c&WALL_S);
}
static void db_post(unsigned side,const DB_Output *o,float fx,float fy,float cross,float heading_error){
    float delay=path_distance-o->edge_s[side];
    float ex=path_x-delay*fx,ey=path_y-delay*fy;
    float off=side?DB_POST_R_EDGE_MM:DB_POST_L_EDGE_MM;
    const float pitch=ONEBOX_CELL_MM;
    int ci=(int)floorf((ex+0.5f*pitch)/pitch+0.5f);
    int cj=(int)floorf((ey+0.5f*pitch)/pitch+0.5f);
    float best=1e9f,err=0,lat=0;int bi=-1,bj=-1;unsigned matches=0;
    for(int j=cj-1;j<=cj+1;j++)for(int i=ci-1;i<=ci+1;i++){
        if(i<=0 || j<=0 || i>=grid.size || j>=grid.size)continue;
        float dx=i*pitch-0.5f*pitch-ex,dy=j*pitch-0.5f*pitch-ey;
        float e=dx*fx+dy*fy+off,l=-dx*fy+dy*fx;
        if(side)l=-l;
        if(l<40 || l>90 || fabsf(e)>70)continue;
        if(fabsf(e)<=8)matches++;
        if(fabsf(e)<best){best=fabsf(e);err=e;lat=l;bi=i;bj=j;}
    }
    unsigned isolated=bi>=0&&db_isolated(bi,bj);
    unsigned unique=matches==1&&bi>=0&&(db_last_i[side]!=bi||db_last_j[side]!=bj);
    float delta=DB_PostCorrection(DB_POST_CAL_VALID,unique&&isolated,err,db_cumulative,cross,heading_error);
    if(delta!=0 && MazePath_ClearPose(&grid,path_x+delta*fx,path_y+delta*fy,path_prev_heading,0.5f)){
        path_x+=delta*fx;path_y+=delta*fy;db_cumulative+=delta;
        db_last_i[side]=(uint8_t)bi;db_last_j[side]=(uint8_t)bj;
    }else delta=0;
    /* Raw encoder distance and ARC integrator are never reset or jumped. */
    DB_Event e={1,path_leg,(uint8_t)(bi<0?255:bi),(uint8_t)(bj<0?255:bj),(uint8_t)isolated,(uint8_t)unique,
        o->peak[side],o->edge_s[side],o->peak_s[side],o->width[side],err,delta,db_cumulative,lat};
    if(db_event[side].pending)db_event_drops++;
    else db_event[side]=e;
}
#endif
#if defined(USE_MPROF_CONTROLLER)
static void path_lc_reset(void){
    LC_Reset(&path_lc);path_lc_scan=0U;path_lc_heading=255U;
    path_lc_leadin_valid=0U;path_lc_leadin_heading=255U;path_lc_leadin_delta=0.0f;
    path_lc_axis_corr=path_lc_budget=0.0f;
}
/* Apply only mapped WALL_LOST events, never reset hardware encoder counters.
 * path_distance remains measured local arc travel. Correct XY along the cardinal axis. */
static uint8_t path_lc_step(const MazePathLeg *line,float he,float cross,float v){
    if(!lc_path_active || (line->heading&1U))return 0U;
    if(path_lc_heading!=line->heading){path_lc_reset();path_lc_heading=line->heading;}
    if(ir.scan_count==path_lc_scan)return 0U;
    path_lc_scan=ir.scan_count;
    if(!PathLC_PoseGate(he,gz,v) || fabsf(cross)>10.0f){
        LC_Reset(&path_lc);path_lc_axis_corr=0.0f;return 0U;
    }
    uint8_t d=line->heading/2U;
    LC_Config cfg=lc_cfg;cfg.yaw_max_deg=PATH_LC_MAX_YAW_DEG;cfg.w_gate_mm=8.0f;cfg.lateral_max_mm=10.0f;
    LC_Input in={0};
    in.s_left=ir.raw_adc[IR_WALL_L0];in.s_right=ir.raw_adc[IR_WALL_R0];
    in.x_enc_mm=PathLC_Progress(d,path_x,path_y)-path_lc_axis_corr;
    in.velocity_mm_s=v;in.yaw_deg=he;in.yaw_valid=1U;
    in.lateral_err_l_mm=cross;in.lateral_err_r_mm=-cross;
    float old=path_lc.cumulative_corr_mm;int32_t old_cell=path_lc.last_applied_cell;
    LC_StepResult out={0};
    if(!LC_Step(&path_lc,&cfg,&in,&out) || (!out.correction_valid && out.rejected_reason==LC_REJECT_NO_EDGE))return 0U;
    uint8_t map_ok=out.correction_valid && PathLC_MappedEdge(&grid,d,path_x,path_y,out.cell_index,out.edge_kind,out.side_used);
    float delta=PathLC_Delta(&out,map_ok,path_lc_budget);uint8_t reason=out.rejected_reason;
    if(out.correction_valid && !map_ok)reason=20U;
    else if(out.correction_valid && fabsf(delta)<0.01f)reason=21U;
    if(reason==LC_REJECT_WINDOW_GATE){
        /* Compute actual, expected edge position, and raw innovation before clamp. */
        float x_tgt=(out.edge_kind==LC_EDGE_WALL_ENTER)?lc_cfg.left.x_edge_wall_enter_mm:
                    (out.edge_kind==LC_EDGE_WALL)?lc_cfg.left.x_edge_wall_mm:lc_cfg.left.x_edge_post_mm;
        if(out.side_used==LC_SIDE_RIGHT){
            x_tgt=(out.edge_kind==LC_EDGE_WALL_ENTER)?lc_cfg.right.x_edge_wall_enter_mm:
                  (out.edge_kind==LC_EDGE_WALL)?lc_cfg.right.x_edge_wall_mm:lc_cfg.right.x_edge_post_mm;
        }
        float nf=floorf((in.x_enc_mm-x_tgt)/cfg.cell_length_mm+0.5f);
        if(nf<0.0f)nf=0.0f;
        float exp_x=nf*cfg.cell_length_mm+x_tgt;
        float innov=exp_x-in.x_enc_mm;
        evq_push(EV_LC_GATE,path_leg,(uint8_t)out.edge_kind,(uint8_t)out.side_used,(uint8_t)(int32_t)nf,
                 (int32_t)lroundf(in.x_enc_mm*100.0f),(int32_t)lroundf(exp_x*100.0f),
                 (int32_t)lroundf(innov*100.0f),(int32_t)lroundf(cfg.w_gate_mm*100.0f));
    }
    if(fabsf(delta)>=0.01f){
        float nx=path_x+PathLC_DX(d)*delta,ny=path_y+PathLC_DY(d)*delta;
        if(!MazePath_ClearPose(&grid,nx,ny,path_prev_heading,2.0f)){delta=0.0f;reason=22U;}
        else{
            path_x=nx;path_y=ny;path_lc_axis_corr+=delta;path_lc_budget+=fabsf(delta);
            path_lc_leadin_valid=1U;path_lc_leadin_heading=line->heading;path_lc_leadin_delta=delta;
        }
    }
    if(fabsf(delta)<0.01f)delta=0.0f;
    path_lc.cumulative_corr_mm=old+delta;
    if(delta==0.0f)path_lc.last_applied_cell=old_cell;
    evq_push(EV_PATH_LC,path_leg,(uint8_t)out.edge_kind,(uint8_t)out.side_used,reason,
              (int32_t)lroundf(out.dx_err_mm*100),(int32_t)lroundf(delta*100),
              (int32_t)lroundf(path_lc_budget*100),out.cell_index);
    return delta!=0.0f;
}
/* Port the bounded straight pre/post-run correction, not the timed ARC controller. */
static void path_run_adapt(const MazePathLeg *leg,float v,uint8_t exiting){
    if(!lc_path_active || path_leg==0U || path_leg+1U>=path.count || path_arc.terminal_settle)return;
    const MazePathLeg *line=&path.legs[exiting?path_leg+1U:path_leg-1U];
    if(line->kind!=MAZE_PATH_STRAIGHT || (line->heading&1U))return;
    uint8_t d=line->heading/2U;float fx=PathLC_DX(d),fy=PathLC_DY(d);
    float rx=exiting?leg->x:line->x+fx*path_entry_nom;
    float ry=exiting?leg->y:line->y+fy*path_entry_nom;
    float he=DriveHeading_WrapDeg(path_prev_heading-line->heading*45.0f);
    float cross=(ry-path_y)*fx-(rx-path_x)*fy;
    if(!PathLC_PoseGate(he,gz,v) || fabsf(cross)>5.0f)return;
    uint8_t used_leadin=0U;
    if(!path_lc_step(line,he,cross,v)){
        if(!exiting && path_lc_leadin_valid && path_lc_leadin_heading==line->heading){
            used_leadin=1U;path_lc_leadin_valid=0U;
        }else return; /* requires a real accepted landmark */
    }
    (void)used_leadin;
    float nominal=exiting?path_exit_nom:path_entry_nom;
    float traveled=exiting?fmaxf(0.0f,path_distance-path_arc.exit_start_mm):path_distance;
    float remaining=(rx-path_x)*fx+(ry-path_y)*fy;
    float candidate=PathLC_RunLength(nominal,traveled,remaining);
    float *cmd=exiting?&path_cfg.exit_mm:&path_cfg.entry_mm;
    float ahead=fmaxf(0.0f,candidate-traveled);uint8_t accepted=0U;
    if(fabsf(traveled+remaining-nominal)<=12.0f &&
       MazePath_ClearPose(&grid,path_x,path_y,path_prev_heading,2.0f) &&
       MazePath_ClearPose(&grid,path_x+fx*ahead,path_y+fy*ahead,line->heading*45.0f,2.0f)){
        *cmd=candidate;accepted=1U;
    }
    evq_push(EV_PATH_RUN_ADAPT,path_leg,exiting,accepted,0U,
             (int32_t)lroundf(nominal*100),(int32_t)lroundf(*cmd*100),
             (int32_t)lroundf(remaining*100),(int32_t)lroundf(path_lc_axis_corr*100));
}
#endif
#if defined(USE_MPROF_CONTROLLER) && !defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
static void path_front_exit_adapt(float v){
    if(path_arc.phase!=TURN_ARC_PHASE_EXIT||path_arc.terminal_settle||path_front_exit.used||path_leg+1U>=path.count)return;
    const MazePathLeg *line=&path.legs[path_leg+1U];
    if(line->kind!=MAZE_PATH_STRAIGHT||(line->heading&1U))return;
    uint8_t d=line->heading/2U;float exp=0,meas=0;
    float delta=front_exit_candidate(&path_front_exit,d,path_x,path_y,
        DriveHeading_WrapDeg(path_prev_heading-line->heading*45.0f),v,path_exit_nom,path_cfg.exit_mm,&exp,&meas);
    if(delta<=0.0f||path_lc_budget+delta>PATH_LC_MAX_LEG_MM)return;
    path_front_exit.used=1;path_x+=PathLC_DX(d)*delta;path_y+=PathLC_DY(d)*delta;
    path_lc_axis_corr+=delta;path_lc_budget+=delta;path_cfg.exit_mm-=delta;
    evq_push(EV_FRONT_EXIT,1U,d,1U,path_front_exit.reason,(int32_t)lroundf(exp*100),
        (int32_t)lroundf(meas*100),(int32_t)lroundf(delta*100),(int32_t)lroundf(path_cfg.exit_mm*100));
}
#endif
static void path_next_leg(void){
    path_leg++;
    path_distance=0.0f;path_last_ir_bias=path_last_correction=0.0f;
#if defined(USE_MPROF_CONTROLLER)
    path_prev_steer_pps=0.0f;
#endif
#ifdef MAZE_DIAG_CONTROLLER
    db_reset_leg();
#endif
    const MazePathLeg *leg=&path.legs[path_leg];
    target_counts=(int32_t)lroundf(leg->length_mm*TURN_ARC_COUNTS_PER_MM);
    if(leg->kind==MAZE_PATH_STRAIGHT)return;
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
    TurnArc_GetTimedPreset(leg->kind,leg->turn,&path_cfg);
    (void)TurnArc_TimedStart(&path_timed_arc,&path_cfg);
#else
    TurnArc_GetPathPreset(leg->kind,leg->turn,&path_cfg);
    path_cfg.speed_mm_s=leg->speed_mm_s;
#endif
#if defined(USE_MPROF_CONTROLLER)
    path_entry_nom=path_cfg.entry_mm;path_exit_nom=path_cfg.exit_mm;
    FrontExit_Reset(&path_front_exit);
#endif
    TurnArc_Start(&path_arc,&path_cfg,DriveHeading_WrapDeg(north_yaw-leg->heading*45.0f));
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
#if defined(USE_MPROF_CONTROLLER)
        uint8_t was_terminal=path_arc.terminal_settle;
        if(path_arc.phase==TURN_ARC_PHASE_ENTRY || path_arc.phase==TURN_ARC_PHASE_EXIT)
            path_run_adapt(leg,0.5f*(speed_l+speed_r)*MOTION_MM_PER_COUNT,path_arc.phase==TURN_ARC_PHASE_EXIT);
#if !defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
        path_front_exit_adapt(0.5f*(speed_l+speed_r)*MOTION_MM_PER_COUNT);
#endif
#endif
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
        if(!TurnArc_TimedStep(&path_timed_arc,&path_arc,&path_cfg,path_distance,yaw,gz,TURN_ARC_DT_S) ||
           !TurnArc_PathTrackingOK(&path_arc,&path_cfg,path_distance,leg->length_mm)){
#else
#if defined(USE_MPROF_CONTROLLER)
        if(!TurnArc_StepSpatial(&path_arc,&path_cfg,path_distance,yaw,gz,0.5f*(speed_l+speed_r)*MOTION_MM_PER_COUNT,TURN_ARC_DT_S) ||
#else
        if(!TurnArc_Step(&path_arc,&path_cfg,path_distance,yaw,gz,TURN_ARC_DT_S) ||
#endif
           !TurnArc_PathTrackingOK(&path_arc,&path_cfg,path_distance,leg->length_mm)){
#endif
            fail("PATH_ARC_TRACKING");return;
        }
#if defined(USE_MPROF_CONTROLLER)
        if(!was_terminal && path_arc.terminal_settle)MProfDrive_ResetYawIntegral();
#endif
        if(path_arc.done){
#if defined(USE_MPROF_CONTROLLER) && !defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
            if(!path_front_exit.used)evq_push(EV_FRONT_EXIT,1U,(path_leg+1U<path.count && !(path.legs[path_leg+1U].heading&1U))?path.legs[path_leg+1U].heading/2U:255U,0U,path_front_exit.reason,(int32_t)lroundf(path_front_exit.expected*100),(int32_t)lroundf(path_front_exit.measured*100),0,(int32_t)lroundf(path_cfg.exit_mm*100));
#endif
            float ex=path_x-leg->x,ey=path_y-leg->y;
            evq_push(EV_PATH_ARC_EXIT,path_leg,leg->kind,path_arc.exit_reason,path_arc.terminal_settle,
                (int32_t)lroundf(ex*100),(int32_t)lroundf(ey*100),
                (int32_t)lroundf(path_arc.angle_error_deg*100),(int32_t)lroundf(path_distance*100));
            if(!TurnArc_PathExitOK(&path_arc,&path_cfg,ex,ey)){
                fail("PATH_ARC_EXIT");return;
            }
#if defined(USE_MPROF_CONTROLLER)
            path_ref_speed=fmaxf(0.0f,0.5f*(speed_l+speed_r)*MOTION_MM_PER_COUNT);
#else
            path_ref_speed=leg->speed_mm_s;
#endif
            path_next_leg();
            return;
        }
        left=path_arc.left_ref_pps;right=path_arc.right_ref_pps;
#if defined(USE_MPROF_CONTROLLER)
        TurnArc_MProfWheelRefs(&path_cfg,&left,&right);
#endif
    }else{
        float heading=leg->heading*45.0f;
        float fx=sinf(heading*PATH_RAD),fy=cosf(heading*PATH_RAD);
        float ex=leg->x-path_x,ey=leg->y-path_y;
        float remaining=ex*fx+ey*fy,cross=ey*fx-ex*fy;
        float heading_error=DriveHeading_WrapDeg(path_prev_heading-heading);
#if defined(USE_MPROF_CONTROLLER)
        if(path_lc_step(leg,heading_error,cross,0.5f*(speed_l+speed_r)*MOTION_MM_PER_COUNT)){
            ex=leg->x-path_x;ey=leg->y-path_y;
            remaining=ex*fx+ey*fy;cross=ey*fx-ex*fy;
        }
#endif
        uint8_t last=path_leg+1U==path.count;
        float end_speed=last?0.0f:path.legs[path_leg+1U].speed_mm_s;
        if(fabsf(cross)>15.0f || fabsf(heading_error)>15.0f){
            fail("PATH_STRAIGHT_TRACKING");return;
        }
#ifdef MAZE_DIAG_CONTROLLER
        uint8_t bench_diag=(leg->heading&1U)!=0U;
        if(bench_diag){
            uint16_t a[6]={ir.ema10_adc[IR_WALL_L45],ir.ema10_adc[IR_WALL_R45],
                ir.ema10_adc[IR_WALL_L0],ir.ema10_adc[IR_WALL_R0],ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90]};
#ifdef MAZE_DIAG_SHARED
#if defined(USE_MPROF_CONTROLLER)
            DiagT6_Output d6=DiagT6_Step(&diag_t6,&diag_t6_cal,1U,ir.scan_count,a,
                                         path_distance,remaining,cross,heading_error,gz,0U,0.0f);
            float bx=path_x,by=path_y,bh=path_prev_heading;
            float raw_dc=d6.delta_cross_mm,raw_da=d6.delta_along_mm,raw_dy=d6.delta_yaw_deg;
            float raw_corr=d6.correction_deg;
            float app_corr=PathMotion_Clamp(raw_corr,-MAZE_M4_CORR_CLAMP_DEG,MAZE_M4_CORR_CLAMP_DEG);
            uint8_t clear_ok=1U,applied=0U;
            if(raw_dc!=0.0f || raw_da!=0.0f || raw_dy!=0.0f){
                float cand_x=path_x+raw_dc*fy+raw_da*fx;
                float cand_y=path_y-raw_dc*fx+raw_da*fy;
                float cand_north=DriveHeading_WrapDeg(north_yaw+raw_dy);
                float cand_h=DriveHeading_WrapDeg(cand_north-yaw);
                clear_ok=MazePath_ClearPose(&grid,cand_x,cand_y,cand_h,1.0f);
#if !MAZE_M4_SHADOW_POSE
                if(clear_ok){
                    path_x=cand_x;path_y=cand_y;north_yaw=cand_north;path_prev_heading=cand_h;
                    ex=leg->x-path_x;ey=leg->y-path_y;
                    remaining=ex*fx+ey*fy;cross=ey*fx-ex*fy;
                    heading_error=DriveHeading_WrapDeg(path_prev_heading-heading);
                    applied=1U;
                }
#endif
            }
            uint32_t now_ms=millis();
            if(raw_dc!=0.0f || raw_da!=0.0f || raw_dy!=0.0f || d6.post_event_mask || (now_ms-m4_shadow_log_ms)>=50U){
                m4_shadow_log_ms=now_ms;
                m4_shadow_snap=(M4ShadowSnap){
                    1U,path_leg,applied,clear_ok,d6.post_event_mask,
                    (int32_t)(now_ms-started),
                    (int32_t)lroundf(raw_dc*100.0f),(int32_t)lroundf(raw_da*100.0f),(int32_t)lroundf(raw_dy*100.0f),
                    (int32_t)lroundf(raw_corr*100.0f),(int32_t)lroundf(app_corr*100.0f),
                    (int32_t)lroundf(bx*100.0f),(int32_t)lroundf(by*100.0f),(int32_t)lroundf(bh*100.0f),
                    (int32_t)lroundf(path_x*100.0f),(int32_t)lroundf(path_y*100.0f),(int32_t)lroundf(path_prev_heading*100.0f)
                };
            }
            db_out=(DB_Output){0};
            db_out.speed_scale=d6.speed_scale;
            db_out.conflict=d6.conflict;
            db_rec_out=(DB_RecoveryOutput){
                app_corr,d6.speed_scale,
                (uint8_t)(d6.post_event_mask?DB_RECOVERY:DB_TRACKING),0U,0U
            };
#else
            db_rec_out=DB_DiagTestStep(&db,&db_recovery,&db_out,2U,2U,ir.scan_count,a,
                                      path_distance,remaining,cross,heading_error,gz);
#endif
#else
            db_out=DB_Step(&db,MAZE_DIAG_METHOD,ir.scan_count,a,path_distance,remaining,heading_error);
            db_rec_out=DB_RecoveryStep(&db_recovery,&db_out,MAZE_DIAG_METHOD,2,path_distance,remaining,cross,heading_error,gz);
#endif
            if(db_rec_out.timeout){fail("DIAG_RECOVERY_TIMEOUT");return;}
        }
#endif
        if(remaining<=0.0f){
#ifdef MAZE_DIAG_CONTROLLER
            if(bench_diag && db_out.entry_blocked){fail("DIAG_ARC_IR_BLOCKED");return;}
            if(bench_diag && !last && db_rec_out.blocked){fail("DIAG_ARC_RECOVERY_BLOCKED");return;}
#ifdef MAZE_DIAG_SHARED
            if(bench_diag && last && (db_rec_out.blocked || fabsf(cross)>3.0f || fabsf(heading_error)>2.0f)){
                fail("DIAG_END_NOT_SETTLED");return;
            }
#endif
#endif
            if(last){phase_ms=millis();brake(PATH_ARRIVED);return;}
            float speed=0.5f*(speed_l+speed_r)*MOTION_MM_PER_COUNT;
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
            if(!PathMotion_ArcEntryOK(speed,end_speed,cross,heading_error,gz,
                    bench_diag?&db_out:0,bench_diag?&db_rec_out:0)){
#else
            float min_ratio=(path_leg==0U)?0.65f:0.75f;
            if(speed<min_ratio*end_speed || speed>1.25f*end_speed ||
               fabsf(cross)>12.0f || fabsf(heading_error)>5.0f || fabsf(gz)>30.0f){
#endif
                fail("PATH_ARC_ENTRY");return;
            }
            path_next_leg();
            return;
        }
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
        PathMotion_Refs refs=PathMotion_StraightStep(remaining,cross,heading_error,
            north_yaw-heading,yaw,gz,leg->speed_mm_s,end_speed,path_leg==0U,bench_diag,
            PATH_MPROF_HEADING_KP,PATH_MPROF_GYRO_KD,PATH_MPROF_STEER_CAP_PPS,
            bench_diag?&db_out:0,bench_diag?&db_rec_out:0,&db_resume_ramp,&path_ref_speed);
        left=refs.left_pps;right=refs.right_pps;
        if(path_leg==0U && !bench_diag && end_speed>0.0f){
            float base_pps=0.5f*(left+right);
            float raw_steer=0.5f*(right-left);
            float limited=PathMotion_Clamp(raw_steer,-PATH_MPROF_ENTRY_STEER_CAP_PPS,PATH_MPROF_ENTRY_STEER_CAP_PPS);
            float slewed=PathMotion_SlewSteer(path_prev_steer_pps,limited,PATH_MPROF_ENTRY_STEER_SLEW_PPS_MS);
            path_prev_steer_pps=slewed;
            DriveBase_DesaturateDiff(base_pps,slewed,TURN_ARC_WHEEL_MAX_PPS,
                                     fminf(300.0f,0.5f*base_pps),&left,&right);
        }else{
            path_prev_steer_pps=0.5f*(right-left);
        }
        path_last_ir_bias=0.0f;path_last_correction=refs.correction_deg;
        if(bench_diag){
            db_heading_steer=refs.heading_pps;db_steer=refs.steer_pps;
            db_corridor_scale=refs.corridor_scale;db_ref_l=left;db_ref_r=right;
        }
#else
        float leg_accel=(path_leg==0U)?PATH_START_ACCEL_MM_S2:PATH_ACCEL_MM_S2;
        float brake_rem=last?remaining:fmaxf(0.0f,remaining-20.0f);
        float limit=sqrtf(end_speed*end_speed+2.0f*leg_accel*brake_rem);
        float target=fmaxf(38.0f,fminf(limit,leg->speed_mm_s));
        float change=leg_accel*TURN_ARC_DT_S;
        float ir_bias=0.0f,cross_gain=0.4f;
#ifdef MAZE_DIAG_CONTROLLER
        if(bench_diag){
            /* No fixed blind zone or forced recovery while a hazard persists. */
            cross_gain=remaining>90.0f?0.15f:0.4f;
            target=fmaxf(38.0f,target*db_rec_out.speed_scale);
            if(MAZE_DIAG_METHOD==3 && db_out.event_mask){
                for(unsigned side=0;side<2;side++)if(db_out.event_mask&(1U<<side))
                    db_post(side,&db_out,fx,fy,cross,heading_error);
            }
        }else
#endif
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
#ifdef MAZE_DIAG_SHARED
        if(bench_diag)path_ref_speed=DB_DiagRampSpeed(path_ref_speed,target,db_rec_out.speed_scale,&db_resume_ramp);
        else
#endif
        path_ref_speed+=clampf(target-path_ref_speed,-change,change);
        float base=path_ref_speed*TURN_ARC_COUNTS_PER_MM;
        float correction=clampf(cross*cross_gain,-5.0f,5.0f);
#ifdef MAZE_DIAG_CONTROLLER
        if(bench_diag)correction=db_rec_out.correction_deg;
#endif
        path_last_ir_bias=ir_bias;path_last_correction=correction;
        float steer_cap=0.4f*base;
#ifdef MAZE_DIAG_SHARED
        if(bench_diag)steer_cap=fminf(2500.0f,steer_cap);
#endif
        float steer=DriveHeading_Steer(north_yaw-heading+correction+ir_bias,yaw,gz,45.0f,5.0f,steer_cap);
#ifdef MAZE_DIAG_CONTROLLER
        if(bench_diag){
            db_heading_steer=steer;
            steer=DB_CombineSteer(&db_out,steer,steer_cap);
#ifdef MAZE_DIAG_SHARED
            db_corridor_scale=DB_CorridorSteerScale(cross,heading_error,steer);
            steer*=db_corridor_scale;
#endif
            db_steer=steer;
        }
#endif
#if defined(USE_MPROF_CONTROLLER)
        float min_wheel=fminf(300.0f,0.5f*base);
#else
        float min_wheel=1200.0f;
#endif
#ifdef MAZE_DIAG_SHARED
        if(bench_diag)min_wheel=fminf(min_wheel,0.6f*base);
#endif
        DriveBase_DesaturateDiff(base,steer,TURN_ARC_WHEEL_MAX_PPS,min_wheel,&left,&right);
#ifdef MAZE_DIAG_CONTROLLER
        if(bench_diag){db_ref_l=left;db_ref_r=right;}
#endif
#endif /* shared MProf straight refs */
    }
    int16_t pl=0,pr=0;
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_StepPPS(left,right,speed_l,speed_r,gz,1U,0.0f,0U,1000.0f,&pl,&pr);
#else
    DriveWheel_StepSigned(&wheels,&DriveWheel_CorridorDefault,left,right,speed_l,speed_r,&pl,&pr);
#endif
    Motor_SetPairPermille(pl,pr);
}

/* Lower wall acquisition by one fifth of the calibrated hysteresis band. */
static uint16_t side_wall_on(uint16_t on,uint16_t off){
    return (uint16_t)(on-(on-off)/5U);
}

static uint8_t front_wall_visible(uint16_t fl,uint16_t fr){
#if defined(USE_MPROF_CONTROLLER)
    return FA_MotionFrontVisible(fl,fr,fa_ref.l90,fa_ref.r90,
                 ir_cal.open_l90,ir_cal.open_r90,fa_ref.wall_off_l90,fa_ref.wall_off_r90);
#else
    uint16_t f_lost_l=(ir_cal.open_l90<fa_ref.l90)?(uint16_t)(ir_cal.open_l90+(fa_ref.l90-ir_cal.open_l90)/6U):(uint16_t)(fa_ref.wall_off_l90/2U);
    uint16_t f_lost_r=(ir_cal.open_r90<fa_ref.r90)?(uint16_t)(ir_cal.open_r90+(fa_ref.r90-ir_cal.open_r90)/6U):(uint16_t)(fa_ref.wall_off_r90/2U);
    return (uint8_t)(fl>=f_lost_l && fr>=f_lost_r);
#endif
}

#if defined(MAZE_MPROF_DEBUG)
#define MAZE_DBG_N 128U
#define MAZE_DBG_COLS 60U
/* Preserve wide timestamp, count and angular fields; tightly pack the rest. */
typedef struct { int32_t wide[12]; int16_t narrow[48]; } MazeDebugSample;
typedef struct { int32_t v[MAZE_DBG_COLS]; } MazeDebugValues;
static int16_t maze_debug_i16(int32_t v){return (int16_t)(v>32767?32767:(v<-32768?-32768:v));}
static int32_t maze_debug_value(const MazeDebugSample *s,uint16_t col){
    switch(col){
        case 0U:return s->wide[0];
        case 1U:return s->wide[1];
        case 8U:return s->wide[2];
        case 9U:return s->wide[3];
        case 10U:return s->wide[4];
        case 16U:return s->wide[5];
        case 14U:return s->wide[6];
        case 20U:return s->wide[7];
        case 21U:return s->wide[8];
        case 22U:return s->wide[9];
        case 24U:return s->wide[10];
        case 35U:return s->wide[11];
        case 2U:return s->narrow[0];
        case 3U:return s->narrow[1];
        case 4U:return s->narrow[2];
        case 5U:return s->narrow[3];
        case 6U:return s->narrow[4];
        case 7U:return s->narrow[5];
        case 11U:return s->narrow[6];
        case 12U:return s->narrow[7];
        case 13U:return s->narrow[8];
        case 15U:return s->narrow[9];
        case 17U:return s->narrow[10];
        case 18U:return s->narrow[11];
        case 19U:return s->narrow[12];
        case 23U:return s->narrow[13];
        case 25U:return s->narrow[14];
        case 26U:return s->narrow[15];
        case 27U:return s->narrow[16];
        case 28U:return s->narrow[17];
        case 29U:return s->narrow[18];
        case 30U:return s->narrow[19];
        case 31U:return s->narrow[20];
        case 32U:return s->narrow[21];
        case 33U:return s->narrow[22];
        case 34U:return s->narrow[23];
        case 36U:return s->narrow[24];
        case 37U:return s->narrow[25];
        case 38U:return s->narrow[26];
        case 39U:return s->narrow[27];
        case 40U:return s->narrow[28];
        case 41U:return s->narrow[29];
        case 42U:return s->narrow[30];
        case 43U:return s->narrow[31];
        case 44U:return s->narrow[32];
        case 45U:return s->narrow[33];
        case 46U:return s->narrow[34];
        case 47U:return s->narrow[35];
        case 48U:return s->narrow[36];
        case 49U:return s->narrow[37];
        case 50U:return s->narrow[38];
        case 51U:return s->narrow[39];
        case 52U:return s->narrow[40];
        case 53U:return s->narrow[41];
        case 54U:return s->narrow[42];
        case 55U:return s->narrow[43];
        case 56U:return s->narrow[44];
        case 57U:return s->narrow[45];
        case 58U:return s->narrow[46];
        case 59U:return s->narrow[47];
        default:return 0;
    }
}
static MazeDebugSample maze_dbg[MAZE_DBG_N];
static volatile uint16_t maze_dbg_head, maze_dbg_count;
static uint32_t maze_dbg_seq, maze_dbg_last_ms, maze_dbg_sent_seq;
static uint32_t maze_dbg_drop, maze_dbg_dump_start, maze_dbg_result_ms;
static uint16_t maze_dbg_dump_pos, maze_dbg_dump_count;
static uint8_t maze_dbg_dumping, maze_dbg_finished;
static int32_t Q(float x, float scale) { return isfinite(x) ? (int32_t)lroundf(x*scale) : 0; }

static void maze_debug_reset(void){
    maze_dbg_head=maze_dbg_count=0U;
    maze_dbg_seq=maze_dbg_last_ms=maze_dbg_sent_seq=maze_dbg_drop=0U;
    maze_dbg_dump_start=maze_dbg_result_ms=0U;
    maze_dbg_dump_pos=maze_dbg_dump_count=0U;
    maze_dbg_dumping=maze_dbg_finished=0U;
}
static void maze_debug_capture(uint8_t old_st){
    if(old_st!=STRAIGHT && old_st!=PIVOT && old_st!=ALIGN && old_st!=ARC &&
       old_st!=SMOOTH_PATH && old_st!=BRAKE)return;
    uint32_t now=millis();
    if(maze_dbg_count && (uint32_t)(now-maze_dbg_last_ms)<5U && old_st==phase)return;
    maze_dbg_last_ms=now;
    MProfDriveDebug md;
    Motor_Diagnostics_t motor;
    MProfDrive_GetDebug(&md);
    Motor_GetDiagnostics(&motor);
    uint32_t flags=(md.valid?1U:0U)|(md.has_gz?2U:0U)|(md.vm_fresh?4U:0U)|
        (md.out.saturated?8U:0U)|(md.out.fault?16U:0U)|(md.pwm_scaled?32U:0U)|
        (motor.outputs_locked?64U:0U)|(motor.brake_active?128U:0U)|
        (md.fa_assist?256U:0U)|(md.fa_reset?512U:0U);
    /* Fields must stay in sync with MAZE_DEBUG_KEYS, schema 1. */
    MazeDebugValues sample={{++maze_dbg_seq,
        now-started,
        old_st,
        phase,
        px,
        py,
        dir,
        steps,
        ticks,
        dl,
        dr,
        Encoder_GetLeftSpeedPPS(),
        Encoder_GetRightSpeedPPS(),
        Q(yaw,100.0f),
        Q(gz,100.0f),
        Q(DriveHeading_WrapDeg(target_yaw-yaw),100.0f),
        target_counts,
        Q(md.ref_l_pps,1.0f),
        Q(md.ref_r_pps,1.0f),
        Q(md.ref.v_ref_m_s,1000.0f),
        old_st==ARC?Q(arc.w_target_dps,100.0f):0,
        old_st==ARC?Q(arc.w_cmd_dps,100.0f):0,
        Q(md.ref.omega_ref_rad_s,5729.577951f),
        Q(md.ref.a_ref_m_s2,1000.0f),
        Q(md.ref.alpha_ref_rad_s2,5729.577951f),
        Q(md.out.u_ff_long_v,1000.0f),
        Q(md.out.u_ff_yaw_v,1000.0f),
        Q(md.out.u_fb_long_v,1000.0f),
        Q(md.out.u_fb_yaw_v,1000.0f),
        Q(md.int_v_v,1000.0f),
        Q(md.int_w_v,1000.0f),
        Q(md.out.u_l_v,1000.0f),
        Q(md.out.u_r_v,1000.0f),
        md.vm_raw_mv,
        Q(md.out.vm_eff_v,1000.0f),
        md.vm_age_ms,
        Q(md.out.fb_headroom_v,1000.0f),
        motor.target_left,
        motor.target_right,
        motor.ramped_left,
        motor.ramped_right,
        motor.reverse_wait_left,
        motor.reverse_wait_right,
        flags,
        old_st==ALIGN?Q(fa.err_dist,10000.0f):0,
        old_st==ALIGN?Q(fa.err_yaw,10000.0f):0,
        old_st==ALIGN?fa.settle_ticks:0,
        old_st==ARC?arc.phase:0,
        old_st==ARC?arc.exit_reason:0,
        old_st==ARC?Q(arc_forward_mm,10.0f):0,
        old_st==ARC?Q(arc_outgoing_mm,10.0f):0,
        Q(arc_entry_lat_mm,10.0f),
        old_st==ARC&&(arc.phase==TURN_ARC_PHASE_EXIT||arc.done)?Q(arc_last_mm-arc_start_mm-arc.exit_start_mm,10.0f):0,
        old_st==STRAIGHT?Q(steer_smoothed,10.0f):0,
        prev_steer_state,
        prev_brake_state,
        ir.ema10_adc[IR_WALL_L90],
        ir.ema10_adc[IR_WALL_R90],
        fa_ref.l90,
        fa_ref.r90}};
    MazeDebugSample *dst=&maze_dbg[maze_dbg_head];
    dst->wide[0]=sample.v[0];
    dst->wide[1]=sample.v[1];
    dst->wide[2]=sample.v[8];
    dst->wide[3]=sample.v[9];
    dst->wide[4]=sample.v[10];
    dst->wide[5]=sample.v[16];
    dst->wide[6]=sample.v[14];
    dst->wide[7]=sample.v[20];
    dst->wide[8]=sample.v[21];
    dst->wide[9]=sample.v[22];
    dst->wide[10]=sample.v[24];
    dst->wide[11]=sample.v[35];
    dst->narrow[0]=maze_debug_i16(sample.v[2]);
    dst->narrow[1]=maze_debug_i16(sample.v[3]);
    dst->narrow[2]=maze_debug_i16(sample.v[4]);
    dst->narrow[3]=maze_debug_i16(sample.v[5]);
    dst->narrow[4]=maze_debug_i16(sample.v[6]);
    dst->narrow[5]=maze_debug_i16(sample.v[7]);
    dst->narrow[6]=maze_debug_i16(sample.v[11]);
    dst->narrow[7]=maze_debug_i16(sample.v[12]);
    dst->narrow[8]=maze_debug_i16(sample.v[13]);
    dst->narrow[9]=maze_debug_i16(sample.v[15]);
    dst->narrow[10]=maze_debug_i16(sample.v[17]);
    dst->narrow[11]=maze_debug_i16(sample.v[18]);
    dst->narrow[12]=maze_debug_i16(sample.v[19]);
    dst->narrow[13]=maze_debug_i16(sample.v[23]);
    dst->narrow[14]=maze_debug_i16(sample.v[25]);
    dst->narrow[15]=maze_debug_i16(sample.v[26]);
    dst->narrow[16]=maze_debug_i16(sample.v[27]);
    dst->narrow[17]=maze_debug_i16(sample.v[28]);
    dst->narrow[18]=maze_debug_i16(sample.v[29]);
    dst->narrow[19]=maze_debug_i16(sample.v[30]);
    dst->narrow[20]=maze_debug_i16(sample.v[31]);
    dst->narrow[21]=maze_debug_i16(sample.v[32]);
    dst->narrow[22]=maze_debug_i16(sample.v[33]);
    dst->narrow[23]=maze_debug_i16(sample.v[34]);
    dst->narrow[24]=maze_debug_i16(sample.v[36]);
    dst->narrow[25]=maze_debug_i16(sample.v[37]);
    dst->narrow[26]=maze_debug_i16(sample.v[38]);
    dst->narrow[27]=maze_debug_i16(sample.v[39]);
    dst->narrow[28]=maze_debug_i16(sample.v[40]);
    dst->narrow[29]=maze_debug_i16(sample.v[41]);
    dst->narrow[30]=maze_debug_i16(sample.v[42]);
    dst->narrow[31]=maze_debug_i16(sample.v[43]);
    dst->narrow[32]=maze_debug_i16(sample.v[44]);
    dst->narrow[33]=maze_debug_i16(sample.v[45]);
    dst->narrow[34]=maze_debug_i16(sample.v[46]);
    dst->narrow[35]=maze_debug_i16(sample.v[47]);
    dst->narrow[36]=maze_debug_i16(sample.v[48]);
    dst->narrow[37]=maze_debug_i16(sample.v[49]);
    dst->narrow[38]=maze_debug_i16(sample.v[50]);
    dst->narrow[39]=maze_debug_i16(sample.v[51]);
    dst->narrow[40]=maze_debug_i16(sample.v[52]);
    dst->narrow[41]=maze_debug_i16(sample.v[53]);
    dst->narrow[42]=maze_debug_i16(sample.v[54]);
    dst->narrow[43]=maze_debug_i16(sample.v[55]);
    dst->narrow[44]=maze_debug_i16(sample.v[56]);
    dst->narrow[45]=maze_debug_i16(sample.v[57]);
    dst->narrow[46]=maze_debug_i16(sample.v[58]);
    dst->narrow[47]=maze_debug_i16(sample.v[59]);
    maze_dbg_head=(uint16_t)((maze_dbg_head+1U)%MAZE_DBG_N);
    if(maze_dbg_count<MAZE_DBG_N)maze_dbg_count++;
}
static uint8_t maze_debug_send(const MazeDebugSample *s,uint8_t source){
    char line[640];
    int n=snprintf(line,sizeof line,"MAZE_DBG,1,%u",source);
    if(n<0 || n>=(int)sizeof line)return 0U;
    for(uint16_t i=0;i<MAZE_DBG_COLS;i++){
        int k=snprintf(line+n,sizeof line-(size_t)n,",%ld",(long)maze_debug_value(s,i));
        if(k<0 || k>=(int)(sizeof line-(size_t)n))return 0U;
        n+=k;
    }
    if(n+2>=(int)sizeof line)return 0U;
    line[n++]='\r';line[n++]='\n';
    return BT_TrySendData((const uint8_t*)line,(uint16_t)n);
}
static void maze_debug_live(void){
    MazeDebugSample s; uint8_t have=0U;
    uint32_t p=irq_lock();
    if(maze_dbg_count){s=maze_dbg[(maze_dbg_head+MAZE_DBG_N-1U)%MAZE_DBG_N];have=1U;}
    irq_unlock(p);
    if(!have || (uint32_t)maze_debug_value(&s,0U)==maze_dbg_sent_seq)return;
    maze_dbg_sent_seq=(uint32_t)maze_debug_value(&s,0U);
    BT_Profile_t bt;BT_GetProfile(&bt);
    /* Always prioritize the legacy CSV and Maze events over debug live rows. */
    if(bt.tx_queue>1600U || !maze_debug_send(&s,0U))maze_dbg_drop++;
}
/* Only after the robot is locked. Drain incrementally; never wait in an ISR.
 * The result retains the actual run duration, excluding delivery time. */
static uint8_t maze_debug_drain(uint32_t now){
    if(maze_dbg_finished)return 1U;
    if(!maze_dbg_dumping){
        uint32_t p=irq_lock();
        maze_dbg_dump_count=maze_dbg_count;
        maze_dbg_dump_pos=(uint16_t)((maze_dbg_head+MAZE_DBG_N-maze_dbg_count)%MAZE_DBG_N);
        irq_unlock(p);
        maze_dbg_result_ms=now-started;
        maze_dbg_dump_start=now;
        maze_dbg_dumping=1U;
        BT_Printf("MAZE,DEBUG_DUMP,rows=%u,live_drops=%lu,schema=1\r\n",
                  maze_dbg_dump_count,(unsigned long)maze_dbg_drop);
    }
    if(maze_dbg_dump_count && now-maze_dbg_dump_start<6000U){
        BT_Profile_t bt; BT_GetProfile(&bt);
        if(bt.tx_queue<1600U && maze_debug_send(&maze_dbg[maze_dbg_dump_pos],1U)){
            maze_dbg_dump_pos=(uint16_t)((maze_dbg_dump_pos+1U)%MAZE_DBG_N);
            maze_dbg_dump_count--;
        }
        if(maze_dbg_dump_count)return 0U;
    }
    BT_Printf("MAZE,DEBUG_END,unsent=%u,live_drops=%lu\r\n",
              maze_dbg_dump_count,(unsigned long)maze_dbg_drop);
    maze_dbg_finished=1U;
    return 1U;
}
#endif

/* LC estimates and commanded targets must use the same bounded position
 * correction. Re-anchor the current center and any armed arc, never zero
 * the hardware encoder counters in the middle of a motion. */
static void maze_lc_apply(LC_StepResult *out,float previous){
    int32_t old_counts=(int32_t)lroundf(previous/MOTION_MM_PER_COUNT);
    lc.cumulative_corr_mm=clampf(lc.cumulative_corr_mm,-12.0f,12.0f);
    int32_t delta=(int32_t)lroundf(lc.cumulative_corr_mm/MOTION_MM_PER_COUNT)-old_counts;
    out->dx_err_mm=lc.cumulative_corr_mm-previous;
    out->x_corrected_mm=out->x_est_before_mm+out->dx_err_mm;
    seg_last_center_counts-=delta;
    if(arc_armed){
        arc_origin_counts-=delta;
        if(arc_approach.event!=LC_EDGE_NONE){
            /* Already observed landmark stays at the same raw encoder
             * coordinate when the local coordinate origin shifts. */
            float shift=(float)delta*MOTION_MM_PER_COUNT;
            arc_approach.trigger_mm+=shift;
            arc_approach.event_mm+=shift;
        }
    }
}
static void maze_run_tick_core(void){
    uint8_t st=phase;if(st==IDLE || st==FAILED)return;
    if(Board_ButtonPressed()){key_latch=1U;fail("STOP");return;}
    if(Board_GetClockFault()){fail("CLOCK_FAULT");return;}
    if(st==BRAKE){
        enum { MAZE_BRAKE_MIN_TICKS=35U, MAZE_BRAKE_MAX_TICKS=280U, MAZE_BRAKE_SETTLE_TICKS=10U };
        const float brake_stop_pps=90.0f;
        dl=Encoder_GetLeftCount()-start_l;dr=Encoder_GetRightCount()-start_r;
        if(brake_next==PATH_ARRIVED){
            if(!fresh_imu(run_mpu,&yaw,&gz)){if(++imu_stale_ticks>=10U)fail("IMU_STALE");return;}
    imu_stale_ticks=0U;
            path_odometry();
        }
        ticks++;
        if(fabsf(Encoder_GetLeftSpeedPPS())<brake_stop_pps &&
           fabsf(Encoder_GetRightSpeedPPS())<brake_stop_pps){
            if(settle_ticks<MAZE_BRAKE_SETTLE_TICKS)settle_ticks++;
        }else{
            settle_ticks=0U;
        }
        if((ticks>=MAZE_BRAKE_MIN_TICKS && settle_ticks>=MAZE_BRAKE_SETTLE_TICKS) ||
           ticks>=MAZE_BRAKE_MAX_TICKS){
            Motor_LockOutputs();phase=brake_next;
        }else{
            Motor_KeepAlive();
        }
        return;
    }
    if(st!=STRAIGHT && st!=PIVOT && st!=ALIGN && st!=ARC && st!=SMOOTH_PATH){
        if(!Motor_OutputsLocked())fail("UNEXPECTED_UNLOCK");
        return;
    }
    if(Motor_OutputsLocked()){fail("MOTOR_LOCKED");return;}
    if(!fresh_imu(run_mpu,&yaw,&gz)){if(++imu_stale_ticks>=10U)fail("IMU_STALE");return;}
    imu_stale_ticks=0U;
    if(Control_GetWallIRSnapshot(&ir)!=IR_WALL_VALID){fail("IR_STALE");return;}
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
#if defined(USE_MPROF_CONTROLLER)
        PivotMotionOutput p=PivotMotion_Step(e,gz,ticks,&settle_ticks);
        if(p.in_band){
            Motor_SetPairPermille(0,0);
            DriveBase_ResetWheels(&wheels);
            if(p.done)brake(TURNED);
        }else{
            MProfDrive_StepPPS(p.left_pps,p.right_pps,Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),
                               gz,1U,0.0f,0U,PIVOT_MPROF_PWM_CAP,&pl,&pr);
            Motor_SetPairPermille(pl,pr);
        }
#else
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
#endif
        return;
    }
    if(st==ALIGN){
#if defined(USE_MPROF_CONTROLLER)
        FA_MotionResult result=FA_MotionStep(&fa,&fa_cfg,ticks,
                    ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],
                    fa_ref.l90,fa_ref.r90,ir_cal.open_l90,ir_cal.open_r90,
                    fa_ref.wall_off_l90,fa_ref.wall_off_r90,gz,dl,dr,e);
        if(result==FA_MOTION_SETTLED){brake(ALIGNED);return;}
        if(result!=FA_MOTION_ACTIVE){
            fail(result==FA_MOTION_RANGE?"ALIGN_RANGE":result==FA_MOTION_WALL_LOST?"FRONT_WALL_LOST":
                 result==FA_MOTION_TIMEOUT?"ALIGN_TIMEOUT":"ALIGN_INVALID");
            return;
        }
        DriveBase_StepFrontAlign(&wheels,fa.left_ref,fa.right_ref,(float)fa_cfg.max_pwm);return;
#else
        if(labs(dl)>750L || labs(dr)>750L || fabsf(e)>30.0f){fail("ALIGN_RANGE");return;}
        if(!front_wall_visible(ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90])){fail("FRONT_WALL_LOST");return;}
        if(ticks>4000U){fail("ALIGN_TIMEOUT");return;}
        if(ticks==1U || ticks%2U==0U){
            if(!FA_Step(&fa,&fa_cfg,ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],fa_ref.l90,fa_ref.r90,gz,FA_DT)){fail("ALIGN_INVALID");return;}
            if(fa.settle_ticks>=FA_SETTLE_TICKS){brake(ALIGNED);return;}
        }
        DriveBase_StepFrontAlign(&wheels,fa.left_ref,fa.right_ref,(float)fa_cfg.max_pwm);return;
#endif
    }
    if(dl<-30L || dr<-30L || labs(dl-dr)>800L){fail("WHEEL_DIVERGENCE");return;}
    if(fabsf(e)>35.0f){fail("YAW_LIMIT");return;}
    int32_t avg=straight_position(),rem=target_counts-avg;
    uint16_t fl=ir.ema10_adc[IR_WALL_L90],fr=ir.ema10_adc[IR_WALL_R90];
#if defined(USE_MPROF_CONTROLLER)
    StraightMotion_Front front=StraightMotion_FrontGate(rem,fl,fr,fa_ref.l90,fa_ref.r90,
                        !seg_continue && (!is_fast_mode() || fast_end_front),is_fast_mode());
    if(front==STRAIGHT_FRONT_END){brake(ARRIVED);return;}
    if(front==STRAIGHT_FRONT_FAULT){fail("FRONT_TOO_CLOSE");return;}
#else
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
#endif
    if(arc_armed && try_start_arc(avg,e,fl,fr)){step_arc(l,r);return;}
#if defined(USE_MPROF_CONTROLLER)
    uint8_t mask=StraightMotion_WallMask(&side_l,&side_r,&deb_l,&deb_r,ir.ema10_adc[IR_WALL_L0],
        ir.ema10_adc[IR_WALL_R0],ir_cal.wall_on_l0,ir_cal.wall_off_l0,ir_cal.wall_on_r0,ir_cal.wall_off_r0);
#else
    side_l=DriveWall_PresenceStep(side_l,ir.ema10_adc[IR_WALL_L0],side_wall_on(ir_cal.wall_on_l0,ir_cal.wall_off_l0),ir_cal.wall_off_l0,&deb_l,5U);
    side_r=DriveWall_PresenceStep(side_r,ir.ema10_adc[IR_WALL_R0],side_wall_on(ir_cal.wall_on_r0,ir_cal.wall_off_r0),ir_cal.wall_off_r0,&deb_r,5U);
    uint8_t mask=(uint8_t)(side_l|(side_r<<1));
#endif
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
        }
    }
    if(ticks==1U || ticks%2U==0U){
        LC_Input in={0};LC_StepResult out;
        in.s_left=ir.raw_adc[IR_WALL_L0];in.s_right=ir.raw_adc[IR_WALL_R0];
        in.x_enc_mm=(float)avg*MOTION_MM_PER_COUNT+90.0f;
        in.velocity_mm_s=0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT;
        in.yaw_deg=-e;in.yaw_valid=1U;
#if defined(USE_MPROF_CONTROLLER)
        float previous;
        if(lc_active && StraightMotion_LCStep(&lc,&lc_cfg,&in,ir.scan_count,&lc_scan,&out,&previous)){
            if(out.correction_valid)maze_lc_apply(&out,previous);
            if(out.correction_valid || out.rejected_reason!=LC_REJECT_NO_EDGE){
                lc_event=out;lc_cum100=(int32_t)lroundf(lc.cumulative_corr_mm*100.0f);lc_pending=1U;
            }
        }
#else
        if(lc_active && ir.scan_count!=lc_scan){
            lc_scan=ir.scan_count;
            float previous=lc.cumulative_corr_mm;
            int32_t last_cell=lc.last_applied_cell;
            if(LC_Step(&lc,&lc_cfg,&in,&out)){
                if(out.correction_valid)maze_lc_apply(&out,previous);
            }else{
                /* A bad sample may reset edge detection, but must not
                 * discard the already applied coordinate correction. */
                lc.cumulative_corr_mm=previous;lc.last_applied_cell=last_cell;
            }
            if(out.correction_valid || out.rejected_reason!=LC_REJECT_NO_EDGE){
                lc_event=out;lc_cum100=(int32_t)lroundf(lc.cumulative_corr_mm*100.0f);lc_pending=1U;
            }
        }
#endif
        int32_t corr_counts=lc_active?(int32_t)lroundf(clampf(lc.cumulative_corr_mm,-12.0f,12.0f)/MOTION_MM_PER_COUNT):0L;
        int32_t nominal_end=(int32_t)(seg_cells_done+1U)*ONEBOX_TARGET_L;
        seg_cell_end_counts=nominal_end-corr_counts;
        if(seg_cell_end_counts<avg-50L)seg_cell_end_counts=avg;
        target_counts=is_fast_mode()?(int32_t)fast_leg_cells*ONEBOX_TARGET_L-corr_counts:
                               seg_cell_end_counts+((seg_continue || seg_tentative)?ONEBOX_TARGET_L:0L);
    }
    float turn_wall_hold_mm=(steps==0U && !returning && mask==3U)?100.0f:45.0f;
    uint8_t near_turn=(uint8_t)(arc_armed &&
        ((avg-arc_origin_counts)>=(int32_t)lroundf(turn_wall_hold_mm/MOTION_MM_PER_COUNT) ||
         arc_approach.open_samples>0U ||
         arc_approach.event!=LC_EDGE_NONE));
    uint8_t use_fusion=(uint8_t)(mask && !near_turn);
#if defined(USE_MPROF_CONTROLLER)
    uint8_t previous_steer=prev_steer_state;
    if(!StraightMotion_Steer(&maze_straight,&dw,&dw_cfg,maze_straight_profile,mask,near_turn,arc_armed,
               ir.ema10_adc[IR_WALL_L0],ir.ema10_adc[IR_WALL_R0],center_l,center_r,target_yaw,yaw,gz)){
        fail(use_fusion?"WALL_PID":"HEADING_PID");return;
    }
    if(previous_steer!=0xFFU && previous_steer!=prev_steer_state)
        evq_push(EV_STEER_SW,mask,(uint8_t)(previous_steer&3U),use_fusion,arc_armed,
                 (int32_t)lroundf(dw.output*10.0f),(int32_t)lroundf(e*10.0f),0L,0L);
#else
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
#endif
    if(avg>=seg_cell_end_counts && seg_continue){
        seg_last_center_counts=seg_cell_end_counts;
        seg_cells_done++;
        seg_continue=is_fast_mode() && seg_cells_done+1U<fast_leg_cells;
        seg_decided=0U;
        seg_tentative=0U;
        seg_late_revoke=0U;
        arc_aborted=0U;
        lookahead_obs_n=0U;
        int32_t corr_counts=lc_active?(int32_t)lroundf(clampf(lc.cumulative_corr_mm,-12.0f,12.0f)/MOTION_MM_PER_COUNT):0L;
        seg_cell_end_counts=(int32_t)(seg_cells_done+1U)*ONEBOX_TARGET_L-corr_counts;
        if(seg_cell_end_counts<avg+(int32_t)(ONEBOX_TARGET_L/10L))seg_cell_end_counts=avg+(int32_t)(ONEBOX_TARGET_L/10L);
        if(!is_fast_mode())target_counts=seg_cell_end_counts;
    }
    uint16_t smooth_end_step=(uint16_t)(steps+(uint16_t)(fast_leg_cells>seg_reported_cells?(fast_leg_cells-seg_reported_cells):0U));
    uint8_t smooth_slot=(is_smooth_mode() && smooth_end_step<MAX_STEPS)?smooth_entry_step[smooth_end_step]:0U;
    uint8_t expect_smooth=(smooth_slot>=1U && smooth_slot<=MAX_CACHED_PATHS);
    rem=target_counts-avg;
    if(rem<=0){
        if(expect_smooth && fabsf(DriveHeading_WrapDeg(grid_yaw(dir)-yaw))<=5.0f && fabsf(gz)<=25.0f){
            uint8_t ok_fly=1U;
            uint8_t tx=px,ty=py;
            uint8_t add_cells=(uint8_t)(fast_leg_cells-seg_reported_cells);
            for(uint8_t c=0U;c<add_cells;c++){
                int nx=tx+dx[dir],ny=ty+dy[dir];
                if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size || !Maze_CanMove(&grid,tx,ty,dir,MAZE_FLOOD_VERIFIED)){ok_fly=0U;break;}
                tx=(uint8_t)nx;ty=(uint8_t)ny;
            }
            float fly_x=tx*ONEBOX_CELL_MM,fly_y=ty*ONEBOX_CELL_MM;
            float fly_hd=DriveHeading_WrapDeg(north_yaw-yaw);
            if(ok_fly && MazePath_ClearPose(&grid,fly_x,fly_y,fly_hd,2.0f)){
                px=tx;py=ty;steps=(uint16_t)(steps+add_cells);
                path=smooth_cache[smooth_slot-1U];
                path_leg=path_reported=0U;
                path_x=fly_x;path_y=fly_y;path_prev_heading=fly_hd;
                float cur_mm_s=fmaxf(0.0f,0.5f*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT);
                reset_leg(l,r,0L);
                path_prev_sum=0;path_distance=0.0f;path_ref_speed=cur_mm_s;
                path_last_ir_bias=path_last_correction=0.0f;
#ifdef MAZE_DIAG_CONTROLLER
                db_reset_leg();
#endif
                path_front_near=0U;path_scan=0U;
#if defined(USE_MPROF_CONTROLLER)
                path_lc_reset();
#endif
                const MazePathLeg *leg0=&path.legs[0];
                target_counts=(int32_t)lroundf(leg0->length_mm*TURN_ARC_COUNTS_PER_MM);
                if(leg0->kind!=MAZE_PATH_STRAIGHT){
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
                    TurnArc_GetTimedPreset(leg0->kind,leg0->turn,&path_cfg);
                    (void)TurnArc_TimedStart(&path_timed_arc,&path_cfg);
#else
                    TurnArc_GetPathPreset(leg0->kind,leg0->turn,&path_cfg);
                    path_cfg.speed_mm_s=leg0->speed_mm_s;
#endif
                    TurnArc_Start(&path_arc,&path_cfg,DriveHeading_WrapDeg(north_yaw-leg0->heading*45.0f));
                }
                phase_ms=millis();
                smooth_flyin_pending=1U;
                phase=SMOOTH_PATH;
                step_smooth_path();
                return;
            }
        }
        brake(ARRIVED);return;
    }
    /* Preserve the existing PPS ramp and steering-priority desaturation.
     * Reserve the last 10% duty for the faster-reference wheel only. */
    float base=dw.base,steer=steer_smoothed;
    uint32_t ramp_ticks=ticks;
    if(is_fast_mode()){
        /* Brake smoothly once to turn speed at 93.1 mm if this leg ends with a turn;
         * if no turn awaits or an arc was skipped, decelerate smoothly to leg end. */
        uint8_t expect_arc=fast_end_turn && !arc_aborted && (arc_armed || !fast_arc_checked);
        int32_t entry_rem=expect_arc?(ONEBOX_TARGET_L-ARC_ENTRY_OFFSET_COUNTS):0L;
#if defined(USE_MPROF_CONTROLLER)
        float smooth_term_pps=expect_smooth?(smooth_cache[smooth_slot-1U].legs[0].speed_mm_s*TURN_ARC_COUNTS_PER_MM):480.0f;
        float term_pps=expect_arc?(arc_armed?arc_cfg.speed_mm_s*TURN_ARC_COUNTS_PER_MM:fast_terminal_pps):
                                  smooth_term_pps;
#else
        float term_pps=expect_arc?(arc_armed?arc_cfg.speed_mm_s*TURN_ARC_COUNTS_PER_MM:fast_terminal_pps):
                                  1100.0f;
#endif
        const int32_t arc_brake_margin=expect_arc?(int32_t)lroundf(65.0f/MOTION_MM_PER_COUNT):
                                       (expect_smooth?(int32_t)lroundf(45.0f/MOTION_MM_PER_COUNT):0L);
        float approach_counts=fmaxf(0.0f,(float)(rem-entry_rem-arc_brake_margin));
        float limit=sqrtf(term_pps*term_pps+2.0f*MAZE_BRAKE_DECEL_PPS2*approach_counts);
        if(arc_aborted && limit>fast_terminal_pps)limit=fast_terminal_pps;
        if(arc_armed && fast_leg_cells==1U && limit>term_pps)limit=term_pps;
#if defined(USE_MPROF_CONTROLLER)
        if(!expect_arc && fast_end_front && !seg_continue && rem<=(int32_t)(ONEBOX_TARGET_L/2L) && limit>700.0f)limit=700.0f;
        if(!expect_arc){
            limit=StraightMotion_FrontApproachLimit(fl,fr,fa_ref.l90,fa_ref.r90,
                                                    ir_cal.open_l90,ir_cal.open_r90,
                                                    limit,MAZE_BRAKE_DECEL_PPS2);
        }
#else
        if(!expect_arc && fast_end_front && !seg_continue && rem<=(int32_t)(ONEBOX_TARGET_L/2L) && limit>2000.0f)limit=2000.0f;
#endif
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
            const int32_t arc_brake_margin=(int32_t)lroundf(35.0f/MOTION_MM_PER_COUNT);
            float approach_counts=fmaxf(0.0f,(float)((arc_origin_counts+ARC_ENTRY_OFFSET_COUNTS-arc_brake_margin)-avg));
            limit=sqrtf(arc_pps*arc_pps+2.0f*MAZE_BRAKE_DECEL_PPS2*approach_counts);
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
#if defined(USE_MPROF_CONTROLLER)
    else{
        float limit=StraightMotion_FrontApproachLimit(fl,fr,fa_ref.l90,fa_ref.r90,
                                                      ir_cal.open_l90,ir_cal.open_r90,
                                                      base,MAZE_BRAKE_DECEL_PPS2);
        if(base>limit){steer*=limit/base;base=limit;}
    }
#endif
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
    float ref_l=0.0f,ref_r=0.0f;
#if defined(USE_MPROF_CONTROLLER)
    /* A confirmed continuous straight already extended the target. Avoid a
     * second per-cell stop ramp; tentative/late-revoked exploration still
     * follows the existing braking envelope and front-wall guards. */
    uint8_t confirmed_roll=(uint8_t)(seg_continue && seg_decided && !seg_late_revoke && !front_early_warn);
    uint8_t preplanned=(uint8_t)(arc_armed || confirmed_roll || (is_fast_mode() && fast_end_turn && !arc_aborted &&
                                                      (arc_armed || !fast_arc_checked)));
    StraightMotion_References(&maze_straight,maze_straight_profile,ramp_ticks,rem,base,steer,
                              preplanned,&ref_l,&ref_r);
    /* Lateral entry correction is a distinct, optional arc-approach input. */
    float ir_e_lat_m=use_fusion && arc_armed ? -arc_entry_lat_mm*0.001f : 0.0f;
    DriveBase_StepStraightPPS(ref_l,ref_r,gz,ir_e_lat_m,use_fusion && arc_armed,wheel_cfg.max_pwm);
#else
    static const DriveProfile_Config maze_stop_profile={180U,420L,150L,0.05f,950.0f};
    const DriveProfile_Config *dp=(mode==2U && !arc_armed)?&maze_stop_profile:&DriveProfile_CorridorDefault;
    int32_t ramp_rem=(arc_armed || is_fast_mode())?target_counts:rem;
    float ramp=DriveProfile_Ramp(dp,ramp_ticks,target_counts,ramp_rem,base);
    DriveBase_DesaturateDiff(base*ramp,steer*ramp,DW_WHEEL_MAX,200.0f,&ref_l,&ref_r);
    DriveWheel_StepForwardReserve(&wheels,&wheel_cfg,SLOW_STEER_RESERVE_PWM,ref_l,ref_r,
                                  Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),&pl,&pr);
    Motor_SetPairPermille(pl,pr);
#endif
}
void MazeRun_Tick(void){
#if defined(MAZE_MPROF_DEBUG)
    uint8_t old_st=phase;
#endif
    maze_run_tick_core();
#if defined(MAZE_MPROF_DEBUG)
    maze_debug_capture(old_st);
#endif
}
static int classify_mid(uint16_t v,uint16_t on,uint16_t off){
    uint16_t mid=(uint16_t)(off+((uint32_t)(side_wall_on(on,off)-off)*3U)/5U);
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
    if(f_mid_l<(uint16_t)(f_off_l+100U))f_mid_l=(uint16_t)(f_off_l+100U);
    if(f_mid_r<(uint16_t)(f_off_r+100U))f_mid_r=(uint16_t)(f_off_r+100U);
    int f1=s->ema10_adc[IR_WALL_L90]>=f_mid_l?1:0;
    int f2=s->ema10_adc[IR_WALL_R90]>=f_mid_r?1:0;
    if(f1!=f2)return -1;
    return l|(r<<1)|(f1<<2);
}
static uint8_t next_cell_must_stop(uint8_t nx,uint8_t ny){
    uint8_t fbit=(uint8_t)(1U<<dir);
    if((steps+1U)>=MAX_STEPS)return 1U;
    if(!seen_goal && Maze_InGoal(&grid,nx,ny))return 1U;
    if(seen_goal && !returning && grid.end_mode==0U && Maze_InGoal(&grid,nx,ny))return 1U;
    if(returning && nx==0U && ny==0U)return 1U;
    /* Known front wall or fixed outer border ahead of (nx, ny): robot must
     * stop/turn at (nx, ny) anyway, so never rush an in-flight map commit. */
    if((grid.known[ny][nx]&fbit) && (grid.walls[ny][nx]&fbit))return 1U;
    return 0U;
}
static uint8_t predict_continue_45(uint8_t nx,uint8_t ny,uint8_t mask45){
    uint8_t headings[3]={(uint8_t)((dir+3U)&3U),(uint8_t)((dir+1U)&3U),dir};
    uint8_t walls45[3]={(uint8_t)(mask45&1U),(uint8_t)((mask45>>1)&1U),0U};
    uint8_t saved_w[4],saved_k[4];
    int nxs[3],nys[3];
    saved_w[0]=grid.walls[ny][nx];saved_k[0]=grid.known[ny][nx];
    for(unsigned i=0U;i<3U;i++){
        nxs[i]=(int)nx+dx[headings[i]];nys[i]=(int)ny+dy[headings[i]];
        if(nxs[i]>=0 && nys[i]>=0 && nxs[i]<grid.size && nys[i]<grid.size){
            saved_w[i+1U]=grid.walls[nys[i]][nxs[i]];
            saved_k[i+1U]=grid.known[nys[i]][nxs[i]];
        }else{
            saved_w[i+1U]=saved_k[i+1U]=0U;
        }
    }
    for(unsigned i=0U;i<3U;i++){
        uint8_t b=(uint8_t)(1U<<headings[i]);
        if(!(grid.known[ny][nx]&b) && nxs[i]>=0 && nys[i]>=0 && nxs[i]<grid.size && nys[i]<grid.size){
            (void)Maze_SetEdge(&grid,nx,ny,headings[i],walls45[i]);
        }
    }
    uint8_t cont=0U;
    if(returning && grid.end_mode==2U && !full_map_done && (steps+48U)<MAX_STEPS){
        if(Maze_FloodFillFrontier(&grid,MAZE_FLOOD_OPTIMISTIC) &&
           grid.flood[ny][nx]!=MAZE_INF && grid.flood[ny][nx]>0U){
            uint8_t cd=Maze_NextExploreDir(&grid,nx,ny,dir,1U);
            if(cd<=3U){cont=(uint8_t)(cd==dir);goto restore;}
        }
    }
    if(Maze_FloodFill(&grid,MAZE_FLOOD_OPTIMISTIC,returning)){
        uint8_t cd=Maze_NextExploreDir(&grid,nx,ny,dir,returning);
        cont=(uint8_t)(cd==dir);
    }
restore:
    grid.walls[ny][nx]=saved_w[0];grid.known[ny][nx]=saved_k[0];
    for(unsigned i=0U;i<3U;i++){
        if(nxs[i]>=0 && nys[i]>=0 && nxs[i]<grid.size && nys[i]<grid.size){
            grid.walls[nys[i]][nxs[i]]=saved_w[i+1U];
            grid.known[nys[i]][nxs[i]]=saved_k[i+1U];
        }
    }
    (void)Maze_FloodFill(&grid,MAZE_FLOOD_OPTIMISTIC,returning);
    return cont;
}
static uint8_t put_wall_at(uint8_t cx,uint8_t cy,uint8_t heading,uint8_t wall,uint8_t revise){
    int nx=cx+dx[heading],ny=cy+dy[heading];
    if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size)return 1U; /* Keep the fixed outer wall. */
    uint8_t b=(uint8_t)(1U<<heading);
    uint8_t known=(grid.known[cy][cx]&b)!=0U;
    if(known && (!revise || ((grid.walls[cy][cx]&b)!=0U)==wall))return 1U;
    /* Guard against flipping a known-open side edge to CLOSED on a weak
     * peg/post reflection near the cell boundary (e.g. (8,4) North L0=278). */
    if(known && revise && wall && ((grid.walls[cy][cx]&b)==0U)){
        if(heading==((dir+3U)&3U) && ir.ema10_adc[IR_WALL_L0]<ir_cal.wall_on_l0)return 1U;
        if(heading==((dir+1U)&3U) && ir.ema10_adc[IR_WALL_R0]<ir_cal.wall_on_r0)return 1U;
    }
    if(!Maze_SetEdge(&grid,cx,cy,heading,wall))return 0U;
    if(known)BT_Printf("MAZE,WALL_UPDATE,x=%u,y=%u,dir=%u,wall=%u\r\n",cx,cy,heading,wall);
    return 1U;
}
static uint8_t update_and_flood(uint8_t cx,uint8_t cy,uint8_t mask,uint8_t revise){
    if(!put_wall_at(cx,cy,(uint8_t)((dir+3U)&3U),mask&1U,revise) ||
       !put_wall_at(cx,cy,(uint8_t)((dir+1U)&3U),(mask>>1)&1U,revise) ||
       !put_wall_at(cx,cy,dir,(mask>>2)&1U,revise)){fail("MAP_CONFLICT");return 0U;}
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
    /* Re-observing a stopped goal must not undo the prior lookahead STOP. */
    if(seen_goal && !returning && grid.end_mode==0U && Maze_InGoal(&grid,cx,cy)){
        next_dir=dir;finish_after_turn=1U;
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
    if(mode==2U && slow_recheck)return;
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
    if(is_smooth_mode() && smooth_entry_step[steps+1U]){
        fast_end_turn=0U;reason="SMOOTH_ENTRY";goto done_arm;
    }
    uint8_t diff=(uint8_t)((heading+4U-dir)&3U);
    if(diff!=1U && diff!=3U){reason="NO_TURN";goto done_arm;}
    if(arc_chain_count>=MAX_CHAIN_ARCS &&
       (!isfinite(arc_chain_residual_mm) || arc_chain_residual_mm>ARC_CHAIN_RESIDUAL_LIMIT_MM ||
        !Maze_CanMove(&grid,cx,cy,heading,MAZE_FLOOD_VERIFIED))){
        reason="CHAIN_POSE_OR_MAP";goto done_arm;
    }
    TurnArc_Config cfg;
    float mode_mm_s=(float)(is_fast_mode()?fast_pps:explore_pps)/TURN_ARC_COUNTS_PER_MM;
#if defined(USE_MPROF_CONTROLLER)
    const uint8_t mprof=1U;
#else
    const uint8_t mprof=0U;
#endif
    if(!TurnArc_GetMaze90Config(is_fast_mode()?FAST_TURN_PRESET:TURN_ARC_SS90E,
           diff==3U?1:-1,mode_mm_s,(straight_offset_counts>0L && !seg_cells_done),mprof,&cfg)){
        reason="SPEED_LOW";goto done_arm;
    }
    TAA_Config approach={cfg.dir,TAA_FEATURE_EITHER,0.0f,0.0f};
    if(arc_chain_count>=MAX_CHAIN_ARCS){
        float along=(straight_position()-seg_last_center_counts)*MOTION_MM_PER_COUNT;
        float wx=px*ONEBOX_CELL_MM+dx[dir]*along,wy=py*ONEBOX_CELL_MM+dy[dir]*along;
        float wh=dir*90.0f+DriveHeading_WrapDeg(grid_yaw(dir)-yaw);
        if(!MazePath_ClearPose(&grid,wx,wy,wh,2.0f)){reason="CHAIN_POSE_CLEAR";goto done_arm;}
    }

    uint32_t p=irq_lock();
    off=straight_position()-seg_last_center_counts;
    if(phase==STRAIGHT && !seg_decided && seg_cells_done==seg_reported_cells){
        if(is_fast_mode() && seg_reported_cells+1U>=fast_leg_cells)fast_arc_checked=1U;
        float reserve=fminf(12.0f,fmaxf(5.0f,2.0f+0.012f*cfg.speed_mm_s));
        uint8_t runway_ok=(uint8_t)(arc_chain_count<MAX_CHAIN_ARCS ||
            (off>=0L && off*MOTION_MM_PER_COUNT+reserve<=105.0f));
        if(off<=ONEBOX_TARGET_L/2L && runway_ok && TAA_Start(&arc_approach,&approach)){
            /* Reuse the saved side-landmark calibration for arc approach,
             * while retaining TAA's stricter yaw/spatial gates. */
            if(lc_path_active){
                const LC_SideConfig *cal=cfg.dir>0?&lc_cfg.left:&lc_cfg.right;
                if(cal->enabled){
                    if(cfg.dir>0)arc_approach.lc_cfg.left=*cal;
                    else arc_approach.lc_cfg.right=*cal;
                    arc_approach.lc_cfg.t_delay_s=lc_cfg.t_delay_s;
                }
            }
            if(steps==0U && !returning)arc_approach.lc_cfg.w_gate_mm=60.0f;
            arc_cfg=cfg;
            arc_dir=heading;
            arc_origin_counts=seg_last_center_counts;
            arc_scan=0U;
            arc_side_open_samples=0U;
            arc_defer_logged=0U;
            arc_entry_lat_mm=0.0f;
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
            if(is_smooth_mode() && i>steps && smooth_entry_step[i])break;
            if(!Maze_CanMove(&grid,x,y,dir,MAZE_FLOOD_VERIFIED)){
                fail("FAST_ROUTE_MISMATCH");return 0U;
            }
            x=(uint8_t)(x+dx[dir]);y=(uint8_t)(y+dy[dir]);cells++;
        }
        if(!cells){fail("FAST_ROUTE_MISMATCH");return 0U;}
        uint8_t next_h=(steps+cells<leg_limit)?fast_route[steps+cells]:dir;
        uint8_t diff=(uint8_t)((next_h+4U-dir)&3U);
        float fast_mm_s=(float)fast_pps/TURN_ARC_COUNTS_PER_MM;
        uint8_t will_turn=(uint8_t)((arc_chain_count<MAX_CHAIN_ARCS ||
                                    (isfinite(arc_chain_residual_mm) && arc_chain_residual_mm<=ARC_CHAIN_RESIDUAL_LIMIT_MM &&
                                     Maze_CanMove(&grid,x,y,next_h,MAZE_FLOOD_VERIFIED))) &&
                                    steps+cells+1U<=MAX_STEPS && steps+cells<leg_limit &&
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
        BT_Printf("MAZE,ARC_CFG,kind=%u,speed10=%lu,w10=%lu,alpha=%lu,entry10=%lu,exit10=%lu,akp100=%lu,gkp100=%lu,hkp100=%lu,pwm=%u,measured_brake=%u\r\n",
                  arc_cfg.kind,(unsigned long)lroundf(arc_cfg.speed_mm_s*10.0f),(unsigned long)lroundf(arc_cfg.max_w_dps*10.0f),
                  (unsigned long)lroundf(arc_cfg.alpha_dps2),(unsigned long)lroundf(arc_cfg.entry_mm*10.0f),
                  (unsigned long)lroundf(arc_cfg.exit_mm*10.0f),(unsigned long)lroundf(arc_cfg.angle_kp*100.0f),
                  (unsigned long)lroundf(arc_cfg.gyro_rate_kp*100.0f),(unsigned long)lroundf(arc_cfg.heading_kp*100.0f),
                  arc_cfg.max_pwm,arc_cfg.measured_brake);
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
static uint8_t pick_side_align_wall(uint8_t mask){
    uint8_t left_d=(uint8_t)((dir+3U)&3U),right_d=(uint8_t)((dir+1U)&3U);
    uint8_t has_l=(uint8_t)((grid.known[py][px]&grid.walls[py][px]&(1U<<left_d))!=0U);
    uint8_t has_r=(uint8_t)((grid.known[py][px]&grid.walls[py][px]&(1U<<right_d))!=0U);
    /* Explore mode has a fresh sensor mask; do not trust a stale mapped wall. */
    if(mode==2U){has_l=(uint8_t)(has_l && (mask&1U));has_r=(uint8_t)(has_r && (mask&2U));}
    if(next_dir==left_d && has_l)return left_d;
    if(next_dir==right_d && has_r)return right_d;
    if(has_l)return left_d;
    if(has_r)return right_d;
    return 0xFFU;
}
static void dispatch_cell_action(uint8_t from_phase,uint8_t mask,uint32_t now){
    arc_chain_count=0U;arc_chain_residual_mm=0.0f;
    if(endpoint_align_req || (mode==2U && next_dir==((dir+2U)&3U))){
        endpoint_align_req=0U;
        if((mask&4U) || next_dir!=dir){
            uint8_t sw=side_verify_skip_step==steps?0xFFU:pick_side_align_wall(mask);
            if(sw!=0xFFU){
                side_align_final=next_dir;
                side_align_dir=sw;
                next_dir=sw;
            }
        }
    }
    if((mask&4U) && (finish_after_turn || next_dir!=dir) &&
       !(prealign_step==steps && prealign_dir==dir)){
        if(begin_motion(from_phase,ALIGN,dir,now))BT_Printf("MAZE,SEG,kind=ALIGN,x=%u,y=%u,dir=%u\r\n",px,py,dir);
    }else if(next_dir!=dir){
        if(begin_motion(from_phase,PIVOT,next_dir,now))BT_Printf("MAZE,SEG,kind=PIVOT,x=%u,y=%u,dir=%u,target=%u\r\n",px,py,dir,next_dir);
    }else if(finish_after_turn)set_wait(from_phase,COMPLETE,now);
    else set_wait(from_phase,PREMOVE,now);
}
/* Reflectance from a very close front wall contaminates side ADCs.
 * Do not publish/update ANY edge until front alignment and a fresh 5-scan vote. */
static uint8_t prealign_before_map(uint32_t now,const IR_WallSnapshot *s){
    if(mode!=2U || !(obs_mask&4U))return 0U;
    uint16_t fl=s->ema10_adc[IR_WALL_L90],fr=s->ema10_adc[IR_WALL_R90];
    uint8_t near=(fl>=(uint32_t)fa_ref.l90*13U/10U && fr>=(uint32_t)fa_ref.r90*13U/10U) ||
                 fl>=3900U || fr>=3900U;
    if(!near || !front_wall_visible(fl,fr))return 0U;
    if(prealign_step==steps && prealign_dir==dir){fail("MAP_ALIGN_NEAR");return 1U;}
    prealign_pending=1U;
    BT_Printf("MAZE,MAP_PREALIGN,x=%u,y=%u,dir=%u,l0=%u,r0=%u,l90=%u,r90=%u\r\n",
              px,py,dir,s->ema10_adc[IR_WALL_L0],s->ema10_adc[IR_WALL_R0],fl,fr);
    if(begin_motion(OBSERVE,ALIGN,dir,now))BT_Printf("MAZE,SEG,kind=ALIGN,x=%u,y=%u,dir=%u\r\n",px,py,dir);
    return 1U;
}

/* A map wall is only a candidate for optional side alignment. After pivot,
 * wait with motors locked for five fresh consistent front observations. */
static void side_verify_service(uint32_t now){
    IR_WallSnapshot s;
    if(now-phase_ms>OBS_TIMEOUT){fail("SIDE_WALL_AMBIGUOUS");return;}
    if(now-phase_ms<15U || !stopped() || Control_GetWallIRSnapshot(&s)!=IR_WALL_VALID || s.scan_count==last_scan)return;
    last_scan=s.scan_count;
    int mask=sense(&s);
    if(mask<0){obs_n=0U;return;}
    uint16_t fl=s.ema10_adc[IR_WALL_L90],fr=s.ema10_adc[IR_WALL_R90];
    uint8_t front=(uint8_t)(mask&4U);
    if((front!=0U)!=front_wall_visible(fl,fr)){obs_n=0U;return;}
    if(!obs_n || obs_mask!=front){obs_mask=front;obs_n=1U;}
    else if(obs_n<5U)obs_n++;
    if(obs_n<5U)return;
    BT_Printf("MAZE,SIDE_ALIGN_VERIFY,x=%u,y=%u,dir=%u,wall=%u,l90=%u,r90=%u\r\n",
              px,py,dir,front?1U:0U,fl,fr);
    if(front){
        if(begin_motion(SIDE_VERIFY,ALIGN,dir,now))BT_Printf("MAZE,SEG,kind=ALIGN,x=%u,y=%u,dir=%u\r\n",px,py,dir);
        return;
    }
    /* Fixed maze borders cannot be revised. Fast routes must not silently
     * change a verified route while running; stop and explore again. */
    int nx=px+dx[dir],ny=py+dy[dir];
    if(mode!=2U || nx<0 || ny<0 || nx>=grid.size || ny>=grid.size){fail("MAP_FRONT_MISMATCH");return;}
    if(!put_wall_at(px,py,dir,0U,1U)){fail("MAP_CONFLICT");return;}
    side_verify_skip_step=steps;
    set_wait(SIDE_VERIFY,OBSERVE,now);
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
    }else if(!update_and_flood(px,py,obs_mask,1U))return;
    dispatch_cell_action(OBSERVE,obs_mask,now);
}
static uint8_t try_smooth_path(void){
    if(!is_smooth_mode() || !smooth_entry_step[steps])return 0U;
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
#ifdef MAZE_DIAG_CONTROLLER
    db_reset_leg();
#endif
    path_front_near=0U;path_scan=0U;
#if defined(USE_MPROF_CONTROLLER)
                path_lc_reset();
#endif
    if(begin_motion(PREMOVE,SMOOTH_PATH,dir,millis())){
        BT_Printf("MAZE,PATH,legs=%u,cells=%u,x=%u,y=%u,dir=%u\r\n",
                  path.count,path.cells,path.x,path.y,path.dir);
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
        BT_Printf("MAZE,PATH_CFG,law=SHARED_MPROF_PATH_V1,method=2,variant=2,hkp100=%ld,gkd100=%ld,cap=%ld,measured_brake=1\r\n",
                  (long)lroundf(PATH_MPROF_HEADING_KP*100.0f),(long)lroundf(PATH_MPROF_GYRO_KD*100.0f),(long)lroundf(PATH_MPROF_STEER_CAP_PPS));
        for(unsigned i=0;i<path.count;i++){
            const MazePathLeg *leg=&path.legs[i];
            BT_Printf("MAZE,PATH_PLAN,leg=%u,kind=%u,heading45=%u,turn=%d,len100=%ld,speed100=%ld,x100=%ld,y100=%ld\r\n",
                i,leg->kind,leg->heading,leg->turn,(long)lroundf(leg->length_mm*100),
                (long)lroundf(leg->speed_mm_s*100),(long)lroundf(leg->x*100),(long)lroundf(leg->y*100));
        }
#endif
    }
    return 1U;
}
static void report_path(void){
    if(smooth_flyin_pending){
        smooth_flyin_pending=0U;
        BT_Printf("MAZE,SEG_DONE,kind=STRAIGHT_FLY,steps=%u,x=%u,y=%u\r\n",steps,px,py);
        BT_Printf("MAZE,POSE,x=%u,y=%u,dir=%u\r\n",px,py,dir);
        BT_Printf("MAZE,PATH,legs=%u,cells=%u,x=%u,y=%u,dir=%u\r\n",
                  path.count,path.cells,path.x,path.y,path.dir);
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
        BT_Printf("MAZE,PATH_CFG,law=SHARED_MPROF_PATH_V1,method=2,variant=2,hkp100=%ld,gkd100=%ld,cap=%ld,measured_brake=1\r\n",
                  (long)lroundf(PATH_MPROF_HEADING_KP*100.0f),(long)lroundf(PATH_MPROF_GYRO_KD*100.0f),(long)lroundf(PATH_MPROF_STEER_CAP_PPS));
        for(unsigned i=0;i<path.count;i++){
            const MazePathLeg *lg=&path.legs[i];
            BT_Printf("MAZE,PATH_PLAN,leg=%u,kind=%u,heading45=%u,turn=%d,len100=%ld,speed100=%ld,x100=%ld,y100=%ld\r\n",
                i,lg->kind,lg->heading,lg->turn,(long)lroundf(lg->length_mm*100),
                (long)lroundf(lg->speed_mm_s*100),(long)lroundf(lg->x*100),(long)lroundf(lg->y*100));
        }
#endif
        if(path.legs[0].kind!=MAZE_PATH_STRAIGHT){
            BT_Printf("MAZE,SEG,kind=ARC,preset=%s,heading45=%u,turn=%d,speed10=%ld\r\n",
                      TurnArc_KindName(path.legs[0].kind),path.legs[0].heading,path.legs[0].turn,(long)lroundf(path.legs[0].speed_mm_s*10.0f));
        }
    }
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
/* Completed-job diagnostics, separate from live out.ir_valid (cleared at Begin). */
static struct {
    uint32_t ms,seq,log,last_sent,job_ms;
    uint32_t warm,phase,offset,residual,edge,saturated,jump;
    uint16_t adc[4],sample_adc[4];
    float s,phi,origin,delta,pm,om,res,ir,ey,innovation,cross,heading;
    float sample_cross,sample_heading,prev_origin;
    uint8_t reject,valid,ready,have_origin;
} shadow_q;
static void shadow_service(uint32_t now){
    now=millis();
    uint32_t p=irq_lock();
    uint8_t active=(is_smooth_mode() && phase==SMOOTH_PATH && path_leg<path.count &&
        path.legs[path_leg].kind==MAZE_PATH_STRAIGHT && (path.legs[path_leg].heading&1U));
    uint8_t leg=path_leg;
    float s=path_distance;
    float h=active?DriveHeading_WrapDeg(yaw-(north_yaw-path.legs[leg].heading*45.0f)):0.0f;
    /* Snapshot only inside IRQ lock. Compute diagnostics at measurement capture. */
    float dx=active?path.legs[leg].x-path_x:0.0f,dy=active?path.legs[leg].y-path_y:0.0f;
    uint8_t heading45=active?path.legs[leg].heading:0U;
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
        memset(&shadow_q,0,sizeof shadow_q);shadow_q.log=now;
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
    if(shadow_q.seq!=shadow_q.last_sent && now-shadow_q.log>=100U){
        shadow_q.log=now;
        char line[400];
        int n=snprintf(line,sizeof line,
            "MAZE,DIAG_QUALITY,ms=%lu,leg=%u,job=%lu,s100=%ld,l0=%u,r0=%u,l45=%u,r45=%u,phi100=%ld,origin100=%ld,jump100=%ld,pm1000=%ld,om1000=%ld,res1000=%ld,ir100=%ld,ey100=%ld,innov100=%ld,cross100=%ld,yawerr100=%ld,ready=%u,valid=%u,rej=%u,warm=%lu,phase=%lu,offset=%lu,residual=%lu,edge=%lu,sat=%lu,jumps=%lu,ok=%lu,locked_jobs=%lu,disabled=%u\r\n",
            (unsigned long)shadow_q.ms,leg,(unsigned long)shadow_q.seq,(long)lroundf(shadow_q.s*100),
            shadow_q.adc[0],shadow_q.adc[1],shadow_q.adc[2],shadow_q.adc[3],
            (long)lroundf(shadow_q.phi*100),(long)lroundf(shadow_q.origin*100),(long)lroundf(shadow_q.delta*100),
            (long)lroundf(shadow_q.pm*1000),(long)lroundf(shadow_q.om*1000),(long)lroundf(shadow_q.res*1000),
            (long)lroundf(shadow_q.ir*100),(long)lroundf(shadow_q.ey*100),(long)lroundf(shadow_q.innovation*100),
            (long)lroundf(shadow_q.cross*100),(long)lroundf(shadow_q.heading*100),
            shadow_q.ready,shadow_q.valid,shadow_q.reject,(unsigned long)shadow_q.warm,(unsigned long)shadow_q.phase,
            (unsigned long)shadow_q.offset,(unsigned long)shadow_q.residual,(unsigned long)shadow_q.edge,
            (unsigned long)shadow_q.saturated,(unsigned long)shadow_q.jump,(unsigned long)shadow_valid_jobs,(unsigned long)shadow_ready_jobs,shadow_disabled);
        if(n>0 && n<(int)sizeof line && BT_TrySendData((const uint8_t*)line,(uint16_t)n))shadow_q.last_sent=shadow_q.seq;
        else shadow_drops++;
        return;
    }
    if(shadow_disabled)return;
    if(shadow.job_stage){
        uint8_t stage=shadow.job_stage;
        uint32_t guard=irq_lock();
        uint32_t irq0=Control_ShadowIrqUs(),t=micros();
        irq_unlock(guard);
        float prior=shadow.out.estimate_mm;
        uint8_t finished=DiagFusion_Work(&shadow,&DiagLut_Fomex);
        guard=irq_lock();
        uint32_t us=micros()-t,irq=Control_ShadowIrqUs()-irq0;
        irq_unlock(guard);
        uint32_t cpu=us>irq?us-irq:0U;
        if(us>shadow_max_us){shadow_max_us=us;shadow_peak_stage=stage;}
        if(cpu>shadow_cpu_us)shadow_cpu_us=cpu;
        if(irq>shadow_irq_max)shadow_irq_max=irq;
        if(stage<=5U && cpu>shadow_stage_us[stage])shadow_stage_us[stage]=cpu;
        if(finished){
            uint32_t job=micros()-shadow_job_us;if(job>shadow_job_max_us)shadow_job_max_us=job;
            shadow_jobs++;shadow_ready_jobs+=shadow.out.phase_ready;shadow_valid_jobs+=shadow.out.ir_valid;
            const DiagFusionOutput *o=&shadow.out;
            shadow_q.seq=shadow_jobs;shadow_q.ms=shadow_q.job_ms;shadow_q.s=shadow.job_s;
            memcpy(shadow_q.adc,shadow_q.sample_adc,sizeof shadow_q.adc);
            shadow_q.phi=shadow.job_phase;
            float origin=shadow.job_phase-shadow.job_s;
            origin-=DIAG_PERIOD_MM*floorf(origin/DIAG_PERIOD_MM);
            shadow_q.delta=0;
            if(shadow_q.have_origin && o->phase_ready){
                float d=origin-shadow_q.prev_origin;
                d-=DIAG_PERIOD_MM*floorf(d/DIAG_PERIOD_MM+0.5f);
                shadow_q.delta=d;if(fabsf(d)>12.0f)shadow_q.jump++;
            }
            if(o->phase_ready){shadow_q.prev_origin=origin;shadow_q.have_origin=1;}
            shadow_q.origin=origin;shadow_q.pm=o->phase_margin;shadow_q.om=o->offset_margin;shadow_q.res=o->residual;
            shadow_q.ir=o->ir_mm;shadow_q.ey=o->estimate_mm;
            shadow_q.innovation=o->ir_mm+shadow.motion_total-shadow.job_motion-prior;
            shadow_q.cross=shadow_q.sample_cross;shadow_q.heading=shadow_q.sample_heading;
            shadow_q.ready=o->phase_ready;shadow_q.valid=o->ir_valid;
            uint8_t rej=0;
            if(shadow.job_s-shadow.s0<40.0f){rej|=1U;shadow_q.warm++;}
            if(o->phase_margin<0.03f){rej|=2U;shadow_q.phase++;}
            if(o->offset_margin<0.10f){rej|=4U;shadow_q.offset++;}
            if(o->residual>3.0f){rej|=8U;shadow_q.residual++;}
            if(fabsf(o->ir_mm)>=9.99f){rej|=16U;shadow_q.edge++;} /* diagnostic only */
            shadow_q.reject=rej;
        }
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
        if(DiagFusion_Begin(&shadow,s,a)){
            memcpy(shadow_q.sample_adc,a,sizeof a);
            float hd=heading45*45.0f*PATH_RAD;
            shadow_q.sample_cross=dy*sinf(hd)-dx*cosf(hd);shadow_q.sample_heading=h;
            shadow_q.job_ms=now-start;
        }else shadow_q.saturated++;
    }
}
#endif

#ifdef MAZE_DIAG_CONTROLLER
static void db_telemetry(uint32_t now){
    if(now-db_log<50U && phase!=FAILED && phase!=COMPLETE)return;
    db_log=now;
    uint32_t p=irq_lock();
    DB_Event events[2]={db_event[0],db_event[1]};
    db_event[0].pending=db_event[1].pending=0;
    uint8_t leg=path_leg,active=phase==SMOOTH_PATH && leg<path.count &&
        path.legs[leg].kind==MAZE_PATH_STRAIGHT && (path.legs[leg].heading&1U);
    DB_Output o=db_out;
    DB_RecoveryOutput rec=db_rec_out;
    float s=path_distance,x=path_x,y=path_y,h=path_prev_heading,cum=db_cumulative;
    float hd=active?path.legs[leg].heading*45.0f:0;
    float ex=active?path.legs[leg].x-x:0,ey=active?path.legs[leg].y-y:0;
    float rl=db_ref_l,rr=db_ref_r,steer=db_steer,hs=db_heading_steer;
    uint8_t resume=db_resume_ramp && rec.speed_scale>=1.0f;
    float corridor=db_corridor_scale;
    uint32_t drops=db_event_drops;irq_unlock(p);
    for(unsigned i=0;i<2;i++)if(events[i].pending){
        DB_Event *e=&events[i];
        BT_Printf("MAZE,DB_POST,b=%u,leg=%u,side=%u,i=%u,j=%u,iso=%u,unique=%u,edge100=%ld,peak100=%ld,peak=%u,width100=%ld,err100=%ld,apply100=%ld,cum100=%ld,lat100=%ld\r\n",
            MAZE_DIAG_METHOD,e->leg,i,e->i,e->j,e->isolated,e->unique,(long)lroundf(e->edge*100),
            (long)lroundf(e->peak_s*100),e->peak,(long)lroundf(e->width*100),(long)lroundf(e->error*100),
            (long)lroundf(e->applied*100),(long)lroundf(e->cum*100),(long)lroundf(e->lat*100));
    }
    if(!active)return;
    float fx=sinf(hd*PATH_RAD),fy=cosf(hd*PATH_RAD);
    char line[560];
    int n=snprintf(line,sizeof line,"MAZE,DB_SAMPLE,b=%u,ms=%lu,leg=%u,s100=%ld,cross100=%ld,yawerr100=%ld,rem100=%ld,diagpps=%ld,sidepps=%ld,frontpps=%ld,irpps=%ld,headingpps=%ld,steerpps=%ld,ref_l=%ld,ref_r=%ld,scale100=%ld,dmask=%u,smask=%u,fmask=%u,conflict=%u,cuepps=%ld,priority=%u,entry_blocked=%u,recovery=%u,rec_block=%u,rec_corr100=%ld,cum100=%ld,edrops=%lu,hold_dir=%d,resume_ramp=%u,corridor100=%ld\r\n",
        MAZE_DIAG_METHOD,(unsigned long)(now-started),leg,(long)lroundf(s*100),
        (long)lroundf((ey*fx-ex*fy)*100),(long)lroundf(DriveHeading_WrapDeg(h-hd)*100),
        (long)lroundf((ex*fx+ey*fy)*100),(long)lroundf(o.diag_pps),(long)lroundf(o.side_pps),
        (long)lroundf(o.front_pps),(long)lroundf(o.steer_pps),(long)lroundf(hs),(long)lroundf(steer),
        (long)lroundf(rl),(long)lroundf(rr),(long)lroundf(rec.speed_scale*100),
        o.diag_mask,o.side_mask,o.front_mask,o.conflict,(long)lroundf(o.cue_pps),o.priority,o.entry_blocked,rec.mode,rec.blocked,(long)lroundf(rec.correction_deg*100),(long)lroundf(cum*100),(unsigned long)drops,o.hold_dir,resume,(long)lroundf(corridor*100));
    if(n<=0 || n>=(int)sizeof line || !BT_TrySendData((const uint8_t*)line,(uint16_t)n))log_drops++;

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
    uint8_t pending=lc_pending;LC_StepResult ev=lc_event;int32_t cum=lc_cum100;lc_pending=0U;irq_unlock(p);
    char line[320];
    int n=snprintf(line,sizeof line,"MAZE_CSV,ms=%lu,mode=%u,st=%u,x=%u,y=%u,dir=%u,l0=%u,r0=%u,l90=%u,r90=%u,wl=%u,wr=%u,wf=%u,dl=%ld,dr=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,yaw_cd=%ld,gz_cd=%ld,target=%ld,l45=%u,r45=%u\r\n",
        (unsigned long)(now-started),mode,st,px,py,dir,v.ema10_adc[IR_WALL_L0],v.ema10_adc[IR_WALL_R0],v.ema10_adc[IR_WALL_L90],v.ema10_adc[IR_WALL_R90],
        v.ema10_adc[IR_WALL_L0]>=side_wall_on(ir_cal.wall_on_l0,ir_cal.wall_off_l0),
        v.ema10_adc[IR_WALL_R0]>=side_wall_on(ir_cal.wall_on_r0,ir_cal.wall_off_r0),
        v.ema10_adc[IR_WALL_L90]>=fa_ref.wall_on_l90 && v.ema10_adc[IR_WALL_R90]>=fa_ref.wall_on_r90,
        (long)l,(long)r,(long)Encoder_GetLeftSpeedPPS(),(long)Encoder_GetRightSpeedPPS(),pl,pr,(long)lroundf(a*100.0f),(long)lroundf(g*100.0f),(long)t,
        v.ema10_adc[IR_WALL_L45],v.ema10_adc[IR_WALL_R45]);
    if(n<=0 || n>=(int)sizeof line || !BT_TrySendData((const uint8_t*)line,(uint16_t)n))log_drops++;
#if defined(MAZE_MPROF_DEBUG)
    maze_debug_live();
#endif
    if(pending && ev.correction_valid)BT_Printf("MAZE,LC,step=%u,edge=%u,side=%u,cell=%ld,dx100=%ld,cum100=%ld\r\n",steps,(unsigned)ev.edge_kind,(unsigned)ev.side_used,(long)ev.cell_index,(long)lroundf(ev.dx_err_mm*100.0f),(long)cum);
    else if(pending)BT_Printf("MAZE,LC_REJECT,step=%u,reason=%u,cell=%ld,x100=%ld,l=%u,r=%u\r\n",
        steps,(unsigned)ev.rejected_reason,(long)ev.cell_index,(long)lroundf(ev.x_est_before_mm*100.0f),
        ev.left_signal,ev.right_signal);
}
static void countdown(uint32_t now){
    if((int32_t)(now-phase_ms)<0L)return;
    uint32_t elapsed=now-phase_ms;IR_WallSnapshot s;float a,g;
    uint32_t duration=(uint32_t)countdown_seconds*1000U;
    if(elapsed<duration){
        if(local_state==LOCAL_RUN){
            static const uint16_t half_period[]={250U,125U,83U,50U};
            Board_StatusLed(((elapsed%500U)/half_period[elapsed/500U])%2U==0U);
        }else Board_StatusLed((uint8_t)((elapsed/(elapsed<2000U?100U:50U))&1U));
        uint8_t seconds=(uint8_t)(countdown_seconds-elapsed/1000U);
        if(seconds!=last_countdown){last_countdown=seconds;BT_Printf("MAZE,COUNTDOWN,seconds=%u\r\n",seconds);}
    }
    if(elapsed<duration-1000U)return;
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
    if(elapsed<duration)return;
    if(local_state==LOCAL_RUN && s.ema10_adc[IR_WALL_L90]>local_hand_threshold){fail("HAND_NOT_CLEAR");return;}
    if((!saved_l || !saved_r) && center_n>=35U && center_max_l-center_min_l<=80U && center_max_r-center_min_r<=80U){
        center_l=(uint16_t)(center_sum_l/center_n);center_r=(uint16_t)(center_sum_r/center_n);
    }
    if(!center_l || !center_r){fail("NEED_CENTERED_START");return;}
    north_yaw=a;Board_StatusLed(1U);started=now;last_log=now;
#if defined(MAZE_MPROF_DEBUG)
    maze_debug_reset();
#endif
    BT_Printf("MAZE,START,mode=%u,size=%u,end_mode=%u,speed_pps=%u,pwm_max=%u,pwm_reserve=%u,pivot_pwm_max=%u,gx1=%u,gy1=%u,gx2=%u,gy2=%u,lr=%u,rr=%u,fast_pps=%u,arc_safe_pps=%u,arc_speed10=%u,recheck=%u\r\n",
       mode,grid.size,grid.end_mode,dw_cfg.speed_pps,(unsigned)wheel_cfg.max_pwm,(unsigned)SLOW_STEER_RESERVE_PWM,(unsigned)SLOW_PIVOT_PWM,grid.gx1,grid.gy1,grid.gx2,grid.gy2,center_l,center_r,fast_pps,(unsigned)MAZE_ARC_WHEEL_SAFE_PPS,(unsigned)lroundf(MAZE_ARC_SPEED_MM_S*10.0f),slow_recheck);
    /* Logger starts per-run file on MAZE,START, so report the actual flash
     * state here as well as in the pre-countdown calibration check. */
    BT_Printf("MAZE,LC_CONFIG,src=%s,status=%u,enabled=%u,lt_fall=%u,rt_fall=%u\r\n",
              lc_active?"FLASH":"DISABLED",(unsigned)lc_flash_status,lc_active,
              lc_cfg.left.t_fall,lc_cfg.right.t_fall);
    BT_Printf("MAZE,LC_PATH_CONFIG,enabled=%u,taa_cal=%u,grid_reanchor=%u\r\n",lc_path_active,lc_path_active,lc_active);
#if defined(USE_MPROF_CONTROLLER)
    BT_Printf("MAZE,STRAIGHT_CFG,law=SHARED_MPROF_V1,profile=%u,cap=%ld,speed_pps=%u,ramp_ms=%u,planned_ramp_ms=%u,accel_pps2=%lu,decel_pps2=%lu\r\n",
              maze_straight_profile,(long)lroundf(StraightMotion_ProfileCap(&dw_cfg,maze_straight_profile)),dw_cfg.speed_pps,
              StraightMotion_RampMs(maze_straight_profile,0U),StraightMotion_RampMs(maze_straight_profile,1U),
              (unsigned long)StraightMotion_AccelPps2(maze_straight_profile),(unsigned long)StraightMotion_DecelPps2(maze_straight_profile));
    BT_Printf("MAZE,FA_CFG,law=SHARED_MPROF_V1,kp_d100=%ld,ki_d100=%ld,kd_d100=%ld,kp_y100=%ld,kd_y100=%ld,kg100=%ld,max_pps=%u,max_pwm=%u,hold=0\r\n",
              (long)lroundf(fa_cfg.kp_dist*100.0f),(long)lroundf(fa_cfg.ki_dist*100.0f),
              (long)lroundf(fa_cfg.kd_dist*100.0f),(long)lroundf(fa_cfg.kp_yaw*100.0f),
              (long)lroundf(fa_cfg.kd_yaw*100.0f),(long)lroundf(fa_cfg.kg*100.0f),fa_cfg.max_pps,fa_cfg.max_pwm);
    BT_Printf("MAZE,PIVOT_CFG,law=SHARED_MPROF_V1,yaw_tol_cd=%u,gz_tol=%u,settle=%u,pwm=%u\r\n",
              (unsigned)lroundf(PIVOT_MPROF_ANGLE_TOL_DEG*100.0f),(unsigned)PIVOT_MPROF_GYRO_TOL_DPS,
              PIVOT_MPROF_SETTLE_TICKS,(unsigned)PIVOT_MPROF_PWM_CAP);
#endif
#ifdef MAZE_DIAG_CONTROLLER
    if(is_smooth_mode())BT_Printf("MAZE,DB_CONFIG,b=%u,schema=%u,speed_pps=%u,diag_l=%u,diag_r=%u,side_l=%u,side_r=%u,front_l=%u,front_r=%u,post_cal=%u,post_l_on=%u,post_r_on=%u,post_l_off=%u,post_r_off=%u\r\n",
        MAZE_DIAG_METHOD,DB_SCHEMA,fast_pps,DB_DIAG_L_ON,DB_DIAG_R_ON,DB_SIDE_L_ON,DB_SIDE_R_ON,
#ifdef MAZE_DIAG_SHARED
        DB_DIAG_TEST_FRONT_ON,DB_DIAG_TEST_FRONT_ON,
#else
        DB_FRONT_L_ON,DB_FRONT_R_ON,
#endif
        DB_POST_CAL_VALID,DB_POST_L_ON,DB_POST_R_ON,DB_POST_L_OFF,DB_POST_R_OFF);
#endif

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
    hand_state=0U;start_with_trigger(m,mpu,resources,now,other_busy,"HAND",3U,0U);
}
/* Require a clear sample after PA0, then a sustained threshold crossing on
 * fresh scans. A noisy sample or stale IR must not arm motor motion. */
static uint8_t local_hand_detect(const IR_WallSnapshot *s,uint32_t now){
    if(s->scan_count==local_hand_scan)return 0U;
    local_hand_scan=s->scan_count;
    if(s->ema10_adc[IR_WALL_L90]<=local_hand_threshold){
        local_hand_ready=1U;
        local_hand_timing=local_hand_samples=0U;
        return 0U;
    }
    if(!local_hand_ready)return 0U;
    if(!local_hand_timing){
        local_hand_timing=local_hand_samples=1U;
        local_hand_ms=now;
        return 0U;
    }
    if(local_hand_samples<3U)local_hand_samples++;
    return local_hand_samples>=3U && now-local_hand_ms>=LOCAL_HAND_STABLE_MS;
}
static void local_hand_service(const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    IR_WallSnapshot s;
    if(m->raw_pressed || m->stable_pressed || Board_ButtonPressed() || other_busy ||
       frame_active || Control_GetWallIRSnapshot(&s)!=IR_WALL_VALID){
        local_reset_hand();
        return;
    }
    if(!local_hand_detect(&s,now))return;
    BT_Printf("MAZE,LOCAL_HAND,l90=%u,threshold=%u\r\n",s.ema10_adc[IR_WALL_L90],local_hand_threshold);
    local_error=0;
    local_start_attempt=1U;
    start_with_trigger(m,mpu,resources,now,other_busy,"PA0_L90",LOCAL_COUNTDOWN_SEC,0U);
    local_start_attempt=0U;
    if(MazeRun_Busy())local_state=LOCAL_RUN;
    else{
        /* Keep the chosen mode frozen; require a new clear-to-hand gesture. */
        local_reset_hand();
        local_led_ms=now;
    }
}
static void drain_events(void){
    static const char *const arc_reasons[]={
        "OK","LIMIT_MM","DECIDED","TAA_WAIT","SPEED_LOW","SPEED_HIGH","GZ_HIGH","YAW_ERR","FRONT_WALL","TAA_CELL_NZ","DEFER_SPEED_HIGH","TURN_SIDE_CLOSED"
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
            unsigned edge=(unsigned)(e.d & 0x03U);
            unsigned lc_rej=(unsigned)((e.d >> 2) & 0x0FU);
            unsigned seen_w=(unsigned)((e.d >> 6) & 0x01U);
            n=snprintf(line,sizeof line,
                "MAZE,ARC_DECISION,ms=%lu,x=%u,y=%u,dir=%u,ok=%u,reason=%s,taa_st=%u,edge=%u,lc_rej=%u,seen_w=%u,dist10=%ld,speed10=%ld,gz10=%ld,yaw_err10=%ld\r\n",
                (unsigned long)e.ms,e.x,e.y,e.dir,e.a,rs,e.c,edge,lc_rej,seen_w,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
        }else if(e.type==EV_ARC_EXIT){
            n=snprintf(line,sizeof line,
                "MAZE,ARC_EXIT,ms=%lu,x=%u,y=%u,dir=%u,ok=%u,tdir=%u,fwd10=%ld,out10=%ld,yaw_err10=%ld,gz10=%ld,lat10=%d,exit_reason=%u,warn=%u\r\n",
                (unsigned long)e.ms,e.x,e.y,e.dir,e.a,e.c,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4,(int)(int8_t)e.b,(unsigned)(e.d&0x7FU),(unsigned)(e.d>>7));
        }else if(e.type==EV_PATH_ARC_EXIT){
            n=snprintf(line,sizeof line,"MAZE,PATH_ARC_EXIT,ms=%lu,leg=%u,kind=%u,exit_reason=%u,settle=%u,dx100=%ld,dy100=%ld,err_cd=%ld,s100=%ld\r\n",
                (unsigned long)e.ms,e.a,e.b,e.c,e.d,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
        }else if(e.type==EV_PATH_LC){
            n=snprintf(line,sizeof line,"MAZE,PATH_LC,ms=%lu,leg=%u,edge=%u,side=%u,reason=%u,raw100=%ld,applied100=%ld,budget100=%ld,cell=%ld\r\n",
                (unsigned long)e.ms,e.a,e.b,e.c,e.d,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
        }else if(e.type==EV_PATH_RUN_ADAPT){
            n=snprintf(line,sizeof line,"MAZE,PATH_RUN_ADAPT,ms=%lu,leg=%u,exit=%u,ok=%u,nominal100=%ld,cmd100=%ld,remaining100=%ld,lc100=%ld\r\n",
                (unsigned long)e.ms,e.a,e.b,e.c,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
        }else if(e.type==EV_FRONT_EXIT){
            n=snprintf(line,sizeof line,"MAZE,FRONT_EXIT,ms=%lu,x=%u,y=%u,dir=%u,path=%u,axis=%u,ok=%u,reason=%u,expected100=%ld,meas100=%ld,delta100=%ld,exit100=%ld\r\n",
                (unsigned long)e.ms,e.x,e.y,e.dir,e.a,e.b,e.c,e.d,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
        }else if(e.type==EV_LC_GATE){
            n=snprintf(line,sizeof line,"MAZE,LC_GATE,ms=%lu,leg=%u,edge=%u,side=%u,cell=%u,act100=%ld,exp100=%ld,innov100=%ld,gate100=%ld\r\n",
                (unsigned long)e.ms,e.a,e.b,e.c,e.d,(long)e.i1,(long)e.i2,(long)e.i3,(long)e.i4);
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
#if defined(USE_MPROF_CONTROLLER) && defined(MAZE_DIAG_SHARED)
    if(m4_shadow_snap.valid){
        M4ShadowSnap s;
        uint32_t p=irq_lock();
        s=m4_shadow_snap;
        m4_shadow_snap.valid=0U;
        irq_unlock(p);
        char line[256];
        int n=snprintf(line,sizeof line,
            "MAZE,M4_SHADOW,ms=%ld,leg=%u,app=%u,clr=%u,post=%u,dc100=%ld,da100=%ld,dy100=%ld,rc100=%ld,ac100=%ld,xb=%ld,yb=%ld,hb=%ld,xa=%ld,ya=%ld,ha=%ld\r\n",
            (long)s.ms,s.leg,s.applied,s.clear_ok,s.post_mask,
            (long)s.raw_dc100,(long)s.raw_da100,(long)s.raw_dy100,
            (long)s.raw_corr100,(long)s.app_corr100,
            (long)s.xb100,(long)s.yb100,(long)s.hb100,
            (long)s.xa100,(long)s.ya100,(long)s.ha100);
        if(n>0 && n<(int)sizeof line)ev_send(line,n);
    }
#endif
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
        if(sm!=armed_mode){
            armed_mode=sm;hand_state=hand_timing=0U;arm_cal_ok=0U;
            if(sm){
                BT_Printf("MAZE,ARMED,mode=%u,name=%s,size=%u,goal=%u_%u_%u_%u,end_mode=%u\r\n",sm,ModeMenu_Name(sm-1U),grid.size,grid.gx1,grid.gy1,grid.gx2,grid.gy2,grid.end_mode);
                MazeRun_Report();
                if(sm==2U && local_state==LOCAL_OFF){cal_error=load_cal();arm_cal_ok=cal_error==0;if(cal_error)reject(cal_error);}
            }
        }
        map_service(now);
        if(local_state==LOCAL_WAIT_HAND)local_hand_service(m,mpu,resources,now,other_busy);
        else if(local_state==LOCAL_OFF && sm==2U && !key_latch)hand_service(m,mpu,resources,now,other_busy);
        return;
    }
    if(sm!=mode || resources!=RES_ALL || other_busy || !Control_IsRunning())fail("RESOURCE_LOST");
    drain_events();
    if(!report_arc())return;
    uint8_t st=phase;
    if(st==COUNTDOWN){map_service(now);countdown(now);return;}
    if(st!=FAILED && st!=COMPLETE)telemetry(now);
#ifdef MAZE_DIAG_CONTROLLER
    db_telemetry(now);
#endif
#ifdef DIAG_FUSION_SHADOW
    shadow_service(now);
#endif
    if(st==SMOOTH_PATH || st==PATH_ARRIVED){
        report_path();
        if(st==PATH_ARRIVED)finish_path(now);
        return;
    }
    if(st==STRAIGHT){
        if(arc_pose_pending || smooth_flyin_pending)return;
        while(seg_reported_cells<seg_cells_done){
            seg_reported_cells++;
            int nx=px+dx[dir],ny=py+dy[dir];
            if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size){fail("POSE_INVALID");return;}
            px=(uint8_t)nx;py=(uint8_t)ny;steps++;
            early_decided=front_early_warn=front_rise_n=early_obs_n=early_mask=0U;
            front_base_sum_l=front_base_sum_r=front_base_n=0U;
            front_prev_sum=front_first_sum=0U;
            arm_arc();
            BT_Printf("MAZE,SEG_DONE,kind=STRAIGHT_CONT,steps=%u,x=%u,y=%u\r\n",steps,px,py);
        }
        if(is_fast_mode() || slow_recheck)return;
        uint32_t p=irq_lock();
        int32_t cur_pos=straight_position();
        int32_t lookahead_pos=cur_pos-seg_last_center_counts;
        uint8_t active_straight=(uint8_t)(phase==STRAIGHT && !seg_decided && seg_cells_done==seg_reported_cells);
        irq_unlock(p);
        if(!active_straight)return;
        int nx=px+dx[dir],ny=py+dy[dir];
        if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size || !Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED)){
            if(lookahead_pos>=(int32_t)((ONEBOX_TARGET_L*5L)/6L))fail("POSE_INVALID");
            return;
        }
        uint8_t must_stop=next_cell_must_stop((uint8_t)nx,(uint8_t)ny);
        if(must_stop){
            /* Known terminal/wall stop at (nx, ny): brake smoothly to center
             * and defer map observation to stationary OBSERVE. */
            p=irq_lock();
            if(seg_tentative){seg_tentative=0U;target_counts=seg_cell_end_counts;}
            irq_unlock(p);
            return;
        }
        const int32_t base_lo_counts=(int32_t)((ONEBOX_TARGET_L*10L)/180L);
        const int32_t base_hi_counts=(int32_t)((ONEBOX_TARGET_L*40L)/180L);
        const int32_t warn_lo_counts=(int32_t)((ONEBOX_TARGET_L*45L)/180L);
        const int32_t early_lo_counts=(int32_t)((ONEBOX_TARGET_L*65L)/180L);
        const int32_t early_hi_counts=(int32_t)((ONEBOX_TARGET_L*105L)/180L);
        const int32_t commit_counts=(int32_t)((ONEBOX_TARGET_L*5L)/6L); /* 150 mm */
        IR_WallSnapshot s;
        if(Control_GetWallIRSnapshot(&s)!=IR_WALL_VALID)return;
        if(s.scan_count!=early_scan && lookahead_pos>=base_lo_counts && lookahead_pos<commit_counts){
            early_scan=s.scan_count;
            uint16_t l90=s.ema10_adc[IR_WALL_L90],r90=s.ema10_adc[IR_WALL_R90];
            if(lookahead_pos<=base_hi_counts && l90<40U && r90<40U){
                front_base_sum_l+=l90;front_base_sum_r+=r90;front_base_n++;
            }
            if(!front_early_warn && lookahead_pos>=warn_lo_counts){
                uint16_t bl=ir_cal.open_l90<=30U?ir_cal.open_l90:8U;
                uint16_t br=ir_cal.open_r90<=30U?ir_cal.open_r90:8U;
                if(front_base_n>=3U){
                    uint16_t ml=(uint16_t)(front_base_sum_l/front_base_n);
                    uint16_t mr=(uint16_t)(front_base_sum_r/front_base_n);
                    if(ml>bl)bl=ml;
                    if(mr>br)br=mr;
                }
                uint16_t th_l=(uint16_t)(bl+8U<14U?14U:bl+8U);
                uint16_t th_r=(uint16_t)(br+8U<14U?14U:br+8U);
                if(l90>=55U || r90>=55U){
                    front_early_warn=1U;
                }else if(l90>=th_l && r90>=th_r){
                    uint16_t sum=(uint16_t)(l90+r90);
                    if(front_rise_n==0U){front_rise_n=1U;front_first_sum=front_prev_sum=sum;}
                    else if(sum>front_prev_sum){
                        front_prev_sum=sum;
                        if(front_rise_n<10U)front_rise_n++;
                        if(front_rise_n>=3U && (uint16_t)(sum-front_first_sum)>=6U)front_early_warn=1U;
                    }else if((uint16_t)(sum+2U)<front_prev_sum){
                        front_rise_n=0U;
                    }
                }else{
                    front_rise_n=0U;
                }
                if(front_early_warn){
                    p=irq_lock();
                    if(seg_tentative){seg_tentative=0U;target_counts=seg_cell_end_counts;}
                    irq_unlock(p);
                }
            }
            /* Stage 1 (+65..+105 mm): L45/R45 tentative speed continuation only (never commits grid). */
            if(!early_decided && !front_early_warn && lookahead_pos>=early_lo_counts && lookahead_pos<=early_hi_counts &&
               l90<25U && r90<25U){
                uint8_t m45=(uint8_t)((s.ema10_adc[IR_WALL_L45]>=24U?1U:0U)|
                                      (s.ema10_adc[IR_WALL_R45]>=24U?2U:0U));
                if(early_obs_n==0U || early_mask!=m45){early_mask=m45;early_obs_n=1U;}
                else if(early_obs_n<3U)early_obs_n++;
                if(early_obs_n>=3U){
                    uint8_t cont=predict_continue_45((uint8_t)nx,(uint8_t)ny,early_mask);
                    early_decided=1U;
                    p=irq_lock();
                    if(phase==STRAIGHT && !seg_decided && seg_cells_done==seg_reported_cells && !front_early_warn){
                        seg_tentative=cont;
                        target_counts=seg_cell_end_counts+(cont?ONEBOX_TARGET_L:0L);
                    }
                    irq_unlock(p);
                }
            }
        }
        /* Stage 2 (+150 mm = 5/6 cell): authoritative L0/R0 + L90/R90 map commit.
         * Only commit in-flight if robot is continuing or had no Stage-1 stop;
         * if already braking to stop at (nx, ny), let stationary OBSERVE map it. */
        if(lookahead_pos>=commit_counts && s.scan_count!=lookahead_scan){
            lookahead_scan=s.scan_count;
            if(front_early_warn || (early_decided && !seg_tentative) ||
               s.ema10_adc[IR_WALL_L90]>=55U || s.ema10_adc[IR_WALL_R90]>=55U){
                lookahead_obs_n=0U;
                p=irq_lock();
                if(seg_tentative){
                    seg_tentative=0U;seg_late_revoke=1U;
                    target_counts=seg_cell_end_counts;
                }
                irq_unlock(p);
            }else{
                int mask=sense(&s);
                if(mask>=0){
                    if(lookahead_obs_n==0U || lookahead_mask!=(uint8_t)mask){lookahead_mask=(uint8_t)mask;lookahead_obs_n=1U;}
                    else if(lookahead_obs_n<5U)lookahead_obs_n++;
                    if(lookahead_obs_n>=5U){
                        if(lookahead_mask&4U){
                            /* Front wall seen late: do not write side walls in-flight; brake and observe stationary. */
                            p=irq_lock();
                            seg_tentative=0U;seg_late_revoke=1U;
                            target_counts=seg_cell_end_counts;
                            irq_unlock(p);
                            return;
                        }
                        if(!update_and_flood((uint8_t)nx,(uint8_t)ny,lookahead_mask,0U))return;
                        p=irq_lock();
                        if(phase==STRAIGHT && seg_cells_done==seg_reported_cells){
                            seg_decided=1U;
                            obs_mask=lookahead_mask;
                            if(!finish_after_turn && next_dir==dir && (steps+1U)<MAX_STEPS){
                                seg_continue=1U;
                                seg_tentative=0U;
                                target_counts=seg_cell_end_counts+ONEBOX_TARGET_L;
                            }else{
                                if(seg_tentative)seg_late_revoke=1U;
                                seg_continue=0U;
                                seg_tentative=0U;
                                target_counts=seg_cell_end_counts;
                            }
                        }
                        irq_unlock(p);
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
                     (ir.ema10_adc[IR_WALL_L90]>=fa_ref.l90 && ir.ema10_adc[IR_WALL_R90]>=fa_ref.r90))?650L:
                    (seg_late_revoke?320L:CENTER_TOL_COUNTS);
        if(labs(straight_position()-seg_cell_end_counts)>tol){fail("CENTER_OVERSHOOT");return;}
        int nx=px+dx[dir],ny=py+dy[dir];
        if(nx<0 || ny<0 || nx>=grid.size || ny>=grid.size || !Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED)){fail("POSE_INVALID");return;}
        px=(uint8_t)nx;py=(uint8_t)ny;steps++;
        BT_Printf("MAZE,SEG_DONE,kind=STRAIGHT,steps=%u,x=%u,y=%u,dl=%ld,dr=%ld,target=%ld\r\n",steps,px,py,(long)dl,(long)dr,(long)seg_cell_end_counts);
        if(is_fast_mode())BT_Printf("MAZE,POSE,x=%u,y=%u,dir=%u\r\n",px,py,dir);
        /* A stopped exploration cell gets a fresh vote even if lookahead
         * already planned a turn. This can also repair a previously known edge. */
        if(seg_decided && mode!=2U)dispatch_cell_action(ARRIVED,obs_mask,now);
        else set_wait(ARRIVED,OBSERVE,now);
    }else if(st==ALIGNED){
        float a,g;
        if(!fresh_imu(run_mpu,&a,&g)){fail("IMU_STALE");return;}
        north_yaw=DriveHeading_WrapDeg(north_yaw+clampf(DriveHeading_WrapDeg(a-grid_yaw(dir)),-3.0f,3.0f));
        BT_Printf("MAZE,ALIGN_DONE,ms=%lu,x=%u,y=%u,dir=%u,yaw_cd=%ld,l90=%u,r90=%u,dl=%ld,dr=%ld,dur_ms=%lu\r\n",
            (unsigned long)(now-started),px,py,dir,(long)lroundf(a*100.0f),
            ir.ema10_adc[IR_WALL_L90],ir.ema10_adc[IR_WALL_R90],(long)dl,(long)dr,(unsigned long)(now-phase_ms));
        BT_Printf("MAZE,SEG_DONE,kind=ALIGN,x=%u,y=%u,dir=%u,yaw_cd=%ld\r\n",px,py,dir,(long)lroundf(a*100.0f));
        if(prealign_pending){
            prealign_pending=0U;prealign_step=steps;prealign_dir=dir;
            BT_Printf("MAZE,MAP_REOBSERVE,x=%u,y=%u,dir=%u\r\n",px,py,dir);
            set_wait(ALIGNED,OBSERVE,now);return;
        }
        if(next_dir!=dir){
            if(begin_motion(ALIGNED,PIVOT,next_dir,now))BT_Printf("MAZE,SEG,kind=PIVOT,x=%u,y=%u,dir=%u,target=%u\r\n",px,py,dir,next_dir);
        }else if(finish_after_turn)set_wait(ALIGNED,COMPLETE,now);
        else set_wait(ALIGNED,PREMOVE,now);
    }else if(st==TURNED){
        float a,g;if(!fresh_imu(run_mpu,&a,&g) || fabsf(DriveHeading_WrapDeg(grid_yaw(next_dir)-a))>4.0f){fail("PIVOT_TOLERANCE");return;}
        dir=next_dir;BT_Printf("MAZE,SEG_DONE,kind=PIVOT,x=%u,y=%u,dir=%u,yaw_cd=%ld\r\n",px,py,dir,(long)lroundf(a*100.0f));
        if(side_align_dir!=0xFFU && dir==side_align_dir){
            side_align_dir=0xFFU;next_dir=side_align_final;side_align_final=0xFFU;
            set_wait(TURNED,SIDE_VERIFY,now);
        }else if(finish_after_turn)set_wait(TURNED,COMPLETE,now);
        else set_wait(TURNED,PREMOVE,now);
    }else if(st==SIDE_VERIFY){
        side_verify_service(now);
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
        if(st==OBSERVE){if(!prealign_before_map(now,&s))plan_cell(now);}
        else if((obs_mask&4U) && mode==2U)set_wait(PREMOVE,OBSERVE,now);
        else if((obs_mask&4U) || !Maze_CanMove(&grid,px,py,dir,MAZE_FLOOD_VERIFIED))fail("FRONT_NOT_OPEN");
        else if(try_smooth_path())return;
        else if(begin_motion(PREMOVE,STRAIGHT,dir,now)){
            if(!prepare_straight())return;
            BT_Printf("MAZE,SEG,kind=STRAIGHT,x=%u,y=%u,dir=%u,cells=%u,base_pps=%u\r\n",px,py,dir,fast_leg_cells,dw_cfg.speed_pps);
        }
    }else if(st==COMPLETE || st==FAILED){
        Motor_LockOutputs();Board_StatusLed(0U);
        if(st==COMPLETE && !stopped()){if(now-phase_ms>1000U)fail("NOT_SETTLED");return;}
#if defined(MAZE_MPROF_DEBUG)
        if(!maze_debug_drain(now))return;
#endif
        const char *why=failure?failure:"DONE";
        if(st==COMPLETE){
            if(mode==2U){
                (void)Maze_IsOptimalConverged(&grid);if(grid.explore_runs<UINT16_MAX)grid.explore_runs++;
                if(phase==COMPLETE && save_map(&grid,resources)!=FLASH_OK)why="FLASH_SAVE";
            }
            if(phase==FAILED)why=failure;
        }
        if(is_smooth_mode() && failure && strncmp(failure,"PATH_",5)==0 && path_leg<path.count){
            const MazePathLeg *leg=&path.legs[path_leg];
            float hd=leg->heading*45.0f;
            if(leg->kind!=MAZE_PATH_STRAIGHT)hd-=TurnArc_TargetAngleDeg(leg->kind,leg->turn);
            float fx=sinf(hd*PATH_RAD),fy=cosf(hd*PATH_RAD);
            float ex=leg->x-path_x,ey=leg->y-path_y;
            BT_Printf("MAZE,PATH_FAULT,reason=%s,leg=%u,kind=%u,heading45=%u,x100=%ld,y100=%ld,cross100=%ld,heading_err100=%ld,rem100=%ld,ir_bias100=%ld,correction100=%ld,s100=%ld,gz100=%ld\r\n",
                failure,path_leg,leg->kind,leg->heading,(long)lroundf(path_x*100),(long)lroundf(path_y*100),
                (long)lroundf((ey*fx-ex*fy)*100),(long)lroundf(DriveHeading_WrapDeg(path_prev_heading-hd)*100),
                (long)lroundf((ex*fx+ey*fy)*100),(long)lroundf(path_last_ir_bias*100),(long)lroundf(path_last_correction*100),
                (long)lroundf(path_distance*100),(long)lroundf(gz*100));
            if(leg->kind!=MAZE_PATH_STRAIGHT)
                BT_Printf("MAZE,PATH_ARC_FAULT,leg=%u,phase=%u,target_cd=%ld,rel_cd=%ld,err_cd=%ld,exit_reason=%u,settle=%u,v100=%ld,w100=%ld,dx100=%ld,dy100=%ld\r\n",
                    path_leg,path_arc.phase,(long)lroundf(path_arc.target_angle_deg*100),
                    (long)lroundf(path_arc.rel_yaw_deg*100),(long)lroundf(path_arc.angle_error_deg*100),
                    path_arc.exit_reason,path_arc.terminal_settle,(long)lroundf(path_arc.v_ref_mm_s*100),
                    (long)lroundf(path_arc.w_cmd_dps*100),(long)lroundf(ex*100),(long)lroundf(ey*100));
        }
        uint32_t result_ms=now-started;
#if defined(MAZE_MPROF_DEBUG)
        result_ms=maze_dbg_result_ms;
#endif
        BT_Printf("MAZE,RESULT,reason=%s,mode=%u,ms=%lu,steps=%u,x=%u,y=%u,dir=%u,solved=%u,locked=%u,drops=%lu,ev_drops=%lu\r\n",
            why,mode,(unsigned long)result_ms,steps,px,py,dir,grid.solved_flag,(unsigned)Motor_OutputsLocked(),(unsigned long)log_drops,(unsigned long)ev_drops);
        uint32_t p=irq_lock();phase=IDLE;irq_unlock(p);
        hand_state=hand_timing=0U;values();queue_map("MAZE");
    }
}
static void apply_frame(uint8_t resources,uint8_t other_busy){
    if(other_busy || phase!=IDLE || !Motor_OutputsLocked()){reject("BUSY");return;}
    uint32_t n=frame[0],a=frame[1],b=frame[2],c=frame[3],d=frame[4],e=frame[5];
    if(n<2U || n>16U || a>c || b>d || c>=n || d>=n || !(c||d) || e>2U ||
       frame[6]<600U || frame[6]>4500U || frame[7]<800U || frame[7]>4500U){reject("CONFIG");return;}
    if(n!=grid.size){(void)Maze_Init(&grid,(uint8_t)n,(uint8_t)a,(uint8_t)b,(uint8_t)c,(uint8_t)d,(uint8_t)e);px=py=dir=0U;}
    else{(void)Maze_SetGoal(&grid,(uint8_t)a,(uint8_t)b,(uint8_t)c,(uint8_t)d);grid.end_mode=(uint8_t)e;(void)Maze_IsOptimalConverged(&grid);}
    explore_pps=(uint16_t)frame[6];fast_pps=(uint16_t)frame[7];
    if(save_map(&grid,resources)!=FLASH_OK)reject("FLASH_SAVE");
    values();queue_map("CONFIG");
}

static uint8_t read_edit_crc(const char *p,uint32_t *crc){
    uint32_t value=0U;
    for(uint8_t i=0U;i<WALL_EDIT_CRC_LEN;i++){
        if(p[i]<'0' || p[i]>'9')return 0U;
        uint32_t digit=(uint32_t)(p[i]-'0');
        if(value>(UINT32_MAX-digit)/10U)return 0U;
        value=value*10U+digit;
    }
    *crc=value;
    return 1U;
}

static const char *apply_wall_edit(const ModeMenu *m,uint8_t resources,uint8_t other_busy){
    if(!MazeRun_Selected(m) || local_state!=LOCAL_OFF)return "SELECT_MAZE_MODE";
    if(other_busy || phase!=IDLE || !Motor_OutputsLocked() || !Control_IsRunning())return "BUSY";

    unsigned edges=2U*grid.size*(grid.size-1U);
    unsigned body_len=WALL_EDIT_CRC_LEN+(edges+2U)/3U;
    uint32_t base_crc,frame_crc;
    if(wall_edit_len!=body_len+WALL_EDIT_CRC_LEN ||
       !read_edit_crc(wall_edit_frame,&base_crc) ||
       !read_edit_crc(wall_edit_frame+body_len,&frame_crc) ||
       Flash_DataCrc32(wall_edit_frame,body_len)!=frame_crc)return "FRAME";

    uint8_t current[MAZE_MAP1_MAX];
    size_t bytes=Maze_ExportMap1(&grid,current,sizeof current);
    if(!bytes || Flash_DataCrc32(current,(uint32_t)bytes)!=base_crc)return "STALE_MAP";

    MazeGrid candidate=grid;
    unsigned index=0U,packed=0U,edited=0U;
    for(uint8_t y=0U;y<grid.size;y++){
        for(uint8_t x=0U;x<grid.size;x++){
            for(uint8_t d=0U;d<2U;d++){
                if(x+dx[d]>=grid.size || y+dy[d]>=grid.size)continue;
                if(index%3U==0U){
                    char digit=wall_edit_frame[WALL_EDIT_CRC_LEN+index/3U];
                    const char *symbol=strchr(wall_edit_digits,digit);
                    if(!symbol || !digit)return "FRAME";
                    packed=(unsigned)(symbol-wall_edit_digits);
                }
                uint8_t edit=(uint8_t)(packed%3U);
                packed/=3U;
                index++;
                if(edit){
                    (void)Maze_SetEdge(&candidate,x,y,d,edit==2U);
                    edited++;
                }
            }
        }
    }
    if(packed || !edited)return "FRAME";
    (void)Maze_IsOptimalConverged(&candidate);
    if(save_map(&candidate,resources)!=FLASH_OK)return "FLASH_SAVE";
    grid=candidate;
    return NULL;
}

uint8_t MazeRun_Consume(char c,const ModeMenu *m,MPU6050_Handle_t *mpu,uint8_t resources,uint32_t now,uint8_t other_busy){
    uint8_t start_command=c=='G' || c=='g';
    if(c=='w' && !frame_active && MazeRun_Selected(m)){
        wall_edit_active=1U;wall_edit_len=0U;wall_edit_start=now;
        return 1U;
    }
    if(wall_edit_active){
        if(c=='P' || c=='N' || c=='K' || c=='?' || start_command){
            wall_edit_active=0U;
            if(start_command)return 1U;
        }else if(c==';'){
            wall_edit_active=0U;
            const char *error=now-wall_edit_start>=1000U?"FRAME":apply_wall_edit(m,resources,other_busy);
            if(error)BT_Printf("MAZE,EDIT,status=FAIL,reason=%s\r\n",error);
            else{
                BT_SendString("MAZE,EDIT,status=OK\r\n");
                values();queue_map("MAZE");
            }
            return 1U;
        }else{
            if(wall_edit_len<sizeof wall_edit_frame)wall_edit_frame[wall_edit_len++]=c;
            else wall_edit_len=sizeof wall_edit_frame+1U;
            return 1U;
        }
    }
    if(local_state==LOCAL_SELECT || local_state==LOCAL_WAIT_HAND){
        if(c=='P'){local_select(now);return 1U;}
        if(start_command || c=='z'){reject("LOCAL_CONTROL");return 1U;}
    }
    if(c=='P' && (MazeRun_Busy() || frame_active || MazeRun_Selected(m))){frame_active=0U;MazeRun_Abort();return 1U;}
    if(MazeRun_Busy()){
        frame_active=0U;
        if(c=='N' || c=='K'){MazeRun_Abort();return 1U;}
        if(c=='?')values();
        if(c=='[' || c==']') BT_SendString("MASS,REJECT,BUSY\r\n");
        return 1U;
    }
    if(frame_active){
        if(now-frame_start>=1000U || c=='?' || c=='N' || c=='K' || start_command){
            frame_active=0U;
            if(start_command){reject("FRAME_ABORTED");return 1U;}
            if(c=='?' || c=='N' || c=='K')return 0U;
            return 1U;
        }
        if(c==';'){frame_active=0U;if(!frame_bad && frame_n==40U && MazeRun_Selected(m))apply_frame(resources,other_busy);else reject("FRAME");return 1U;}
        if(c<'0' || c>'9' || frame_n>=40U){frame_bad=1U;return 1U;}
        frame[frame_n/5U]=frame[frame_n/5U]*10U+(uint32_t)(c-'0');frame_n++;return 1U;
    }
    /* Lowercase g requests recheck for this Run Slow only. Never dispatch it
     * to another mode or leave it armed for a subsequent PA0/hand start. */
    if(c=='g'){
        if(selected_mode(m)==2U)start_with_trigger(m,mpu,resources,now,other_busy,"SPP",3U,1U);
        else reject("RECHECK_REQUIRES_RUN_SLOW");
        return 1U;
    }
    if(!MazeRun_Selected(m))return 0U;
    if(c=='z'){
        frame_active=1U;frame_bad=frame_n=0U;frame_start=now;memset(frame,0,sizeof frame);return 1U;
    }
    if(c=='G'){MazeRun_Start(m,mpu,resources,now,other_busy);return 1U;}
    return 0U;
}
#endif
