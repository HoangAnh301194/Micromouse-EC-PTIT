"""Exercise the Run Slow turn and pose handoff with simulated sensors."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CMSIS_STUB = """
#ifndef TEST_STM32F4XX_H
#define TEST_STM32F4XX_H
#include <stdint.h>
typedef struct I2C_TypeDef I2C_TypeDef;
static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
#endif
"""

HARNESS = r"""
#include <assert.h>
#include "maze_run.c"

static int32_t count_l, count_r;
static float speed_l, speed_r, imu_yaw, imu_gz;
static float ref_left, ref_right;
static uint8_t locked, key;
static IR_WallSnapshot sensors;
static MPU6050_Handle_t mpu;

void Board_StatusLed(uint8_t on) { (void)on; }
uint32_t Board_GetClockFault(void) { return 0U; }
uint8_t Board_ButtonPressed(void) { return key; }
void Motor_LockOutputs(void) { locked = 1U; ref_left=ref_right=0.0f; }
uint8_t Motor_OutputsLocked(void) { return locked; }
uint8_t Motor_OneBoxUnlockOutputs(void) { locked = 0U; return 1U; }
uint8_t Control_IsRunning(void) { return 1U; }
void Control_Start(void) {}
void Control_Stop(void) {}
void Control_SetTestResources(uint8_t mask) { (void)mask; }
void IR_Stop(void) {}
void Motor_Brake(void) { ref_left=ref_right=0.0f; }
void Motor_KeepAlive(void) {}
void Motor_SetPairPermille(int16_t left, int16_t right) { (void)left; (void)right; }
void Motor_GetAppliedPairPermille(int16_t *left, int16_t *right) { *left = *right = 0; }
int32_t Encoder_GetLeftCount(void) { return count_l; }
int32_t Encoder_GetRightCount(void) { return count_r; }
float Encoder_GetLeftSpeedPPS(void) { return speed_l; }
float Encoder_GetRightSpeedPPS(void) { return speed_r; }
uint32_t millis(void) { return 0U; }
uint32_t micros(void) { return 0U; }
uint8_t MPU6050_GetSnapshot(const MPU6050_Handle_t *handle, MPU6050_Snapshot_t *out) {
    if(handle!=&mpu || !out)return 0U;
    memset(out,0,sizeof *out);
    out->yaw_deg=imu_yaw;
    out->gyro_z_dps=imu_gz;
    out->completed_us=micros();
    out->sequence=1U;
    out->valid=1U;
    return 1U;
}
void BT_Printf(const char *fmt, ...) { (void)fmt; }
void BT_SendString(const char *s) { (void)s; }
uint8_t BT_TrySendData(const uint8_t *data, uint16_t len) { (void)data; (void)len; return 1U; }
const char *ModeMenu_Name(uint8_t index) { (void)index; return "TEST"; }
void ModeMenu_Init(ModeMenu *menu,uint8_t pressed,uint32_t now) { (void)menu;(void)pressed;(void)now; }
uint32_t Flash_DataCrc32(const void *data, uint32_t length) { (void)data; (void)length; return 0U; }
Flash_Status_t Flash_SaveMapData(const void *data, uint16_t length) { (void)data; (void)length; return FLASH_OK; }
Flash_Status_t Flash_LoadMapData(void *data, uint16_t cap, uint16_t *len) { (void)data; (void)cap; (void)len; return FLASH_ERR_NOT_FOUND; }
Flash_Status_t Flash_LoadIRCalibChecked(IR_Simple_Calib_t *out) { (void)out; return FLASH_ERR_NOT_FOUND; }
Flash_Status_t Flash_LoadFrontCenter(Flash_FACenter *out) { (void)out; return FLASH_ERR_NOT_FOUND; }
Flash_Status_t Flash_LoadDWCenter(Flash_DWCenter *out) { (void)out; return FLASH_ERR_NOT_FOUND; }
Flash_Status_t Flash_LoadLCConfig(LC_Config *out) { (void)out; return FLASH_ERR_NOT_FOUND; }
IR_WallStatus Control_GetWallIRSnapshot(IR_WallSnapshot *out) { *out = sensors; return IR_WALL_VALID; }
uint8_t DriveBase_ReadIMU(const MPU6050_Handle_t *handle, float *a, float *g) {
    assert(handle == &mpu); *a = imu_yaw; *g = imu_gz; return 1U;
}
void DriveBase_StepFrontAlign(DriveWheel_Pair *pair, float l, float r, float pwm) {
    (void)pair; (void)l; (void)r; (void)pwm;
}
void DriveBase_ResetWheels(DriveWheel_Pair *pair) { DriveWheel_Reset(pair); }
void __wrap_DriveWheel_StepSigned(DriveWheel_Pair *pair, const DriveWheel_Config *cfg,
                                float left, float right, float measured_l, float measured_r,
                                int16_t *pwm_l, int16_t *pwm_r) {
    (void)pair; (void)cfg; (void)measured_l; (void)measured_r;
    ref_left=left; ref_right=right; *pwm_l=*pwm_r=250;
}
void __wrap_DriveWheel_StepForwardReserve(DriveWheel_Pair *pair, const DriveWheel_Config *cfg,
                                        float reserve_pwm, float left, float right,
                                        float measured_l, float measured_r,
                                        int16_t *pwm_l, int16_t *pwm_r) {
    (void)pair; (void)cfg; (void)reserve_pwm; (void)measured_l; (void)measured_r;
    ref_left=left; ref_right=right; *pwm_l=*pwm_r=250;
}

static void setup(uint8_t turn) {
    uint8_t gx = turn == 1U ? 3U : 1U;
    assert(Maze_Init(&grid,5U,gx,3U,gx,3U,0U));
    assert(Maze_SetEdge(&grid,2U,1U,0U,0U));
    assert(Maze_SetEdge(&grid,2U,2U,0U,1U));
    assert(Maze_SetEdge(&grid,2U,2U,1U,turn != 1U));
    assert(Maze_SetEdge(&grid,2U,2U,3U,turn != 3U));
    assert(Maze_FloodFill(&grid,MAZE_FLOOD_OPTIMISTIC,0U));

    px = 2U; py = 1U; dir = 0U; steps = 0U;
    mode = 2U;
    seen_goal = returning = 0U;
    arc_chain_count = 0U;
    arc_started_pending = arc_pose_pending = 0U;
    north_yaw = target_yaw = imu_yaw = 175.0f;
    imu_gz = 0.0f;
    locked = key = 0U;
    count_l = count_r = 0;
    speed_l = speed_r = MAZE_ARC_SPEED_MM_S * TURN_ARC_COUNTS_PER_MM;
    sensors = (IR_WallSnapshot){0};
    fa_ref.l90 = fa_ref.r90 = 800U;
    ir_cal.wall_on_l0 = ir_cal.wall_on_r0 = 300U;
    ir_cal.wall_off_l0 = ir_cal.wall_off_r0 = 150U;
    run_mpu = &mpu; mpu.calibrated = 1U;
    explore_pps = 5000U; dw_cfg = DW_Default; dw_cfg.speed_pps = explore_pps;
    wheel_cfg = DriveWheel_CorridorDefault;
    reset_leg(0L,0L,0L);
    phase = STRAIGHT;
}

static void approach_turn(uint8_t turn, uint8_t landmark) {
    float speed_mm_s=speed_l/TURN_ARC_COUNTS_PER_MM;
    for(unsigned ms=1; ms<=650U && phase==STRAIGHT; ++ms) {
        float mm=speed_mm_s*0.001f*ms;
        count_l=count_r=lroundf(mm*TURN_ARC_COUNTS_PER_MM);
        uint16_t adc=(landmark && mm<43.0f)?450U:10U;
        sensors.raw_adc[turn==3U?IR_WALL_L0:IR_WALL_R0]=adc;
        ++sensors.scan_count;
        MazeRun_Tick();
    }
}

static void set_fast_course(uint8_t turn) {
    uint8_t goal_x=turn==1U?3U:1U;
    mode=3U;
    speed_l=speed_r=MAZE_ARC_SPEED_MM_S*TURN_ARC_COUNTS_PER_MM;
    fast_terminal_pps=speed_l;
    dw_cfg.speed_pps=fast_pps;
    assert(!plan_fast());
    assert(Maze_SetEdge(&grid,0U,0U,1U,0U));
    assert(Maze_SetEdge(&grid,1U,0U,1U,0U));
    assert(Maze_SetEdge(&grid,2U,0U,0U,0U));
    assert(Maze_SetEdge(&grid,goal_x,2U,0U,0U));
    assert(plan_fast() && fast_count==6U);
    assert(fast_route[0]==1U && fast_route[1]==1U && fast_route[2]==0U);
    assert(fast_route[3]==0U && fast_route[4]==turn && fast_route[5]==0U);
    steps=3U;
}

static void complete_turn(uint8_t turn, uint8_t run_mode) {
    setup(turn);
    if(run_mode==3U)set_fast_course(turn);
    uint16_t before=steps;
    assert(prepare_straight());
    assert(arc_armed && arc_dir==turn);
    assert(arc_cfg.kind==(run_mode==3U?TURN_ARC_SS90F:TURN_ARC_SS90E));
    assert(fabsf(arc_cfg.speed_mm_s-MAZE_ARC_SPEED_MM_S)<0.1f);
    approach_turn(turn,1U);
    assert(phase==ARC && arc_approach.event==LC_EDGE_WALL && steps==before);
    float l=count_l,r=count_r;
    for(unsigned ms=0; ms<2800U && phase==ARC; ++ms) {
        float half_diff=arc.w_target_dps*0.01745329252f*0.5f*TURN_ARC_WHEEL_BASE_MM;
        speed_l=(arc.v_ref_mm_s-half_diff)*TURN_ARC_COUNTS_PER_MM;
        speed_r=(arc.v_ref_mm_s+half_diff)*TURN_ARC_COUNTS_PER_MM;
        l+=speed_l*0.001f; r+=speed_r*0.001f;
        count_l=lroundf(l); count_r=lroundf(r);
        imu_gz=arc.w_target_dps;
        imu_yaw=DriveHeading_WrapDeg(imu_yaw+imu_gz*0.001f);
        ++sensors.scan_count;
        MazeRun_Tick();
        if(phase==ARC){
            assert(fabsf(ref_left)<=MAZE_ARC_WHEEL_SAFE_PPS+1e-3f);
            assert(fabsf(ref_right)<=MAZE_ARC_WHEEL_SAFE_PPS+1e-3f);
        }
    }
    assert(phase==STRAIGHT && arc_pose_pending && !locked);
    assert(arc_chain_count==1U); /* A completed arc counts even with a landmark. */
    assert(straight_offset_counts>500 && straight_offset_counts<ONEBOX_TARGET_L/2L);
    assert(report_arc() && report_arc());
    assert(px==2U && py==2U && dir==turn && steps==before+1U);
    assert(grid.visited[2][2]==(run_mode==2U));
    count_l=start_l+ONEBOX_TARGET_L-straight_offset_counts;
    count_r=start_r+ONEBOX_TARGET_L-straight_offset_counts;
    MazeRun_Tick();
    assert(phase==BRAKE && brake_next==ARRIVED && straight_position()==ONEBOX_TARGET_L);
}

static void fast_corridor(void) {
    setup(1U);
    mode=3U;
    px=py=dir=0U;
    assert(Maze_SetGoal(&grid,0U,3U,0U,3U));
    for(uint8_t y=0U;y<3U;y++)assert(Maze_SetEdge(&grid,0U,y,0U,0U));
    assert(plan_fast() && fast_count==3U);
    fast_terminal_pps=speed_l;
    assert(prepare_straight());
    assert(seg_continue && target_counts==3L*ONEBOX_TARGET_L && !arc_armed);
    for(uint8_t i=1U;i<=3U;i++){
        count_l=count_r=i*ONEBOX_TARGET_L;
        MazeRun_Tick();
        assert(seg_cells_done==(i<3U?i:2U));
        assert(seg_continue==(i<2U));
    }
    assert(phase==BRAKE && brake_next==ARRIVED);
    px=0U;py=3U;steps=3U;phase=OBSERVE;obs_mask=0U;
    plan_cell(0U);
    assert(phase==COMPLETE && !grid.visited[3][0]);
}

static void open_course(void) {
    setup(1U);
    assert(Maze_Init(&grid,16U,15U,15U,15U,15U,0U));
    for(uint8_t y=0U;y<16U;y++)for(uint8_t x=0U;x<16U;x++){
        if(x<15U)assert(Maze_SetEdge(&grid,x,y,1U,0U));
        if(y<15U)assert(Maze_SetEdge(&grid,x,y,0U,0U));
    }
    px=py=7U;
    mode=3U;
    dw_cfg.speed_pps=7000U;
    phase=PREMOVE;
    locked=1U;
    speed_l=speed_r=ref_left=ref_right=0.0f;
}

static unsigned run_planned_course(void) {
    assert(phase==SMOOTH_PATH && !locked);
    unsigned presets=0U;
    for(uint8_t i=0U;i<path.count;i++){
        uint8_t kind=path.legs[i].kind;
        if(kind!=MAZE_PATH_STRAIGHT)presets|=1U<<kind;
    }
    float left=0.0f,right=0.0f;
    for(unsigned tick=0U;tick<15000U && MazeRun_Busy() && phase!=FAILED;tick++){
        speed_l=ref_left;speed_r=ref_right;
        left+=speed_l*TURN_ARC_DT_S;right+=speed_r*TURN_ARC_DT_S;
        count_l=lroundf(left);count_r=lroundf(right);
        imu_gz=(speed_r-speed_l)/(TURN_ARC_COUNTS_PER_MM*TURN_ARC_WHEEL_BASE_MM*PATH_RAD);
        imu_yaw=DriveHeading_WrapDeg(imu_yaw+imu_gz*TURN_ARC_DT_S);
        ++sensors.scan_count;
        MazeRun_Tick();
        if(phase==PATH_ARRIVED)break;
    }
    if(phase!=PATH_ARRIVED)fprintf(stderr,"path failed phase=%u leg=%u reason=%s\n",phase,path_leg,failure?failure:"none");
    assert(phase==PATH_ARRIVED && locked && steps==0U);
    report_path();
    finish_path(0U);
    assert(phase==OBSERVE && px==path.x && py==path.y && dir==path.dir && steps==path.cells);
    assert(!grid.visited[py][px]);
    return presets;
}

static unsigned exercise_smooth_course(const uint8_t *route, uint8_t mirror) {
    open_course();
    fast_count=6U;
    for(uint8_t i=0U;i<fast_count;i++)fast_route[i]=mirror?(4U-route[i])&3U:route[i];
    assert(try_smooth_path());
    return run_planned_course();
}

static void solved_course(uint8_t run_mode) {
    const char *rows[]={"D44447C6","D3800682","C43A8102","ABE81792",
                        "842BED53","92BC3FD6","C0684552","B9139553"};
    open_course();
    assert(Maze_Init(&grid,8U,7U,7U,7U,7U,0U));
    for(uint8_t y=0U;y<8U;y++)for(uint8_t x=0U;x<8U;x++){
        const char *hex="0123456789ABCDEF";
        uint8_t walls=(uint8_t)(strchr(hex,rows[y][x])-hex);
        if(x<7U)assert(Maze_SetEdge(&grid,x,y,1U,!!(walls&WALL_E)));
        if(y<7U)assert(Maze_SetEdge(&grid,x,y,0U,!!(walls&WALL_N)));
    }
    mode=run_mode;
    px=py=0U;dir=1U;imu_yaw=grid_yaw(dir);
    if(mode==3U)assert(plan_fast() && fast_route[0]==dir);
    else assert(Maze_FloodFill(&grid,MAZE_FLOOD_OPTIMISTIC,0U));
    assert(try_smooth_path());
    assert(run_planned_course()&(1U<<TURN_ARC_DD90));
}

static void advanced_turns(void) {
    const uint8_t routes[][6]={
        {0U,0U,0U,0U,1U,0U}, {0U,0U,0U,0U,1U,2U}, {0U,0U,0U,1U,0U,3U},
        {0U,0U,1U,0U,3U,2U}, {0U,1U,1U,2U,2U,2U}
    };
    for(uint8_t mirror=0U;mirror<2U;mirror++){
        unsigned presets=0U;
        for(unsigned i=0U;i<sizeof routes/sizeof routes[0];i++)
            presets|=exercise_smooth_course(routes[i],mirror);
        assert(presets==(((1U<<TURN_ARC_KIND_COUNT)-1U)&~3U));
    }
    open_course();
    assert(!MazePath_ClearPose(&grid,7.5f*ONEBOX_CELL_MM,7.5f*ONEBOX_CELL_MM,45.0f,0.0f));
    assert(MazePath_ClearPose(&grid,7.5f*ONEBOX_CELL_MM,7.0f*ONEBOX_CELL_MM,90.0f,0.0f));
    assert(Maze_SetEdge(&grid,7U,7U,1U,1U));
    assert(!MazePath_ClearPose(&grid,7.5f*ONEBOX_CELL_MM,7.0f*ONEBOX_CELL_MM,90.0f,0.0f));
    assert(Maze_Init(&grid,16U,15U,15U,15U,15U,0U));
    assert(!MazePath_ClearPose(&grid,7.5f*ONEBOX_CELL_MM,7.0f*ONEBOX_CELL_MM,90.0f,0.0f));
    assert(!MazePath_Plan(&grid,7U,7U,0U,routes[0],6U,340.0f,&path));
    solved_course(2U);
    solved_course(3U);
    open_course();
    fast_count=6U;
    memcpy(fast_route,routes[3],fast_count);
    assert(try_smooth_path() && phase==SMOOTH_PATH);
    key=1U;MazeRun_Tick();
    assert(phase==FAILED && locked && px==7U && py==7U && steps==0U);
}

static void verify_sync_and_smooth_decel(void) {
    /* 1. Lower Run Slow speed (3500 PPS = 261.4 mm/s) syncs 1:1 while capping outer wheel <= 6500 PPS. */
    setup(1U);
    explore_pps=3500U;
    dw_cfg.speed_pps=explore_pps;
    arm_arc();
    assert(arc_armed);
    float exp_mm_s=3500.0f/TURN_ARC_COUNTS_PER_MM;
    assert(fabsf(arc_cfg.speed_mm_s-exp_mm_s)<0.05f);
    float w_pps=0.5f*TURN_ARC_WHEEL_BASE_MM*0.01745329252f*arc_cfg.max_w_dps*TURN_ARC_COUNTS_PER_MM;
    assert(arc_cfg.speed_mm_s*TURN_ARC_COUNTS_PER_MM+w_pps<=MAZE_ARC_WHEEL_SAFE_PPS+1.0f);

    /* 2. Run Slow 5000 PPS holds full 5000 PPS early in the cell even when arc_armed=1, only braking before 93.1 mm. */
    setup(1U);
    arm_arc();
    assert(arc_armed);
    ticks=249U;
    count_l=count_r=400L;
    MazeRun_Tick();
    assert(0.5f*(ref_left+ref_right)>4800.0f);

    /* 3. Run Faster 2-cell leg with front wall behind a known turn keeps monotonic deceleration across cell boundary. */
    setup(1U);
    assert(Maze_Init(&grid,5U,1U,2U,1U,2U,0U));
    assert(Maze_SetEdge(&grid,0U,0U,0U,0U));
    assert(Maze_SetEdge(&grid,0U,1U,0U,0U));
    assert(Maze_SetEdge(&grid,0U,2U,0U,1U));
    assert(Maze_SetEdge(&grid,0U,2U,1U,0U));
    px=0U;py=0U;dir=0U;steps=0U;mode=3U;
    assert(plan_fast() && fast_count==3U);
    dw_cfg.speed_pps=fast_pps;
    fast_terminal_pps=MAZE_ARC_SPEED_MM_S*TURN_ARC_COUNTS_PER_MM;
    assert(prepare_straight());
    assert(fast_end_front && fast_end_turn);
    ticks=249U;
    count_l=count_r=2200L;
    MazeRun_Tick();
    float pre_cross_ref=0.5f*(ref_left+ref_right);
    count_l=count_r=2500L;
    MazeRun_Tick();
    assert(seg_cells_done==1U);
    px=0U;py=1U;steps=1U;seg_reported_cells=1U;
    arm_arc();
    fast_arc_checked=1U;
    assert(arc_armed);
    count_l=count_r=2600L;
    MazeRun_Tick();
    float post_cross_ref=0.5f*(ref_left+ref_right);
    assert(post_cross_ref<=pre_cross_ref+50.0f);
}

static void verify_defer_speed_and_handoff(void) {
    /* 1. Early TAA at 84 mm with 460 mm/s defers, then accepts at 93.1 mm when speed drops to 350 mm/s. */
    setup(1U); set_fast_course(1U);
    assert(prepare_straight() && arc_armed);
    int32_t c84 = (int32_t)lroundf(84.0f / MOTION_MM_PER_COUNT);
    count_l = count_r = c84;
    speed_l = speed_r = 460.0f / MOTION_MM_PER_COUNT;
    sensors.raw_adc[IR_WALL_R0] = 200U; /* open right side triggers TAA early */
    for (unsigned i = 0; i < 4U; ++i) {
        ++sensors.scan_count;
        MazeRun_Tick();
    }
    assert(phase == STRAIGHT && arc_armed && !arc_aborted);
    int32_t c93 = (int32_t)lroundf(93.1f / MOTION_MM_PER_COUNT) + 2L;
    count_l = count_r = c93;
    speed_l = speed_r = 350.0f / MOTION_MM_PER_COUNT;
    ++sensors.scan_count;
    MazeRun_Tick();
    assert(phase == ARC && !arc_armed && !arc_aborted);

    /* 2. Early TAA at 84 mm with 460 mm/s defers, then aborts at 93.1 mm if still 460 mm/s. */
    setup(1U); set_fast_course(1U);
    assert(prepare_straight() && arc_armed);
    count_l = count_r = c84;
    speed_l = speed_r = 460.0f / MOTION_MM_PER_COUNT;
    sensors.raw_adc[IR_WALL_R0] = 200U;
    for (unsigned i = 0; i < 4U; ++i) {
        ++sensors.scan_count;
        MazeRun_Tick();
    }
    assert(phase == STRAIGHT && arc_armed && !arc_aborted);
    count_l = count_r = c93;
    ++sensors.scan_count;
    MazeRun_Tick();
    assert(phase == STRAIGHT && !arc_armed && arc_aborted);

    /* 3. 67 mm and 88 mm exit offsets still arm the next arc cleanly. */
    int32_t off67 = (int32_t)lroundf(67.0f / MOTION_MM_PER_COUNT);
    int32_t off88 = (int32_t)lroundf(88.0f / MOTION_MM_PER_COUNT);
    setup(1U); set_fast_course(1U);
    reset_leg(0L, 0L, off67);
    fast_leg_cells = 1U; fast_end_turn = 1U;
    arm_arc();
    assert(arc_armed && fast_arc_checked);
    setup(1U); set_fast_course(1U);
    reset_leg(0L, 0L, off88);
    fast_leg_cells = 1U; fast_end_turn = 1U;
    arm_arc();
    assert(arc_armed && fast_arc_checked);

    /* 4. Simulated 2/5/10 ms main-loop lag during 7000 PPS STRAIGHT_CONT handoff. */
    const unsigned lags[3] = {2U, 5U, 10U};
    ModeMenu m = {0};
    m.page = MODE_MENU_PAGE_MAIN;
    m.focus = m.selected = 2U; /* selected_mode(&m) == 3 */
    for (unsigned li = 0; li < 3U; ++li) {
        setup(1U); set_fast_course(1U);
        assert(Maze_SetEdge(&grid, 0U, 0U, 0U, 0U));
        assert(Maze_SetEdge(&grid, 0U, 1U, 0U, 0U));
        assert(Maze_SetEdge(&grid, 0U, 2U, 1U, 0U));
        grid.known[0][0] = grid.known[1][0] = grid.known[2][0] = 15U;
        fast_route[0] = 0U; fast_route[1] = 0U; fast_route[2] = 1U; fast_count = 3U;
        px = 0U; py = 0U; dir = 0U; steps = 0U;
        assert(prepare_straight() && !arc_armed && fast_leg_cells == 2U);
        speed_l = speed_r = 7000.0f;
        /* Cross first cell center and delay main loop by lags[li] ms before MazeRun_Service runs */
        count_l = count_r = ONEBOX_TARGET_L + 10L;
        MazeRun_Tick();
        assert(seg_cells_done == 1U);
        for (unsigned ms = 0; ms < lags[li]; ++ms) {
            count_l += 7L; count_r += 7L;
            MazeRun_Tick();
        }
        /* Main loop catches up */
        MazeRun_Service(&m, &mpu, RES_ALL, 100U + lags[li], 0U);
        assert(seg_reported_cells == 1U && px == 0U && py == 1U && arc_armed && fast_arc_checked);
    }

    /* 5. Mode 3 with end_mode=1 plans both outbound to goal and verified return to (0,0),
       and performs 2-axis corner align (90 deg -> ALIGN -> 90 deg) at goal and at (0,0). */
    assert(Maze_Init(&grid, 3U, 2U, 2U, 2U, 2U, 1U));
    assert(Maze_SetEdge(&grid, 0U, 0U, 0U, 0U));
    assert(Maze_SetEdge(&grid, 0U, 1U, 0U, 0U));
    assert(Maze_SetEdge(&grid, 0U, 2U, 1U, 0U));
    assert(Maze_SetEdge(&grid, 1U, 2U, 1U, 0U));
    for (uint8_t y = 0; y < 3U; ++y)
        for (uint8_t x = 0; x < 3U; ++x)
            grid.known[y][x] = 15U;
    mode = 3U; fast_pps = 7000U; seen_goal = returning = endpoint_align_req = 0U;
    side_align_dir = side_align_final = 0xFFU;
    assert(plan_fast());
    assert(fast_goal_steps == 4U && fast_count == 8U);
    px = 2U; py = 2U; dir = 1U; steps = fast_goal_steps;
    phase = OBSERVE; obs_mask = 4U; locked = 1U;
    plan_cell(0U);
    assert(seen_goal && returning && !finish_after_turn && phase == ALIGN);
    assert(side_align_dir == 0U && side_align_final == fast_route[fast_goal_steps]);
    locked = 1U; phase = ALIGNED; imu_yaw = grid_yaw(dir);
    MazeRun_Service(&m, &mpu, RES_ALL, 200U, 0U);
    assert(phase == PIVOT && next_dir == 0U);
    locked = 1U; phase = TURNED; imu_yaw = grid_yaw(0U);
    MazeRun_Service(&m, &mpu, RES_ALL, 300U, 0U);
    assert(dir == 0U && phase == ALIGN && side_align_dir == 0xFFU && next_dir == fast_route[fast_goal_steps]);
    locked = 1U; phase = ALIGNED; imu_yaw = grid_yaw(dir);
    MazeRun_Service(&m, &mpu, RES_ALL, 400U, 0U);
    assert(phase == PIVOT && next_dir == fast_route[fast_goal_steps]);

    /* Return to (0,0) facing South (dir=2) with South+West walls -> aligns South, pivots West (3), aligns West, pivots North (0). */
    px = 0U; py = 0U; dir = 2U; steps = fast_count;
    locked = 1U; phase = OBSERVE; obs_mask = 4U; side_align_dir = side_align_final = 0xFFU;
    plan_cell(500U);
    assert(finish_after_turn && phase == ALIGN && side_align_dir == 3U && side_align_final == 0U);
    locked = 1U; phase = ALIGNED; imu_yaw = grid_yaw(2U);
    MazeRun_Service(&m, &mpu, RES_ALL, 600U, 0U);
    assert(phase == PIVOT && next_dir == 3U);
    locked = 1U; phase = TURNED; imu_yaw = grid_yaw(3U);
    MazeRun_Service(&m, &mpu, RES_ALL, 700U, 0U);
    assert(dir == 3U && phase == SIDE_VERIFY && side_align_dir == 0xFFU && next_dir == 0U);
    speed_l=speed_r=0.0f;
    sensors.ema10_adc[IR_WALL_L90]=sensors.ema10_adc[IR_WALL_R90]=800U;
    for(unsigned i=0;i<5U;i++){++sensors.scan_count;side_verify_service(720U+i);}
    assert(phase==ALIGN);
    locked = 1U; phase = ALIGNED; imu_yaw = grid_yaw(3U);
    MazeRun_Service(&m, &mpu, RES_ALL, 800U, 0U);
    assert(phase == PIVOT && next_dir == 0U);
    locked = 1U; phase = TURNED; imu_yaw = grid_yaw(0U);
    MazeRun_Service(&m, &mpu, RES_ALL, 900U, 0U);
    assert(dir == 0U && phase == COMPLETE);
}

static void verify_motion_limits(void) {
    for(uint8_t run_mode=3U;run_mode<=4U;run_mode++){
        setup(1U);
        set_fast_course(1U);
        mode=run_mode;
        assert(Maze_SetEdge(&grid,2U,2U,0U,0U));
        assert(Maze_SetEdge(&grid,2U,2U,3U,0U)); /* No wall to align against. */
        arc_chain_count=2U;
        assert(prepare_straight() && arc_armed);

        /* Two more straight cells before the fourth turn. The cap survives
         * the intermediate center and selects the stopping speed envelope. */
        arc_armed=0U;
        arc_chain_count=3U;
        assert(Maze_SetEdge(&grid,2U,3U,0U,1U));
        assert(Maze_SetEdge(&grid,2U,3U,1U,0U));
        assert(Maze_SetEdge(&grid,2U,3U,3U,0U));
        assert(Maze_SetGoal(&grid,4U,4U,4U,4U));
        fast_route[4U]=0U;fast_route[5U]=1U;
        assert(prepare_straight() && fast_leg_cells==2U && !fast_end_turn && !arc_armed);
        assert(arc_chain_count==3U);
        steps=4U;py=2U;
        arm_arc();
        assert(!arc_armed && arc_chain_count==3U);

        /* At the stopped center the verified turn uses the pivot fallback. */
        steps=5U;py=3U;phase=OBSERVE;locked=1U;obs_mask=0U;
        plan_cell(0U);
        assert(phase==PIVOT && next_dir==1U && arc_chain_count==0U);
    }

    setup(1U);
    ir_cal.wall_off_l0=160U;ir_cal.wall_on_l0=288U;
    ir_cal.wall_off_r0=181U;ir_cal.wall_on_r0=330U;
    ir_cal.open_l90=ir_cal.open_r90=0U;
    fa_ref.wall_on_l90=544U;fa_ref.wall_on_r90=501U;
    assert(side_wall_on(288U,160U)==263U && side_wall_on(330U,181U)==301U);
    assert(classify_mid(220U,288U,160U)==0 && classify_mid(221U,288U,160U)==1);
    assert(classify_mid(252U,330U,181U)==0 && classify_mid(253U,330U,181U)==1);
    sensors.ema10_adc[IR_WALL_L90]=110U;sensors.ema10_adc[IR_WALL_R90]=105U;
    assert(sense(&sensors)==4);
    sensors.ema10_adc[IR_WALL_R90]=99U;
    assert(sense(&sensors)==-1);
    sensors.ema10_adc[IR_WALL_L90]=100U;
    assert(sense(&sensors)==0);
    puts("PASS hard three-arc cap, centered pivot, and weaker wall detection");
}


static void setup_mapping_case(void) {
    setup(1U);
    assert(Maze_Init(&grid,6U,5U,5U,5U,5U,0U));
    px=3U;py=2U;dir=3U;steps=21U;mode=2U;
    phase=OBSERVE;locked=1U;
    speed_l=speed_r=0.0f;
    prealign_pending=0U;prealign_step=side_verify_skip_step=UINT16_MAX;
    prealign_dir=side_align_dir=side_align_final=0xFFU;
    endpoint_align_req=finish_after_turn=0U;
    ir_cal.wall_on_l0=458U;ir_cal.wall_off_l0=245U;
    ir_cal.wall_on_r0=501U;ir_cal.wall_off_r0=266U;
    ir_cal.open_l90=ir_cal.open_r90=32U;
    fa_ref.l90=1176U;fa_ref.r90=1418U;
    fa_ref.wall_on_l90=1800U;fa_ref.wall_on_r90=1900U;
    center_l=480U;center_r=520U;
    obs_n=0U;last_scan=0U;phase_ms=0U;
}

static void mapping_replay(void) {
    ModeMenu m={0};
    m.page=MODE_MENU_PAGE_MAIN; m.focus=m.selected=1U;
    setup_mapping_case();
    assert(Maze_SetEdge(&grid,3U,2U,2U,0U));
    assert(Maze_SetEdge(&grid,3U,2U,0U,0U));
    sensors.ema10_adc[IR_WALL_L0]=675U;
    sensors.ema10_adc[IR_WALL_R0]=558U;
    sensors.ema10_adc[IR_WALL_L90]=3337U;
    sensors.ema10_adc[IR_WALL_R90]=3841U;
    obs_mask=(uint8_t)sense(&sensors);
    assert(obs_mask==7U);
    assert(prealign_before_map(20U,&sensors) && phase==ALIGN && prealign_pending);
    assert(!(grid.walls[2][3]&(WALL_N|WALL_S))); /* No phantom write. */
    locked=1U;phase=ALIGNED;imu_yaw=grid_yaw(dir);
    MazeRun_Service(&m,&mpu,RES_ALL,400U,0U);
    assert(phase==OBSERVE && !prealign_pending && prealign_step==steps && prealign_dir==dir);
    sensors.ema10_adc[IR_WALL_L0]=98U;sensors.ema10_adc[IR_WALL_R0]=76U;
    sensors.ema10_adc[IR_WALL_L90]=1244U;sensors.ema10_adc[IR_WALL_R90]=1406U;
    assert(sense(&sensors)==4);
    for(unsigned i=0;i<4U;i++){++sensors.scan_count;MazeRun_Service(&m,&mpu,RES_ALL,420U+i,0U);}
    assert(phase==OBSERVE && !(grid.known[2][3]&WALL_W));
    ++sensors.scan_count;MazeRun_Service(&m,&mpu,RES_ALL,425U,0U);
    assert((grid.walls[2][3]&WALL_W) && !(grid.walls[2][3]&(WALL_N|WALL_S)));
    assert(phase!=ALIGN); /* No repeated front align at same pose. */

    /* Previously mapped false west wall: do not unlock motors or clear it
     * on a single or repeated stale sample; clear both reciprocal bits
     * only after five fresh open samples, then plan again. */
    setup_mapping_case();
    px=4U;py=4U;dir=3U;steps=24U;phase=SIDE_VERIFY;
    assert(Maze_SetEdge(&grid,4U,4U,3U,1U));
    sensors.ema10_adc[IR_WALL_L90]=28U;sensors.ema10_adc[IR_WALL_R90]=38U;
    ++sensors.scan_count;side_verify_service(20U);
    for(unsigned i=0;i<10U;i++)side_verify_service(21U+i);
    assert(phase==SIDE_VERIFY && obs_n==1U && locked && (grid.walls[4][4]&WALL_W));
    for(unsigned i=0;i<4U;i++){++sensors.scan_count;side_verify_service(40U+i);}
    assert(phase==OBSERVE && locked && side_verify_skip_step==steps);
    assert(!(grid.walls[4][4]&WALL_W) && !(grid.walls[4][3]&WALL_E));

    /* A genuine wall still gets aligned, only after the stable vote. */
    setup_mapping_case();phase=SIDE_VERIFY;
    sensors.ema10_adc[IR_WALL_L90]=1200U;sensors.ema10_adc[IR_WALL_R90]=1450U;
    for(unsigned i=0;i<4U;i++){++sensors.scan_count;side_verify_service(20U+i);}
    assert(phase==SIDE_VERIFY && locked);
    ++sensors.scan_count;side_verify_service(25U);
    assert(phase==ALIGN && !locked);

    /* A fast route mismatch or missing fixed border must stop safely. */
    for(unsigned i=0;i<2U;i++){
        setup_mapping_case();phase=SIDE_VERIFY;
        mode=i==0U?3U:2U; px=i==0U?4U:0U;dir=3U;
        assert(Maze_SetEdge(&grid,px,py,dir,1U) || px==0U);
        sensors.ema10_adc[IR_WALL_L90]=28U;sensors.ema10_adc[IR_WALL_R90]=38U;
        for(unsigned n=0;n<5U;n++){++sensors.scan_count;side_verify_service(20U+n);}
        assert(phase==FAILED && locked && strcmp(failure,"MAP_FRONT_MISMATCH")==0);
        assert(grid.walls[py][px]&WALL_W);
    }

    /* A genuine stopped goal observed twice keeps End=0 terminal state. */
    setup_mapping_case();px=py=5U;dir=0U;
    assert(update_and_flood(px,py,6U,1U) && seen_goal && finish_after_turn);
    assert(update_and_flood(px,py,6U,1U) && finish_after_turn);
    puts("PASS pre-align before map, fresh re-observation, side verification, boundary and goal preservation");
}


static void odometry_reanchor_regression(void) {
    setup_mapping_case();
    phase=STRAIGHT;arc_armed=1U;
    lc.cumulative_corr_mm=20.0f;
    seg_last_center_counts=453;arc_origin_counts=453;
    arc_approach.event=LC_EDGE_WALL;arc_approach.trigger_mm=93.1f;arc_approach.event_mm=40.0f;
    LC_StepResult out={0};out.x_est_before_mm=188.0f;out.dx_err_mm=12.0f;
    int32_t delta=lroundf(12.0f/MOTION_MM_PER_COUNT)-lroundf(8.0f/MOTION_MM_PER_COUNT);
    maze_lc_apply(&out,8.0f);
    assert(lc.cumulative_corr_mm==12.0f && out.dx_err_mm==4.0f && out.x_corrected_mm==192.0f);
    assert(seg_last_center_counts==453-delta && arc_origin_counts==453-delta);
    assert(fabsf(arc_approach.trigger_mm-(93.1f+delta*MOTION_MM_PER_COUNT))<0.01f);

    /* Successful arc from recent 16:19 log, raw out=128.6 mm and lat=0.
     * Re-anchor at observed position, not the old 86 mm cap. */
    setup(3U);phase=ARC;arc_armed=0U;arc_dir=3U;
    TurnArc_GetPreset(TURN_ARC_SS90E,1,&arc_cfg);
    arc_cfg.measured_brake=1U;
    TurnArc_Start(&arc,&arc_cfg,grid_yaw(dir));
    arc.done=1U;arc.exit_reason=TURN_ARC_EXIT_YAW_GZ;arc.rel_yaw_deg=90.0f;
    arc.angle_error_deg=0.0f;
    yaw=grid_yaw(arc_dir);gz=0.0f;
    dl=dr=lroundf(160.0f/MOTION_MM_PER_COUNT);arc_origin_counts=0;
    arc_start_mm=93.1f;arc_last_mm=straight_position()*MOTION_MM_PER_COUNT;
    arc_forward_mm=180.0f;arc_outgoing_mm=128.6f;arc_entry_lat_mm=0.0f;
    ir=(IR_WallSnapshot){0};arc_scan=0U;
    step_arc(dl,dr);
    assert(phase==STRAIGHT && arc_pose_pending);
    assert(fabsf(straight_offset_counts*MOTION_MM_PER_COUNT-128.6f)<=MOTION_MM_PER_COUNT);
    assert(straight_offset_counts>ONEBOX_TARGET_L/2);
    puts("PASS LC clamped correction and measured arc offset re-anchor");
}

static void two_stage_lookahead_regression(void) {
    ModeMenu m={0};
    m.page=MODE_MENU_PAGE_MAIN; m.focus=m.selected=1U; /* Mode 2 */

    /* 1. Replay 183553 failure: approaching outer border (15,15) East (dir=1)
     * from (14,15) with South wall at (14,15) still visible on R0=420 at +120 mm
     * and L90/R90=16/23. Must NOT commit a false WALL_S in-flight or fail
     * NO_VERIFIED_NEXT; must brake to (15,15) and observe stationary. */
    setup_mapping_case();
    assert(Maze_Init(&grid,16U,7U,7U,8U,8U,2U));
    /* Seal L-corridor (0,0)->(0,15)->(14,15) so (15,15) South is the sole exit. */
    Maze_SetEdge(&grid,0U,0U,1U,1U);
    for(uint8_t y=0U;y<15U;y++)Maze_SetEdge(&grid,0U,y,1U,1U);
    for(uint8_t x=1U;x<=14U;x++)Maze_SetEdge(&grid,x,15U,2U,1U);
    assert(Maze_SetEdge(&grid,14U,15U,1U,0U)); /* Known open entry into (15,15) */
    px=14U;py=15U;dir=1U;steps=29U;mode=2U;
    target_yaw=imu_yaw=grid_yaw(dir);
    reset_leg(0L,0L,0L);
    phase=STRAIGHT;locked=0U;
    sensors.ema10_adc[IR_WALL_L0]=325U;
    sensors.ema10_adc[IR_WALL_R0]=440U; /* still seeing (14,15) South wall at +120..155 mm */
    sensors.ema10_adc[IR_WALL_L45]=65U;
    sensors.ema10_adc[IR_WALL_R45]=3U;
    sensors.ema10_adc[IR_WALL_L90]=16U;
    sensors.ema10_adc[IR_WALL_R90]=23U;
    for(int32_t pos=100; pos<=410; pos+=15){
        count_l=count_r=pos;
        ++sensors.scan_count;
        MazeRun_Tick();
        MazeRun_Service(&m,&mpu,RES_ALL,100U+(uint32_t)pos,0U);
        assert(phase==STRAIGHT && !(grid.known[15][15]&WALL_S));
    }
    assert(!seg_tentative && !seg_continue && target_counts==ONEBOX_TARGET_L);

    /* 2. Open corridor at 1510 PPS (0.60 m/s): Stage 1 (+70..95 mm) latches
     * seg_tentative=1 via L45/R45 without writing grid; Stage 2 (+150 mm)
     * commits grid via L0/R0 and promotes seg_continue=1. */
    setup_mapping_case();
    assert(Maze_Init(&grid,16U,7U,7U,8U,8U,2U));
    assert(Maze_SetEdge(&grid,0U,1U,0U,0U)); /* Known open entry into (0,2) */
    px=0U;py=1U;dir=0U;steps=1U;mode=2U;
    target_yaw=imu_yaw=grid_yaw(dir);
    explore_pps=1510U;dw_cfg.speed_pps=1510U;
    reset_leg(0L,0L,0L);
    phase=STRAIGHT;locked=0U;
    sensors.ema10_adc[IR_WALL_L0]=480U;sensors.ema10_adc[IR_WALL_R0]=520U;
    sensors.ema10_adc[IR_WALL_L45]=60U;sensors.ema10_adc[IR_WALL_R45]=65U;
    sensors.ema10_adc[IR_WALL_L90]=5U;sensors.ema10_adc[IR_WALL_R90]=7U;
    for(int32_t pos=30; pos<=220; pos+=10){
        count_l=count_r=pos;
        ++sensors.scan_count;
        MazeRun_Tick();
        MazeRun_Service(&m,&mpu,RES_ALL,500U+(uint32_t)pos,0U);
    }
    assert(seg_tentative && !seg_continue && !seg_decided);
    assert(target_counts==2L*ONEBOX_TARGET_L);
    assert(!(grid.known[2][0]&(WALL_E|WALL_N))); /* Not committed yet! */
    for(int32_t pos=380; pos<=410; pos+=5){
        count_l=count_r=pos;
        ++sensors.scan_count;
        MazeRun_Tick();
        MazeRun_Service(&m,&mpu,RES_ALL,800U+(uint32_t)pos,0U);
    }
    assert(seg_decided && seg_continue && !seg_tentative);
    assert((grid.walls[2][0]&(WALL_W|WALL_E))==(WALL_W|WALL_E) && !(grid.walls[2][0]&WALL_N));

    /* 3. Adaptive early front-wall warning: rising L90/R90 above baseline
     * latches front_early_warn, revokes seg_tentative, and prevents continue. */
    setup_mapping_case();
    assert(Maze_Init(&grid,16U,7U,7U,8U,8U,2U));
    assert(Maze_SetEdge(&grid,0U,1U,0U,0U));
    px=0U;py=1U;dir=0U;steps=1U;mode=2U;
    target_yaw=imu_yaw=grid_yaw(dir);
    reset_leg(0L,0L,0L);
    phase=STRAIGHT;locked=0U;
    sensors.ema10_adc[IR_WALL_L0]=480U;sensors.ema10_adc[IR_WALL_R0]=520U;
    sensors.ema10_adc[IR_WALL_L45]=60U;sensors.ema10_adc[IR_WALL_R45]=65U;
    for(int i=0;i<4;i++){
        count_l=count_r=40+i*10;
        sensors.ema10_adc[IR_WALL_L90]=5U;sensors.ema10_adc[IR_WALL_R90]=7U;
        ++sensors.scan_count;MazeRun_Tick();MazeRun_Service(&m,&mpu,RES_ALL,1000U+i,0U);
    }
    const uint16_t rise_l[4]={14U,16U,19U,23U}, rise_r[4]={16U,19U,22U,27U};
    for(int i=0;i<4;i++){
        count_l=count_r=175+i*12;
        sensors.ema10_adc[IR_WALL_L90]=rise_l[i];sensors.ema10_adc[IR_WALL_R90]=rise_r[i];
        ++sensors.scan_count;MazeRun_Tick();MazeRun_Service(&m,&mpu,RES_ALL,1100U+i,0U);
    }
    assert(front_early_warn && !seg_tentative && !seg_continue && target_counts==ONEBOX_TARGET_L);
    puts("PASS two-stage lookahead: border stop defer, 0.60 m/s tentative continue, adaptive front warn");
}

int main(int argc,char **argv) {
    two_stage_lookahead_regression();
    odometry_reanchor_regression();
    mapping_replay();
    if(argc==2 && strcmp(argv[1],"--mapping-only")==0)return 0;
    verify_motion_limits();
    if(argc==2 && strcmp(argv[1],"--limits-only")==0){
        complete_turn(1U,3U);
        return 0;
    }
    complete_turn(1U,2U);
    complete_turn(3U,2U);
    complete_turn(1U,3U);
    complete_turn(3U,3U);
    fast_corridor();
    verify_sync_and_smooth_decel();
    verify_defer_speed_and_handoff();

    /* In Mode 3 (or returning), missing side landmark still falls back to 93.1 mm encoder arc entry. */
    setup(1U); set_fast_course(1U);
    assert(prepare_straight() && arc_armed);
    approach_turn(1U,0U);
    assert(phase==ARC && arc_approach.event==LC_EDGE_NONE);

    /* If heading/gyro guard rejects arc at 93.1 mm, Mode 3 aborts arc and pivots at cell center. */
    setup(1U); set_fast_course(1U);
    assert(prepare_straight() && arc_armed);
    imu_gz=60.0f;
    approach_turn(1U,0U);
    assert(phase==BRAKE && brake_next==ARRIVED && !arc_armed && arc_aborted);
    py=2U;steps=4U;phase=OBSERVE;locked=1U;obs_mask=0U;
    plan_cell(0U);
    assert(phase==PIVOT && next_dir==1U);

    setup(1U); set_fast_course(1U); fast_pps=3000U;
    assert(prepare_straight() && !arc_armed);
    fast_pps=7000U;

    setup(3U); grid.known[2][2]&=~1U; arm_arc(); assert(!arc_armed);
    setup(3U); explore_pps=2000U; arm_arc(); assert(!arc_armed);
    setup(3U); assert(Maze_SetGoal(&grid,2U,2U,2U,2U)); arm_arc(); assert(!arc_armed);
    setup(3U); arm_arc(); approach_turn(3U,0U);
    assert(phase==BRAKE && brake_next==ARRIVED && !arc_armed && steps==0U);

    setup(1U); arm_arc(); approach_turn(1U,1U); assert(phase==ARC);
    key=1U; MazeRun_Tick();
    assert(phase==FAILED && locked && !arc_pose_pending && steps==0U);

    setup(1U); arm_arc(); approach_turn(1U,1U); assert(phase==ARC);
    sensors.ema10_adc[IR_WALL_L90]=sensors.ema10_adc[IR_WALL_R90]=1100U;
    for(unsigned scan=0; scan<3U; ++scan) {
        ++sensors.scan_count;
        MazeRun_Tick();
    }
    assert(phase==FAILED && locked && !arc_pose_pending && steps==0U);
    assert(strcmp(failure,"ARC_FRONT_NEAR")==0);
    puts("PASS MazeRun 6500-PPS TurnArc sync, smooth decel, fallback and fault guards");
    fflush(stdout);

    advanced_turns();
    return 0;
}
"""


def main():
    sources = (
        "maze_core", "maze_path", "turn_arc_core", "turn_arc_approach", "longitudinal_cal_core",
        "double_wall_core", "front_align_core", "drive_base_core", "encoder_onebox_core",
    )
    with tempfile.TemporaryDirectory() as temp:
        work = Path(temp)
        (work / "stm32f4xx.h").write_text(CMSIS_STUB)
        harness = work / "harness.c"
        harness.write_text(HARNESS)
        binary = work / "maze_arc_test"
        subprocess.run([
            os.environ.get("CC", "gcc"), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
            "-Wno-sign-compare",
            "-ffunction-sections", "-fdata-sections", "-DMODE_MENU_ONLY",
            "-I", str(work), "-I", str(ROOT / "include"), "-I", str(ROOT / "src"),
            str(harness), *(str(ROOT / "src" / f"{name}.c") for name in sources),
            "-Wl,--gc-sections", "-Wl,--wrap=DriveWheel_StepSigned", "-Wl,--wrap=DriveWheel_StepForwardReserve", "-lm", "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary), *sys.argv[1:]], check=True)
    if "--limits-only" in sys.argv[1:] or "--mapping-only" in sys.argv[1:]:
        return
    print("PASS all eight presets in automatic routes, both directions, map clearance and pivot fallback")


if __name__ == "__main__":
    main()
