"""Native regression of the actual standalone maze menu and map revision code."""
import os
from pathlib import Path
import subprocess
import tempfile

from maze_arc_native_test import CMSIS_STUB

ROOT = Path(__file__).resolve().parents[2]

HARNESS = r"""
#include <assert.h>
#include <limits.h>
#include "maze_run.c"

static uint8_t key, led, locked, cal_valid;
static int32_t count_l, count_r;
static uint16_t open_l90 = 50U;
static float speed_l, speed_r, gyro;
static MPU6050_Handle_t test_mpu;
static IR_WallSnapshot snapshot;
static uint8_t map_flash[MAP_RECORD_MAX];
static uint16_t map_flash_len;
Flash_Status_t Flash_LoadMapData(void *data, uint16_t capacity, uint16_t *size) {
    if (!map_flash_len || map_flash_len>capacity) return FLASH_ERR_NOT_FOUND;
    memcpy(data,map_flash,map_flash_len); *size=map_flash_len; return FLASH_OK;
}

uint8_t Board_ButtonPressed(void) { return key; }
void Board_StatusLed(uint8_t on) { led=on; }
void Motor_LockOutputs(void) { locked=1U; }
uint8_t Motor_OutputsLocked(void) { return locked; }
int32_t Encoder_GetLeftCount(void) { return count_l; }
int32_t Encoder_GetRightCount(void) { return count_r; }
float Encoder_GetLeftSpeedPPS(void) { return speed_l; }
float Encoder_GetRightSpeedPPS(void) { return speed_r; }
uint8_t DriveBase_ReadIMU(const MPU6050_Handle_t *m,float *a,float *g) {
    assert(m==&test_mpu); *a=0.0f; *g=gyro; return 1U;
}
IR_WallStatus Control_GetWallIRSnapshot(IR_WallSnapshot *out) {
    *out=snapshot; return IR_WALL_VALID;
}
void BT_Printf(const char *fmt, ...) { (void)fmt; }
void BT_SendString(const char *s) { (void)s; }

Flash_Status_t Flash_LoadIRCalibChecked(IR_Simple_Calib_t *out) {
    if(!cal_valid)return FLASH_ERR_NOT_FOUND;
    memset(out,0,sizeof *out);
    out->has_open_calib=1U;
    out->open_l90=open_l90;
    out->wall_on_l0=out->wall_on_r0=400U;
    out->wall_off_l0=out->wall_off_r0=100U;
    out->center_l0=out->center_r0=550U;
    return FLASH_OK;
}
Flash_Status_t Flash_LoadFrontCenter(Flash_FACenter *out) {
    memset(out,0,sizeof *out);
    out->l90=out->r90=500U;
    out->wall_on_l90=out->wall_on_r90=350U;
    out->wall_off_l90=out->wall_off_r90=100U;
    return FLASH_OK;
}
Flash_Status_t Flash_LoadDWCenter(Flash_DWCenter *out) {
    (void)out; return FLASH_ERR_NOT_FOUND;
}

static void click(ModeMenu *m,uint32_t t) {
    key=1U;
    assert(MazeRun_LocalPoll(m,t));
    assert(MazeRun_LocalPoll(m,t+MODE_MENU_DEBOUNCE_MS));
    key=0U;
    assert(MazeRun_LocalPoll(m,t+80U));
    assert(MazeRun_LocalPoll(m,t+80U+MODE_MENU_DEBOUNCE_MS));
}

static void menu_test(void) {
    ModeMenu m;
    key=1U; locked=1U; local_state=LOCAL_OFF; phase=IDLE;
    count_l=INT32_MAX-10; count_r=0;
    ModeMenu_Init(&m,key,0U);
    key=0U;
    assert(MazeRun_LocalPoll(&m,1U));
    assert(MazeRun_LocalPoll(&m,31U));
    assert(local_state==LOCAL_OFF); /* Held at boot: release alone cannot enter. */
    click(&m,100U);
    assert(local_state==LOCAL_SELECT && m.selected==1U && locked && led);
    assert(MazeRun_LocalPoll(&m,260U) && !led); /* 50 ms on, then off. */
    count_l=(int32_t)((uint32_t)(INT32_MAX-10)+(uint32_t)(LOCAL_MODE_COUNTS-1));
    assert(MazeRun_LocalPoll(&m,270U) && m.selected==1U); /* just below one detent */
    count_l=(int32_t)((uint32_t)(INT32_MAX-10)+(uint32_t)LOCAL_MODE_COUNTS);
    assert(MazeRun_LocalPoll(&m,280U) && m.selected==2U && led); /* one physical detent */
    assert(MazeRun_LocalPoll(&m,329U) && led);
    assert(MazeRun_LocalPoll(&m,330U) && !led);
    assert(MazeRun_LocalPoll(&m,380U) && led);
    assert(MazeRun_LocalPoll(&m,430U) && !led);
    assert(MazeRun_LocalPoll(&m,1280U) && led);
    count_l=INT32_MAX-10;
    assert(MazeRun_LocalPoll(&m,1290U) && m.selected==1U);
    count_l-=LOCAL_MODE_COUNTS;
    assert(MazeRun_LocalPoll(&m,1300U) && m.selected==4U);
    count_l+=LOCAL_MODE_COUNTS;
    assert(MazeRun_LocalPoll(&m,1310U) && m.selected==1U);
    count_r=2*LOCAL_MODE_COUNTS+LOCAL_MODE_COUNTS/6;
    assert(MazeRun_LocalPoll(&m,1320U) && m.selected==3U);
    count_r=3*LOCAL_MODE_COUNTS;
    assert(MazeRun_LocalPoll(&m,1330U) && m.selected==4U); /* retained fractional detent */
    locked=0U;
    assert(MazeRun_LocalPoll(&m,1340U) && locked);
    cal_valid=0U;
    click(&m,1400U);
    assert(local_state==LOCAL_SELECT && !strcmp(MazeRun_StateText(),"NEED_IR_CALIB"));
    assert(MazeRun_LocalPoll(&m,1600U-10U) && !led); /* Error distinct from mode pulses. */
    cal_valid=1U; open_l90=4000U;
    click(&m,1600U);
    assert(local_state==LOCAL_SELECT && !strcmp(MazeRun_StateText(),"L90_OPEN_RANGE"));
    open_l90=50U;
    key=1U;
    assert(MazeRun_LocalPoll(&m,1800U));
    assert(MazeRun_LocalPoll(&m,1830U));
    assert(local_state==LOCAL_WAIT_HAND && local_hand_threshold==250U);
    assert(!strcmp(MazeRun_StateText(),"CONFIRMED: L90") && led && !m.armed);
    /* Holding cannot undo confirmation; releasing must only rearm the key. */
    assert(MazeRun_LocalPoll(&m,2300U) && local_state==LOCAL_WAIT_HAND && led);
    key=0U;
    assert(MazeRun_LocalPoll(&m,2310U));
    assert(MazeRun_LocalPoll(&m,2340U) && local_state==LOCAL_WAIT_HAND && m.armed && led);
    count_r+=600;
    assert(MazeRun_LocalPoll(&m,2400U) && m.selected==4U && led); /* selection frozen */
    click(&m,2500U);
    assert(local_state==LOCAL_SELECT && m.selected==4U); /* deliberate second press cancels */
    click(&m,2700U);
    assert(local_state==LOCAL_WAIT_HAND && led);
    assert(MazeRun_LocalExit(&m,2900U));
    assert(local_state==LOCAL_OFF && m.selected==MODE_MENU_NO_SELECTION && !led);
    assert(!MazeRun_LocalExit(&m,2910U));
    m.focus=0U; /* SPP already owns the regular menu. */
    assert(!MazeRun_LocalPoll(&m,2920U));
    puts("PASS PA0 debounce, encoder wrap/remainder, LED pattern, calibration, motor lock, SPP exit");
}

static void hand_test(void) {
    IR_WallSnapshot s={0};
    local_reset_hand();
    local_hand_threshold=250U;
    s.scan_count=1U; s.ema10_adc[IR_WALL_L90]=251U;
    assert(!local_hand_detect(&s,0U)); /* Already covered at confirm cannot start. */
    s.scan_count++; s.ema10_adc[IR_WALL_L90]=250U;
    assert(!local_hand_detect(&s,10U) && local_hand_ready);
    s.scan_count++; s.ema10_adc[IR_WALL_L90]=251U;
    assert(!local_hand_detect(&s,20U));
    assert(!local_hand_detect(&s,100U)); /* Same scan cannot qualify. */
    s.scan_count++; s.ema10_adc[IR_WALL_L90]=249U;
    assert(!local_hand_detect(&s,101U));
    s.scan_count++; s.ema10_adc[IR_WALL_L90]=350U;
    assert(!local_hand_detect(&s,110U));
    s.scan_count++;
    assert(!local_hand_detect(&s,120U));
    s.scan_count++;
    assert(!local_hand_detect(&s,139U)); /* Strict 30 ms debounce. */
    s.scan_count++;
    assert(local_hand_detect(&s,140U));
    local_reset_hand();
    assert(!local_hand_ready && !local_hand_timing && !local_hand_samples);
    assert(LOCAL_COUNTDOWN_SEC==2U);
    puts("PASS L90 clear-before-trigger, strict threshold, fresh samples and debounce");
}

static void countdown_setup(void) {
    local_state=LOCAL_RUN;
    phase=COUNTDOWN;
    phase_ms=1000U;
    countdown_seconds=last_countdown=2U;
    failure=0;
    locked=1U;
    mode=2U;
    run_mpu=&test_mpu;
    memset(&test_mpu,0,sizeof test_mpu);
    test_mpu.calibrated=1U;
    speed_l=speed_r=gyro=0.0f;
    saved_l=saved_r=center_l=center_r=550U;
    local_hand_threshold=250U;
    memset(&snapshot,0,sizeof snapshot);
    snapshot.scan_count=1U;
    snapshot.ema10_adc[IR_WALL_L90]=500U;
    snapshot.ema10_adc[IR_WALL_L0]=snapshot.ema10_adc[IR_WALL_R0]=550U;
}
static void countdown_test(void) {
    countdown_setup();
    countdown(1000U); assert(led && phase==COUNTDOWN && locked);
    countdown(1250U); assert(!led);
    countdown(1500U); assert(led);
    countdown(1625U); assert(!led);
    countdown(2000U); assert(led);
    countdown(2083U); assert(!led);
    countdown(2500U); assert(led);
    countdown(2550U); assert(!led);
    snapshot.ema10_adc[IR_WALL_L90]=250U;
    countdown(2999U); assert(phase==COUNTDOWN && locked);
    countdown(3000U); assert(phase==OBSERVE && locked);
    countdown_setup();
    countdown(3000U); assert(phase==FAILED && locked && !strcmp(failure,"HAND_NOT_CLEAR"));
    countdown_setup();
    speed_l=200.0f;
    countdown(2000U); assert(phase==FAILED && locked && !strcmp(failure,"COUNTDOWN_NOT_STILL"));
    puts("PASS actual 2-second countdown, accelerating LED, hand-clear and stationarity guards");
}

static void map_test(void) {
    uint8_t blob[MAZE_PERSIST_MAX];
    MazeGrid restored;
    assert(Maze_Init(&grid,3U,2U,0U,2U,0U,1U));
    assert(!map_has_observations());
    for(uint8_t y=0;y<grid.size;y++)for(uint8_t x=0;x<grid.size;x++){
        if(y+1U<grid.size)assert(Maze_SetEdge(&grid,x,y,0U,0U));
        if(x+1U<grid.size)assert(Maze_SetEdge(&grid,x,y,1U,0U));
    }
    assert(map_has_observations());
    phase=IDLE; mode=2U; dir=0U; returning=seen_goal=0U; steps=0U;
    grid.solved_flag=1U;
    assert(update_and_flood(0U,0U,5U,1U)); /* North open -> wall, east stays open. */
    assert((grid.walls[0][0]&WALL_N) && (grid.walls[1][0]&WALL_S));
    assert(!grid.solved_flag && next_dir==1U && grid.visited[0][0]);
    assert(put_wall_at(0U,0U,0U,0U,0U)); /* Moving lookahead cannot overwrite known edge. */
    assert(grid.walls[0][0]&WALL_N);
    assert(update_and_flood(0U,0U,3U,1U)); /* North wall -> open, east becomes wall. */
    assert(!(grid.walls[0][0]&WALL_N) && !(grid.walls[1][0]&WALL_S));
    assert((grid.walls[0][0]&WALL_E) && (grid.walls[0][1]&WALL_W));
    assert(next_dir==0U && Maze_CanMove(&grid,0U,0U,next_dir,MAZE_FLOOD_VERIFIED));
    assert(put_wall_at(0U,0U,3U,0U,1U) && (grid.walls[0][0]&WALL_W));
    size_t n=Maze_SerializePersist(&grid,blob,sizeof blob);
    assert(n && Maze_DeserializePersist(&restored,blob,n));
    assert(restored.walls[0][0]==grid.walls[0][0] && restored.walls[0][1]==grid.walls[0][1]);
    puts("PASS map revision both directions, symmetric edges, flood replan, boundary and persistence payload");
}

static void speed_migration_test(void) {
    MazeGrid original;
    assert(Maze_Init(&original,3U,2U,1U,2U,1U,0U));
    assert(Maze_SetEdge(&original,0U,0U,0U,0U));
    size_t n=Maze_SerializePersist(&original,map_flash,sizeof map_flash);
    assert(n);
    map_flash[4]=2U;
    map_flash[n]=5000U & 255U; map_flash[n+1]=5000U >> 8;
    map_flash[n+2]=7000U & 255U; map_flash[n+3]=7000U >> 8;
    map_flash_len=(uint16_t)(n+4U);
    MazeRun_Init();
    assert(flash_ok && grid.size==3U && grid.gx1==2U);
    assert(Maze_CanMove(&grid,0U,0U,0U,MAZE_FLOOD_VERIFIED));
    assert(explore_pps==MAZE_RUN_SLOW_DEFAULT_PPS && fast_pps==MAZE_RUN_FAST_DEFAULT_PPS);
    map_flash[4]=MAZE_MAP_SPEED_VERSION;
    map_flash[n]=900U & 255U; map_flash[n+1]=900U >> 8;
    map_flash[n+2]=2267U & 255U; map_flash[n+3]=2267U >> 8;
    MazeRun_Init();
    assert(flash_ok && explore_pps==900U && fast_pps==2267U);
    assert(Maze_CanMove(&grid,0U,0U,0U,MAZE_FLOOD_VERIFIED));
    puts("PASS v2 map migration keeps walls and resets stale PPS; v3 retains valid settings");
}

static void information_frontier_test(void) {
    assert(Maze_Init(&grid,3U,2U,2U,2U,2U,2U));
    /* All edges are observed except one, including the centre's four
       edges. Centre remains physically unvisited. */
    for(uint8_t y=0;y<grid.size;y++)for(uint8_t x=0;x<grid.size;x++){
        if(y+1U<grid.size && !(x==2U && y==1U))
            assert(Maze_SetEdge(&grid,x,y,0U,0U));
        if(x+1U<grid.size)assert(Maze_SetEdge(&grid,x,y,1U,0U));
    }
    assert(grid.known[1][1]==15U && !grid.visited[1][1]);
    grid.visited[1][2]=1U; /* Visiting an incomplete cell is not enough. */
    for(uint8_t m=0U;m<2U;m++){
        assert(Maze_FloodFillFrontier(&grid,(MazeFloodMode)m));
        assert(grid.flood[1][2]==0U && grid.flood[2][2]==0U);
        assert(grid.flood[1][1]==1U && grid.flood[0][0]==3U);
        assert(Maze_NextExploreDir(&grid,1U,1U,1U,1U)==1U);
    }
    /* A single reciprocal observation resolves both incomplete cells. */
    assert(Maze_SetEdge(&grid,2U,1U,0U,1U));
    assert(grid.known[1][2]==15U && grid.known[2][2]==15U);
    assert(Maze_FloodFillFrontier(&grid,MAZE_FLOOD_OPTIMISTIC));
    for(uint8_t y=0;y<grid.size;y++)for(uint8_t x=0;x<grid.size;x++)
        assert(grid.flood[y][x]==MAZE_INF);
    assert(!grid.visited[1][1] && !grid.visited[2][2]);
    /* Run Slow end_mode=2 returns once information is complete,
       rather than making a detour to mark every cell visited. */
    mode=2U; phase=IDLE; dir=0U; seen_goal=returning=full_map_done=0U; steps=5U;
    assert(update_and_flood(2U,2U,0U,1U));
    assert(seen_goal && returning && full_map_done && next_dir==3U);
    assert(!grid.visited[1][1]);
    puts("PASS information frontier skips unvisited complete cells, keeps incomplete visited cells, returns on completion");
}

int main(void) {
    information_frontier_test();
    menu_test();
    hand_test();
    countdown_test();
    map_test();
    speed_migration_test();
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        (work / "stm32f4xx.h").write_text(CMSIS_STUB)
        source = work / "local_maze.c"
        source.write_text(HARNESS)
        binary = work / "local_maze"
        subprocess.run([
            os.environ.get("CC", "gcc"), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
            "-Wno-sign-compare", "-ffunction-sections", "-fdata-sections",
            "-DMODE_MENU_ONLY",
            "-I", str(work), "-I", str(ROOT / "include"), "-I", str(ROOT / "src"),
            str(source), str(ROOT / "src" / "mode_menu.c"),
            str(ROOT / "src" / "maze_core.c"), "-Wl,--gc-sections", "-lm", "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
