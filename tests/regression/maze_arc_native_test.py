"""Exercise the Run Slow turn and pose handoff with simulated sensors."""
import os
from pathlib import Path
import subprocess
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
static uint8_t locked, key;
static IR_WallSnapshot sensors;
static MPU6050_Handle_t mpu;

uint32_t Board_GetClockFault(void) { return 0U; }
uint8_t Board_ButtonPressed(void) { return key; }
void Motor_LockOutputs(void) { locked = 1U; }
uint8_t Motor_OutputsLocked(void) { return locked; }
void Motor_Brake(void) {}
void Motor_SetPairPermille(int16_t left, int16_t right) { (void)left; (void)right; }
void Motor_GetAppliedPairPermille(int16_t *left, int16_t *right) { *left = *right = 0; }
int32_t Encoder_GetLeftCount(void) { return count_l; }
int32_t Encoder_GetRightCount(void) { return count_r; }
float Encoder_GetLeftSpeedPPS(void) { return speed_l; }
float Encoder_GetRightSpeedPPS(void) { return speed_r; }
uint32_t millis(void) { return 0U; }
void BT_Printf(const char *fmt, ...) { (void)fmt; }
IR_WallStatus Control_GetWallIRSnapshot(IR_WallSnapshot *out) { *out = sensors; return IR_WALL_VALID; }
uint8_t DriveBase_ReadIMU(const MPU6050_Handle_t *handle, float *a, float *g) {
    assert(handle == &mpu); *a = imu_yaw; *g = imu_gz; return 1U;
}
void DriveBase_StepFrontAlign(DriveWheel_Pair *pair, float l, float r, float pwm) {
    (void)pair; (void)l; (void)r; (void)pwm;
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
    seen_goal = returning = 0U;
    arc_started_pending = arc_pose_pending = 0U;
    north_yaw = target_yaw = imu_yaw = 175.0f;
    imu_gz = 0.0f;
    locked = key = 0U;
    count_l = count_r = 0;
    speed_l = speed_r = 180.0f * TURN_ARC_COUNTS_PER_MM;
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
    for(unsigned ms=1; ms<=650U && phase==STRAIGHT; ++ms) {
        float mm=180.0f*0.001f*ms;
        count_l=count_r=lroundf(mm*TURN_ARC_COUNTS_PER_MM);
        uint16_t adc=(landmark && mm<43.0f)?450U:10U;
        sensors.raw_adc[turn==3U?IR_WALL_L0:IR_WALL_R0]=adc;
        ++sensors.scan_count;
        MazeRun_Tick();
    }
}

static void complete_turn(uint8_t turn) {
    setup(turn);
    arm_arc();
    assert(arc_armed && arc_dir==turn);
    approach_turn(turn,1U);
    assert(phase==ARC && arc_approach.event==LC_EDGE_WALL && steps==0U);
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
    }
    assert(phase==STRAIGHT && arc_pose_pending && !locked);
    assert(straight_offset_counts>1000 && straight_offset_counts<1300);
    assert(report_arc() && report_arc());
    assert(px==2U && py==2U && dir==turn && steps==1U && grid.visited[2][2]);
    count_l=start_l+ONEBOX_TARGET_L-straight_offset_counts;
    count_r=start_r+ONEBOX_TARGET_L-straight_offset_counts;
    MazeRun_Tick();
    assert(phase==BRAKE && brake_next==ARRIVED && straight_position()==ONEBOX_TARGET_L);
}

int main(void) {
    complete_turn(1U);
    complete_turn(3U);

    setup(3U); grid.known[2][2]&=~1U; arm_arc(); assert(!arc_armed);
    setup(3U); explore_pps=2000U; arm_arc(); assert(!arc_armed);
    setup(3U); assert(Maze_SetGoal(&grid,2U,2U,2U,2U)); arm_arc(); assert(!arc_armed);
    setup(3U); arm_arc(); approach_turn(3U,0U);
    assert(phase==STRAIGHT && !arc_armed && steps==0U);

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
    return 0;
}
"""


def main():
    sources = (
        "maze_core", "turn_arc_core", "turn_arc_approach", "longitudinal_cal_core",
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
            "-Wl,--gc-sections", "-lm", "-o", str(binary),
        ], check=True)
        subprocess.run([str(binary)], check=True)
    print("PASS Run Slow turn arc, pose handoff, fallback and PA0 stop")


if __name__ == "__main__":
    main()
