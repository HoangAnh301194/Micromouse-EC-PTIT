#if defined(MODE_MENU_ONLY)
#include "turn_arc.h"
#include "turn_arc_core.h"
#include "turn_arc_approach.h"
#include "drive_base.h"
#if defined(USE_MPROF_CONTROLLER)
#include "mprof_maze_adapter.h"
#endif
#include "double_wall.h"
#include "front_align.h"
#include "diag_straight.h"
#include "encoder_onebox.h"
#include "flash_storage.h"
#include "maze_run.h"
#include "mode_test_resources.h"
#include "control.h"
#include "encoder.h"
#include "motor.h"
#include "board.h"
#include "system_timer.h"
#include "bt_debug.h"
#include "stm32f4xx.h"
#include <math.h>
#include <string.h>

enum { TA_IDLE, TA_APPROACH, TA_ARC, TA_BRAKE };
#define TA_APPROACH_TIMEOUT_MS 6000U
#define TA_SPEED_LIMIT_MM_S 1000.0f
#define TA_STALL_MS 150U
#define TA_LOG_MS 50U
#define TA_EXIT_TOLERANCE_DEG 5.0f
#define TA_FRONT_SAT_ADC 4000U
#define TA_PPS_TO_DPS (57.2957795f / (TURN_ARC_COUNTS_PER_MM * TURN_ARC_WHEEL_BASE_MM))

typedef struct {
    uint8_t feature, side; /* Side 0 follows turn direction, 1 left, 2 right. */
    uint16_t landmark10, lead10;
} TA_Course;

typedef struct {
    float yaw, gz, gyro_enc, sp_l, sp_r;
    float peak_resid, peak_dgz;
    uint32_t scan;
    uint16_t adc[IR_WALL_CHANNELS], front_pk_l, front_pk_r;
    uint8_t stage, imu, ir;
} TA_Sample;

static TurnArc_Config cfg;
static TA_Course course;
static uint8_t cfg_init;
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
#include "turn_arc_timed_core.h"
static TurnArc_Timed timed_arc;
#endif
static TurnArc_State arc;
static TAA_State approach;
static DriveWheel_Pair ta_wheels;
static MPU6050_Handle_t *ta_mpu = 0;
static Flash_FACenter front_ref;
static TA_Sample sample;

static volatile uint8_t phase;
static volatile uint8_t key_latch, result_pending, edge_pending, trigger_pending;
static const char *reason;
static uint32_t started, lease, ticks, last_log, edge_ms, trigger_ms;
static int32_t start_l, start_r, last_l, last_r, dl, dr;
static uint16_t stall_l, stall_r, brake_settle_ticks;
static uint8_t front_near, arc_started, approach_lc_flash;
static float start_yaw, previous_yaw, arc_start_mm, brake_target_counts;
/* Curve-only pose projection; post-arc stopping distance is deliberately separate. */
static float arc_track_last_mm,arc_track_forward_mm,arc_track_out_mm;
#if defined(USE_MPROF_CONTROLLER)
static TurnArc_IdealPose test_path_model;
#endif

static uint32_t lock(void) { uint32_t x = __get_PRIMASK(); __disable_irq(); return x; }
static void unlock(uint32_t x) { if (!x) __enable_irq(); }

/* Mode 7 starts with the production MProf 90-degree arc settings. The
 * landmark/lead course remains independent; direct arc starts from rest. */
static void get_test_preset(uint8_t kind, int8_t dir, TurnArc_Config *out)
{
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
    TurnArc_GetTimedPreset(kind,dir,out);
    return;
#endif
#if defined(USE_MPROF_CONTROLLER)
    if (kind == TURN_ARC_SS90E || kind == TURN_ARC_SS90F) {
        TurnArc_Config nominal;
        TurnArc_GetPreset(kind, dir, &nominal);
        float mode_speed = fmaxf(TURN_ARC_MAZE_SPEED_MM_S, nominal.speed_mm_s);
        if (TurnArc_GetMaze90Config(kind, dir, mode_speed, 0U, 1U, out)) return;
    }
#endif
    TurnArc_GetPathPreset(kind, dir, out);
}

static void ensure_cfg(void)
{
    if (!cfg_init) {
        get_test_preset(TURN_ARC_SS90E, 1, &cfg);
        cfg_init = 1U;
    }
}

uint8_t TA_Busy(void) { return phase != 0U; }

static uint8_t selected(const ModeMenu *m)
{
    return m && m->page == MODE_MENU_PAGE_TURN &&
           m->active_encoder_option < MODE_MENU_TURN_DIAG;
}

static TAA_Config approach_config(const TurnArc_Config *turn, const TA_Course *plan);

void TA_SelectPreset(uint8_t kind)
{
    uint32_t x = lock();
    ensure_cfg();
    if (!phase && !result_pending && kind < TURN_ARC_KIND_COUNT && cfg.kind != kind) {
        get_test_preset(kind, cfg.dir, &cfg);
        course = (TA_Course){0};
    }
    unlock(x);
}

void TA_Report(void)
{
    ensure_cfg();
    TAA_Config plan = approach_config(&cfg, &course);
    uint8_t course_ok = TAA_ConfigValid(&plan) &&
        cfg.speed_mm_s <= TA_SPEED_LIMIT_MM_S;
    BT_Printf("TURN,VALUES,kind=%u,name=%s,dir=%d,speed10=%u,max_w10=%u,alpha=%u,entry10=%u,exit10=%u,akp100=%u,gkp100=%u,hkp100=%u,max_pwm=%u,busy=%u,feature=%u,side=%u,landmark10=%u,lead10=%u,course_ok=%u,measured_brake=%u\r\n",
              (unsigned)cfg.kind, TurnArc_KindName(cfg.kind), (int)cfg.dir,
              (unsigned)(cfg.speed_mm_s * 10.0f + 0.5f),
              (unsigned)(cfg.max_w_dps * 10.0f + 0.5f),
              (unsigned)(cfg.alpha_dps2 + 0.5f),
              (unsigned)(cfg.entry_mm * 10.0f + 0.5f),
              (unsigned)(cfg.exit_mm * 10.0f + 0.5f),
              (unsigned)(cfg.angle_kp * 100.0f + 0.5f),
              (unsigned)(cfg.gyro_rate_kp * 100.0f + 0.5f),
              (unsigned)(cfg.heading_kp * 100.0f + 0.5f),
              (unsigned)cfg.max_pwm, (unsigned)phase,
              (unsigned)course.feature, (unsigned)course.side,
              (unsigned)course.landmark10, (unsigned)course.lead10, (unsigned)course_ok, (unsigned)cfg.measured_brake);
}

static TAA_Config approach_config(const TurnArc_Config *turn, const TA_Course *plan)
{
    return (TAA_Config){
        plan->side == 0U ? turn->dir : (plan->side == 1U ? 1 : -1),
        plan->feature, plan->landmark10 * 0.1f, plan->lead10 * 0.1f
    };
}

static void stop(const char *why, uint8_t brake)
{
    reason = why;
    arc.phase = TURN_ARC_PHASE_IDLE;
    arc.v_ref_mm_s = 0.0f;
    arc.w_target_dps = 0.0f;
    arc.w_cmd_dps = 0.0f;
    arc.left_ref_pps = 0.0f;
    arc.right_ref_pps = 0.0f;
    if (brake) {
        if (strcmp(why, "DONE") == 0 && sample.imu) {
            /* Closed-loop active stop: decelerate smoothly to a target stop position
             * while locking exit heading at target_angle_deg (no freewheel coast!). */
            float v_mm_s = 0.5f * (sample.sp_l + sample.sp_r) / TURN_ARC_COUNTS_PER_MM;
            if (v_mm_s < 0.0f) v_mm_s = 0.0f;
            float stop_mm = (v_mm_s * v_mm_s) / (2.0f * 5200.0f);
            if (stop_mm < 8.0f) stop_mm = 8.0f;
            if (stop_mm > 70.0f) stop_mm = 70.0f;
            brake_target_counts = 0.5f * (float)(dl + dr) + stop_mm * TURN_ARC_COUNTS_PER_MM;
            brake_settle_ticks = 0U;
            phase = TA_BRAKE;
            ticks = 0U;
        } else {
            DriveBase_ResetWheels(&ta_wheels);
            Motor_Brake();
            phase = TA_BRAKE;
            ticks = 0U;
        }
    } else {
        DriveBase_ResetWheels(&ta_wheels);
        Motor_LockOutputs();
        phase = TA_IDLE;
        result_pending = 1U;
    }
}

void TA_Abort(void)
{
    uint32_t x = lock();
    if (phase) stop("STOP", 0U);
    unlock(x);
}

void TA_Ping(void)
{
    uint32_t x = lock();
    lease = millis();
    unlock(x);
}

uint8_t TA_SuppressKey(void)
{
    if (!key_latch) return 0U;
    if (!Board_ButtonPressed()) key_latch = 0U;
    return 1U;
}

void TA_Start(const ModeMenu *menu, uint8_t resources, uint32_t now)
{
    ensure_cfg();
    if (!selected(menu) || phase || result_pending ||
        EncoderOneBox_IsRunning() || DW_Busy() || FA_Busy() || DIAG_Busy() || MazeRun_Busy() ||
        !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() ||
        !Control_IsRunning() ||
        resources != (TEST_RES_IR | TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR) ||
        cfg.kind != menu->active_encoder_option ||
        !TurnArc_ConfigValid(&cfg)) {
        BT_SendString("TURN,REJECT,reason=NOT_IDLE_OR_CONFIG\r\n");
        return;
    }

    TAA_Config plan = approach_config(&cfg, &course);
    if (!TAA_ConfigValid(&plan)) {
        BT_SendString("TURN,REJECT,reason=COURSE_REQUIRED\r\n");
        return;
    }
    if (cfg.speed_mm_s > TA_SPEED_LIMIT_MM_S) {
        BT_SendString("TURN,REJECT,reason=SPEED_LIMIT\r\n");
        return;
    }

    float yaw_deg = 0.0f, gz_dps = 0.0f;
    if (!ta_mpu || !ta_mpu->calibrated || ta_mpu->calibrating ||
        !DriveBase_ReadIMU(ta_mpu, &yaw_deg, &gz_dps) || !isfinite(yaw_deg) || !isfinite(gz_dps)) {
        BT_SendString("TURN,REJECT,reason=MPU_NOT_READY\r\n");
        return;
    }
    if (fabsf(gz_dps) > 3.0f) {
        BT_SendString("TURN,REJECT,reason=MPU_NOT_STILL\r\n");
        return;
    }
    if (fabsf(Encoder_GetLeftSpeedPPS()) >= 150.0f ||
        fabsf(Encoder_GetRightSpeedPPS()) >= 150.0f) {
        BT_SendString("TURN,REJECT,reason=WHEELS_MOVING\r\n");
        return;
    }
    if (Flash_LoadFrontCenter(&front_ref) != FLASH_OK ||
        !front_ref.l90 || front_ref.l90 >= 4095U || !front_ref.r90 || front_ref.r90 >= 4095U ||
        front_ref.wall_on_l90 <= front_ref.wall_off_l90 ||
        front_ref.wall_on_r90 <= front_ref.wall_off_r90) {
        BT_SendString("TURN,REJECT,reason=NEED_FA_CALIB\r\n");
        return;
    }
    IR_WallSnapshot ir;
    if (Control_GetWallIRSnapshot(&ir) != IR_WALL_VALID) {
        BT_SendString("TURN,REJECT,reason=IR_NOT_READY\r\n");
        return;
    }
    uint16_t fl = ir.ema10_adc[IR_WALL_L90], fr = ir.ema10_adc[IR_WALL_R90];
    if ((fl >= front_ref.l90 && fr >= front_ref.r90) || fl >= TA_FRONT_SAT_ADC || fr >= TA_FRONT_SAT_ADC) {
        BT_SendString("TURN,REJECT,reason=FRONT_NEAR\r\n");
        return;
    }
    uint8_t direct_arc = (plan.landmark_mm <= 0.0f) ? 1U : 0U;
    if (!direct_arc && !TAA_Start(&approach, &plan)) {
        BT_SendString("TURN,REJECT,reason=COURSE_REQUIRED\r\n");
        return;
    }

    /* Use MazeRun's calibrated side profile for a real approach, while
     * keeping the explicitly entered standalone marker/lead geometry. */
    approach_lc_flash = 0U;
    if (!direct_arc && cfg.measured_brake) {
        LC_Config loaded;
        if (Flash_LoadLCConfig(&loaded) == FLASH_OK) {
            LC_SideConfig *cal = plan.side > 0 ? &loaded.left : &loaded.right;
            if (cal->enabled) {
                if (plan.side > 0) approach.lc_cfg.left = *cal;
                else approach.lc_cfg.right = *cal;
                approach.lc_cfg.t_delay_s = loaded.t_delay_s;
                approach_lc_flash = 1U;
            }
        }
    }

#if defined(USE_MPROF_CONTROLLER)
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
    {
        static uint8_t cached_valid = 0U;
        static uint8_t cached_kind = 0U;
        static int8_t cached_dir = 0;
        static TurnArc_Timed cached_timed;
        static TurnArc_IdealPose cached_pose;
        if (!cached_valid || cached_kind != cfg.kind || cached_dir != cfg.dir) {
            if (!TurnArc_TimedStart(&cached_timed, &cfg) || !TurnArc_TimedModel(&cfg, &cached_pose)) {
                BT_SendString("TURN,REJECT,reason=TIMED_MODEL_INVALID\r\n");
                return;
            }
            cached_valid = 1U;
            cached_kind = cfg.kind;
            cached_dir = cfg.dir;
        }
        timed_arc = cached_timed;
        test_path_model = cached_pose;
        timed_arc.turn_s = 0.0f;
    }
    /* TurnArc_TimedModel() can block for tens of ms (up to ~81 ms for SS180).
       Wait briefly for a fresh valid IMU sample and refresh `now` before
       unlocking the motors so tick 0 never sees a stale MPU reading. */
    {
        uint32_t wait_t0 = millis();
        uint8_t imu_ok = 0U;
        while ((uint32_t)(millis() - wait_t0) < 25U) {
            if (DriveBase_ReadIMU(ta_mpu, &yaw_deg, &gz_dps) &&
                isfinite(yaw_deg) && isfinite(gz_dps)) {
                imu_ok = 1U;
                break;
            }
        }
        if (!imu_ok) {
            BT_SendString("TURN,REJECT,reason=MPU_NOT_READY\r\n");
            return;
        }
        if (fabsf(gz_dps) > 3.0f) {
            BT_SendString("TURN,REJECT,reason=MPU_NOT_STILL\r\n");
            return;
        }
        now = millis();
    }
    BT_Printf("TURN,TIMED_CFG,kind=%u,T_ms=%lu,peak10=%ld,ideal_fwd10=%ld,ideal_out10=%ld\r\n",
        cfg.kind,(unsigned long)lroundf(timed_arc.duration_s*1000.0f),(long)lroundf(timed_arc.peak_dps*10.0f),
        (long)lroundf(test_path_model.forward_mm*10.0f),(long)lroundf(cfg.dir*test_path_model.left_mm*10.0f));
#else
    if(cfg.kind>=TURN_ARC_SS180 && !TurnArc_PathModel(&cfg,&test_path_model)){
        BT_SendString("TURN,REJECT,reason=PATH_MODEL_INVALID\r\n");return;
    }
#endif
#endif
    uint32_t x = lock();
    if (!Motor_OneBoxUnlockOutputs()) {
        unlock(x);
        BT_SendString("TURN,REJECT,reason=MOTOR_UNLOCK_FAILED\r\n");
        return;
    }
    DriveBase_ResetWheels(&ta_wheels);
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_Reset();
#endif
    if (direct_arc) {
        TurnArc_Start(&arc, &cfg, yaw_deg);
    } else {
        TurnArc_Reset(&arc);
        arc.target_angle_deg = TurnArc_TargetAngleDeg(cfg.kind, cfg.dir);
    }
    start_l = last_l = Encoder_GetLeftCount();
    start_r = last_r = Encoder_GetRightCount();
    dl = dr = 0;
    stall_l = stall_r = 0U;
    front_near = edge_pending = trigger_pending = 0U;
    arc_started = direct_arc;
    start_yaw = previous_yaw = yaw_deg;
    arc_start_mm = 0.0f;
    arc_track_last_mm=arc_track_forward_mm=arc_track_out_mm=0.0f;
    sample = (TA_Sample){0};
    sample.stage = direct_arc ? TA_ARC : TA_APPROACH;
    sample.gz = gz_dps;
    started = lease = last_log = now;
    ticks = 0U;
    phase = direct_arc ? TA_ARC : TA_APPROACH;
    unlock(x);

    BT_Printf("TURN,START,kind=%u,name=%s,dir=%d,speed_mm_s=%u,max_w_dps=%u,alpha_dps2=%u,entry_mm=%u,exit_mm=%u,target_deg=%d,max_pwm=%u,feature=%u,side=%u,landmark10=%u,lead10=%u,fl_ref=%u,fr_ref=%u,measured_brake=%u,direct_arc=%u,lc_flash=%u\r\n",
              (unsigned)cfg.kind, TurnArc_KindName(cfg.kind), (int)cfg.dir,
              (unsigned)(cfg.speed_mm_s + 0.5f), (unsigned)(cfg.max_w_dps + 0.5f),
              (unsigned)(cfg.alpha_dps2 + 0.5f), (unsigned)(cfg.entry_mm + 0.5f),
              (unsigned)(cfg.exit_mm + 0.5f), (int)arc.target_angle_deg,
              (unsigned)cfg.max_pwm, (unsigned)course.feature, (unsigned)course.side,
              (unsigned)course.landmark10, (unsigned)course.lead10,
              (unsigned)front_ref.l90, (unsigned)front_ref.r90,
              (unsigned)cfg.measured_brake, (unsigned)direct_arc, (unsigned)approach_lc_flash);
}

static uint8_t capture_sample(void)
{
    sample.stage = phase;
    sample.sp_l = Encoder_GetLeftSpeedPPS();
    sample.sp_r = Encoder_GetRightSpeedPPS();
    sample.gyro_enc = (sample.sp_r - sample.sp_l) * TA_PPS_TO_DPS;

    float yaw, gz;
    uint8_t previous_valid = sample.imu;
    sample.imu = DriveBase_ReadIMU(ta_mpu, &yaw, &gz) && isfinite(yaw) && isfinite(gz);
    if (sample.imu) {
        sample.yaw += DriveHeading_WrapDeg(yaw - previous_yaw);
        previous_yaw = yaw;
        if (previous_valid) sample.peak_dgz = fmaxf(sample.peak_dgz, fabsf(gz - sample.gz));
        sample.gz = gz;
        sample.peak_resid = fmaxf(sample.peak_resid, fabsf(gz - sample.gyro_enc));
    }

    IR_WallSnapshot ir;
    sample.ir = Control_GetWallIRSnapshot(&ir) == IR_WALL_VALID;
    if (!sample.ir || sample.scan == ir.scan_count) return 0U;
    sample.scan = ir.scan_count;
    memcpy(sample.adc, ir.raw_adc, sizeof(sample.adc));
    uint16_t fl = ir.ema10_adc[IR_WALL_L90], fr = ir.ema10_adc[IR_WALL_R90];
    if (fl > sample.front_pk_l) sample.front_pk_l = fl;
    if (fr > sample.front_pk_r) sample.front_pk_r = fr;

    /* The approach uses the calibrated center range. During the turn one eye may
     * sweep a side wall, so use the stricter close-range pair check. */
    uint32_t close_l = (uint32_t)front_ref.l90 * 13U / 10U;
    uint32_t close_r = (uint32_t)front_ref.r90 * 13U / 10U;
    if (close_l > LC_ADC_MAX) close_l = LC_ADC_MAX;
    if (close_r > LC_ADC_MAX) close_r = LC_ADC_MAX;
    uint8_t near = phase == TA_APPROACH
        ? (fl >= front_ref.l90 && fr >= front_ref.r90)
        : (fl >= close_l && fr >= close_r);
    if (fl >= TA_FRONT_SAT_ADC || fr >= TA_FRONT_SAT_ADC) near = 1U;
    front_near = near ? (uint8_t)(front_near + (front_near < 3U)) : 0U;
    return 1U;
}

static const char *approach_fault(TAA_Status status)
{
    switch (status) {
    case TAA_NO_EVENT: return "NO_EVENT";
    case TAA_LATE: return "LANDMARK_LATE";
    case TAA_LOST_OPEN: return "OPEN_LOST";
    case TAA_YAW: return "YAW_DRIFT";
    default: return "APPROACH_INVALID";
    }
}

static uint8_t step_approach(float dist_mm, uint8_t fresh_ir)
{
    float speed = 0.5f * (sample.sp_l + sample.sp_r) / TURN_ARC_COUNTS_PER_MM;
    TAA_Input in = {dist_mm, speed, sample.yaw, sample.adc[IR_WALL_L0], sample.adc[IR_WALL_R0]};
    LC_EdgeKind prior = approach.event;
    TAA_Status status = TAA_Step(&approach, &in, fresh_ir);
    uint32_t elapsed = millis() - started;
    if (!prior && approach.event) {
        edge_ms = elapsed;
        edge_pending = 1U;
    }
    if (status == TAA_START_ARC) {
        /* At a known location it is safer to abort than to push the start of
         * the preset downstream while waiting for the desired speed. */
        if (speed < 0.75f * cfg.speed_mm_s || speed > 1.25f * cfg.speed_mm_s ||
            fabsf(sample.gz) > 25.0f) {
            stop("ENTRY_SPEED", 1U);
            return 0U;
        }
        TurnArc_Start(&arc, &cfg, start_yaw);
        arc_start_mm = dist_mm;
        arc_track_last_mm=dist_mm;arc_track_forward_mm=arc_track_out_mm=0.0f;
        arc_started = 1U;
        trigger_ms = elapsed;
        trigger_pending = 1U;
        phase = TA_ARC;
        sample.stage = TA_ARC;
        return 1U;
    }
    if (status != TAA_RUNNING || elapsed >= TA_APPROACH_TIMEOUT_MS) {
        stop(status == TAA_RUNNING ? "APPROACH_TIMEOUT" : approach_fault(status), 1U);
        return 0U;
    }

    float base = cfg.speed_mm_s * TURN_ARC_COUNTS_PER_MM;
    int32_t bound = (int32_t)(TAA_TRAVEL_LIMIT_MM * TURN_ARC_COUNTS_PER_MM);
    /* Ramp into the test speed. The sensor/odometry state sets the stop point. */
    base *= DriveProfile_Ramp(&DriveProfile_CorridorDefault, ++ticks, bound, bound, base);
    float steer = DriveHeading_Steer(start_yaw, previous_yaw, sample.gz,
                                    45.0f, 5.0f, 0.45f * base);
    DriveBase_DesaturateDiff(base, steer, TURN_ARC_WHEEL_MAX_PPS, 0.0f,
                             &arc.left_ref_pps, &arc.right_ref_pps);
    arc.v_ref_mm_s = base / TURN_ARC_COUNTS_PER_MM;
    arc.w_cmd_dps = (arc.right_ref_pps - arc.left_ref_pps) * TA_PPS_TO_DPS;
    return 1U;
}

void TA_Tick(void)
{
    if (!phase) return;
    if (Board_ButtonPressed()) { key_latch = 1U; stop("KEY", 0U); return; }
    if (Board_GetClockFault() || Motor_OutputsLocked()) { stop("MOTOR", 0U); return; }
    if ((uint32_t)(millis() - lease) >= ONEBOX_LEASE_TICKS) { stop("HOST_LOST", 0U); return; }

    uint8_t fresh_ir = capture_sample();
    int32_t l = Encoder_GetLeftCount();
    int32_t r = Encoder_GetRightCount();
    dl = l - start_l;
    dr = r - start_r;
    if (phase == TA_BRAKE) {
        if (strcmp(reason, "DONE") != 0 || !sample.imu) {
            if (++ticks >= 100U) {
                if (strcmp(reason, "DONE") == 0 && !sample.imu) reason = "MPU_STALE";
                Motor_LockOutputs();
                phase = TA_IDLE;
                result_pending = 1U;
            }
            return;
        }
        /* Active closed-loop position + heading hold until robot comes to rest on target! */
        float pos_counts = 0.5f * (float)(dl + dr);
        float pos_err = brake_target_counts - pos_counts;
        float v_meas = 0.5f * (sample.sp_l + sample.sp_r);
        float yaw_err = arc.target_angle_deg - sample.yaw;
        if (fabsf(pos_err) <= 8.0f && fabsf(v_meas) <= 50.0f &&
            fabsf(yaw_err) <= 1.2f && fabsf(sample.gz) <= 10.0f) {
            Motor_Brake();
            arc.left_ref_pps = arc.right_ref_pps = 0.0f;
            if (++brake_settle_ticks >= 15U) {
                Motor_LockOutputs();
                phase = TA_IDLE;
                result_pending = 1U;
            }
            return;
        }
        brake_settle_ticks = 0U;
        if (++ticks >= 480U) {
            if (fabsf(yaw_err) > TA_EXIT_TOLERANCE_DEG) reason = "EXIT_YAW";
            Motor_LockOutputs();
            phase = TA_IDLE;
            result_pending = 1U;
            return;
        }
        float max_v_pps = cfg.speed_mm_s * TURN_ARC_COUNTS_PER_MM;
        float v_cmd_pps = 7.5f * pos_err - 0.30f * v_meas;
        if (v_cmd_pps > max_v_pps) v_cmd_pps = max_v_pps;
        if (v_cmd_pps < -380.0f) v_cmd_pps = -380.0f;
        if (fabsf(pos_err) <= 4.0f && fabsf(v_meas) <= 35.0f) v_cmd_pps = 0.0f;

        float w_cmd_dps = 10.0f * yaw_err - 0.90f * sample.gz;
        if (w_cmd_dps > 360.0f) w_cmd_dps = 360.0f;
        if (w_cmd_dps < -360.0f) w_cmd_dps = -360.0f;
        if (fabsf(yaw_err) <= 0.65f && fabsf(sample.gz) <= 7.0f) w_cmd_dps = 0.0f;

        float diff_pps = (w_cmd_dps / TA_PPS_TO_DPS) * 0.5f;
        arc.left_ref_pps = v_cmd_pps - diff_pps;
        arc.right_ref_pps = v_cmd_pps + diff_pps;
#if defined(USE_MPROF_CONTROLLER)
        {
            int16_t b_pwm_l = 0, b_pwm_r = 0;
            MProfDrive_StepPPS(arc.left_ref_pps, arc.right_ref_pps,
                               sample.sp_l, sample.sp_r,
                               sample.gz, sample.imu, 0.0f, 0U,
                               (float)cfg.max_pwm, &b_pwm_l, &b_pwm_r);
            Motor_SetPairPermille(b_pwm_l, b_pwm_r);
        }
#else
        OneBoxGains gl, gr;
        EncoderOneBox_GetGains(&gl, &gr);
        int16_t b_pwm_l = OneBoxSpeedPid_StepSignedFFCap(&ta_wheels.left, &gl, &motion_ff_l,
                                                         arc.left_ref_pps, sample.sp_l, (float)cfg.max_pwm);
        int16_t b_pwm_r = OneBoxSpeedPid_StepSignedFFCap(&ta_wheels.right, &gr, &motion_ff_r,
                                                         arc.right_ref_pps, sample.sp_r, (float)cfg.max_pwm);
        Motor_SetPairPermille(b_pwm_l, b_pwm_r);
#endif
        return;
    }
    if (!sample.imu) { stop("MPU_STALE", 1U); return; }
    if (!sample.ir) { stop("IR_STALE", 1U); return; }
    if (front_near >= 3U) { stop("FRONT_NEAR", 1U); return; }

    stall_l = (fabsf(arc.left_ref_pps) >= 250.0f && l == last_l) ? (stall_l + 1U) : 0U;
    stall_r = (fabsf(arc.right_ref_pps) >= 250.0f && r == last_r) ? (stall_r + 1U) : 0U;
    last_l = l;
    last_r = r;
    if (stall_l >= TA_STALL_MS || stall_r >= TA_STALL_MS) { stop("STALL", 1U); return; }

    float dist_mm = 0.5f * (float)(dl + dr) / TURN_ARC_COUNTS_PER_MM;
    if (phase == TA_APPROACH && !step_approach(dist_mm, fresh_ir)) return;
    if (phase == TA_ARC) {
        float prev_rel_yaw=arc.rel_yaw_deg;
#if defined(USE_MPROF_CONTROLLER)
        uint8_t was_terminal = arc.terminal_settle;
#endif
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
        if (!TurnArc_TimedStep(&timed_arc,&arc,&cfg,dist_mm-arc_start_mm,previous_yaw,sample.gz,TURN_ARC_DT_S)) {
#else
#if defined(USE_MPROF_CONTROLLER)
        if (!TurnArc_StepSpatial(&arc, &cfg, dist_mm - arc_start_mm, previous_yaw, sample.gz,
                0.5f*(sample.sp_l+sample.sp_r)/TURN_ARC_COUNTS_PER_MM,TURN_ARC_DT_S)) {
#else
        if (!TurnArc_Step(&arc, &cfg, dist_mm - arc_start_mm, previous_yaw, sample.gz, TURN_ARC_DT_S)) {
#endif
#endif
            stop("MATH_FAULT", 0U);
            return;
        }

#if defined(USE_MPROF_CONTROLLER)
        if (!was_terminal && arc.terminal_settle) MProfDrive_ResetYawIntegral();
#endif
        if (arc.timed_out) { stop("TIMEOUT", 1U); return; }
        if(cfg.measured_brake){
            TurnArc_ProjectDelta(dist_mm-arc_track_last_mm,prev_rel_yaw,arc.rel_yaw_deg,cfg.dir,
                                 &arc_track_forward_mm,&arc_track_out_mm);
            arc_track_last_mm=dist_mm;
#if defined(USE_MPROF_CONTROLLER)
            if(cfg.kind>=TURN_ARC_SS180){
                if(!TurnArc_PathTrackingOK(&arc,&cfg,dist_mm-arc_start_mm,test_path_model.s_mm)){
                    stop("ARC_POSITION",1U);return;
                }
            }else
#endif
            if(dist_mm<arc_start_mm-2.0f || arc_track_out_mm>TURN_ARC_OUT_MAX_MM){
                stop("ARC_POSITION",1U);return;
            }
        }
        float reverse_limit = cfg.measured_brake ? -8.0f : -12.0f;
        float overshoot_limit = cfg.measured_brake ? -8.0f : -24.0f;
        if (cfg.dir * arc.rel_yaw_deg < reverse_limit || cfg.dir * arc.angle_error_deg < overshoot_limit) {
            stop("ARC_YAW_LIMIT", 1U);
            return;
        }
        if (arc.done) {
#if defined(USE_MPROF_CONTROLLER)
#if defined(USE_MPROF_TIMED_ARC_EXPERIMENT)
            if(1){
#else
            if(cfg.kind>=TURN_ARC_SS180){
#endif
                stop(TurnArc_PathExitOK(&arc,&cfg,arc_track_forward_mm-test_path_model.forward_mm,
                    arc_track_out_mm-cfg.dir*test_path_model.left_mm)?"DONE":"ARC_EXIT_POSE",1U);
                return;
            }
#endif
            stop(TurnArc_ExitSettled(&arc, &cfg) ? "DONE" : "ARC_EXIT_POSE", 1U);
            return;
        }
    }

#if defined(USE_MPROF_CONTROLLER)
    {
        int16_t pwm_l = 0, pwm_r = 0;
        if (phase == TA_ARC) TurnArc_MProfWheelRefs(&cfg, &arc.left_ref_pps, &arc.right_ref_pps);
        MProfDrive_StepPPS(arc.left_ref_pps, arc.right_ref_pps,
                           sample.sp_l, sample.sp_r,
                           sample.gz, sample.imu, 0.0f, 0U,
                           (float)cfg.max_pwm, &pwm_l, &pwm_r);
        Motor_SetPairPermille(pwm_l, pwm_r);
    }
#else
    OneBoxGains gl, gr;
    EncoderOneBox_GetGains(&gl, &gr);
    int16_t pwm_l = OneBoxSpeedPid_StepSignedFFCap(&ta_wheels.left, &gl, &motion_ff_l,
                                                   arc.left_ref_pps, sample.sp_l, (float)cfg.max_pwm);
    int16_t pwm_r = OneBoxSpeedPid_StepSignedFFCap(&ta_wheels.right, &gr, &motion_ff_r,
                                                   arc.right_ref_pps, sample.sp_r, (float)cfg.max_pwm);
    Motor_SetPairPermille(pwm_l, pwm_r);
#endif
}

void TA_Service(uint32_t now, MPU6050_Handle_t *mpu)
{
    ta_mpu = mpu;
    ensure_cfg();
    uint8_t periodic = phase && (uint32_t)(now - last_log) >= TA_LOG_MS;
    if (!periodic && !edge_pending && !trigger_pending && !result_pending) return;

    uint32_t x = lock();
    uint8_t edge = edge_pending, trigger = trigger_pending, finished = result_pending;
    uint8_t log = periodic || finished;
    uint32_t elapsed = now - started, landmark_ms = edge_ms, handoff_ms = trigger_ms;
    uint8_t event = !approach.event ? TAA_FEATURE_EITHER :
                     (approach.event == LC_EDGE_WALL ? TAA_FEATURE_WALL_EXIT : TAA_FEATURE_POST);
    int side = approach.side;
    long mark10 = lroundf(approach.event_mm * 10.0f);
    long trig10 = lroundf(approach.trigger_mm * 10.0f);
    float start_mm = arc_start_mm;
    float pose_fwd=arc_track_forward_mm,pose_out=arc_track_out_mm;
    uint8_t turned = arc_started;
    TurnArc_State st = arc;
    TA_Sample s = sample;
    int32_t l = dl, r = dr;
    int16_t pwm_l = 0, pwm_r = 0;
    Motor_GetAppliedPairPermille(&pwm_l, &pwm_r);
    const char *why = reason;
    edge_pending = trigger_pending = result_pending = 0U;
    if (log) {
        last_log = now;
        sample.peak_resid = sample.peak_dgz = 0.0f;
        sample.front_pk_l = sample.front_pk_r = 0U;
    }
    unlock(x);

    long start10 = lroundf(start_mm * 10.0f);
    if (edge) {
        BT_Printf("TURN,EDGE,ms=%lu,feature=%u,side=%d,event10=%ld,trig10=%ld\r\n",
                  (unsigned long)landmark_ms, (unsigned)event, side, mark10, trig10);
    }
    if (trigger) {
        BT_Printf("TURN,TRIGGER,ms=%lu,feature=%u,side=%d,event10=%ld,trig10=%ld,run_dist10=%ld\r\n",
                  (unsigned long)handoff_ms, (unsigned)event, side, mark10, trig10, start10);
    }

    long run10 = lroundf(5.0f * (float)(l + r) / TURN_ARC_COUNTS_PER_MM);
    long dist10 = turned ? run10 - start10 : 0L;
    long yaw_cd = lroundf(s.yaw * 100.0f);
    long target_cd = lroundf(st.target_angle_deg * 100.0f);
    if (log) {
        BT_Printf("TURN_CSV,ms=%lu,kind=%u,dir=%d,phase=%u,target_cd=%ld,yaw_cd=%ld,err_cd=%ld,gz_cd=%ld,dist10=%ld,v10=%ld,w10=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,dl=%ld,dr=%ld,imu=%u,settle=%u,exit=%u\r\n",
                  (unsigned long)elapsed, (unsigned)cfg.kind, (int)cfg.dir, (unsigned)st.phase,
                  target_cd, yaw_cd, target_cd - yaw_cd, s.imu ? lroundf(s.gz * 100.0f) : 0L, dist10,
                  (long)(st.v_ref_mm_s * 10.0f), (long)(st.w_cmd_dps * 10.0f),
                  (long)st.left_ref_pps, (long)st.right_ref_pps,
                  (long)s.sp_l, (long)s.sp_r, pwm_l, pwm_r, (long)l, (long)r, (unsigned)s.imu, (unsigned)st.terminal_settle, (unsigned)st.exit_reason);
        BT_Printf("TURN_OBS,ms=%lu,stage=%u,run_dist10=%ld,l0=%u,r0=%u,l45=%u,r45=%u,l90=%u,r90=%u,scan=%lu,ir=%u,gyro_enc_cd=%ld,peak_resid_cd=%ld,peak_dgz_cd=%ld,front_pk_l=%u,front_pk_r=%u,event=%u,side=%d,mark10=%ld,trig10=%ld\r\n",
                  (unsigned long)elapsed, (unsigned)s.stage, run10,
                  (unsigned)s.adc[IR_WALL_L0], (unsigned)s.adc[IR_WALL_R0],
                  (unsigned)s.adc[IR_WALL_L45], (unsigned)s.adc[IR_WALL_R45],
                  (unsigned)s.adc[IR_WALL_L90], (unsigned)s.adc[IR_WALL_R90],
                  (unsigned long)s.scan, (unsigned)s.ir, lroundf(s.gyro_enc * 100.0f),
                  lroundf(s.peak_resid * 100.0f), lroundf(s.peak_dgz * 100.0f),
                  (unsigned)s.front_pk_l, (unsigned)s.front_pk_r, (unsigned)event, side, mark10, trig10);
    }
    if (finished) {
        if(cfg.measured_brake && turned)
            BT_Printf("TURN,ARC_POSE,origin=ARC_ENTRY,fwd10=%ld,out10=%ld,entry10=%ld\r\n",
                      (long)lroundf(pose_fwd*10.0f),(long)lroundf(pose_out*10.0f),start10);
        BT_Printf("TURN,RESULT,reason=%s,kind=%u,name=%s,dir=%d,ms=%lu,yaw_cd=%ld,target_cd=%ld,err_cd=%ld,dist10=%ld,dl=%ld,dr=%ld,locked=%u,run_dist10=%ld,triggered=%u,exit_reason=%u,terminal_settle=%u\r\n",
                  why ? why : "NONE", (unsigned)cfg.kind, TurnArc_KindName(cfg.kind), (int)cfg.dir,
                  (unsigned long)elapsed, yaw_cd, target_cd, target_cd - yaw_cd, dist10,
                  (long)l, (long)r, (unsigned)Motor_OutputsLocked(), run10, (unsigned)turned,
                  (unsigned)st.exit_reason, (unsigned)st.terminal_settle);
    }
}

uint8_t TA_Consume(char c, const ModeMenu *m, uint32_t now)
{
    /* Protocol: 'a' + 15 x 6-digit unsigned ints + ';', or 11 for the older host.
     * slots: [0]kind, [1]dir(1=L,0=R), [2]speed*10, [3]max_w*10, [4]alpha,
     *        [5]entry*10, [6]exit*10, [7]angle_kp*100, [8]gyro_kp*100,
     *        [9]heading_kp*100, [10]max_pwm, [11]feature, [12]side,
     *        [13]landmark*10, [14]lead*10 */
    static uint8_t active, count, bad;
    static uint32_t values[15], begin;
    ensure_cfg();
    if (c == 'P' || c == 'N' || c == 'K' || c == '?' || c == 'H' || c == 'G') { active = 0U; return 0U; }
    if (c == 'a') {
        active = 1U; count = bad = 0U; begin = now;
        memset(values, 0, sizeof(values));
        return 1U;
    }
    if (!active) return 0U;
    if ((uint32_t)(now - begin) > 1000U) { active = 0U; return 1U; }
    if (c == ';') {
        active = 0U;
        TurnArc_Config next = {
            (uint8_t)values[0],
            (values[1] != 0U) ? 1 : -1,
            values[2] / 10.0f,
            values[3] / 10.0f,
            (float)values[4],
            values[5] / 10.0f,
            values[6] / 10.0f,
            values[7] / 100.0f,
            values[8] / 100.0f,
            values[9] / 100.0f,
            (uint16_t)values[10],
            0U /* legacy mode; MProf law selected below */
        };
#if defined(USE_MPROF_CONTROLLER)
        next.measured_brake = 1U;
#endif
        TA_Course plan = {(uint8_t)values[11], (uint8_t)values[12],
                          (uint16_t)values[13], (uint16_t)values[14]};
        TAA_Config next_approach = approach_config(&next, &plan);
        if (!bad && (count == 66U || count == 90U) && selected(m) &&
            !phase && !result_pending && Motor_OutputsLocked() &&
            values[0] == m->active_encoder_option && values[1] <= 1U && values[10] <= 1000U &&
            values[11] <= TAA_FEATURE_POST && values[12] <= 2U &&
            values[13] <= 3300U && values[14] <= 3300U &&
            TurnArc_ConfigValid(&next) && TAA_ConfigValid(&next_approach)) {
            cfg = next;
            course = plan;
            TA_Report();
        } else {
            BT_SendString("TURN,REJECT,reason=CONFIG\r\n");
        }
    } else if (c >= '0' && c <= '9' && count < 90U) {
        values[count / 6U] = values[count / 6U] * 10U + (uint32_t)(c - '0');
        count++;
    } else {
        bad = 1U;
    }
    return 1U;
}
#endif
