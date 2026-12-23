/* Unified menu: one-cell motion ONLY when Encoder / 1 Box Forward is
 * active AND the GUI sends Start. The control loop uses encoder feedback
 * only; it never reads MPU or IR. PA0 abort, host lease, direction,
 * divergence, stall, deadline and motor watchdog remain independent guards.
 */
#if defined(MODE_MENU_ONLY)
#include "encoder_onebox.h"
#include "board.h"
#include "control.h"
#include "encoder.h"
#include "motor.h"
#include "system_timer.h"
#if defined(USE_MPROF_CONTROLLER)
#include "motion_profiles.h"
#include "mprof_maze_adapter.h"
#include "pivot_motion_core.h"
#endif
#include "stm32f4xx.h"

static OneBoxCore core;
static OneBoxGains gains_l = {ONEBOX_DEFAULT_P, ONEBOX_DEFAULT_I, ONEBOX_DEFAULT_D},
                   gains_r = {ONEBOX_DEFAULT_P, ONEBOX_DEFAULT_I, ONEBOX_DEFAULT_D};
static OneBoxSpeedPid pid_l, pid_r;
static volatile uint8_t phase; /* 0 idle, 1 driving, 2 braking */
static volatile uint8_t result_pending;
static const char *start_reject;

const char *EncoderOneBox_StartReject(void) { return start_reject ? start_reject : "NONE"; }
static uint8_t physical_stop_latched; /* suppress PA0 key event after abort */
static uint16_t brake_ticks;
static uint32_t started_at_ms;
static EncoderOneBoxResult result;
static MPU6050_Handle_t *pivot_mpu;
static int16_t pivot_target;
static int32_t pivot_ref_pps;
static uint16_t pivot_pwm_cap = ONEBOX_MAX_PWM;
#define CAL_PIVOT_SPEED_PPS 160
static float pivot_previous_yaw, pivot_angle;
static uint16_t stall_l, stall_r;
static float motion_base, motion_ref_l, motion_ref_r;
static uint8_t motion_stage;
static float sync_rate;
static uint8_t hold_enabled, hold_only, correcting, multi_cells;
static uint8_t pivot_settling;
static uint16_t hold_age, stable_ticks, no_progress_ticks, pivot_settle_ticks, pivot_inband_ticks;
static float best_error, pd_p, pd_d, pd_limited;
static float hold_yaw;
static int32_t hold_l,hold_r;
static int hold_direction;
#if defined(USE_MPROF_CONTROLLER)
static float last_scaled_gz_dps;
static uint8_t last_has_gz;
static uint8_t shared_mprof_pivot;
static uint32_t shared_pivot_settle_ticks;
#endif
static float ScaledGz(float raw_gz_dps)
{
#if defined(USE_MPROF_CONTROLLER)
    return raw_gz_dps * MPROF_GYRO_Z_SCALE;
#else
    return raw_gz_dps;
#endif
}
static void EndHold(uint8_t reason)
{
    Motor_LockOutputs();
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_Reset();
#endif
    motion_ref_l=motion_ref_r=0;
    pd_p=pd_d=pd_limited=0;
    motion_stage=MOTION_END;
    result.reason=reason;
    result.count_l=Encoder_GetLeftCount()-core.start_l;
    result.count_r=Encoder_GetRightCount()-core.start_r;
    result.elapsed_ms=millis()-started_at_ms;
    result.motor_locked=1;
    result.pivot_target=0;
    phase=0;hold_enabled=correcting=0;
    result_pending=1;
}
static float AbsF(float x) { return x<0.0f?-x:x; }
static void ApplyMotion(float desired, float limit, int32_t sync, int sl, int sr, float heading_correction)
{
    float l,r;
    if (pivot_target && pivot_pwm_cap > ONEBOX_MAX_PWM) {
        float step = motion_base + 30000.0f * ONEBOX_PID_DT_S;
        if (step > limit) step = limit;
        motion_base = (desired < step) ? desired : step;
        if (motion_base < 0.0f) motion_base = 0.0f;
    } else {
        motion_base=Motion_Base(motion_base,desired,limit);
    }
    motion_stage=desired<limit-1.0f && motion_base>=desired-1.0f ? MOTION_DEC :
                 motion_base<limit-1.0f ? MOTION_ACC : MOTION_CRUISE;
    float rate=sl*Encoder_GetLeftSpeedPPS()-sr*Encoder_GetRightSpeedPPS();
    sync_rate+=0.20f*(rate-sync_rate);
    if (pivot_target) {
        Motion_SyncSymmetric(motion_base,limit,sync,sync_rate,&l,&r);
    } else {
        Motion_SyncPD(motion_base,sync,sync_rate,heading_correction,&l,&r);
    }
    motion_ref_l=sl*l; motion_ref_r=sr*r;
#if defined(USE_MPROF_CONTROLLER)
    {
        int16_t pl = 0, pr = 0;
        float cap = (pivot_target && pivot_pwm_cap > ONEBOX_MAX_PWM)
                        ? (float)pivot_pwm_cap
                        : (float)ONEBOX_MAX_PWM;
        MProfDrive_StepPPS(motion_ref_l, motion_ref_r,
                           Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                           last_scaled_gz_dps, last_has_gz, 0.0f, 0U,
                           cap, &pl, &pr);
        Motor_SetPairPermille(pl, pr);
    }
#else
    if (pivot_target && pivot_pwm_cap > ONEBOX_MAX_PWM) {
        static const WheelFF fast_ff = {120.0f, 0.145f};
        Motor_SetPairPermille(sl*OneBoxSpeedPid_StepFFCap(&pid_l,&gains_l,&fast_ff,l,sl*Encoder_GetLeftSpeedPPS(),(float)pivot_pwm_cap),
                              sr*OneBoxSpeedPid_StepFFCap(&pid_r,&gains_r,&fast_ff,r,sr*Encoder_GetRightSpeedPPS(),(float)pivot_pwm_cap));
    } else {
        Motor_SetPairPermille(sl*OneBoxSpeedPid_StepFFCap(&pid_l,&gains_l,&motion_ff_l,l,sl*Encoder_GetLeftSpeedPPS(),(float)ONEBOX_MAX_PWM),
                              sr*OneBoxSpeedPid_StepFFCap(&pid_r,&gains_r,&motion_ff_r,r,sr*Encoder_GetRightSpeedPPS(),(float)ONEBOX_MAX_PWM));
    }
#endif
}
/* Relative 90-degree turns must remain valid at +/-180 yaw wrap. */
static float RelativeYaw(float now, float origin)
{
    float d = now-origin;
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
#if defined(USE_MPROF_CONTROLLER)
    return d * MPROF_GYRO_Z_SCALE;
#else
    return d;
#endif
}

static uint32_t Lock(void)
{
    uint32_t x = __get_PRIMASK();
    __disable_irq();
    return x;
}
static void Unlock(uint32_t x) { if (!x) __enable_irq(); }
uint8_t EncoderOneBox_SetMotionConfig(const MotionConfig *config)
{
    if (!MotionConfig_Valid(config)) return 0U;
    uint32_t irq=Lock();
    if (phase!=0U || result_pending || !Motor_OutputsLocked()) { Unlock(irq); return 0U; }
    motion_config=*config;
    Unlock(irq);
    return 1U;
}
uint8_t EncoderOneBox_SetGains(const OneBoxGains *left, const OneBoxGains *right)
{
    uint32_t irq;
    if (!OneBoxGains_Valid(left) || !OneBoxGains_Valid(right)) return 0U;
    irq = Lock();
    if (phase != 0U || !Motor_OutputsLocked()) { Unlock(irq); return 0U; }
    gains_l = *left; gains_r = *right;
    OneBoxSpeedPid_Reset(&pid_l); OneBoxSpeedPid_Reset(&pid_r);
    Unlock(irq);
    return 1U;
}
void EncoderOneBox_GetGains(OneBoxGains *left, OneBoxGains *right)
{
    uint32_t irq = Lock();
    *left = gains_l; *right = gains_r;
    Unlock(irq);
}
uint8_t EncoderOneBox_SetFF(uint32_t ks_x10, uint32_t kv_x10000)
{
    uint32_t irq;
    if (ks_x10 > 2500U || kv_x10000 < 100U || kv_x10000 > 5000U) return 0U;
    irq = Lock();
    if (phase != 0U || !Motor_OutputsLocked()) { Unlock(irq); return 0U; }
    motion_ff_l.ks = motion_ff_r.ks = (float)ks_x10 / 10.0f;
    motion_ff_l.kv = motion_ff_r.kv = (float)kv_x10000 / 10000.0f;
    Unlock(irq);
    return 1U;
}
static uint8_t IsSevere(uint8_t reason)
{
    return reason != ONEBOX_REASON_DONE &&
           reason != ONEBOX_REASON_USER_STOP;
}
static void Finish(uint8_t reason)
{
    if (phase != 1U) return;
    if (reason!=ONEBOX_REASON_DONE) hold_enabled=0;
    motion_ref_l=motion_ref_r=0.0f;
    pd_p=pd_d=pd_limited=0;
    motion_stage=MOTION_SETTLE;
    OneBoxCore_Stop(&core, reason);
    OneBoxSpeedPid_Reset(&pid_l); OneBoxSpeedPid_Reset(&pid_r);
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_Reset();
#endif
    result.reason = reason;
    result.pivot_target = pivot_target;
    result.count_l = core.delta_l;
    result.count_r = core.delta_r;
    result.elapsed_ms = core.ticks;
    if (IsSevere(reason)) {
        Motor_LockOutputs(); /* stop on fault; next explicit Start rechecks guards */
        phase = 0U;
        motion_stage=MOTION_END;
        result.motor_locked = 1U;
        result_pending = 1U; /* severe fault: report immediately */
    } else {
        Motor_Brake(); /* 100 ms bounded braking interval */
        brake_ticks = 100U;
        phase = 2U;
        result_pending = 0U; /* report only AFTER the driver re-locks */
    }
}
void EncoderOneBox_Init(void)
{
    uint32_t irq = Lock();
    phase = 0U;
    result_pending = 0U;
    hold_enabled=hold_only=correcting=0;
    physical_stop_latched = 0U;
    brake_ticks = 0U;
    started_at_ms = 0U;
    core.running = 0U;
    Unlock(irq);
}
static uint8_t StartMotion(MPU6050_Handle_t *mpu, int16_t target, int32_t speed_pps, uint8_t cells, uint8_t calibration_pivot)
{
    MPU6050_Snapshot_t snap = {0};
    (void)calibration_pivot;
    uint32_t irq=Lock();
    start_reject=0;
    if (cells>15U || (cells && (target || speed_pps<350 || speed_pps>850))) start_reject="INVALID_CELLS";
    else if (Board_GetClockFault()) start_reject="CLOCK_FAULT";
    else if (!Control_IsRunning()) start_reject="CONTROL_NOT_RUNNING";
    else if (Board_ButtonPressed()) start_reject="KEY_PRESSED";
    else if (phase!=0U) start_reject="MOTION_BUSY";
    else if (result_pending) start_reject="RESULT_PENDING";
    else if (mpu && (!MPU6050_GetSnapshot(mpu,&snap) || !snap.valid)) start_reject="MPU_INVALID";
    else if (mpu && (uint32_t)(micros()-snap.completed_us)>3000U) start_reject="MPU_STALE";
    else if (mpu && AbsF(snap.gyro_z_dps)>3.0f) start_reject="MPU_NOT_STILL";
    else if (!Motor_OneBoxUnlockOutputs()) start_reject="MOTOR_UNLOCK_FAILED";
    if (start_reject) { Unlock(irq); return 0U; }
    hold_enabled=mpu && !target; hold_only=0; correcting=0; hold_age=0;
    pivot_mpu = mpu; pivot_target = target;
    pivot_ref_pps = speed_pps;
    pivot_previous_yaw = mpu ? snap.yaw_deg : 0.0f;
    sync_rate=0.0f;
    pivot_angle = 0.0f;
    if (hold_enabled) hold_yaw=snap.yaw_deg;
    motion_base=motion_ref_l=motion_ref_r=0.0f;
    pd_p=pd_d=pd_limited=0;
    motion_stage=MOTION_ACC;
    stall_l = stall_r = 0U;
    pivot_settling = 0U;
    pivot_settle_ticks = pivot_inband_ticks = 0U;
    Motor_Stop();
    started_at_ms = millis();
    multi_cells=cells;
    if (cells) (void)OneBoxCore_StartCells(&core, Encoder_GetLeftCount(), Encoder_GetRightCount(),cells,(uint32_t)speed_pps);
    else OneBoxCore_Start(&core, Encoder_GetLeftCount(), Encoder_GetRightCount());
    OneBoxSpeedPid_Reset(&pid_l); OneBoxSpeedPid_Reset(&pid_r);
#if defined(USE_MPROF_CONTROLLER)
    shared_mprof_pivot = target && !calibration_pivot;
    shared_pivot_settle_ticks = 0U;
    last_scaled_gz_dps = mpu ? ScaledGz(snap.gyro_z_dps) : 0.0f;
    last_has_gz = mpu ? 1U : 0U;
    MProfDrive_Reset();
#endif
    result_pending = 0U;
    phase = 1U;
    Unlock(irq);
    return 1U;
}
uint8_t EncoderOneBox_StartHeading(MPU6050_Handle_t *mpu) {
    if (!mpu) { start_reject="MPU_INVALID"; return 0; }
    if (phase==3U && hold_enabled && !hold_only && !correcting) {
        MPU6050_Snapshot_t snap;
        if (!MPU6050_GetSnapshot(mpu,&snap)||!snap.valid) { start_reject="MPU_INVALID"; return 0; }
        if ((uint32_t)(micros()-snap.completed_us)>3000U) { start_reject="MPU_STALE"; return 0; }
        if (AbsF(RelativeYaw(snap.yaw_deg,hold_yaw))>1.0f) { start_reject="WAIT_HEADING"; return 0; }
        float old=hold_yaw;
        uint32_t irq=Lock();
        if (phase!=3U || correcting || !hold_enabled || result_pending) { start_reject="MOTION_BUSY"; Unlock(irq); return 0; }
        phase=0;
        if (!StartMotion(mpu,0,ONEBOX_SPEED_PPS,0U,0U)) { phase=3U; Unlock(irq); return 0; }
        hold_yaw=old; pivot_angle=RelativeYaw(snap.yaw_deg,old);
        Unlock(irq); return 1;
    }
    return StartMotion(mpu,0,ONEBOX_SPEED_PPS,0U,0U);
}
uint8_t EncoderOneBox_StartMulti(MPU6050_Handle_t *mpu, uint8_t cells, uint8_t speed_pct)
{
    if (!cells || speed_pct<42U || speed_pct>100U) { start_reject="INVALID_MULTI_CONFIG"; return 0U; }
    return StartMotion(mpu,0,850L*speed_pct/100L,cells,0U);
}
uint8_t EncoderOneBox_StartHold(MPU6050_Handle_t *mpu)
{
    if (!mpu) return 0;
    uint32_t irq=Lock();
    if (!StartMotion(mpu,0,ONEBOX_SPEED_PPS,0U,0U)) { Unlock(irq); return 0; }
    Motor_LockOutputs(); hold_only=1; phase=3; motion_stage=6; hold_age=0;
    Unlock(irq); return 1;
}
uint8_t EncoderOneBox_Start(void) { return StartMotion(0,0,ONEBOX_SPEED_PPS,0U,0U); }
uint8_t EncoderOneBox_StartPivot(MPU6050_Handle_t *mpu, int16_t target) {
    if (target!=90 && target!=-90 && target!=180 && target!=-180) return 0U;
    pivot_pwm_cap = ONEBOX_MAX_PWM;
    return StartMotion(mpu,target,(int32_t)motion_config.cruise,0U,0U);
}
uint8_t EncoderOneBox_StartFastPivot(MPU6050_Handle_t *mpu, int16_t target, uint16_t max_pwm) {
    if (target!=90 && target!=-90 && target!=180 && target!=-180) return 0U;
    pivot_pwm_cap = (max_pwm > ONEBOX_MAX_PWM && max_pwm <= 1000U) ? max_pwm : ONEBOX_MAX_PWM;
    return StartMotion(mpu,target,1200,0U,0U);
}
uint8_t EncoderOneBox_StartCalibrationPivot(MPU6050_Handle_t *mpu, int16_t target) {
    if (target!=90 && target!=-90) return 0U;
    return StartMotion(mpu,target,CAL_PIVOT_SPEED_PPS,0U,1U);
}
void EncoderOneBox_HostPing(void)
{
    uint32_t irq = Lock();
    if (phase == 1U) OneBoxCore_HostPing(&core);
    if (phase==3U || phase==2U) hold_age=0;
    Unlock(irq);
}
void EncoderOneBox_Abort(void)
{
    uint32_t irq = Lock();
    if (phase == 1U) Finish(ONEBOX_REASON_USER_STOP);
    else if (phase==2U) { result.reason=ONEBOX_REASON_USER_STOP; brake_ticks=0U; }
    else if (phase==3U) EndHold(ONEBOX_REASON_USER_STOP);
    Unlock(irq);
}
void EncoderOneBox_ControlTick(void)
{
    OneBoxOutput cmd;
    if (phase==3U) {
        MPU6050_Snapshot_t snap;
        if (Board_ButtonPressed()) { physical_stop_latched=1; EndHold(ONEBOX_REASON_USER_STOP); return; }
        if (++hold_age>=ONEBOX_LEASE_TICKS) { EndHold(ONEBOX_REASON_HOST_LOST); return; }
        if (Board_GetClockFault() || !MPU6050_GetSnapshot(pivot_mpu,&snap)||!snap.valid||
            (uint32_t)(micros()-snap.completed_us)>3000U) { EndHold(ONEBOX_REASON_IMU); return; }
        float error=RelativeYaw(hold_yaw,snap.yaw_deg);
        float gz_dps = ScaledGz(snap.gyro_z_dps);
#if defined(USE_MPROF_CONTROLLER)
        last_scaled_gz_dps = gz_dps;
        last_has_gz = 1U;
#endif
        pivot_angle=-error; pivot_previous_yaw=snap.yaw_deg;
        /* RelativeYaw normalizes to [-180,180]; allow the full shortest-angle
         * range for Heading Hold. Forward has a separate mode-specific guard. */
        if (AbsF(error)>180.0f) { EndHold(ONEBOX_REASON_IMU); return; }
        if (!correcting) {
            if (AbsF(error)<=1.0f) { pd_p=pd_d=pd_limited=0; return; }
            if (!Motor_OneBoxUnlockOutputs()) { EndHold(ONEBOX_REASON_MOTOR); return; }
            correcting=1; stable_ticks=no_progress_ticks=0;
            hold_l=Encoder_GetLeftCount(); hold_r=Encoder_GetRightCount();
            best_error=AbsF(error);
            hold_direction=error>0?1:-1;
            OneBoxSpeedPid_Reset(&pid_l); OneBoxSpeedPid_Reset(&pid_r);
#if defined(USE_MPROF_CONTROLLER)
            MProfDrive_Reset();
#endif
        }
        if (Motor_OutputsLocked()) { EndHold(ONEBOX_REASON_MOTOR); return; }
        /* Heading Hold has no fixed correction duration/travel or per-wheel
         * zero-count stall timer. Retain angular progress and wrong-direction guards. */
        if (AbsF(error)<best_error-0.1f) { best_error=AbsF(error); no_progress_ticks=0; }
        else if (++no_progress_ticks>=2500U) { EndHold(ONEBOX_REASON_NO_PROGRESS); return; }
        pd_p=motion_heading_kp*error; pd_d=-motion_heading_kd*gz_dps;
        float u=pd_p+pd_d;
        if (AbsF(error)<=0.5f || u*hold_direction<=0.0f) {
            Motor_SetPairPermille(0,0); motion_ref_l=motion_ref_r=0; pd_limited=0; motion_stage=6;
            if (AbsF(error)<=0.5f && AbsF(gz_dps)<=3.0f) {
                if (++stable_ticks>=200U) { Motor_LockOutputs(); correcting=0; }
            } else {
                stable_ticks=0;
                if (AbsF(gz_dps)<=3.0f && AbsF(error)>1.0f) {
                    Motor_LockOutputs(); correcting=0;
                }
            }
            return;
        }
        stable_ticks=0;
        if (AbsF(u)>300.0f) u=300.0f*hold_direction;
        pd_limited=u;
        int32_t cl=Encoder_GetLeftCount(), cr=Encoder_GetRightCount();
        int32_t dl=-hold_direction*(cl-hold_l), dr=hold_direction*(cr-hold_r);
        if (dl < -30 || dr < -30) { EndHold(ONEBOX_REASON_ENCODER); return; }
        float l=AbsF(u),r=l;
        Motion_Sync(l,dl-dr,&l,&r);
        motion_ref_l=-hold_direction*l; motion_ref_r=hold_direction*r; motion_stage=7;
#if defined(USE_MPROF_CONTROLLER)
        {
            int16_t pl = 0, pr = 0;
            MProfDrive_StepPPS(motion_ref_l, motion_ref_r,
                               Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                               gz_dps, 1U, 0.0f, 0U, (float)ONEBOX_MAX_PWM, &pl, &pr);
            Motor_SetPairPermille(pl, pr);
        }
#else
        Motor_SetPairPermille(-hold_direction*OneBoxSpeedPid_StepFF(&pid_l,&gains_l,&motion_ff_l,l,-hold_direction*Encoder_GetLeftSpeedPPS()),
                               hold_direction*OneBoxSpeedPid_StepFF(&pid_r,&gains_r,&motion_ff_r,r,hold_direction*Encoder_GetRightSpeedPPS()));
#endif
        return;
    }
    if (phase == 2U) {
        if (brake_ticks > 0U) --brake_ticks;
        if (Board_ButtonPressed()) {
            physical_stop_latched = 1U;
            result.reason=ONEBOX_REASON_USER_STOP;
            brake_ticks = 0U;
        }
        if (brake_ticks == 0U) {
            /* Report the FINAL lock state after braking, not the transient
             * unlocked braking phase. Physical PA0 can shorten braking. */
            Motor_LockOutputs();
            result.count_l=Encoder_GetLeftCount()-core.start_l;
            result.count_r=Encoder_GetRightCount()-core.start_r;
            if (result.reason==ONEBOX_REASON_DONE) {
                uint8_t ok=AbsF(Encoder_GetLeftSpeedPPS())<=80.0f &&
                           AbsF(Encoder_GetRightSpeedPPS())<=80.0f;
                if (pivot_target) {
                    MPU6050_Snapshot_t snap;
                    float angle_tol=MOTION_ANGLE_TOL, gyro_tol=MOTION_GYRO_TOL;
                    float gyro_scale=1.0f;
#if defined(USE_MPROF_CONTROLLER)
                    if (shared_mprof_pivot) {
                        angle_tol=PIVOT_MPROF_ANGLE_TOL_DEG;
                        gyro_tol=PIVOT_MPROF_GYRO_TOL_DPS;
                        gyro_scale=MPROF_GYRO_Z_SCALE;
                    }
#endif
                    ok=ok && MPU6050_GetSnapshot(pivot_mpu,&snap) && snap.valid &&
                        (uint32_t)(micros()-snap.completed_us)<=3000U &&
                        AbsF(snap.gyro_z_dps*gyro_scale)<=gyro_tol &&
                        AbsF(pivot_angle+RelativeYaw(snap.yaw_deg,pivot_previous_yaw)-pivot_target)<=angle_tol;
                } else {
                    ok=ok && AbsF((float)(result.count_l-core.target_counts))<=MOTION_COUNT_TOL &&
                        AbsF((float)(result.count_r-core.target_counts))<=MOTION_COUNT_TOL;
                    if (pivot_mpu) {
                        MPU6050_Snapshot_t snap;
                        ok=ok && MPU6050_GetSnapshot(pivot_mpu,&snap) && snap.valid &&
                           (uint32_t)(micros()-snap.completed_us)<=3000U &&
                           AbsF(snap.gyro_z_dps)<=MOTION_GYRO_TOL &&
                           AbsF(pivot_angle+RelativeYaw(snap.yaw_deg,pivot_previous_yaw))<=MOTION_HEADING_TOL;
                    }
                }
                if (!ok) result.reason=ONEBOX_REASON_TOLERANCE;
            }
            if (hold_enabled && (result.reason==ONEBOX_REASON_DONE || result.reason==ONEBOX_REASON_TOLERANCE)) {
                phase=3U; motion_stage=6; hold_age=0; correcting=0;
                return; /* Keep CSV and heartbeat alive until explicit Stop. */
            }
            hold_enabled=hold_only=correcting=0;
            motion_stage=MOTION_END;
            phase = 0U;
            result.motor_locked = 1U;
            result_pending = 1U;
        }
        return;
    }
    if (phase != 1U) return;
    if (Board_ButtonPressed()) {
        physical_stop_latched = 1U;
        Finish(ONEBOX_REASON_USER_STOP);
        return;
    }
    if (Motor_OutputsLocked()) {
        Finish(ONEBOX_REASON_MOTOR);
        return;
    }
    if (pivot_target) {
        MPU6050_Snapshot_t snap;
        int32_t l=Encoder_GetLeftCount(), r=Encoder_GetRightCount();
        int sl=pivot_target>0?-1:1, sr=-sl;
        int32_t dl=(l-core.start_l)*sl, dr=(r-core.start_r)*sr;
        float sign=pivot_target>0?1.0f:-1.0f;
        core.ticks++; core.host_age_ticks++;
        core.delta_l=l-core.start_l; core.delta_r=r-core.start_r;
        stall_l = l==core.last_l ? stall_l+1U : 0U;
        stall_r = r==core.last_r ? stall_r+1U : 0U;
        core.last_l=l; core.last_r=r;
        if (core.host_age_ticks>=ONEBOX_LEASE_TICKS) { Finish(ONEBOX_REASON_HOST_LOST); return; }
        if (core.ticks>=ONEBOX_MAX_TICKS) { Finish(ONEBOX_REASON_TIMEOUT); return; }
        if (!MPU6050_GetSnapshot(pivot_mpu,&snap) || !snap.valid ||
            (uint32_t)(micros()-snap.completed_us)>3000U) { Finish(ONEBOX_REASON_IMU); return; }
        float gz_dps = ScaledGz(snap.gyro_z_dps);
#if defined(USE_MPROF_CONTROLLER)
        last_scaled_gz_dps = gz_dps;
        last_has_gz = 1U;
        int32_t min_rev = (pivot_pwm_cap > ONEBOX_MAX_PWM) ? -55L : (pivot_settling ? -45L : -10L);
        int32_t max_div = (pivot_pwm_cap > ONEBOX_MAX_PWM) ? 220L : 80L;
        int32_t max_cnt = (pivot_pwm_cap > ONEBOX_MAX_PWM) ? 800L : 650L;
#else
        int32_t min_rev = (pivot_pwm_cap > ONEBOX_MAX_PWM) ? -15L : (pivot_settling ? -45L : -10L);
        int32_t max_div = (pivot_pwm_cap > ONEBOX_MAX_PWM) ? 115L : 80L;
        int32_t max_cnt = 650L;
#endif
        if (dl < min_rev || dr < min_rev || dl > max_cnt || dr > max_cnt ||
            (dl+dr>120 && (dl-dr>max_div || dr-dl>max_div))) { Finish(ONEBOX_REASON_ENCODER); return; }
        if (!pivot_settling && (stall_l>=ONEBOX_STALL_TICKS || stall_r>=ONEBOX_STALL_TICKS)) { Finish(ONEBOX_REASON_STALL); return; }
        pivot_angle += RelativeYaw(snap.yaw_deg, pivot_previous_yaw);
        pivot_previous_yaw = snap.yaw_deg;
        float angle = pivot_angle * sign;
        if (angle < -8.0f) { Finish(ONEBOX_REASON_IMU); return; }
        float remaining=pivot_target*sign-angle;
#if defined(USE_MPROF_CONTROLLER)
        if (shared_mprof_pivot) {
            PivotMotionOutput p = PivotMotion_Step((float)pivot_target-pivot_angle,
                                                  gz_dps,core.ticks,&shared_pivot_settle_ticks);
            /* Existing safety limits and post-brake verification still belong to
             * the standalone wrapper; only the MProf profile is shared. */
            pivot_settling=p.in_band || AbsF(remaining) <= 4.5f;
            motion_ref_l=p.left_pps; motion_ref_r=p.right_pps;
            pd_p=p.p_term; pd_d=p.d_term; pd_limited=p.signed_pps;
            motion_base=AbsF(p.signed_pps);
            motion_stage=p.in_band?MOTION_SETTLE:
                         motion_base>=1149.0f?MOTION_CRUISE:
                         motion_base>=179.0f+4.5f*(float)core.ticks?MOTION_ACC:MOTION_DEC;
            if (p.in_band) {
                Motor_SetPairPermille(0,0);
                OneBoxSpeedPid_Reset(&pid_l);
                OneBoxSpeedPid_Reset(&pid_r);
                MProfDrive_Reset();
                if (p.done) Finish(ONEBOX_REASON_DONE);
            } else {
                int16_t pl=0,pr=0;
                MProfDrive_StepPPS(p.left_pps,p.right_pps,
                                   Encoder_GetLeftSpeedPPS(),Encoder_GetRightSpeedPPS(),
                                   gz_dps,1U,0.0f,0U,
                                   pivot_pwm_cap>ONEBOX_MAX_PWM?(float)pivot_pwm_cap:PIVOT_MPROF_PWM_CAP,
                                   &pl,&pr);
                Motor_SetPairPermille(pl,pr);
            }
            return;
        }
#endif
        float limit=(pivot_pwm_cap>ONEBOX_MAX_PWM)?(float)pivot_ref_pps:(float)motion_config.cruise;
#if !defined(USE_MPROF_CONTROLLER)
        if (pivot_pwm_cap > ONEBOX_MAX_PWM) {
            if (remaining <= 16.5f) { Finish(ONEBOX_REASON_DONE); return; }
            pd_p=sign*((float)motion_config.angle_p_x100/100.0f)*remaining;
            pd_d=-((float)motion_config.angle_d_x100/100.0f)*gz_dps;
            float desired = (remaining > 75.0f) ? limit : (9.0f * remaining - 0.40f * (sign * gz_dps));
            if (desired < 35.0f) desired = 35.0f;
            if (desired > limit) desired = limit;
            pd_limited=sign*(desired<limit?desired:limit);
            ApplyMotion(desired,limit,dl-dr,sl,sr,0.0f);
            return;
        }
#endif
        /* Active 4-quadrant heading (+ axle-center position for normal pivot) settle before ending motion: */
        uint8_t fast_pivot = (pivot_pwm_cap > ONEBOX_MAX_PWM) ? 1U : 0U;
        float settle_entry_deg = fast_pivot ? 4.5f : 3.5f;
        if (pivot_settling || remaining <= settle_entry_deg) {
            pivot_settling = 1U;
            float rate = sl * Encoder_GetLeftSpeedPPS() - sr * Encoder_GetRightSpeedPPS();
            sync_rate += 0.25f * (rate - sync_rate);
            uint8_t settled_now = fast_pivot
                ? (AbsF(remaining) <= 1.20f && AbsF(gz_dps) <= 10.0f)
                : (AbsF(remaining) <= 0.65f && AbsF(gz_dps) <= 6.0f && AbsF((float)(dl - dr)) <= 6.0f);
            if (settled_now) {
                Motor_Brake();
                motion_ref_l = motion_ref_r = 0.0f;
                pd_p = pd_d = pd_limited = 0.0f;
                if (++pivot_inband_ticks >= (fast_pivot ? 8U : 12U)) {
                    Finish(ONEBOX_REASON_DONE);
                    brake_ticks = 12U;
                }
                return;
            }
            pivot_inband_ticks = 0U;
            if (++pivot_settle_ticks >= (fast_pivot ? 220U : 320U)) {
                Finish(ONEBOX_REASON_DONE);
                brake_ticks = 20U;
                return;
            }
            float kp_settle = 26.0f;
            float kd_settle = 1.65f;
            pd_p = sign * kp_settle * remaining;
            pd_d = -kd_settle * gz_dps;
            float u_ang = kp_settle * remaining - kd_settle * (sign * gz_dps);
            if (AbsF(remaining) > 0.65f && AbsF(u_ang) < 85.0f && AbsF(gz_dps) < 25.0f) {
                u_ang = (remaining > 0.0f) ? 85.0f : -85.0f;
            }
            if (u_ang > 320.0f) u_ang = 320.0f;
            if (u_ang < -320.0f) u_ang = -320.0f;
            if (AbsF(remaining) <= 0.50f && AbsF(gz_dps) <= 5.0f) u_ang = 0.0f;
            float u_pos = 0.0f;
            if (!fast_pivot) {
                u_pos = ((float)motion_config.sync_p_x100 / 100.0f) * (float)(dl - dr)
                      + MOTION_SYNC_KD * sync_rate;
                if (u_pos > 140.0f) u_pos = 140.0f;
                if (u_pos < -140.0f) u_pos = -140.0f;
                if (AbsF((float)(dl - dr)) <= 3.0f && AbsF(sync_rate) <= 30.0f) u_pos = 0.0f;
            }
            float cmd_l = sl * (u_ang - 0.5f * u_pos);
            float cmd_r = sr * (u_ang + 0.5f * u_pos);
            motion_ref_l = cmd_l;
            motion_ref_r = cmd_r;
            motion_stage = MOTION_DEC;
            pd_limited = sign * u_ang;
#if defined(USE_MPROF_CONTROLLER)
            {
                int16_t pl = 0, pr = 0;
                float settle_cap = fast_pivot ? (float)pivot_pwm_cap : (float)ONEBOX_MAX_PWM;
                MProfDrive_StepPPS(cmd_l, cmd_r,
                                   Encoder_GetLeftSpeedPPS(), Encoder_GetRightSpeedPPS(),
                                   gz_dps, 1U, 0.0f, 0U, settle_cap, &pl, &pr);
                Motor_SetPairPermille(pl, pr);
            }
#else
            Motor_SetPairPermille(
                OneBoxSpeedPid_StepSignedFFCap(&pid_l, &gains_l, &motion_ff_l, cmd_l, Encoder_GetLeftSpeedPPS(), (float)ONEBOX_MAX_PWM),
                OneBoxSpeedPid_StepSignedFFCap(&pid_r, &gains_r, &motion_ff_r, cmd_r, Encoder_GetRightSpeedPPS(), (float)ONEBOX_MAX_PWM));
#endif
            return;
        }
        /* Square-root kinematic braking envelope: 145*sqrt(rem) PPS with 0.65*Kd damping
         * keeps fast approach without overshooting or 90-PPS crawl. */
        float kd_a = (float)motion_config.angle_d_x100 / 100.0f;
        float env_pps = (remaining > 0.0f) ? (145.0f * __builtin_sqrtf(remaining)) : 0.0f;
        float desired = env_pps - 0.65f * kd_a * (sign * gz_dps);
        if (desired < 120.0f) desired = 120.0f;
        if (desired > limit) desired = limit;
        pd_p = sign * env_pps;
        pd_d = -0.35f * kd_a * gz_dps;
        pd_limited = sign * desired;
        ApplyMotion(desired,limit,fast_pivot?0:(dl-dr),sl,sr,0.0f);
        return;
    }
    /* Encoder-only path never consumes IMU/IR; heading variant uses fresh MPU. */
    float heading_correction=0.0f;
    if (pivot_mpu) {
        MPU6050_Snapshot_t snap;
        if (!MPU6050_GetSnapshot(pivot_mpu,&snap) || !snap.valid ||
            (uint32_t)(micros()-snap.completed_us)>3000U) { Finish(ONEBOX_REASON_IMU); return; }
        float gz_dps = ScaledGz(snap.gyro_z_dps);
#if defined(USE_MPROF_CONTROLLER)
        last_scaled_gz_dps = gz_dps;
        last_has_gz = 1U;
#endif
        pivot_angle += RelativeYaw(snap.yaw_deg,pivot_previous_yaw);
        pivot_previous_yaw=snap.yaw_deg;
        /* Experimental Multi Box only: accumulated heading deviation up to
         * 180 degrees. Single-cell Forward + MPU retains its 20 degree guard. */
        const float heading_limit=multi_cells?180.0f:20.0f;
        if (AbsF(pivot_angle)>heading_limit) { Finish(ONEBOX_REASON_IMU); return; }
        /* Positive CCW yaw requires left faster/right slower. */
        pd_p=-motion_heading_kp*pivot_angle; pd_d=-motion_heading_kd*gz_dps;
        heading_correction=pd_p+pd_d;
        /* Forward correction is mixed with sync before the shared clamp. */
        pd_limited=heading_correction;
    }
#if defined(USE_MPROF_CONTROLLER)
    else {
        last_scaled_gz_dps = 0.0f;
        last_has_gz = 0U;
    }
#endif
    cmd = OneBoxCore_Step(&core, Encoder_GetLeftCount(), Encoder_GetRightCount());
    if (cmd.reason != ONEBOX_REASON_NONE) {
        Finish(cmd.reason);
        return;
    }
    {
        float remaining=(float)core.target_counts-0.5f*(core.delta_l+core.delta_r);
        float cruise=multi_cells?(float)pivot_ref_pps:(float)motion_config.cruise;
        float minimum=motion_config.minimum<cruise?(float)motion_config.minimum:cruise;
        float desired=multi_cells?cruise*remaining/motion_config.decel_counts:Motion_DistanceDesired(remaining);
        if(desired<minimum)desired=minimum;
        if(desired>cruise)desired=cruise;
        ApplyMotion(desired,cruise,
                    core.delta_l-core.delta_r,1,1,heading_correction);
    }
}
uint8_t EncoderOneBox_IsRunning(void)
{
    return phase != 0U;
}
uint8_t EncoderOneBox_GetTelemetry(EncoderOneBoxTelemetry *out)
{
    uint32_t irq;
    if (!out) return 0U;
    irq = Lock();
    if (phase == 0U && !result_pending) {
        Unlock(irq);
        return 0U;
    }
    out->elapsed_ms = (uint32_t)(millis() - started_at_ms);
    /* These are cumulative counts, exactly like Encoder Log Receive.
     * Query the motor driver for APPLIED PWM (not a PID target). */
    out->left = Encoder_GetLeftCount();
    out->right = Encoder_GetRightCount();
    Motor_GetAppliedPairPermille(&out->pwm_l, &out->pwm_r);
    out->ref_l = (int32_t)motion_ref_l;
    out->ref_r = (int32_t)motion_ref_r;
    out->delta_l=out->left-core.start_l;
    out->delta_r=out->right-core.start_r;
    out->motion_stage=motion_stage;
    out->pivot_target = pivot_target;
    out->heading_mode=(pivot_mpu && !pivot_target)?1U:0U;
    out->hold_only=hold_only;
    out->multi_cells=multi_cells; out->target_counts=core.target_counts;
    out->base_ref=phase==1U?motion_base:0.0f; out->yaw_ref=hold_yaw;
    out->pd_p=pd_p; out->pd_d=pd_d; out->pd_limited=pd_limited;
    out->imu_valid = 0U; out->age_us=0U; out->yaw=out->angle=out->gz=0.0f;
    if (pivot_mpu) {
        MPU6050_Snapshot_t snap;
        /* References are the actual signed profile outputs above. */
        if (MPU6050_GetSnapshot(pivot_mpu,&snap) && snap.valid) {
            out->age_us=micros()-snap.completed_us;
            if (out->age_us<=3000U) { out->imu_valid=1U; out->yaw=snap.yaw_deg; out->angle=pivot_angle + RelativeYaw(snap.yaw_deg,pivot_previous_yaw); out->gz=ScaledGz(snap.gyro_z_dps); }
        }
    }
    out->speed_l = (int32_t)Encoder_GetLeftSpeedPPS();
    out->speed_r = (int32_t)Encoder_GetRightSpeedPPS();
    Unlock(irq);
    return 1U;
}
uint8_t EncoderOneBox_SuppressMenuButton(void)
{
    if (!physical_stop_latched) return 0U;
    if (!Board_ButtonPressed()) physical_stop_latched = 0U;
    return 1U; /* suppress press plus final release event */
}
uint8_t EncoderOneBox_PopResult(EncoderOneBoxResult *out)
{
    uint32_t irq;
    if (!out) return 0U;
    irq = Lock();
    if (!result_pending) { Unlock(irq); return 0U; }
    *out = result;
    result_pending = 0U;
    Unlock(irq);
    return 1U;
}
const char *EncoderOneBox_Reason(uint8_t r)
{
    switch(r) {
    case ONEBOX_REASON_DONE: return "DONE";
    case ONEBOX_REASON_USER_STOP: return "STOP";
    case ONEBOX_REASON_TIMEOUT: return "TIMEOUT";
    case ONEBOX_REASON_STALL: return "STALL";
    case ONEBOX_REASON_ENCODER: return "ENCODER";
    case ONEBOX_REASON_IMU: return "IMU";
    case ONEBOX_REASON_MOTOR: return "MOTOR";
    case ONEBOX_REASON_HOST_LOST: return "HOST_LOST";
    case ONEBOX_REASON_TOLERANCE: return "TOLERANCE";
    case ONEBOX_REASON_NO_PROGRESS: return "HOLD_NO_PROGRESS";
    default: return "UNKNOWN";
    }
}
#endif
