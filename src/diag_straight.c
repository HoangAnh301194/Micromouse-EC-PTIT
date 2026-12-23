#if defined(MODE_MENU_ONLY)
/* Standalone Mode 7 uses the shared Schema 5 diagonal controller. */
#if defined(DIAG_BENCH_METHOD) && !defined(DIAG_TEST_RECOVERY)
#define DIAG_TEST_RECOVERY 1
#endif
#include "diag_straight.h"
#include "drive_base.h"
#if defined(USE_MPROF_CONTROLLER)
#include "mprof_maze_adapter.h"
#endif
#include "double_wall.h"
#include "front_align.h"
#include "turn_arc.h"
#ifdef DIAG_TEST_RECOVERY
#include "turn_arc_core.h"
#include "diagonal_bench.h"
#include "flash_storage.h"
#if defined(USE_MPROF_CONTROLLER)
#include "path_motion_core.h"
#endif
#endif
#include "encoder_onebox.h"
#include "mode_test_resources.h"
#include "control.h"
#include "encoder.h"
#include "motor.h"
#include "board.h"
#include "system_timer.h"
#include "bt_debug.h"
#include "stm32f4xx.h"
#include <math.h>

#define DIAG_HALF_CELL_SCALE 0.70710678f
#define DIAG_WHEEL_LIMIT_PPS 8000U
#define DIAG_WHEEL_MIN_PPS   200.0f
#define DIAG_MAX_PWM         1000
#define DIAG_BRAKE_TICKS     100U

typedef struct {
    uint8_t half_cells;
    uint16_t speed_pps;
    float heading_kp;
    float gyro_kd;
    float cap_pps;
    uint8_t post_en;
    uint16_t post_th;
    float post_kp;
#ifdef DIAG_TEST_RECOVERY
    uint8_t variant,chain;
    float offset_mm;
#endif
} Diag_Config;

static Diag_Config cfg = {
#ifdef DIAG_TEST_RECOVERY
    4U, 2000U,
#elif defined(USE_MPROF_CONTROLLER)
    2U,      /* 2 half-cells = 1 full diagonal cell (~254.6 mm) */
    1760U,   /* speed_pps (~0.70 m/s on enc-269) */
#else
    2U,      /* 2 half-cells = 1 full diagonal cell (~254.6 mm) */
    5500U,   /* speed_pps */
#endif
    45.0f,   /* heading_kp (PPS/deg) */
    5.0f,    /* gyro_kd (PPS/(deg/s)) */
#if defined(USE_MPROF_CONTROLLER) && !defined(DIAG_TEST_RECOVERY)
    650.0f,  /* cap_pps */
#else
    2500.0f, /* cap_pps */
#endif
#ifdef DIAG_TEST_RECOVERY
    1U,
#else
    0U,      /* post_en: 0 = pure MPU+Encoder, 1 = + L45/R45 post avoidance */
#endif
    350U,    /* post_th (ADC) */
    1.50f    /* post_kp (PPS/ADC); legacy only in benchmark builds */
#ifdef DIAG_TEST_RECOVERY
    ,2U,0U,0.0f
#endif
};

static DriveWheel_Pair diag_wheels;
static MPU6050_Handle_t *diag_mpu = 0;

static volatile uint8_t phase; /* 0 idle, 2 driving, 3 braking */
static volatile uint8_t key_latch, result_pending;
static const char *reason;
static uint32_t started, lease, ticks, timeout, last_log;
static int32_t start_l, start_r, last_l, last_r, dl, dr, target_counts;
static uint16_t stall_l, stall_r;
static float start_yaw, last_yaw_err, last_steer_h, last_steer_p, last_steer_u;
static float last_ref_l, last_ref_r;
static uint16_t last_l45, last_r45;
#ifdef DIAG_TEST_RECOVERY
static DB_State test_db;
static DB_Recovery test_rec;
static DB_Output test_out;
static DB_RecoveryOutput test_ro;
static Flash_FACenter test_fa;
static TurnArc_Config test_ac;
static TurnArc_State test_arc;
static uint8_t test_stage,test_near,test_resume_ramp;
static uint32_t test_scan,test_drops;
static int32_t test_prev_sum;
static float test_x,test_y,test_s,test_prev_h,test_cross,test_rem,test_base,test_arc_s;
static float test_corridor_scale;
#if defined(USE_MPROF_CONTROLLER)
static float test_leg_s,test_arc_result_s;
typedef struct { uint8_t pending,stage,kind,exit_reason,settle; float dx,dy,err,dist; } TestArcEvent;
static volatile TestArcEvent test_arc_event;
#endif
static float test_sd_x,test_sd_y,test_ds_x,test_ds_y,test_arc_len[2];
static uint16_t test_adc[6];
#define DT_RAD 0.01745329252f
#define DT_APPROACH_MM 90.0f
#define DT_EXIT_MM 90.0f
#endif

static uint32_t lock(void) { uint32_t x = __get_PRIMASK(); __disable_irq(); return x; }
static void unlock(uint32_t x) { if (!x) __enable_irq(); }

static float clamp_f(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint8_t cfg_valid(const Diag_Config *c)
{
    return c && c->half_cells >= 1U && c->half_cells <= 20U &&
           c->speed_pps >= 357U && c->speed_pps <= DIAG_WHEEL_LIMIT_PPS &&
           isfinite(c->heading_kp) && c->heading_kp >= 0.0f && c->heading_kp <= 200.0f &&
           isfinite(c->gyro_kd) && c->gyro_kd >= 0.0f && c->gyro_kd <= 30.0f &&
           isfinite(c->cap_pps) && c->cap_pps >= 0.0f && c->cap_pps <= 3500.0f &&
           c->post_en <= 1U && c->post_th >= 50U && c->post_th <= 3800U &&
           isfinite(c->post_kp) && c->post_kp >= 0.0f && c->post_kp <= 20.0f
#ifdef DIAG_TEST_RECOVERY
           && c->speed_pps >= 1000U && c->variant<=3U && c->chain<=2U
           && isfinite(c->offset_mm) && fabsf(c->offset_mm)<=10.0f
           && (!c->chain || (c->offset_mm==0.0f && (float)c->speed_pps>=246.4f*TURN_ARC_COUNTS_PER_MM))
#endif
           ;
}

static uint8_t selected(const ModeMenu *m)
{
    return m && m->page == MODE_MENU_PAGE_TURN &&
           m->active_encoder_option == MODE_MENU_TURN_DIAG;
}

uint8_t DIAG_Busy(void) { return phase != 0U; }

void DIAG_Report(void)
{
#ifdef DIAG_TEST_RECOVERY
    BT_Printf("DIAG,VALUES,hcells=%u,speed_pps=%u,hkp100=%u,gkd100=%u,cap=%u,post_en=%u,post_th=%u,pkp100=%u,busy=%u,schema=%u,variant=%u,chain=%u,offset100=%ld,speed_max=%u\r\n",
        cfg.half_cells,cfg.speed_pps,(unsigned)lroundf(cfg.heading_kp*100),(unsigned)lroundf(cfg.gyro_kd*100),
        (unsigned)lroundf(cfg.cap_pps),cfg.post_en,cfg.post_th,(unsigned)lroundf(cfg.post_kp*100),phase,
        DB_SCHEMA,cfg.variant,cfg.chain,(long)lroundf(cfg.offset_mm*100),DIAG_WHEEL_LIMIT_PPS);
#else
    BT_Printf("DIAG,VALUES,hcells=%u,speed_pps=%u,hkp100=%u,gkd100=%u,cap=%u,post_en=%u,post_th=%u,pkp100=%u,busy=%u\r\n",
        cfg.half_cells,cfg.speed_pps,(unsigned)lroundf(cfg.heading_kp*100),(unsigned)lroundf(cfg.gyro_kd*100),
        (unsigned)lroundf(cfg.cap_pps),cfg.post_en,cfg.post_th,(unsigned)lroundf(cfg.post_kp*100),phase);
#endif
}

static void stop(const char *why, uint8_t brake)
{
    reason = why;
    last_ref_l = 0.0f;
    last_ref_r = 0.0f;
    DriveBase_ResetWheels(&diag_wheels);
    if (brake) {
        Motor_Brake();
        phase = 3U;
        ticks = 0U;
    } else {
        Motor_LockOutputs();
        phase = 0U;
        result_pending = 1U;
    }
}

void DIAG_Abort(void)
{
    uint32_t x = lock();
    if (phase) stop("STOP", 0U);
    unlock(x);
}

void DIAG_Ping(void)
{
    uint32_t x = lock();
    lease = millis();
    unlock(x);
}

uint8_t DIAG_SuppressKey(void)
{
    if (!key_latch) return 0U;
    if (!Board_ButtonPressed()) key_latch = 0U;
    return 1U;
}

#ifdef DIAG_TEST_RECOVERY
/* Same ideal ARC integration as maze_path.c, outside the control IRQ.
 * Local coordinates +x right, +y forward. No map clearance is available
 * in this test: run in a clear fixture first; never assume a maze fit. */
static uint8_t diag_arc_model(uint8_t kind,int8_t dir,float heading,float *x,float *y,float *len){
    TurnArc_Config c;TurnArc_GetPathPreset(kind,dir,&c);
    TurnArc_IdealPose p;
    if(!TurnArc_PathModel(&c,&p))return 0U;
    float h=heading*DT_RAD;
    *x+=p.forward_mm*sinf(h)-p.left_mm*cosf(h);
    *y+=p.forward_mm*cosf(h)+p.left_mm*sinf(h);
    *len=p.s_mm;
    return 1U;
}
static int8_t diag_dir(void){return cfg.chain==2U?1:-1;}
static float diag_length(void){return cfg.half_cells*180.0f*DIAG_HALF_CELL_SCALE;}
static void diag_begin_arc(uint8_t kind,float h){
    TurnArc_GetPathPreset(kind,diag_dir(),&test_ac);
    TurnArc_Start(&test_arc,&test_ac,DriveHeading_WrapDeg(start_yaw-h));
    test_arc_s=test_s;
#if defined(USE_MPROF_CONTROLLER)
    test_leg_s=test_s;
    DB_Reset(&test_db);DB_RecoveryReset(&test_rec);
    test_out=(DB_Output){0};test_ro=(DB_RecoveryOutput){0};
#endif
    test_stage=kind==TURN_ARC_SD45?1U:3U;
    test_resume_ramp=0U;
}
#endif
void DIAG_Start(const ModeMenu *menu, uint8_t resources, uint32_t now)
{
    uint8_t want_res = TEST_RES_IR | TEST_RES_MPU | TEST_RES_ENCODER | TEST_RES_MOTOR;
    if (!selected(menu) || phase || result_pending ||
        EncoderOneBox_IsRunning() || DW_Busy() || FA_Busy() || TA_Busy() ||
        !Motor_OutputsLocked() || Board_ButtonPressed() || Board_GetClockFault() ||
        !Control_IsRunning() || resources != want_res || !cfg_valid(&cfg)) {
        BT_SendString("DIAG,REJECT,reason=NOT_IDLE_OR_CONFIG\r\n");
        return;
    }

    float yaw_deg = 0.0f, gz_dps = 0.0f;
    if (!diag_mpu || !diag_mpu->calibrated || !DriveBase_ReadIMU(diag_mpu, &yaw_deg, &gz_dps)) {
        BT_SendString("DIAG,REJECT,reason=MPU_NOT_READY\r\n");
        return;
    }
    if (fabsf(gz_dps) > 3.0f) {
        BT_SendString("DIAG,REJECT,reason=MPU_NOT_STILL\r\n");
        return;
    }

    if (cfg.post_en
#ifdef DIAG_TEST_RECOVERY
        || 1
#endif
    ) {
        IR_WallSnapshot ir_snap = {0};
        if (Control_GetWallIRSnapshot(&ir_snap) != IR_WALL_VALID) {
            BT_SendString("DIAG,REJECT,reason=IR_NOT_READY\r\n");
            return;
        }
    }

#ifdef DIAG_TEST_RECOVERY
    if(Flash_LoadFrontCenter(&test_fa)!=FLASH_OK || test_fa.l90<100 || test_fa.r90<100 || test_fa.l90>3800 || test_fa.r90>3800){
        BT_SendString("DIAG,REJECT,reason=NEED_FA_CALIB\r\n");return;
    }
    if(cfg.chain){
        float h=-45.0f*diag_dir();test_sd_x=0;test_sd_y=DT_APPROACH_MM;
        if(!diag_arc_model(TURN_ARC_SD45,diag_dir(),0,&test_sd_x,&test_sd_y,&test_arc_len[0])){
            BT_SendString("DIAG,REJECT,reason=SD45_MODEL\r\n");return;
        }
        test_ds_x=test_sd_x+diag_length()*sinf(h*DT_RAD);
        test_ds_y=test_sd_y+diag_length()*cosf(h*DT_RAD);
        if(!diag_arc_model(TURN_ARC_DS45,diag_dir(),h,&test_ds_x,&test_ds_y,&test_arc_len[1])){
            BT_SendString("DIAG,REJECT,reason=DS45_MODEL\r\n");return;
        }
    }
#endif
    int32_t tgt = (int32_t)((float)ONEBOX_TARGET_L * DIAG_HALF_CELL_SCALE * (float)cfg.half_cells + 0.5f);
    if (tgt < 100L) tgt = 100L;

    uint32_t x = lock();
    if (!Motor_OneBoxUnlockOutputs()) {
        unlock(x);
        BT_SendString("DIAG,REJECT,reason=MOTOR_UNLOCK_FAILED\r\n");
        return;
    }
    DriveBase_ResetWheels(&diag_wheels);
    start_l = last_l = Encoder_GetLeftCount();
    start_r = last_r = Encoder_GetRightCount();
    dl = dr = 0;
    target_counts = tgt;
    start_yaw = yaw_deg;
    last_yaw_err = last_steer_h = last_steer_p = last_steer_u = 0.0f;
    last_ref_l = last_ref_r = 0.0f;
    last_l45 = last_r45 = 0U;
    stall_l = stall_r = 0U;
    started = lease = last_log = now;
    ticks = 0U;
    timeout = 4000U + (uint32_t)(2L * tgt * 1000L) / (uint32_t)cfg.speed_pps;
    #ifdef DIAG_TEST_RECOVERY
    DB_Reset(&test_db);DB_RecoveryReset(&test_rec);test_out=(DB_Output){0};test_ro=(DB_RecoveryOutput){0};
    test_stage=cfg.chain?0:2;test_near=test_resume_ramp=0U;test_scan=test_drops=0;test_prev_sum=0;
    test_x=cfg.offset_mm;test_y=test_s=test_prev_h=test_cross=test_rem=test_base=test_arc_s=0;
    test_corridor_scale=1.0f;
#if defined(USE_MPROF_CONTROLLER)
    test_leg_s=test_arc_result_s=0.0f;test_arc_event.pending=0U;
    TurnArc_Reset(&test_arc);
#endif
    timeout+=cfg.chain?6000U:0U;
#endif
    phase = 2U;
    unlock(x);

    unsigned target_mm = (unsigned)((float)cfg.half_cells * 180.0f * DIAG_HALF_CELL_SCALE + 0.5f);
    BT_Printf("DIAG,START,hcells=%u,speed_pps=%u,target_counts=%ld,target_mm=%u,post_en=%u,post_th=%u,pwm_max=%d\r\n",
              (unsigned)cfg.half_cells, (unsigned)cfg.speed_pps, (long)tgt, target_mm,
              (unsigned)cfg.post_en, (unsigned)cfg.post_th, (int)DIAG_MAX_PWM);
#ifdef DIAG_TEST_RECOVERY
    BT_Printf("DIAG,REC_START,schema=%u,variant=%u,chain=%u,offset100=%ld,ir=%u,front_on=%u\r\n",
              DB_SCHEMA,cfg.variant,cfg.chain,(long)lroundf(cfg.offset_mm*100),cfg.post_en,DB_DIAG_TEST_FRONT_ON);
#if defined(USE_MPROF_CONTROLLER)
    BT_Printf("DIAG,PATH_CFG,law=SHARED_MPROF_PATH_V1,method=%u,variant=%u,hkp100=%ld,gkd100=%ld,cap=%ld,measured_brake=1\r\n",
        cfg.post_en?2U:0U,cfg.variant,(long)lroundf(cfg.heading_kp*100),(long)lroundf(cfg.gyro_kd*100),(long)lroundf(cfg.cap_pps));
#endif
    if(cfg.chain)BT_Printf("DIAG,CHAIN_PLAN,sd_x100=%ld,sd_y100=%ld,ds_x100=%ld,ds_y100=%ld,approach_mm=90,exit_mm=90\r\n",(long)lroundf(test_sd_x*100),(long)lroundf(test_sd_y*100),(long)lroundf(test_ds_x*100),(long)lroundf(test_ds_y*100));
#endif
}

#ifdef DIAG_TEST_RECOVERY
static void diag_shared_tick(float yaw_deg,float gz_dps){
    IR_WallSnapshot v;
    if(Control_GetWallIRSnapshot(&v)!=IR_WALL_VALID){stop("IR_STALE",1);return;}
    uint16_t a[6]={v.ema10_adc[IR_WALL_L45],v.ema10_adc[IR_WALL_R45],v.ema10_adc[IR_WALL_L0],
        v.ema10_adc[IR_WALL_R0],v.ema10_adc[IR_WALL_L90],v.ema10_adc[IR_WALL_R90]};
    for(unsigned k=0;k<6;k++)test_adc[k]=a[k];
    last_l45=a[0];last_r45=a[1];
    if(v.scan_count!=test_scan){
        test_scan=v.scan_count;
        uint8_t near=(a[4]>=(uint32_t)test_fa.l90*13U/10U && a[5]>=(uint32_t)test_fa.r90*13U/10U)||a[4]>=3900||a[5]>=3900;
        test_near=near?(uint8_t)(test_near+1):0;
        if(test_near>=3){stop("FRONT_NEAR",1);return;}
    }
    float h=DriveHeading_WrapDeg(start_yaw-yaw_deg);
    float mid=test_prev_h+0.5f*DriveHeading_WrapDeg(h-test_prev_h);
    float ds=0.5f*(dl+dr-test_prev_sum)/TURN_ARC_COUNTS_PER_MM;
    test_prev_sum=dl+dr;test_prev_h=h;
    test_x+=ds*sinf(mid*DT_RAD);test_y+=ds*cosf(mid*DT_RAD);test_s+=ds;
    float sl=Encoder_GetLeftSpeedPPS(),sr=Encoder_GetRightSpeedPPS();
    test_corridor_scale=1.0f;
    if(test_stage==1||test_stage==3){
#if defined(USE_MPROF_CONTROLLER)
        float hd=(test_stage==1?-45.0f:-90.0f)*diag_dir();
        float fx=sinf(hd*DT_RAD),fy=cosf(hd*DT_RAD);
        float ex=(test_stage==1?test_sd_x:test_ds_x)-test_x;
        float ey=(test_stage==1?test_sd_y:test_ds_y)-test_y;
        test_cross=ey*fx-ex*fy;test_rem=ex*fx+ey*fy;

        uint8_t was_terminal=test_arc.terminal_settle;
#endif
        if(!TurnArc_Step(&test_arc,&test_ac,test_s-test_arc_s,yaw_deg,gz_dps,TURN_ARC_DT_S) ||
           !TurnArc_PathTrackingOK(&test_arc,&test_ac,test_s-test_arc_s,test_arc_len[test_stage==1?0:1])){
            stop("ARC_TRACKING",1);return;}
#if defined(USE_MPROF_CONTROLLER)
        if(!was_terminal&&test_arc.terminal_settle)MProfDrive_ResetYawIntegral();
#endif
        if(test_arc.done){
#if defined(USE_MPROF_CONTROLLER)
            test_arc_result_s=test_s-test_arc_s;
#endif
            float x=test_stage==1?test_sd_x:test_ds_x,y=test_stage==1?test_sd_y:test_ds_y;
#if defined(USE_MPROF_CONTROLLER)
            if(test_arc_event.pending)test_drops++;
            else test_arc_event=(TestArcEvent){1,test_stage,test_ac.kind,test_arc.exit_reason,
                test_arc.terminal_settle,x-test_x,y-test_y,test_arc.angle_error_deg,test_arc_result_s};
#endif
            if(!TurnArc_PathExitOK(&test_arc,&test_ac,test_x-x,test_y-y)){stop("ARC_EXIT",1);return;}
            test_stage++;
#if defined(USE_MPROF_CONTROLLER)
            test_base=fmaxf(0.0f,0.5f*(sl+sr)/TURN_ARC_COUNTS_PER_MM);
            test_leg_s=test_s;test_resume_ramp=0U;
            test_out=(DB_Output){0};test_ro=(DB_RecoveryOutput){0};
#else
            test_base=test_ac.speed_mm_s;
#endif
            DB_Reset(&test_db);DB_RecoveryReset(&test_rec);return;
        }
        last_ref_l=test_arc.left_ref_pps;last_ref_r=test_arc.right_ref_pps;
#if defined(USE_MPROF_CONTROLLER)
        TurnArc_MProfWheelRefs(&test_ac,&last_ref_l,&last_ref_r);
#endif
        last_yaw_err=test_arc.angle_error_deg;last_steer_h=last_steer_p=last_steer_u=0;
    }else{
        float hd=cfg.chain?(test_stage==0?0:(test_stage==2?-45.0f*diag_dir():-90.0f*diag_dir())):0;
        float fx=sinf(hd*DT_RAD),fy=cosf(hd*DT_RAD),x=0,y=diag_length();
        if(cfg.chain){
            if(test_stage==0){x=0;y=DT_APPROACH_MM;}
            else if(test_stage==2){x=test_sd_x+diag_length()*fx;y=test_sd_y+diag_length()*fy;}
            else{x=test_ds_x+DT_EXIT_MM*fx;y=test_ds_y+DT_EXIT_MM*fy;}
        }
        float ex=x-test_x,ey=y-test_y;
        test_rem=ex*fx+ey*fy;test_cross=ey*fx-ex*fy;
        float herr=DriveHeading_WrapDeg(h-hd);
        last_yaw_err=herr;
        if(fabsf(test_cross)>15 || fabsf(herr)>15){stop("STRAIGHT_TRACKING",1);return;}
        float end=cfg.chain&&test_stage!=4?246.4f:0;
        unsigned method=(test_stage==2&&cfg.post_en)?2U:0U;
        test_ro = DB_DiagTestStep(&test_db, &test_rec, &test_out, method, cfg.variant,
                                 v.scan_count, a,
#if defined(USE_MPROF_CONTROLLER)
                                 test_s-test_leg_s,
#else
                                 test_s,
#endif
                                 test_rem, test_cross, herr, gz_dps);
        if(test_ro.timeout){stop("RECOVERY_TIMEOUT",1);return;}
        if(test_rem<=0){
            if(!end){
#if defined(USE_MPROF_CONTROLLER)
                if(!PathMotion_EndOK(test_cross,herr,&test_out,&test_ro))
#else
                if(fabsf(test_cross)>3||fabsf(herr)>2||test_ro.blocked||test_out.entry_blocked)
#endif
                    stop("END_NOT_SETTLED",1);
                else stop("DONE",1);
                return;
            }
            float speed=0.5f*(sl+sr)/TURN_ARC_COUNTS_PER_MM;
#if defined(USE_MPROF_CONTROLLER)
            if(!PathMotion_ArcEntryOK(speed,end,test_cross,herr,gz_dps,&test_out,&test_ro)){
#else
            if(test_out.entry_blocked||test_ro.blocked||fabsf(test_cross)>12||fabsf(herr)>5||fabsf(gz_dps)>30||
               speed<0.75f*end||speed>1.25f*end){
#endif
                stop("ARC_ENTRY",1);return;}
            diag_begin_arc(test_stage==0?TURN_ARC_SD45:TURN_ARC_DS45,hd);return;
        }
#if defined(USE_MPROF_CONTROLLER)
        uint8_t diagonal=test_stage==2U;
        float max_speed=(float)cfg.speed_pps/TURN_ARC_COUNTS_PER_MM;
        if(cfg.chain&&!diagonal)max_speed=fminf(max_speed,246.4f);
        PathMotion_Refs refs=PathMotion_StraightStep(test_rem,test_cross,herr,start_yaw-hd,
            yaw_deg,gz_dps,max_speed,end,test_stage==0U,
            diagonal,cfg.heading_kp,cfg.gyro_kd,cfg.cap_pps,
            diagonal?&test_out:0,diagonal?&test_ro:0,&test_resume_ramp,&test_base);
        last_ref_l=refs.left_pps;last_ref_r=refs.right_pps;
        last_steer_h=refs.heading_pps;last_steer_p=test_out.steer_pps;
        last_steer_u=refs.steer_pps;test_corridor_scale=refs.corridor_scale;
#else
        float target=fmaxf(38,fminf((float)cfg.speed_pps/TURN_ARC_COUNTS_PER_MM,
            sqrtf(end*end+4000*fmaxf(0,test_rem-(end?20:0)))));
        target*=test_ro.speed_scale;
        test_base=DB_DiagRampSpeed(test_base,target,test_ro.speed_scale,&test_resume_ramp);
        float base=test_base*TURN_ARC_COUNTS_PER_MM;
        float cap=fminf(cfg.cap_pps,0.4f*base);
        float corr=test_stage==2?test_ro.correction_deg:clamp_f(test_cross*0.4f,-5,5);
        float sh=DriveHeading_Steer(start_yaw-hd+corr,yaw_deg,gz_dps,cfg.heading_kp,cfg.gyro_kd,cap);
        float u=DB_CombineSteer(&test_out,sh,cap);
        if (method && cfg.variant>=2U) {
            test_corridor_scale=DB_CorridorSteerScale(test_cross,herr,u);
            u*=test_corridor_scale;
        }
        last_steer_h=sh;last_steer_p=test_out.steer_pps;last_steer_u=u;
        DriveBase_DesaturateDiff(base,u,DIAG_WHEEL_LIMIT_PPS,fminf(1200,0.6f*base),&last_ref_l,&last_ref_r);
#endif
    }
    int16_t pl=0,pr=0;
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_StepPPS(last_ref_l,last_ref_r,sl,sr,gz_dps,1U,0.0f,0U,1000.0f,&pl,&pr);
#else
    DriveWheel_StepSigned(&diag_wheels,&DriveWheel_CorridorDefault,last_ref_l,last_ref_r,sl,sr,&pl,&pr);
#endif
    Motor_SetPairPermille(pl,pr);
}
#endif
void DIAG_Tick(void)
{
    if (!phase) return;
    if (Board_ButtonPressed()) { key_latch = 1U; stop("KEY", 0U); return; }
    if (phase == 3U) {
        if (++ticks >= DIAG_BRAKE_TICKS) {
            Motor_LockOutputs();
            phase = 0U;
            result_pending = 1U;
        }
        return;
    }
    if (Board_GetClockFault() || Motor_OutputsLocked()) { stop("MOTOR", 0U); return; }
    if ((uint32_t)(millis() - lease) >= ONEBOX_LEASE_TICKS) { stop("HOST_LOST", 0U); return; }
    if (++ticks >= timeout) { stop("TIMEOUT", 0U); return; }

    float yaw_deg = 0.0f, gz_dps = 0.0f;
    if (!DriveBase_ReadIMU(diag_mpu, &yaw_deg, &gz_dps)) { stop("MPU_STALE", 1U); return; }

    int32_t l = Encoder_GetLeftCount(), r = Encoder_GetRightCount();
    dl = l - start_l;
    dr = r - start_r;
#if defined(USE_MPROF_CONTROLLER)
    stall_l = (l==last_l && fabsf(last_ref_l)>=250.0f)?(uint16_t)(stall_l+1U):0U;
    stall_r = (r==last_r && fabsf(last_ref_r)>=250.0f)?(uint16_t)(stall_r+1U):0U;
#else
    stall_l = (l == last_l) ? (uint16_t)(stall_l + 1U) : 0U;
    stall_r = (r == last_r) ? (uint16_t)(stall_r + 1U) : 0U;
#endif
    last_l = l;
    last_r = r;
    if (dl < -30 || dr < -30) { stop("ENCODER", 0U); return; }
#if defined(USE_MPROF_CONTROLLER)
    if ((fabsf(last_ref_l)>=250.0f && stall_l>=ONEBOX_STALL_TICKS) ||
        (fabsf(last_ref_r)>=250.0f && stall_r>=ONEBOX_STALL_TICKS)) { stop("STALL",0U);return; }
#else
    if (stall_l >= ONEBOX_STALL_TICKS || stall_r >= ONEBOX_STALL_TICKS) { stop("STALL", 0U); return; }
#endif

    #ifdef DIAG_TEST_RECOVERY
    diag_shared_tick(yaw_deg,gz_dps);
    return;
#endif
    int32_t avg_d = (dl + dr) / 2;
    int32_t rem = target_counts - avg_d;
    if (avg_d >= target_counts) {
        stop("DONE", 1U);
        return;
    }

    float cap = clamp_f(cfg.cap_pps, 0.0f, 0.55f * (float)cfg.speed_pps);
    float yaw_err = DriveHeading_WrapDeg(yaw_deg - start_yaw);
    if (fabsf(yaw_err) > 35.0f) { stop("YAW_DEV", 1U); return; }

    float steer_h = (cap > 0.0f)
                        ? DriveHeading_Steer(start_yaw, yaw_deg, gz_dps, cfg.heading_kp, cfg.gyro_kd, cap)
                        : 0.0f;
    float steer_p = 0.0f;
    IR_WallSnapshot ir_snap = {0};
    if (Control_GetWallIRSnapshot(&ir_snap) == IR_WALL_VALID) {
        last_l45 = ir_snap.ema10_adc[IR_WALL_L45];
        last_r45 = ir_snap.ema10_adc[IR_WALL_R45];
        if (cfg.post_en && cap > 0.0f) {
            steer_p = DriveDiag_PostSteer(last_l45, last_r45, cfg.post_th, cfg.post_th,
                                          cfg.post_kp, cap * 0.5f);
        }
    }
    float steer_u = clamp_f(steer_h + steer_p, -cap, cap);
    last_yaw_err = yaw_err;
    last_steer_h = steer_h;
    last_steer_p = steer_p;
    last_steer_u = steer_u;

    float scale = DriveProfile_Ramp(&DriveProfile_CorridorDefault, ticks, target_counts, rem, (float)cfg.speed_pps);
    DriveBase_DesaturateDiff((float)cfg.speed_pps * scale, steer_u * scale,
                             DIAG_WHEEL_LIMIT_PPS, DIAG_WHEEL_MIN_PPS * scale,
                             &last_ref_l, &last_ref_r);
    DriveBase_StepForward(&diag_wheels, &DriveWheel_CorridorDefault, last_ref_l, last_ref_r);
}

void DIAG_Service(uint32_t now, MPU6050_Handle_t *mpu)
{
    diag_mpu = mpu;
#if defined(USE_MPROF_CONTROLLER) && defined(DIAG_TEST_RECOVERY)
    uint32_t event_lock=lock();
    TestArcEvent event=test_arc_event;test_arc_event.pending=0U;
    unlock(event_lock);
    if(event.pending)
        BT_Printf("DIAG,PATH_ARC_EXIT,stage=%u,kind=%u,exit_reason=%u,settle=%u,dx100=%ld,dy100=%ld,err_cd=%ld,s100=%ld\r\n",
            event.stage,event.kind,event.exit_reason,event.settle,(long)lroundf(event.dx*100),
            (long)lroundf(event.dy*100),(long)lroundf(event.err*100),(long)lroundf(event.dist*100));
#endif

    if (phase == 2U && (uint32_t)(now - last_log) >=
#ifdef DIAG_TEST_RECOVERY
        50U
#else
        20U
#endif
    ) {
        int32_t l, r, rem;
        int16_t pwm_l = 0, pwm_r = 0;
        float err, sh, sp, su, rl, rr;
        uint16_t l45, r45;
        uint32_t x = lock();
        l = dl; r = dr;
        rem = target_counts - (l + r) / 2;
        err = last_yaw_err; sh = last_steer_h; sp = last_steer_p; su = last_steer_u;
        rl = last_ref_l; rr = last_ref_r;
        l45 = last_l45; r45 = last_r45;
#ifdef DIAG_TEST_RECOVERY
        uint8_t stage=test_stage; DB_Output o=test_out; DB_RecoveryOutput rec=test_ro;
        uint8_t resume_ramp=test_resume_ramp && rec.speed_scale>=1.0f;
        float corridor_scale=test_corridor_scale;
        float cross=test_cross,rem_mm=test_rem,s_mm=test_s,px=test_x,py=test_y;
        uint16_t a[6];for(unsigned k=0;k<6;k++)a[k]=test_adc[k];
#endif
        Motor_GetAppliedPairPermille(&pwm_l, &pwm_r);
        unlock(x);
        last_log = now;

        float yaw_deg = 0.0f, gz_dps = 0.0f;
        uint8_t valid = DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps);
        float rel_yaw = valid ? DriveHeading_WrapDeg(yaw_deg - start_yaw) : err;
#ifdef DIAG_TEST_RECOVERY
        char line[420];
        int n=snprintf(line,sizeof line,"DIAG_REC,ms=%lu,stage=%u,s100=%ld,x100=%ld,y100=%ld,cross100=%ld,rem100=%ld,err_cd=%ld,gz_cd=%ld,l45=%u,r45=%u,l0=%u,r0=%u,l90=%u,r90=%u,irpps=%ld,headingpps=%ld,steerpps=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,recovery=%u,scale100=%ld,priority=%u,conflict=%u,rec_corr100=%ld,hold_dir=%d,resume_ramp=%u,corridor100=%ld\r\n",
          (unsigned long)(now-started),stage,(long)lroundf(s_mm*100),(long)lroundf(px*100),(long)lroundf(py*100),(long)lroundf(cross*100),(long)lroundf(rem_mm*100),(long)lroundf(err*100),(long)lroundf(gz_dps*100),a[0],a[1],a[2],a[3],a[4],a[5],(long)lroundf(o.steer_pps),(long)lroundf(sh),(long)lroundf(su),(long)lroundf(rl),(long)lroundf(rr),(long)Encoder_GetLeftSpeedPPS(),(long)Encoder_GetRightSpeedPPS(),pwm_l,pwm_r,rec.mode,(long)lroundf(rec.speed_scale*100),o.priority,o.conflict,(long)lroundf(rec.correction_deg*100),o.hold_dir,resume_ramp,(long)lroundf(corridor_scale*100));
        if(n<=0||n>=(int)sizeof line||!BT_TrySendData((const uint8_t*)line,(uint16_t)n))test_drops++;
#endif
        BT_Printf("DIAG_CSV,ms=%lu,hcells=%u,yaw_cd=%ld,err_cd=%ld,gz_cd=%ld,l45=%u,r45=%u,steer_h=%ld,steer_p=%ld,u=%ld,ref_l=%ld,ref_r=%ld,sp_l=%ld,sp_r=%ld,pwm_l=%d,pwm_r=%d,dl=%ld,dr=%ld,rem=%ld,imu=%u\r\n",
                  (unsigned long)(now - started), (unsigned)cfg.half_cells,
                  (long)(rel_yaw * 100.0f), (long)(err * 100.0f),
                  valid ? (long)(gz_dps * 100.0f) : 0L,
                  (unsigned)l45, (unsigned)r45,
                  (long)sh, (long)sp, (long)su,
                  (long)rl, (long)rr,
                  (long)Encoder_GetLeftSpeedPPS(), (long)Encoder_GetRightSpeedPPS(),
                  pwm_l, pwm_r, (long)l, (long)r, (long)rem, (unsigned)valid);
    }

    if (result_pending) {
        int32_t l, r, tgt;
        const char *why;
        float err;
        uint32_t x = lock();
        result_pending = 0U;
        l = Encoder_GetLeftCount() - start_l;
        r = Encoder_GetRightCount() - start_r;
        tgt = target_counts;
        why = reason;
        err = last_yaw_err;
        unlock(x);

        float yaw_deg = 0.0f, gz_dps = 0.0f;
        if (DriveBase_ReadIMU(mpu, &yaw_deg, &gz_dps)) {
            err = DriveHeading_WrapDeg(yaw_deg - start_yaw);
        }
#ifdef DIAG_TEST_RECOVERY
#if defined(USE_MPROF_CONTROLLER)
        if(cfg.chain && test_arc.initialized)
            BT_Printf("DIAG,PATH_ARC_RESULT,stage=%u,kind=%u,phase=%u,rel_cd=%ld,err_cd=%ld,exit_reason=%u,settle=%u,arc_s100=%ld,plan_s100=%ld\r\n",
                test_stage,test_ac.kind,test_arc.phase,(long)lroundf(test_arc.rel_yaw_deg*100),
                (long)lroundf(test_arc.angle_error_deg*100),test_arc.exit_reason,test_arc.terminal_settle,
                (long)lroundf((test_arc.done?test_arc_result_s:test_s-test_arc_s)*100),(long)lroundf(test_arc_len[test_ac.kind==TURN_ARC_SD45?0:1]*100));
#endif
        BT_Printf("DIAG,REC_RESULT,stage=%u,s100=%ld,cross100=%ld,rem100=%ld,drops=%lu\r\n",test_stage,(long)lroundf(test_s*100),(long)lroundf(test_cross*100),(long)lroundf(test_rem*100),(unsigned long)test_drops);
#endif
        BT_Printf("DIAG,RESULT,reason=%s,ms=%lu,hcells=%u,err_cd=%ld,dl=%ld,dr=%ld,target=%ld,locked=%u\r\n",
                  why ? why : "NONE", (unsigned long)(now - started),
                  (unsigned)cfg.half_cells, (long)(err * 100.0f),
                  (long)l, (long)r, (long)tgt, (unsigned)Motor_OutputsLocked());

    }
}

uint8_t DIAG_Consume(char c, const ModeMenu *m, uint32_t now)
{
    /* Protocol: 'd' + 8 x 6-digit unsigned ints + ';' (48 digits total)
     * slots: [0]half_cells, [1]speed_pps, [2]hkp100, [3]gkd100,
     *        [4]cap_pps, [5]post_en, [6]post_th, [7]pkp100
     * benchmark extension: [8] variant, [9] offset100 + 1000, [10] chain.
     * Legacy frames deliberately reset the chain and offset to safe defaults. */
    static uint8_t active, count, bad;
    static uint32_t values[11], begin;
    if (c == 'P' || c == 'N' || c == 'K' || c == '?' || c == 'H' || c == 'G') { active = 0U; return 0U; }
    if (c == 'd') {
        active = 1U; count = bad = 0U; begin = now;
        for (unsigned j = 0U; j < 11U; j++) values[j] = 0U;
        return 1U;
    }
    if (!active) return 0U;
    if ((uint32_t)(now - begin) > 1000U) { active = 0U; return 1U; }
    if (c == ';') {
        active = 0U;
        if (!bad && (count == 48U
#ifdef DIAG_TEST_RECOVERY
            || count == 66U
#endif
            ) && selected(m) && !phase && !result_pending && Motor_OutputsLocked()) {
            Diag_Config next=cfg;
            if(values[0]>255U||values[1]>65535U||values[5]>1U||values[6]>65535U){BT_SendString("DIAG,REJECT,reason=CONFIG_RANGE\r\n");return 1U;}
#ifdef DIAG_TEST_RECOVERY
            if(count==48U){next.chain=0U;next.offset_mm=0.0f;next.variant=2U;}
            if(count==66U){
                if(values[8]>3U||values[9]>2000U||values[10]>2U){BT_SendString("DIAG,REJECT,reason=CONFIG_RANGE\r\n");return 1U;}
                next.variant=(uint8_t)values[8];next.offset_mm=((float)values[9]-1000)/100;next.chain=(uint8_t)values[10];
            }
#endif
            next.half_cells = (uint8_t)values[0];
            next.speed_pps = (uint16_t)values[1];
            next.heading_kp = (float)values[2] / 100.0f;
            next.gyro_kd = (float)values[3] / 100.0f;
            next.cap_pps = (float)values[4];
            next.post_en = (uint8_t)values[5];
            next.post_th = (uint16_t)values[6];
            next.post_kp = (float)values[7] / 100.0f;
            if (cfg_valid(&next)) {
                cfg = next;
                DIAG_Report();
                return 1U;
            }
        }
        BT_SendString("DIAG,REJECT,reason=CONFIG\r\n");
    } else if (c >= '0' && c <= '9' && count <
#ifdef DIAG_TEST_RECOVERY
        66U
#else
        48U
#endif
    ) {
        values[count / 6U] = values[count / 6U] * 10U + (uint32_t)(c - '0');
        count++;
    } else {
        bad = 1U;
    }
    return 1U;
}
#endif
