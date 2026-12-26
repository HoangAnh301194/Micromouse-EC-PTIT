#if defined(MODE_MENU_ONLY)
#include "calibration_hub.h"
#include "lc_manual_fit.h"
#include "flash_storage.h"
#include "drive_base.h"
#if defined(USE_MPROF_CONTROLLER)
#include "mprof_maze_adapter.h"
#endif
#include "control.h"
#include "ir_sensor.h"
#include "motor.h"
#include "encoder.h"
#include "bt_debug.h"
#include "system_timer.h"
#include "board.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CAL_SAMPLES 150U
#define MISSING 65535U
static uint8_t active=MODE_MENU_NO_SELECTION,stage;
static uint32_t start_ms,last_ms,last_log_ms,last_prog_ms,scan,stationary_ms,ir_seq;
static uint16_t n, samples[4][CAL_SAMPLES];
static int32_t l0,r0;
static float yaw0,max_x;
static LC_ManualData data;
static uint16_t trace[2][LC_MANUAL_BINS];
static uint8_t kind;
#define FD_SPEED_MAX_MM_S 45.0f
#define FD_SPEED_MIN_MM_S 30.0f /* > FA_BreakawayAssist 55 PPS (~21.8 mm/s) */
#define FD_LEG_TIMEOUT_MS 20000U
#define FD_TOTAL_TIMEOUT_MS (FD_LEG_TIMEOUT_MS + 10000U)
#define FD_MAX_PAUSES 12U
#define FD_SENSOR_BAD_MS 50U
#define FD_PAUSE_MAX_MS 250U
static FrontDistanceCapture fd_capture;
static Flash_FACenter fd_center;
static DriveWheel_Pair fd_wheels;
static MPU6050_Handle_t *fd_mpu;
static volatile uint8_t fd_running,fd_pass,fd_done;
static const char *volatile fd_fault;
static uint32_t fd_leg_tick,fd_settle,fd_stall,fd_drops;
static volatile uint8_t fd_paused;
static uint16_t fd_pause_ms,fd_bad_ms;
static uint8_t fd_pause_count,fd_fresh_count,fd_bad_mask;
static uint32_t fd_fresh_ir,fd_fresh_imu;
static volatile uint32_t fd_ir_age_us,fd_imu_age_us;
static int32_t fd_l0,fd_r0;
static float fd_yaw0;
static float fd_vcmd, fd_last_vref;
static int16_t fd_last_pl, fd_last_pr;
static volatile uint8_t fd_phase_ev, fd_phase_from, fd_phase_to;
static volatile int32_t fd_phase_x100;
static const char *volatile fd_phase_reason;
static void fd_reset_drive(void){DriveWheel_Reset(&fd_wheels);fd_vcmd=0;fd_last_vref=0;fd_last_pl=fd_last_pr=0;
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_Reset();
#endif
}
static void fd_stop(const char *reason){
    fd_phase_x100=(int32_t)lroundf(-0.5f*(Encoder_GetLeftCount()-fd_l0+Encoder_GetRightCount()-fd_r0)*MOTION_MM_PER_COUNT*100);
    fd_phase_from=0;fd_phase_to=reason?0:1;fd_phase_reason=reason?reason:"REACHED_120";fd_phase_ev=1U;
    fd_running=0;Motor_LockOutputs();fd_fault=reason;fd_done=1;
}
void CalHub_Tick(void){
    if(!fd_running)return;
    IR_WallSnapshot v;float a,gz;
    if(Board_ButtonPressed()||Board_GetClockFault()||Motor_OutputsLocked()){fd_stop("STOP_OR_LOCK");return;}
    int32_t l=Encoder_GetLeftCount()-fd_l0,r=Encoder_GetRightCount()-fd_r0;
    float x=-0.5f*(l+r)*MOTION_MM_PER_COUNT;
    float sl=Encoder_GetLeftSpeedPPS(),sr=Encoder_GetRightSpeedPPS();
    if(x<-2||x>123){fd_stop("FD_POSITION_LIMIT");return;}
    if(fabsf((l-r)*MOTION_MM_PER_COUNT)>6){fd_stop("FD_LR_DIFF");return;}
    if(fabsf(sl*MOTION_MM_PER_COUNT)>80||fabsf(sr*MOTION_MM_PER_COUNT)>80){fd_stop("FD_OVERSPEED");return;}
    if(++fd_leg_tick>FD_LEG_TIMEOUT_MS){fd_stop("TIMEOUT");return;}
    IR_WallStatus ir_status=Control_GetWallIRSnapshot(&v);
    MPU6050_Snapshot_t m={0};uint8_t imu_snap_ok=MPU6050_GetSnapshot(fd_mpu,&m);
    uint8_t imu_ok=DriveBase_ReadIMU(fd_mpu,&a,&gz);
    uint8_t bad=(ir_status!=IR_WALL_VALID?1U:0U)|(!imu_ok||!imu_snap_ok?2U:0U);
    if(bad){
        fd_ir_age_us=v.age_us;fd_imu_age_us=imu_snap_ok?(uint32_t)(micros()-m.completed_us):UINT32_MAX;
        fd_bad_mask=bad;
        Motor_SetPairPermille(0,0);
        if(!fd_paused){fd_paused=1;fd_pause_ms=0;fd_bad_ms=0;fd_pause_count++;fd_fresh_ir=v.scan_count;fd_fresh_imu=m.sequence;fd_reset_drive();}
        fd_fresh_count=0;fd_settle=0;
        if(++fd_bad_ms>=FD_SENSOR_BAD_MS||++fd_pause_ms>=FD_PAUSE_MAX_MS||fd_pause_count>FD_MAX_PAUSES){fd_stop(bad==1?"IR_STALE":bad==2?"IMU_STALE":"IR_IMU_STALE");}
        return;
    }
    float he=DriveHeading_WrapDeg(a-fd_yaw0);
    if(fabsf(he)>3||fabsf(gz)>35){fd_stop("FD_YAW_LIMIT");return;}
    if(v.ema10_adc[IR_WALL_L90]>=3900||v.ema10_adc[IR_WALL_R90]>=3900||
       (v.ema10_adc[IR_WALL_L90]>fd_center.l90*1.25f&&v.ema10_adc[IR_WALL_R90]>fd_center.r90*1.25f)){
       fd_stop("FD_FRONT_NEAR");return;}
    if(fd_paused){
        Motor_SetPairPermille(0,0);fd_bad_ms=0;
        if(++fd_pause_ms>=FD_PAUSE_MAX_MS){fd_stop("FD_RECOVERY_TIMEOUT");return;}
        if(v.scan_count!=fd_fresh_ir&&m.sequence!=fd_fresh_imu){fd_fresh_ir=v.scan_count;fd_fresh_imu=m.sequence;if(fd_fresh_count<3)fd_fresh_count++;}
        if(fd_fresh_count>=3&&fabsf(sl)<20&&fabsf(sr)<20){fd_paused=0;fd_reset_drive();}
        return;
    }
    float rem=120.0f-x;
    if(rem<=1.0f){
        Motor_SetPairPermille(0,0);fd_reset_drive();
        if(fabsf(sl)<20&&fabsf(sr)<20){if(++fd_settle>=160U){
            fd_stop(NULL);return;
        }}else fd_settle=0;
        return;
    }
    fd_settle=0;
    /* Keep floor speed above FA_BreakawayAssist (55 PPS ~21.8 mm/s) so FD
     * overcomes low-speed friction across the final 6 mm to 163 mm / 43 mm. */
    float vref=fminf(FD_SPEED_MAX_MM_S,fmaxf(FD_SPEED_MIN_MM_S,22.0f+1.5f*rem));
    vref=-vref;
    fd_last_vref=vref;
    fd_vcmd+=fmaxf(-0.20f,fminf(0.20f,vref-fd_vcmd));
    float pps=fd_vcmd/MOTION_MM_PER_COUNT;
    float steer=DriveHeading_Steer(fd_yaw0,a,gz,4.0f,0.25f,15.0f);
    steer=fmaxf(-fabsf(pps),fminf(fabsf(pps),steer)); /* No forward wheel reference on retreat. */
    int16_t pl,pr;
#if defined(USE_MPROF_CONTROLLER)
    MProfDrive_StepFrontAlignPPS(pps+steer,pps-steer,sl,sr,gz,1U,220.0f,&pl,&pr);
#else
    DriveWheel_Config cfg=DriveWheel_CorridorDefault;cfg.max_pwm=220.0f;
    DriveWheel_StepSigned(&fd_wheels,&cfg,pps+steer,pps-steer,sl,sr,&pl,&pr);
#endif
    fd_last_pl=pl;fd_last_pr=pr;
    if(fabsf(sl)<10&&fabsf(sr)<10&&(abs(pl)>185||abs(pr)>185)){
        if(++fd_stall>400U){fd_phase_x100=(int32_t)lroundf(x*100);fd_stop("STALL");return;}
    }else fd_stall=0;
    Motor_SetPairPermille(pl,pr);
}

static IR_Simple_Calib_t ir_ref;
#define DIAG_SWEEP_MM 509.0f
static uint32_t diag_repeats[10],diag_samples,diag_drops;
static float diag_last_x,diag_max_gap;
static uint8_t diag_option(uint8_t opt){return opt>=MENU_CAL_DIAG_F_M10 && opt<=MENU_CAL_DIAG_R_P10;}
static unsigned diag_index(void){return active-MENU_CAL_DIAG_F_M10;}
static int diag_offset(void){return ((int)(diag_index()%5U)-2)*5;}
static uint8_t still(void){return fabsf(Encoder_GetLeftSpeedPPS())<100.0f&&fabsf(Encoder_GetRightSpeedPPS())<100.0f;}
static void finish(const char *reason){
    if(active==MENU_CAL_FRONT_DISTANCE)BT_Printf("FD,END,reason=%s\r\n",reason);
    if(active>=MENU_CAL_POST&&active<=MENU_CAL_ENTER && stage==1)
        BT_Printf("LC_CAL,END,reason=%s\r\n",reason);
    if(diag_option(active)&&stage==1U)
        BT_Printf("DGC,END,reason=%s,samples=%lu,drops=%lu,max_gap100=%ld\r\n",reason,(unsigned long)diag_samples,(unsigned long)diag_drops,(long)lroundf(diag_max_gap*100.0f));
    BT_Printf("CALH,RESULT,option=%u,reason=%s,locked=%u\r\n",active,reason,Motor_OutputsLocked());
    active=MODE_MENU_NO_SELECTION;stage=0U;
}
uint8_t CalHub_Busy(void){return active!=MODE_MENU_NO_SELECTION;}
const char *CalHub_StateText(void){return !CalHub_Busy()?"Hold / Start":stage==0?"Wait: hands clear":active>=MENU_CAL_POST&&active<=MENU_CAL_ENTER?"Push 180 mm":diag_option(active)?"Push 764 mm":active==MENU_CAL_FRONT_DISTANCE?"Front sweep auto":"Keep still";}
void CalHub_Abort(IRC_Context *irc){
    if(IRC_IsMotionActive(irc))IRC_Abort(irc,"USER_STOP");
    if(fd_running){fd_running=0;Motor_LockOutputs();}
    if(CalHub_Busy())finish("STOP");
    Motor_LockOutputs();
}
static uint8_t sync_sequence(void){
    uint32_t seq;
    if(Flash_IRSequence(&seq)!=FLASH_OK)return 0U;
    if(seq!=ir_seq){memset(&data,0,sizeof data);ir_seq=seq;}
    return 1U;
}
static void report_fit(const LC_Config *c,const char *src){
    const LC_SideConfig *s[2]={&c->left,&c->right};
    for(unsigned i=0;i<2;i++)BT_Printf("CALH,LC_VALUES,src=%s,side=%u,fall=%u,post=%u,wall=%u,xpost100=%ld,xlost100=%ld,xenter100=%ld\r\n",
        src,i,s[i]->t_fall,s[i]->t_post,s[i]->t_wall,(long)lroundf(s[i]->x_edge_post_mm*100),(long)lroundf(s[i]->x_edge_wall_mm*100),(long)lroundf(s[i]->x_edge_wall_enter_mm*100));
}
void CalHub_Report(MPU6050_Handle_t *mpu){
    IR_Simple_Calib_t ir;Flash_DWCenter dw;Flash_FACenter fa;LC_Config lc;MPU_Calib_Flash_t mc;
    (void)sync_sequence();
    uint8_t ir_ok=Flash_LoadIRCalibChecked(&ir)==FLASH_OK&&ir.has_open_calib;
    uint8_t dw_ok=Flash_LoadDWCenter(&dw)==FLASH_OK;
    uint8_t fa_ok=Flash_LoadFrontCenter(&fa)==FLASH_OK;
    uint8_t lc_ok=Flash_LoadLCConfig(&lc)==FLASH_OK;
    uint8_t mc_ok=Flash_LoadMPUCalibChecked(&mc)==FLASH_OK;
    BT_Printf("CALH,STATUS,ir=%u,mpu=%u,dw=%u,fa=%u,lc=%u,post=%u,lost=%u,enter=%u\r\n",
        ir_ok,mpu&&mpu->calibrated&&!mpu->calibrating,dw_ok,fa_ok,lc_ok,
        data.count[0],data.count[1],data.count[2]);
    if(lc_ok)report_fit(&lc,"FLASH");
    if(ir_ok)BT_Printf("CALH,IR_FLASH,l0=%u/%u,r0=%u/%u,l45=%u/%u,r45=%u/%u,l90=%u/%u,r90=%u/%u,seq=%lu\r\n",
        ir.wall_off_l0,ir.wall_on_l0,ir.wall_off_r0,ir.wall_on_r0,
        ir.wall_off_l45,ir.wall_on_l45,ir.wall_off_r45,ir.wall_on_r45,
        ir.wall_off_l90,ir.wall_on_l90,ir.wall_off_r90,ir.wall_on_r90,(unsigned long)ir_seq);
    if(dw_ok)BT_Printf("CALH,DW_FLASH,left=%u,right=%u,seq=%lu\r\n",dw.left,dw.right,(unsigned long)dw.ir_sequence);
    if(fa_ok)BT_Printf("CALH,FA_FLASH,l90=%u,r90=%u,l90_th=%u/%u,r90_th=%u/%u\r\n",
        fa.l90,fa.r90,fa.wall_off_l90,fa.wall_on_l90,fa.wall_off_r90,fa.wall_on_r90);
    if(mc_ok)BT_Printf("CALH,MPU_FLASH,bias_mdps=%ld,valid=%u\r\n",(long)lroundf(mc.gyro_z_offset*1000.0f),(unsigned)mc.is_valid);
    if(lc_ok)report_fit(&lc,"FLASH");
    FrontDistanceLut fd;BT_Printf("FD,STATUS,valid=%u\r\n",Flash_LoadFrontDistance(&fd)==FLASH_OK);
}
static void flash_begin(void){IR_Stop();Control_Stop();Motor_LockOutputs();}
static void flash_end(uint8_t ir){Control_Start();if(ir)IR_StartScan();}
void CalHub_Start(const ModeMenu *m,IRC_Context *irc,MPU6050_Handle_t *mpu,uint32_t now){
    if(!m||m->page!=MODE_MENU_PAGE_CAL||m->active_encoder_option>=MENU_CAL_BACK)return;
    uint8_t opt=m->active_encoder_option;
    if(CalHub_Busy()||IRC_IsMotionActive(irc)||!Motor_OutputsLocked()||!Control_IsRunning()){
        BT_SendString("CALH,REJECT,reason=BUSY_OR_NOT_LOCKED\r\n");return;
    }
    if(opt==MENU_CAL_STATUS){CalHub_Report(mpu);return;}
    if(opt==MENU_CAL_IR){IRC_Arm(irc,now,0U);return;}
    if(opt==MENU_CAL_MPU){
        if(!mpu){BT_SendString("CALH,REJECT,reason=MPU_NOT_READY\r\n");return;}
        active=opt;stage=0;start_ms=now;
        BT_SendString("CALH,START,option=1,keep_still=1\r\n");return;
    }
    if(!sync_sequence()||Flash_LoadIRCalibChecked(&ir_ref)!=FLASH_OK||!ir_ref.has_open_calib){
        BT_SendString("CALH,REJECT,reason=NEED_IR_WALL_OPEN\r\n");return;
    }
    if(opt==MENU_CAL_SAVE_LC){
        LC_Config cfg;
        if(!LC_ManualFit(&data,&cfg)){BT_SendString("CALH,REJECT,reason=LC_NEEDS_3_VALID_SWEEPS_EACH_OR_BAD_SEPARATION\r\n");return;}
        report_fit(&cfg,"CANDIDATE");flash_begin();Flash_Status_t st=Flash_SaveLCConfig(&cfg);flash_end(0U);
        BT_Printf("CALH,LC_SAVE,status=%u\r\n",st);CalHub_Report(mpu);return;
    }
    if((diag_option(opt)||opt==MENU_CAL_FRONT_DISTANCE)&&(!mpu||!mpu->calibrated||mpu->calibrating)){
        BT_SendString("CALH,REJECT,reason=NEED_MPU_READY\r\n");return;
    }
    if(opt>=MENU_CAL_POST&&opt<=MENU_CAL_ENTER){
        if(!mpu||!mpu->calibrated||mpu->calibrating){BT_SendString("CALH,REJECT,reason=NEED_MPU_READY\r\n");return;}
        kind=opt-MENU_CAL_POST;
        if(data.count[kind]>=LC_MANUAL_REPEATS){
            BT_SendString("CALH,REJECT,reason=THREE_SWEEPS_ALREADY_CAPTURED_RESTART_TO_RETAKE\r\n");return;
        }
    }
    active=opt;stage=0;start_ms=now;last_ms=now;last_prog_ms=now;scan=0;n=0;stationary_ms=0;
    BT_Printf("CALH,START,option=%u,locked=1,wait_ms=1000\r\n",opt);
}
void CalHub_Retake(const ModeMenu *m, IRC_Context *irc, MPU6050_Handle_t *mpu, uint32_t now){
    if(!m||m->page!=MODE_MENU_PAGE_CAL)return;
    CalHub_Abort(irc);
    if(m->active_encoder_option>=MENU_CAL_POST&&m->active_encoder_option<=MENU_CAL_ENTER){
        unsigned k=m->active_encoder_option-MENU_CAL_POST;
        data.count[k]=0;
        BT_Printf("CALH,RETAKE,kind=%u,remaining=3\r\n",k+1U);
        CalHub_Report(mpu);
        return;
    }
    if(m->active_encoder_option==MENU_CAL_IR||m->active_encoder_option==MENU_CAL_MPU||
       m->active_encoder_option==MENU_CAL_DW||m->active_encoder_option==MENU_CAL_FA||diag_option(m->active_encoder_option)||m->active_encoder_option==MENU_CAL_FRONT_DISTANCE)
        CalHub_Start(m,irc,mpu,now);
}
static char lc_rx_buf[128];
static uint8_t lc_rx_len=0U,lc_rx_active=0U;
static void lc_import_apply(const char *buf,const ModeMenu *m,IRC_Context *irc,MPU6050_Handle_t *mpu){
    if(!m||m->page!=MODE_MENU_PAGE_CAL||CalHub_Busy()||IRC_IsMotionActive(irc)||
       !Motor_OutputsLocked()||!Control_IsRunning()){
        BT_SendString("CALH,REJECT,reason=BUSY_OR_NOT_LOCKED\r\n");return;
    }
    if(!sync_sequence()||Flash_LoadIRCalibChecked(&ir_ref)!=FLASH_OK||!ir_ref.has_open_calib){
        BT_SendString("CALH,REJECT,reason=NEED_IR_WALL_OPEN\r\n");return;
    }
    unsigned v[12];
    int consumed=0;
    if(sscanf(buf,"%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u%n",
              &v[0],&v[1],&v[2],&v[3],&v[4],&v[5],
              &v[6],&v[7],&v[8],&v[9],&v[10],&v[11],&consumed)!=12 ||
       buf[consumed]!='\0'){
        BT_SendString("CALH,REJECT,reason=LC_IMPORT_BAD_FRAME\r\n");return;
    }
    LC_Config cfg;
    memset(&cfg,0,sizeof cfg);
    LC_GetDefaultConfig(&cfg);
    cfg.left.t_fall=(uint16_t)v[0];
    cfg.left.t_post=(uint16_t)v[1];
    cfg.left.t_wall=(uint16_t)v[2];
    cfg.left.x_edge_post_mm=(float)v[3]/100.0f;
    cfg.left.x_edge_wall_mm=(float)v[4]/100.0f;
    cfg.left.x_edge_wall_enter_mm=(float)v[5]/100.0f;
    cfg.left.enabled=1U;
    cfg.right.t_fall=(uint16_t)v[6];
    cfg.right.t_post=(uint16_t)v[7];
    cfg.right.t_wall=(uint16_t)v[8];
    cfg.right.x_edge_post_mm=(float)v[9]/100.0f;
    cfg.right.x_edge_wall_mm=(float)v[10]/100.0f;
    cfg.right.x_edge_wall_enter_mm=(float)v[11]/100.0f;
    cfg.right.enabled=1U;
    if(!LC_ConfigValid(&cfg)){
        BT_SendString("CALH,REJECT,reason=LC_IMPORT_INVALID\r\n");return;
    }
    report_fit(&cfg,"IMPORT");
    flash_begin();
    Flash_Status_t st=Flash_SaveLCConfig(&cfg);
    flash_end(0U);
    BT_Printf("CALH,LC_SAVE,status=%u\r\n",st);
    CalHub_Report(mpu);
}
uint8_t CalHub_Consume(char ch,const ModeMenu *m,IRC_Context *irc,MPU6050_Handle_t *mpu){
    if(lc_rx_active){
        if(ch==';'){
            lc_rx_buf[lc_rx_len]='\0';
            lc_rx_active=0U;
            lc_import_apply(lc_rx_buf,m,irc,mpu);
            return 1U;
        }
        if((ch>='0'&&ch<='9')||ch==','){
            if(lc_rx_len+1U<sizeof(lc_rx_buf)){lc_rx_buf[lc_rx_len++]=ch;return 1U;}
        }
        lc_rx_active=0U;lc_rx_len=0U;
        BT_SendString("CALH,REJECT,reason=LC_IMPORT_BAD_FRAME\r\n");
        return 1U;
    }
    if(ch=='j'&&m&&m->page==MODE_MENU_PAGE_CAL){
        lc_rx_active=1U;lc_rx_len=0U;
        return 1U;
    }
    return 0U;
}
static uint8_t complete_trace(void){
    for(unsigned s=0;s<2;s++){
        if(trace[s][0]==MISSING||trace[s][90]==MISSING)return 0;
        for(unsigned i=1;i<90;i++)if(trace[s][i]==MISSING){
            unsigned j=i+1;while(j<90&&trace[s][j]==MISSING)j++;
            if(j-i>2)return 0;
            float a=trace[s][i-1],b=trace[s][j];
            unsigned first=i;
            for(;i<j;i++)trace[s][i]=(uint16_t)lroundf(a+(b-a)*(float)(i-first+1)/(float)(j-first+1));
            i=j-1;
        }
    }
    memcpy(data.adc[kind][data.count[kind]],trace,sizeof trace);data.count[kind]++;
    return 1;
}
static void static_center(const IR_WallSnapshot *v,MPU6050_Handle_t *mpu){
    unsigned side=active==MENU_CAL_DW;
    unsigned a=side?IR_WALL_L0:IR_WALL_L90,b=side?IR_WALL_R0:IR_WALL_R90;
    unsigned sa=side?IR_WALL_L90:IR_WALL_L0,sb=side?IR_WALL_R90:IR_WALL_R0;
    uint16_t l=v->ema10_adc[a],r=v->ema10_adc[b];
    if(l>=4090||r>=4090){finish("SATURATED");return;}
    samples[0][n]=l;samples[1][n]=r;
    samples[2][n]=v->ema10_adc[sa];samples[3][n]=v->ema10_adc[sb];
    n++;
    if(n<CAL_SAMPLES)return;
    uint16_t med[2],p10[2],p90[2];
    for(unsigned i=0;i<2;i++)if(!DriveCal_Summarize(samples[i],CAL_SAMPLES,96U,&med[i],&p10[i],&p90[i])){finish("SIGNAL_QUALITY");return;}
    uint16_t on_l=side?ir_ref.wall_on_l0:ir_ref.wall_on_l90;
    uint16_t on_r=side?ir_ref.wall_on_r0:ir_ref.wall_on_r90;
    uint16_t off_l=side?ir_ref.wall_off_l0:ir_ref.wall_off_l90;
    uint16_t off_r=side?ir_ref.wall_off_r0:ir_ref.wall_off_r90;
    if(p10[0]<on_l||p10[1]<on_r||off_l>=on_l||off_r>=on_r){finish("WALL_NOT_PRESENT");return;}
    uint16_t sec_on_l=side?ir_ref.wall_on_l90:ir_ref.wall_on_l0;
    uint16_t sec_on_r=side?ir_ref.wall_on_r90:ir_ref.wall_on_r0;
    uint16_t sec_off_l=side?ir_ref.wall_off_l90:ir_ref.wall_off_l0;
    uint16_t sec_off_r=side?ir_ref.wall_off_r90:ir_ref.wall_off_r0;
    uint16_t sec_med[2]={0},sec_p10[2]={0},sec_p90[2]={0};
    uint8_t save_sec=0U;
    if(sec_off_l<sec_on_l && sec_off_r<sec_on_r &&
       DriveCal_Summarize(samples[2],CAL_SAMPLES,96U,&sec_med[0],&sec_p10[0],&sec_p90[0]) &&
       DriveCal_Summarize(samples[3],CAL_SAMPLES,96U,&sec_med[1],&sec_p10[1],&sec_p90[1]) &&
       sec_med[0]<4090 && sec_med[1]<4090 &&
       sec_p10[0]>=sec_on_l && sec_p10[1]>=sec_on_r){
        save_sec=1U;
    }
    flash_begin();Flash_Status_t st, st_sec=FLASH_OK;
    if(side){
        Flash_DWCenter c={ir_seq,med[0],med[1]};
        st=Flash_SaveDWCenter(&c);
        if(st==FLASH_OK && save_sec){
            Flash_FACenter fc={sec_med[0],sec_med[1],sec_on_l,sec_off_l,sec_on_r,sec_off_r};
            st_sec=Flash_SaveFrontCenter(&fc);
        }
    } else {
        Flash_FACenter c={med[0],med[1],on_l,off_l,on_r,off_r};
        st=Flash_SaveFrontCenter(&c);
        if(st==FLASH_OK && save_sec){
            Flash_DWCenter dc={ir_seq,sec_med[0],sec_med[1]};
            st_sec=Flash_SaveDWCenter(&dc);
        }
    }
    flash_end(1U);
    BT_Printf("CALH,CENTER,option=%u,left=%u,right=%u,p10_l=%u,p10_r=%u,p90_l=%u,p90_r=%u,flash=%u\r\n",active,med[0],med[1],p10[0],p10[1],p90[0],p90[1],st);
    if(save_sec){
        if(side) BT_Printf("CALH,FA_AUTO,l90=%u,r90=%u,flash=%u\r\n",sec_med[0],sec_med[1],st_sec);
        else     BT_Printf("CALH,DW_AUTO,l0=%u,r0=%u,flash=%u\r\n",sec_med[0],sec_med[1],st_sec);
    }
    finish((st==FLASH_OK && (!save_sec || st_sec==FLASH_OK))?"DONE":"FLASH_SAVE");CalHub_Report(mpu);
}
/* Independent experimental capture: no Flash writes and no motor commands. */
static void diag_service(const IR_WallSnapshot *v,MPU6050_Handle_t *mpu,uint32_t now){
    int32_t l=Encoder_GetLeftCount()-l0,r=Encoder_GetRightCount()-r0;
    float x=0.5f*((float)l+(float)r)*MOTION_MM_PER_COUNT,a=0.0f,gz=0.0f;
    float lr=((float)l-(float)r)*MOTION_MM_PER_COUNT;
    float sl=Encoder_GetLeftSpeedPPS()*MOTION_MM_PER_COUNT,sr=Encoder_GetRightSpeedPPS()*MOTION_MM_PER_COUNT;
    const char *bad=NULL;
    if(!DriveBase_ReadIMU(mpu,&a,&gz))bad="IMU";
    float e=DriveHeading_WrapDeg(a-yaw0);
    if(!bad){
        if(fabsf(e)>3.0f)bad="YAW";
        else if(fabsf(lr)>6.0f)bad="LR_DIFF";
        else if(x< -2.0f||x<max_x-2.0f)bad="BACK";
        else if(fabsf(sl)>100.0f||fabsf(sr)>100.0f)bad="SPEED";
        else if(x>DIAG_SWEEP_MM+10.0f)bad="OVERSHOOT";
    }
    if(bad){
        BT_Printf("DGC,BAD_PUSH,why=%s,s100=%ld,yaw_cd=%ld,lr100=%ld\r\n",bad,(long)lroundf(x*100),(long)lroundf(e*100),(long)lroundf(lr*100));
        finish("BAD_PUSH");return;
    }
    if(x>max_x)max_x=x;
    if(now-last_log_ms>=40U){
        last_log_ms=now;
        char line[320];
        int len=snprintf(line,sizeof line,"DGC_CSV,ms=%lu,offset_mm=%d,dir=%u,repeat=%lu,s100=%ld,enc_l=%ld,enc_r=%ld,yaw_cd=%ld,gz_cd=%ld,scan=%lu,L0=%u,R0=%u,L45=%u,R45=%u,L90=%u,R90=%u,l0=%u,r0=%u,l45=%u,r45=%u,l90=%u,r90=%u\r\n",
            (unsigned long)(now-start_ms),diag_offset(),diag_index()/5U,(unsigned long)diag_repeats[diag_index()],(long)lroundf(x*100),(long)l,(long)r,(long)lroundf(e*100),(long)lroundf(gz*100),(unsigned long)v->scan_count,
            v->raw_adc[IR_WALL_L0],v->raw_adc[IR_WALL_R0],v->raw_adc[IR_WALL_L45],v->raw_adc[IR_WALL_R45],v->raw_adc[IR_WALL_L90],v->raw_adc[IR_WALL_R90],
            v->ema10_adc[IR_WALL_L0],v->ema10_adc[IR_WALL_R0],v->ema10_adc[IR_WALL_L45],v->ema10_adc[IR_WALL_R45],v->ema10_adc[IR_WALL_L90],v->ema10_adc[IR_WALL_R90]);
        if(len<=0||len>=(int)sizeof line||!BT_TrySendData((const uint8_t*)line,(uint16_t)len))diag_drops++;
        else{
            float gap=x-diag_last_x;if(gap>diag_max_gap)diag_max_gap=gap;
            diag_last_x=x;diag_samples++;
        }
    }
    if(now-last_prog_ms>=250U){
        last_prog_ms=now;
        BT_Printf("DGC,PROGRESS,s100=%ld,target_mm=764,samples=%lu,drops=%lu\r\n",(long)lroundf(x*100),(unsigned long)diag_samples,(unsigned long)diag_drops);
    }
    if(x>=DIAG_SWEEP_MM-2.0f&&still()){
        if(!stationary_ms)stationary_ms=now;
        if(now-stationary_ms>=300U)finish(diag_samples>=100U&&diag_drops==0U&&diag_max_gap<=5.0f?"DONE":"GAPS_OR_DROPS");
    }else stationary_ms=0;
}
void CalHub_Service(const ModeMenu *m,MPU6050_Handle_t *mpu,uint32_t now){
    if(!CalHub_Busy())return;
    if(!m||m->page!=MODE_MENU_PAGE_CAL||m->active_encoder_option!=active||(!Motor_OutputsLocked()&&!(active==MENU_CAL_FRONT_DISTANCE&&fd_running))||Board_GetClockFault()){
        fd_running=0;Motor_LockOutputs();finish("RESOURCE_LOST");return;
    }
    if(stage==0){
        if(now-start_ms<1000U||Board_ButtonPressed())return;
        if(active==MENU_CAL_MPU){
            (void)MPU6050_Calibrate(mpu);stage=1;start_ms=now;return;
        }
        IR_WallSnapshot v;
        if(Control_GetWallIRSnapshot(&v)!=IR_WALL_VALID){if(now-start_ms>5000U)finish("IR_NOT_READY");return;}
        if(active==MENU_CAL_FRONT_DISTANCE){
            float gz;if(!DriveBase_ReadIMU(mpu,&fd_yaw0,&gz)||fabsf(gz)>3||fabsf(Encoder_GetLeftSpeedPPS())>=20||fabsf(Encoder_GetRightSpeedPPS())>=20){
                if(now-start_ms>5000U)finish("NOT_STILL");
                return;
            }
            /* Geometric 43 mm datum is operator-positioned, independent of
             * legacy FA setpoint. Use live ADC as this sweep's return guard. */
            Flash_FACenter old={0};(void)Flash_LoadFrontCenter(&old);
            uint16_t fl=v.ema10_adc[IR_WALL_L90],fr=v.ema10_adc[IR_WALL_R90];
            BT_Printf("FD,CENTER,l90=%u,r90=%u,fa_l90=%u,fa_r90=%u,open_l=%u,open_r=%u\r\n",fl,fr,old.l90,old.r90,ir_ref.open_l90,ir_ref.open_r90);
            if(fl<150U||fr<150U||fl<=ir_ref.open_l90+100U||fr<=ir_ref.open_r90+100U||fl>=3000U||fr>=3000U){finish("CENTER_WALL_NOT_VISIBLE_OR_NEAR");return;}
            fd_center.l90=fl;fd_center.r90=fr;
            fd_l0=Encoder_GetLeftCount();fd_r0=Encoder_GetRightCount();fd_mpu=mpu;
            memset(&fd_capture,0,sizeof fd_capture);fd_reset_drive();
            fd_pass=fd_done=0;fd_fault=NULL;fd_leg_tick=fd_settle=fd_stall=fd_drops=0;
            fd_phase_ev=fd_phase_from=fd_phase_to=0;fd_phase_x100=0;fd_phase_reason=NULL;
            fd_paused=fd_pause_count=fd_fresh_count=fd_bad_mask=0;fd_pause_ms=fd_bad_ms=0;fd_ir_age_us=fd_imu_age_us=0;
            if(!Motor_OneBoxUnlockOutputs()){finish("MOTOR_LOCKED");return;}
            BT_Printf("FD,START,range_mm=43..163,rounds=1,one_way=1,speed_mm_s=45,ir_seq=%lu\r\n",(unsigned long)ir_seq);
            fd_running=1;
        }
        if(diag_option(active)){
            float gz;
            if(!DriveBase_ReadIMU(mpu,&yaw0,&gz)||fabsf(gz)>3.0f||!still()){if(now-start_ms>5000U)finish("NOT_STILL");return;}
            l0=Encoder_GetLeftCount();r0=Encoder_GetRightCount();max_x=0.0f;
            diag_samples=diag_drops=0U;diag_last_x=diag_max_gap=0.0f;
            diag_repeats[diag_index()]++;
            BT_Printf("DGC,START,offset_mm=%d,dir=%u,repeat=%lu,target_mm=764,yaw0_cd=%ld,locked=1,ir_seq=%lu\r\n",diag_offset(),diag_index()/5U,(unsigned long)diag_repeats[diag_index()],(long)lroundf(yaw0*100),(unsigned long)ir_seq);
        }
        if(active>=MENU_CAL_POST&&active<=MENU_CAL_ENTER){
            float gz;
            if(!DriveBase_ReadIMU(mpu,&yaw0,&gz)||fabsf(gz)>3.0f||!still()){if(now-start_ms>5000U)finish("NOT_STILL");return;}
            l0=Encoder_GetLeftCount();r0=Encoder_GetRightCount();max_x=0.0f;
            memset(trace,0xff,sizeof trace);
            BT_Printf("LC_CAL,START,kind=%u,repeat=%u,cell_mm=180,locked=1\r\n",kind+1U,data.count[kind]+1U);
        }
        if(active==MENU_CAL_DW||active==MENU_CAL_FA){l0=Encoder_GetLeftCount();r0=Encoder_GetRightCount();}
        stage=1;start_ms=now;last_ms=now-20U;last_log_ms=now-20U;last_prog_ms=now-250U;scan=0;return;
    }
    if(active==MENU_CAL_MPU){
        if(!mpu||mpu->cal_state==4U||now-start_ms>45000U){finish("MPU_FAILED");return;}
        if(mpu->calibrated&&!mpu->calibrating){
            MPU_Calib_Flash_t b={mpu->gyro_z_offset,MPU_CALIB_MAGIC};
            flash_begin();Flash_Status_t st=Flash_SaveMPUCalibChecked(&b);flash_end(0U);
            BT_Printf("CALH,MPU,bias_mdps=%ld,flash=%u\r\n",(long)lroundf(b.gyro_z_offset*1000),st);
            finish(st==FLASH_OK?"DONE":"FLASH_SAVE");CalHub_Report(mpu);
        }return;
    }
    if(active==MENU_CAL_FRONT_DISTANCE){
        if(fd_phase_ev){
            fd_phase_ev=0U;
            BT_Printf("FD,PHASE,ms=%lu,from=%u,to=%u,d100=%ld,reason=%s,pauses=%u,bad_mask=%u,ir_age_us=%lu,imu_age_us=%lu\r\n",
                      (unsigned long)(now-start_ms),fd_phase_from,fd_phase_to,
                      (long)(4300L+fd_phase_x100),fd_phase_reason?fd_phase_reason:"OK",fd_pause_count,fd_bad_mask,(unsigned long)fd_ir_age_us,(unsigned long)fd_imu_age_us);
        }
        if(fd_done){
            fd_done=0;if(fd_fault){finish(fd_fault);return;}
            FrontDistanceLut lut;float e;
            if(!FD_FitOneWay(&fd_capture,&lut,&e)){finish("FIT_OR_VALIDATION_FAIL");return;}
            for(unsigned i=0;i<FD_BINS;i++)BT_Printf("FD,LUT,d100=%u,l90=%u,r90=%u\r\n",4300U+i*1000U,lut.adc[0][i],lut.adc[1][i]);
            flash_begin();Flash_Status_t st=Flash_SaveFrontDistance(&lut);flash_end(1U);
            BT_Printf("FD,SAVE,status=%u,validation_max100=%ld,drops=%lu\r\n",st,(long)lroundf(e*100),(unsigned long)fd_drops);
            finish(st==FLASH_OK?"DONE":"FLASH_SAVE");return;
        }
        if(now-start_ms>FD_TOTAL_TIMEOUT_MS){fd_stop("TIMEOUT");return;}
        if(now-last_ms<10U)return;
        IR_WallSnapshot v;if(Control_GetWallIRSnapshot(&v)!=IR_WALL_VALID||v.scan_count==scan)return;
        scan=v.scan_count;last_ms=now;
        unsigned p=fd_pass;int32_t l=Encoder_GetLeftCount()-fd_l0,r=Encoder_GetRightCount()-fd_r0;
        float x=-0.5f*(l+r)*MOTION_MM_PER_COUNT,a=fd_yaw0,gz=0;
        if(!DriveBase_ReadIMU(mpu,&a,&gz))return;
        if(fd_running&&!fd_paused&&fabsf(DriveHeading_WrapDeg(a-fd_yaw0))<=3&&fabsf(gz)<=35)FD_AddOneWay(&fd_capture,x,v.ema10_adc[IR_WALL_L90],v.ema10_adc[IR_WALL_R90]);
        if(now-last_log_ms>=40U){last_log_ms=now;char line[256];
            int len=snprintf(line,sizeof line,"FD_CSV,ms=%lu,pass=%u,d100=%ld,enc_l=%ld,enc_r=%ld,yaw_cd=%ld,gz_cd=%ld,v10=%ld,vref10=%ld,pwm_l=%d,pwm_r=%d,scan=%lu,L90=%u,R90=%u,l90=%u,r90=%u\r\n",
                (unsigned long)(now-start_ms),p,(long)lroundf((43+x)*100),(long)l,(long)r,(long)lroundf(DriveHeading_WrapDeg(a-fd_yaw0)*100),(long)lroundf(gz*100),
                (long)lroundf(5*(Encoder_GetLeftSpeedPPS()+Encoder_GetRightSpeedPPS())*MOTION_MM_PER_COUNT),
                (long)lroundf(fd_last_vref*10.0f),(int)fd_last_pl,(int)fd_last_pr,(unsigned long)scan,
                v.raw_adc[IR_WALL_L90],v.raw_adc[IR_WALL_R90],v.ema10_adc[IR_WALL_L90],v.ema10_adc[IR_WALL_R90]);
            if(len<=0||len>=(int)sizeof line||!BT_TrySendData((const uint8_t*)line,(uint16_t)len))fd_drops++;
        }return;
    }
    if(diag_option(active)){
        if(now-start_ms>45000U){finish("TIMEOUT");return;}
        if(now-last_ms<10U)return;
        IR_WallSnapshot v;
        if(Control_GetWallIRSnapshot(&v)!=IR_WALL_VALID||v.scan_count==scan){if(now-last_ms>500U)finish("IR_STALE");return;}
        scan=v.scan_count;last_ms=now;
        diag_service(&v,mpu,now);return;
    }
    uint8_t manual=active>=MENU_CAL_POST&&active<=MENU_CAL_ENTER;
    if(now-start_ms>(manual?30000U:6000U)){if(manual)BT_SendString("LC_CAL,RESULT,reason=TIMEOUT\r\n");finish("TIMEOUT");return;}
    if(now-last_ms<(manual?10U:20U))return;
    IR_WallSnapshot v;
    if(Control_GetWallIRSnapshot(&v)!=IR_WALL_VALID||v.scan_count==scan)return;
    scan=v.scan_count;last_ms=now;
    if(!manual){if(labs(Encoder_GetLeftCount()-l0)>20L||labs(Encoder_GetRightCount()-r0)>20L){finish("NOT_STILL");return;}static_center(&v,mpu);return;}
    int32_t l=Encoder_GetLeftCount()-l0,r=Encoder_GetRightCount()-r0;
    float x=(l+r)*0.5f*MOTION_MM_PER_COUNT,a,gz;
    const char *bad=NULL;
    float yaw_err=0.0f,lr_mm=(l-r)*MOTION_MM_PER_COUNT;
    float sl=Encoder_GetLeftSpeedPPS()*MOTION_MM_PER_COUNT;
    float sr=Encoder_GetRightSpeedPPS()*MOTION_MM_PER_COUNT;
    if(!DriveBase_ReadIMU(mpu,&a,&gz))bad="IMU";
    else{
        yaw_err=DriveHeading_WrapDeg(a-yaw0);
        if(fabsf(yaw_err)>5.0f)bad="YAW";
        else if(fabsf(lr_mm)>6.0f)bad="LR_DIFF";
        else if(x< -2.0f||(x<max_x-2.0f&&!(max_x>=180.0f&&x>=179.0f)))bad="BACK";
        else if(fabsf(sl)>120.0f||fabsf(sr)>120.0f)bad="SPEED";
    }
    if(bad){
        BT_Printf("LC_CAL,BAD_PUSH,why=%s,x_mm=%ld,yaw_cd=%ld,lr100=%ld,sl=%ld,sr=%ld\r\n",
            bad,(long)lroundf(x),(long)lroundf(yaw_err*100.0f),(long)lroundf(lr_mm*100.0f),
            (long)lroundf(sl),(long)lroundf(sr));
        BT_SendString("LC_CAL,RESULT,reason=BAD_PUSH\r\n");finish("BAD_PUSH");return;
    }
    if(x>max_x)max_x=x;
    if(x<=181.0f){
        unsigned bin=(unsigned)lroundf(fmaxf(0.0f,fminf(180.0f,x))/2.0f);
        trace[0][bin]=v.raw_adc[IR_WALL_L0];trace[1][bin]=v.raw_adc[IR_WALL_R0];
    }
    if(now-last_log_ms>=20U){
    last_log_ms=now;
    BT_Printf("LC_CAL_CSV,ms=%lu,kind=%u,repeat=%u,x100=%ld,enc_l=%ld,enc_r=%ld,L0=%u,R0=%u,L45=%u,R45=%u,L90=%u,R90=%u,yaw_cd=%ld\r\n",
        (unsigned long)(now-start_ms),kind+1U,data.count[kind]+1U,(long)lroundf(x*100), (long)l,(long)r,
        v.raw_adc[IR_WALL_L0],v.raw_adc[IR_WALL_R0],v.raw_adc[IR_WALL_L45],v.raw_adc[IR_WALL_R45],
        v.raw_adc[IR_WALL_L90],v.raw_adc[IR_WALL_R90],(long)lroundf(DriveHeading_WrapDeg(a-yaw0)*100));
    }
    if(x>=179.0f&&still()){
        if(!stationary_ms){
            stationary_ms=now;
            BT_Printf("LC_CAL,HOLD_START,x_mm=%ld,hold_ms=300\r\n",(long)lroundf(x));
        }
        if(now-stationary_ms>=300U){
            uint8_t ok=complete_trace();
            BT_Printf("LC_CAL,RESULT,reason=%s,kind=%u,count=%u\r\n",ok?"DONE":"GAPS",kind+1U,data.count[kind]);
            finish(ok?"DONE":"GAPS");CalHub_Report(mpu);
        }
    }else{
        if(stationary_ms){
            BT_Printf("LC_CAL,HOLD_RESET,x_mm=%ld,still=%u\r\n",(long)lroundf(x),still());
            stationary_ms=0;
        }
        if(now-last_prog_ms>=250U){
            last_prog_ms=now;
            BT_Printf("LC_CAL,PROGRESS,x_mm=%ld,target_mm=179\r\n",(long)lroundf(x));
        }
    }
}
#endif
