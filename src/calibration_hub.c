#if defined(MODE_MENU_ONLY)
#include "calibration_hub.h"
#include "lc_manual_fit.h"
#include "flash_storage.h"
#include "drive_base.h"
#include "control.h"
#include "ir_sensor.h"
#include "motor.h"
#include "encoder.h"
#include "bt_debug.h"
#include "system_timer.h"
#include "board.h"
#include <math.h>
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
static IR_Simple_Calib_t ir_ref;
#define DIAG_SWEEP_MM ((float)DGC_SWEEP_MM)
static DiagCalProfile diag_candidate;
static uint16_t diag_mask,diag_bins[6][DGC_BINS];
static uint8_t diag_covered[DGC_BINS];
static uint8_t diag_saturated;
static uint32_t diag_repeats[10],diag_samples,diag_drops;
static float diag_last_x,diag_max_gap;
static uint8_t diag_option(uint8_t opt){return opt>=MENU_CAL_DIAG_F_M10 && opt<=MENU_CAL_DIAG_R_P10;}
static unsigned diag_index(void){return active-MENU_CAL_DIAG_F_M10;}
static int diag_offset(void){return ((int)(diag_index()%5U)-2)*5;}
static uint8_t still(void){return fabsf(Encoder_GetLeftSpeedPPS())<100.0f&&fabsf(Encoder_GetRightSpeedPPS())<100.0f;}
static void finish(const char *reason){
    if(active>=MENU_CAL_POST&&active<=MENU_CAL_ENTER && stage==1)
        BT_Printf("LC_CAL,END,reason=%s\r\n",reason);
    if(diag_option(active)&&stage==1U)
        BT_Printf("DGC,END,reason=%s,samples=%lu,drops=%lu,max_gap100=%ld\r\n",reason,(unsigned long)diag_samples,(unsigned long)diag_drops,(long)lroundf(diag_max_gap*100.0f));
    BT_Printf("CALH,RESULT,option=%u,reason=%s,locked=%u\r\n",active,reason,Motor_OutputsLocked());
    active=MODE_MENU_NO_SELECTION;stage=0U;
}
uint8_t CalHub_Busy(void){return active!=MODE_MENU_NO_SELECTION;}
const char *CalHub_StateText(void){return !CalHub_Busy()?"Hold / Start":stage==0?"Wait: hands clear":active>=MENU_CAL_POST&&active<=MENU_CAL_ENTER?"Push 180 mm":diag_option(active)?"Push 509 mm":"Keep still";}
void CalHub_Abort(IRC_Context *irc){
    if(IRC_IsMotionActive(irc))IRC_Abort(irc,"USER_STOP");
    if(CalHub_Busy())finish("STOP");
    Motor_LockOutputs();
}
static uint8_t sync_sequence(void){
    uint32_t seq;
    if(Flash_IRSequence(&seq)!=FLASH_OK)return 0U;
    if(seq!=ir_seq){memset(&data,0,sizeof data);memset(&diag_candidate,0,sizeof diag_candidate);diag_mask=0U;ir_seq=seq;}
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
    if(ir_ok)BT_Printf("CALH,IR_FLASH,l0=%u/%u,r0=%u/%u,l45=%u/%u,r45=%u/%u,l90=%u/%u,r90=%u/%u,seq=%lu\r\n",
        ir.wall_off_l0,ir.wall_on_l0,ir.wall_off_r0,ir.wall_on_r0,
        ir.wall_off_l45,ir.wall_on_l45,ir.wall_off_r45,ir.wall_on_r45,
        ir.wall_off_l90,ir.wall_on_l90,ir.wall_off_r90,ir.wall_on_r90,(unsigned long)ir_seq);
    if(dw_ok)BT_Printf("CALH,DW_FLASH,left=%u,right=%u,seq=%lu\r\n",dw.left,dw.right,(unsigned long)dw.ir_sequence);
    if(fa_ok)BT_Printf("CALH,FA_FLASH,l90=%u,r90=%u,l90_th=%u/%u,r90_th=%u/%u\r\n",
        fa.l90,fa.r90,fa.wall_off_l90,fa.wall_on_l90,fa.wall_off_r90,fa.wall_on_r90);
    if(mc_ok)BT_Printf("CALH,MPU_FLASH,bias_mdps=%ld,valid=%u\r\n",(long)lroundf(mc.gyro_z_offset*1000.0f),(unsigned)mc.is_valid);
    if(lc_ok)report_fit(&lc,"FLASH");
    DiagCalProfile dp;
    Flash_Status_t ds=Flash_LoadDiagProfile(&dp);
    BT_Printf("DGC,PROFILE_STATUS,flash=%u,pending_mask=%u\r\n",ds,diag_mask);
    if(ds==FLASH_OK)for(unsigned k=0;k<6;k++)BT_Printf("DGC,PROFILE_CH,k=%u,open=%u,on=%u,off=%u,mask=%u\r\n",k,dp.open[k],dp.open[k]+dp.span[k],dp.open[k]+dp.span[k]*4U/5U,dp.sweep_mask);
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
    if(diag_option(opt)&&(!mpu||!mpu->calibrated||mpu->calibrating)){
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
       m->active_encoder_option==MENU_CAL_DW||m->active_encoder_option==MENU_CAL_FA||diag_option(m->active_encoder_option))
        CalHub_Start(m,irc,mpu,now);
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
/* Position-binned sweep capture independent of SPP delivery timing. */
static void diag_capture(const IR_WallSnapshot *v,float x){
    if(x<0 || x>DIAG_SWEEP_MM)return;
    unsigned bin=(unsigned)(x/5.0f);if(bin>=DGC_BINS)bin=DGC_BINS-1U;
    const unsigned ch[6]={IR_WALL_L45,IR_WALL_R45,IR_WALL_L0,IR_WALL_R0,IR_WALL_L90,IR_WALL_R90};
    diag_covered[bin]=1U;
    for(unsigned k=0;k<6;k++){
        uint16_t a=v->ema10_adc[ch[k]];
        if(a>=3900U)diag_saturated=1U;
        if(a>diag_bins[k][bin])diag_bins[k][bin]=a;
    }
}
static uint8_t diag_accept(void){
    unsigned covered=0,missing=0;
    for(unsigned i=0;i<DGC_BINS;i++){
        if(diag_covered[i]){covered++;missing=0;}else if(++missing>1U)return 0U;
    }
    if(diag_saturated || covered<100U)return 0U;
    unsigned j=diag_index();
    for(unsigned k=0;k<6;k++){
        uint16_t v[DGC_BINS];unsigned n=0;
        for(unsigned i=0;i<DGC_BINS;i++)if(diag_covered[i])v[n++]=diag_bins[k][i];
        for(unsigned i=1;i<n;i++){uint16_t a=v[i];unsigned h=i;while(h&&v[h-1]>a){v[h]=v[h-1];h--;}v[h]=a;}
        diag_candidate.reference[j][k]=v[(n-1U)*98U/100U];
    }
    diag_mask|=(uint16_t)(1U<<j);
    BT_Printf("DGC,SWEEP_ACCEPT,mask=%u,bins=%u\r\n",diag_mask,covered);
    if((diag_mask&DGC_CENTER_MASK)!=DGC_CENTER_MASK)return 1U;
    if(j!=2U && j!=7U && diag_mask!=DGC_FULL_MASK)return 1U;
    diag_candidate.ir_sequence=ir_seq;
    const uint16_t open[6]={ir_ref.open_l45,ir_ref.open_r45,ir_ref.open_l0,ir_ref.open_r0,ir_ref.open_l90,ir_ref.open_r90};
    memcpy(diag_candidate.open,open,sizeof open);
    if(!DGC_Fit(&diag_candidate,diag_mask==DGC_FULL_MASK?DGC_FULL_MASK:DGC_CENTER_MASK)){
        BT_SendString("DGC,PROFILE_REJECT,reason=SIGNAL_QUALITY\r\n");return 0U;
    }
    flash_begin();Flash_Status_t st=Flash_SaveDiagProfile(&diag_candidate);flash_end(1U);
    BT_Printf("DGC,PROFILE_SAVE,status=%u,mask=%u\r\n",st,diag_candidate.sweep_mask);
    if(st!=FLASH_OK)return 0U;
    for(unsigned k=0;k<6;k++)BT_Printf("DGC,PROFILE_CH,k=%u,open=%u,on=%u,off=%u,mask=%u\r\n",k,diag_candidate.open[k],diag_candidate.open[k]+diag_candidate.span[k],diag_candidate.open[k]+diag_candidate.span[k]*4U/5U,diag_candidate.sweep_mask);
    return 1U;
}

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
    diag_capture(v,x);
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
        BT_Printf("DGC,PROGRESS,s100=%ld,target_mm=509,samples=%lu,drops=%lu\r\n",(long)lroundf(x*100),(unsigned long)diag_samples,(unsigned long)diag_drops);
    }
    if(x>=DIAG_SWEEP_MM-2.0f&&still()){
        if(!stationary_ms)stationary_ms=now;
        if(now-stationary_ms>=300U){
            if(diag_accept())finish("DONE");else finish("PROFILE_OR_COVERAGE");
        }
    }else stationary_ms=0;
}
void CalHub_Service(const ModeMenu *m,MPU6050_Handle_t *mpu,uint32_t now){
    if(!CalHub_Busy())return;
    if(!m||m->page!=MODE_MENU_PAGE_CAL||m->active_encoder_option!=active||!Motor_OutputsLocked()||Board_GetClockFault()){
        Motor_LockOutputs();finish("RESOURCE_LOST");return;
    }
    if(stage==0){
        if(now-start_ms<1000U||Board_ButtonPressed())return;
        if(active==MENU_CAL_MPU){
            (void)MPU6050_Calibrate(mpu);stage=1;start_ms=now;return;
        }
        IR_WallSnapshot v;
        if(Control_GetWallIRSnapshot(&v)!=IR_WALL_VALID){if(now-start_ms>5000U)finish("IR_NOT_READY");return;}
        if(diag_option(active)){
            float gz;
            if(!DriveBase_ReadIMU(mpu,&yaw0,&gz)||fabsf(gz)>3.0f||!still()){if(now-start_ms>5000U)finish("NOT_STILL");return;}
            l0=Encoder_GetLeftCount();r0=Encoder_GetRightCount();max_x=0.0f;
            unsigned j=diag_index();
            if(j==0U || ((j==2U||j==7U) && (diag_mask&DGC_CENTER_MASK)==DGC_CENTER_MASK)){
                diag_mask=0U;memset(&diag_candidate,0,sizeof diag_candidate);
            }
            diag_mask&=(uint16_t)~(1U<<j);
            memset(diag_bins,0,sizeof diag_bins);memset(diag_covered,0,sizeof diag_covered);diag_saturated=0U;
            diag_samples=diag_drops=0U;diag_last_x=diag_max_gap=0.0f;
            diag_repeats[diag_index()]++;
            BT_Printf("DGC,START,offset_mm=%d,dir=%u,repeat=%lu,target_mm=509,yaw0_cd=%ld,locked=1,ir_seq=%lu\r\n",diag_offset(),diag_index()/5U,(unsigned long)diag_repeats[diag_index()],(long)lroundf(yaw0*100),(unsigned long)ir_seq);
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
