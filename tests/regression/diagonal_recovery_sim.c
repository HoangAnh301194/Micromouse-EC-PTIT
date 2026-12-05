/* Closed-loop *kinematics* benchmark of shared C control, not an optical
 * simulation. ADC pulses are exogenous, derived approximately from logs.
 * Motor lag is a sensitivity sweep, not an identified model. No map clearance
 * claim is made. RIGHT-positive local x and heading. */
#include "diagonal_bench.h"
#include "drive_base_core.h"
#include "turn_arc_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static float clip(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
static void pulse(float s,float origin,int sign,uint16_t a[6]){
    /* Earlier front, then diagonal, then lateral; measured 04:56:51 return
       roughly 380..468mm. Gaussian pulses are synthetic approximations. */
    const float center[3]={origin+31,origin+50,origin+15};
    const float width[3]={21,17,20};
    const float peak[3]={2450,2150,380};
    for(unsigned i=0;i<3;i++){
        float d=(s-center[i])/width[i];
        unsigned k=2*i+(sign<0);
        a[k]=(uint16_t)fminf(4095,a[k]+peak[i]*expf(-0.5f*d*d));
    }
}
int main(void){
    puts("variant,pps,offset_mm,tau_ms,cue_case,peak_cross_mm,end_cross_mm,peak_yaw_deg,end_yaw_deg,elapsed_ms,rec_mm,rec_ticks,blocked,fail");
    for(unsigned m=0;m<4;m++)for(unsigned p=2000;p<=4000;p+=1000)
    for(int off=-10;off<=10;off+=5)for(unsigned tau=20;tau<=80;tau*=2)
    for(unsigned cue_case=0;cue_case<3;cue_case++){
        DB_State db; DB_Reset(&db);DB_Recovery rec;DB_RecoveryReset(&rec);
        float cross=(float)off,yaw=0,gz=0,s=0,progress=0,base=0,l=0,r=0;
        float max_cross=fabsf(cross),max_yaw=0,rec_mm=0;
        unsigned k=0,rec_ticks=0,scan=0,fail=0,blocked=0;
        uint16_t adc[6]={0};
        for(;k<20000 && progress<509;k++){
            if(k%5==0){
                for(unsigned j=0;j<6;j++)adc[j]=10;
                if(cue_case)pulse(progress,140,cue_case==1?1:-1,adc);
                if(cue_case)pulse(progress,375,cue_case==1?1:-1,adc);
                scan++;
            }
            float rem=509-progress;
            DB_Output o=DB_Step(&db,2,scan,adc,s,rem,yaw);
            DB_RecoveryOutput a=DB_RecoveryStep(&rec,&o,2,m,s,rem,cross,yaw,gz);
            blocked=a.blocked||o.entry_blocked;
            if(a.timeout){fail=2;break;}
            if(fabsf(cross)>15||fabsf(yaw)>15){fail=1;break;}
            float target=fmaxf(38,fminf((float)p/TURN_ARC_COUNTS_PER_MM,sqrtf(4000*rem)))*a.speed_scale;
            base+=clip(target-base,-2,2);
            float pps=base*TURN_ARC_COUNTS_PER_MM;
            float h=DriveHeading_Steer(a.correction_deg,-yaw,gz,45,5,0.4f*pps);
            float u=DB_CombineSteer(&o,h,0.4f*pps),rl,rr;
            DriveBase_DesaturateDiff(pps,u,8000,fminf(1200,0.6f*pps),&rl,&rr);
            l+=(rl-l)/(float)tau;r+=(rr-r)/(float)tau;
            float ds=0.0005f*(l+r)/TURN_ARC_COUNTS_PER_MM;
            float rate=(l-r)/TURN_ARC_COUNTS_PER_MM/TURN_ARC_WHEEL_BASE_MM*57.2957795f;
            float mid=(yaw+0.0005f*rate)*0.01745329252f;
            cross+=ds*sinf(mid);progress+=ds*cosf(mid);s+=ds;yaw+=0.001f*rate;gz=-rate;
            max_cross=fmaxf(max_cross,fabsf(cross));max_yaw=fmaxf(max_yaw,fabsf(yaw));
            if(a.mode==DB_RECOVERY){rec_ticks++;rec_mm+=ds;}
        }
        if(!fail&&k>=20000)fail=3;
        printf("%u,%u,%d,%u,%u,%.5f,%.5f,%.5f,%.5f,%u,%.5f,%u,%u,%u\n",
            m,p,off,tau,cue_case,max_cross,cross,max_yaw,yaw,k,rec_mm,rec_ticks,blocked,fail);
    }
    return 0;
}
