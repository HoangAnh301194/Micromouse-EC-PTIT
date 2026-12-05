#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "diagonal_bench.h"
static DB_Output step(DB_State *s,unsigned method,uint32_t scan,uint16_t *adc,float d){
    return DB_Step(s,method,scan,adc,d,200,0);
}

static void diag_test_front_and_speed(void)
{
    for(unsigned side=0;side<2;side++){
        DB_State s; DB_Reset(&s);
        DB_Recovery rec; DB_RecoveryReset(&rec);
        DB_Output cue;
        uint16_t adc[6]={0};
        uint16_t *front=&adc[4+side];
        unsigned mask=1U<<side;

        *front=59;
        DB_DiagTestStep(&s,&rec,&cue,2,2,1,adc,100,400,4,0,0);
        DB_DiagTestStep(&s,&rec,&cue,2,2,2,adc,100,400,4,0,0);
        assert(cue.front_mask==0);
        *front=60;
        DB_DiagTestStep(&s,&rec,&cue,2,2,3,adc,100,400,4,0,0);
        DB_DiagTestStep(&s,&rec,&cue,2,2,3,adc,100,400,4,0,0);
        assert(cue.front_mask==0);
        DB_DiagTestStep(&s,&rec,&cue,2,2,4,adc,100,400,4,0,0);
        assert(cue.front_mask==mask && cue.front_pps==0);

        *front=90;
        DB_RecoveryOutput a=DB_DiagTestStep(&s,&rec,&cue,2,2,5,adc,100,400,4,0,0);
        assert(fabsf(cue.front_pps-(side? -105.0f:105.0f))<.01f);
        assert(a.mode==DB_AVOIDANCE && a.speed_scale==.65f);
        *front=49;
        DB_DiagTestStep(&s,&rec,&cue,2,2,6,adc,100,400,4,0,0);
        DB_DiagTestStep(&s,&rec,&cue,2,2,7,adc,100,400,4,0,0);
        assert(cue.front_mask==mask);
        *front=48;
        DB_DiagTestStep(&s,&rec,&cue,2,2,8,adc,100,400,4,0,0);
        assert(cue.front_mask==mask);
        a=DB_DiagTestStep(&s,&rec,&cue,2,2,9,adc,100,400,4,0,0);
        assert(cue.front_mask==0 && a.mode==DB_AVOIDANCE && a.speed_scale==.65f);
        for(unsigned i=1;i<DB_RECOVERY_CLEAR_MS;i++){
            a=DB_DiagTestStep(&s,&rec,&cue,2,2,9,adc,100,400,4,0,0);
        }
        assert(a.mode==DB_RECOVERY && a.speed_scale==1.0f && a.blocked);
        assert(a.correction_deg==2.0f);

        *front=90;
        DB_DiagTestStep(&s,&rec,&cue,2,2,10,adc,100,400,4,0,0);
        a=DB_DiagTestStep(&s,&rec,&cue,2,2,11,adc,100,400,4,0,0);
        assert(a.mode==DB_AVOIDANCE && a.speed_scale==.65f);

        DB_Reset(&s);
        step(&s,2,1,adc,0);
        cue=step(&s,2,2,adc,0);
        assert(cue.front_mask==0 && cue.front_pps==0);
    }
}

int main(void){
    uint8_t ramp=0;
    assert(DB_DiagRampSpeed(0,100,1,&ramp)==2 && ramp==0);
    assert(DB_DiagRampSpeed(100,50,.65f,&ramp)==98 && ramp==1);
    assert(DB_DiagRampSpeed(50,100,1,&ramp)==50.5f && ramp==1);
    assert(DB_DiagRampSpeed(99.75f,100,1,&ramp)==100 && ramp==0);
    diag_test_front_and_speed();
    DB_State s;DB_Output o;
    uint16_t a[6]={1500,0,0,0,0,0};
    for(unsigned method=0;method<4;method++){
        DB_Reset(&s);step(&s,method,1,a,0);
        o=step(&s,method,1,a,.2f);assert(o.diag_mask==0);
        o=step(&s,method,2,a,1);assert(o.diag_mask==1);
        assert(method?o.steer_pps>0:o.steer_pps==0);
        for(unsigned i=3;i<200;i++)o=step(&s,method,i,a,i*.2f);
        assert(o.steer_pps<=550.001f);
        assert(method?o.speed_scale<1:o.speed_scale==1);
        o=DB_Step(&s,method,200,a,40,89,0);
        assert(method?(o.steer_pps>0 && o.priority && o.speed_scale<1 && o.entry_blocked):(o.steer_pps==0 && o.speed_scale==1 && !o.entry_blocked));
    }
    DB_Reset(&s);a[0]=0;a[1]=1500;
    step(&s,1,1,a,0);o=step(&s,1,2,a,1);assert(o.steer_pps<0);
    DB_Reset(&s);a[0]=a[1]=1500;
    step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.steer_pps==0&&o.conflict&&o.speed_scale<1);
    DB_Reset(&s);a[0]=a[1]=0;a[2]=1700;
    step(&s,1,1,a,0);o=step(&s,1,2,a,1);assert(o.steer_pps==0);
    DB_Reset(&s);step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.steer_pps>0&&o.side_mask==1);
    DB_Reset(&s);a[2]=0;a[3]=1700;
    step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.steer_pps<0);
    DB_Reset(&s);a[0]=1500;
    step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.diag_pps>0&&o.side_pps<0&&o.steer_pps==0&&o.conflict);
    DB_Reset(&s);a[3]=0;a[0]=0;a[4]=1000;
    step(&s,1,1,a,0);o=step(&s,1,2,a,1);assert(o.steer_pps==0);
    DB_Reset(&s);step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.steer_pps>0&&o.front_pps==650);
    for(unsigned i=3;i<100;i++)o=step(&s,2,i,a,i*.2f);
    assert(o.steer_pps==650 && o.speed_scale<1);
    for(unsigned i=100;i<160;i++)o=DB_Step(&s,2,i,a,i*.2f,200,9);
    assert(o.steer_pps==0 && o.speed_scale<1);
    DB_Reset(&s);a[4]=0;a[5]=1000;
    step(&s,2,1,a,0);o=step(&s,2,2,a,1);assert(o.steer_pps<0);
    DB_Reset(&s);a[5]=0;a[2]=600;
    step(&s,3,1,a,0);step(&s,3,2,a,1);
    a[2]=1000;step(&s,3,3,a,10);
    a[2]=20;step(&s,3,4,a,20);
    o=step(&s,3,5,a,21);assert(o.event_mask==1&&o.edge_s[0]==20&&o.peak[0]==1000&&o.peak_s[0]==10);
    o=step(&s,3,5,a,21);assert(o.event_mask==0);
    /* Late right-front cue must remain active across the old 90 mm cutoff. */
    DB_Reset(&s);for(unsigned k=0;k<6;k++)a[k]=0;a[5]=1120;
    o=DB_Step(&s,2,1,a,980,39,0);assert(!o.priority);
    o=DB_Step(&s,2,2,a,981,38,0);
    assert(o.priority && o.entry_blocked && o.steer_pps<0 && o.speed_scale<1);
    assert(DB_CombineSteer(&o,302,1000)<0);
    for(unsigned i=3;i<100;i++)o=DB_Step(&s,2,i,a,990,28,0);
    assert(o.steer_pps==-650 && DB_CombineSteer(&o,900,1000)==-325);
    o=DB_Step(&s,2,100,a,1018,0,0);assert(o.entry_blocked);
    /* Strong cue suppresses countersteering even at yaw departure limit. */
    for(unsigned i=101;i<180;i++)o=DB_Step(&s,2,i,a,1018,0,-9);
    assert(o.steer_pps==0 && o.entry_blocked && DB_CombineSteer(&o,400,1000)==0);
    /* No stale opposite steering after switching sides. */
    a[5]=0;a[4]=1200;
    for(unsigned i=180;i<250;i++)o=DB_Step(&s,2,i,a,1018,0,0);
    assert(o.steer_pps>0 && DB_CombineSteer(&o,-900,1000)>0);
    a[4]=0;
    for(unsigned i=250;i<330;i++)o=DB_Step(&s,2,i,a,1018,0,0);
    assert(!o.priority && !o.entry_blocked && o.speed_scale==1 && o.steer_pps==0);
    assert(DB_CombineSteer(&o,-200,1000)==-200);
    assert(DB_PostCorrection(0,1,4,0,0,0)==0);
    assert(DB_PostCorrection(1,0,4,0,0,0)==0);
    assert(DB_PostCorrection(1,1,9,0,0,0)==0);
    assert(DB_PostCorrection(1,1,4,0,6,0)==0);
    assert(DB_PostCorrection(1,1,4,0,0,6)==0);
    assert(DB_PostCorrection(1,1,4,5,0,0)==1);
    assert(DB_PostCorrection(1,1,-4,0,0,0)==-2);
    assert(DB_PostCorrection(1,1,NAN,0,0,0)==0);
    /* Recovery must not accelerate or enter an ARC while a cue persists,
       and must wait for a measured pose settle before releasing. */
    DB_Recovery rec; DB_RecoveryReset(&rec);
    DB_Output cue={0};cue.speed_scale=0.65f;cue.priority=1;cue.diag_mask=1;cue.cue_pps=500;cue.steer_pps=500;
    DB_RecoveryOutput ro=DB_RecoveryStep(&rec,&cue,2,2,100,400,4,2,-20);
    assert(ro.mode==DB_AVOIDANCE && ro.blocked && ro.speed_scale<=.65f);
    cue.priority=0;cue.cue_pps=70;cue.steer_pps=70;
    ro=DB_RecoveryStep(&rec,&cue,2,2,110,390,6,3,0);
    assert(cue.priority && DB_CombineSteer(&cue,-500,1000)>0);
    cue=(DB_Output){0};cue.speed_scale=1;
    for(unsigned i=0;i<49;i++){
        ro=DB_RecoveryStep(&rec,&cue,2,2,120,380,7,4,0);
        assert(cue.hold_dir==1 && DB_CombineSteer(&cue,-441,1000)==0);
        assert(DB_CombineSteer(&cue,100,1000)==100);
    }
    assert(ro.mode==DB_AVOIDANCE && ro.speed_scale<=.65f);
    ro=DB_RecoveryStep(&rec,&cue,2,2,121,379,7,0,0);
    assert(ro.mode==DB_RECOVERY && ro.correction_deg==3.5f && ro.blocked);
    assert(cue.hold_dir==0 && DB_CombineSteer(&cue,-441,1000)==-441);
    /* 06:35:20 crossed the center before Tracking resumed at +1.52 deg.
       Retain Recovery in that pose, then brake lateral drift in either direction. */
    for(unsigned i=0;i<100;i++)ro=DB_RecoveryStep(&rec,&cue,2,2,130,370,0.58f,1.52f,0);
    assert(ro.mode==DB_RECOVERY && ro.blocked && ro.speed_scale<=.65f);
    assert(ro.correction_deg>1.0f);
    ro=DB_RecoveryStep(&rec,&cue,2,2,130,370,0,-1.5f,0);
    assert(ro.mode==DB_RECOVERY && ro.correction_deg<-.9f);
    for(unsigned i=0;i<100;i++)ro=DB_RecoveryStep(&rec,&cue,2,2,130,370,2.7f,.7f,0);
    assert(ro.mode==DB_RECOVERY && ro.blocked);
    for(unsigned i=0;i<99;i++)ro=DB_RecoveryStep(&rec,&cue,2,2,130,370,1,.5f,0);
    assert(ro.mode==DB_RECOVERY);
    ro=DB_RecoveryStep(&rec,&cue,2,2,131,369,1,.5f,0);
    assert(ro.mode==DB_TRACKING && ro.speed_scale==1 && !ro.blocked && ro.correction_deg==.15f);
    DB_RecoveryReset(&rec);cue.priority=1;cue.cue_pps=-300;cue.diag_mask=2;
    ro=DB_RecoveryStep(&rec,&cue,2,2,100,400,-4,-2,0);
    cue=(DB_Output){0};cue.speed_scale=1;
    ro=DB_RecoveryStep(&rec,&cue,2,2,401,99,-9,-4,0);assert(ro.timeout);
    DB_RecoveryReset(&rec);
    ro=DB_RecoveryStep(&rec,&cue,2,3,0,509,-10,0,0);
    assert(ro.mode==DB_RECOVERY && ro.speed_scale<=.65f && ro.correction_deg==-5);
    DB_RecoveryReset(&rec);
    cue=(DB_Output){.speed_scale=.65f,.diag_mask=1,.priority=1,.cue_pps=500,.steer_pps=500};
    ro=DB_RecoveryStep(&rec,&cue,2,2,300,400,0,0,0);
    assert(ro.mode==DB_AVOIDANCE && cue.hold_dir==1);
    cue=(DB_Output){.speed_scale=1.0f,.front_mask=2};
    ro=DB_RecoveryStep(&rec,&cue,2,2,303,397,0,0,0);
    assert(ro.mode==DB_AVOIDANCE && cue.hold_dir==-1 && DB_CombineSteer(&cue,400,1000)==0);
    cue=(DB_Output){.speed_scale=1.0f};
    ro=DB_RecoveryStep(&rec,&cue,2,2,306,394,0,0,0);
    assert(cue.hold_dir==-1 && DB_CombineSteer(&cue,400,1000)==0);
    cue=(DB_Output){.speed_scale=.65f,.conflict=1};
    ro=DB_RecoveryStep(&rec,&cue,2,2,310,390,0,0,0);
    assert(ro.mode==DB_AVOIDANCE && cue.hold_dir==0);
    /* Both walls may produce a valid cue from the line center. Keep useful
       initial avoidance and taper only commands which increase departure. */
    assert(DB_CorridorSteerScale(0,0,300)==1);
    assert(DB_CorridorSteerScale(0,0,-300)==1);
    assert(DB_CorridorSteerScale(4.5f,0,300)==.5f);
    assert(DB_CorridorSteerScale(-4.5f,0,-300)==.5f);
    assert(DB_CorridorSteerScale(3.24f,3.44f,331)==0);
    assert(DB_CorridorSteerScale(-3.24f,-3.44f,-331)==0);
    assert(DB_CorridorSteerScale(-10,-4,300)==1);
    assert(DB_CorridorSteerScale(10,4,-300)==1);
    puts("DIAGONAL_BENCH_PASS: modes, signs, fresh scan hysteresis, cap, edge, correction gates");
    return 0;
}
