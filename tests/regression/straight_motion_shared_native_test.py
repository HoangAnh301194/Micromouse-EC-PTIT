"""Native qualification for the shared MProf straight primitive."""
from pathlib import Path
import subprocess
import tempfile
import os

ROOT=Path(__file__).resolve().parents[2]
HARNESS=r"""
#include "straight_motion_core.h"
#include "path_motion_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void near(float a,float b,float tol){assert(fabsf(a-b)<=tol);}
static void run_profile(uint8_t profile){
    DW_ProfileBank bank;
    DW_ProfileDefaults(&bank);
    DW_Config c;
    assert(DW_ProfileDecode(bank.field[profile],&c,0,0,0));
    StraightMotion_State test,maze;
    DW_Core a={0},b={0};
    StraightMotion_Reset(&test,0);StraightMotion_Reset(&maze,0);
    uint8_t tl=0,tr=0,ml=0,mr=0;
    uint16_t tdl=0,tdr=0,mdl=0,mdr=0;
    float prev=0.0f,al,ar,bl,br;
    for(unsigned tick=1;tick<=650U;tick++){
        uint16_t l=tick<200U?700U:tick<430U?20U:600U;
        uint16_t r=tick<300U?650U:tick<530U?20U:680U;
        uint8_t maskt=StraightMotion_WallMask(&tl,&tr,&tdl,&tdr,l,r,450,250,450,250);
        uint8_t maskm=StraightMotion_WallMask(&ml,&mr,&mdl,&mdr,l,r,450,250,450,250);
        assert(maskt==maskm);
        if(tick==5U) assert(maskt==3U);
        if(tick==205U) assert(maskt==2U);
        if(tick==305U) assert(maskt==0U);
        if(tick==435U) assert(maskt==1U);
        if(tick==535U) assert(maskt==3U);
        assert(StraightMotion_Steer(&test,&a,&c,profile,maskt,0,0,l,r,650,650,0,2,-3));
        assert(StraightMotion_Steer(&maze,&b,&c,profile,maskm,0,0,l,r,650,650,0,2,-3));
        near(test.steer_pps,maze.steer_pps,0.0001f);
        assert(test.signature==maze.signature);
        assert(fabsf(a.output)<=StraightMotion_ProfileCap(&c,profile)+0.001f);
        if(maskt==0U)assert(a.wall_mask==0U && !(test.signature&4U));
        int rem=tick<350U?1300-(int)tick:800;
        StraightMotion_References(&test,profile,tick,rem,a.base,test.steer_pps,0,&al,&ar);
        StraightMotion_References(&maze,profile,tick,rem,b.base,maze.steer_pps,0,&bl,&br);
        near(al,bl,0.0001f);near(ar,br,0.0001f);
        assert(test.previous_pps<=prev+StraightMotion_AccelPps2(profile)*0.001f+0.001f);
        assert(fabsf(al)<=DW_WHEEL_MAX && fabsf(ar)<=DW_WHEEL_MAX);
        prev=test.previous_pps;
    }
    /* Remaining distance controls stopping, independent of original leg length.
       After near-end braking, extending target is still rise-limited. */
    StraightMotion_Reset(&maze,(float)c.speed_pps);
    StraightMotion_References(&maze,profile,2000,5,(float)c.speed_pps,0,0,&bl,&br);
    float end=profile==0?380.0f:480.0f;
    float limit=sqrtf(end*end+2.0f*StraightMotion_DecelPps2(profile)*5.0f);
    near(bl,limit,0.01f);
    prev=maze.previous_pps;
    StraightMotion_References(&maze,profile,2001,900,(float)c.speed_pps,0,0,&bl,&br);
    assert(maze.previous_pps<=prev+StraightMotion_AccelPps2(profile)*0.001f+0.001f);
    near(bl,br,0.001f);
}
static void check_search_ramp(void){
    StraightMotion_State s;StraightMotion_Reset(&s,0);
    float l,r;
    unsigned reach=0;
    assert(STRAIGHT_SEARCH_RAMP_MS==200U && STRAIGHT_ACCEL_PPS2==6000.0f && STRAIGHT_DECEL_PPS2==6000.0f);
    for(unsigned t=1;t<=STRAIGHT_SEARCH_RAMP_MS;t++){
        float prev=s.previous_pps;
        StraightMotion_References(&s,0,t,10000,1130,0,0,&l,&r);
        assert(s.previous_pps<=prev+6.001f);
        if(!reach && s.previous_pps>=1129.99f)reach=t;
    }
    assert(reach==200U);
    printf("SEARCH reaches 1130 PPS at %u ms; symmetric limit 6000 PPS/s\n",reach);
}
static void check_speed_ramp(void){
    StraightMotion_State s;
    float l,r;
    assert(StraightMotion_RampMs(2,0)==400U && StraightMotion_RampMs(2,1)==400U);
    assert(StraightMotion_AccelPps2(2)==9000.0f && StraightMotion_DecelPps2(2)==9000.0f);
    assert(StraightMotion_RampMs(1,0)==420U && StraightMotion_AccelPps2(1)==6000.0f);
    for(unsigned plan=0;plan<=1;plan++){
        StraightMotion_Reset(&s,0);
        unsigned reach=0;
        for(unsigned t=1;t<=600;t++){
            float prev=s.previous_pps;
            StraightMotion_References(&s,2,t,10000,5100,0,plan,&l,&r);
            assert(s.previous_pps<=prev+9.001f);
            near(l,r,0.001f);
            if(!reach && s.previous_pps>=5099.99f)reach=t;
        }
        assert(reach==567U);
        near(l,5100,0.01f);
    }
    StraightMotion_Reset(&s,5100);
    for(unsigned t=0;t<560;t++){
        float expected=fmaxf(480.0f,5100.0f-9.0f*t);
        float rem=(expected*expected-480.0f*480.0f)/(2.0f*9000.0f);
        int32_t counts=(int32_t)ceilf(rem);
        StraightMotion_References(&s,2,1000+t,counts,5100,0,0,&l,&r);
        near(l,fminf(5100.0f,sqrtf(480.0f*480.0f+2.0f*9000.0f*counts)),0.1f);
    }
    near(l,480,0.01f);
    puts("SPEED reaches 5100 PPS smoothly; symmetric envelope 9000 PPS/s^2");
}
static void check_path_terminal_stop(void){
    float ref_speed=560.0f,pos=0.0f;
    const float total_mm=300.0f;
    uint8_t resume=0U;
    for(unsigned t=0;t<2500U && pos<total_mm;t++){
        float rem=total_mm-pos;
        PathMotion_Refs refs=PathMotion_StraightStep(rem,2.0f,0.0f,0.0f,0.0f,0.0f,
            560.0f,0.0f,0U,0U,PATH_MPROF_HEADING_KP,PATH_MPROF_GYRO_KD,
            PATH_MPROF_STEER_CAP_PPS,0,0,&resume,&ref_speed);
        assert(isfinite(refs.left_pps) && isfinite(refs.right_pps));
        /* Simulate realistic 25 ms motor lag above ref_speed */
        float actual=ref_speed+fminf(40.0f,0.18f*ref_speed);
        pos+=fmaxf(5.0f,actual)*0.001f;
    }
    assert(ref_speed<20.0f);
    puts("PASS PathMotion_StraightStep terminal stop brings ref_speed near zero before end");
}
int main(void){
    check_search_ramp();
    check_speed_ramp();
    check_path_terminal_stop();
    DW_ProfileBank bank;DW_ProfileDefaults(&bank);DW_Config c;
    assert(DW_ProfileDecode(bank.field[0],&c,0,0,0));near(StraightMotion_ProfileCap(&c,0),250,0.001f);
    assert(DW_ProfileDecode(bank.field[1],&c,0,0,0));c.speed_pps=1760;
    near(StraightMotion_ProfileCap(&c,1),340.0f,0.02f);
    for(uint8_t p=0;p<3;p++)run_profile(p);
    assert(StraightMotion_FrontGate(400,1200,1500,1176,1418,1,0)==STRAIGHT_FRONT_FAULT);
    assert(StraightMotion_FrontGate(200,1200,1500,1176,1418,1,0)==STRAIGHT_FRONT_END);
    assert(StraightMotion_FrontGate(200,1200,1500,1176,1418,0,0)==STRAIGHT_FRONT_FAULT);
    assert(StraightMotion_FrontGate(200,3950,80,1176,1418,1,1)==STRAIGHT_FRONT_FAULT);
    LC_Config lc_cfg;LC_GetDefaultConfig(&lc_cfg);
    LC_State lc;LC_Reset(&lc);LC_Input in={0};in.s_left=650;in.s_right=650;in.x_enc_mm=90;in.yaw_valid=1;
    LC_StepResult out;float previous=0;uint32_t last_scan=0;
    assert(StraightMotion_LCStep(&lc,&lc_cfg,&in,1,&last_scan,&out,&previous));
    uint8_t n=lc.left.med_count;
    assert(!StraightMotion_LCStep(&lc,&lc_cfg,&in,1,&last_scan,&out,&previous));
    assert(lc.left.med_count==n);
    lc.cumulative_corr_mm=10.0f;in.s_left=5000;
    assert(StraightMotion_LCStep(&lc,&lc_cfg,&in,2,&last_scan,&out,&previous));
    assert(lc.cumulative_corr_mm==10.0f && out.rejected_reason==LC_REJECT_INVALID_INPUT);
    puts("PASS three-profile straight parity, wall switching, gyro, physical ramp, front guard, LC fresh scan");
    return 0;
}
"""

def main():
    with tempfile.TemporaryDirectory() as td:
        p=Path(td)
        (p/"test.c").write_text(HARNESS)
        exe=p/("test.exe" if os.name=="nt" else "test")
        sources=["straight_motion_core","double_wall_core","drive_base_core","encoder_onebox_core","longitudinal_cal_core","diagonal_bench"]
        subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror","-I",str(ROOT/"include"),
                        *[str(ROOT/"src"/f"{s}.c") for s in sources],str(p/"test.c"),"-lm","-o",str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
    for file in ("maze_run.c","double_wall.c"):
        source=(ROOT/"src"/file).read_text()
        for function in ("StraightMotion_WallMask","StraightMotion_Steer","StraightMotion_References","StraightMotion_LCStep","StraightMotion_FrontGate","DriveBase_StepStraightPPS"):
            assert function in source,(file,function)
    print("PASS both actual wrapper call sites use shared functions")

if __name__=="__main__":
    main()
