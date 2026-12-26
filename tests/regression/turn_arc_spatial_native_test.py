"""Screen bounded SS180 spatial rate vs known longitudinal deficit; SS90 tail gates."""
import os, subprocess,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
HARNESS=r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "turn_arc_core.h"
static float sim(float scale,int spatial,int dir){
    TurnArc_Config c;TurnArc_State s;TurnArc_IdealPose p={0};
    TurnArc_GetPathPreset(TURN_ARC_SS180,dir,&c);TurnArc_Start(&s,&c,0);
    float v=c.speed_mm_s*scale;
    for(int i=0;i<4000;i++){
        int ok=spatial?TurnArc_StepSpatial(&s,&c,p.s_mm,p.yaw_deg,p.gz_dps,v,0.001f):TurnArc_Step(&s,&c,p.s_mm,p.yaw_deg,p.gz_dps,0.001f);
        assert(ok); if(s.done||s.timed_out)break;
        v=s.v_ref_mm_s*scale;
        float ds=v*.001f,w=s.w_cmd_dps,da=w*.001f,h=(p.yaw_deg+da*.5f)*.01745329252f;
        p.forward_mm+=ds*cosf(h);p.left_mm+=ds*sinf(h);p.s_mm+=ds;p.yaw_deg+=da;p.gz_dps=w;
    }
    assert(s.done && s.exit_reason==TURN_ARC_EXIT_YAW_GZ);
    if(spatial){assert(fabsf(p.left_mm-dir*180.f)<1.f);assert(fabsf(p.forward_mm)<3.f);}
    printf("ratio=%.3f spatial=%d dir=%d width=%.2f s=%.2f\n",scale,spatial,dir,dir*p.left_mm,p.s_mm);
    return dir*p.left_mm;
}
static void tail(int dir){
    TurnArc_Config c;TurnArc_State s;
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90F,dir,800.f,0,1,&c));
    TurnArc_Start(&s,&c,0);
    s.phase=TURN_ARC_PHASE_CRUISE;s.w_target_dps=dir*350.f;
    // At 20 deg remaining, 6000 deg/s2 measured braking needs ~20.71deg.
    assert(TurnArc_Step(&s,&c,80.f,dir*70.f,dir*350.f,.001f));
    assert(s.phase==TURN_ARC_PHASE_DECEL);
    TurnArc_Start(&s,&c,0);s.phase=TURN_ARC_PHASE_EXIT;s.exit_start_mm=80.f;
    s.w_cmd_dps=dir*8.f;
    // 151717-like high rate near exit; do not abruptly command >90dps.
    assert(TurnArc_Step(&s,&c,82.f,dir*87.7f,dir*-183.4f,.001f));
    assert(fabsf(s.w_cmd_dps)<=16.01f && !s.done);
    assert(TurnArc_Step(&s,&c,104.5f,dir*87.7f,dir*94.2f,.001f));
    assert(s.done && s.exit_reason==TURN_ARC_EXIT_DISTANCE);
}
int main(void){
    sim(1.f,1,1);sim(1.f,1,-1);
    assert(sim(.934f,0,1)<170.f);sim(.934f,1,1);sim(.934f,1,-1);
    assert(sim(.90f,0,1)<165.f);sim(.90f,1,1);sim(.90f,1,-1);
    tail(1);tail(-1);
    puts("ARC_SPATIAL_RATE_AND_TAIL_PASS");return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    p=Path(d);(p/'test.c').write_text(HARNESS);exe=p/('test.exe' if os.name=='nt' else 'test')
    subprocess.run([os.environ.get('CC','gcc'),'-std=c99','-O2','-Wall','-Wextra','-Werror','-DUSE_MPROF_CONTROLLER','-I'+str(ROOT/'include'),str(p/'test.c'),*[str(ROOT/'src'/n) for n in ['turn_arc_core.c','drive_base_core.c','encoder_onebox_core.c']],'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
