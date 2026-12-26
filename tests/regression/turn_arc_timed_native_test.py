"""Test time-profile geometry and both directions for every turn kind."""
from pathlib import Path
import os, subprocess, tempfile
ROOT=Path(__file__).resolve().parents[2]
C=r"""
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "turn_arc_timed_core.h"
#include "turn_arc_approach.h"
int main(void){
    uint8_t proof=0;
    assert(!TAA_OpenGateStep(&proof,1,5,6,80,120));
    for(unsigned i=0;i<20;i++)assert(!TAA_OpenGateStep(&proof,0,5,6,80,120));
    assert(proof==1);
    assert(!TAA_OpenGateStep(&proof,1,5,6,80,120));
    assert(TAA_OpenGateStep(&proof,1,5,6,80,120));
    assert(!TAA_OpenGateStep(&proof,1,491,491,80,120) && proof==0);
    assert(!TAA_OpenGateStep(&proof,1,5,491,80,120));
    assert(!TAA_OpenGateStep(&proof,1,5,6,80,120));
    assert(!TAA_OpenGateStep(&proof,1,5,6,80,120));
    assert(TAA_OpenGateStep(&proof,1,5,6,80,120));
    proof=0;
    assert(!TAA_OpenGateStep(&proof,1,100,100,45,120));
    assert(!TAA_OpenGateStep(&proof,1,100,100,45,120));
    assert(TAA_OpenGateStep(&proof,1,100,100,45,120));
    assert(!TAA_OpenGateStep(&proof,1,125,100,45,120) && proof==0);
    puts("PASS entry gate: fresh samples only, resets when wall present");

    for(unsigned k=0;k<TURN_ARC_KIND_COUNT;k++){
        TurnArc_IdealPose a,b;
        for(int d=-1;d<=1;d+=2){
            TurnArc_Config c;
            TurnArc_GetTimedPreset(k,d,&c);
            TurnArc_Timed t;
            assert(TurnArc_TimedStart(&t,&c));
            assert(t.peak_dps<=c.max_w_dps+0.01f);
            assert(t.peak_dps*3.14159265f/(0.6f*t.duration_s)<=c.alpha_dps2+0.1f);
            TurnArc_IdealPose *p=d<0?&a:&b;
            assert(TurnArc_TimedModel(&c,p));
            assert(fabsf(p->yaw_deg-TurnArc_TargetAngleDeg(k,d))<=1.5f);
            if(k<=TURN_ARC_SS90F){
                assert(p->forward_mm>65 && p->forward_mm<85);
                assert(fabsf(p->left_mm)>70 && fabsf(p->left_mm)<80);
                assert(fabsf(105.5f+p->forward_mm-180.0f)<1.0f);
            }else if(k==TURN_ARC_SS180){
                assert(fabsf(p->forward_mm)<1.0f && fabsf(fabsf(p->left_mm)-180.0f)<1.0f);
            }else{
                TurnArc_Config baseline;TurnArc_IdealPose old;
                TurnArc_GetPathPreset(k,d,&baseline);
                assert(TurnArc_PathModel(&baseline,&old));
                assert(hypotf(p->forward_mm-old.forward_mm,p->left_mm-old.left_mm)<1.0f);
            }
            printf("%s %d: T=%.3f peak=%.1f fwd=%.1f out=%.1f yaw=%.2f\n",
                   TurnArc_KindName(k),d,t.duration_s,t.peak_dps,p->forward_mm,d*p->left_mm,p->yaw_deg);
        }
        assert(fabsf(a.forward_mm-b.forward_mm)<0.1f && fabsf(a.left_mm+b.left_mm)<0.1f);
    }
    puts("PASS all 16 ideal timed arcs; hardware acceptance still required");
}
"""
with tempfile.TemporaryDirectory() as td:
    p=Path(td);(p/"t.c").write_text(C)
    exe=p/"t.exe"
    subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror","-DUSE_MPROF_CONTROLLER=1","-I",str(ROOT/"include"),str(p/"t.c"),str(ROOT/"src/turn_arc_timed_core.c"),str(ROOT/"src/turn_arc_core.c"),str(ROOT/"src/turn_arc_approach.c"),str(ROOT/"src/longitudinal_cal_core.c"),"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
