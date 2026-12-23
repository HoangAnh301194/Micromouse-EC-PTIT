"""Shared finite MProf alignment guards, settle and cadence."""
import os
import subprocess
import tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
HARNESS=r"""
#include <assert.h>
#include <math.h>
#include "front_align_motion_core.h"
#define STEP(t,l,r,dl,dr,e) FA_MotionStep(&s,&cfg,t,l,r,900,600,30,20,100,80,0.0f,dl,dr,e)
int main(void) {
    FA_Config cfg=FA_Default;
    cfg.hold=0;
    FA_Core s;
    FA_Reset(&s);
    assert(FA_MotionFrontVisible(175,116,900,600,30,20,100,80));
    assert(!FA_MotionFrontVisible(174,116,900,600,30,20,100,80));
    assert(!FA_MotionFrontVisible(175,115,900,600,30,20,100,80));
    assert(FA_MotionFrontVisible(50,40,900,600,900,600,100,80));
    assert(STEP(1,600,400,0,0,0)==FA_MOTION_ACTIVE);
    assert(s.left_ref>0 && s.right_ref>0);
    float ref=s.left_ref;
    assert(STEP(3,900,600,0,0,0)==FA_MOTION_ACTIVE && s.left_ref==ref);
    assert(STEP(4,900,600,0,0,0)==FA_MOTION_ACTIVE && s.settle_ticks==1);
    assert(STEP(5,100,600,0,0,0)==FA_MOTION_WALL_LOST);
    assert(STEP(6,900,600,751,0,0)==FA_MOTION_RANGE);
    assert(STEP(6,900,600,0,-751,0)==FA_MOTION_RANGE);
    assert(STEP(6,900,600,0,0,31)==FA_MOTION_RANGE);
    assert(STEP(6,900,600,0,0,NAN)==FA_MOTION_INVALID);
    assert(STEP(6,4096,600,0,0,0)==FA_MOTION_INVALID);
    assert(STEP(4001,900,600,0,0,0)==FA_MOTION_TIMEOUT);
    FA_Reset(&s);
    for(unsigned i=1;i<28;i++)assert(STEP(i,900,600,0,0,0)==FA_MOTION_ACTIVE);
    assert(STEP(28,900,600,0,0,0)==FA_MOTION_SETTLED);
    assert(s.settle_ticks==FA_SETTLE_TICKS);
    cfg.hold=1;
    assert(STEP(29,900,600,0,0,0)==FA_MOTION_INVALID);
    return 0;
}
"""
def main():
    with tempfile.TemporaryDirectory() as d:
        p=Path(d)/"fa.c";p.write_text(HARNESS,encoding="utf-8")
        e=Path(d)/("fa.exe" if os.name=="nt" else "fa")
        subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror","-DUSE_MPROF_CONTROLLER=1","-I",str(ROOT/"include"),str(ROOT/"src/front_align_motion_core.c"),str(ROOT/"src/front_align_core.c"),str(ROOT/"src/encoder_onebox_core.c"),str(p),"-lm","-o",str(e)],check=True)
        subprocess.run([str(e)],check=True)
    print("FA motion native PASS")
if __name__=="__main__": main()
