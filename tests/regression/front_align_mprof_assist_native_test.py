"""Native test for FA-specific breakaway and axis reversal reset."""
import os
import subprocess
import tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
HARNESS=r"""
#include <assert.h>
#include "front_align_core.h"
int main(void) {
    assert(FA_ApproachDistP(2200.0f, 0.05f)>109.9f && FA_ApproachDistP(2200.0f, 0.05f)<110.1f);
    assert(FA_ApproachDistP(2200.0f,-0.53f)<-1165.9f && FA_ApproachDistP(2200.0f,-0.53f)>-1166.1f);
    assert(FA_ApproachDistP(2200.0f, 0.53f)>2000.0f);
    assert(FA_ApproachDistP(2200.0f, 0.30f)>923.0f && FA_ApproachDistP(2200.0f, 0.30f)<925.0f);
    assert(FA_Default.kp_dist==2200.0f && FA_Default.ki_dist==110.0f &&
           FA_Default.kd_dist==15.0f && FA_Default.kp_yaw==1100.0f &&
           FA_Default.kd_yaw==11.0f && FA_Default.max_pps==1600U &&
           FA_Default.max_pwm==650U && FA_Default.hold==1U);
    int8_t d=0;
    assert(!FA_ResetAxisIntegral(160,0,&d) && d==1);
    assert(!FA_ResetAxisIntegral(-20,0,&d) && d==1);
    assert(FA_ResetAxisIntegral(-160,0,&d) && d==-1);
    assert(!FA_ResetAxisIntegral(0,120,&d));
    assert(FA_ResetAxisIntegral(0,0,&d) && d==0);
    assert(FA_BreakawayAssist(-192,0,30,7.4f,650)==-128);
    assert(FA_BreakawayAssist(192,0,-20,7.4f,650)==128);
    assert(FA_BreakawayAssist(192,95,25,7.4f,650)==25);
    assert(FA_BreakawayAssist(0,0,0,7.4f,650)==0);
    assert(FA_BreakawayAssist(30,0,15,7.4f,650)==15);
    assert(FA_BreakawayAssist(192,0,250,7.4f,650)==250);
    assert(FA_BreakawayAssist(192,0,0,6.0f,650)==150);
    assert(FA_BreakawayAssist(192,0,0,7.4f,100)==100);
    assert(FA_BreakawayAssist(192,0,0,7.4f,0)==0);
    assert(FA_BreakawayAssist(192,60,0,7.4f,650)==64);
    return 0;
}
"""
def main():
    with tempfile.TemporaryDirectory() as d:
        p=Path(d)/"fa.c";p.write_text(HARNESS,encoding="utf-8")
        e=Path(d)/("fa.exe" if os.name=="nt" else "fa")
        subprocess.run([os.environ.get("CC","gcc"),"-std=c99","-Wall","-Wextra","-Werror","-DUSE_MPROF_CONTROLLER=1","-I",str(ROOT/"include"),str(ROOT/"src/front_align_core.c"),str(ROOT/"src/encoder_onebox_core.c"),str(p),"-lm","-o",str(e)],check=True)
        subprocess.run([str(e)],check=True)
    print("FA MProf assist native PASS")
if __name__=="__main__":main()
