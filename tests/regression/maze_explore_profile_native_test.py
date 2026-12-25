"""Fixed physical brake envelope, verified continuation and late-decision ramp."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
ROOT=Path(__file__).resolve().parents[2]
CC=os.environ.get("CC","gcc")
HARNESS=r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "straight_motion_core.h"
int main(void){
    const float base=1130.0f,end=380.0f,a=STRAIGHT_ACCEL_PPS2,dt=0.001f;
    const int cell=453,look=302;
    assert(STRAIGHT_ACCEL_PPS2==STRAIGHT_DECEL_PPS2);
    float prev=base;
    /* Simulate five cells after startup. Verified continuation by 120 mm
       preserves full speed even as the cumulative stopping target changes. */
    for(int c=0;c<4;c++){
        for(int x=0;x<cell;x++){
            int rem=cell-x+(x>=look?cell:0);
            prev=DriveProfile_ExplorePps(base,end,rem,prev,a,a,dt);
            assert(fabsf(prev-base)<0.01f);
        }
    }
    /* Unconfirmed next edge: brake to the real stopping target, never invent
       an extra cell. At the center the same terminal speed is enforced. */
    float last=base;
    for(int rem=cell;rem>=0;rem--){
        float q=DriveProfile_ExplorePps(base,end,rem,last,a,a,dt);
        assert(q<=last+0.01f);
        assert(q*q<=end*end+2*a*rem+0.5f);
        last=q;
    }
    assert(fabsf(last-end)<0.01f);
    /* A delayed decision releases braking but cannot jump back to cruise. */
    float slowed=DriveProfile_ExplorePps(base,end,30,base,a,a,dt);
    assert(slowed<base);
    float extended=DriveProfile_ExplorePps(base,end,483,slowed,a,a,dt);
    assert(extended<=slowed+a*dt+0.01f && extended>slowed);
    assert(DriveProfile_ExplorePps(base,end,100,NAN,a,a,dt)==0.0f);
    puts("Maze explore profile PASS: five-cell continuity, stopping envelope, late-decision slew");
    return 0;
}
"""
def main():
    if not shutil.which(CC):raise SystemExit("GCC unavailable")
    with tempfile.TemporaryDirectory() as d:
        p=Path(d)/"profile.c";p.write_text(HARNESS,encoding="utf-8")
        exe=Path(d)/("profile.exe" if os.name=="nt" else "profile")
        subprocess.run([CC,"-std=c99","-Wall","-Wextra","-Werror","-I",str(ROOT/"include"),
            str(ROOT/"src/drive_base_core.c"),str(ROOT/"src/encoder_onebox_core.c"),str(p),"-lm","-o",str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
if __name__=="__main__":main()
