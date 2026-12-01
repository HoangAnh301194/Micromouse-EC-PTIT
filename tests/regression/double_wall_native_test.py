"""Host-only qualification of the pure Double Wall controller."""
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
SOURCE = r'''
#include "double_wall_core.h"
#include <assert.h>
#include <math.h>
int main(void) {
 DW_Core s={0}; DW_Config c=DW_Default;
 assert(DW_ConfigValid(&c));
 assert(DW_Step(&s,&c,1800,1400,1800,1400,DW_DT));
 assert(s.error==0 && s.left==600 && s.right==600 && s.d==0);
 assert(DW_Step(&s,&c,2200,1100,1800,1400,DW_DT));
 assert(s.error>0 && s.left>s.right);
 assert(DW_Step(&s,&c,1000,2500,1800,1400,DW_DT));
 assert(s.error<0 && s.right>s.left);
 assert(DW_Step(&s,&c,0,4095,1800,1400,DW_DT));
 assert(isfinite(s.output) && fabsf(s.output)<=200);
 c.ki=100; c.kp=1000;
 DW_Reset(&s);
 for(int i=0;i<1000;i++)assert(DW_Step(&s,&c,4095,0,1800,1400,DW_DT));
 assert(s.integral==0 && s.output==200);
 c.speed_pps=1500; c.cap=400;
 assert(DW_Step(&s,&c,4095,0,1800,1400,DW_DT));
 assert(s.left<=1800 && s.right>0 && (s.left+s.right)/2==1500);
 c.speed_pps=0; assert(!DW_Step(&s,&c,1800,1400,1800,1400,DW_DT));
 assert(s.left==0 && s.right==0);
 c=DW_Default; c.kd=2; DW_Reset(&s);
 assert(DW_Step(&s,&c,2200,1100,1800,1400,DW_DT) && s.d==0);
 assert(DW_Step(&s,&c,1800,1400,1800,1400,DW_DT) && s.d<0);
 assert(!DW_Step(&s,&c,1800,1400,0,1400,DW_DT));
 assert(!DW_Step(&s,&c,1800,1400,1800,1400,NAN));
 c=DW_Default;c.kd=80;DW_Reset(&s);
 assert(DW_StepWalls(&s,&c,2200,0,1800,1400,DW_DT,1));
 assert(s.error>0 && s.left>s.right && s.d==0);
 assert(DW_StepWalls(&s,&c,0,2500,1800,1400,DW_DT,2));
 assert(s.error<0 && s.right>s.left && s.d==0 && s.integral==0);
 assert(DW_StepWalls(&s,&c,1800,1400,1800,1400,DW_DT,3));
 assert(s.error==0 && s.d==0 && s.left==600);
 assert(!DW_StepWalls(&s,&c,0,0,1800,1400,DW_DT,0));
 DW_LossRamp(&s,425,-100,10);assert(s.base==212.5f && s.left==162.5f && s.right==262.5f);
 DW_LossRamp(&s,425,-100,DW_LOSS_TICKS);assert(s.left==0 && s.right==0);
 c.speed_pps=356;assert(!DW_ConfigValid(&c));
 c.speed_pps=1501;assert(!DW_ConfigValid(&c));
 assert(DW_FeedforwardPWM(425,70,0.093f)==110);
 assert(DW_FeedforwardPWM(425,65,0.088f)==102);
 assert(DW_FeedforwardPWM(0,70,0.093f)==0);
 assert(DW_FeedforwardPWM(6000,70,0.093f)==628);
 assert(DW_FeedforwardPWM(10000,70,0.093f)==800);
 assert(DW_FeedforwardPWM(-10,70,0.093f)==0);
 return 0;
}
'''
class DoubleWallTest(unittest.TestCase):
    def test_core(self):
        with tempfile.TemporaryDirectory() as d:
            p = pathlib.Path(d)
            (p / "test.c").write_text(SOURCE)
            exe = p / "test"
            subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror",
                "-I",str(ROOT/"include"),str(ROOT/"src/double_wall_core.c"),
                str(p/"test.c"),"-lm","-o",str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

if __name__ == "__main__":
    unittest.main()
