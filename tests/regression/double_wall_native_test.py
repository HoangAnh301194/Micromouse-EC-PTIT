"""Host-only qualification of the pure Double Wall controller."""
import pathlib
import subprocess
import tempfile
import os
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
SOURCE = r'''
#include "double_wall_core.h"
#include <assert.h>
#include <math.h>
int main(void) {
 DW_Core s={0}; DW_Config c=DW_Default;
 assert(DW_ConfigValid(&c));
 DW_ProfileBank bank;
 DW_ProfileDefaults(&bank);
 assert(DW_ProfileBankValid(&bank));
 assert(sizeof bank==124U);
 DW_Config pc; uint8_t rounds,fa,gyro;
 for(unsigned i=0;i<DW_PROFILE_COUNT;i++){
   assert(DW_ProfileDecode(bank.field[i],&pc,&rounds,&fa,&gyro));
   assert(pc.speed_pps==(i==0?1130U:i==1?2517U:5100U));
   assert(rounds==3U && fa==1U && gyro==1U);
 }
 bank.field[1][0]=123456U;
 assert(DW_ProfileDecode(bank.field[1],&pc,&rounds,&fa,&gyro));
 assert(fabsf(pc.kp-1234.56f)<0.01f && bank.field[0][0]==85000U && bank.field[2][0]==60000U);
 bank.field[1][4]=66536U;assert(!DW_ProfileBankValid(&bank)); /* reject cast/wrap */
 DW_ProfileDefaults(&bank);bank.field[2][6]=0U;assert(!DW_ProfileBankValid(&bank));
 DW_ProfileDefaults(&bank);bank.version=2U;assert(!DW_ProfileBankValid(&bank));
 assert(DW_Step(&s,&c,1800,1400,1800,1400,DW_DT));
 assert(s.error==0 && s.left==c.speed_pps && s.right==c.speed_pps && s.d==0);
 assert(DW_Step(&s,&c,2200,1100,1800,1400,DW_DT));
 assert(s.error>0 && s.left>s.right);
 assert(DW_Step(&s,&c,1000,2500,1800,1400,DW_DT));
 assert(s.error<0 && s.right>s.left);
 assert(DW_Step(&s,&c,0,4095,1800,1400,DW_DT));
 assert(isfinite(s.output) && fabsf(s.output)<=2000.0f);
 c.speed_pps=600; c.cap=200; c.ki=100; c.kp=1000;
 DW_Reset(&s);
 for(int i=0;i<1000;i++)assert(DW_Step(&s,&c,4095,0,1800,1400,DW_DT));
 assert(s.integral==0 && s.output==200);
 c.speed_pps=1500; c.cap=400;
 assert(DW_Step(&s,&c,4095,0,1800,1400,DW_DT));
 assert(s.left<=1900 && s.right>0 && (s.left+s.right)/2==1500);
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
 assert(s.error==0 && s.d==0 && s.left==c.speed_pps);
 assert(!DW_StepWalls(&s,&c,0,0,1800,1400,DW_DT,0));
 /* Gyro heading fallback when mask == 0 resets IR state cleanly on wall re-entry. */
 assert(DW_StepHeading(&s,&c,0.0f,4.0f,10.0f,45.0f));
 assert(s.wall_mask==0 && s.output>0 && s.left>s.right);
 assert(DW_StepWalls(&s,&c,1800,1400,1800,1400,DW_DT,3));
 assert(s.wall_mask==3 && s.d==0 && s.integral==0);
 DW_LossRamp(&s,425,-100,25);assert(s.base==212.5f && s.left==162.5f && s.right==262.5f);
 DW_LossRamp(&s,425,-100,DW_LOSS_TICKS);assert(s.left==0 && s.right==0);
 c.speed_pps=356;assert(!DW_ConfigValid(&c));
 c.speed_pps=8001;assert(!DW_ConfigValid(&c));
 assert(DW_FeedforwardPWM(425,70,0.093f)==110);
 assert(DW_FeedforwardPWM(425,65,0.088f)==102);
 assert(DW_FeedforwardPWM(0,70,0.093f)==0);
 assert(DW_FeedforwardPWM(6000,70,0.093f)==628);
 assert(DW_FeedforwardPWM(12000,70,0.093f)==1000);
 assert(DW_FeedforwardPWM(-10,70,0.093f)==0);
 return 0;
}
'''
class DoubleWallTest(unittest.TestCase):
    def test_core(self):
        with tempfile.TemporaryDirectory() as d:
            p = pathlib.Path(d)
            (p / "test.c").write_text(SOURCE)
            exe = p / ("test.exe" if os.name=="nt" else "test")
            subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror",
                "-I",str(ROOT/"include"),
                str(ROOT/"src/double_wall_core.c"),
                str(ROOT/"src/drive_base_core.c"),
                str(ROOT/"src/encoder_onebox_core.c"),
                str(p/"test.c"),"-lm","-o",str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

if __name__ == "__main__":
    unittest.main()
