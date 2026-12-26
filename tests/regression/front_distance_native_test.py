from pathlib import Path
import tempfile,subprocess,os
ROOT=Path(__file__).resolve().parents[2]
code=r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "front_distance_core.h"
int main(void){
 FrontDistanceCapture c={0};FrontDistanceLut lut;float err;
 for(unsigned p=0;p<6;p++)for(unsigned i=0;i<13;i++)for(unsigned n=0;n<4;n++){
   uint16_t a=(uint16_t)(1200*43.0f*43.0f/((43+i*10)*(43+i*10))+32);
   FD_Add(&c,p,i*10,a,a+10);
 }
 assert(FD_Fit(&c,&lut,&err));assert(err<0.01f);
 assert(FD_Range(&lut,0,lut.adc[0][6])==103.0f);
 assert(FD_Range(&lut,1,4095)<0);assert(FD_Range(&lut,0,0)<0);
 c.count[5][5]=0;assert(!FD_Fit(&c,&lut,&err));
 c.count[5][5]=4;c.sum[5][0][5]+=400;assert(!FD_Fit(&c,&lut,&err));
 memset(&c,0,sizeof c);
 for(unsigned i=0;i<13;i++)for(unsigned n=0;n<6;n++){
   uint16_t a=(uint16_t)(1200*43.0f*43.0f/((43+i*10)*(43+i*10))+32);
   FD_AddOneWay(&c,i*10,a+n%2,a+10+n%2);
 }
 assert(FD_FitOneWay(&c,&lut,&err));assert(err<1.0f);
 c.count[1][11]=1;assert(!FD_FitOneWay(&c,&lut,&err));
 c.count[1][11]=3;c.sum[1][0][11]+=900;assert(!FD_FitOneWay(&c,&lut,&err));
 puts("FRONT_DISTANCE_LUT_HOLDOUT_PASS / ONE_WAY_BIN_SPLIT_PASS");return 0;
}
'''
with tempfile.TemporaryDirectory() as d:
 p=Path(d);(p/'t.c').write_text(code);exe=p/('t.exe' if os.name=='nt' else 't')
 subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror','-I'+str(ROOT/'include'),str(p/'t.c'),'-lm','-o',str(exe)],check=True)
 subprocess.run([str(exe)],check=True)
