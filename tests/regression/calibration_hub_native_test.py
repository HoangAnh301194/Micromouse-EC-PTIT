"""Host regression for calibration menu safety and manual LC fitting."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "mode_menu.h"
#include "mode_test_resources.h"
#include "lc_manual_fit.h"

static LC_ManualData data;
static void generate(void) {
    memset(&data,0,sizeof data);
    for(unsigned k=0;k<3;k++){
        data.count[k]=3;
        for(unsigned r=0;r<3;r++)for(unsigned s=0;s<2;s++){
            unsigned edge= k==LC_MANUAL_ENTER ? 59+r : 66+r;
            for(unsigned i=0;i<LC_MANUAL_BINS;i++){
                unsigned low=20+s*5, wall=650+s*30, post=180+s*10;
                data.adc[k][r][s][i]=(uint16_t)(
                    k==LC_MANUAL_POST ? (i>=49 && i<edge?post:low):
                    k==LC_MANUAL_LOST ? (i<edge?wall:low):
                    (i>=edge?wall:low));
            }
        }
    }
}
int main(void) {
    ModeMenu m; ModeMenu_Init(&m,0,0);
    ModeMenu_Next(&m);
    ModeMenu_Select(&m);
    assert(m.page==MODE_MENU_PAGE_CAL);
    assert(ModeTest_Resources(&m)==0);
    for(unsigned i=0;i<MENU_CAL_BACK;i++){
        assert(ModeMenu_Next(&m)==MODE_MENU_EVENT_CAL_CHANGE);
        assert(m.encoder_focus==i);
        assert(ModeTest_Resources(&m)==0);
        assert(ModeMenu_Select(&m)==MODE_MENU_EVENT_CAL_CHANGE);
        unsigned expected=i==MENU_CAL_FRONT_DISTANCE?(TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER|TEST_RES_MOTOR):i==MENU_CAL_MPU?TEST_RES_MPU:
            i<=MENU_CAL_FA?TEST_RES_IR:
            (i<=MENU_CAL_ENTER || i>=MENU_CAL_DIAG_F_M10)?(TEST_RES_IR|TEST_RES_MPU|TEST_RES_ENCODER):0;
        assert(ModeTest_Resources(&m)==expected);
        assert(!!(ModeTest_Resources(&m)&TEST_RES_MOTOR)==(i==MENU_CAL_FRONT_DISTANCE));
        assert(ModeMenu_Select(&m)==MODE_MENU_EVENT_CAL_START);
    }
    ModeMenu_Next(&m); ModeMenu_Select(&m);
    assert(m.page==MODE_MENU_PAGE_MAIN);
    assert(ModeTest_Resources(&m)==0);
    puts("PASS calibration navigation and isolated front sweep motor resource");
    /* Navigation to each run mode, including A*, must grant all resources
       only after selection. Reset Map and System Test are not run modes. */
    for(unsigned mode=1;mode<=4;mode++){
        ModeMenu_Init(&m,0,0);
        for(unsigned i=0;i<=mode;i++)ModeMenu_Next(&m);
        assert(m.focus==mode);
        assert(ModeTest_Resources(&m)==0);
        ModeMenu_Select(&m);
        assert(m.page==MODE_MENU_PAGE_MAIN && m.selected==mode);
        assert(ModeTest_Resources(&m)==15U);
        ModeMenu_Next(&m);
        assert(ModeTest_Resources(&m)==0);
    }
    ModeMenu_Init(&m,0,0);
    for(unsigned i=0;i<=5;i++)ModeMenu_Next(&m);
    ModeMenu_Select(&m);
    assert(ModeTest_Resources(&m)==0);
    puts("PASS resources for selected maze modes 2, 3, 4, 5; no motor permission for unselected or reset");
    LC_Config cfg;
    generate();
    assert(LC_ManualFit(&data,&cfg));
    assert(LC_ConfigValid(&cfg));
    assert(cfg.left.t_fall<cfg.left.t_post && cfg.left.t_post<cfg.left.t_wall);
    assert(fabsf(cfg.left.x_edge_post_mm-133)<4);
    assert(fabsf(cfg.left.x_edge_wall_mm-133)<4);
    assert(fabsf(cfg.left.x_edge_wall_enter_mm-119)<4);
    printf("PASS LC fit post=%.2f lost=%.2f enter=%.2f\n",cfg.left.x_edge_post_mm,cfg.left.x_edge_wall_mm,cfg.left.x_edge_wall_enter_mm);
    LC_Config original=cfg;
    data.count[0]=2; assert(!LC_ManualFit(&data,&cfg));
    assert(memcmp(&original,&cfg,sizeof cfg)==0);
    generate();data.adc[1][0][0][35]=4095;assert(!LC_ManualFit(&data,&cfg));
    generate();for(unsigned i=0;i<91;i++) data.adc[2][0][0][i]=20;assert(!LC_ManualFit(&data,&cfg));
    generate();for(unsigned i=0;i<91;i++) data.adc[1][2][0][i]=i<78?650:20;assert(!LC_ManualFit(&data,&cfg));
    puts("PASS rejection of missing, saturated, mislabeled and inconsistent sweeps");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    c = Path(tmp) / "test.c"
    exe = Path(tmp) / "test"
    c.write_text(HARNESS, encoding="utf-8")
    subprocess.run(["gcc","-std=c99","-O2","-Wall","-Wextra","-Werror","-I"+str(ROOT/"include"),str(c),
                    *[str(ROOT/"src"/x) for x in ("mode_menu.c","mode_test_resources.c","lc_manual_fit.c","longitudinal_cal_core.c")],"-lm","-o",str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
