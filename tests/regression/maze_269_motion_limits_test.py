"""Regression for enc-269 physical motion limits and persisted speed migration."""
import pathlib
import subprocess
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from classic_spp_protocol import (MazeState, maze_speeds_valid,
    MAZE_SLOW_DEFAULT_PPS, MAZE_FAST_DEFAULT_PPS)

SRC = r"""
#include "maze_motion_limits.h"
#include <assert.h>
#include <math.h>
int main(void) {
    uint16_t slow, fast;
    assert(MazeMotion_SpeedsValid(MAZE_RUN_SLOW_DEFAULT_PPS, MAZE_RUN_FAST_DEFAULT_PPS));
    assert(!MazeMotion_SpeedsValid(5000, 7000));
    assert(!MazeMotion_SpeedsValid(499, 1763));
    assert(!MazeMotion_SpeedsValid(1133, 2268));
    assert(fabsf(MAZE_RUN_SLOW_DEFAULT_PPS*MOTION_MM_PER_COUNT-450.0f)<1.0f);
    assert(fabsf(MAZE_RUN_FAST_DEFAULT_PPS*MOTION_MM_PER_COUNT-700.0f)<1.0f);
    int32_t arc=MAZE_COUNTS_MM(MAZE_ARC_BRAKE_AT_MM);
    assert(arc>0 && arc<ONEBOX_TARGET_L && fabsf(arc*MOTION_MM_PER_COUNT-93.1f)<0.25f);
    assert(MAZE_COUNTS_MM(MAZE_LOOKAHEAD_MM)<ONEBOX_TARGET_L);
    assert(MAZE_COUNTS_MM(MAZE_CENTER_TOL_MM)<ONEBOX_TARGET_L/2);
    assert(MAZE_COUNTS_MM(MAZE_FRONT_CENTER_TOL_MM)<ONEBOX_TARGET_L/2);
    assert(MAZE_COUNTS_MM(MAZE_ALIGN_RANGE_MM)<ONEBOX_TARGET_L/2);
    assert(ONEBOX_KS_PM+ONEBOX_KV_PM_PER_PPS*MAZE_MOTION_WHEEL_MAX_PPS<900.0f);
    MazeMotion_DecodeSpeeds(2,5000,7000,&slow,&fast);
    assert(slow==MAZE_RUN_SLOW_DEFAULT_PPS && fast==MAZE_RUN_FAST_DEFAULT_PPS);
    MazeMotion_DecodeSpeeds(2,1200,2000,&slow,&fast); /* even overlapping old values */
    assert(slow==MAZE_RUN_SLOW_DEFAULT_PPS && fast==MAZE_RUN_FAST_DEFAULT_PPS);
    MazeMotion_DecodeSpeeds(3,900,2267,&slow,&fast);
    assert(slow==900 && fast==2267);
    MazeMotion_DecodeSpeeds(3,6000,8000,&slow,&fast);
    assert(slow==MAZE_RUN_SLOW_DEFAULT_PPS && fast==MAZE_RUN_FAST_DEFAULT_PPS);
    return 0;
}
"""

class MotionLimits(unittest.TestCase):
    def test_native(self):
        with tempfile.TemporaryDirectory() as d:
            p=pathlib.Path(d)
            (p/"test.c").write_text(SRC)
            subprocess.run(["gcc","-std=c99","-Wall","-Wextra","-Werror",
                "-I",str(ROOT/"include"),str(p/"test.c"),"-lm","-o",str(p/"test")],check=True)
            subprocess.run([str(p/"test")],check=True)

    def test_host_firmware_agreement(self):
        h=(ROOT/"include/maze_motion_limits.h").read_text()
        for key, val in (("SLOW_DEFAULT",MAZE_SLOW_DEFAULT_PPS),
                         ("FAST_DEFAULT",MAZE_FAST_DEFAULT_PPS)):
            self.assertRegex(h, rf"#define MAZE_RUN_{key}_PPS {val}U")
        self.assertTrue(maze_speeds_valid(1133,1763))
        self.assertTrue(maze_speeds_valid(500,2267))
        self.assertFalse(maze_speeds_valid(5000,7000))
        self.assertFalse(maze_speeds_valid(499,1763))
        self.assertFalse(maze_speeds_valid(1133,2268))
        cfg="MAZE,VALUES,size=5,gx1=4,gy1=4,gx2=4,gy2=4,end_mode=0,exp_pps=1133,fast_pps=1763,busy=0"
        m=MazeState()
        self.assertTrue(m.apply(cfg))
        self.assertEqual(m.config["fast_pps"],1763)
        # Historical log replay intentionally remains readable.
        self.assertTrue(m.apply(cfg.replace("1133","5000").replace("1763","7000")))

if __name__=="__main__":
    unittest.main()
