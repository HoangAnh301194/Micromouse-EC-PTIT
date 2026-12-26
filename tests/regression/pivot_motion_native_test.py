"""Shared MProf pivot profile parity and settle/overshoot regression."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CC = os.environ.get("CC", "gcc")
HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "pivot_motion_core.h"

static void close_to(float a, float b) { assert(fabsf(a-b)<0.01f); }

int main(void) {
    uint32_t north=0U, south=0U;
    PivotMotionOutput p = PivotMotion_Step(90.0f, 0.0f, 0U, &north);
    close_to(p.left_pps,-320.0f);
    close_to(p.right_pps,320.0f);
    p = PivotMotion_Step(90.0f, 0.0f, 1000U, &north);
    close_to(p.signed_pps,2500.0f);
    assert(!p.in_band && !p.done);
    PivotMotionOutput r = PivotMotion_Step(-90.0f, 0.0f, 1000U, &south);
    close_to(p.left_pps,r.right_pps);
    close_to(p.right_pps,r.left_pps);
    p = PivotMotion_Step(4.0f, 0.0f, 400U, &north);
    close_to(p.signed_pps,300.0f);
    p = PivotMotion_Step(2.0f, 300.0f, 400U, &north);
    assert(p.signed_pps < 0.0f); /* brake while still spinning */
    p = PivotMotion_Step(2.0f, 1000.0f, 400U, &north);
    close_to(p.signed_pps,-1200.0f);
    p = PivotMotion_Step(-2.0f, 0.0f, 400U, &north);
    assert(p.signed_pps < 0.0f); /* reverse after overshoot */
    for (int i=1;i<=5;i++) {
        p = PivotMotion_Step(1.6f,19.9f,400U+i,&north);
        assert(p.in_band && !p.done && north==(uint32_t)i);
        close_to(p.left_pps,0.0f); close_to(p.right_pps,0.0f);
    }
    p = PivotMotion_Step(1.0f,20.0f,406U,&north);
    assert(p.in_band && !p.done && north==0U);
    for (int i=1;i<=6;i++) {
        p = PivotMotion_Step(1.0f,0.0f,406U+i,&north);
        assert(p.in_band && p.done==(i==6));
    }
    p = PivotMotion_Step(1.61f,0.0f,420U,&north);
    assert(!p.in_band && !p.done && north==0U);
    assert(south==0U);
    puts("pivot_motion_native_test PASS");
    return 0;
}
'''

with tempfile.TemporaryDirectory() as td:
    path = Path(td)
    harness = path / "test.c"
    harness.write_text(HARNESS)
    exe = path / "test"
    subprocess.run([CC, "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"), str(harness), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
