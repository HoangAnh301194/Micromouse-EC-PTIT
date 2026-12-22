#!/usr/bin/env python3
"""Native C regression test for opt-in VM compensation module (include/vm_comp.h, src/vm_comp.c)."""
from __future__ import annotations

import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

HARNESS = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "vm_comp.h"

static int near(float a, float b, float tol) {
    return fabsf(a - b) <= tol;
}

int main(void) {
    VMCompState st;
    VMComp_Init(&st, 0.05f, 7.40f);
    assert(!VMComp_IsFresh(&st, 0));
    assert(near(VMComp_GetEffectiveV(&st, 0), 7.40f, 1e-4f));

    /* First valid sample seeds EMA directly */
    assert(VMComp_UpdateMv(&st, 7500, 10) == 1);
    assert(VMComp_IsFresh(&st, 10));
    assert(near(VMComp_GetEffectiveV(&st, 10), 7.50f, 1e-4f));

    /* Invalid / NaN / out-of-range rejected without corrupting filter */
    assert(VMComp_Update(&st, 0.0f, 11) == 0);
    assert(st.fault_latched == 1);
    assert(VMComp_Update(&st, NAN, 12) == 0);
    assert(VMComp_Update(&st, INFINITY, 13) == 0);
    assert(VMComp_Update(&st, 12.0f, 14) == 0);
    assert(near(VMComp_GetEffectiveV(&st, 15), 7.50f, 1e-4f));

    /* EMA step response with alpha = 0.05 */
    assert(VMComp_Update(&st, 6.50f, 16) == 1);
    assert(st.fault_latched == 0);
    assert(near(st.vm_filtered_v, 7.45f, 1e-4f));

    /* Stale sample falls back to nominal */
    assert(!VMComp_IsFresh(&st, 100));
    assert(near(VMComp_GetEffectiveV(&st, 100), 7.40f, 1e-4f));

    /* Voltage-to-PWM compensation across sag */
    assert(VMComp_VoltageToPwm(4.0f, 8.0f) == 500);
    assert(VMComp_VoltageToPwm(4.0f, 7.4f) == 541);
    assert(VMComp_VoltageToPwm(4.0f, 6.6f) == 606);
    assert(VMComp_VoltageToPwm(5.0f, 6.72f) == 744);
    assert(VMComp_VoltageToPwm(-5.0f, 6.72f) == -744);
    /* Saturation & invalid guards */
    assert(VMComp_VoltageToPwm(10.0f, 7.0f) == 1000);
    assert(VMComp_VoltageToPwm(-10.0f, 7.0f) == -1000);
    assert(VMComp_VoltageToPwm(4.0f, 0.0f) == 0);
    assert(VMComp_VoltageToPwm(4.0f, -7.0f) == 0);
    assert(VMComp_VoltageToPwm(NAN, 7.4f) == 0);
    assert(VMComp_VoltageToPwm(4.0f, INFINITY) == 0);

    /* ScalePermille preserves nominal tuning */
    assert(VMComp_ScalePermille(500.0f, 7.4f, 7.4f) == 500);
    assert(VMComp_ScalePermille(670.0f, 6.72f, 7.468f) == 745);
    assert(VMComp_ScalePermille(900.0f, 6.0f, 8.0f) == 1000);
    assert(VMComp_ScalePermille(-900.0f, 6.0f, 8.0f) == -1000);
    assert(VMComp_ScalePermille(500.0f, 0.0f, 7.4f) == 0);

    /* Type6 anti-windup feedback headroom */
    assert(near(VMComp_AvailableFeedbackV(7.4f, 5.0f, 6.2f), 1.2f, 1e-4f));
    assert(near(VMComp_AvailableFeedbackV(7.4f, -6.5f, 2.0f), 0.9f, 1e-4f));
    assert(near(VMComp_AvailableFeedbackV(7.4f, 8.0f, 1.0f), 0.0f, 1e-4f));
    assert(near(VMComp_AvailableFeedbackV(2.0f, 1.0f, 1.0f), 2.3f, 1e-4f));
    assert(near(VMComp_AvailableFeedbackV(NAN, 1.0f, 1.0f), 0.0f, 1e-4f));

    printf("PASS vm_comp_native_test\n");
    return 0;
}
"""


def main() -> int:
    gcc = shutil.which("gcc")
    if not gcc:
        print("ERROR: gcc not found in PATH")
        return 2
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_vm_comp.c"
        exe = Path(tmp) / "test_vm_comp.exe"
        src.write_text(HARNESS, encoding="utf-8")
        cmd = [gcc, "-std=c11", "-Wall", "-Wextra", "-Werror", f"-I{ROOT / 'include'}",
               str(src), str(ROOT / "src" / "vm_comp.c"), "-lm", "-o", str(exe)]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            print(res.stdout, res.stderr)
            return res.returncode
        run = subprocess.run([str(exe)], capture_output=True, text=True)
        print(run.stdout, end="")
        if run.returncode != 0:
            print(run.stderr)
        return run.returncode


if __name__ == "__main__":
    raise SystemExit(main())
