#!/usr/bin/env python3
"""Native C regression test for opt-in Inverse Dynamics Controller."""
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
#include <stdlib.h>
#include "inverse_dynamics_ctrl.h"

static int near(float a, float b, float tol) {
    return fabsf(a - b) <= tol;
}

int main(void) {
    VMCompState vm;
    InvDynState st;
    InvDynRef ref = {0};
    InvDynOutput out;

    VMComp_Init(&vm, 0.05f, 7.40f);
    VMComp_Update(&vm, 7.40f, 0);
    InvDyn_Init(&st, NULL);

    /* Presets change only the next run's longitudinal acceleration term. */
    assert(InvDyn_GetMassG() == 120);
    assert(st.params.kA_long_v_s2_rad == 0.01204f);
    assert(InvDyn_SetMassG(130));
    assert(!InvDyn_SetMassG(125) && InvDyn_GetMassG() == 130);
    InvDynState heavy;
    InvDyn_Init(&heavy, NULL);
    assert(near(heavy.params.kA_long_v_s2_rad, 0.012919625f, 1e-8f));
    assert(heavy.params.kA_yaw_v_s2_rad == st.params.kA_yaw_v_s2_rad);
    ref.a_ref_m_s2 = 2.0f;
    InvDyn_Step(&st, &ref, 0, 0, &vm, 1, 0.001f, &out);
    float light_ff = out.u_ff_long_v;
    InvDyn_Step(&heavy, &ref, 0, 0, &vm, 1, 0.001f, &out);
    assert(near(out.u_ff_long_v - light_ff, 0.1034853f, 1e-5f));
    assert(InvDyn_SetMassG(120));
    InvDyn_Init(&st, NULL);
    assert(st.params.kA_long_v_s2_rad == 0.01204f);
    ref.a_ref_m_s2 = 0.0f;

    /* 1. Zero command -> zero output, no chatter */
    InvDyn_Step(&st, &ref, 0.0f, 0.0f, &vm, 1, 0.001f, &out);
    assert(out.fault == 0 && out.saturated == 0);
    assert(out.pwm_l == 0 && out.pwm_r == 0);
    assert(near(out.u_ff_long_v, 0.0f, 1e-5f));
    assert(near(out.u_ff_yaw_v, 0.0f, 1e-5f));

    /* 2. Pure forward steady-state (0.5 m/s) -> symmetric positive voltage */
    ref.v_ref_m_s = 0.5f;
    ref.a_ref_m_s2 = 0.0f;
    ref.omega_ref_rad_s = 0.0f;
    ref.alpha_ref_rad_s2 = 0.0f;
    InvDyn_Step(&st, &ref, 0.5f, 0.0f, &vm, 2, 0.001f, &out);
    assert(out.fault == 0 && out.u_l_v > 1.0f);
    assert(near(out.u_l_v, out.u_r_v, 1e-5f));
    assert(out.pwm_l == out.pwm_r);

    /* 3. Battery sag compensation: same forward ref at lower VM -> same Volt, higher PWM */
    int16_t pwm_hi = out.pwm_r;
    float u_hi = out.u_r_v;
    VMCompState vm_low;
    VMComp_Init(&vm_low, 1.0f, 7.40f);
    VMComp_Update(&vm_low, 6.72f, 2);
    InvDyn_Reset(&st);
    InvDyn_Step(&st, &ref, 0.5f, 0.0f, &vm_low, 2, 0.001f, &out);
    assert(near(out.u_r_v, u_hi, 1e-4f));
    assert(out.pwm_r > pwm_hi);

    /* 4. Sign convention: pure CCW spin (+omega) -> R positive, L negative */
    InvDyn_Reset(&st);
    ref.v_ref_m_s = 0.0f;
    ref.omega_ref_rad_s = 8.0f;
    InvDyn_Step(&st, &ref, 0.0f, 8.0f, &vm, 3, 0.001f, &out);
    assert(out.u_r_v > 0.5f && out.u_l_v < -0.5f);
    assert(near(out.u_r_v, -out.u_l_v, 1e-5f));
    assert(out.pwm_r > 0 && out.pwm_l < 0);

    /* 5. Pure CW spin (-omega) -> L positive, R negative */
    ref.omega_ref_rad_s = -8.0f;
    InvDyn_Step(&st, &ref, 0.0f, -8.0f, &vm, 4, 0.001f, &out);
    assert(out.u_l_v > 0.5f && out.u_r_v < -0.5f);

    /* 6. Yaw-priority saturation & anti-windup headroom when FF exceeds VM */
    InvDyn_Reset(&st);
    ref.v_ref_m_s = 3.0f;     /* Huge forward demand */
    ref.a_ref_m_s2 = 10.0f;
    ref.omega_ref_rad_s = 12.0f;
    ref.alpha_ref_rad_s2 = 40.0f;
    for (int i = 0; i < 50; ++i) {
        InvDyn_Step(&st, &ref, 0.5f, 2.0f, &vm, 5, 0.001f, &out);
    }
    assert(out.saturated == 1);
    assert(near(out.fb_headroom_v, 0.0f, 1e-4f));
    assert(fabsf(st.int_v_v) <= 1e-3f);
    assert(fabsf(st.int_w_v) <= 1e-3f);
    assert(abs(out.pwm_l) <= 1000 && abs(out.pwm_r) <= 1000);
    assert(out.u_r_v > out.u_l_v); /* Yaw direction preserved */

    /* 7. NaN / bad dt guard -> fault=1, zero PWM */
    ref.v_ref_m_s = NAN;
    InvDyn_Step(&st, &ref, 0.0f, 0.0f, &vm, 6, 0.001f, &out);
    assert(out.fault == 1 && out.pwm_l == 0 && out.pwm_r == 0);

    /* 8. P0: Stored high-speed drag integral unwinds rapidly during braking / overspeed */
    InvDyn_Init(&st, NULL);
    st.int_v_v = 0.80f;
    ref.v_ref_m_s = 0.40f;
    ref.a_ref_m_s2 = -2.0f;
    ref.omega_ref_rad_s = 0.0f;
    ref.alpha_ref_rad_s2 = 0.0f;
    for (int i = 0; i < 60; ++i) {
        InvDyn_Step(&st, &ref, 0.47f, 0.0f, &vm, 10 + i, 0.001f, &out);
    }
    assert(st.int_v_v < 0.06f);
    assert(out.u_fb_long_v < -0.10f);

    printf("PASS inverse_dynamics_native_test\n");
    return 0;
}
"""


def main() -> int:
    gcc = shutil.which("gcc")
    if not gcc:
        print("ERROR: gcc not found in PATH")
        return 2
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_invdyn.c"
        exe = Path(tmp) / "test_invdyn.exe"
        src.write_text(HARNESS, encoding="utf-8")
        cmd = [
            gcc, "-std=c11", "-Wall", "-Wextra", "-Werror",
            f"-I{ROOT / 'include'}",
            str(src),
            str(ROOT / "src" / "inverse_dynamics_ctrl.c"),
            str(ROOT / "src" / "vm_comp.c"),
            "-lm", "-o", str(exe),
        ]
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
