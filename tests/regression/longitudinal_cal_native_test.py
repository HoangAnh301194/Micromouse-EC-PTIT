#!/usr/bin/env python3
"""Host C-native regression test for src/longitudinal_cal_core.c (Stage 2)."""
from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[2]

C_HARNESS = r"""
#include "longitudinal_cal_core.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void run_trajectory(const LC_Config *cfg,
                           int is_wall,
                           float start_true_offset_mm,
                           float velocity_mm_s,
                           float *out_final_true_x_mm,
                           LC_EdgeKind *out_edge_kind,
                           uint8_t *out_corrected)
{
    /* Simulates a 1-cell 165 mm target trajectory using d_rem <- d_rem - dx_err. */
    const float dt = 0.002f;
    const float post_edge_true = 128.0f;
    const float wall_shift = 4.0f; /* wall curve crosses t_fall 4 mm later */
    LC_State st;
    LC_Reset(&st);

    float x_enc = 0.0f;
    float d_rem = 165.0f;
    *out_edge_kind = LC_EDGE_NONE;
    *out_corrected = 0U;

    for (int tick = 0; tick < 500 && d_rem > 0.0f; ++tick) {
        float step = velocity_mm_s * dt;
        if (step > d_rem) step = d_rem;
        x_enc += step;
        d_rem -= step;

        float x_true = x_enc + start_true_offset_mm;
        float x_true_delayed = x_true - velocity_mm_s * cfg->t_delay_s;

        uint16_t sig = 20U;
        if (is_wall) {
            if (x_true_delayed < (post_edge_true + wall_shift)) {
                sig = 750U;
            } else {
                sig = 100U;
            }
        } else {
            if (x_true_delayed >= 116.0f && x_true_delayed < post_edge_true) {
                sig = 420U;
            } else {
                sig = 100U;
            }
        }

        LC_Input in = {
            .s_left = sig,
            .s_right = 0U,
            .x_enc_mm = x_enc,
            .velocity_mm_s = velocity_mm_s,
            .yaw_deg = 0.0f,
            .yaw_valid = 1U,
            .lateral_err_l_mm = 0.0f,
            .lateral_err_r_mm = 0.0f
        };
        LC_StepResult res;
        assert(LC_Step(&st, cfg, &in, &res) == 1U);
        if (res.correction_valid) {
            d_rem -= res.dx_err_mm;
            *out_edge_kind = res.edge_kind;
            *out_corrected = 1U;
        }
    }
    *out_final_true_x_mm = x_enc + start_true_offset_mm;
}

int main(void)
{
    /* 1. Tier 1 ambient subtraction and clamp */
    assert(LC_SubtractAmbient(1000U, 250U) == 750U);
    assert(LC_SubtractAmbient(200U, 300U) == 0U);
    assert(LC_SubtractAmbient(5000U, 100U) == 3995U);

    /* 2. Config validation */
    LC_Config cfg;
    LC_GetDefaultConfig(&cfg);
    assert(LC_ConfigValid(&cfg) == 1U);
    cfg.left.t_fall = cfg.left.t_post; /* invalid order */
    assert(LC_ConfigValid(&cfg) == 0U);
    LC_GetDefaultConfig(&cfg);

    /* 3. Tier 1 median3 spike rejection without long EMA tail */
    cfg.use_median3 = 1U;
    cfg.right.enabled = 0U;
    LC_State st;
    LC_Reset(&st);
    LC_Input in = { 300U, 0U, 100.0f, 300.0f, 0.0f, 1U, 0.0f, 0.0f };
    LC_StepResult res;
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    in.s_left = 4000U; /* single-sample spike must be suppressed by median3 */
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    assert(res.left_signal == 300U);
    assert(res.left_state == LC_STATE_IDLE);

    /* 4. Post-only vs Wall+Post convergence across 4 initial conditions */
    LC_GetDefaultConfig(&cfg);
    cfg.right.enabled = 0U;
    cfg.t_delay_s = 0.002f;
    cfg.w_gate_mm = 20.0f;

    float stop_post_0 = 0.0f, stop_post_ahead = 0.0f, stop_post_behind = 0.0f;
    float stop_wall_0 = 0.0f, stop_wall_ahead = 0.0f, stop_wall_behind = 0.0f;
    LC_EdgeKind ek;
    uint8_t corr;

    run_trajectory(&cfg, 0,  0.0f, 500.0f, &stop_post_0,      &ek, &corr);
    assert(corr == 1U && ek == LC_EDGE_POST);
    run_trajectory(&cfg, 0, +6.0f, 500.0f, &stop_post_ahead,  &ek, &corr);
    assert(corr == 1U && ek == LC_EDGE_POST);
    run_trajectory(&cfg, 0, -6.0f, 500.0f, &stop_post_behind, &ek, &corr);
    assert(corr == 1U && ek == LC_EDGE_POST);

    run_trajectory(&cfg, 1,  0.0f, 500.0f, &stop_wall_0,      &ek, &corr);
    assert(corr == 1U && ek == LC_EDGE_WALL);
    run_trajectory(&cfg, 1, +6.0f, 500.0f, &stop_wall_ahead,  &ek, &corr);
    assert(corr == 1U && ek == LC_EDGE_WALL);
    run_trajectory(&cfg, 1, -6.0f, 500.0f, &stop_wall_behind, &ek, &corr);
    assert(corr == 1U && ek == LC_EDGE_WALL);

    assert(fabsf(stop_post_0 - 165.0f) < 1.5f);
    assert(fabsf(stop_post_ahead - 165.0f) < 1.5f);
    assert(fabsf(stop_post_behind - 165.0f) < 1.5f);
    assert(fabsf(stop_wall_0 - 165.0f) < 1.5f);
    assert(fabsf(stop_wall_ahead - 165.0f) < 1.5f);
    assert(fabsf(stop_wall_behind - 165.0f) < 1.5f);

    /* 5. Spatial window gate & Yaw gate rejections */
    LC_Reset(&st);
    in = (LC_Input){ 420U, 0U, 60.0f, 300.0f, 0.0f, 1U, 0.0f, 0.0f };
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    in.s_left = 100U; /* falls at x=60, far outside X_post=128 +/- 20 */
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    assert(res.correction_valid == 0U && res.rejected_reason == LC_REJECT_WINDOW_GATE);

    LC_Reset(&st);
    in = (LC_Input){ 420U, 0U, 128.0f, 300.0f, 12.0f, 1U, 0.0f, 0.0f };
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    in.s_left = 100U; /* yaw=12 deg > yaw_max_deg=8 deg */
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    assert(res.correction_valid == 0U && res.rejected_reason == LC_REJECT_YAW_GATE);

    /* 6. Dual-side activation: weighted average inside tol, priority outside tol, conflict if tied */
    LC_GetDefaultConfig(&cfg);
    cfg.t_delay_s = 0.0f;
    cfg.dual_side_tol_mm = 3.0f;
    cfg.left.x_edge_post_mm = 128.0f;
    cfg.right.x_edge_post_mm = 130.0f; /* diff = 2 mm <= 3 mm */
    LC_Reset(&st);
    in = (LC_Input){ 420U, 420U, 127.0f, 0.0f, 0.0f, 1U, 0.0f, 2.0f };
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    in.s_left = 100U;
    in.s_right = 100U;
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    assert(res.correction_valid == 1U && res.side_used == LC_SIDE_BOTH);
    /* wl=1/(1+0)=1.0, wr=1/(1+2)=0.333 -> weighted x_corr = (1*128 + 0.333*130)/1.333 = 128.5 */
    assert(fabsf(res.x_corrected_mm - 128.5f) < 0.05f);

    /* Outside tol -> pick smaller lateral error */
    cfg.right.x_edge_post_mm = 134.0f; /* diff = 6 mm > 3 mm */
    LC_Reset(&st);
    in = (LC_Input){ 420U, 420U, 127.0f, 0.0f, 0.0f, 1U, 3.0f, 0.2f };
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    in.s_left = 100U;
    in.s_right = 100U;
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    assert(res.correction_valid == 1U && res.side_used == LC_SIDE_RIGHT);

    /* Outside tol with equal lateral errors -> dual conflict rejection */
    LC_Reset(&st);
    in = (LC_Input){ 420U, 420U, 127.0f, 0.0f, 0.0f, 1U, 1.0f, 1.0f };
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    in.s_left = 100U;
    in.s_right = 100U;
    assert(LC_Step(&st, &cfg, &in, &res) == 1U);
    assert(res.correction_valid == 0U && res.rejected_reason == LC_REJECT_DUAL_CONFLICT);

    /* 7. Multi-cell cumulative drift tracking without resetting encoder */
    LC_GetDefaultConfig(&cfg);
    cfg.right.enabled = 0U;
    cfg.t_delay_s = 0.0f;
    LC_Reset(&st);
    /* Cell 0: drifted +3 mm (x_enc = 125 vs X_post = 128) -> dx_err = +3 mm */
    assert(LC_StepRawOnOff(&st, &cfg, 450U, 20U, 0U, 0U, 124.0f, 0.0f, 0.0f, 1U, 0.0f, 0.0f, &res) == 1U);
    assert(LC_StepRawOnOff(&st, &cfg, 100U, 20U, 0U, 0U, 125.0f, 0.0f, 0.0f, 1U, 0.0f, 0.0f, &res) == 1U);
    assert(res.correction_valid == 1U && res.cell_index == 0 && fabsf(res.dx_err_mm - 3.0f) < 0.01f);
    /* Same cell duplicate edge blocked by one_correction_per_cell */
    assert(LC_StepRawOnOff(&st, &cfg, 450U, 20U, 0U, 0U, 129.0f, 0.0f, 0.0f, 1U, 0.0f, 0.0f, &res) == 1U);
    assert(LC_StepRawOnOff(&st, &cfg, 100U, 20U, 0U, 0U, 130.0f, 0.0f, 0.0f, 1U, 0.0f, 0.0f, &res) == 1U);
    assert(res.correction_valid == 0U && res.rejected_reason == LC_REJECT_ALREADY_APPLIED);
    /* Cell 1: true edge at 165 + 128 = 293, encoder at 288 -> est = 288 + 3 = 291 -> dx_err = +2 mm */
    assert(LC_StepRawOnOff(&st, &cfg, 450U, 20U, 0U, 0U, 287.0f, 0.0f, 0.0f, 1U, 0.0f, 0.0f, &res) == 1U);
    assert(LC_StepRawOnOff(&st, &cfg, 100U, 20U, 0U, 0U, 288.0f, 0.0f, 0.0f, 1U, 0.0f, 0.0f, &res) == 1U);
    assert(res.correction_valid == 1U && res.cell_index == 1 && fabsf(res.dx_err_mm - 2.0f) < 0.01f);
    assert(fabsf(st.cumulative_corr_mm - 5.0f) < 0.01f);

    puts("LONGITUDINAL_CAL_NATIVE_PASS");
    return 0;
}
"""


def _find_arm_gcc() -> str | None:
    candidate = (
        Path.home()
        / ".platformio"
        / "packages"
        / "toolchain-gccarmnoneeabi"
        / "bin"
        / ("arm-none-eabi-gcc.exe" if os.name == "nt" else "arm-none-eabi-gcc")
    )
    return str(candidate) if candidate.is_file() else None


class LongitudinalCalNativeTest(unittest.TestCase):
    def test_c99_native_or_arm_compile(self) -> None:
        host_cc = shutil.which(os.environ.get("CC", "gcc"))
        with tempfile.TemporaryDirectory(prefix="lc-native-test-") as td:
            p = Path(td)
            harness_c = p / "test_lc.c"
            harness_c.write_text(C_HARNESS, encoding="utf-8")

            if host_cc:
                exe = p / ("test_lc.exe" if os.name == "nt" else "test_lc")
                comp = subprocess.run(
                    [
                        host_cc,
                        "-std=c99",
                        "-O2",
                        "-Wall",
                        "-Wextra",
                        "-Werror",
                        "-I",
                        str(REPO_ROOT / "include"),
                        str(REPO_ROOT / "src" / "longitudinal_cal_core.c"),
                        str(harness_c),
                        "-lm",
                        "-o",
                        str(exe),
                    ],
                    cwd=REPO_ROOT,
                    capture_output=True,
                    text=True,
                    timeout=30,
                )
                self.assertEqual(comp.returncode, 0, f"{comp.stdout}\n{comp.stderr}")
                run = subprocess.run(
                    [str(exe)],
                    cwd=REPO_ROOT,
                    capture_output=True,
                    text=True,
                    timeout=30,
                )
                self.assertEqual(run.returncode, 0, f"{run.stdout}\n{run.stderr}")
                self.assertIn("LONGITUDINAL_CAL_NATIVE_PASS", run.stdout)
                return

            arm_cc = _find_arm_gcc()
            if not arm_cc:
                self.fail("Neither host gcc nor PlatformIO arm-none-eabi-gcc found")
            for src_file in (
                REPO_ROOT / "src" / "longitudinal_cal_core.c",
                harness_c,
            ):
                comp = subprocess.run(
                    [
                        arm_cc,
                        "-std=c99",
                        "-Wall",
                        "-Wextra",
                        "-Werror",
                        "-I",
                        str(REPO_ROOT / "include"),
                        "-c",
                        str(src_file),
                        "-o",
                        str(p / (src_file.stem + ".o")),
                    ],
                    cwd=REPO_ROOT,
                    capture_output=True,
                    text=True,
                    timeout=30,
                )
                self.assertEqual(comp.returncode, 0, f"{comp.stdout}\n{comp.stderr}")
            self.skipTest(
                "Host gcc is not installed; strict -std=c99 -Wall -Wextra -Werror "
                "object compilation passed via arm-none-eabi-gcc (binary not executed)"
            )


if __name__ == "__main__":
    unittest.main()
