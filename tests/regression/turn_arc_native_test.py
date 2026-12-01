"""Host C-native regression tests for 5-phase Turn Arc presets and controller."""
from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CC = os.environ.get("CC", "gcc")

HARNESS = r"""
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "turn_arc_core.h"

static void run_closed_loop(uint8_t kind, int8_t dir, float initial_yaw)
{
    TurnArc_Config c;
    TurnArc_State s;
    float yaw = initial_yaw;
    float dist_mm = 0.0f;
    float w_meas = 0.0f;
    uint8_t seen[6] = {0};

    TurnArc_GetPreset(kind, dir, &c);
    assert(TurnArc_ConfigValid(&c));
    assert(c.kind == kind && c.dir == dir);

    TurnArc_Start(&s, &c, initial_yaw);
    assert(s.initialized == 1U);

    for (unsigned step = 0U; step < 3000U; step++) {
        seen[s.phase] = 1U;
        assert(TurnArc_Step(&s, &c, dist_mm, yaw, w_meas, TURN_ARC_DT_S));
        assert(fabsf(s.left_ref_pps) <= TURN_ARC_WHEEL_MAX_PPS + 1e-3f);
        assert(fabsf(s.right_ref_pps) <= TURN_ARC_WHEEL_MAX_PPS + 1e-3f);
        if (s.done) break;

        /* 1st-order gyro/yaw + wheel distance plant at 1 kHz. */
        float w_ref_from_wheels = ((s.right_ref_pps - s.left_ref_pps) / TURN_ARC_COUNTS_PER_MM) /
                                  TURN_ARC_WHEEL_BASE_MM * (180.0f / 3.14159265f);
        w_meas += 0.35f * (w_ref_from_wheels - w_meas);
        yaw += w_meas * TURN_ARC_DT_S;
        if (yaw > 180.0f) yaw -= 360.0f;
        if (yaw < -180.0f) yaw += 360.0f;
        dist_mm += 0.5f * ((s.left_ref_pps + s.right_ref_pps) / TURN_ARC_COUNTS_PER_MM) * TURN_ARC_DT_S;
    }

    assert(s.done == 1U && s.timed_out == 0U);
    assert(fabsf(s.rel_yaw_deg - s.target_angle_deg) < 2.0f);
    assert(seen[TURN_ARC_PHASE_ENTRY] == 1U);
    assert(seen[TURN_ARC_PHASE_ACCEL] == 1U);
    assert(seen[TURN_ARC_PHASE_EXIT] == 1U);
}

int main(void)
{
    TurnArc_Config c;
    TurnArc_State s;

    /* 1. Bounds validation. */
    TurnArc_GetPreset(TURN_ARC_SS90E, 1, &c);
    assert(TurnArc_ConfigValid(&c));
    c.kind = TURN_ARC_KIND_COUNT;
    assert(!TurnArc_ConfigValid(&c));
    TurnArc_GetPreset(TURN_ARC_SS90E, 1, &c);
    c.speed_mm_s = 79.0f;
    assert(!TurnArc_ConfigValid(&c));
    TurnArc_GetPreset(TURN_ARC_SS90E, 1, &c);
    c.max_pwm = 150U;
    assert(!TurnArc_ConfigValid(&c));
    TurnArc_GetPreset(TURN_ARC_SS90E, 1, &c);
    c.dir = 0;
    assert(!TurnArc_ConfigValid(&c));

    /* 2. All 8 presets converge cleanly in both Left (+1) and Right (-1), including +/-180 wrap. */
    for (uint8_t k = 0U; k < TURN_ARC_KIND_COUNT; k++) {
        run_closed_loop(k, 1, 170.0f);
        run_closed_loop(k, -1, -170.0f);
    }

    /* 3. Timeout and invalid dt fault safety. */
    TurnArc_GetPreset(TURN_ARC_SS90E, 1, &c);
    TurnArc_Start(&s, &c, 0.0f);
    for (unsigned step = 0U; step < 3000U; step++) {
        assert(TurnArc_Step(&s, &c, 0.0f, 0.0f, 0.0f, TURN_ARC_DT_S));
        if (s.timed_out) break;
    }
    assert(s.timed_out == 1U && s.done == 0U && s.left_ref_pps == 0.0f && s.right_ref_pps == 0.0f);
    assert(!TurnArc_Step(&s, &c, 0.0f, NAN, 0.0f, TURN_ARC_DT_S));

    puts("Turn arc native tests: PASS");
    return 0;
}
"""


def main() -> None:
    if not shutil.which(CC):
        raise SystemExit(f"Compiler {CC!r} not available (install GCC or set CC)")
    with tempfile.TemporaryDirectory(prefix="turn-arc-") as tmp:
        src = Path(tmp) / "test_turn_arc.c"
        exe = Path(tmp) / ("test_turn_arc.exe" if os.name == "nt" else "test_turn_arc")
        src.write_text(HARNESS, encoding="utf-8")
        subprocess.run(
            [CC, "-std=c99", "-Wall", "-Wextra", "-Werror",
             "-I", str(ROOT / "include"),
             str(ROOT / "src" / "turn_arc_core.c"),
             str(ROOT / "src" / "drive_base_core.c"),
             str(ROOT / "src" / "encoder_onebox_core.c"),
             str(src), "-lm", "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
