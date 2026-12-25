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


/* Replay the critical pre-exit condition: nominal speed alone would brake
 * at 5.4 deg; actual 280 deg/s needs ~17.1 deg with 30 ms driver lag at 4500 deg/s^2. */
static void measured_brake_regression(int8_t dir)
{
    TurnArc_Config c;
    TurnArc_State s;
    TurnArc_GetPreset(TURN_ARC_SS90E, dir, &c);
    c.speed_mm_s = 335.0f;
    c.max_w_dps = 255.0f;
    c.alpha_dps2 = 6000.0f;
    c.angle_kp = 10.5f;
    c.gyro_rate_kp = 0.90f;
    c.heading_kp = 9.0f;
    c.entry_mm = 3.5f;
    c.exit_mm = 7.0f;
    for (int enabled = 0; enabled <= 1; ++enabled) {
        c.measured_brake = (uint8_t)enabled;
        TurnArc_Start(&s, &c, 0.0f);
        s.phase = TURN_ARC_PHASE_CRUISE;
        s.w_target_dps = dir * 255.0f;
        assert(TurnArc_Step(&s, &c, 100.0f, dir * 73.5f, dir * 280.0f, 0.001f));
        if (enabled) {
            assert(s.phase == TURN_ARC_PHASE_DECEL);
            assert(fabsf(s.w_target_dps) < 255.0f);
            assert(fabsf(s.w_cmd_dps) < fabsf(s.w_target_dps));
            assert(s.v_ref_mm_s < c.speed_mm_s);
            assert(s.v_ref_mm_s >= 0.70f * c.speed_mm_s - 0.1f);
        } else {
            assert(s.phase == TURN_ARC_PHASE_CRUISE);
            assert(fabsf(s.w_target_dps) == 255.0f);
            assert(s.v_ref_mm_s == c.speed_mm_s);
        }
    }
}

/* Simple delayed plant: not fitted to the actual robot. Check smooth entry
 * into braking and completion with symmetric signs, not physical geometry. */
static void delayed_brake_run(uint8_t kind, int8_t dir, unsigned lag)
{
    TurnArc_Config c;
    TurnArc_State s;
    TurnArc_GetPreset(kind, dir, &c);
    c.measured_brake = 1U;
    c.speed_mm_s = 335.0f; c.max_w_dps = 255.0f; c.alpha_dps2 = 6000.0f;
    c.entry_mm = 3.5f; c.exit_mm = 7.0f; c.angle_kp = 10.5f;
    c.gyro_rate_kp = 0.90f; c.heading_kp = 9.0f;
    TurnArc_Start(&s, &c, 0.0f);
    float yaw = 0.0f, dist = 0.0f, w = 0.0f;
    float delay[31] = {0};
    unsigned first_decel = 0;
    for (unsigned i = 0; i < 2000 && !s.done && !s.timed_out; ++i) {
        assert(TurnArc_Step(&s, &c, dist, yaw, w, 0.001f));
        if (s.phase == TURN_ARC_PHASE_DECEL && !first_decel) {
            first_decel = i;
            assert(dir * s.angle_error_deg > 10.0f);
        }
        float target = delay[i % lag];
        delay[i % lag] = s.w_cmd_dps;
        float dw = (target - w) * 0.10f;
        w += fmaxf(-3.0f, fminf(3.0f, dw));
        yaw += w * 0.001f;
        dist += s.v_ref_mm_s * 0.001f;
    }
    printf("Delayed %s dir=%d lag=%u: err=%.2f gz=%.1f reason=%u\n",
           TurnArc_KindName(kind), dir, lag, s.angle_error_deg, w, s.exit_reason);
    assert(first_decel && s.done && !s.timed_out);
    assert(fabsf(s.angle_error_deg) <= 5.0f);
    assert(s.exit_reason == TURN_ARC_EXIT_YAW_GZ);
}


/* Replay both failed tails: angular progress at 87.5 deg, forward reference
 * used to remain 218 mm/s even when gyro stalled. Keep yaw correction while
 * limiting forward motion, and finish only after the exit yaw settles. */
static void terminal_settle_regression(int8_t dir)
{
    TurnArc_Config c;
    TurnArc_State s;
    TurnArc_GetPreset(TURN_ARC_SS90E, dir, &c);
    c.measured_brake=1U;c.speed_mm_s=335.0f;c.max_w_dps=255.0f;
    c.alpha_dps2=6000.0f;c.angle_kp=10.5f;c.gyro_rate_kp=0.90f;
    c.heading_kp=9.0f;c.exit_mm=7.0f;
    TurnArc_Start(&s,&c,0.0f);
    s.phase=TURN_ARC_PHASE_DECEL;
    s.w_target_dps=dir*25.0f;
    assert(TurnArc_Step(&s,&c,150.0f,dir*87.5f,dir*5.0f,0.001f));
    assert(s.terminal_settle && s.phase==TURN_ARC_PHASE_DECEL);
    assert(s.v_ref_mm_s<=235.0f && dir*s.w_target_dps>=39.9f);
    assert(TurnArc_Step(&s,&c,152.0f,dir*88.2f,dir*5.0f,0.001f));
    assert(s.phase==TURN_ARC_PHASE_EXIT && !s.done);
    /* While |gz| is still high in EXIT, forward speed must not slam to 0. */
    assert(TurnArc_Step(&s,&c,160.0f,dir*92.0f,-dir*120.0f,0.001f));
    assert(!s.done && s.v_ref_mm_s>150.0f);
    /* Once rotation slows into settle band with residual angle error, halt translation to finish yaw. */
    assert(TurnArc_Step(&s,&c,160.0f,dir*88.2f,0.0f,0.001f));
    assert(!s.done && s.v_ref_mm_s==0.0f && dir*s.w_cmd_dps>0.0f);
    assert(TurnArc_Step(&s,&c,160.0f,dir*89.0f,0.0f,0.001f));
    assert(s.done && s.exit_reason==TURN_ARC_EXIT_YAW_GZ);
}

static void maze_config_parity(void)
{
    TurnArc_Config c, legacy, fast;
    TurnArc_State s = {0};
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90E, 1, 449.0f, 0, 1, &c));
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90F, -1, 699.0f, 0, 1, &fast));
    assert(c.speed_mm_s == TURN_ARC_MAZE_SPEED_MM_S && fabsf(c.max_w_dps - 332.5f) < 0.01f);
    assert(c.alpha_dps2 == 6000.0f && c.entry_mm == 3.5f && c.exit_mm == 6.0f);
    assert(c.angle_kp == 10.5f && c.gyro_rate_kp == 0.90f && c.heading_kp == 9.0f);
    assert(c.max_pwm == 1000 && c.measured_brake == 1 && fast.measured_brake == 1);
    assert(fast.speed_mm_s == c.speed_mm_s && fast.max_w_dps == c.max_w_dps);
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90E, -1, 449.0f, 1, 1, &fast));
    assert(fast.entry_mm == 2.5f && fast.dir == -1);
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90E, 1, 449.0f, 0, 0, &legacy));
    assert(!legacy.measured_brake && fabsf(legacy.max_w_dps - 332.5f) < 0.01f && legacy.exit_mm == 4.0f);
    assert(legacy.angle_kp == 13.5f && legacy.gyro_rate_kp == 0.55f);
    assert(TurnArc_GetMaze90Config(TURN_ARC_SS90E, 1, 250.0f, 0, 1, &fast));
    assert(fast.speed_mm_s == 250.0f && fast.entry_mm == 32.0f);
    assert(!TurnArc_GetMaze90Config(TURN_ARC_SS90E, 1, 170.0f, 0, 1, &fast));
    assert(!TurnArc_GetMaze90Config(TURN_ARC_SS90F, 1, 335.0f, 0, 1, &fast));
    assert(!TurnArc_GetMaze90Config(TURN_ARC_DS45, 1, 449.0f, 0, 1, &fast));

    float l = -500.0f, r = 8000.0f;
    TurnArc_MProfWheelRefs(&c, &l, &r);
    assert(fabsf((l + r) - 7500.0f) < 0.001f);
    assert(fabsf((r - l) - 8500.0f * (77.3f / 84.0f)) < 0.002f);
    assert(l >= -8000.0f && r <= 8000.0f);
    float before_l = l, before_r = r;
    TurnArc_MProfWheelRefs(&legacy, &l, &r);
    assert(l == before_l && r == before_r);

    s.done = 1; s.exit_reason = TURN_ARC_EXIT_DISTANCE;
    assert(!TurnArc_ExitSettled(&s, &c));
    assert(TurnArc_ExitSettled(&s, &legacy));
    s.exit_reason = TURN_ARC_EXIT_YAW_GZ;
    assert(TurnArc_ExitSettled(&s, &c));
    s.timed_out = 1;
    assert(!TurnArc_ExitSettled(&s, &c));
}

int main(void)
{
    TurnArc_Config c;
    TurnArc_State s;

    maze_config_parity();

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

    /* Shared arc projection from the same local origin, mirror left/right. */
    for(int8_t dir=-1;dir<=1;dir+=2){
        float f=0.0f,o=0.0f;
        TurnArc_ProjectDelta(10.0f,0.0f,0.0f,dir,&f,&o);
        assert(fabsf(f-10.0f)<0.01f && fabsf(o)<0.01f);
        TurnArc_ProjectDelta(20.0f,dir*90.0f,dir*90.0f,dir,&f,&o);
        assert(fabsf(f-10.0f)<0.01f && fabsf(o-20.0f)<0.01f);
    }
    terminal_settle_regression(1);
    terminal_settle_regression(-1);
    measured_brake_regression(1);
    measured_brake_regression(-1);
    for(uint8_t kind=TURN_ARC_SS90E;kind<=TURN_ARC_SS90F;kind++){
        delayed_brake_run(kind, 1, 20);
        delayed_brake_run(kind, -1, 20);
        delayed_brake_run(kind, 1, 30);
        delayed_brake_run(kind, -1, 30);
    }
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
