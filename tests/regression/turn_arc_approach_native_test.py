"""Exercise the sensor-gated Mode 7 turn approach without hardware."""

import os
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
HARNESS = r"""
#include "turn_arc_approach.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static TAA_Status sample(TAA_State *state, float mm, uint16_t left, uint16_t right,
                         uint8_t fresh)
{
    TAA_Input input = {mm, 180.0f, 0.0f, left, right};
    return TAA_Step(state, &input, fresh);
}

static void standard_wall_exit(void)
{
    TAA_State state;
    TAA_Config cfg = {1, TAA_FEATURE_EITHER, 0.0f, 0.0f};
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 0.0f, 450, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 30.0f, 450, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 40.0f, 450, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 43.0f, 10, 0, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_NONE);
    assert(sample(&state, 43.1f, 10, 0, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_WALL && state.side == 1 && state.cell == 0);
    assert(fabsf(state.event_mm - 43.1f) < 0.01f);
    assert(fabsf(state.trigger_mm - 104.59f) < 0.05f);
    assert(sample(&state, 44.0f, 10, 0, 1) == TAA_RUNNING);
    assert(sample(&state, state.trigger_mm - 0.1f, 10, 0, 1) == TAA_RUNNING);
    assert(sample(&state, state.trigger_mm + 0.1f, 10, 0, 0) == TAA_RUNNING);
    assert(sample(&state, state.trigger_mm + 0.2f, 10, 0, 1) == TAA_START_ARC);
    assert(sample(&state, 400.0f, 0, 0, 1) == TAA_START_ARC);
}

static void standard_second_post(void)
{
    TAA_State state;
    TAA_Config cfg = {-1, TAA_FEATURE_POST, 0.0f, 0.0f};
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 12.0f, 450, 450, 1) == TAA_RUNNING);
    assert(sample(&state, 40.0f, 450, 450, 1) == TAA_RUNNING);
    assert(sample(&state, 44.8f, 10, 10, 1) == TAA_RUNNING);
    assert(sample(&state, 44.9f, 10, 10, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_NONE); /* Right wall, wrong feature. */
    assert(sample(&state, 216.0f, 450, 210, 1) == TAA_RUNNING);
    assert(sample(&state, 220.0f, 450, 210, 1) == TAA_RUNNING);
    assert(sample(&state, 224.0f, 450, 10, 1) == TAA_RUNNING);
    assert(sample(&state, 224.1f, 450, 10, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_POST && state.side == -1 && state.cell == 1);
    assert(fabsf(state.trigger_mm - 285.03f) < 0.05f);
    assert(sample(&state, 237.0f, 450, 10, 1) == TAA_RUNNING);
    assert(sample(&state, state.trigger_mm, 450, 10, 1) == TAA_START_ARC);
}

static void custom_landmark(void)
{
    TAA_State state;
    TAA_Config cfg = {-1, TAA_FEATURE_POST, 160.0f, 12.0f};
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 12.0f, 0, 210, 1) == TAA_RUNNING);
    assert(sample(&state, 20.0f, 0, 210, 1) == TAA_RUNNING);
    assert(sample(&state, 31.0f, 0, 10, 1) == TAA_RUNNING);
    assert(sample(&state, 32.0f, 0, 10, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_NONE); /* Post outside the configured window. */
    assert(sample(&state, 151.0f, 450, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 156.0f, 450, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 159.0f, 10, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 160.0f, 10, 0, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_NONE); /* Feature on the opposite side. */
    assert(sample(&state, 161.0f, 0, 210, 1) == TAA_RUNNING);
    assert(sample(&state, 162.0f, 0, 210, 1) == TAA_RUNNING);
    assert(sample(&state, 163.0f, 0, 10, 1) == TAA_RUNNING);
    assert(sample(&state, 164.0f, 0, 10, 1) == TAA_RUNNING);
    assert(state.cell == -1 && state.event == LC_EDGE_POST);
    assert(state.trigger_mm == 176.0f);
    assert(sample(&state, 165.0f, 0, 10, 0) == TAA_RUNNING);
    assert(sample(&state, 166.0f, 0, 10, 0) == TAA_RUNNING);
    assert(state.open_samples == 1U);
    assert(sample(&state, 174.0f, 0, 10, 1) == TAA_RUNNING);
    assert(sample(&state, 176.0f, 0, 10, 1) == TAA_START_ARC);
}

static void expect_failed_approaches(void)
{
    TAA_State state;
    TAA_Config cfg = {1, TAA_FEATURE_WALL_EXIT, 120.0f, 20.0f};
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 135.0f, 0, 0, 1) == TAA_NO_EVENT);

    cfg.landmark_mm = 10.0f;
    cfg.lead_mm = 5.0f;
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 0.0f, 450, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 5.0f, 0, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 8.0f, 0, 0, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_NONE); /* One startup spike. */
    assert(sample(&state, 25.0f, 0, 0, 1) == TAA_NO_EVENT);

    cfg.landmark_mm = cfg.lead_mm = 0.0f;
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 279.0f, 0, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 280.0f, 0, 0, 1) == TAA_NO_EVENT);

    for (unsigned overrun = 0; overrun < 2; ++overrun) {
        assert(TAA_Start(&state, &cfg));
        assert(sample(&state, 10.0f, 400, 0, 1) == TAA_RUNNING);
        assert(sample(&state, 40.0f, 400, 0, 1) == TAA_RUNNING);
        assert(sample(&state, 42.9f, 0, 0, 1) == TAA_RUNNING);
        assert(sample(&state, 43.1f, 0, 0, 1) == TAA_RUNNING);
        assert(state.event == LC_EDGE_WALL);
        if (overrun) {
            assert(sample(&state, state.trigger_mm + 2.1f, 0, 0, 1) == TAA_LATE);
        } else {
            assert(sample(&state, 44.0f, 400, 0, 1) == TAA_LOST_OPEN);
        }
        assert(state.event == LC_EDGE_WALL && state.event_mm > 43.0f);
    }

    cfg.landmark_mm = 290.0f;
    cfg.lead_mm = 35.0f;
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 275.0f, 400, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 295.0f, 400, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 299.0f, 0, 0, 1) == TAA_RUNNING);
    assert(sample(&state, 300.0f, 0, 0, 1) == TAA_RUNNING);
    assert(state.event == LC_EDGE_WALL && state.trigger_mm == 335.0f);

    assert(TAA_Start(&state, &cfg));
    TAA_Input yaw_error = {0.0f, 180.0f, 5.1f, 0, 0};
    assert(TAA_Step(&state, &yaw_error, 1) == TAA_YAW);
    assert(TAA_Start(&state, &cfg));
    assert(sample(&state, 1.0f, 4096, 0, 1) == TAA_INVALID);
}

int main(void)
{
    standard_wall_exit();
    standard_second_post();
    custom_landmark();
    expect_failed_approaches();
    TAA_Config cfg = {0, TAA_FEATURE_POST, 320.0f, 5.0f};
    assert(!TAA_ConfigValid(&cfg));
    cfg.side = 1;
    assert(TAA_ConfigValid(&cfg));
    cfg.lead_mm = 101.0f;
    assert(!TAA_ConfigValid(&cfg));
    cfg.lead_mm = -1.0f;
    assert(!TAA_ConfigValid(&cfg));
    cfg.landmark_mm = NAN;
    assert(!TAA_ConfigValid(&cfg));
    puts("Turn arc approach native tests: PASS");
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="turn-arc-approach-") as temporary:
        directory = Path(temporary)
        source = directory / "test.c"
        executable = directory / ("test.exe" if os.name == "nt" else "test")
        source.write_text(HARNESS, encoding="utf-8")
        subprocess.run(
            [os.environ.get("CC", "gcc"), "-std=c99", "-Wall", "-Wextra", "-Werror",
             "-I", str(ROOT / "include"), str(ROOT / "src/turn_arc_approach.c"),
             str(ROOT / "src/longitudinal_cal_core.c"), str(source), "-lm",
             "-o", str(executable)],
            check=True,
        )
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
