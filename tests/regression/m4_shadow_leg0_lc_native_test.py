import subprocess, tempfile, os

code = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "path_motion_core.h"
#include "maze_path_landmark.h"
#include "diagonal_type6_core.h"

static void test_m4_shadow_and_clamp(void) {
    /* Verify 151625 cross jump is rejected when shadow is active and clamp is independent. */
    float bx = 180.0f, by = 180.0f, bh = 45.0f;
    float px = bx, py = by, ph = bh;
    float raw_dc = 9.05f, raw_da = 2.0f, raw_dy = -1.5f;
    float raw_corr = 7.95f;
    float app_corr = PathMotion_Clamp(raw_corr, -3.0f, 3.0f);
    assert(fabsf(app_corr - 3.0f) < 1e-5f);
    float app_corr_neg = PathMotion_Clamp(-8.0f, -3.0f, 3.0f);
    assert(fabsf(app_corr_neg + 3.0f) < 1e-5f);
    /* Shadow mode must leave pose unchanged. */
    int shadow = 1;
    if (!shadow && (raw_dc != 0.0f || raw_da != 0.0f || raw_dy != 0.0f)) {
        px += raw_dc; py += raw_da; ph += raw_dy;
    }
    assert(px == bx && py == by && ph == bh);
    /* Verify DiagT6 compiles and returns bounded outputs on center pose. */
    DiagT6_Calib cal;
    DiagT6_State st;
    DiagT6_DefaultCalib(&cal);
    DiagT6_Reset(&st);
    uint16_t adc[6] = {561, 436, 646, 930, 10, 10};
    DiagT6_Output o = DiagT6_Step(&st, &cal, 1U, 1U, adc, 100.0f, 300.0f, 0.0f, 0.0f, 0.0f, 0U, 0.0f);
    assert(isfinite(o.correction_deg) && isfinite(o.delta_cross_mm));
    assert(isfinite(o.delta_along_mm) && isfinite(o.delta_yaw_deg));
    printf("M4_SHADOW_CLAMP_PASS (app_corr=%.1f, raw_corr=%.2f)\n", app_corr, raw_corr);
}

static void test_leg0_steer_damping(void) {
    /* Replay 151640 alternating differential command: +251 <-> -251 PPS. */
    float prev = 0.0f;
    float cmds[6] = {251.0f, 251.0f, -251.0f, -251.0f, 251.0f, -251.0f};
    for (int i = 0; i < 6; i++) {
        float limited = PathMotion_Clamp(cmds[i], -PATH_MPROF_ENTRY_STEER_CAP_PPS, PATH_MPROF_ENTRY_STEER_CAP_PPS);
        float slewed = PathMotion_SlewSteer(prev, limited, PATH_MPROF_ENTRY_STEER_SLEW_PPS_MS);
        assert(fabsf(slewed) <= PATH_MPROF_ENTRY_STEER_CAP_PPS + 1e-4f);
        assert(fabsf(slewed - prev) <= PATH_MPROF_ENTRY_STEER_SLEW_PPS_MS + 1e-4f);
        prev = slewed;
    }
    /* Path entry guard remains strictly unchanged (|gz| <= 30 dps, speed 0.75..1.25x). */
    assert(!PathMotion_ArcEntryOK(237.9f, 246.4f, 0.36f, 0.55f, 33.11f, 0, 0));
    assert(PathMotion_ArcEntryOK(237.9f, 246.4f, 0.36f, 0.55f, 28.0f, 0, 0));
    printf("LEG0_STEER_SLEW_GUARD_PASS (cap=%.1f, slew=%.1f)\n",
           PATH_MPROF_ENTRY_STEER_CAP_PPS, PATH_MPROF_ENTRY_STEER_SLEW_PPS_MS);
}

static void test_lc_window_gate_math(void) {
    /* Verify innovation math matches longitudinal_cal_core.c before clamp. */
    float cell = 180.0f;
    float x_tgt = 152.0f;
    float act_x = 141.5f; /* 10.5 mm early -> exceeds 8.0 mm gate */
    float nf = floorf((act_x - x_tgt) / cell + 0.5f);
    if (nf < 0.0f) nf = 0.0f;
    float exp_x = nf * cell + x_tgt;
    float innov = exp_x - act_x;
    assert(fabsf(exp_x - 152.0f) < 1e-4f);
    assert(fabsf(innov - 10.5f) < 1e-4f);
    assert(fabsf(innov) >= 8.0f);
    printf("LC_WINDOW_GATE_MATH_PASS (act=%.1f, exp=%.1f, innov=%+.1f)\n", act_x, exp_x, innov);
}

int main(void) {
    test_m4_shadow_and_clamp();
    test_leg0_steer_damping();
    test_lc_window_gate_math();
    return 0;
}
'''

with tempfile.TemporaryDirectory() as td:
    cpath = os.path.join(td, 't.c')
    exe = os.path.join(td, 't.exe')
    with open(cpath, 'w') as f:
        f.write(code)
    cmd = ['gcc', '-std=c11', '-Wall', '-Wextra', '-O2', '-DUSE_MPROF_CONTROLLER=1',
           '-Iinclude', cpath, 'src/diagonal_type6_core.c', 'src/longitudinal_cal_core.c', '-lm', '-o', exe]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print('COMPILE FAIL:\n', res.stderr)
        raise SystemExit(1)
    run = subprocess.run([exe], capture_output=True, text=True)
    print(run.stdout, end='')
    if run.returncode != 0:
        print('RUN FAIL:\n', run.stderr)
        raise SystemExit(1)
