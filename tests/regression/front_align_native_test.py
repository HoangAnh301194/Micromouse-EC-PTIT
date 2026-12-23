"""Native regression tests for Front Wall Align core PID and signed wheel PID."""
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
CC = os.environ.get("CC", "gcc")

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include "front_align_core.h"
#include "encoder_onebox_core.h"

static uint16_t sim_l90(float dist_mm, float yaw_deg, uint16_t ref_l90)
{
    /* Robot nose rotated right (yaw_deg < 0? Keep sign matched with gyro: +yaw=CCW=left;
     * clockwise offset -> nose tilted right -> L90 closer -> higher L90). */
    float eff = dist_mm + 26.0f * sinf(yaw_deg * 3.14159265f / 180.0f);
    float adc = (float)ref_l90 * (35.0f / (eff > 8.0f ? eff : 8.0f));
    if (adc < 0.0f) adc = 0.0f;
    if (adc > 4095.0f) adc = 4095.0f;
    return (uint16_t)lroundf(adc);
}

static uint16_t sim_r90(float dist_mm, float yaw_deg, uint16_t ref_r90)
{
    float eff = dist_mm - 26.0f * sinf(yaw_deg * 3.14159265f / 180.0f);
    float adc = (float)ref_r90 * (35.0f / (eff > 8.0f ? eff : 8.0f));
    if (adc < 0.0f) adc = 0.0f;
    if (adc > 4095.0f) adc = 4095.0f;
    return (uint16_t)lroundf(adc);
}

int main(void)
{
    FA_Core fa;
    FA_Config cfg = FA_Default;
    OneBoxSpeedPid pid_l = {0}, pid_r = {0};
    OneBoxGains wg = {ONEBOX_DEFAULT_P, ONEBOX_DEFAULT_I, ONEBOX_DEFAULT_D};
    WheelFF wff = {95.0f, 0.085f};
    int16_t pwm_fwd, pwm_rev, pwm_zero;
    float dist_mm, yaw_deg;

    /* 1. Config validation bounds (enc-269 defaults: 1350 PPS, 650 permille). */
    assert(FA_ConfigValid(&cfg));
    assert(cfg.max_pps == 1350U && cfg.max_pwm == 650U);
    cfg.kp_dist = -1.0f;
    assert(!FA_ConfigValid(&cfg));
    cfg = FA_Default;
    cfg.kp_dist = 9600.0f;
    assert(!FA_ConfigValid(&cfg));
    cfg = FA_Default;
    cfg.max_pps = 100U;
    assert(!FA_ConfigValid(&cfg));
    cfg = FA_Default;
    cfg.max_pwm = 900U;
    assert(!FA_ConfigValid(&cfg));
    cfg = FA_Default;
    cfg.hold = 2U;
    assert(!FA_ConfigValid(&cfg));
    cfg = FA_Default;

    /* 2. Asymmetric reference center holds zero motion and settles. */
    FA_Reset(&fa);
    for (unsigned t = 0; t < FA_SETTLE_TICKS; t++) {
        assert(FA_Step(&fa, &cfg, 2100U, 1300U, 2100U, 1300U, 0.0f, FA_DT));
        assert(fabsf(fa.err_dist) < 1e-6f);
        assert(fabsf(fa.err_yaw) < 1e-6f);
        assert(fa.left_ref == 0.0f && fa.right_ref == 0.0f);
        assert(fa.aligned == 1U);
    }
    assert(fa.settle_ticks == FA_SETTLE_TICKS);

    /* 3. Direction signs: too far -> forward (+), too close -> reverse (-). */
    FA_Reset(&fa);
    assert(FA_Step(&fa, &cfg, 1200U, 1200U, 1800U, 1800U, 0.0f, FA_DT));
    assert(fa.err_dist > 0.0f && fabsf(fa.err_yaw) < 1e-6f);
    assert(fa.v_ref > 0.0f && fa.left_ref > 0.0f && fa.right_ref > 0.0f);

    FA_Reset(&fa);
    assert(FA_Step(&fa, &cfg, 2400U, 2400U, 1800U, 1800U, 0.0f, FA_DT));
    assert(fa.err_dist < 0.0f && fabsf(fa.err_yaw) < 1e-6f);
    assert(fa.v_ref < 0.0f && fa.left_ref < 0.0f && fa.right_ref < 0.0f);

    /* 4. Steering sign: L90 closer than R90 (nose tilted right) -> turn CCW/left (right > left). */
    FA_Reset(&fa);
    assert(FA_Step(&fa, &cfg, 2100U, 1500U, 1800U, 1800U, 0.0f, FA_DT));
    assert(fa.err_yaw > 0.0f && fa.w_ref > 0.0f);
    assert(fa.right_ref > fa.left_ref);

    /* 5. Desaturation preserves wheel caps. */
    FA_Reset(&fa);
    assert(FA_Step(&fa, &cfg, 200U, 3900U, 2000U, 2000U, 0.0f, FA_DT));
    assert(fabsf(fa.left_ref) <= (float)cfg.max_pps + 1e-3f);
    assert(fabsf(fa.right_ref) <= (float)cfg.max_pps + 1e-3f);

    /* 6. Closed-loop 500 Hz rigid-body settle from off-center & tilted pose. */
    FA_Reset(&fa);
    cfg.hold = 0U;
    dist_mm = 55.0f; /* 20 mm too far */
    yaw_deg = 10.0f; /* tilted left (+CCW) */
    for (unsigned step = 0; step < 1500U; step++) {
        uint16_t l = sim_l90(dist_mm, yaw_deg, 2000U);
        uint16_t r = sim_r90(dist_mm, yaw_deg, 1500U);
        float w_deg_s = (fa.w_ref * (ONEBOX_CELL_MM / (float)ONEBOX_TARGET_L)) * (180.0f / 3.14159265f) / 37.5f;
        assert(FA_Step(&fa, &cfg, l, r, 2000U, 1500U, w_deg_s, FA_DT));
        /* Simple 1st-order wheel kinematics: 2410 counts per 180 mm, ~75 mm track. */
        float v_mm_s = fa.v_ref * (ONEBOX_CELL_MM / (float)ONEBOX_TARGET_L);
        w_deg_s = (fa.w_ref * (ONEBOX_CELL_MM / (float)ONEBOX_TARGET_L)) * (180.0f / 3.14159265f) / 37.5f;
        dist_mm -= v_mm_s * FA_DT;
        yaw_deg += w_deg_s * FA_DT;
        if (fa.settle_ticks >= FA_SETTLE_TICKS) break;
    }
    assert(fa.settle_ticks >= FA_SETTLE_TICKS);
    assert(fabsf(dist_mm - 35.0f) < 1.8f);
    assert(fabsf(yaw_deg) < 1.6f);

    /* 7. Signed bidirectional speed PID + direction-flip reset. */
    OneBoxSpeedPid_Reset(&pid_l);
    OneBoxSpeedPid_Reset(&pid_r);
    pwm_fwd = OneBoxSpeedPid_StepSignedFFCap(&pid_l, &wg, &wff, 600.0f, 0.0f, 500.0f);
    assert(pwm_fwd > 0 && pwm_fwd <= 500);
    assert(pid_l.last_dir == 1);
    pwm_rev = OneBoxSpeedPid_StepSignedFFCap(&pid_l, &wg, &wff, -600.0f, 0.0f, 500.0f);
    assert(pwm_rev < 0 && pwm_rev >= -500);
    assert(pid_l.last_dir == -1);
    pwm_zero = OneBoxSpeedPid_StepSignedFFCap(&pid_l, &wg, &wff, 0.5f, 100.0f, 500.0f);
    assert(pwm_zero == 0 && pid_l.last_dir == 0 && pid_l.integral == 0.0f);

    /* 8. Settling hysteresis: holds inside EXIT bounds without waking, wakes above EXIT. */
    FA_Reset(&fa);
    assert(FA_Step(&fa, &cfg, 2000U, 2000U, 2000U, 2000U, 0.0f, FA_DT));
    assert(fa.aligned == 1U && fa.settle_ticks == 1U);
    /* 1900 vs 2000 -> err_dist = +0.0254 (between ENTER 0.020 and EXIT 0.030): stays settled. */
    assert(FA_Step(&fa, &cfg, 1900U, 1900U, 2000U, 2000U, 12.0f, FA_DT));
    assert(fa.aligned == 1U && fa.settle_ticks == 2U && fa.left_ref == 0.0f && fa.right_ref == 0.0f);
    /* 1800 vs 2000 -> err_dist = +0.0522 (> EXIT 0.030): wakes PID cleanly. */
    assert(FA_Step(&fa, &cfg, 1800U, 1800U, 2000U, 2000U, 0.0f, FA_DT));
    assert(fa.aligned == 0U && fa.settle_ticks == 0U && fa.v_ref > 0.0f);

    /* 9. Soft-knee wheel PID tapers sub-140 PPS kick instead of slapping full KS=115. */
    OneBoxSpeedPid_Reset(&pid_l);
    pwm_fwd = FA_StepWheelPid(&pid_l, 35.0f, 0.0f, 700.0f);
    assert(pwm_fwd > 0 && pwm_fwd < (int16_t)(FA_FF_KS / 2.0f));
    OneBoxSpeedPid_Reset(&pid_l);
    pwm_fwd = FA_StepWheelPid(&pid_l, 400.0f, 0.0f, 700.0f);
    assert(pwm_fwd > (int16_t)FA_FF_KS && pwm_fwd <= 700);

    puts("Front align native tests: PASS");
    return 0;
}
'''


def main() -> None:
    if not shutil.which(CC):
        raise SystemExit(f"Compiler {CC!r} not available (install GCC or set CC)")
    with tempfile.TemporaryDirectory(prefix="front-align-") as tmp:
        source = Path(tmp) / "test_front_align.c"
        binary = Path(tmp) / ("test_front_align.exe" if os.name == "nt" else "test_front_align")
        source.write_text(HARNESS, encoding="utf-8")
        subprocess.run(
            [CC, "-std=c99", "-Wall", "-Wextra", "-Werror",
             "-I", str(ROOT / "include"),
             str(ROOT / "src" / "front_align_core.c"),
             str(ROOT / "src" / "encoder_onebox_core.c"),
             str(source), "-lm", "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
