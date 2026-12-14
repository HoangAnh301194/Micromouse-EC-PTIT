"""Host C-native regression test for src/drive_base_core.c and shared wheel PID."""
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
#include "drive_base_core.h"

int main(void)
{
    /* 1. Trapezoidal speed profile matches corridor startup, cruise and decel. */
    const DriveProfile_Config *p = &DriveProfile_CorridorDefault;
    DriveWheel_Pair wheels = {0};
    int16_t pwm_l = 0, pwm_r = 0;
    float ref_l = 0.0f, ref_r = 0.0f;
    uint16_t deb = 0U;
    uint8_t wall = 1U;
    uint16_t buf[150];
    uint16_t med = 0U, p10 = 0U, p90 = 0U;

    assert(fabsf(DriveProfile_Ramp(p, 0U, 4828L, 4828L, 7000.0f) - 0.05f) < 1e-5f);
    assert(fabsf(DriveProfile_Ramp(p, 90U, 4828L, 4600L, 7000.0f) - 0.525f) < 1e-4f);
    assert(fabsf(DriveProfile_Ramp(p, 180U, 4828L, 3000L, 7000.0f) - 1.0f) < 1e-6f);
    /* Cruise-end linear taper over 95 counts down to min_end_pps (90 PPS) / base_pps. */
    assert(fabsf(DriveProfile_Ramp(p, 300U, 906L, 0L, 1400.0f) - (90.0f / 1400.0f)) < 1e-5f);
    assert(DriveProfile_Ramp(p, 300U, 906L, 48L, 1400.0f) > 0.5f);
    assert(DriveProfile_Ramp(NULL, 0U, 1000L, 500L, 7000.0f) == 0.0f);
    assert(DriveProfile_Ramp(p, 0U, 0L, 0L, 7000.0f) == 0.0f);
    assert(DriveProfile_Ramp(p, 0U, 1000L, 500L, NAN) == 0.0f);

    /* 2. Steering-priority desaturation preserves turning differential cleanly. */
    DriveBase_DesaturateDiff(7000.0f, 500.0f, 8000.0f, 200.0f, &ref_l, &ref_r);
    assert(fabsf(ref_l - 7500.0f) < 1e-3f && fabsf(ref_r - 6500.0f) < 1e-3f);

    DriveBase_DesaturateDiff(7000.0f, 1500.0f, 8000.0f, 200.0f, &ref_l, &ref_r);
    assert(fabsf(ref_l - 8000.0f) < 1e-3f && fabsf(ref_r - 5000.0f) < 1e-3f);

    DriveBase_DesaturateDiff(7000.0f, -1500.0f, 8000.0f, 200.0f, &ref_l, &ref_r);
    assert(fabsf(ref_r - 8000.0f) < 1e-3f && fabsf(ref_l - 5000.0f) < 1e-3f);

    DriveBase_DesaturateDiff(3000.0f, 3500.0f, 4000.0f, 200.0f, &ref_l, &ref_r);
    assert(fabsf(ref_l - 4000.0f) < 1e-3f && fabsf(ref_r - 200.0f) < 1e-3f);

    /* 3. Unified wheel pair step forward & bidirectional reset. */
    DriveWheel_Reset(&wheels);
    DriveWheel_StepForward(&wheels, &DriveWheel_CorridorDefault, 800.0f, 600.0f, 0.0f, 0.0f, &pwm_l, &pwm_r);
    assert(pwm_l > 0 && pwm_r > 0 && pwm_l > pwm_r && pwm_l <= 1000);
    DriveWheel_StepForward(&wheels, &DriveWheel_CorridorDefault, 0.0f, 0.0f, 100.0f, 100.0f, &pwm_l, &pwm_r);
    assert(pwm_l == 0 && pwm_r == 0 && wheels.left.initialized == 0U && wheels.right.initialized == 0U);

    DriveWheel_StepSigned(&wheels, &DriveWheel_CorridorDefault, 800.0f, -800.0f, 0.0f, 0.0f, &pwm_l, &pwm_r);
    assert(pwm_l > 0 && pwm_r < 0 && wheels.left.last_dir == 1 && wheels.right.last_dir == -1);
    /* 4-quadrant active braking when wheel speed overshoots decelerating reference. */
    DriveWheel_StepSigned(&wheels, &DriveWheel_CorridorDefault, 400.0f, -400.0f, 1400.0f, -1400.0f, &pwm_l, &pwm_r);
    assert(pwm_l < 0 && pwm_r > 0);
    DriveWheel_Reset(&wheels);
    assert(wheels.left.last_dir == 0 && wheels.right.last_dir == 0);

    /* Run Slow: 90% nominal, reserve only on the faster-reference wheel.
       Use deliberately large positive speed errors to exercise real limits. */
    DriveWheel_Config slow = DriveWheel_CorridorDefault;
    slow.max_pwm = 900.0f;
    DriveWheel_Reset(&wheels);
    DriveWheel_StepForwardReserve(&wheels,&slow,100.0f,5000,5000,-5000,-5000,&pwm_l,&pwm_r);
    assert(pwm_l==900 && pwm_r==900);
    assert(wheels.left.integral==0.0f && wheels.right.integral==0.0f);
    DriveWheel_StepForwardReserve(&wheels,&slow,100.0f,5500,4500,-5000,-5000,&pwm_l,&pwm_r);
    assert(pwm_l==1000 && pwm_r==900);
    DriveWheel_StepForwardReserve(&wheels,&slow,100.0f,4500,5500,-5000,-5000,&pwm_l,&pwm_r);
    assert(pwm_l==900 && pwm_r==1000);
    DriveWheel_StepForwardReserve(&wheels,&slow,100.0f,5250,4750,-5000,-5000,&pwm_l,&pwm_r);
    assert(pwm_l==950 && pwm_r==900);
    DriveWheel_StepForwardReserve(&wheels,&slow,100.0f,5000,5000,-5000,-5000,&pwm_l,&pwm_r);
    assert(pwm_l==900 && pwm_r==900);
    assert(wheels.left.integral==0.0f && wheels.right.integral==0.0f);
    DriveWheel_StepForwardReserve(&wheels,&slow,500.0f,5500,4500,-5000,-5000,&pwm_l,&pwm_r);
    assert(pwm_l==1000 && pwm_r==900);
    DriveWheel_Reset(&wheels);
    DriveWheel_StepForwardReserve(&wheels,&slow,100.0f,4000,4000,4000,4000,&pwm_l,&pwm_r);
    assert(pwm_l==742 && pwm_r==742); /* setpoint is not a fixed duty */
    DriveWheel_StepForwardReserve(&wheels,&slow,100.0f,NAN,5000,5000,5000,&pwm_l,&pwm_r);
    assert(pwm_l==0 && pwm_r==0);
    puts("PASS Run Slow 90% nominal / 10% differential reserve and anti-windup");

    /* 4. Debounced hysteresis wall presence and 2-bit wall mask. */
    assert(DriveWall_Mask(500U, 100U, 300U, 300U) == 1U);
    assert(DriveWall_Mask(100U, 500U, 300U, 300U) == 2U);
    assert(DriveWall_Mask(500U, 500U, 300U, 300U) == 3U);
    assert(DriveWall_Mask(100U, 100U, 300U, 300U) == 0U);

    /* Hysteresis holds while ADC is between off (150) and on (300). */
    assert(DriveWall_PresenceStep(1U, 200U, 300U, 150U, &deb, 3U) == 1U && deb == 0U);
    /* Requires 3 consecutive low samples to drop wall. */
    assert(DriveWall_PresenceStep(wall, 100U, 300U, 150U, &deb, 3U) == 1U && deb == 1U);
    assert(DriveWall_PresenceStep(wall, 100U, 300U, 150U, &deb, 3U) == 1U && deb == 2U);
    wall = DriveWall_PresenceStep(wall, 100U, 300U, 150U, &deb, 3U);
    assert(wall == 0U && deb == 0U);
    /* Bounce resets debounce counter before transition. */
    assert(DriveWall_PresenceStep(wall, 350U, 300U, 150U, &deb, 3U) == 0U && deb == 1U);
    assert(DriveWall_PresenceStep(wall, 200U, 300U, 150U, &deb, 3U) == 0U && deb == 0U);

    /* 5. Calibration percentile summarization matches p10/median/p90 checks. */
    for (uint16_t i = 0U; i < 150U; i++) {
        buf[i] = (uint16_t)(450U + (149U - i) % 30U);
    }
    assert(DriveCal_Summarize(buf, 150U, 96U, &med, &p10, &p90) == 1U);
    assert(p10 == buf[14] && p90 == buf[134] && med == (buf[74] + buf[75]) / 2U);

    /* Reject excessive spread (p90 - p10 > med / 4). */
    for (uint16_t i = 0U; i < 150U; i++) {
        buf[i] = (uint16_t)(200U + i * 5U);
    }
    assert(DriveCal_Summarize(buf, 150U, 96U, &med, &p10, &p90) == 0U);

    /* Reject weak signal (p10 < min_p10_adc). */
    for (uint16_t i = 0U; i < 150U; i++) {
        buf[i] = 80U;
    }
    assert(DriveCal_Summarize(buf, 150U, 96U, &med, &p10, &p90) == 0U);

    /* 6. Gyro heading hold & diagonal L45/R45 post avoidance. */
    assert(fabsf(DriveHeading_WrapDeg(190.0f) - (-170.0f)) < 1e-4f);
    assert(fabsf(DriveHeading_WrapDeg(-195.0f) - 165.0f) < 1e-4f);
    /* CCW drift (current > target) yields positive steer (left faster, right slower -> CW). */
    assert(DriveHeading_Steer(45.0f, 50.0f, 0.0f, 40.0f, 5.0f, 2000.0f) > 0.0f);
    assert(DriveHeading_Steer(45.0f, 40.0f, 0.0f, 40.0f, 5.0f, 2000.0f) < 0.0f);
    assert(fabsf(DriveHeading_Steer(0.0f, 30.0f, 100.0f, 50.0f, 5.0f, 600.0f) - 600.0f) < 1e-4f);
    /* L45 excess steers right (>0); R45 excess steers left (<0); below threshold yields 0. */
    assert(fabsf(DriveDiag_PostSteer(300U, 320U, 350U, 350U, 1.5f, 800.0f)) < 1e-5f);
    assert(DriveDiag_PostSteer(550U, 200U, 350U, 350U, 1.5f, 800.0f) > 0.0f);
    assert(DriveDiag_PostSteer(200U, 550U, 350U, 350U, 1.5f, 800.0f) < 0.0f);

    puts("Drive base native tests: PASS");
    return 0;
}
"""


def main() -> None:
    if not shutil.which(CC):
        raise SystemExit(f"Compiler {CC!r} not available (install GCC or set CC)")
    with tempfile.TemporaryDirectory(prefix="drive-base-") as tmp:
        src = Path(tmp) / "test_drive_base.c"
        exe = Path(tmp) / ("test_drive_base.exe" if os.name == "nt" else "test_drive_base")
        src.write_text(HARNESS, encoding="utf-8")
        subprocess.run(
            [CC, "-std=c99", "-Wall", "-Wextra", "-Werror",
             "-I", str(ROOT / "include"),
             str(ROOT / "src" / "drive_base_core.c"),
             str(ROOT / "src" / "encoder_onebox_core.c"),
             str(src), "-lm", "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
