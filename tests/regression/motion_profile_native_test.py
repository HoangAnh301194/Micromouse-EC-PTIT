#!/usr/bin/env python3
"""Native C 2-DOF physical simulation regression test for Outer Motion Profile Controller."""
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
#include <string.h>
#include "motion_profile_ctrl.h"

#define PI 3.14159265358979323846f

/* 2-DOF realistic floor plant using Phase 2 & Phase 2.2 identified dynamics
 * WITH intentional +5% L/R motor asymmetry and VM battery sag under load! */
typedef struct {
    float x_m;
    float y_m;
    float yaw_rad;
    float v_m_s;
    float w_rad_s;
    float th_l_rad;
    float th_r_rad;
    float pps_l_ema;
    float pps_r_ema;
} SimPlant;

static void Plant_Reset(SimPlant *p) {
    p->x_m = 0.0f;
    p->y_m = 0.0f;
    p->yaw_rad = 0.0f;
    p->v_m_s = 0.0f;
    p->w_rad_s = 0.0f;
    p->th_l_rad = 0.0f;
    p->th_r_rad = 0.0f;
    p->pps_l_ema = 0.0f;
    p->pps_r_ema = 0.0f;
}

static float WrapPi(float a) {
    while (a > PI) a -= 2.0f * PI;
    while (a < -PI) a += 2.0f * PI;
    return a;
}

static void Plant_Step(SimPlant *p, int16_t pwm_l, int16_t pwm_r, float vm_v, int stalled, float dt) {
    const float r = 0.017f;
    const float B = 0.084f;
    const float cpr = 269.0f;
    /* Asymmetric left/right voltages (+4% left, -3% right) to test disturbance rejection */
    float u_l = ((float)pwm_l * 0.001f) * vm_v * 1.04f;
    float u_r = ((float)pwm_r * 0.001f) * vm_v * 0.97f;
    float u_long = 0.5f * (u_r + u_l);
    float u_diff = (u_r - u_l);

    if (stalled) {
        p->v_m_s = 0.0f;
        p->w_rad_s = 0.0f;
        p->pps_l_ema *= 0.9f;
        p->pps_r_ema *= 0.9f;
        return;
    }

    /* Longitudinal dynamics from Phase 2: dw_wheel/dt = 81.5*u - 2.86*w_wheel - 25*tanh(...) */
    float w_wheel = p->v_m_s / r;
    float dw_wheel = 81.5f * u_long - 2.86f * w_wheel - 24.0f * tanhf(w_wheel / 1.0f);
    if (fabsf(w_wheel) < 0.08f && fabsf(81.5f * u_long) < 22.0f) {
        dw_wheel = 0.0f;
        w_wheel = 0.0f;
    } else {
        w_wheel += dw_wheel * dt;
    }
    p->v_m_s = w_wheel * r;

    /* Yaw dynamics from Phase 2.2 + rolling scrub reduction */
    float roll = tanhf(fabsf(p->v_m_s) / 0.12f);
    float c_z = 24.7f * (1.0f - 0.52f * roll * roll);
    float dw_z = 26.9f * u_diff - 4.55f * p->w_rad_s - c_z * tanhf(p->w_rad_s / 0.4f);
    if (fabsf(p->w_rad_s) < 0.05f && fabsf(26.9f * u_diff) < c_z * 0.85f) {
        dw_z = 0.0f;
        p->w_rad_s = 0.0f;
    } else {
        p->w_rad_s += dw_z * dt;
    }

    float yaw_prev = p->yaw_rad;
    p->yaw_rad = WrapPi(p->yaw_rad + p->w_rad_s * dt);
    float yaw_mid = yaw_prev + 0.5f * p->w_rad_s * dt;
    p->x_m += p->v_m_s * cosf(yaw_mid) * dt;
    p->y_m += p->v_m_s * sinf(yaw_mid) * dt;

    float wl = (p->v_m_s - 0.5f * B * p->w_rad_s) / r;
    float wr = (p->v_m_s + 0.5f * B * p->w_rad_s) / r;
    p->th_l_rad += wl * dt;
    p->th_r_rad += wr * dt;
    float pps_l_raw = wl * (cpr / (2.0f * PI));
    float pps_r_raw = wr * (cpr / (2.0f * PI));
    p->pps_l_ema += 0.10f * (pps_l_raw - p->pps_l_ema);
    p->pps_r_ema += 0.10f * (pps_r_raw - p->pps_r_ema);
}

static int32_t CntL(const SimPlant *p) { return (int32_t)lroundf(p->th_l_rad * (269.0f / (2.0f * PI))); }
static int32_t CntR(const SimPlant *p) { return (int32_t)lroundf(p->th_r_rad * (269.0f / (2.0f * PI))); }

int main(void) {
    MProfState mp;
    VMCompState vm;
    SimPlant plant;
    MProfOutput out;

    MProf_Init(&mp, NULL, NULL);
    VMComp_Init(&vm, 0.05f, 7.40f);

    /* 1. Closed-Loop 1-Box Straight (180 mm) with L/R motor asymmetry & VM sag */
    Plant_Reset(&plant);
    assert(MProf_StartStraight(&mp, 0, 0, 0.0f, 0.180f, 0.0f, 0.55f, 0.0f, 2.5f, 2.5f) == 1);
    for (uint32_t t = 1; t <= 1200; ++t) {
        float sag_vm = 7.45f - 0.0005f * (float)(abs(out.inner_out.pwm_l) + abs(out.inner_out.pwm_r)) * 0.5f;
        VMComp_Update(&vm, sag_vm, t);
        float v_meas = 0.5f * (plant.pps_l_ema + plant.pps_r_ema) * 0.000397079f;
        MProf_Step(&mp, CntL(&plant), CntR(&plant), v_meas, plant.yaw_rad, plant.w_rad_s, &vm, t, 0.001f, &out);
        if (out.status == MPROF_STATUS_DONE) break;
        Plant_Step(&plant, out.inner_out.pwm_l, out.inner_out.pwm_r, sag_vm, 0, 0.001f);
    }
    assert(out.status == MPROF_STATUS_DONE);
    assert(fabsf(plant.x_m - 0.180f) < 0.0025f);        /* < 2.5 mm distance accuracy */
    assert(fabsf(plant.y_m) < 0.003f);                  /* < 3.0 mm lateral drift despite 7% motor mismatch */
    assert(fabsf(plant.yaw_rad) < (1.0f * PI / 180.0f));/* < 1.0 deg final heading error */

    /* 2. Closed-Loop Reverse Straight (-180 mm) */
    Plant_Reset(&plant);
    memset(&out, 0, sizeof(out));
    assert(MProf_StartStraight(&mp, 0, 0, 0.0f, -0.180f, 0.0f, 0.50f, 0.0f, 2.5f, 2.5f) == 1);
    for (uint32_t t = 1; t <= 1200; ++t) {
        VMComp_Update(&vm, 7.30f, t);
        float v_meas = 0.5f * (plant.pps_l_ema + plant.pps_r_ema) * 0.000397079f;
        MProf_Step(&mp, CntL(&plant), CntR(&plant), v_meas, plant.yaw_rad, plant.w_rad_s, &vm, t, 0.001f, &out);
        if (out.status == MPROF_STATUS_DONE) break;
        Plant_Step(&plant, out.inner_out.pwm_l, out.inner_out.pwm_r, 7.30f, 0, 0.001f);
    }
    assert(out.status == MPROF_STATUS_DONE);
    assert(fabsf(plant.x_m + 0.180f) < 0.0025f);
    assert(fabsf(plant.yaw_rad) < (1.0f * PI / 180.0f));

    /* 3. Closed-Loop Pivot +90 deg CCW and -180 deg CW (unwrapped > +-180 safe!) */
    Plant_Reset(&plant);
    memset(&out, 0, sizeof(out));
    assert(MProf_StartPivot(&mp, 0, 0, 0.0f, 0.5f * PI, 9.5f, 38.0f, 38.0f) == 1);
    for (uint32_t t = 1; t <= 1000; ++t) {
        VMComp_Update(&vm, 7.35f, t);
        float v_meas = 0.5f * (plant.pps_l_ema + plant.pps_r_ema) * 0.000397079f;
        MProf_Step(&mp, CntL(&plant), CntR(&plant), v_meas, plant.yaw_rad, plant.w_rad_s, &vm, t, 0.001f, &out);
        if (out.status == MPROF_STATUS_DONE) break;
        Plant_Step(&plant, out.inner_out.pwm_l, out.inner_out.pwm_r, 7.35f, 0, 0.001f);
    }
    assert(out.status == MPROF_STATUS_DONE);
    assert(fabsf(mp.pose.theta_meas_rad - 0.5f * PI) < (1.0f * PI / 180.0f));
    assert(fabsf(mp.pose.s_meas_m) < 0.003f); /* Anti-creep longitudinal lock */

    Plant_Reset(&plant);
    memset(&out, 0, sizeof(out));
    assert(MProf_StartPivot(&mp, 0, 0, 0.0f, -PI, 10.0f, 40.0f, 40.0f) == 1);
    for (uint32_t t = 1; t <= 1100; ++t) {
        VMComp_Update(&vm, 7.35f, t);
        float v_meas = 0.5f * (plant.pps_l_ema + plant.pps_r_ema) * 0.000397079f;
        MProf_Step(&mp, CntL(&plant), CntR(&plant), v_meas, plant.yaw_rad, plant.w_rad_s, &vm, t, 0.001f, &out);
        if (out.status == MPROF_STATUS_DONE) break;
        Plant_Step(&plant, out.inner_out.pwm_l, out.inner_out.pwm_r, 7.35f, 0, 0.001f);
    }
    assert(out.status == MPROF_STATUS_DONE);
    assert(fabsf(mp.pose.theta_meas_rad + PI) < (1.2f * PI / 180.0f));

    /* 4. Closed-Loop Slalom 90 deg Arc (Kanayama 2D tracking + friction circle) */
    Plant_Reset(&plant);
    memset(&out, 0, sizeof(out));
    assert(MProf_StartArc(&mp, 0, 0, 0.0f, 0.025f, 0.5f * PI, 0.090f, 0.040f, 0.50f, 2.5f, 1U) == 1);
    for (uint32_t t = 1; t <= 1200; ++t) {
        VMComp_Update(&vm, 7.25f, t);
        float v_meas = 0.5f * (plant.pps_l_ema + plant.pps_r_ema) * 0.000397079f;
        MProf_Step(&mp, CntL(&plant), CntR(&plant), v_meas, plant.yaw_rad, plant.w_rad_s, &vm, t, 0.001f, &out);
        if (out.status == MPROF_STATUS_DONE) break;
        Plant_Step(&plant, out.inner_out.pwm_l, out.inner_out.pwm_r, 7.25f, 0, 0.001f);
    }
    assert(out.status == MPROF_STATUS_DONE);
    assert(fabsf(out.e_along_m) < 0.004f);
    assert(fabsf(out.e_lat_m) < 0.005f);
    assert(fabsf(mp.pose.theta_meas_rad - 0.5f * PI) < (1.5f * PI / 180.0f));

    /* 5. Type6-style Stall / Crash Watchdog trips cleanly when blocked */
    Plant_Reset(&plant);
    memset(&out, 0, sizeof(out));
    assert(MProf_StartStraight(&mp, 0, 0, 0.0f, 0.360f, 0.0f, 0.70f, 0.0f, 3.0f, 3.0f) == 1);
    for (uint32_t t = 1; t <= 400; ++t) {
        VMComp_Update(&vm, 7.30f, t);
        MProf_Step(&mp, 0, 0, 0.0f, 0.0f, 0.0f, &vm, t, 0.001f, &out);
        if (out.status == MPROF_STATUS_FAULT_STALL) break;
    }
    assert(out.status == MPROF_STATUS_FAULT_STALL);
    assert(out.inner_out.pwm_l == 0 && out.inner_out.pwm_r == 0);

    printf("PASS motion_profile_native_test\n");
    return 0;
}
"""


def main() -> int:
    gcc = shutil.which("gcc")
    if not gcc:
        print("ERROR: gcc not found in PATH")
        return 2
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "test_mprof.c"
        exe = Path(tmp) / "test_mprof.exe"
        src.write_text(HARNESS, encoding="utf-8")
        cmd = [
            gcc, "-std=c11", "-Wall", "-Wextra", "-Werror",
            f"-I{ROOT / 'include'}",
            str(src),
            str(ROOT / "src" / "motion_profile_ctrl.c"),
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
