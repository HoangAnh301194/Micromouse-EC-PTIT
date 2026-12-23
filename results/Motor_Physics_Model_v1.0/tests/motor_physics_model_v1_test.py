#!/usr/bin/env python3
"""Comprehensive regression test for Motor Physics Model v1.0 (Tasks 1-4 & 6)."""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from motor_physics_model_v1 import (
    MotorParams,
    MotorPhysicsModelV1,
    TB6612DriverModel,
)


def test_parameter_consistency() -> None:
    pl = MotorParams.from_json("L")
    pr = MotorParams.from_json("R")
    assert abs(pl.gear_ratio_encoder - 269.0 / 28.0) < 1e-9
    assert abs(pl.Ke_V_s_rad - (pl.b - pl.p) / pl.a) < 1e-12
    assert abs(pl.J0_kg_m2 - pl.Kt_Nm_A / (pl.R_ohm * pl.a)) < 1e-15
    assert abs(pl.tau_c_powered_Nm - pl.c * pl.J0_kg_m2) < 1e-15
    assert abs(pl.tau_c_coast_Nm - pl.q * pl.J0_kg_m2) < 1e-15
    assert abs(pl.tau_c_powered_Nm - pr.tau_c_powered_Nm) > 1e-5  # L/R differ slightly
    assert abs(pl.kS_V - pl.c / pl.a) < 1e-12
    assert abs(pl.kV_V_s_rad - pl.b / pl.a) < 1e-12
    assert abs(pl.kA_V_s2_rad - 1.0 / pl.a) < 1e-12
    assert pl.loaded_validated is False
    assert pl.short_brake_validated is False


def test_driver_model_audit() -> None:
    # 1. Zero command stays Hi-Z
    drv = TB6612DriverModel(rise_rate=20, fall_rate=30, reverse_gap_ms=30)
    for _ in range(5):
        a, st = drv.step_1ms(0)
        assert a == 0 and st == "HIZ_COAST"

    # 2. 1-ms startup guard (was_stopped -> HIZ_COAST on first tick, then POWERED) + 20/ms slew
    seq = [drv.step_1ms(100) for _ in range(5)]
    assert seq[0] == (20, "HIZ_COAST"), f"Startup guard failed: {seq[0]}"
    assert seq[1:] == [(40, "POWERED"), (60, "POWERED"), (80, "POWERED"), (100, "POWERED")], seq

    # 3. Direct reversal -> ramps down by fall_rate=30 then 30 ms Hi-Z dead-time
    hiz_ticks = 0
    for _ in range(45):
        a, st = drv.step_1ms(-100)
        if st == "HIZ_COAST":
            # Distinguish reversal gap (a==0) vs startup guard after gap (a==-20)
            if a == 0:
                hiz_ticks += 1
    assert hiz_ticks == 30, f"Expected 30 ms direct reversal gap, got {hiz_ticks}"

    # 4. Forward -> Zero -> Reverse sequence preserves 30 ms Hi-Z guard
    drv.reset()
    for _ in range(3):
        drv.step_1ms(60)  # 20, 40, 60
    for _ in range(2):
        drv.step_1ms(0)   # 30, 0 (sets gap_remaining=29)
    gap_zeros = 0
    for _ in range(35):
        a, st = drv.step_1ms(-60)
        if a == 0 and st == "HIZ_COAST":
            gap_zeros += 1
    assert gap_zeros == 30, f"Expected 30 zero ticks before reverse startup, got {gap_zeros}"

    # 5. Stop -> Restart (same direction vs opposite direction)
    drv.reset()
    for _ in range(4):
        drv.step_1ms(80)
    a_stop, st_stop = drv.stop_hiz()
    assert (a_stop, st_stop) == (0, "HIZ_COAST")
    # Immediate opposite restart must wait full 30 ms
    zeros = sum(1 for _ in range(35) if drv.step_1ms(-80)[0] == 0)
    assert zeros == 30, f"Expected 30 ms gap after stop->reverse, got {zeros}"

    # 6. Short Brake + 2-ms release guard
    drv.reset()
    a_b, st_b = drv.short_brake()
    assert (a_b, st_b) == (0, "SHORT_BRAKE")
    rel1 = drv.step_1ms(100)
    rel2 = drv.step_1ms(100)
    assert rel1 == (0, "HIZ_COAST") and rel2 == (0, "HIZ_COAST"), (rel1, rel2)


def test_static_friction_and_hysteresis() -> None:
    # From rest at VM=7.72V: 30, 50, 75, 100 permille MUST remain 0 PPS; 125, 150 break away
    for pwm, expect_move in ((30, False), (50, False), (75, False), (100, False), (125, True), (150, True)):
        for side in ("L", "R"):
            m = MotorPhysicsModelV1(side=side)
            for _ in range(200):
                out = m.step(0.001, pwm, 7.72)
            if expect_move:
                assert not out["is_sticking"] and out["pps"] > 700.0, (side, pwm, out)
            else:
                assert out["is_sticking"] and out["pps"] == 0.0, (side, pwm, out)

    # Hysteresis: drive at 200 permille first, then drop to 75 permille (0.579V > kS=0.234V): keeps spinning!
    m = MotorPhysicsModelV1(side="L")
    for _ in range(200):
        m.step(0.001, 200, 7.72)
    for _ in range(200):
        out = m.step(0.001, 75, 7.72)
    assert not out["is_sticking"] and out["omega_rad_s"] > 5.0, out


def test_synthetic_external_load() -> None:
    pr = MotorParams.from_json("L")
    # 1. Resisting load slows steady state to exact analytical (a*u - c - tau_ext/J0) / b
    tau_res = 0.001  # 1 mN*m resisting
    m = MotorPhysicsModelV1(pr)
    u_const = 0.5 * 7.85
    for _ in range(500):
        out = m.step(0.001, 500, 7.85, driver_state="POWERED", external_load_torque_Nm=tau_res)
    w_exact = (pr.a * u_const - pr.c - tau_res / pr.J0_kg_m2) / pr.b
    assert abs(out["omega_rad_s"] - w_exact) < 0.05, (out["omega_rad_s"], w_exact)

    # 2. Assisting load increases steady state accurately
    tau_ast = -0.0005  # -0.5 mN*m assisting
    m = MotorPhysicsModelV1(pr)
    for _ in range(500):
        out = m.step(0.001, 500, 7.85, driver_state="POWERED", external_load_torque_Nm=tau_ast)
    w_exact_ast = (pr.a * u_const - pr.c - tau_ast / pr.J0_kg_m2) / pr.b
    assert abs(out["omega_rad_s"] - w_exact_ast) < 0.05

    # 3. Time-varying load transitions smoothly
    m = MotorPhysicsModelV1(pr)
    for ms in range(800):
        load = 0.0008 if 300 <= ms < 550 else 0.0
        out = m.step(0.001, 600, 7.85, driver_state="POWERED", external_load_torque_Nm=load)
    w_free = (pr.a * (0.6 * 7.85) - pr.c) / pr.b
    assert abs(out["omega_rad_s"] - w_free) < 1.0

    # 4. External torque on stationary Hi-Z wheel: below tau_static locks, above tau_static breaks STICK
    m_sub = MotorPhysicsModelV1(pr)
    for _ in range(100):
        o_sub = m_sub.step(0.001, 0, 7.85, driver_state="HIZ_COAST", external_load_torque_Nm=0.0010)
    assert o_sub["is_sticking"] and o_sub["omega_rad_s"] == 0.0

    m_brk = MotorPhysicsModelV1(pr)
    for _ in range(100):
        o_brk = m_brk.step(0.001, 0, 7.85, driver_state="HIZ_COAST", external_load_torque_Nm=0.0040)
    assert not o_brk["is_sticking"] and o_brk["omega_rad_s"] < -20.0, o_brk

    # 5. Inverse feedforward with external load drives steady state accurately to omega_d
    w_d = 100.0
    v_ff = pr.feedforward_voltage(w_d, alpha_ref=0.0, external_load_torque_Nm=0.0012)
    pwm_ff = (v_ff / 7.85) * 1000.0
    m_ff = MotorPhysicsModelV1(pr)
    for _ in range(500):
        o_ff = m_ff.step(0.001, pwm_ff, 7.85, driver_state="POWERED", external_load_torque_Nm=0.0012)
    assert abs(o_ff["omega_rad_s"] - w_d) < 0.2, (o_ff["omega_rad_s"], w_d)


def test_real_data_parity() -> None:
    p_l = MotorParams.from_json("L")
    for fname, max_nrmse in (
        ("T2_SLEW20_STEP_COAST.csv", 1.0),
        ("T3_INSTANT_REVERSAL.csv", 1.0),
        ("T4_PID_TRANSITION.csv", 1.2),
    ):
        csv_path = ROOT / "results/vm_1khz_debug_20261216" / fname
        rows = list(csv.DictReader(csv_path.open(encoding="utf-8")))
        m = MotorPhysicsModelV1(p_l)
        pps_pred, pps_meas = [], []
        for r in rows:
            out = m.step(0.001, float(r["pwm_l"]), float(r["vbat_mv"]) / 1000.0)
            pps_pred.append(float(out["pps_ema"]))
            pps_meas.append(float(r["pps_l"]))
        pred = np.array(pps_pred)
        meas = np.array(pps_meas)
        nrmse = 100.0 * float(np.sqrt(np.mean((meas - pred) ** 2))) / float(meas.max() - meas.min())
        assert nrmse < max_nrmse, f"{fname} NRMSE={nrmse:.3f}% >= {max_nrmse}%"


def main() -> int:
    test_parameter_consistency()
    test_driver_model_audit()
    test_static_friction_and_hysteresis()
    test_synthetic_external_load()
    test_real_data_parity()
    print("motor_physics_model_v1_test: ALL SUITES PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
