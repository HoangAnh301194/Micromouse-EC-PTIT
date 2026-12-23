#!/usr/bin/env python3
"""Synthetic unit test for physics-based motor system identification (SYNTHETIC DATA ONLY)."""
from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from motor_system_identification import (
    RunData,
    TS_DEFAULT,
    fit_coast_side,
    fit_powered_side,
    reconstruct_physical_params,
    savgol_smooth,
    simulate_hybrid,
    window_velocity,
)


def make_synthetic_run(
    name: str,
    pwm_fn,
    a_true: float,
    b_true: float,
    c_true: float,
    p_true: float,
    q_true: float,
    cpr: int = 269,
) -> RunData:
    n = 1200
    t_ms = np.arange(1, n + 1, dtype=int)
    t_s = (t_ms - 1) * TS_DEFAULT
    pwm = np.array([pwm_fn(int(tm)) for tm in t_ms], dtype=float)
    vbat_mv = np.full(n, 7850.0, dtype=float)
    vbat_v = vbat_mv / 1000.0
    u = (pwm / 1000.0) * vbat_v
    state = (np.abs(pwm) > 0).astype(int)

    th_true, w_true, w_ema_true = simulate_hybrid(
        t_s, u, state, a_true, b_true, c_true, p_true, q_true, model_type="M3"
    )
    rad_per_cnt = (2.0 * math.pi) / cpr
    cnt = np.round(th_true / rad_per_cnt).astype(float)
    theta = cnt * rad_per_cnt
    dl = np.diff(cnt, prepend=cnt[0])
    w_raw = (dl / TS_DEFAULT) * rad_per_cnt
    w_sg = savgol_smooth(window_velocity(cnt, TS_DEFAULT, 11), window=15, poly=2) * rad_per_cnt
    pps = w_ema_true / rad_per_cnt

    return RunData(
        name=name, group="SYNTHETIC", path=Path(f"{name}.csv"),
        t_ms=t_ms, t_s=t_s,
        pwm_l=pwm, pwm_r=pwm, ref_l=pwm, ref_r=pwm,
        pps_l=pps, pps_r=pps, cnt_l=cnt, cnt_r=cnt,
        vbat_mv=vbat_mv, vbat_v=vbat_v,
        u_l=u, u_r=u, theta_l=theta, theta_r=theta,
        omega_ema_l=w_ema_true, omega_ema_r=w_ema_true,
        omega_raw_l=w_raw, omega_raw_r=w_raw,
        omega_sg_l=w_sg, omega_sg_r=w_sg,
        state_l=state, state_r=state,
    )


def main() -> int:
    a_t, b_t, c_t, p_t, q_t = 600.0, 20.0, 120.0, 2.2, 85.0
    t1 = make_synthetic_run(
        "T1_SYNTH", lambda tm: 1000 if 2 <= tm <= 600 else 0, a_t, b_t, c_t, p_t, q_t
    )
    t2 = make_synthetic_run(
        "T2_SYNTH",
        lambda tm: (min(1000, (tm - 1) * 20) if 2 <= tm <= 600 else 0),
        a_t, b_t, c_t, p_t, q_t,
    )

    coast = fit_coast_side([t1, t2], "L", "cv")
    assert abs(coast["p"] - p_t) / p_t < 0.05, f"Coast p mismatch: {coast['p']} vs {p_t}"
    assert abs(coast["q"] - q_t) / q_t < 0.05, f"Coast q mismatch: {coast['q']} vs {q_t}"

    powered = fit_powered_side([t1, t2], "L", coast["p"], coast["q"], mode="unconstrained", R=12.2)
    assert abs(powered["a"] - a_t) / a_t < 0.03, f"Powered a mismatch: {powered['a']} vs {a_t}"
    assert abs(powered["b"] - b_t) / b_t < 0.03, f"Powered b mismatch: {powered['b']} vs {b_t}"
    assert abs(powered["c"] - c_t) / c_t < 0.15, f"Powered c mismatch: {powered['c']} vs {c_t}"

    phys = reconstruct_physical_params(powered["a"], powered["b"], powered["c"], coast["p"], coast["q"], 12.2, 269)
    assert phys["Ke_V_s_rad"] > 0 and phys["J_kg_m2"] > 0 and phys["kA_V_s2_rad"] > 0
    print(f"motor_system_id_test: PASS (SYNTHETIC) — a={powered['a']:.2f} b={powered['b']:.2f} p={coast['p']:.3f} q={coast['q']:.2f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
