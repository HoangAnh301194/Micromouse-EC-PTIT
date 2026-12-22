#!/usr/bin/env python3
"""Phase 2 Floor System Identification: J_eq, kS, kV, kA (loaded) & SHORT_BRAKE validation.

Fits Output-Error grey-box ODE directly on raw 1 kHz encoder counts (no EMA lag):
  Powered:     dw/dt = a*u - b*w - c*sgn(w),   u = (pwm/1000) * V_M
  Hi-Z Coast:  dw/dt = -p*w - q*sgn(w)
  SHORT_BRAKE: dw/dt = -b_brk*w - c_brk*sgn(w)  (ideal: b_brk=b, c_brk=c)

Compares directly against no-load Motor Physics Model v1.0 parameters.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from motor_physics_model_v1 import load_default_params


def lm_least_squares(res_fn, x0, lo, hi, max_iter=35, eps=1e-4):
    """Bounded Levenberg-Marquardt solver in pure numpy."""
    x = np.array(x0, dtype=float)
    lo = np.array(lo, dtype=float)
    hi = np.array(hi, dtype=float)
    r = res_fn(x)
    cost = float(np.dot(r, r))
    lam = 1e-2
    for _ in range(max_iter):
        n = len(x)
        J = np.empty((len(r), n), dtype=float)
        for j in range(n):
            dx = max(eps, abs(x[j]) * eps)
            xp = x.copy()
            xp[j] = min(hi[j], xp[j] + dx)
            step = xp[j] - x[j]
            if step <= 0:
                xm = x.copy()
                xm[j] = max(lo[j], xm[j] - dx)
                J[:, j] = (r - res_fn(xm)) / (x[j] - xm[j])
            else:
                J[:, j] = (res_fn(xp) - r) / step
        JTJ = J.T @ J
        g = J.T @ r
        diag = np.maximum(np.diag(JTJ), 1e-6)
        improved = False
        for _ in range(8):
            try:
                delta = -np.linalg.solve(JTJ + lam * np.diag(diag), g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            xn = np.clip(x + delta, lo, hi)
            if np.linalg.norm(xn - x) < 1e-6:
                return x, r
            rn = res_fn(xn)
            cost_n = float(np.dot(rn, rn))
            if cost_n < cost:
                x, r, cost = xn, rn, cost_n
                lam = max(lam * 0.3, 1e-7)
                improved = True
                break
            lam = min(lam * 5.0, 1e8)
        if not improved:
            break
    return x, r

DATA_DIR = Path("results/floor_sysid_1khz_20261223")
CPR = 269.0
RAD_PER_COUNT = (2.0 * math.pi) / CPR


def load_run(name: str) -> dict[str, np.ndarray]:
    path = DATA_DIR / f"{name}.csv"
    rows = list(csv.DictReader(path.open("r", encoding="utf-8")))
    return {k: np.array([float(r[k]) for r in rows], dtype=float) for k in rows[0].keys()}


def detect_cutoff_ms(name: str) -> int:
    summary = json.loads((DATA_DIR / "summary.json").read_text(encoding="utf-8"))
    for s in summary:
        if s["id"] == name:
            return int(s["cmd"].rstrip(";").split(",")[4])
    raise KeyError(name)


def build_grid(data: dict[str, np.ndarray], side: str, cutoff_ms: int, kind: str):
    """Interpolate irregular 1ms-ish telemetry onto an exact 1 ms grid."""
    t_raw = data["t_ms"]
    t_end = int(t_raw[-1])
    t = np.arange(1, t_end + 1, dtype=float)
    sk = side.lower()
    cnt = np.interp(t, t_raw, data[f"cnt_{sk}"])
    pwm = np.interp(t, t_raw, data[f"pwm_{sk}"])
    vm = np.interp(t, t_raw, data["vbat_mv"]) / 1000.0
    u = (pwm / 1000.0) * vm
    # Exact state mask: powered vs coast vs short_brake
    is_cut = t > cutoff_ms
    if kind == "COAST":
        state = np.where(is_cut, 1, 0)  # 0=powered, 1=hiz_coast, 2=short_brake
    else:
        state = np.where(is_cut, 2, 0)
    # Zero out u when cut
    u = np.where(is_cut, 0.0, u)
    # Initial omega from first 10 ms diff if starting mid-run (usually 0)
    return t, cnt * RAD_PER_COUNT, u, state, vm, pwm


def simulate_ode(
    t: np.ndarray,
    theta0: float,
    w0: float,
    u: np.ndarray,
    state: np.ndarray,
    a: float,
    b: float,
    c: float,
    p: float,
    q: float,
    b_brk: float | None = None,
    c_brk: float | None = None,
    dt: float = 0.001,
) -> tuple[np.ndarray, np.ndarray]:
    if b_brk is None:
        b_brk = b
    if c_brk is None:
        c_brk = c
    n = len(t)
    th = np.empty(n, dtype=float)
    om = np.empty(n, dtype=float)
    x_th = float(theta0)
    x_w = float(w0)
    sub = 4
    h = dt / sub
    for i in range(n):
        th[i] = x_th
        om[i] = x_w
        st = int(state[i])
        ui = float(u[i])
        for _ in range(sub):
            if st == 0:
                # Powered (with simple static threshold guard near 0)
                if abs(x_w) < 0.05 and abs(a * ui) <= c:
                    dw = 0.0
                    x_w = 0.0
                else:
                    sgn = 1.0 if x_w > 0 else (-1.0 if x_w < 0 else (1.0 if ui > 0 else -1.0))
                    dw = a * ui - b * x_w - c * sgn
            elif st == 1:
                # Hi-Z Coast
                if abs(x_w) < 0.05:
                    dw = 0.0
                    x_w = 0.0
                else:
                    sgn = 1.0 if x_w > 0 else -1.0
                    dw = -p * x_w - q * sgn
            else:
                # SHORT_BRAKE
                if abs(x_w) < 0.05:
                    dw = 0.0
                    x_w = 0.0
                else:
                    sgn = 1.0 if x_w > 0 else -1.0
                    dw = -b_brk * x_w - c_brk * sgn
            w_next = x_w + h * dw
            if st != 0 and x_w * w_next <= 0.0:
                x_w = 0.0
            else:
                x_w = w_next
            x_th += h * x_w
    return th, om


def fit_side(side: str, coast_names: list[str], powered_names: list[str], brake_names: list[str]):
    # 1) Fit Coast (p, q) on cut segment of coast_names
    coast_segs = []
    for name in coast_names:
        cut = detect_cutoff_ms(name)
        data = load_run(name)
        t, th, u, state, vm, pwm = build_grid(data, side, cut, "COAST")
        idx = np.where(t >= cut + 2)[0]
        if len(idx) < 50:
            continue
        t_seg = t[idx] - t[idx[0]]
        th_seg = th[idx]
        # Estimate initial angular velocity from linear fit of first 25 ms
        k_fit = min(25, len(idx))
        w0 = float(np.polyfit(t_seg[:k_fit] * 0.001, th_seg[:k_fit], 1)[0])
        coast_segs.append((name, t_seg, th_seg, w0))

    def res_coast(x):
        p, q = x
        out = []
        for _, t_seg, th_seg, w0 in coast_segs:
            st = np.ones(len(t_seg), dtype=int)
            u0 = np.zeros(len(t_seg))
            th_hat, _ = simulate_ode(t_seg, th_seg[0], w0, u0, st, 1.0, 1.0, 0.0, p, q)
            out.append((th_hat - th_seg) / RAD_PER_COUNT)
        return np.concatenate(out)

    x_c, r_c = lm_least_squares(res_coast, x0=[1.0, 40.0], lo=[0.0, 0.0], hi=[50.0, 500.0])
    p_hat, q_hat = [float(v) for v in x_c]
    c_rmse = float(np.sqrt(np.mean(r_c ** 2)))

    # 2) Fit Powered (a, b, c) with fixed (p, q) across powered_names (full trajectory including coast!)
    pow_runs = []
    for name in powered_names:
        cut = detect_cutoff_ms(name)
        data = load_run(name)
        kind = "SHORT_BRAKE" if "BRAKE" in name else "COAST"
        t, th, u, state, vm, pwm = build_grid(data, side, cut, kind)
        # Keep only powered segment if SHORT_BRAKE, keep full trajectory if COAST
        if kind == "SHORT_BRAKE":
            mask = t <= cut
            pow_runs.append((name, t[mask], th[mask], u[mask], state[mask]))
        else:
            pow_runs.append((name, t, th, u, state))

    def res_pow(x):
        a, b, c = x
        out = []
        for _, t, th, u, st in pow_runs:
            th_hat, _ = simulate_ode(t, th[0], 0.0, u, st, a, b, c, p_hat, q_hat)
            out.append((th_hat - th) / RAD_PER_COUNT)
        return np.concatenate(out)

    x_p, r_p = lm_least_squares(res_pow, x0=[150.0, 5.0, 35.0], lo=[10.0, 0.1, 0.0], hi=[1000.0, 100.0, 500.0])
    a_hat, b_hat, c_hat = [float(v) for v in x_p]
    p_rmse = float(np.sqrt(np.mean(r_p ** 2)))

    # 3) Evaluate SHORT_BRAKE: compare ideal (b_hat, c_hat) vs fitted b_brk
    brake_segs = []
    for name in brake_names:
        cut = detect_cutoff_ms(name)
        data = load_run(name)
        t, th, u, state, vm, pwm = build_grid(data, side, cut, "SHORT_BRAKE")
        idx = np.where(t >= cut + 2)[0]
        if len(idx) < 50:
            continue
        t_seg = t[idx] - t[idx[0]]
        th_seg = th[idx]
        k_fit = min(20, len(idx))
        w0 = float(np.polyfit(t_seg[:k_fit] * 0.001, th_seg[:k_fit], 1)[0])
        brake_segs.append((name, t_seg, th_seg, w0))

    def res_brk_ideal():
        out = []
        per_run = {}
        for name, t_seg, th_seg, w0 in brake_segs:
            st = np.full(len(t_seg), 2, dtype=int)
            u0 = np.zeros(len(t_seg))
            th_hat, _ = simulate_ode(t_seg, th_seg[0], w0, u0, st, a_hat, b_hat, c_hat, p_hat, q_hat, b_hat, c_hat)
            err = (th_hat - th_seg) / RAD_PER_COUNT
            span = max(1.0, float(np.max(np.abs(th_seg - th_seg[0])) / RAD_PER_COUNT))
            per_run[name] = {
                "rmse_cnt": round(float(np.sqrt(np.mean(err ** 2))), 2),
                "nrmse_pct": round(100.0 * float(np.sqrt(np.mean(err ** 2))) / span, 2),
            }
            out.append(err)
        return float(np.sqrt(np.mean(np.concatenate(out) ** 2))), per_run

    def res_brk_fit(x):
        alpha_brk = x[0]  # scale on electrodynamic braking term (b - p)
        b_brk = p_hat + alpha_brk * (b_hat - p_hat)
        out = []
        for _, t_seg, th_seg, w0 in brake_segs:
            st = np.full(len(t_seg), 2, dtype=int)
            u0 = np.zeros(len(t_seg))
            th_hat, _ = simulate_ode(t_seg, th_seg[0], w0, u0, st, a_hat, b_hat, c_hat, p_hat, q_hat, b_brk, c_hat)
            out.append((th_hat - th_seg) / RAD_PER_COUNT)
        return np.concatenate(out)

    ideal_brk_rmse, ideal_brk_runs = res_brk_ideal()
    x_b, r_b = lm_least_squares(res_brk_fit, x0=[0.8], lo=[0.05], hi=[2.5])
    alpha_brk = float(x_b[0])
    fit_brk_rmse = float(np.sqrt(np.mean(r_b ** 2)))

    # 4) Derive physical parameters using no-load Ke/Kt & R from canonical v1.0
    nl = load_default_params(side)  # type: ignore[arg-type]
    R = nl.R_ohm
    Kt = nl.Kt_Nm_A
    J_eq = Kt / (R * a_hat)
    B_eff = p_hat * J_eq
    tau_c_pow = c_hat * J_eq
    tau_c_coast = q_hat * J_eq
    kS = c_hat / a_hat
    kV = b_hat / a_hat
    kA = 1.0 / a_hat

    # Also compute per-run validation error across ALL runs (including high-slip 800/1000 FWD)
    all_val = {}
    all_names = sorted(p.stem for p in DATA_DIR.glob("FL_*.csv"))
    for name in all_names:
        cut = detect_cutoff_ms(name)
        data = load_run(name)
        kind = "SHORT_BRAKE" if "BRAKE" in name else "COAST"
        t, th, u, state, vm, pwm = build_grid(data, side, cut, kind)
        b_brk = p_hat + alpha_brk * (b_hat - p_hat)
        th_hat, _ = simulate_ode(t, th[0], 0.0, u, state, a_hat, b_hat, c_hat, p_hat, q_hat, b_brk, c_hat)
        err = (th_hat - th) / RAD_PER_COUNT
        span = max(1.0, float(np.max(np.abs(th - th[0])) / RAD_PER_COUNT))
        all_val[name] = {
            "rmse_cnt": round(float(np.sqrt(np.mean(err ** 2))), 2),
            "nrmse_pct": round(100.0 * float(np.sqrt(np.mean(err ** 2))) / span, 2),
        }

    # Implied robot mass M from J_eq - J_0 = 0.5 * M * r^2 (straight-line no-slip approx)
    r_m = (nl.wheel_diameter_mm / 1000.0) / 2.0
    m_implied_g = 1000.0 * 2.0 * (J_eq - nl.J0_kg_m2) / (r_m ** 2)

    return {
        "side": side,
        "a_eff": round(a_hat, 3),
        "b_eff": round(b_hat, 3),
        "c_eff": round(c_hat, 3),
        "p_eff": round(p_hat, 3),
        "q_eff": round(q_hat, 3),
        "coast_rmse_cnt": round(c_rmse, 2),
        "powered_rmse_cnt": round(p_rmse, 2),
        "kS_V": round(kS, 4),
        "kV_V_s_rad": round(kV, 5),
        "kA_V_s2_rad": round(kA, 5),
        "J_eq_kg_m2": round(J_eq, 8),
        "J_ratio_vs_noload": round(J_eq / nl.J0_kg_m2, 2),
        "implied_mass_g": round(m_implied_g, 1),
        "B_eff_Nm_s_rad": round(B_eff, 8),
        "tau_c_powered_mNm": round(tau_c_pow * 1000.0, 3),
        "tau_c_coast_mNm": round(tau_c_coast * 1000.0, 3),
        "short_brake": {
            "ideal_rmse_cnt": round(ideal_brk_rmse, 2),
            "ideal_per_run": ideal_brk_runs,
            "alpha_brk_fit": round(alpha_brk, 3),
            "fit_rmse_cnt": round(fit_brk_rmse, 2),
            "R_eff_ohm_implied": round(R / max(alpha_brk, 1e-6), 2),
        },
        "noload_ref": {
            "a": round(nl.a, 2),
            "b": round(nl.b, 3),
            "c": round(nl.c, 2),
            "p": round(nl.p, 3),
            "q": round(nl.q, 2),
            "kS_V": round(nl.kS_V, 4),
            "kV_V_s_rad": round(nl.kV_V_s_rad, 5),
            "kA_V_s2_rad": round(nl.kA_V_s2_rad, 5),
            "J0_kg_m2": round(nl.J0_kg_m2, 8),
        },
        "validation_all": all_val,
    }


def main() -> int:
    coast_fit = [
        "FL_COAST_250_FWD",
        "FL_COAST_250_REV",
        "FL_COAST_350_FWD",
        "FL_COAST_350_SHORT_FWD",
        "FL_COAST_350_SHORT_REV",
    ]
    powered_fit = [
        "FL_COAST_250_FWD",
        "FL_COAST_250_REV",
        "FL_COAST_350_FWD",
        "FL_COAST_350_SHORT_FWD",
        "FL_COAST_350_SHORT_REV",
        "FL_BRAKE_350_STEP_FWD",
        "FL_BRAKE_350_STEP_REV",
        "FL_BRAKE_600_STEP_FWD",
        "FL_BRAKE_600_STEP_REV",
    ]
    brake_fit = [
        "FL_BRAKE_350_STEP_FWD",
        "FL_BRAKE_350_STEP_REV",
        "FL_BRAKE_600_STEP_FWD",
        "FL_BRAKE_600_STEP_REV",
        "FL_BRAKE_800_STEP_REV",
    ]

    report = {
        "fit_sets": {"coast": coast_fit, "powered": powered_fit, "brake": brake_fit},
        "motors": {
            "L": fit_side("L", coast_fit, powered_fit, brake_fit),
            "R": fit_side("R", coast_fit, powered_fit, brake_fit),
        },
    }
    out_path = DATA_DIR / "floor_fit_report.json"
    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    for side in ("L", "R"):
        m = report["motors"][side]
        nl = m["noload_ref"]
        print(f"=== Motor {side} (Loaded Floor vs No-Load v1.0) ===")
        print(f"  a:  {m['a_eff']:8.2f}  (no-load {nl['a']:7.2f})")
        print(f"  b:  {m['b_eff']:8.3f}  (no-load {nl['b']:7.3f})")
        print(f"  c:  {m['c_eff']:8.2f}  (no-load {nl['c']:7.2f})")
        print(f"  p:  {m['p_eff']:8.3f}  (no-load {nl['p']:7.3f})")
        print(f"  q:  {m['q_eff']:8.2f}  (no-load {nl['q']:7.2f})")
        print(f"  kS: {m['kS_V']:8.4f} V       (no-load {nl['kS_V']:.4f} V)")
        print(f"  kV: {m['kV_V_s_rad']:8.5f} V*s/rad (no-load {nl['kV_V_s_rad']:.5f})")
        print(f"  kA: {m['kA_V_s2_rad']:8.5f} V*s2/rad(no-load {nl['kA_V_s2_rad']:.5f})")
        print(f"  J_eq: {m['J_eq_kg_m2']:.3e} kg*m2 ({m['J_ratio_vs_noload']}x no-load, implied mass ≈ {m['implied_mass_g']} g)")
        print(f"  tau_c: powered={m['tau_c_powered_mNm']:.3f} mNm | coast={m['tau_c_coast_mNm']:.3f} mNm")
        print(f"  Fit RMSE: coast={m['coast_rmse_cnt']} cnt | powered={m['powered_rmse_cnt']} cnt")
        sb = m["short_brake"]
        print(f"  SHORT_BRAKE: ideal RMSE={sb['ideal_rmse_cnt']} cnt -> alpha_brk={sb['alpha_brk_fit']} (R_eff≈{sb['R_eff_ohm_implied']} Ω, RMSE={sb['fit_rmse_cnt']} cnt)")
        print("  Validation (all 13 runs):")
        for k, v in m["validation_all"].items():
            print(f"    {k:24s}: RMSE={v['rmse_cnt']:6.2f} cnt ({v['nrmse_pct']:5.2f}%)")
        print()
    print(f"Saved: {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
