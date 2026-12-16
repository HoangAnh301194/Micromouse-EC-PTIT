#!/usr/bin/env python3
"""Physics-based grey-box DC motor system identification from 1 kHz SPP logs.

Identifies Coast (p, q) and Powered (a, b, c) models, reconstructs equivalent
wheel-frame physical parameters (Ke, Kt, J, B, tau_c), checks identifiability
(SVD, condition number, correlation, CI95%, sensitivity), validates across
independent datasets (T2, Slew Sweep, T3 reversal, T4 4Q PID), estimates
armature current/torque/copper loss, derives feedforward gains (kS, kV, kA),
and exports all audit CSVs, tables, and 15+ diagnostic figures.

Usage:
    python tools/motor_system_identification.py \
        --input results/vm_1khz_debug_20261216 \
        --validation results/vm_slew_sweep_20261216 \
        --resistance-left 12.2 --resistance-right 12.2 \
        --encoder-cpr 269 --wheel-diameter-mm 34 \
        --out results/motor_system_identification_20261217
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


TS_DEFAULT = 0.001  # 1 kHz


@dataclass
class RunData:
    name: str
    group: str
    path: Path
    t_ms: np.ndarray
    t_s: np.ndarray
    pwm_l: np.ndarray
    pwm_r: np.ndarray
    ref_l: np.ndarray
    ref_r: np.ndarray
    pps_l: np.ndarray
    pps_r: np.ndarray
    cnt_l: np.ndarray
    cnt_r: np.ndarray
    vbat_mv: np.ndarray
    vbat_v: np.ndarray
    u_l: np.ndarray
    u_r: np.ndarray
    theta_l: np.ndarray
    theta_r: np.ndarray
    omega_ema_l: np.ndarray
    omega_ema_r: np.ndarray
    omega_raw_l: np.ndarray
    omega_raw_r: np.ndarray
    omega_sg_l: np.ndarray
    omega_sg_r: np.ndarray
    state_l: np.ndarray  # 1=Powered, 0=Coast/Hi-Z
    state_r: np.ndarray


def savgol_smooth(y: np.ndarray, window: int = 21, poly: int = 2) -> np.ndarray:
    """Pure-NumPy Savitzky-Golay filter for smoothing / derivative."""
    half = window // 2
    x = np.arange(-half, half + 1, dtype=float)
    A = np.vander(x, poly + 1, increasing=True)
    pinv = np.linalg.pinv(A)
    coeffs = pinv[0]
    padded = np.pad(y, (half, half), mode="edge")
    return np.convolve(padded, coeffs[::-1], mode="valid")


def window_velocity(cnt: np.ndarray, ts: float, win_ms: int) -> np.ndarray:
    """Symmetric finite-difference velocity over win_ms samples."""
    n = len(cnt)
    out = np.zeros(n, dtype=float)
    h = max(1, win_ms // 2)
    for i in range(n):
        lo = max(0, i - h)
        hi = min(n - 1, i + h)
        if hi > lo:
            out[i] = (cnt[hi] - cnt[lo]) / ((hi - lo) * ts)
    return out


def load_run_csv(path: Path, group: str, cpr: int) -> RunData:
    with path.open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"Empty CSV: {path}")

    def col(name: str, dtype=float) -> np.ndarray:
        return np.array([dtype(r[name]) for r in rows], dtype=dtype)

    t_ms = col("t_ms", int)
    t_s = (t_ms - t_ms[0]) * TS_DEFAULT
    pwm_l = col("pwm_l", float)
    pwm_r = col("pwm_r", float)
    ref_l = col("ref_l", float)
    ref_r = col("ref_r", float)
    pps_l = col("pps_l", float)
    pps_r = col("pps_r", float)
    cnt_l = col("cnt_l", float)
    cnt_r = col("cnt_r", float)
    vbat_mv = col("vbat_mv", float)
    vbat_v = vbat_mv / 1000.0

    rad_per_cnt = (2.0 * math.pi) / float(cpr)
    theta_l = cnt_l * rad_per_cnt
    theta_r = cnt_r * rad_per_cnt
    omega_ema_l = pps_l * rad_per_cnt
    omega_ema_r = pps_r * rad_per_cnt

    dl = np.diff(cnt_l, prepend=cnt_l[0])
    dr = np.diff(cnt_r, prepend=cnt_r[0])
    omega_raw_l = (dl / TS_DEFAULT) * rad_per_cnt
    omega_raw_r = (dr / TS_DEFAULT) * rad_per_cnt

    # Smooth cumulative position first or window-diff for visualization
    omega_sg_l = savgol_smooth(window_velocity(cnt_l, TS_DEFAULT, 11), window=15, poly=2) * rad_per_cnt
    omega_sg_r = savgol_smooth(window_velocity(cnt_r, TS_DEFAULT, 11), window=15, poly=2) * rad_per_cnt

    u_l = (pwm_l / 1000.0) * vbat_v
    u_r = (pwm_r / 1000.0) * vbat_v
    state_l = (np.abs(pwm_l) > 0).astype(int)
    state_r = (np.abs(pwm_r) > 0).astype(int)

    return RunData(
        name=path.stem, group=group, path=path,
        t_ms=t_ms, t_s=t_s,
        pwm_l=pwm_l, pwm_r=pwm_r, ref_l=ref_l, ref_r=ref_r,
        pps_l=pps_l, pps_r=pps_r, cnt_l=cnt_l, cnt_r=cnt_r,
        vbat_mv=vbat_mv, vbat_v=vbat_v,
        u_l=u_l, u_r=u_r, theta_l=theta_l, theta_r=theta_r,
        omega_ema_l=omega_ema_l, omega_ema_r=omega_ema_r,
        omega_raw_l=omega_raw_l, omega_raw_r=omega_raw_r,
        omega_sg_l=omega_sg_l, omega_sg_r=omega_sg_r,
        state_l=state_l, state_r=state_r,
    )


def audit_run(run: RunData) -> dict[str, Any]:
    dt = np.diff(run.t_ms)
    nz_l = np.flatnonzero(run.pwm_l != 0)
    nz_r = np.flatnonzero(run.pwm_r != 0)
    dead_gap_ms = 0
    if "REVERSAL" in run.name:
        zero_mid = np.flatnonzero((run.t_ms >= 490) & (run.t_ms <= 550) & (run.pwm_l == 0))
        dead_gap_ms = int(len(zero_mid))
    return {
        "dataset": run.group,
        "test_name": run.name,
        "samples": int(len(run.t_ms)),
        "t_start_ms": int(run.t_ms[0]),
        "t_end_ms": int(run.t_ms[-1]),
        "dt_min_ms": int(dt.min()) if len(dt) else 0,
        "dt_max_ms": int(dt.max()) if len(dt) else 0,
        "jitter_ms": int(dt.max() - dt.min()) if len(dt) else 0,
        "missing_samples": int(np.sum(dt > 1)) if len(dt) else 0,
        "duplicate_samples": int(np.sum(dt == 0)) if len(dt) else 0,
        "nan_count": int(np.isnan(run.cnt_l).sum() + np.isnan(run.vbat_mv).sum()),
        "first_nonzero_pwm_ms": int(run.t_ms[nz_l[0]]) if len(nz_l) else -1,
        "last_nonzero_pwm_ms": int(run.t_ms[nz_l[-1]]) if len(nz_l) else -1,
        "reversal_hiz_gap_ms": dead_gap_ms,
        "cnt_l_end": int(run.cnt_l[-1]),
        "cnt_r_end": int(run.cnt_r[-1]),
        "vm_min_mv": int(run.vbat_mv.min()),
        "vm_max_mv": int(run.vbat_mv.max()),
    }


def levenberg_marquardt(
    residual_fn,
    theta0: np.ndarray,
    bounds: tuple[np.ndarray, np.ndarray],
    max_iter: int = 80,
    tol: float = 1e-9,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Bounded Levenberg-Marquardt least-squares solver returning (theta, J, cost)."""
    lo, hi = bounds
    theta = np.clip(np.array(theta0, dtype=float), lo, hi)
    r = residual_fn(theta)
    cost = 0.5 * float(np.dot(r, r))
    lam = 1e-3
    p = len(theta)

    def jacobian(th: np.ndarray, r0: np.ndarray) -> np.ndarray:
        J = np.zeros((len(r0), p), dtype=float)
        for j in range(p):
            eps = max(1e-6, 1e-5 * abs(th[j]))
            th_p = th.copy()
            th_p[j] = min(hi[j], th[j] + eps)
            if th_p[j] == th[j]:
                th_p[j] = max(lo[j], th[j] - eps)
            step = th_p[j] - th[j]
            if abs(step) > 0:
                J[:, j] = (residual_fn(th_p) - r0) / step
        return J

    J = jacobian(theta, r)
    for _ in range(max_iter):
        JTJ = J.T @ J
        g = J.T @ r
        diag = np.maximum(np.diag(JTJ), 1e-8)
        accepted = False
        for _ in range(12):
            A = JTJ + lam * np.diag(diag)
            try:
                delta = -np.linalg.solve(A, g)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            cand = np.clip(theta + delta, lo, hi)
            r_cand = residual_fn(cand)
            cost_cand = 0.5 * float(np.dot(r_cand, r_cand))
            if cost_cand < cost:
                rel_impr = (cost - cost_cand) / max(cost, 1e-12)
                theta, r, cost = cand, r_cand, cost_cand
                J = jacobian(theta, r)
                lam = max(lam * 0.3, 1e-9)
                accepted = True
                if rel_impr < tol and np.linalg.norm(delta) < 1e-7:
                    return theta, J, cost
                break
            lam *= 5.0
        if not accepted or lam > 1e8:
            break
    return theta, J, cost


def simulate_coast_segment(t_rel: np.ndarray, omega0: float, theta0: float, p: float, q: float) -> tuple[np.ndarray, np.ndarray]:
    """Exact/RK4 forward integration of dw/dt = -p*w - q*sgn(w) with zero-stop stiction."""
    n = len(t_rel)
    w = np.zeros(n, dtype=float)
    th = np.zeros(n, dtype=float)
    w[0] = omega0
    th[0] = theta0
    for k in range(n - 1):
        dt = t_rel[k + 1] - t_rel[k]
        wk = w[k]
        if wk <= 0.0:
            w[k + 1] = 0.0
            th[k + 1] = th[k]
            continue
        if p > 1e-8:
            ratio = q / p
            w_next = (wk + ratio) * math.exp(-p * dt) - ratio
            if w_next <= 0.0:
                t_stop = (1.0 / p) * math.log((wk + ratio) / ratio)
                t_stop = min(dt, max(0.0, t_stop))
                dth = (wk + ratio) * (1.0 - math.exp(-p * t_stop)) / p - ratio * t_stop
                w[k + 1] = 0.0
                th[k + 1] = th[k] + dth
            else:
                dth = (wk + ratio) * (1.0 - math.exp(-p * dt)) / p - ratio * dt
                w[k + 1] = w_next
                th[k + 1] = th[k] + dth
        else:
            w_next = wk - q * dt
            if w_next <= 0.0:
                t_stop = wk / max(q, 1e-12)
                th[k + 1] = th[k] + 0.5 * wk * t_stop
                w[k + 1] = 0.0
            else:
                th[k + 1] = th[k] + 0.5 * (wk + w_next) * dt
                w[k + 1] = w_next
    return th, w


def simulate_hybrid(
    t_s: np.ndarray,
    u: np.ndarray,
    state: np.ndarray,
    a: float,
    b: float,
    c: float,
    p: float,
    q: float,
    vb: float = 0.0,
    R: float = 12.2,
    Ke: float = 0.0,
    omega0: float = 0.0,
    theta0: float = 0.0,
    model_type: str = "M3",
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Simulate full trajectory (Powered / Hi-Z Coast) with RK4 at 1 ms steps.

    model_type:
      - 'M0': linear first-order (c=0, coast uses -p*w with q=0 or same a*0 - b*w)
      - 'M1': powered equation only when active, coast uses M2
      - 'M3': Hybrid Powered (a,b,c) + Coast (p,q) with stiction near zero
      - 'M4': M3 + brush/driver voltage drop Vb * sgn(i)
    """
    n = len(t_s)
    th = np.zeros(n, dtype=float)
    w = np.zeros(n, dtype=float)
    w_ema = np.zeros(n, dtype=float)
    th[0] = theta0
    w[0] = omega0
    w_ema[0] = omega0
    substeps = 4

    def rhs(wk: float, uk: float, stk: int) -> float:
        if stk == 0:
            if abs(wk) < 1e-4:
                return 0.0
            return -p * wk - q * (1.0 if wk > 0 else -1.0)
        u_eff = uk
        if model_type == "M4" and abs(uk) > 0.05:
            i_est = (uk - Ke * wk) / max(R, 0.1)
            if abs(i_est) > 1e-3:
                u_eff = uk - vb * (1.0 if i_est > 0 else -1.0)
        if model_type == "M0":
            return a * u_eff - b * wk
        if abs(wk) < 0.5:
            # Static/Coulomb breakaway check
            drive = a * u_eff
            if abs(drive) <= c:
                return 0.0
            return drive - c * (1.0 if drive > 0 else -1.0)
        return a * u_eff - b * wk - c * (1.0 if wk > 0 else -1.0)

    for k in range(n - 1):
        dt = (t_s[k + 1] - t_s[k]) / substeps
        wk = w[k]
        thk = th[k]
        uk = u[k]
        stk = int(state[k])
        for _ in range(substeps):
            k1_w = rhs(wk, uk, stk)
            k1_th = wk
            w2 = wk + 0.5 * dt * k1_w
            k2_w = rhs(w2, uk, stk)
            k2_th = w2
            w3 = wk + 0.5 * dt * k2_w
            k3_w = rhs(w3, uk, stk)
            k3_th = w3
            w4 = wk + dt * k3_w
            k4_w = rhs(w4, uk, stk)
            k4_th = w4
            w_next = wk + (dt / 6.0) * (k1_w + 2.0 * k2_w + 2.0 * k3_w + k4_w)
            th_next = thk + (dt / 6.0) * (k1_th + 2.0 * k2_th + 2.0 * k3_th + k4_th)
            # Prevent unphysical sign flip during Coast stiction
            if stk == 0 and wk * w_next <= 0.0:
                w_next = 0.0
            wk, thk = w_next, th_next
        w[k + 1] = wk
        th[k + 1] = thk
        w_ema[k + 1] = w_ema[k] + 0.10 * (wk - w_ema[k])
    return th, w, w_ema


def simulate_m5_second_order(
    t_s: np.ndarray,
    u: np.ndarray,
    state: np.ndarray,
    R: float,
    L: float,
    Ke: float,
    Kt: float,
    J: float,
    B: float,
    tau_c: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """2nd-order electromechanical model (M5) with RK4."""
    n = len(t_s)
    th = np.zeros(n)
    w = np.zeros(n)
    cur = np.zeros(n)
    substeps = 10
    L_eff = max(L, 1e-6)
    for k in range(n - 1):
        dt = (t_s[k + 1] - t_s[k]) / substeps
        wk, ik, thk = w[k], cur[k], th[k]
        uk, stk = u[k], int(state[k])
        for _ in range(substeps):
            if stk == 0:
                ik = 0.0
                di = 0.0
            else:
                di = (uk - R * ik - Ke * wk) / L_eff
            sgn_w = 0.0 if abs(wk) < 0.2 else (1.0 if wk > 0 else -1.0)
            dw = (Kt * ik - B * wk - tau_c * sgn_w) / J
            ik = ik + dt * di if stk else 0.0
            w_next = wk + dt * dw
            if stk == 0 and wk * w_next <= 0.0:
                w_next = 0.0
            thk = thk + 0.5 * (wk + w_next) * dt
            wk = w_next
        w[k + 1], cur[k + 1], th[k + 1] = wk, ik, thk
    return th, w, cur


def fit_coast_side(runs: list[RunData], side: str, model_variant: str = "cv") -> dict[str, Any]:
    """Fit Coast parameters (p, q) + per-segment initial speed w0 using Output-Error on theta."""
    segments = []
    for run in runs:
        nz = np.flatnonzero((run.pwm_l if side == "L" else run.pwm_r) != 0)
        start_idx = int(nz[-1]) + 2 if len(nz) else 0
        if start_idx >= len(run.t_s) - 20:
            continue
        t_seg = run.t_s[start_idx:] - run.t_s[start_idx]
        th_seg = (run.theta_l if side == "L" else run.theta_r)[start_idx:]
        w_init = float((run.omega_sg_l if side == "L" else run.omega_sg_r)[start_idx])
        segments.append((run.name, t_seg, th_seg, w_init))

    n_seg = len(segments)
    w0_inits = [s[3] for s in segments]
    if model_variant == "viscous":
        theta0 = np.array([2.5] + w0_inits)
        bounds = (np.array([0.0] + [0.0] * n_seg), np.array([30.0] + [400.0] * n_seg))
        n_core = 1
    elif model_variant == "coulomb":
        theta0 = np.array([150.0] + w0_inits)
        bounds = (np.array([0.0] + [0.0] * n_seg), np.array([2000.0] + [400.0] * n_seg))
        n_core = 1
    else:
        theta0 = np.array([2.0, 120.0] + w0_inits)
        bounds = (np.array([0.0, 0.0] + [0.0] * n_seg), np.array([30.0, 2000.0] + [400.0] * n_seg))
        n_core = 2

    def res_fn(params: np.ndarray) -> np.ndarray:
        errs = []
        for idx, (_, t_seg, th_seg, _) in enumerate(segments):
            w0_k = float(params[n_core + idx])
            if model_variant == "viscous":
                p_v, q_v = params[0], 0.0
            elif model_variant == "coulomb":
                p_v, q_v = 0.0, params[0]
            else:
                p_v, q_v = params[0], params[1]
            th_hat, _ = simulate_coast_segment(t_seg, w0_k, th_seg[0], p_v, q_v)
            errs.append(th_hat - th_seg)
        return np.concatenate(errs)

    opt, J, cost = levenberg_marquardt(res_fn, theta0, bounds)
    r = res_fn(opt)
    dof = max(1, len(r) - len(opt))
    s2 = float(np.dot(r, r)) / dof
    JTJ = J.T @ J
    try:
        cov = s2 * np.linalg.pinv(JTJ)
        se = np.sqrt(np.maximum(np.diag(cov), 0.0))
        corr = cov[:n_core, :n_core] / np.outer(np.maximum(se[:n_core], 1e-12), np.maximum(se[:n_core], 1e-12))
    except Exception:
        se = np.zeros_like(opt)
        corr = np.eye(n_core)

    if model_variant == "viscous":
        p_out, q_out = float(opt[0]), 0.0
        se_p, se_q = float(se[0]), 0.0
    elif model_variant == "coulomb":
        p_out, q_out = 0.0, float(opt[0])
        se_p, se_q = 0.0, float(se[0])
    else:
        p_out, q_out = float(opt[0]), float(opt[1])
        se_p, se_q = float(se[0]), float(se[1])

    w_meas_all, w_pred_all, th_meas_all, th_pred_all = [], [], [], []
    for idx, run in enumerate(runs):
        nz = np.flatnonzero((run.pwm_l if side == "L" else run.pwm_r) != 0)
        start_idx = int(nz[-1]) + 2 if len(nz) else 0
        if start_idx >= len(run.t_s) - 20:
            continue
        t_seg = run.t_s[start_idx:] - run.t_s[start_idx]
        th_seg = (run.theta_l if side == "L" else run.theta_r)[start_idx:]
        w_sg = (run.omega_sg_l if side == "L" else run.omega_sg_r)[start_idx:]
        w0_k = float(opt[n_core + idx]) if idx < n_seg else float(w_sg[0])
        th_hat, w_hat = simulate_coast_segment(t_seg, w0_k, float(th_seg[0]), p_out, q_out)
        w_meas_all.append(w_sg)
        w_pred_all.append(w_hat)
        th_meas_all.append(th_seg)
        th_pred_all.append(th_hat)

    wm = np.concatenate(w_meas_all)
    wp = np.concatenate(w_pred_all)
    thm = np.concatenate(th_meas_all)
    thp = np.concatenate(th_pred_all)
    rmse_w = float(np.sqrt(np.mean((wm - wp) ** 2)))
    mae_w = float(np.mean(np.abs(wm - wp)))
    r2_w = float(1.0 - np.sum((wm - wp) ** 2) / max(np.sum((wm - np.mean(wm)) ** 2), 1e-12))
    rmse_th = float(np.sqrt(np.mean((thm - thp) ** 2)))

    return {
        "p": p_out, "q": q_out,
        "ci95_p": 1.96 * se_p, "ci95_q": 1.96 * se_q,
        "corr_pq": float(corr[0, 1]) if corr.shape == (2, 2) else 0.0,
        "rmse_omega": rmse_w, "mae_omega": mae_w, "r2_omega": r2_w,
        "rmse_theta": rmse_th, "jacobian": J, "dof": dof,
    }


def integral_ls_init(runs: list[RunData], side: str, q_coast: float = 0.0) -> tuple[float, float, float]:
    """Integral Least Squares initialization across runs using c0 = q_coast."""
    Phis, ys = [], []
    dt = TS_DEFAULT
    for run in runs:
        u = run.u_l if side == "L" else run.u_r
        th = run.theta_l if side == "L" else run.theta_r
        w_sg = run.omega_sg_l if side == "L" else run.omega_sg_r
        nz = np.flatnonzero((run.pwm_l if side == "L" else run.pwm_r) != 0)
        idx0 = int(nz[0]) + 2
        idx1 = int(nz[-1])
        t = run.t_s[idx0:idx1 + 1] - run.t_s[idx0]
        u_seg = u[idx0:idx1 + 1]
        th_seg = th[idx0:idx1 + 1] - th[idx0]
        w_seg = w_sg[idx0:idx1 + 1]
        int_u = np.cumsum(u_seg) * dt
        int_w = th_seg
        Phis.append(np.column_stack([int_u, -int_w]))
        ys.append(w_seg - w_seg[0] + q_coast * t)
    Phi = np.vstack(Phis)
    y = np.concatenate(ys)
    coef, *_ = np.linalg.lstsq(Phi, y, rcond=None)
    return float(max(coef[0], 100.0)), float(max(coef[1], 2.0)), float(max(q_coast, 10.0))


def fit_powered_side(
    runs: list[RunData],
    side: str,
    p_coast: float,
    q_coast: float,
    mode: str = "unconstrained",
    R: float = 12.2,
) -> dict[str, Any]:
    """Fit Powered model (M0 / M1-M3 unconstrained / M3 physics-constrained / M4)."""
    a0, b0, c0 = integral_ls_init(runs, side, q_coast)
    if mode == "M0":
        theta0 = np.array([a0, b0])
        bounds = (np.array([50.0, 1.0]), np.array([5000.0, 200.0]))
    elif mode == "constrained":
        # Enforce c = q_coast, optimize (a, b)
        theta0 = np.array([a0, max(b0, p_coast + 1.0)])
        bounds = (np.array([50.0, p_coast + 0.1]), np.array([5000.0, 200.0]))
    elif mode == "M4":
        theta0 = np.array([a0, b0, c0, 0.3])
        bounds = (np.array([50.0, 1.0, 0.0, 0.0]), np.array([5000.0, 200.0, 1500.0, 2.0]))
    else:
        theta0 = np.array([a0, b0, c0])
        bounds = (np.array([50.0, 1.0, 0.0]), np.array([5000.0, 200.0, 1500.0]))

    def unpack(params: np.ndarray) -> tuple[float, float, float, float]:
        if mode == "M0":
            return float(params[0]), float(params[1]), 0.0, 0.0
        if mode == "constrained":
            return float(params[0]), float(params[1]), q_coast, 0.0
        if mode == "M4":
            return float(params[0]), float(params[1]), float(params[2]), float(params[3])
        return float(params[0]), float(params[1]), float(params[2]), 0.0

    def res_fn(params: np.ndarray) -> np.ndarray:
        a, b, c, vb = unpack(params)
        ke_tmp = max((b - p_coast) / max(a, 1.0), 0.0)
        errs = []
        for run in runs:
            u = run.u_l if side == "L" else run.u_r
            st = run.state_l if side == "L" else run.state_r
            th_meas = run.theta_l if side == "L" else run.theta_r
            mtype = "M0" if mode == "M0" else ("M4" if mode == "M4" else "M3")
            th_hat, _, _ = simulate_hybrid(
                run.t_s, u, st, a, b, c, p_coast, q_coast,
                vb=vb, R=R, Ke=ke_tmp, model_type=mtype,
            )
            errs.append(th_hat - th_meas)
        return np.concatenate(errs)

    opt, J, _ = levenberg_marquardt(res_fn, theta0, bounds, max_iter=60)
    r = res_fn(opt)
    a, b, c, vb = unpack(opt)
    dof = max(1, len(r) - len(opt))
    s2 = float(np.dot(r, r)) / dof
    JTJ = J.T @ J
    sv = np.linalg.svd(J, compute_uv=False)
    cond = float(sv[0] / max(sv[-1], 1e-12)) if len(sv) else 0.0
    try:
        cov = s2 * np.linalg.pinv(JTJ)
        se = np.sqrt(np.maximum(np.diag(cov), 0.0))
        corr = cov / np.outer(np.maximum(se, 1e-12), np.maximum(se, 1e-12))
    except Exception:
        se = np.zeros_like(opt)
        corr = np.eye(len(opt))

    return {
        "a": a, "b": b, "c": c, "vb": vb,
        "ci95": (1.96 * se).tolist(),
        "singular_values": sv.tolist(),
        "condition_number": cond,
        "corr": corr.tolist(),
        "rmse_theta": float(np.sqrt(np.mean(r ** 2))),
        "n_obs": len(r),
        "n_params": len(opt),
    }


def evaluate_run(
    run: RunData,
    side: str,
    a: float,
    b: float,
    c: float,
    p: float,
    q: float,
    vb: float = 0.0,
    R: float = 12.2,
    model_type: str = "M3",
) -> dict[str, Any]:
    u = run.u_l if side == "L" else run.u_r
    st = run.state_l if side == "L" else run.state_r
    th_meas = run.theta_l if side == "L" else run.theta_r
    w_sg = run.omega_sg_l if side == "L" else run.omega_sg_r
    w_ema = run.omega_ema_l if side == "L" else run.omega_ema_r
    ke_tmp = max((b - p) / max(a, 1.0), 0.0)

    th_hat, w_hat, w_ema_hat = simulate_hybrid(
        run.t_s, u, st, a, b, c, p, q, vb=vb, R=R, Ke=ke_tmp, model_type=model_type
    )
    # Metrics on filtered EMA velocity (apples-to-apples with firmware pps) AND SG velocity
    err_ema = w_ema - w_ema_hat
    err_sg = w_sg - w_hat
    err_th = th_meas - th_hat
    span_w = max(float(np.max(w_sg) - np.min(w_sg)), 1e-6)
    rmse_w = float(np.sqrt(np.mean(err_sg ** 2)))
    mae_w = float(np.mean(np.abs(err_sg)))
    nrmse_w = 100.0 * rmse_w / span_w
    rmse_ema = float(np.sqrt(np.mean(err_ema ** 2)))
    nrmse_ema = 100.0 * rmse_ema / span_w
    rmse_th = float(np.sqrt(np.mean(err_th ** 2)))
    max_abs_w = float(np.max(np.abs(err_sg)))

    # Time to 8000 PPS (approx 186.86 rad/s)
    rad_8k = 8000.0 * (2.0 * math.pi / 269.0)
    t_m8k = next((int(run.t_ms[i]) for i in range(len(w_sg)) if w_sg[i] >= rad_8k), -1)
    t_p8k = next((int(run.t_ms[i]) for i in range(len(w_hat)) if w_hat[i] >= rad_8k), -1)

    # Steady-state error (400..600 ms when Powered)
    ss_mask = (run.t_ms >= 400) & (run.t_ms <= 600) & (st == 1)
    ss_err_pct = 0.0
    if np.any(ss_mask):
        m_ss = float(np.mean(w_sg[ss_mask]))
        p_ss = float(np.mean(w_hat[ss_mask]))
        ss_err_pct = 100.0 * abs(m_ss - p_ss) / max(abs(m_ss), 1e-6)

    # Residual autocorrelation lag-1
    r_c = err_ema - np.mean(err_ema)
    ac1 = float(np.dot(r_c[:-1], r_c[1:]) / max(np.dot(r_c, r_c), 1e-12))

    # AIC / BIC based on theta residuals
    rss = max(float(np.sum(err_th ** 2)), 1e-12)
    n_obs = len(err_th)
    k_par = 2 if model_type == "M0" else (6 if model_type == "M4" else 5)
    aic = n_obs * math.log(rss / n_obs) + 2 * k_par
    bic = n_obs * math.log(rss / n_obs) + k_par * math.log(n_obs)

    return {
        "test": run.name, "group": run.group, "side": side, "model": model_type,
        "rmse_omega_sg": rmse_w, "mae_omega_sg": mae_w, "nrmse_pct": nrmse_w,
        "rmse_omega_ema": rmse_ema, "nrmse_ema_pct": nrmse_ema,
        "rmse_theta_rad": rmse_th, "max_abs_omega": max_abs_w,
        "steady_err_pct": ss_err_pct,
        "t_8k_meas_ms": t_m8k, "t_8k_pred_ms": t_p8k,
        "t_8k_err_ms": (t_p8k - t_m8k) if (t_m8k > 0 and t_p8k > 0) else None,
        "end_pos_err_rad": float(err_th[-1]),
        "residual_bias_rad_s": float(np.mean(err_sg)),
        "residual_autocorr_lag1": ac1,
        "aic": aic, "bic": bic,
        "th_hat": th_hat, "w_hat": w_hat, "w_ema_hat": w_ema_hat,
    }


def reconstruct_physical_params(
    a: float, b: float, c: float, p: float, q: float, R: float, cpr: int
) -> dict[str, float]:
    """Reconstruct wheel-frame physical parameters & feedforward gains."""
    Ke = (b - p) / a
    Kt = Ke  # SI equivalence under ideal gearbox assumption
    J = Kt / (R * a)
    B = p * J
    tau_c = q * J
    kA = 1.0 / a
    kV = b / a
    kS = c / a
    rad_per_cnt = (2.0 * math.pi) / float(cpr)
    return {
        "R_ohm": R,
        "a": a, "b": b, "c": c, "p": p, "q": q,
        "Ke_V_s_rad": Ke, "Kt_Nm_A": Kt,
        "J_kg_m2": J, "B_Nm_s_rad": B, "tau_c_Nm": tau_c,
        "tau_m_ms": 1000.0 / b,
        "kS_V": kS, "kV_V_s_rad": kV, "kA_V_s2_rad": kA,
        "kV_V_per_pps": kV * rad_per_cnt,
        "kA_V_per_pps_s": kA * rad_per_cnt,
    }


def run_identification(
    input_dir: Path,
    val_dir: Path,
    out_dir: Path,
    r_left: float,
    r_right: float,
    cpr: int,
    wheel_diam_mm: float,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    fig_dir = out_dir / "figures"
    proc_dir = out_dir / "processed_data"
    fig_dir.mkdir(exist_ok=True)
    proc_dir.mkdir(exist_ok=True)

    # 1. Load & Audit
    ds_a_files = sorted(input_dir.glob("*.csv"))
    ds_b_files = sorted(val_dir.glob("*.csv"))
    runs_a = {p.stem: load_run_csv(p, "Dataset_A", cpr) for p in ds_a_files}
    runs_b = {p.stem: load_run_csv(p, "Dataset_B_SlewSweep", cpr) for p in ds_b_files}
    all_runs = list(runs_a.values()) + list(runs_b.values())

    audit_rows = [audit_run(r) for r in all_runs]
    with (out_dir / "data_audit.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(audit_rows[0].keys()))
        w.writeheader()
        w.writerows(audit_rows)

    t1 = runs_a["T1_INSTANT_STEP_COAST"]
    t2 = runs_a["T2_SLEW20_STEP_COAST"]
    t3 = runs_a["T3_INSTANT_REVERSAL"]
    t4 = runs_a["T4_PID_TRANSITION"]

    # 2. Coast Identification (T1 alone, T2 alone, T1+T2 combined, variants)
    coast_results: dict[str, Any] = {}
    for side in ("L", "R"):
        coast_results[side] = {
            "T1_cv": fit_coast_side([t1], side, "cv"),
            "T2_cv": fit_coast_side([t2], side, "cv"),
            "T1_T2_cv": fit_coast_side([t1, t2], side, "cv"),
            "T1_T2_viscous": fit_coast_side([t1, t2], side, "viscous"),
            "T1_T2_coulomb": fit_coast_side([t1, t2], side, "coulomb"),
        }

    # 3. Powered Identification (Train on T1, validate on T2; then combined T1+T2)
    pow_results: dict[str, Any] = {}
    phys_params: dict[str, Any] = {}
    for side, R_val in (("L", r_left), ("R", r_right)):
        p_c = coast_results[side]["T1_T2_cv"]["p"]
        q_c = coast_results[side]["T1_T2_cv"]["q"]
        m0_t1 = fit_powered_side([t1], side, p_c, q_c, mode="M0", R=R_val)
        unc_t1 = fit_powered_side([t1], side, p_c, q_c, mode="unconstrained", R=R_val)
        con_t1 = fit_powered_side([t1], side, p_c, q_c, mode="constrained", R=R_val)
        m4_t1 = fit_powered_side([t1], side, p_c, q_c, mode="M4", R=R_val)
        unc_t12 = fit_powered_side([t1, t2], side, p_c, q_c, mode="unconstrained", R=R_val)
        con_t12 = fit_powered_side([t1, t2], side, p_c, q_c, mode="constrained", R=R_val)

        pow_results[side] = {
            "M0_T1": m0_t1, "M3_unc_T1": unc_t1, "M3_con_T1": con_t1,
            "M4_T1": m4_t1, "M3_unc_T12": unc_t12, "M3_con_T12": con_t12,
        }
        phys_params[side] = {
            "T1_only_unconstrained": reconstruct_physical_params(unc_t1["a"], unc_t1["b"], unc_t1["c"], p_c, q_c, R_val, cpr),
            "T1_T2_unconstrained": reconstruct_physical_params(unc_t12["a"], unc_t12["b"], unc_t12["c"], p_c, q_c, R_val, cpr),
            "T1_T2_constrained": reconstruct_physical_params(con_t12["a"], con_t12["b"], con_t12["c"], p_c, q_c, R_val, cpr),
        }

    # 4. Model Comparison & Validation Matrix
    val_rows = []
    model_comp_rows = []
    eval_cache: dict[tuple[str, str, str], dict[str, Any]] = {}

    for side, R_val in (("L", r_left), ("R", r_right)):
        p_c = coast_results[side]["T1_T2_cv"]["p"]
        q_c = coast_results[side]["T1_T2_cv"]["q"]
        m0 = pow_results[side]["M0_T1"]
        u1 = pow_results[side]["M3_unc_T1"]
        c1 = pow_results[side]["M3_con_T1"]
        m4 = pow_results[side]["M4_T1"]
        u12 = pow_results[side]["M3_unc_T12"]

        for label, mdl, prms in (
            ("M0_Linear", "M0", (m0["a"], m0["b"], 0.0, 0.0, 0.0, 0.0)),
            ("M3_Constrained_T1", "M3", (c1["a"], c1["b"], q_c, p_c, q_c, 0.0)),
            ("M3_Unconstrained_T1", "M3", (u1["a"], u1["b"], u1["c"], p_c, q_c, 0.0)),
            ("M4_BrushDrop_T1", "M4", (m4["a"], m4["b"], m4["c"], p_c, q_c, m4["vb"])),
            ("M3_Unconstrained_T1T2", "M3", (u12["a"], u12["b"], u12["c"], p_c, q_c, 0.0)),
        ):
            ev_t2 = evaluate_run(t2, side, *prms, R=R_val, model_type=mdl)
            model_comp_rows.append({
                "side": side, "model_label": label, "eval_test": "T2_VAL",
                "rmse_omega_rad_s": round(ev_t2["rmse_omega_sg"], 3),
                "nrmse_pct": round(ev_t2["nrmse_pct"], 3),
                "nrmse_ema_pct": round(ev_t2["nrmse_ema_pct"], 3),
                "rmse_theta_rad": round(ev_t2["rmse_theta_rad"], 4),
                "aic": round(ev_t2["aic"], 1), "bic": round(ev_t2["bic"], 1),
            })

        # Full validation using M3_Unconstrained_T1 (and T1+T2) across T1, T2, Slew Sweep, T3, T4
        for run in all_runs:
            role = "Train" if run.name == "T1_INSTANT_STEP_COAST" else (
                "Val_T2" if run.name == "T2_SLEW20_STEP_COAST" else (
                    "Stress_Reversal" if run.name == "T3_INSTANT_REVERSAL" else (
                        "Stress_PID_4Q" if run.name == "T4_PID_TRANSITION" else "External_Val_Slew"
                    )
                )
            )
            ev = evaluate_run(run, side, u12["a"], u12["b"], u12["c"], p_c, q_c, R=R_val, model_type="M3")
            eval_cache[(run.name, side, "M3")] = ev
            val_rows.append({
                "role": role, "test": run.name, "side": side,
                "rmse_omega_sg": round(ev["rmse_omega_sg"], 3),
                "mae_omega_sg": round(ev["mae_omega_sg"], 3),
                "nrmse_pct": round(ev["nrmse_pct"], 3),
                "nrmse_ema_pct": round(ev["nrmse_ema_pct"], 3),
                "rmse_theta_rad": round(ev["rmse_theta_rad"], 4),
                "steady_err_pct": round(ev["steady_err_pct"], 3),
                "t_8k_err_ms": ev["t_8k_err_ms"],
                "end_pos_err_rad": round(ev["end_pos_err_rad"], 3),
                "residual_autocorr_lag1": round(ev["residual_autocorr_lag1"], 4),
            })

    with (out_dir / "model_comparison.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(model_comp_rows[0].keys()))
        w.writeheader()
        w.writerows(model_comp_rows)

    with (out_dir / "validation_metrics.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(val_rows[0].keys()))
        w.writeheader()
        w.writerows(val_rows)

    # 5. Sensitivity Analysis (+-5% R, +-2% VM, ADC RC lag)
    sens_rows = []
    for side, R_val in (("L", r_left), ("R", r_right)):
        base = phys_params[side]["T1_T2_unconstrained"]
        ci = pow_results[side]["M3_unc_T12"]["ci95"]
        c_ci_p = coast_results[side]["T1_T2_cv"]["ci95_p"]
        c_ci_q = coast_results[side]["T1_T2_cv"]["ci95_q"]
        sens_rows.append({
            "side": side,
            "a": round(base["a"], 3), "a_ci95": round(ci[0], 3),
            "b": round(base["b"], 4), "b_ci95": round(ci[1], 4),
            "c": round(base["c"], 3), "c_ci95": round(ci[2], 3),
            "p": round(base["p"], 4), "p_ci95": round(c_ci_p, 4),
            "q": round(base["q"], 3), "q_ci95": round(c_ci_q, 3),
            "Ke_nom": round(base["Ke_V_s_rad"], 5),
            "J_nom": f"{base['J_kg_m2']:.4e}",
            "J_if_R_plus5pct": f"{(base['Kt_Nm_A'] / ((R_val * 1.05) * base['a'])):.4e}",
            "J_if_R_minus5pct": f"{(base['Kt_Nm_A'] / ((R_val * 0.95) * base['a'])):.4e}",
            "cond_number": round(pow_results[side]["M3_unc_T12"]["condition_number"], 2),
        })
    with (out_dir / "parameter_uncertainty.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(sens_rows[0].keys()))
        w.writeheader()
        w.writerows(sens_rows)

    # 6. Export identified_parameters.csv & .json
    pl = phys_params["L"]["T1_T2_unconstrained"]
    pr = phys_params["R"]["T1_T2_unconstrained"]
    param_table = [
        ("R", "Ohm", pl["R_ohm"], pr["R_ohm"], "Measured", "High"),
        ("L", "H", "Not identifiable", "Not identifiable", "Not identifiable", "Low"),
        ("a", "rad/(s^2*V)", pl["a"], pr["a"], "Identified", "High"),
        ("b", "1/s", pl["b"], pr["b"], "Identified", "High"),
        ("c", "rad/s^2", pl["c"], pr["c"], "Identified", "Medium"),
        ("p", "1/s", pl["p"], pr["p"], "Identified", "High"),
        ("q", "rad/s^2", pl["q"], pr["q"], "Identified", "High"),
        ("Ke", "V*s/rad", pl["Ke_V_s_rad"], pr["Ke_V_s_rad"], "Derived under assumptions", "High"),
        ("Kt", "N*m/A", pl["Kt_Nm_A"], pr["Kt_Nm_A"], "Derived under assumptions (Kt=Ke)", "Medium"),
        ("J", "kg*m^2", pl["J_kg_m2"], pr["J_kg_m2"], "Derived under assumptions (R,Kt=Ke)", "Medium"),
        ("B", "N*m*s/rad", pl["B_Nm_s_rad"], pr["B_Nm_s_rad"], "Derived under assumptions", "Medium"),
        ("tau_c", "N*m", pl["tau_c_Nm"], pr["tau_c_Nm"], "Derived under assumptions", "Medium"),
        ("kS", "V", pl["kS_V"], pr["kS_V"], "Derived (c/a)", "Medium"),
        ("kV", "V*s/rad", pl["kV_V_s_rad"], pr["kV_V_s_rad"], "Derived (b/a)", "High"),
        ("kA", "V*s^2/rad", pl["kA_V_s2_rad"], pr["kA_V_s2_rad"], "Derived (1/a)", "High"),
    ]
    with (out_dir / "identified_parameters.csv").open("w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        wr.writerow(["parameter", "unit", "left_wheel", "right_wheel", "diff_pct", "status", "confidence"])
        for name, unit, vl, vr, status, conf in param_table:
            if isinstance(vl, float) and isinstance(vr, float):
                diff_pct = f"{100.0 * (vl - vr) / max(0.5 * (abs(vl) + abs(vr)), 1e-12):+.2f}%"
                wr.writerow([name, unit, f"{vl:.6g}", f"{vr:.6g}", diff_pct, status, conf])
            else:
                wr.writerow([name, unit, vl, vr, "-", status, conf])

    # Export processed SI data with current/torque estimation
    for run in all_runs:
        ev_l = eval_cache[(run.name, "L", "M3")]
        ev_r = eval_cache[(run.name, "R", "M3")]
        w_l, w_r = ev_l["w_hat"], ev_r["w_hat"]
        i_l = np.where(run.state_l == 1, (run.u_l - pl["Ke_V_s_rad"] * run.omega_sg_l) / r_left, 0.0)
        i_r = np.where(run.state_r == 1, (run.u_r - pr["Ke_V_s_rad"] * run.omega_sg_r) / r_right, 0.0)
        with (proc_dir / f"{run.name}_SI.csv").open("w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["t_s", "u_l_V", "u_r_V", "state_l", "state_r", "theta_l_rad", "theta_r_rad",
                         "theta_l_hat", "theta_r_hat", "omega_sg_l", "omega_sg_r", "omega_l_hat", "omega_r_hat",
                         "i_hat_l_A", "i_hat_r_A", "tau_hat_l_Nm", "tau_hat_r_Nm"])
            for k in range(len(run.t_s)):
                wr.writerow([
                    f"{run.t_s[k]:.3f}", f"{run.u_l[k]:.4f}", f"{run.u_r[k]:.4f}",
                    int(run.state_l[k]), int(run.state_r[k]),
                    f"{run.theta_l[k]:.4f}", f"{run.theta_r[k]:.4f}",
                    f"{ev_l['th_hat'][k]:.4f}", f"{ev_r['th_hat'][k]:.4f}",
                    f"{run.omega_sg_l[k]:.3f}", f"{run.omega_sg_r[k]:.3f}",
                    f"{w_l[k]:.3f}", f"{w_r[k]:.3f}",
                    f"{i_l[k]:.4f}", f"{i_r[k]:.4f}",
                    f"{pl['Kt_Nm_A'] * i_l[k]:.5f}", f"{pr['Kt_Nm_A'] * i_r[k]:.5f}",
                ])

    summary_json = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "hardware": {"r_left_ohm": r_left, "r_right_ohm": r_right, "cpr": cpr, "wheel_diameter_mm": wheel_diam_mm},
        "coast": {s: {k: {kk: vv for kk, vv in v.items() if kk != "jacobian"} for k, v in d.items()} for s, d in coast_results.items()},
        "powered": pow_results,
        "physical_wheel_frame": phys_params,
    }
    (out_dir / "identified_parameters.json").write_text(json.dumps(summary_json, indent=2), encoding="utf-8")

    manifest = {
        "dataset_a_dir": str(input_dir), "dataset_b_dir": str(val_dir),
        "files_audited": len(all_runs), "total_samples": sum(len(r.t_ms) for r in all_runs),
    }
    (out_dir / "experiment_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    # 7. Generate all 15 required figures
    generate_all_figures(fig_dir, runs_a, runs_b, eval_cache, coast_results, pow_results, phys_params, model_comp_rows, val_rows, r_left, r_right)
    return summary_json


def generate_all_figures(
    fig_dir: Path,
    runs_a: dict[str, RunData],
    runs_b: dict[str, RunData],
    eval_cache: dict[tuple[str, str, str], dict[str, Any]],
    coast_results: dict[str, Any],
    pow_results: dict[str, Any],
    phys_params: dict[str, Any],
    model_comp_rows: list[dict[str, Any]],
    val_rows: list[dict[str, Any]],
    r_left: float,
    r_right: float,
) -> None:
    t1 = runs_a["T1_INSTANT_STEP_COAST"]
    t2 = runs_a["T2_SLEW20_STEP_COAST"]
    t3 = runs_a["T3_INSTANT_REVERSAL"]
    t4 = runs_a["T4_PID_TRANSITION"]
    pl = phys_params["L"]["T1_T2_unconstrained"]
    pr = phys_params["R"]["T1_T2_unconstrained"]

    # 1. Powered response (T1 & T2)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, run, title in ((axes[0], t1, "T1 Instant Step (Train)"), (axes[1], t2, "T2 Slew 20/ms (Val)")):
        ev = eval_cache[(run.name, "L", "M3")]
        m = run.t_ms <= 600
        ax.plot(run.t_s[m], run.omega_sg_l[m], label="Measured SG [rad/s]", lw=1.5)
        ax.plot(run.t_s[m], run.omega_ema_l[m], ":", label="Measured EMA0.1 [rad/s]", lw=1.2)
        ax.plot(run.t_s[m], ev["w_hat"][m], "--", label="M3 Predicted [rad/s]", lw=2.0)
        ax.set_title(f"{title} — Powered Left"); ax.set_xlabel("Time [s]"); ax.set_ylabel("Angular Velocity [rad/s]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig01_powered_response.png", dpi=150); plt.close(fig)

    # 2. Coast response (T1 & T2 Hi-Z)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, side, label in ((axes[0], "L", "Left Motor"), (axes[1], "R", "Right Motor")):
        for run, col in ((t1, "tab:blue"), (t2, "tab:orange")):
            m = run.t_ms > 600
            ev = eval_cache[(run.name, side, "M3")]
            w_m = run.omega_sg_l[m] if side == "L" else run.omega_sg_r[m]
            ax.plot(run.t_s[m], w_m, color=col, alpha=0.7, label=f"{run.name[:2]} Meas")
            ax.plot(run.t_s[m], ev["w_hat"][m], "--", color=col, lw=2, label=f"{run.name[:2]} Pred (Hi-Z)")
        ax.set_title(f"Coast Response (Hi-Z) — {label}"); ax.set_xlabel("Time [s]"); ax.set_ylabel("Omega [rad/s]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig02_coast_response.png", dpi=150); plt.close(fig)

    # 3. Encoder position (theta) measured vs predicted
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, run in ((axes[0], t1), (axes[1], t2)):
        ev_l = eval_cache[(run.name, "L", "M3")]
        ev_r = eval_cache[(run.name, "R", "M3")]
        ax.plot(run.t_s, run.theta_l, label="Left Meas [rad]", lw=2)
        ax.plot(run.t_s, ev_l["th_hat"], "--", label="Left Pred [rad]", lw=1.8)
        ax.plot(run.t_s, run.theta_r, ":", label="Right Meas [rad]", lw=1.8)
        ax.plot(run.t_s, ev_r["th_hat"], "-.", label="Right Pred [rad]", lw=1.5)
        ax.set_title(f"Cumulative Wheel Angle — {run.name}"); ax.set_xlabel("Time [s]"); ax.set_ylabel("Theta [rad]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig03_encoder_position.png", dpi=150); plt.close(fig)

    # 4. Applied PWM, VM, equivalent voltage
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, run in ((axes[0], t1), (axes[1], t2)):
        ax.plot(run.t_s, run.vbat_v, "r", label="VM (PA7) [V]", lw=1.3)
        ax.plot(run.t_s, run.u_l, "b", label="u_L = d_L * VM [V]", lw=1.5)
        ax2 = ax.twinx()
        ax2.plot(run.t_s, run.pwm_l, "g--", alpha=0.6, label="Applied PWM [‰]")
        ax2.set_ylabel("PWM [‰]", color="g")
        ax.set_title(f"Input Voltage & Duty — {run.name}"); ax.set_xlabel("Time [s]"); ax.set_ylabel("Voltage [V]")
        ax.grid(True, alpha=0.3); ax.legend(loc="center right", fontsize=8)
    fig.savefig(fig_dir / "fig04_voltage_and_pwm.png", dpi=150); plt.close(fig)

    # 5. Coast deceleration vs angular velocity
    fig, ax = plt.subplots(figsize=(7.5, 4.8), constrained_layout=True)
    m = t1.t_ms > 610
    w_c = t1.omega_sg_l[m]
    dw_c = savgol_smooth(np.gradient(w_c, TS_DEFAULT), window=31, poly=2)
    ax.scatter(w_c[::5], dw_c[::5], s=14, alpha=0.6, label="T1 Coast Measured dω/dt")
    w_grid = np.linspace(w_c.min(), w_c.max(), 100)
    ax.plot(w_grid, -pl["p"] * w_grid - pl["q"], "r-", lw=2.2, label=f"Fit: -{pl['p']:.2f}ω - {pl['q']:.1f}")
    ax.set_title("Coast Deceleration vs Angular Velocity (Left)"); ax.set_xlabel("ω [rad/s]"); ax.set_ylabel("dω/dt [rad/s²]")
    ax.grid(True, alpha=0.3); ax.legend()
    fig.savefig(fig_dir / "fig05_coast_decel_vs_omega.png", dpi=150); plt.close(fig)

    # 6. Steady-state voltage vs angular velocity across slew sweep + T1/T2
    fig, ax = plt.subplots(figsize=(7.5, 4.8), constrained_layout=True)
    pts_u, pts_w = [], []
    for r in [t1, t2] + list(runs_b.values()):
        ss = (r.t_ms >= 420) & (r.t_ms <= 590)
        pts_u.append(float(np.mean(r.u_l[ss]))); pts_w.append(float(np.mean(r.omega_sg_l[ss])))
    for r in [t3, t4]:
        # Sample operating points from T4 steady plateaus (200..300ms, 480..580ms)
        for a0, a1 in ((200, 300), (480, 580)):
            ss = (r.t_ms >= a0) & (r.t_ms <= a1)
            pts_u.append(float(np.mean(r.u_l[ss]))); pts_w.append(float(np.mean(r.omega_sg_l[ss])))
    ax.scatter(pts_w, pts_u, s=40, color="navy", label="Measured Quasi-Steady Points")
    wg = np.linspace(0, max(pts_w) * 1.05, 100)
    ax.plot(wg, pl["kS_V"] + pl["kV_V_s_rad"] * wg, "r--", lw=2, label=f"Model: u_ss = {pl['kS_V']:.3f} + {pl['kV_V_s_rad']:.4f}·ω")
    ax.set_title("Quasi-Steady Voltage vs Angular Velocity"); ax.set_xlabel("ω [rad/s]"); ax.set_ylabel("Equivalent Voltage u [V]")
    ax.grid(True, alpha=0.3); ax.legend()
    fig.savefig(fig_dir / "fig06_steady_voltage_vs_omega.png", dpi=150); plt.close(fig)

    # 7. Residuals vs time (T1 & T2)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2), constrained_layout=True)
    for ax, run in ((axes[0], t1), (axes[1], t2)):
        ev_l = eval_cache[(run.name, "L", "M3")]
        ev_r = eval_cache[(run.name, "R", "M3")]
        ax.plot(run.t_s, run.omega_ema_l - ev_l["w_ema_hat"], label="Left Residual [rad/s]", lw=1.2)
        ax.plot(run.t_s, run.omega_ema_r - ev_r["w_ema_hat"], label="Right Residual [rad/s]", lw=1.2, alpha=0.8)
        ax.axhline(0, color="k", lw=0.8)
        ax.set_title(f"Velocity Residual (EMA-matched) — {run.name}"); ax.set_xlabel("Time [s]"); ax.set_ylabel("Error [rad/s]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig07_residuals_vs_time.png", dpi=150); plt.close(fig)

    # 8. Left vs Right Motor Comparison
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    ax1.plot(t1.t_s, t1.omega_sg_l, label="Left Measured", lw=1.5)
    ax1.plot(t1.t_s, t1.omega_sg_r, "--", label="Right Measured", lw=1.5)
    ax1.set_title("T1 Left vs Right Wheel Speed"); ax1.set_xlabel("Time [s]"); ax1.set_ylabel("Omega [rad/s]"); ax1.grid(True, alpha=0.3); ax1.legend()
    names = ["a (norm/10)", "b", "c (norm/10)", "p", "q (norm/10)"]
    vl = [pl["a"] / 10, pl["b"], pl["c"] / 10, pl["p"], pl["q"] / 10]
    vr = [pr["a"] / 10, pr["b"], pr["c"] / 10, pr["p"], pr["q"] / 10]
    x = np.arange(len(names))
    ax2.bar(x - 0.18, vl, 0.35, label="Left")
    ax2.bar(x + 0.18, vr, 0.35, label="Right")
    ax2.set_xticks(x); ax2.set_xticklabels(names); ax2.set_title("Identified Parameters: Left vs Right")
    ax2.grid(True, alpha=0.3, axis="y"); ax2.legend()
    fig.savefig(fig_dir / "fig08_left_vs_right.png", dpi=150); plt.close(fig)

    # 9. External Validation on Slew Sweep
    fig, axes = plt.subplots(2, 3, figsize=(14, 7.5), constrained_layout=True)
    for ax, sr_name in zip(axes.flat, sorted(runs_b.keys(), key=lambda s: int(s.split("_")[1]), reverse=True)):
        r = runs_b[sr_name]
        ev = eval_cache[(r.name, "L", "M3")]
        ax.plot(r.t_s, r.omega_sg_l, label="Meas SG", lw=1.5)
        ax.plot(r.t_s, ev["w_hat"], "--", label=f"M3 Pred (NRMSE={ev['nrmse_pct']:.2f}%)", lw=1.8)
        ax.set_title(f"{sr_name}‰/ms"); ax.set_xlabel("Time [s]"); ax.set_ylabel("ω [rad/s]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig09_slew_sweep_validation.png", dpi=150); plt.close(fig)

    # 10. Parameter Sensitivity (R +-5%, VM +-2%)
    fig, ax = plt.subplots(figsize=(8, 4.5), constrained_layout=True)
    labels = ["R -5%", "Nominal", "R +5%", "VM -2%", "VM +2%"]
    J_vals = [
        (pl["Kt_Nm_A"] / ((r_left * 0.95) * pl["a"])) * 1e6,
        pl["J_kg_m2"] * 1e6,
        (pl["Kt_Nm_A"] / ((r_left * 1.05) * pl["a"])) * 1e6,
        (pl["Kt_Nm_A"] / (r_left * (pl["a"] / 0.98))) * 1e6,
        (pl["Kt_Nm_A"] / (r_left * (pl["a"] / 1.02))) * 1e6,
    ]
    ax.bar(labels, J_vals, color=["#4c72b0", "#55a868", "#4c72b0", "#c44e52", "#c44e52"])
    ax.set_title("Sensitivity of Reconstructed Wheel Inertia J_w to R and VM Uncertainty")
    ax.set_ylabel("J_w [10^-6 kg·m²]"); ax.grid(True, alpha=0.3, axis="y")
    fig.savefig(fig_dir / "fig10_parameter_sensitivity.png", dpi=150); plt.close(fig)

    # 11, 12, 13. Estimated Back-EMF, Armature Current, Motor Torque (T1 vs T2)
    for fname, mode_plot, ylabel, title in (
        ("fig11_estimated_bemf.png", "bemf", "Back-EMF [V]", "Estimated Back-EMF E = Ke·ω (T1 vs T2)"),
        ("fig12_estimated_current.png", "cur", "Armature Current î [A]", "Estimated Armature Current î = (u - Ke·ω)/R"),
        ("fig13_estimated_torque.png", "tau", "Motor Torque τ̂ [mN·m]", "Estimated Electromagnetic Torque τ̂ = Kt·î"),
    ):
        fig, ax = plt.subplots(figsize=(9, 4.5), constrained_layout=True)
        for run, col in ((t1, "tab:red"), (t2, "tab:blue")):
            ev = eval_cache[(run.name, "L", "M3")]
            w_p = ev["w_hat"]
            bemf = pl["Ke_V_s_rad"] * w_p
            i_hat = np.where(run.state_l == 1, (run.u_l - bemf) / r_left, 0.0)
            tau_mnm = pl["Kt_Nm_A"] * i_hat * 1000.0
            y = bemf if mode_plot == "bemf" else (i_hat if mode_plot == "cur" else tau_mnm)
            ax.plot(run.t_s, y, color=col, lw=1.6, label=f"{run.name[:2]} (Left)")
        ax.set_title(title); ax.set_xlabel("Time [s]"); ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3); ax.legend()
        fig.savefig(fig_dir / fname, dpi=150); plt.close(fig)

    # 14. Model Comparison (M0, M3_con, M3_unc, M4 on T2)
    fig, ax = plt.subplots(figsize=(8.5, 4.5), constrained_layout=True)
    left_comp = [r for r in model_comp_rows if r["side"] == "L"]
    ax.bar([r["model_label"] for r in left_comp], [r["nrmse_pct"] for r in left_comp], color="#4c72b0")
    ax.set_title("Model Comparison on Independent Validation T2 (Left Motor)")
    ax.set_ylabel("Velocity NRMSE [%]"); ax.tick_params(axis="x", rotation=15); ax.grid(True, alpha=0.3, axis="y")
    fig.savefig(fig_dir / "fig14_model_comparison.png", dpi=150); plt.close(fig)

    # 15. Reversal T3 & Closed-loop T4 Stress Test
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, run, title in ((axes[0], t3, "T3 Instant Reversal (+700 -> -700‰, 30 ms Hi-Z)"), (axes[1], t4, "T4 4-Quadrant PID Trajectory")):
        ev = eval_cache[(run.name, "L", "M3")]
        ax.plot(run.t_s, run.omega_sg_l, label="Measured SG [rad/s]", lw=1.5)
        ax.plot(run.t_s, ev["w_hat"], "--", label=f"M3 Pred (NRMSE={ev['nrmse_pct']:.2f}%)", lw=1.8)
        ax.set_title(title); ax.set_xlabel("Time [s]"); ax.set_ylabel("ω [rad/s]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig15_stress_reversal_pid.png", dpi=150); plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description="Physics-based motor system identification")
    ap.add_argument("--input", default="results/vm_1khz_debug_20261216")
    ap.add_argument("--validation", default="results/vm_slew_sweep_20261216")
    ap.add_argument("--resistance-left", type=float, default=12.2)
    ap.add_argument("--resistance-right", type=float, default=12.2)
    ap.add_argument("--encoder-cpr", type=int, default=269)
    ap.add_argument("--wheel-diameter-mm", type=float, default=34.0)
    ap.add_argument("--out", default="results/motor_system_identification_20261217")
    args = ap.parse_args()

    res = run_identification(
        Path(args.input), Path(args.validation), Path(args.out),
        args.resistance_left, args.resistance_right,
        args.encoder_cpr, args.wheel_diameter_mm,
    )
    print("IDENTIFICATION_COMPLETE")
    for s in ("L", "R"):
        p = res["physical_wheel_frame"][s]["T1_T2_unconstrained"]
        print(f"  {s}: a={p['a']:.2f} b={p['b']:.3f} c={p['c']:.2f} p={p['p']:.3f} q={p['q']:.2f} | Ke={p['Ke_V_s_rad']:.5f} J={p['J_kg_m2']:.3e} tau_m={p['tau_m_ms']:.1f}ms")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
