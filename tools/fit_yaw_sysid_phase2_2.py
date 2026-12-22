#!/usr/bin/env python3
"""Phase 2.2 Yaw Dynamics Identification: I_z, tau_res, COAST & SHORT_BRAKE.

Fits Output-Error Levenberg-Marquardt directly on:
  1. Unclipped MPU6050 yaw (|yaw_deg| < 310 deg) — true chassis rotation
  2. Encoder differential yaw: yaw_enc = (cnt_r - cnt_l) * (r / B) * rad_per_cnt

ODE (using u_diff = (u_R - u_L) in Volt):
  Powered:     d(omega_z)/dt =  a_z * u_diff - b_z * omega_z - c_z * sgn(omega_z)
  Hi-Z Coast:  d(omega_z)/dt = -p_z * omega_z - q_z * sgn(omega_z)
  SHORT_BRAKE: d(omega_z)/dt = -b_brk * omega_z - c_z * sgn(omega_z)

Also compares chassis yaw (IMU) vs wheel-encoded yaw to quantify wheel slip during pivot.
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

DATA_DIR = Path("results/yaw_sysid_1khz_20261223")
CPR = 269.0
WHEEL_R_M = 0.017
TRACK_B_M = 0.084
RAD_PER_COUNT = (2.0 * math.pi) / CPR
YAW_RAD_PER_DIFF_CNT = (WHEEL_R_M / TRACK_B_M) * RAD_PER_COUNT  # (r / B) * (2pi / 269)


def lm_least_squares(res_fn, x0, lo, hi, max_iter=35, eps=1e-4):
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


def load_run(name: str) -> dict[str, np.ndarray]:
    rows = list(csv.DictReader((DATA_DIR / f"{name}.csv").open("r", encoding="utf-8")))
    return {k: np.array([float(r[k]) for r in rows], dtype=float) for k in rows[0].keys()}


def detect_cutoff_ms(name: str) -> int:
    summary = json.loads((DATA_DIR / "summary.json").read_text(encoding="utf-8"))
    for s in summary:
        if s["id"] == name:
            return int(s["cmd"].rstrip(";").split(",")[4])
    raise KeyError(name)


def build_grid(data: dict[str, np.ndarray], cut_ms: int, kind: str):
    t_raw = data["t_ms"]
    t = np.arange(1, int(t_raw[-1]) + 1, dtype=float)
    cnt_l = np.interp(t, t_raw, data["cnt_l"])
    cnt_r = np.interp(t, t_raw, data["cnt_r"])
    pwm_l = np.interp(t, t_raw, data["pwm_l"])
    pwm_r = np.interp(t, t_raw, data["pwm_r"])
    vm = np.interp(t, t_raw, data["vbat_mv"]) / 1000.0
    yaw_imu_deg = np.interp(t, t_raw, data["yaw_cd"]) / 100.0
    yaw_enc_rad = (cnt_r - cnt_l) * YAW_RAD_PER_DIFF_CNT
    u_diff = ((pwm_r - pwm_l) / 1000.0) * vm
    is_cut = t > cut_ms
    u_diff = np.where(is_cut, 0.0, u_diff)
    if kind == "COAST":
        state = np.where(is_cut, 1, 0)
    else:
        state = np.where(is_cut, 2, 0)
    return t, yaw_enc_rad, yaw_imu_deg, u_diff, state, vm


def sim_yaw(t, th0, w0, u_diff, state, a, b, c, p, q, b_brk=None, dt=0.001):
    if b_brk is None:
        b_brk = b
    n = len(t)
    th = np.empty(n, dtype=float)
    x_th = float(th0)
    x_w = float(w0)
    sub = 4
    h = dt / sub
    for i in range(n):
        th[i] = x_th
        st = int(state[i])
        ui = float(u_diff[i])
        for _ in range(sub):
            if st == 0:
                if abs(x_w) < 0.05 and abs(a * ui) <= c:
                    dw = 0.0
                    x_w = 0.0
                else:
                    sgn = 1.0 if x_w > 0 else (-1.0 if x_w < 0 else (1.0 if ui > 0 else -1.0))
                    dw = a * ui - b * x_w - c * sgn
            elif st == 1:
                if abs(x_w) < 0.05:
                    dw = 0.0
                    x_w = 0.0
                else:
                    sgn = 1.0 if x_w > 0 else -1.0
                    dw = -p * x_w - q * sgn
            else:
                if abs(x_w) < 0.05:
                    dw = 0.0
                    x_w = 0.0
                else:
                    sgn = 1.0 if x_w > 0 else -1.0
                    dw = -b_brk * x_w - c * sgn
            w_next = x_w + h * dw
            if st != 0 and x_w * w_next <= 0.0:
                x_w = 0.0
            else:
                x_w = w_next
            x_th += h * x_w
    return th


def main() -> int:
    nl_l = load_default_params("L")
    nl_r = load_default_params("R")
    R = 0.5 * (nl_l.R_ohm + nl_r.R_ohm)
    Kt = 0.5 * (nl_l.Kt_Nm_A + nl_r.Kt_Nm_A)
    J0_avg = 0.5 * (nl_l.J0_kg_m2 + nl_r.J0_kg_m2)

    all_names = sorted(p.stem for p in DATA_DIR.glob("YW_*.csv"))
    coast_names = [n for n in all_names if "COAST" in n]
    brake_names = [n for n in all_names if "BRAKE" in n]

    # 1) Quantify chassis yaw (IMU) vs wheel-encoded yaw while IMU is unclipped (|yaw| < 310 deg)
    slip_stats = []
    for name in all_names:
        cut = detect_cutoff_ms(name)
        kind = "SHORT_BRAKE" if "BRAKE" in name else "COAST"
        t, yaw_enc_rad, yaw_imu_deg, u_diff, state, vm = build_grid(load_run(name), cut, kind)
        mask = np.abs(yaw_imu_deg) < 310.0
        if np.sum(mask) > 50:
            imu_d = yaw_imu_deg[mask]
            enc_d = np.degrees(yaw_enc_rad[mask])
            ratio = float(imu_d[-1] / enc_d[-1]) if abs(enc_d[-1]) > 10.0 else 0.0
            slip_stats.append({
                "id": name,
                "t_unclipped_ms": int(t[mask][-1]),
                "imu_deg": round(float(imu_d[-1]), 2),
                "enc_deg": round(float(enc_d[-1]), 2),
                "imu_over_enc": round(ratio, 3),
            })

    # 2) Fit Coast (p_z, q_z) on encoder yaw (full coast-down curve, not clipped!)
    coast_segs = []
    for name in coast_names:
        cut = detect_cutoff_ms(name)
        t, yaw_enc, _, _, _, _ = build_grid(load_run(name), cut, "COAST")
        idx = np.where(t >= cut + 2)[0]
        t_s = t[idx] - t[idx[0]]
        y_s = yaw_enc[idx]
        w0 = float(np.polyfit(t_s[:25] * 0.001, y_s[:25], 1)[0])
        coast_segs.append((name, t_s, y_s, w0))

    def res_coast(x):
        p, q = x
        out = []
        for _, t_s, y_s, w0 in coast_segs:
            st = np.ones(len(t_s), dtype=int)
            u0 = np.zeros(len(t_s))
            yh = sim_yaw(t_s, y_s[0], w0, u0, st, 1.0, 1.0, 0.0, p, q)
            out.append(np.degrees(yh - y_s))
        return np.concatenate(out)

    x_c, r_c = lm_least_squares(res_coast, [0.5, 15.0], [0.0, 0.0], [20.0, 300.0])
    p_z, q_z = float(x_c[0]), float(x_c[1])
    coast_rmse_deg = float(np.sqrt(np.mean(r_c ** 2)))

    # 3) Fit Powered (a_z, b_z, c_z) on full COAST runs + powered segment of BRAKE runs
    pow_runs = []
    for name in all_names:
        cut = detect_cutoff_ms(name)
        kind = "SHORT_BRAKE" if "BRAKE" in name else "COAST"
        t, yaw_enc, _, u_diff, st, _ = build_grid(load_run(name), cut, kind)
        if kind == "SHORT_BRAKE":
            m = t <= cut
            pow_runs.append((name, t[m], yaw_enc[m], u_diff[m], st[m]))
        else:
            pow_runs.append((name, t, yaw_enc, u_diff, st))

    def res_pow(x):
        a, b, c = x
        out = []
        for _, t, y, u, st in pow_runs:
            yh = sim_yaw(t, y[0], 0.0, u, st, a, b, c, p_z, q_z)
            out.append(np.degrees(yh - y))
        return np.concatenate(out)

    x_p, r_p = lm_least_squares(res_pow, [15.0, 3.0, 10.0], [1.0, 0.05, 0.0], [200.0, 50.0, 200.0])
    a_z, b_z, c_z = float(x_p[0]), float(x_p[1]), float(x_p[2])
    pow_rmse_deg = float(np.sqrt(np.mean(r_p ** 2)))

    # 4) Also fit Powered (a_z_imu, b_z_imu, c_z_imu) directly on unclipped MPU6050 yaw!
    imu_runs = []
    for name in all_names:
        cut = detect_cutoff_ms(name)
        kind = "SHORT_BRAKE" if "BRAKE" in name else "COAST"
        t, _, yaw_imu_deg, u_diff, st, _ = build_grid(load_run(name), cut, kind)
        m = (np.abs(yaw_imu_deg) < 310.0) & (t <= cut)
        if np.sum(m) > 40:
            imu_runs.append((name, t[m], np.radians(yaw_imu_deg[m]), u_diff[m], st[m]))

    def res_imu(x):
        a, b, c = x
        out = []
        for _, t, y, u, st in imu_runs:
            yh = sim_yaw(t, y[0], 0.0, u, st, a, b, c, p_z, q_z)
            out.append(np.degrees(yh - y))
        return np.concatenate(out)

    x_i, r_i = lm_least_squares(res_imu, [a_z, b_z, c_z], [1.0, 0.05, 0.0], [200.0, 50.0, 200.0])
    a_z_imu, b_z_imu, c_z_imu = float(x_i[0]), float(x_i[1]), float(x_i[2])
    imu_rmse_deg = float(np.sqrt(np.mean(r_i ** 2)))

    # 5) Evaluate SHORT_BRAKE during pivot (encoder yaw)
    brk_segs = []
    for name in brake_names:
        cut = detect_cutoff_ms(name)
        t, yaw_enc, _, _, _, _ = build_grid(load_run(name), cut, "SHORT_BRAKE")
        idx = np.where(t >= cut + 2)[0]
        t_s = t[idx] - t[idx[0]]
        y_s = yaw_enc[idx]
        w0 = float(np.polyfit(t_s[:20] * 0.001, y_s[:20], 1)[0])
        brk_segs.append((name, t_s, y_s, w0))

    def res_brk(x):
        b_brk = x[0]
        out = []
        for _, t_s, y_s, w0 in brk_segs:
            st = np.full(len(t_s), 2, dtype=int)
            u0 = np.zeros(len(t_s))
            yh = sim_yaw(t_s, y_s[0], w0, u0, st, a_z, b_z, c_z, p_z, q_z, b_brk)
            out.append(np.degrees(yh - y_s))
        return np.concatenate(out)

    b_brk_fit, r_brk = lm_least_squares(res_brk, [b_z], [0.1], [60.0])
    b_brk_ideal_rmse = float(np.sqrt(np.mean(res_brk([b_z]) ** 2)))
    b_brk_fit_rmse = float(np.sqrt(np.mean(r_brk ** 2)))

    # 6) Physical yaw inertia I_z_eff (including motor/wheel inertia mapped through B/2r)
    # Torque about Z: tau_z = (B/2)*(F_R - F_L) = (B/(2*r)) * (Kt/R) * (u_R - u_L) - back-EMF - friction
    # Therefore: d(omega_z)/dt = [(B*Kt)/(2*r*R*I_z_eff)] * (u_R - u_L) - ...
    coeff_I = (TRACK_B_M * Kt) / (2.0 * WHEEL_R_M * R)
    Iz_eff_enc = coeff_I / a_z
    Iz_eff_imu = coeff_I / a_z_imu
    # Motor+wheel reflected yaw inertia: 2 * J0 * (B / (2r))^2
    Iz_wheels = 2.0 * J0_avg * ((TRACK_B_M / (2.0 * WHEEL_R_M)) ** 2)
    Iz_body_est_enc = Iz_eff_enc - Iz_wheels
    Iz_body_est_imu = Iz_eff_imu - Iz_wheels
    # Typical uniform rectangular plate 119 g, 8x10 cm: m*(L^2+W^2)/12
    Iz_plate_ref = 0.119 * (0.08 ** 2 + 0.10 ** 2) / 12.0

    # Effective yaw resistance torques
    tau_res_pow_mNm = c_z * Iz_eff_enc * 1000.0
    tau_res_coast_mNm = q_z * Iz_eff_enc * 1000.0
    B_z_Nm_s_rad = p_z * Iz_eff_enc

    # Mean IMU/Encoder ratio
    ratios = [s["imu_over_enc"] for s in slip_stats if s["imu_over_enc"] > 0]
    mean_imu_enc = float(np.mean(ratios)) if ratios else 0.0

    report = {
        "constants": {
            "track_B_m": TRACK_B_M,
            "wheel_r_m": WHEEL_R_M,
            "R_ohm": R,
            "Kt_Nm_A": round(Kt, 6),
            "J0_wheel_kg_m2": round(J0_avg, 8),
            "Iz_wheels_reflected_kg_m2": round(Iz_wheels, 7),
            "Iz_plate_119g_8x10cm_ref_kg_m2": round(Iz_plate_ref, 7),
        },
        "encoder_fit": {
            "a_z": round(a_z, 4),
            "b_z": round(b_z, 4),
            "c_z": round(c_z, 4),
            "p_z": round(p_z, 4),
            "q_z": round(q_z, 4),
            "coast_rmse_deg": round(coast_rmse_deg, 2),
            "powered_rmse_deg": round(pow_rmse_deg, 2),
            "Iz_eff_kg_m2": round(Iz_eff_enc, 7),
            "Iz_body_est_kg_m2": round(Iz_body_est_enc, 7),
            "B_z_Nm_s_rad": round(B_z_Nm_s_rad, 7),
            "tau_res_powered_mNm": round(tau_res_pow_mNm, 3),
            "tau_res_coast_mNm": round(tau_res_coast_mNm, 3),
        },
        "imu_fit_unclipped": {
            "a_z": round(a_z_imu, 4),
            "b_z": round(b_z_imu, 4),
            "c_z": round(c_z_imu, 4),
            "powered_rmse_deg": round(imu_rmse_deg, 2),
            "Iz_eff_kg_m2": round(Iz_eff_imu, 7),
            "Iz_body_est_kg_m2": round(Iz_body_est_imu, 7),
        },
        "short_brake_yaw": {
            "ideal_b_z": round(b_z, 4),
            "ideal_rmse_deg": round(b_brk_ideal_rmse, 2),
            "fitted_b_brk": round(float(b_brk_fit[0]), 4),
            "fitted_rmse_deg": round(b_brk_fit_rmse, 2),
        },
        "imu_vs_encoder": {
            "mean_ratio_imu_over_enc": round(mean_imu_enc, 3),
            "per_run": slip_stats,
        },
    }
    out = DATA_DIR / "yaw_fit_report.json"
    out.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print("=== Phase 2.2 Yaw Dynamics Fit (12 runs) ===")
    print(f"  Encoder ODE: a_z={a_z:.4f}, b_z={b_z:.4f}, c_z={c_z:.4f} (RMSE={pow_rmse_deg:.2f}°)")
    print(f"  Coast   ODE: p_z={p_z:.4f}, q_z={q_z:.4f} (RMSE={coast_rmse_deg:.2f}°)")
    print(f"  IMU     ODE: a_z={a_z_imu:.4f}, b_z={b_z_imu:.4f}, c_z={c_z_imu:.4f} (RMSE={imu_rmse_deg:.2f}°)")
    print(f"  Iz_eff (enc): {Iz_eff_enc:.4e} kg·m²  | Iz_body≈{Iz_body_est_enc:.4e}")
    print(f"  Iz_eff (imu): {Iz_eff_imu:.4e} kg·m²  | Iz_body≈{Iz_body_est_imu:.4e}")
    print(f"  Ref: Iz_wheels={Iz_wheels:.4e} | Iz_plate(119g,8x10cm)={Iz_plate_ref:.4e} (total≈{Iz_wheels+Iz_plate_ref:.4e})")
    print(f"  tau_res: powered={tau_res_pow_mNm:.3f} mN·m | coast={tau_res_coast_mNm:.3f} mN·m | B_z={B_z_Nm_s_rad:.3e}")
    print(f"  SHORT_BRAKE yaw: ideal b_z={b_z:.3f} (RMSE={b_brk_ideal_rmse:.2f}°) -> fit b_brk={float(b_brk_fit[0]):.3f} (RMSE={b_brk_fit_rmse:.2f}°)")
    print(f"  Mean IMU/Encoder yaw ratio (unclipped <310°): {mean_imu_enc:.3f}")
    for s in slip_stats:
        print(f"    {s['id']:22s}: IMU={s['imu_deg']:+7.1f}° ENC={s['enc_deg']:+7.1f}° ratio={s['imu_over_enc']:.3f} (t={s['t_unclipped_ms']}ms)")
    print(f"Saved: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
