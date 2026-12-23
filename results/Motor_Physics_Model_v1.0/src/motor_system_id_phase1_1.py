#!/usr/bin/env python3
"""Phase 1.1 Motor System Identification: TASK 1-4 analysis, friction & re-ID.

Combines:
  - Phase 1 datasets: results/vm_1khz_debug_20261216/, results/vm_slew_sweep_20261216/
  - Phase 1.1 datasets: results/vm_friction_1khz_20261217/{staircase,breakaway,coast_multi}/

Outputs all tables, JSON, and figures to results/motor_system_identification_phase1_1/.
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path
from typing import Any

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from motor_system_identification import (
    RunData,
    TS_DEFAULT,
    evaluate_run,
    fit_coast_side,
    fit_powered_side,
    load_run_csv,
    reconstruct_physical_params,
)


def extract_staircase_points(stair_dir: Path, cpr: int) -> list[dict[str, Any]]:
    """Extract steady-state (last 80 ms of each step) from STAIR_* CSVs."""
    rad_per_cnt = (2.0 * math.pi) / float(cpr)
    bands = {
        "LOW_ASC": ([10, 20, 30, 40, 50, 75], 200),
        "MID_ASC": ([100, 150, 200, 300, 400], 240),
        "LOW_DESC": ([75, 50, 40, 30, 20, 10], 200),
        "MID_DESC": ([400, 300, 200, 150, 100], 240),
    }
    rows_out = []
    for p in sorted(stair_dir.glob("STAIR_*.csv")):
        parts = p.stem.split("_")  # STAIR, L/R, POS/NEG, LOW/MID, ASC/DESC
        side, dname, bkey = parts[1], parts[2], f"{parts[3]}_{parts[4]}"
        sgn = 1 if dname == "POS" else -1
        levels, step_ms = bands[bkey]
        run = load_run_csv(p, "Staircase", cpr)
        cnt = run.cnt_l if side == "L" else run.cnt_r
        vm = run.vbat_v
        u_arr = run.u_l if side == "L" else run.u_r
        for i, mag in enumerate(levels):
            t0 = i * step_ms + 1
            t1 = (i + 1) * step_ms
            # Steady-state window: last 80 ms of step
            m = (run.t_ms >= t1 - 79) & (run.t_ms <= t1)
            idx_a = int(np.flatnonzero(run.t_ms >= t1 - 79)[0])
            idx_b = int(np.flatnonzero(run.t_ms <= t1)[-1])
            dt_s = (run.t_ms[idx_b] - run.t_ms[idx_a]) * TS_DEFAULT
            w_ss = ((cnt[idx_b] - cnt[idx_a]) * rad_per_cnt) / max(dt_s, 1e-6)
            pps_ss = (cnt[idx_b] - cnt[idx_a]) / max(dt_s, 1e-6)
            u_ss = float(np.mean(u_arr[m]))
            rows_out.append({
                "side": side, "dir": dname, "direction": "ASC" if "ASC" in bkey else "DESC",
                "pwm_permille": sgn * mag, "pwm_mag": mag,
                "vm_mean_V": round(float(np.mean(vm[m])), 4),
                "u_V": round(u_ss, 4),
                "omega_rad_s": round(float(w_ss), 3),
                "pps": round(float(pps_ss), 1),
                "abs_omega": round(abs(float(w_ss)), 3),
                "abs_u": round(abs(u_ss), 4),
            })
    return rows_out


def analyze_breakaway(brk_dir: Path, cpr: int) -> list[dict[str, Any]]:
    """Summarize 3-repeat step-from-rest breakaway trials."""
    rad_per_cnt = (2.0 * math.pi) / float(cpr)
    grouped: dict[tuple[str, str, int], list[dict[str, Any]]] = {}
    for p in sorted(brk_dir.glob("BRK_*.csv")):
        parts = p.stem.split("_")  # BRK, L/R, POS/NEG, pwm, r1
        side, dname, pwm_mag = parts[1], parts[2], int(parts[3])
        run = load_run_csv(p, "Breakaway", cpr)
        cnt = run.cnt_l if side == "L" else run.cnt_r
        u_arr = run.u_l if side == "L" else run.u_r
        moved = abs(float(cnt[-1])) >= 5.0
        # Steady speed in last 80 ms if moved
        idx_a = int(np.flatnonzero(run.t_ms >= 170)[0])
        idx_b = len(run.t_ms) - 1
        w_end = ((cnt[idx_b] - cnt[idx_a]) * rad_per_cnt) / ((run.t_ms[idx_b] - run.t_ms[idx_a]) * TS_DEFAULT)
        nz = np.flatnonzero(np.abs(u_arr) > 0.01)
        u_mean = float(np.mean(np.abs(u_arr[nz]))) if len(nz) else 0.0
        grouped.setdefault((side, dname, pwm_mag), []).append({
            "cnt_end": float(cnt[-1]), "moved": moved, "w_end": abs(float(w_end)), "u_V": u_mean
        })

    out = []
    for (side, dname, pwm_mag), trials in sorted(grouped.items()):
        n_moved = sum(1 for t in trials if t["moved"])
        out.append({
            "side": side, "dir": dname, "pwm_permille": pwm_mag,
            "u_mean_V": round(float(np.mean([t["u_V"] for t in trials])), 4),
            "repeats": len(trials), "moved_count": n_moved,
            "cnt_end_list": [int(t["cnt_end"]) for t in trials],
            "omega_end_mean": round(float(np.mean([t["w_end"] for t in trials])), 2),
            "omega_end_std": round(float(np.std([t["w_end"] for t in trials])), 2),
        })
    return out


def main() -> int:
    cpr = 269
    r_ohm = 12.2
    mm_per_rad = 17.0
    out_dir = Path("results/motor_system_identification_phase1_1")
    fig_dir = out_dir / "figures"
    out_dir.mkdir(parents=True, exist_ok=True)
    fig_dir.mkdir(parents=True, exist_ok=True)

    # Load all datasets
    ds_a = {p.stem: load_run_csv(p, "Dataset_A", cpr) for p in sorted(Path("results/vm_1khz_debug_20261216").glob("*.csv"))}
    ds_b = {p.stem: load_run_csv(p, "Dataset_B", cpr) for p in sorted(Path("results/vm_slew_sweep_20261216").glob("*.csv"))}
    ds_coast = {p.stem: load_run_csv(p, "Coast_Multi", cpr) for p in sorted(Path("results/vm_friction_1khz_20261217/coast_multi").glob("*.csv"))}
    ds_stair = {p.stem: load_run_csv(p, "Staircase", cpr) for p in sorted(Path("results/vm_friction_1khz_20261217/staircase").glob("*.csv"))}
    ds_brk = {p.stem: load_run_csv(p, "Breakaway", cpr) for p in sorted(Path("results/vm_friction_1khz_20261217/breakaway").glob("*.csv"))}

    t1, t2 = ds_a["T1_INSTANT_STEP_COAST"], ds_a["T2_SLEW20_STEP_COAST"]
    t3, t4 = ds_a["T3_INSTANT_REVERSAL"], ds_a["T4_PID_TRANSITION"]

    # 1. TASK 1 fair comparison on Phase 1 data
    task1_rows = []
    for side in ("L", "R"):
        coast_p1 = fit_coast_side([t1, t2], side, "cv")
        p1, q1 = coast_p1["p"], coast_p1["q"]
        f_c0 = fit_powered_side([t1, t2], side, p1, q1, mode="M0", R=r_ohm)
        f_free = fit_powered_side([t1, t2], side, p1, q1, mode="unconstrained", R=r_ohm)
        f_con = fit_powered_side([t1, t2], side, p1, q1, mode="constrained", R=r_ohm)
        for mname, fobj, cval in (("c=0_Hybrid", f_c0, 0.0), ("c_free_Phase1", f_free, f_free["c"]), ("c=q_Constrained", f_con, q1)):
            for rname, run in [("T1", t1), ("T2", t2), ("SR_5", ds_b["SR_5"]), ("SR_1000", ds_b["SR_1000"]), ("T3", t3), ("T4", t4)]:
                ev = evaluate_run(run, side, fobj["a"], fobj["b"], cval, p1, q1, model_type="M3")
                task1_rows.append({
                    "side": side, "variant": mname, "test": rname,
                    "a": round(fobj["a"], 2), "b": round(fobj["b"], 3), "c": round(cval, 2),
                    "omega_rmse": round(ev["rmse_omega_sg"], 3), "nrmse_pct": round(ev["nrmse_pct"], 3),
                    "cnt_rmse": round(ev["rmse_theta_rad"] * cpr / (2.0 * math.pi), 2),
                    "end_err_mm": round(ev["end_pos_err_rad"] * mm_per_rad, 2),
                })
    with (out_dir / "task1_c_comparison.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(task1_rows[0].keys())); w.writeheader(); w.writerows(task1_rows)

    # 2. TASK 2 & 3: Staircase & Breakaway analysis
    stair_pts = extract_staircase_points(Path("results/vm_friction_1khz_20261217/staircase"), cpr)
    with (out_dir / "staircase_steady_state.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(stair_pts[0].keys())); w.writeheader(); w.writerows(stair_pts)

    brk_rows = analyze_breakaway(Path("results/vm_friction_1khz_20261217/breakaway"), cpr)
    with (out_dir / "breakaway_repeatability.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(brk_rows[0].keys())); w.writeheader(); w.writerows(brk_rows)

    # 3. TASK 4: Multi-speed Coast-down (250, 450, 650, 850‰ + T1 + T2) & Multi-amplitude Powered re-ID
    phase1_1_summary: dict[str, Any] = {"coast": {}, "powered": {}, "physical": {}, "friction": {}}
    val_rows = []
    comp_rows = []

    for side in ("L", "R"):
        c_runs = [t1, t2] + [ds_coast[f"COAST_{side}_{p}"] for p in (250, 450, 650, 850)]
        coast_p1 = fit_coast_side([t1, t2], side, "cv")
        coast_p11 = fit_coast_side(c_runs, side, "cv")
        p_new, q_new = coast_p11["p"], coast_p11["q"]
        phase1_1_summary["coast"][side] = {
            "phase1_p": coast_p1["p"], "phase1_q": coast_p1["q"], "phase1_corr": coast_p1["corr_pq"],
            "phase1_1_p": p_new, "phase1_1_q": q_new,
            "ci95_p": coast_p11["ci95_p"], "ci95_q": coast_p11["ci95_q"],
            "corr_pq": coast_p11["corr_pq"], "rmse_omega": coast_p11["rmse_omega"], "r2": coast_p11["r2_omega"],
        }

        # Multi-voltage Powered Training set: T1 (1000‰), COAST_250, COAST_450, COAST_650, COAST_850, STAIR_POS_MID_ASC (100..400‰)
        # Keep T2, SR_*, T3, T4, STAIR_POS_MID_DESC, BRK_* as INDEPENDENT validation!
        pow_train = [
            t1,
            ds_coast[f"COAST_{side}_250"],
            ds_coast[f"COAST_{side}_450"],
            ds_coast[f"COAST_{side}_650"],
            ds_coast[f"COAST_{side}_850"],
            ds_stair[f"STAIR_{side}_POS_MID_ASC"],
        ]
        fit_m0 = fit_powered_side(pow_train, side, p_new, q_new, mode="M0", R=r_ohm)
        fit_free = fit_powered_side(pow_train, side, p_new, q_new, mode="unconstrained", R=r_ohm)
        fit_con = fit_powered_side(pow_train, side, p_new, q_new, mode="constrained", R=r_ohm)

        phys_free = reconstruct_physical_params(fit_free["a"], fit_free["b"], fit_free["c"], p_new, q_new, r_ohm, cpr)
        phys_con = reconstruct_physical_params(fit_con["a"], fit_con["b"], q_new, p_new, q_new, r_ohm, cpr)
        phase1_1_summary["powered"][side] = {
            "c0": {k: fit_m0[k] for k in ("a", "b", "c", "condition_number")},
            "free": {k: fit_free[k] for k in ("a", "b", "c", "ci95", "corr", "condition_number")},
            "constrained": {k: fit_con[k] for k in ("a", "b", "c", "ci95", "condition_number")},
        }
        phase1_1_summary["physical"][side] = {"free": phys_free, "constrained": phys_con}

        # Independent Validation across low, mid, and high speeds
        val_set = [
            ("Val_T2", t2),
            ("Val_Slew_1000", ds_b["SR_1000"]),
            ("Val_Slew_20", ds_b["SR_20"]),
            ("Val_Slew_5", ds_b["SR_5"]),
            ("Val_Stair_MidDesc", ds_stair[f"STAIR_{side}_POS_MID_DESC"]),
            ("Val_Brk_150", ds_brk[f"BRK_{side}_POS_150_r1"]),
            ("Stress_Reversal_T3", t3),
            ("Stress_PID4Q_T4", t4),
        ]
        for role, run in val_set:
            ev = evaluate_run(run, side, fit_free["a"], fit_free["b"], fit_free["c"], p_new, q_new, R=r_ohm, model_type="M3")
            val_rows.append({
                "side": side, "role": role, "test": run.name,
                "omega_rmse_rad_s": round(ev["rmse_omega_sg"], 3),
                "nrmse_pct": round(ev["nrmse_pct"], 3),
                "cnt_rmse": round(ev["rmse_theta_rad"] * cpr / (2.0 * math.pi), 2),
                "end_err_mm": round(ev["end_pos_err_rad"] * mm_per_rad, 2),
            })

        # Friction summary from staircase + breakaway
        for dname in ("POS", "NEG"):
            asc = [r for r in stair_pts if r["side"] == side and r["dir"] == dname and r["direction"] == "ASC"]
            desc = [r for r in stair_pts if r["side"] == side and r["dir"] == dname and r["direction"] == "DESC"]
            brk_sub = [r for r in brk_rows if r["side"] == side and r["dir"] == dname]
            v_brk = next((r["u_mean_V"] for r in brk_sub if r["moved_count"] >= 2), None)
            v_brk_first = next((r["u_mean_V"] for r in brk_sub if r["moved_count"] >= 1), None)
            v_run_min = min((r["abs_u"] for r in desc if r["abs_omega"] >= 2.0), default=None)
            phase1_1_summary["friction"][f"{side}_{dname}"] = {
                "breakaway_reliable_V": v_brk, "breakaway_any_V": v_brk_first,
                "min_running_V": v_run_min,
                "omega_at_400pm": next((r["abs_omega"] for r in asc if r["pwm_mag"] == 400), None),
            }

        # Comparison Phase 1 vs Phase 1.1
        comp_rows.append({
            "side": side,
            "p1_a": 660.74 if side == "L" else 659.51, "p11_a": round(fit_free["a"], 2),
            "p1_b": 23.829 if side == "L" else 23.782, "p11_b": round(fit_free["b"], 3),
            "p1_c": 0.0, "p11_c": round(fit_free["c"], 2),
            "p1_p": round(coast_p1["p"], 3), "p11_p": round(p_new, 3),
            "p1_q": round(coast_p1["q"], 2), "p11_q": round(q_new, 2),
            "p1_corr_pq": round(coast_p1["corr_pq"], 4), "p11_corr_pq": round(coast_p11["corr_pq"], 4),
            "p11_kS_V": round(phys_free["kS_V"], 4), "p11_kV": round(phys_free["kV_V_s_rad"], 5),
            "p11_kA": round(phys_free["kA_V_s2_rad"], 6),
        })

    with (out_dir / "validation_phase1_1.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(val_rows[0].keys())); w.writeheader(); w.writerows(val_rows)
    with (out_dir / "phase1_vs_phase1_1.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(comp_rows[0].keys())); w.writeheader(); w.writerows(comp_rows)
    (out_dir / "phase1_1_summary.json").write_text(json.dumps(phase1_1_summary, indent=2), encoding="utf-8")

    # 4. Generate Phase 1.1 figures
    # Fig 1: TASK 1 c=0 vs c=q on T4 & SR_5
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, run, title in ((axes[0], ds_b["SR_5"], "SR_5 (200 ms Slew)"), (axes[1], t4, "T4 (4Q PID Trajectory)")):
        c1 = fit_coast_side([t1, t2], "L", "cv")
        f0 = fit_powered_side([t1, t2], "L", c1["p"], c1["q"], mode="M0")
        fq = fit_powered_side([t1, t2], "L", c1["p"], c1["q"], mode="constrained")
        e0 = evaluate_run(run, "L", f0["a"], f0["b"], 0.0, c1["p"], c1["q"], model_type="M3")
        eq = evaluate_run(run, "L", fq["a"], fq["b"], c1["q"], c1["p"], c1["q"], model_type="M3")
        ax.plot(run.t_s, run.cnt_l - e0["th_hat"] * cpr / (2 * math.pi), label=f"c=0 (Hybrid): RMSE={np.sqrt(np.mean((run.cnt_l - e0['th_hat']*cpr/(2*math.pi))**2)):.1f} cnt")
        ax.plot(run.t_s, run.cnt_l - eq["th_hat"] * cpr / (2 * math.pi), label=f"c=q (Constr): RMSE={np.sqrt(np.mean((run.cnt_l - eq['th_hat']*cpr/(2*math.pi))**2)):.1f} cnt")
        ax.axhline(0, color="k", lw=0.8)
        ax.set_title(f"TASK 1: Cumulative Encoder Error — {title}"); ax.set_xlabel("Time [s]"); ax.set_ylabel("Count Error [counts]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig01_task1_c0_vs_cq.png", dpi=150); plt.close(fig)

    # Fig 2: Voltage vs Omega (10..400‰, ASC vs DESC, POS vs NEG)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5), constrained_layout=True)
    for ax, side, title in ((axes[0], "L", "Left Motor"), (axes[1], "R", "Right Motor")):
        for dname, ls in (("POS", "-o"), ("NEG", "--s")):
            for dr, col in (("ASC", "tab:red" if dname == "POS" else "tab:orange"), ("DESC", "tab:blue" if dname == "POS" else "tab:cyan")):
                sub = sorted([r for r in stair_pts if r["side"] == side and r["dir"] == dname and r["direction"] == dr], key=lambda x: x["pwm_mag"])
                ax.plot([r["abs_u"] for r in sub], [r["abs_omega"] for r in sub], ls, color=col, ms=4, label=f"{dname} {dr}")
        ax.set_title(f"Low-Speed Steady-State |ω| vs |u| — {title}"); ax.set_xlabel("|u| [V]"); ax.set_ylabel("|ω| [rad/s]")
        ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig02_steady_u_vs_omega_low_mid.png", dpi=150); plt.close(fig)

    # Fig 3: Zoom Hysteresis & Deadzone (0..1.5 V) + Breakaway Probability
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 4.8), constrained_layout=True)
    for side, col in (("L", "tab:red"), ("R", "tab:blue")):
        for dr, ls in (("ASC", "-o"), ("DESC", "--^")):
            sub = sorted([r for r in stair_pts if r["side"] == side and r["dir"] == "POS" and r["direction"] == dr and r["pwm_mag"] <= 200], key=lambda x: x["pwm_mag"])
            ax1.plot([r["abs_u"] for r in sub], [r["abs_omega"] for r in sub], ls, color=col, label=f"{side} POS {dr}")
    ax1.set_title("Dead Zone & Hysteresis (0..200‰)"); ax1.set_xlabel("|u| [V]"); ax1.set_ylabel("|ω| [rad/s]"); ax1.grid(True, alpha=0.3); ax1.legend(fontsize=8)
    for side, dname, col, mkr in (("L", "POS", "tab:red", "o"), ("L", "NEG", "tab:orange", "s"), ("R", "POS", "tab:blue", "^"), ("R", "NEG", "tab:cyan", "d")):
        sub = [r for r in brk_rows if r["side"] == side and r["dir"] == dname]
        ax2.plot([r["pwm_permille"] for r in sub], [100.0 * r["moved_count"] / r["repeats"] for r in sub], f"-{mkr}", color=col, label=f"{side} {dname}")
    ax2.set_title("Breakaway Probability (3 Repeats From Rest)"); ax2.set_xlabel("PWM [‰]"); ax2.set_ylabel("Breakaway [%]"); ax2.grid(True, alpha=0.3); ax2.legend(fontsize=8)
    fig.savefig(fig_dir / "fig03_hysteresis_and_breakaway.png", dpi=150); plt.close(fig)

    # Fig 4: Multi-speed Coast-down (250, 450, 650, 850‰)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    for ax, side in ((axes[0], "L"), (axes[1], "R")):
        p_n = phase1_1_summary["coast"][side]["phase1_1_p"]
        q_n = phase1_1_summary["coast"][side]["phase1_1_q"]
        pf = phase1_1_summary["physical"][side]["free"]
        for p in (250, 450, 650, 850):
            r = ds_coast[f"COAST_{side}_{p}"]
            ev = evaluate_run(r, side, pf["a"], pf["b"], pf["c"], p_n, q_n, R=r_ohm, model_type="M3")
            w_m = r.omega_sg_l if side == "L" else r.omega_sg_r
            ax.plot(r.t_s, w_m, alpha=0.75, label=f"{p}‰ Meas")
            ax.plot(r.t_s, ev["w_hat"], "--", lw=1.6)
        ax.set_title(f"Multi-Speed Coast-Down to Zero — {side} (p={p_n:.2f}, q={q_n:.1f})")
        ax.set_xlabel("Time [s]"); ax.set_ylabel("ω [rad/s]"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig04_coast_multi_speed.png", dpi=150); plt.close(fig)

    # Fig 5: Phase 1.1 Validation across T2, SR_5, STAIR_MID_DESC, T4
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    pf_l = phase1_1_summary["physical"]["L"]["free"]
    p_l = phase1_1_summary["coast"]["L"]["phase1_1_p"]
    q_l = phase1_1_summary["coast"]["L"]["phase1_1_q"]
    for ax, run, title in (
        (axes[0, 0], t2, "T2 Slew 20/ms"),
        (axes[0, 1], ds_b["SR_5"], "SR_5 (200 ms Slew)"),
        (axes[1, 0], ds_stair["STAIR_L_POS_MID_DESC"], "STAIR_L_POS_MID_DESC (400->100‰)"),
        (axes[1, 1], t4, "T4 (4Q PID Trajectory)"),
    ):
        ev = evaluate_run(run, "L", pf_l["a"], pf_l["b"], pf_l["c"], p_l, q_l, R=r_ohm, model_type="M3")
        ax.plot(run.t_s, run.omega_sg_l, label="Measured SG [rad/s]")
        ax.plot(run.t_s, ev["w_hat"], "--", lw=1.8, label=f"Phase 1.1 Pred (NRMSE={ev['nrmse_pct']:.2f}%)")
        ax.set_title(title); ax.set_xlabel("Time [s]"); ax.set_ylabel("ω [rad/s]"); ax.grid(True, alpha=0.3); ax.legend(fontsize=8)
    fig.savefig(fig_dir / "fig05_phase1_1_validation.png", dpi=150); plt.close(fig)

    print("PHASE_1_1_COMPLETE")
    for s in ("L", "R"):
        pf = phase1_1_summary["physical"][s]["free"]
        ci = phase1_1_summary["powered"][s]["free"]["ci95"]
        c_info = phase1_1_summary["coast"][s]
        print(f"  {s}: a={pf['a']:.2f}±{ci[0]:.2f} b={pf['b']:.3f}±{ci[1]:.3f} c={pf['c']:.2f}±{ci[2]:.2f} | p={c_info['phase1_1_p']:.3f} q={c_info['phase1_1_q']:.2f} (corr_pq={c_info['corr_pq']:.3f}) | kS={pf['kS_V']:.4f}V kV={pf['kV_V_s_rad']:.5f} kA={pf['kA_V_s2_rad']:.6f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
