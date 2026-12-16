#!/usr/bin/env python3
"""Validate packaged Motor Physics Model v1.0 against ALL 94 experimental 1 kHz CSVs."""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from motor_physics_model_v1 import MotorParams, MotorPhysicsModelV1


def eval_csv(path: Path, side: str, params: MotorParams, group: str) -> dict:
    rows = list(csv.DictReader(path.open(encoding="utf-8")))
    m = MotorPhysicsModelV1(params)
    rad_per_cnt = params.rad_per_count
    mm_per_cnt = (math.pi * params.wheel_diameter_mm) / params.cpr

    pwm_key = "pwm_l" if side == "L" else "pwm_r"
    pps_key = "pps_l" if side == "L" else "pps_r"
    cnt_key = "cnt_l" if side == "L" else "cnt_r"

    pps_meas, pps_pred, cnt_meas, cnt_pred = [], [], [], []
    t_8k_m, t_8k_p = -1, -1
    t_coast_start = None
    t_stop_m, t_stop_p = -1, -1

    for r in rows:
        t_ms = int(r["t_ms"])
        pwm = float(r[pwm_key])
        vbat = float(r["vbat_mv"]) / 1000.0
        out = m.step(0.001, pwm, vbat)
        pm = float(r[pps_key])
        cm = float(r[cnt_key])
        pp = float(out["pps_ema"])
        cp = float(out["counts"])
        pps_meas.append(pm); pps_pred.append(pp)
        cnt_meas.append(cm); cnt_pred.append(cp)
        if t_8k_m < 0 and pm >= 8000:
            t_8k_m = t_ms
        if t_8k_p < 0 and float(out["pps"]) >= 8000:
            t_8k_p = t_ms
        if group == "Coast_Multi":
            if t_ms > 400 and pwm == 0 and t_coast_start is None:
                t_coast_start = t_ms
            if t_coast_start is not None:
                if t_stop_m < 0 and abs(pm) <= 10:
                    t_stop_m = t_ms - t_coast_start
                if t_stop_p < 0 and abs(float(out["pps"])) <= 10:
                    t_stop_p = t_ms - t_coast_start

    pm_a = np.array(pps_meas); pp_a = np.array(pps_pred)
    cm_a = np.array(cnt_meas); cp_a = np.array(cnt_pred)
    span_pps = float(np.max(pm_a) - np.min(pm_a))
    rmse_pps = float(np.sqrt(np.mean((pm_a - pp_a) ** 2)))
    nrmse = (100.0 * rmse_pps / span_pps) if span_pps > 50.0 else None
    rmse_cnt = float(np.sqrt(np.mean((cm_a - cp_a) ** 2)))
    end_err_cnt = float(cm_a[-1] - cp_a[-1])
    brk_meas = abs(cm_a[-1]) >= 5.0
    brk_pred = abs(cp_a[-1]) >= 5.0

    return {
        "group": group, "file": path.name, "side": side,
        "samples": len(rows),
        "rmse_pps": round(rmse_pps, 2),
        "nrmse_pct": round(nrmse, 3) if nrmse is not None else "",
        "rmse_cnt": round(rmse_cnt, 2),
        "end_cnt_meas": int(round(cm_a[-1])),
        "end_cnt_pred": round(float(cp_a[-1]), 1),
        "end_err_mm": round(end_err_cnt * mm_per_cnt, 2),
        "t_8k_err_ms": (t_8k_p - t_8k_m) if (t_8k_m > 0 and t_8k_p > 0) else "",
        "coast_stop_err_ms": (t_stop_p - t_stop_m) if (t_stop_m > 0 and t_stop_p > 0) else "",
        "moved_meas": int(brk_meas), "moved_pred": int(brk_pred),
        "brk_match": int(brk_meas == brk_pred),
    }


def main() -> int:
    pl = MotorParams.from_json("L")
    pr = MotorParams.from_json("R")
    results = []

    # 1. Dataset A (4 files x 2 sides = 8 evaluations)
    for p in sorted((ROOT / "results/vm_1khz_debug_20261216").glob("*.csv")):
        results.append(eval_csv(p, "L", pl, "Dataset_A"))
        results.append(eval_csv(p, "R", pr, "Dataset_A"))
    # 2. Dataset B Slew Sweep (6 files x 2 sides = 12 evaluations)
    for p in sorted((ROOT / "results/vm_slew_sweep_20261216").glob("*.csv")):
        results.append(eval_csv(p, "L", pl, "Slew_Sweep"))
        results.append(eval_csv(p, "R", pr, "Slew_Sweep"))
    # 3. Staircase (16 files)
    for p in sorted((ROOT / "results/vm_friction_1khz_20261217/staircase").glob("*.csv")):
        side = "L" if "_L_" in p.name else "R"
        results.append(eval_csv(p, side, pl if side == "L" else pr, "Staircase"))
    # 4. Breakaway (60 files)
    for p in sorted((ROOT / "results/vm_friction_1khz_20261217/breakaway").glob("*.csv")):
        side = "L" if "_L_" in p.name else "R"
        results.append(eval_csv(p, side, pl if side == "L" else pr, "Breakaway"))
    # 5. Coast Multi (8 files)
    for p in sorted((ROOT / "results/vm_friction_1khz_20261217/coast_multi").glob("*.csv")):
        side = "L" if "_L_" in p.name else "R"
        results.append(eval_csv(p, side, pl if side == "L" else pr, "Coast_Multi"))

    out_csv = ROOT / "results/motor_system_identification_phase1_1/validation_all_94_files.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
        w.writeheader(); w.writerows(results)

    # Summary printout
    print(f"TOTAL_EVALUATIONS={len(results)} (from 94 CSV files)")
    for grp in ("Dataset_A", "Slew_Sweep", "Staircase", "Breakaway", "Coast_Multi"):
        sub = [r for r in results if r["group"] == grp]
        nrmses = [r["nrmse_pct"] for r in sub if r["nrmse_pct"] != ""]
        cnts = [r["rmse_cnt"] for r in sub]
        brk_acc = 100.0 * sum(r["brk_match"] for r in sub) / len(sub)
        max_n = f"{max(nrmses):.3f}%" if nrmses else "n/a"
        mean_n = f"{sum(nrmses)/len(nrmses):.3f}%" if nrmses else "n/a"
        print(f"  {grp:12s}: n={len(sub):2d} mean_NRMSE={mean_n} max_NRMSE={max_n} mean_cnt_RMSE={sum(cnts)/len(cnts):.2f} brk_acc={brk_acc:.1f}%")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
