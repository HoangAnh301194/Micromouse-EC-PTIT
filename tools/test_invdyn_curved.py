#!/usr/bin/env python3
"""Phase 2.3 Curved Motion (Circular Arcs, Coupled v + omega) 1 kHz test & analysis.

Uses existing firmware v16 (MTEST_MODE_HR_INVDYN) with simultaneous v_ref != 0 and
omega_ref != 0 — NO reflash needed. All arcs stay inside a ~0.5 x 0.5 m area (R = 10..14 cm).

Computes:
  - v_RMSE (mm/s), w_RMSE (deg/s)
  - Lateral acceleration a_lat = v * omega (m/s^2)
  - Effective radius R_meas = v_avg / omega_avg vs R_ref
  - IMU vs Encoder yaw ratio (lateral/longitudinal slip indicator)
  - Peak PWM and VM sag
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vm_1khz_debug import SPPLink, detect_outgoing_port, save_csv

MM_PER_COUNT = 0.397079
WHEEL_R_M = 0.017
TRACK_B_M = 0.084
RAD_PER_COUNT = (2.0 * math.pi) / 269.0
YAW_DEG_PER_DIFF_CNT = math.degrees((WHEEL_R_M / TRACK_B_M) * RAD_PER_COUNT)

CURVED_TESTS = [
    {"id": "CV_CIR_R12_CCW_SLOW", "R_mm": 120.0, "cmd": "v16,300,143,1200,180,0;",
     "desc": "Cung R=120mm CCW | v=0.30 m/s, w=143°/s (a_lat=0.75 m/s²)"},
    {"id": "CV_CIR_R12_CW_SLOW", "R_mm": 120.0, "cmd": "v16,300,-143,1200,180,0;",
     "desc": "Cung R=120mm CW  | v=0.30 m/s, w=-143°/s (a_lat=0.75 m/s²)"},
    {"id": "CV_CIR_R12_CCW_MED", "R_mm": 120.0, "cmd": "v16,450,215,1200,180,0;",
     "desc": "Cung R=120mm CCW | v=0.45 m/s, w=215°/s (a_lat=1.69 m/s²)"},
    {"id": "CV_CIR_R12_CW_MED", "R_mm": 120.0, "cmd": "v16,450,-215,1200,180,0;",
     "desc": "Cung R=120mm CW  | v=0.45 m/s, w=-215°/s (a_lat=1.69 m/s²)"},
    {"id": "CV_CIR_R10_CCW_FAST", "R_mm": 100.0, "cmd": "v16,550,315,1100,180,0;",
     "desc": "Cung R=100mm CCW | v=0.55 m/s, w=315°/s (a_lat=3.02 m/s², ~290°)"},
    {"id": "CV_CIR_R10_CW_FAST", "R_mm": 100.0, "cmd": "v16,550,-315,1100,180,0;",
     "desc": "Cung R=100mm CW  | v=0.55 m/s, w=-315°/s (a_lat=3.02 m/s², ~290°)"},
    {"id": "CV_CIR_R14_CCW_FAST", "R_mm": 140.0, "cmd": "v16,650,266,1100,180,0;",
     "desc": "Cung R=140mm CCW | v=0.65 m/s, w=266°/s (a_lat=3.02 m/s², ~245°)"},
    {"id": "CV_CIR_R14_CW_FAST", "R_mm": 140.0, "cmd": "v16,650,-266,1100,180,0;",
     "desc": "Cung R=140mm CW  | v=0.65 m/s, w=-266°/s (a_lat=3.02 m/s², ~245°)"},
]


def analyze_curved(test: dict, rows: list[dict[str, int]], end_fields: dict[str, str]) -> dict:
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    vm_start = rows[0]["vbat_mv"] if rows else 0
    vm_min = min(vms) if vms else 0
    dt_ok = sum(1 for i in range(1, len(rows)) if rows[i]["t_ms"] - rows[i - 1]["t_ms"] == 1)

    v_errs = [0.5 * (r["pps_l"] + r["pps_r"]) * MM_PER_COUNT - r["ref_l"] for r in rows]
    v_rmse = math.sqrt(sum(e * e for e in v_errs) / max(1, len(v_errs)))

    w_errs = []
    w_meas_cruise = []
    v_meas_cruise = []
    for i in range(10, len(rows)):
        dt_s = (rows[i]["t_ms"] - rows[i - 10]["t_ms"]) * 0.001
        if dt_s <= 0 or abs(rows[i]["yaw_cd"]) >= 31500 or abs(rows[i - 10]["yaw_cd"]) >= 31500:
            continue
        w_m = (rows[i]["yaw_cd"] - rows[i - 10]["yaw_cd"]) / 100.0 / dt_s
        w_errs.append(w_m - rows[i]["ref_r"])
        t = rows[i]["t_ms"]
        if 250 <= t <= (rows[-1]["t_ms"] - 220):
            w_meas_cruise.append(w_m)
            v_meas_cruise.append(0.5 * (rows[i]["pps_l"] + rows[i]["pps_r"]) * MM_PER_COUNT)

    w_rmse = math.sqrt(sum(e * e for e in w_errs) / max(1, len(w_errs))) if w_errs else 0.0
    v_avg = sum(v_meas_cruise) / max(1, len(v_meas_cruise))
    w_avg_dps = sum(w_meas_cruise) / max(1, len(w_meas_cruise))
    w_avg_rad = math.radians(w_avg_dps)
    r_meas_mm = abs(v_avg / w_avg_rad) if abs(w_avg_rad) > 0.2 else 0.0
    a_lat = abs((v_avg * 0.001) * w_avg_rad)

    end_yaw_imu = (rows[-1]["yaw_cd"] if rows else 0) / 100.0
    end_yaw_enc = ((rows[-1]["cnt_r"] - rows[-1]["cnt_l"]) * YAW_DEG_PER_DIFF_CNT) if rows else 0.0
    imu_enc_ratio = (end_yaw_imu / end_yaw_enc) if (abs(end_yaw_enc) > 20 and abs(end_yaw_imu) < 315) else 0.0
    peak_pwm = max((max(abs(r["pwm_l"]), abs(r["pwm_r"])) for r in rows), default=0)

    return {
        "id": test["id"],
        "cmd": test["cmd"],
        "R_ref_mm": test["R_mm"],
        "R_meas_mm": round(r_meas_mm, 1),
        "a_lat_m_s2": round(a_lat, 2),
        "samples": len(rows),
        "exact_1ms_steps": dt_ok,
        "reason": end_fields.get("reason", "?"),
        "v_rmse_mm_s": round(v_rmse, 1),
        "w_rmse_dps": round(w_rmse, 1),
        "end_yaw_imu_deg": round(end_yaw_imu, 2),
        "end_yaw_enc_deg": round(end_yaw_enc, 2),
        "imu_over_enc": round(imu_enc_ratio, 3),
        "peak_pwm": peak_pwm,
        "vm_start_mv": vm_start,
        "vm_min_mv": vm_min,
        "sag_mv": vm_start - vm_min,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Phase 2.3 circular arc 1 kHz test.")
    ap.add_argument("--port", default=None)
    ap.add_argument("--out", default="results/invdyn_curved_1khz_20261223")
    ap.add_argument("--only", nargs="*", default=None)
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not auto-detect Classic SPP port. Pass --port COMx.", file=sys.stderr)
        return 2

    tests = CURVED_TESTS
    if args.only:
        wanted = set(args.only)
        tests = [t for t in CURVED_TESTS if t["id"] in wanted]

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []

    print(f"Connecting to {port}...", flush=True)
    link = SPPLink(port)
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}", flush=True)
        link.navigate_to_1box_enc()
        print(f"Menu ready | Out: {out_dir} | {len(tests)} curved arc tests\n", flush=True)
        for idx, t in enumerate(tests, 1):
            print(f"[{idx}/{len(tests)}] {t['id']}: {t['desc']}", flush=True)
            rows, end_fields = link.run_mtest(t["cmd"], timeout_s=45.0)
            save_csv(out_dir / f"{t['id']}.csv", rows)
            s = analyze_curved(t, rows, end_fields)
            results.append(s)
            print(
                f"  -> {s['reason']} | n={s['samples']} | R={s['R_meas_mm']}/{s['R_ref_mm']} mm | "
                f"a_lat={s['a_lat_m_s2']} m/s² | yaw={s['end_yaw_imu_deg']:+.1f}° (enc {s['end_yaw_enc_deg']:+.1f}°, ratio={s['imu_over_enc']}) | "
                f"v_RMSE={s['v_rmse_mm_s']} mm/s | w_RMSE={s['w_rmse_dps']} °/s | peakPWM={s['peak_pwm']} | VM={s['vm_start_mv']}->{s['vm_min_mv']}",
                flush=True,
            )
            if s["reason"] != "DONE":
                print(f"SAFETY ABORT: {s['reason']}", flush=True)
                break
            time.sleep(0.8)
    except KeyboardInterrupt:
        try:
            link.write(b"P")
        except Exception:
            pass
        return 130
    finally:
        link.close()

    (out_dir / "summary.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nSaved summary: {out_dir / 'summary.json'}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
