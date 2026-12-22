#!/usr/bin/env python3
"""1 kHz A/B hardware test & debug logger for opt-in Inverse Dynamics Controller (v16).

Tests FF-only (wheel=1) vs FF+PI+VMComp (wheel=0) on safe short profiles inside 0.5x0.5 m:
  1. Straight FWD/REV (0.45 m/s, 800 ms, 200 ms ramp -> ~27 cm each way)
  2. In-place Pivot CCW/CW (360 deg/s, 800 ms, 200 ms ramp -> ~216 deg)

Logs full 1 kHz CSV (t_ms, pwm_l/r, pps_l/r, cnt_l/r, ref_l=v_ref_mm_s, ref_r=w_ref_dps,
yaw_cd, vbat_mv) and computes tracking RMSE (linear mm/s & yaw deg/s), VM sag, peak PWM.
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

INVDYN_TESTS = [
    {"id": "ID_FWD_FF_ONLY", "cmd": "v16,450,0,800,200,1;",
     "desc": "TIẾN 0.45 m/s (FF-only, 800 ms, ramp 200 ms) [~27 cm]"},
    {"id": "ID_REV_FF_ONLY", "cmd": "v16,-450,0,800,200,1;",
     "desc": "LÙI -0.45 m/s (FF-only, 800 ms, ramp 200 ms) [~27 cm]"},
    {"id": "ID_FWD_FF_PI", "cmd": "v16,450,0,800,200,0;",
     "desc": "TIẾN 0.45 m/s (FF+PI+VM, 800 ms, ramp 200 ms) [~27 cm]"},
    {"id": "ID_REV_FF_PI", "cmd": "v16,-450,0,800,200,0;",
     "desc": "LÙI -0.45 m/s (FF+PI+VM, 800 ms, ramp 200 ms) [~27 cm]"},
    {"id": "ID_PIV_CCW_FF_ONLY", "cmd": "v16,0,360,800,200,1;",
     "desc": "XOAY CCW 360°/s (FF-only, 800 ms, ramp 200 ms)"},
    {"id": "ID_PIV_CW_FF_ONLY", "cmd": "v16,0,-360,800,200,1;",
     "desc": "XOAY CW -360°/s (FF-only, 800 ms, ramp 200 ms)"},
    {"id": "ID_PIV_CCW_FF_PI", "cmd": "v16,0,360,800,200,0;",
     "desc": "XOAY CCW 360°/s (FF+PI+VM, 800 ms, ramp 200 ms)"},
    {"id": "ID_PIV_CW_FF_PI", "cmd": "v16,0,-360,800,200,0;",
     "desc": "XOAY CW -360°/s (FF+PI+VM, 800 ms, ramp 200 ms)"},
]


INVDYN_TESTS_HS = [
    {"id": "HS_FWD_450_PI", "cmd": "v16,450,0,800,200,0;",
     "desc": "TIẾN 0.45 m/s (tuned FF+PI+VM, 800 ms, ramp 200 ms) [~27 cm]"},
    {"id": "HS_REV_450_PI", "cmd": "v16,-450,0,800,200,0;",
     "desc": "LÙI -0.45 m/s (tuned FF+PI+VM, 800 ms, ramp 200 ms) [~27 cm]"},
    {"id": "HS_FWD_700_PI", "cmd": "v16,700,0,650,200,0;",
     "desc": "TIẾN 0.70 m/s (tuned FF+PI+VM, 650 ms, ramp 200 ms) [~31.5 cm]"},
    {"id": "HS_REV_700_PI", "cmd": "v16,-700,0,650,200,0;",
     "desc": "LÙI -0.70 m/s (tuned FF+PI+VM, 650 ms, ramp 200 ms) [~31.5 cm]"},
    {"id": "HS_FWD_900_PI", "cmd": "v16,900,0,560,180,0;",
     "desc": "TIẾN 0.90 m/s (tuned FF+PI+VM, 560 ms, ramp 180 ms) [~34 cm]"},
    {"id": "HS_REV_900_PI", "cmd": "v16,-900,0,560,180,0;",
     "desc": "LÙI -0.90 m/s (tuned FF+PI+VM, 560 ms, ramp 180 ms) [~34 cm]"},
    {"id": "HS_PIV_CCW_540_PI", "cmd": "v16,0,540,700,180,0;",
     "desc": "XOAY CCW 540°/s (tuned FF+PI+VM, 700 ms, ramp 180 ms) [~281°]"},
    {"id": "HS_PIV_CW_540_PI", "cmd": "v16,0,-540,700,180,0;",
     "desc": "XOAY CW -540°/s (tuned FF+PI+VM, 700 ms, ramp 180 ms) [~281°]"},
    {"id": "HS_PIV_CCW_720_PI", "cmd": "v16,0,720,600,180,0;",
     "desc": "XOAY CCW 720°/s (tuned FF+PI+VM, 600 ms, ramp 180 ms) [~302°]"},
    {"id": "HS_PIV_CW_720_PI", "cmd": "v16,0,-720,600,180,0;",
     "desc": "XOAY CW -720°/s (tuned FF+PI+VM, 600 ms, ramp 180 ms) [~302°]"},
]


def analyze_run(test: dict, rows: list[dict[str, int]], end_fields: dict[str, str]) -> dict:
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    vm_start = rows[0]["vbat_mv"] if rows else 0
    vm_min = min(vms) if vms else 0
    dt_ok = sum(1 for i in range(1, len(rows)) if rows[i]["t_ms"] - rows[i - 1]["t_ms"] == 1)

    # Linear velocity error (mm/s)
    v_errs = [0.5 * (r["pps_l"] + r["pps_r"]) * MM_PER_COUNT - r["ref_l"] for r in rows]
    v_rmse = math.sqrt(sum(e * e for e in v_errs) / max(1, len(v_errs)))

    # Yaw rate from raw yaw_cd derivative (smoothed over 10 ms)
    w_errs = []
    for i in range(10, len(rows)):
        dt_s = (rows[i]["t_ms"] - rows[i - 10]["t_ms"]) * 0.001
        if dt_s <= 0:
            continue
        if abs(rows[i]["yaw_cd"]) >= 31500 or abs(rows[i - 10]["yaw_cd"]) >= 31500:
            continue
        w_meas = (rows[i]["yaw_cd"] - rows[i - 10]["yaw_cd"]) / 100.0 / dt_s
        w_errs.append(w_meas - rows[i]["ref_r"])
    w_rmse = math.sqrt(sum(e * e for e in w_errs) / max(1, len(w_errs))) if w_errs else 0.0

    dist_l = round(rows[-1]["cnt_l"] * MM_PER_COUNT, 1) if rows else 0.0
    dist_r = round(rows[-1]["cnt_r"] * MM_PER_COUNT, 1) if rows else 0.0
    end_yaw = round((rows[-1]["yaw_cd"] if rows else 0) / 100.0, 2)
    peak_pwm = max((max(abs(r["pwm_l"]), abs(r["pwm_r"])) for r in rows), default=0)

    return {
        "id": test["id"],
        "cmd": test["cmd"],
        "samples": len(rows),
        "exact_1ms_steps": dt_ok,
        "reason": end_fields.get("reason", "?"),
        "dist_l_mm": dist_l,
        "dist_r_mm": dist_r,
        "end_yaw_deg": end_yaw,
        "v_rmse_mm_s": round(v_rmse, 1),
        "w_rmse_dps": round(w_rmse, 1),
        "peak_pwm": peak_pwm,
        "vm_start_mv": vm_start,
        "vm_min_mv": vm_min,
        "sag_mv": vm_start - vm_min,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="1 kHz A/B test for Inverse Dynamics Controller.")
    ap.add_argument("--port", default=None)
    ap.add_argument("--suite", choices=("ab", "highspeed"), default="ab")
    ap.add_argument("--out", default="results/invdyn_test_1khz_20261223")
    ap.add_argument("--only", nargs="*", default=None)
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not auto-detect Classic SPP port. Pass --port COMx.", file=sys.stderr)
        return 2

    base_tests = INVDYN_TESTS_HS if args.suite == "highspeed" else INVDYN_TESTS
    tests = base_tests
    if args.only:
        wanted = set(args.only)
        tests = [t for t in base_tests if t["id"] in wanted]

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []

    print(f"Connecting to {port}...", flush=True)
    link = SPPLink(port)
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}", flush=True)
        link.navigate_to_1box_enc()
        print(f"Menu ready: 1 Box Forward -> Encoder Only | Out: {out_dir}\n", flush=True)
        for idx, t in enumerate(tests, 1):
            print(f"[{idx}/{len(tests)}] {t['id']}: {t['desc']}", flush=True)
            rows, end_fields = link.run_mtest(t["cmd"], timeout_s=45.0)
            save_csv(out_dir / f"{t['id']}.csv", rows)
            s = analyze_run(t, rows, end_fields)
            results.append(s)
            print(
                f"  -> {s['reason']} | n={s['samples']} (1ms={s['exact_1ms_steps']}) | "
                f"dist=({s['dist_l_mm']}, {s['dist_r_mm']}) mm | yaw={s['end_yaw_deg']:+.2f}° | "
                f"v_RMSE={s['v_rmse_mm_s']} mm/s | w_RMSE={s['w_rmse_dps']} °/s | "
                f"peakPWM={s['peak_pwm']} | VM={s['vm_start_mv']}->{s['vm_min_mv']} mV",
                flush=True,
            )
            if s["reason"] != "DONE":
                print(f"SAFETY ABORT: {s['reason']}", flush=True)
                break
            time.sleep(0.7)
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
