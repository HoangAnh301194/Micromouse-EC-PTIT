#!/usr/bin/env python3
"""1 kHz hardware test runner for Outer Closed-Loop Motion Profile Controller (v17).

Runs bounded closed-loop primitives inside 0.5 x 0.5 m:
  - 1-Box Straight FWD & REV (+180 mm / -180 mm)
  - 2-Box Straight FWD & REV (+360 mm / -360 mm)
  - In-place Pivot +90, -90, +180, -180 deg
  - Raised-Cosine Slalom 90 deg Arc CCW & CW (entry 25 mm, R_min 90 mm, exit 35 mm)

Logs 1 kHz CSV (ref_l = s_ref in 0.1 mm, ref_r = theta_ref in 0.01 deg) and reports
final position/heading accuracy, settling duration, peak PWM, and VM sag.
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

MPROF_TESTS = [
    {"id": "MP_1BOX_FWD", "kind": "STRAIGHT", "target_mm": 180.0, "target_deg": 0.0,
     "cmd": "v17,180,550,1150,250,0;", "desc": "1-Box TIẾN +180 mm (v_max=0.55 m/s, a=2.5 m/s²)"},
    {"id": "MP_1BOX_REV", "kind": "STRAIGHT", "target_mm": -180.0, "target_deg": 0.0,
     "cmd": "v17,-180,550,1150,250,0;", "desc": "1-Box LÙI -180 mm (v_max=0.55 m/s, a=2.5 m/s²)"},
    {"id": "MP_2BOX_FWD", "kind": "STRAIGHT", "target_mm": 360.0, "target_deg": 0.0,
     "cmd": "v17,360,750,1200,280,0;", "desc": "2-Box TIẾN +360 mm (v_max=0.75 m/s, a=2.8 m/s²)"},
    {"id": "MP_2BOX_REV", "kind": "STRAIGHT", "target_mm": -360.0, "target_deg": 0.0,
     "cmd": "v17,-360,750,1200,280,0;", "desc": "2-Box LÙI -360 mm (v_max=0.75 m/s, a=2.8 m/s²)"},
    {"id": "MP_PIV_90_CCW", "kind": "PIVOT", "target_mm": 0.0, "target_deg": 90.0,
     "cmd": "v17,90,540,1000,220,1;", "desc": "Pivot +90° CCW (w_max=540°/s, alpha=2200°/s²)"},
    {"id": "MP_PIV_90_CW", "kind": "PIVOT", "target_mm": 0.0, "target_deg": -90.0,
     "cmd": "v17,-90,540,1000,220,1;", "desc": "Pivot -90° CW  (w_max=540°/s, alpha=2200°/s²)"},
    {"id": "MP_PIV_180_CCW", "kind": "PIVOT", "target_mm": 0.0, "target_deg": 180.0,
     "cmd": "v17,180,600,1150,240,1;", "desc": "Pivot +180° CCW (w_max=600°/s, alpha=2400°/s²)"},
    {"id": "MP_PIV_180_CW", "kind": "PIVOT", "target_mm": 0.0, "target_deg": -180.0,
     "cmd": "v17,-180,600,1150,240,1;", "desc": "Pivot -180° CW  (w_max=600°/s, alpha=2400°/s²)"},
    {"id": "MP_ARC_90_CCW", "kind": "ARC", "target_mm": 0.0, "target_deg": 90.0,
     "cmd": "v17,450,90,1150,90,2;", "desc": "Slalom +90° CCW (v=0.45 m/s, R_min=90 mm)"},
    {"id": "MP_ARC_90_CW", "kind": "ARC", "target_mm": 0.0, "target_deg": -90.0,
     "cmd": "v17,450,-90,1150,90,2;", "desc": "Slalom -90° CW  (v=0.45 m/s, R_min=90 mm)"},
]


def summarize_mprof(test: dict, rows: list[dict[str, int]], end_fields: dict[str, str]) -> dict:
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    vm_start = rows[0]["vbat_mv"] if rows else 0
    vm_min = min(vms) if vms else 0
    dt_ok = sum(1 for i in range(1, len(rows)) if rows[i]["t_ms"] - rows[i - 1]["t_ms"] == 1)
    s_meas_mm = 0.5 * (rows[-1]["cnt_l"] + rows[-1]["cnt_r"]) * MM_PER_COUNT if rows else 0.0
    s_ref_mm = (rows[-1]["ref_l"] / 10.0) if rows else 0.0
    yaw_meas_deg = (rows[-1]["yaw_cd"] / 100.0) if rows else 0.0
    yaw_ref_deg = (rows[-1]["ref_r"] / 100.0) if rows else 0.0
    dur_ms = rows[-1]["t_ms"] if rows else 0
    peak_pwm = max((max(abs(r["pwm_l"]), abs(r["pwm_r"])) for r in rows), default=0)

    pos_err = round(s_meas_mm - (test["target_mm"] if test["kind"] != "ARC" else s_ref_mm), 2)
    yaw_err = round(yaw_meas_deg - test["target_deg"], 2)

    return {
        "id": test["id"],
        "kind": test["kind"],
        "cmd": test["cmd"],
        "reason": end_fields.get("reason", "?"),
        "dur_ms": dur_ms,
        "samples": len(rows),
        "exact_1ms_steps": dt_ok,
        "s_meas_mm": round(s_meas_mm, 2),
        "s_ref_mm": round(s_ref_mm, 2),
        "pos_err_mm": pos_err,
        "yaw_meas_deg": round(yaw_meas_deg, 2),
        "yaw_ref_deg": round(yaw_ref_deg, 2),
        "yaw_err_deg": yaw_err,
        "peak_pwm": peak_pwm,
        "vm_start_mv": vm_start,
        "vm_min_mv": vm_min,
        "sag_mv": vm_start - vm_min,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="1 kHz Outer Motion Profile closed-loop test runner.")
    ap.add_argument("--port", default=None)
    ap.add_argument("--out", default="results/mprof_closedloop_1khz_20261223")
    ap.add_argument("--only", nargs="*", default=None)
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not auto-detect Classic SPP port. Pass --port COMx.", file=sys.stderr)
        return 2

    tests = MPROF_TESTS
    if args.only:
        wanted = set(args.only)
        tests = [t for t in MPROF_TESTS if t["id"] in wanted]

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []

    print(f"Connecting to {port}...", flush=True)
    link = SPPLink(port)
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}", flush=True)
        link.navigate_to_1box_enc()
        print(f"Menu ready | Out: {out_dir} | {len(tests)} closed-loop v17 tests\n", flush=True)
        for idx, t in enumerate(tests, 1):
            print(f"[{idx}/{len(tests)}] {t['id']}: {t['desc']}", flush=True)
            rows, end_fields = link.run_mtest(t["cmd"], timeout_s=45.0)
            save_csv(out_dir / f"{t['id']}.csv", rows)
            s = summarize_mprof(t, rows, end_fields)
            results.append(s)
            print(
                f"  -> {s['reason']} in {s['dur_ms']} ms | s={s['s_meas_mm']} mm (err {s['pos_err_mm']:+.2f} mm) | "
                f"yaw={s['yaw_meas_deg']:+.2f}° (err {s['yaw_err_deg']:+.2f}°) | "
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
