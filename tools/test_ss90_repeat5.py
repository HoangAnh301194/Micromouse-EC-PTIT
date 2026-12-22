#!/usr/bin/env python3
"""Repeatability & accuracy benchmark for SS90_30CM square (v18 pattern 3).

Runs each speed profile (SEARCH, FAST, SPEED) N times (default 5), saves every
raw CSV, reconstructs odometry (x, y, enc_yaw), extracts per-step gyro/enc
deltas, and prints a concise statistical table.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vm_1khz_debug import SPPLink, detect_outgoing_port, save_csv

MM_PER_COUNT = 0.397079
B_MM = 84.0

MODES = [
    ("SEARCH", 0, 5800),
    ("FAST",   1, 5200),
    ("SPEED",  2, 5000),
]


def analyze_run(rows: list[dict[str, int]], yaw_scale: float = 10.0) -> dict:
    if not rows:
        return {}
    x = y = th = 0.0
    prev_l = rows[0]["cnt_l"]
    prev_r = rows[0]["cnt_r"]
    steps: dict[int, dict[str, float]] = {}
    for r in rows:
        cl, cr = r["cnt_l"], r["cnt_r"]
        dl = (cl - prev_l) * MM_PER_COUNT
        dr = (cr - prev_r) * MM_PER_COUNT
        prev_l, prev_r = cl, cr
        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / B_MM
        th += dth
        x += ds * math.cos(th - 0.5 * dth)
        y += ds * math.sin(th - 0.5 * dth)
        st = r["ref_l"]
        ydeg = r["yaw_cd"] / yaw_scale
        if st not in steps:
            steps[st] = {"t0": r["t_ms"], "y0": ydeg, "th0": math.degrees(th)}
        steps[st]["t1"] = r["t_ms"]
        steps[st]["y1"] = ydeg
        steps[st]["th1"] = math.degrees(th)

    str_dy = [round(steps[s]["y1"] - steps[s]["y0"], 2) for s in (0, 2, 4, 6) if s in steps]
    arc_dy = [round(steps[s]["y1"] - steps[s]["y0"], 2) for s in (1, 3, 5) if s in steps]
    arc_de = [round(steps[s]["th1"] - steps[s]["th0"], 2) for s in (1, 3, 5, 7) if s in steps]
    yaw_270 = steps[6]["y1"] if 6 in steps else None
    yaw_270_err = round(yaw_270 - 270.0, 2) if yaw_270 is not None else None
    s_mm = 0.5 * (rows[-1]["cnt_l"] + rows[-1]["cnt_r"]) * MM_PER_COUNT
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    gyro_end = rows[-1]["yaw_cd"] / yaw_scale
    gyro_end_err = round(gyro_end - 360.0, 2)
    return {
        "dur_ms": rows[-1]["t_ms"],
        "final_step": rows[-1]["ref_l"],
        "end_s_mm": round(s_mm, 2),
        "end_x_mm": round(x, 1),
        "end_y_mm": round(y, 1),
        "end_xy_err_mm": round(math.hypot(x, y), 1),
        "enc_yaw_deg": round(math.degrees(th), 1),
        "enc_yaw_err_deg": round(math.degrees(th) - 360.0, 1),
        "gyro_end_deg": round(gyro_end, 2),
        "gyro_end_err_deg": gyro_end_err,
        "gyro_step6_deg": round(yaw_270, 2) if yaw_270 is not None else None,
        "gyro_step6_err_deg": yaw_270_err,
        "str_gyro_dy": str_dy,
        "arc_gyro_dy_135": arc_dy,
        "arc_enc_dy_1357": arc_de,
        "peak_pwm": max(max(abs(r["pwm_l"]), abs(r["pwm_r"])) for r in rows),
        "vm_start_mv": rows[0]["vbat_mv"],
        "vm_min_mv": min(vms) if vms else 0,
    }


def fmt_mean_std(vals: list[float], unit: str = "") -> str:
    if not vals:
        return "n/a"
    m = statistics.mean(vals)
    s = statistics.stdev(vals) if len(vals) > 1 else 0.0
    return f"{m:.2f} ± {s:.2f}{unit}"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--repeats", type=int, default=5)
    ap.add_argument("--cell-mm", type=int, default=60)
    ap.add_argument("--pause-s", type=float, default=1.0)
    ap.add_argument("--out", default="results/ss90_repeat5_v2_20261223")
    ap.add_argument("--yaw-scale", type=float, default=10.0)
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not detect Classic SPP port.", file=sys.stderr)
        return 2

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"Connecting to {port} ... (out={out_dir}, repeats={args.repeats})")

    results: list[dict] = []
    link = None
    for attempt in range(1, 5):
        try:
            link = SPPLink(port)
            break
        except Exception as exc:
            print(f"  Open {port} attempt {attempt}/4 failed: {exc}", flush=True)
            if attempt < 4:
                time.sleep(2.5)
    if link is None:
        return 1
    with_err = False
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}", flush=True)
        link.navigate_to_1box_enc()
        print("Menu ready\n", flush=True)
        for mode_name, preset_id, timeout_ms in MODES:
            print(f"\n=== Mode {mode_name} (preset={preset_id}, x{args.repeats}) ===", flush=True)
            for i in range(1, args.repeats + 1):
                run_id = f"SS90_{mode_name}_R{i}"
                cmd = f"v18,3,{preset_id},{timeout_ms},{args.cell_mm},1;"
                t0 = time.monotonic()
                rows, end_fields = link.run_mtest(cmd, timeout_s=(timeout_ms / 1000.0) + 20.0)
                elapsed = time.monotonic() - t0
                if rows:
                    save_csv(out_dir / f"{run_id}.csv", rows)
                stats = analyze_run(rows, yaw_scale=args.yaw_scale)
                rec = {
                    "id": run_id,
                    "mode": mode_name,
                    "trial": i,
                    "cmd": cmd,
                    "reason": end_fields.get("reason", "?"),
                    "samples": len(rows),
                    "elapsed_s": round(elapsed, 2),
                    **stats,
                }
                results.append(rec)
                print(
                    f"  [{i}/{args.repeats}] {rec['reason']:5s} step={rec.get('final_step',-1)} "
                    f"t={rec.get('dur_ms',0):4d}ms s={rec.get('end_s_mm',0):7.2f}mm "
                    f"xy=({rec.get('end_x_mm',0):+6.1f},{rec.get('end_y_mm',0):+6.1f}) "
                    f"|err|={rec.get('end_xy_err_mm',0):5.1f}mm "
                    f"g@360={rec.get('gyro_end_deg',None)}° (err={rec.get('gyro_end_err_deg',None)}°) "
                    f"g@270={rec.get('gyro_step6_deg',None)}° "
                    f"enc={rec.get('enc_yaw_deg',0):5.1f}° vm={rec.get('vm_start_mv',0)}->{rec.get('vm_min_mv',0)}",
                    flush=True,
                )
                if args.pause_s > 0:
                    time.sleep(args.pause_s)
    finally:
        link.close()

    summary_path = out_dir / "summary.json"
    summary_path.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")

    print("\n=== AGGREGATE SUMMARY ===")
    agg = {}
    for mode_name, _, _ in MODES:
        mr = [r for r in results if r["mode"] == mode_name and r["reason"] == "DONE"]
        s_vals = [r["end_s_mm"] for r in mr]
        xy_vals = [r["end_xy_err_mm"] for r in mr]
        g270_err = [r["gyro_step6_err_deg"] for r in mr if r.get("gyro_step6_err_deg") is not None]
        g360_err = [r["gyro_end_err_deg"] for r in mr if r.get("gyro_end_err_deg") is not None]
        enc_err = [r["enc_yaw_err_deg"] for r in mr]
        t_vals = [r["dur_ms"] for r in mr]
        agg[mode_name] = {
            "done": f"{len(mr)}/{args.repeats}",
            "dur_ms": fmt_mean_std(t_vals, " ms"),
            "s_mm": fmt_mean_std(s_vals, " mm"),
            "xy_err_mm": fmt_mean_std(xy_vals, " mm"),
            "gyro_err_at_360_deg": fmt_mean_std(g360_err, " deg"),
            "gyro_err_at_270_deg": fmt_mean_std(g270_err, " deg"),
            "enc_yaw_err_360_deg": fmt_mean_std(enc_err, " deg"),
        }
        print(f"  {mode_name:6s} {len(mr)}/{args.repeats} | t={agg[mode_name]['dur_ms']} | "
              f"s={agg[mode_name]['s_mm']} | |xy_err|={agg[mode_name]['xy_err_mm']} | "
              f"gyro@360 err={agg[mode_name]['gyro_err_at_360_deg']} | "
              f"enc@360 err={agg[mode_name]['enc_yaw_err_360_deg']}")

    (out_dir / "aggregate.json").write_text(json.dumps(agg, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\nSaved: {summary_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
