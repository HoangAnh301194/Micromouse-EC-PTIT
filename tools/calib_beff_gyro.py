#!/usr/bin/env python3
"""Measure effective track width B_eff (mm) using slow low-slip 180 deg pivots.

Uses v17 Pivot (wheel=1):
  v17,±180,240,1200,100,1;   (240 dps max, 1000 dps^2 accel -> ~0.99 s, < 1200 ms cap)
Runs 2 x +180 CCW (= +360) and 2 x -180 CW (= -360) per trial so the robot
returns to the starting tape mark for visual gyro-scale verification.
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
B_NOM_MM = 84.0


def run_one(link: SPPLink, angle_deg: int, w_dps: int, alpha_10dps2: int, out_dir: Path, tag: str) -> dict:
    cmd = f"v17,{angle_deg},{w_dps},1200,{alpha_10dps2},1;"
    rows, end_fields = link.run_mtest(cmd, timeout_s=25.0)
    if rows:
        save_csv(out_dir / f"{tag}.csv", rows)
    cl = rows[-1]["cnt_l"] if rows else 0
    cr = rows[-1]["cnt_r"] if rows else 0
    yaw_deg = (rows[-1]["yaw_cd"] / 100.0) if rows else 0.0
    yaw_rad = math.radians(yaw_deg)
    dcnt = cr - cl
    b_eff = (dcnt * MM_PER_COUNT / yaw_rad) if abs(yaw_rad) > 0.5 else 0.0
    return {
        "tag": tag,
        "cmd": cmd,
        "reason": end_fields.get("reason", "?"),
        "dur_ms": rows[-1]["t_ms"] if rows else 0,
        "cnt_l": cl,
        "cnt_r": cr,
        "dcnt": dcnt,
        "yaw_gyro_deg": round(yaw_deg, 2),
        "b_eff_mm": round(b_eff, 2),
        "vm_start_mv": rows[0]["vbat_mv"] if rows else 0,
        "vm_min_mv": min((r["vbat_mv"] for r in rows if r["vbat_mv"] > 0), default=0),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--trials", type=int, default=2, help="Number of full 360 deg cycles per direction")
    ap.add_argument("--w-dps", type=int, default=240)
    ap.add_argument("--alpha", type=int, default=100, help="Angular accel in 10 dps^2 (100 = 1000 dps^2)")
    ap.add_argument("--out", default="results/calib_beff_gyro_20261223")
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not detect Classic SPP port.", file=sys.stderr)
        return 2

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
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

    results: list[dict] = []
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}", flush=True)
        link.navigate_to_1box_enc()
        print(f"Running {args.trials}x (+360 CCW, -360 CW) as pairs of slow {args.w_dps} dps 180 deg pivots\n", flush=True)

        for direction, sign in (("CCW", 1), ("CW", -1)):
            print(f"=== {direction} ({args.trials} x 360°) ===", flush=True)
            for t in range(1, args.trials + 1):
                for h in (1, 2):
                    tag = f"{direction}_T{t}_H{h}"
                    rec = run_one(link, sign * 180, args.w_dps, args.alpha, out_dir, tag)
                    results.append(rec)
                    print(
                        f"  {tag:10s} {rec['reason']:5s} t={rec['dur_ms']:4d}ms "
                        f"cnt=({rec['cnt_l']:+4d},{rec['cnt_r']:+4d}) dcnt={rec['dcnt']:+5d} "
                        f"gyro={rec['yaw_gyro_deg']:+7.2f}° B_eff={rec['b_eff_mm']:5.2f}mm "
                        f"vm={rec['vm_start_mv']}->{rec['vm_min_mv']}",
                        flush=True,
                    )
                    time.sleep(0.8)
    finally:
        link.close()

    (out_dir / "summary.json").write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")

    print("\n=== SUMMARY ===")
    for direction in ("CCW", "CW"):
        vals = [r for r in results if r["tag"].startswith(direction + "_") and r["reason"] == "DONE" and r["b_eff_mm"] > 50]
        if not vals:
            continue
        bs = [r["b_eff_mm"] for r in vals]
        ys = [abs(r["yaw_gyro_deg"]) for r in vals]
        print(f"  {direction:3s} (n={len(vals)}): B_eff = {statistics.mean(bs):.2f} ± {statistics.stdev(bs) if len(bs)>1 else 0:.2f} mm "
              f"(vs nom {B_NOM_MM:.1f} mm) | |gyro_180| = {statistics.mean(ys):.2f}°")
    all_b = [r["b_eff_mm"] for r in results if r["reason"] == "DONE" and r["b_eff_mm"] > 50]
    if all_b:
        print(f"  ALL (n={len(all_b)}): B_eff = {statistics.mean(all_b):.2f} ± {statistics.stdev(all_b) if len(all_b)>1 else 0:.2f} mm "
              f"({(statistics.mean(all_b)/B_NOM_MM - 1)*100:+.2f}% vs 84.0 mm)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
