#!/usr/bin/env python3
"""Chained closed-loop motion test (v18) + compact fast SPP dump verification.

Uses presets directly from include/motion_profiles.h:
  0 = SEARCH (0.45 m/s, 2.2 m/s^2, 540 dps, v_turn=0.40 m/s)
  1 = FAST   (0.70 m/s, 2.8 m/s^2, 600 dps, v_turn=0.50 m/s)
  2 = SPEED  (0.90 m/s, 3.2 m/s^2, 720 dps, v_turn=0.60 m/s)

Patterns (all fit comfortably inside 0.5 x 0.5 m when cell_mm=180):
  0 = Closed Square (4 x Straight -> Pivot +90 CCW, returns to origin!)
  1 = Closed U-Turn (Straight -> Pivot +180 -> Straight -> Pivot +180)
  2 = Continuous Speed-Carry Corner (Straight(v_end=v_turn) -> Slalom +90 -> Straight(0))
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vm_1khz_debug import SPPLink, detect_outgoing_port, save_csv

MM_PER_COUNT = 0.397079

CHAIN_TESTS = [
    # Quick re-check of trimmed 2-Box settle_entry_dist_m=14mm
    {"id": "TR_2BOX_FWD", "cmd": "v17,360,750,1200,260,0;",
     "desc": "Trim check: 2-Box TIẾN +360 mm (a_dec=2.6 m/s²)"},
    {"id": "TR_2BOX_REV", "cmd": "v17,-360,750,1200,260,0;",
     "desc": "Trim check: 2-Box LÙI -360 mm (a_dec=2.6 m/s²)"},
    # Closed U-turns (return to exact start spot)
    {"id": "CH_UTURN_SEARCH", "cmd": "v18,1,0,5000,180,1;",
     "desc": "U-Turn khép kín (SEARCH, 180 mm, compact dump)"},
    {"id": "CH_UTURN_FAST", "cmd": "v18,1,1,4500,180,1;",
     "desc": "U-Turn khép kín (FAST, 180 mm, compact dump)"},
    # Closed 1x1 squares (4 straight + 4 pivot 90 CCW -> returns to exact start!)
    {"id": "CH_SQ_SEARCH", "cmd": "v18,0,0,5800,180,1;",
     "desc": "Hình vuông 1x1 khép kín (SEARCH, compact dump)"},
    {"id": "CH_SQ_FAST", "cmd": "v18,0,1,5200,180,1;",
     "desc": "Hình vuông 1x1 khép kín (FAST, compact dump)"},
    {"id": "CH_SQ_SPEED", "cmd": "v18,0,2,5000,180,1;",
     "desc": "Hình vuông 1x1 khép kín (SPEED, compact dump)"},
    # Continuous speed-carry corners (Straight -> Slalom +90 -> Straight)
    {"id": "CH_CARRY_SEARCH", "cmd": "v18,2,0,4000,140,1;",
     "desc": "Nối tốc độ Straight->Slalom+90->Straight (SEARCH, cell=140 mm)"},
    {"id": "CH_CARRY_FAST", "cmd": "v18,2,1,3500,140,1;",
     "desc": "Nối tốc độ Straight->Slalom+90->Straight (FAST, cell=140 mm)"},
    # Continuous smooth SS90 square (4 x Straight+SS90, no corner stop!)
    {"id": "CH_SS90_SQ_SEARCH", "cmd": "v18,3,0,5800,80,1;",
     "desc": "Hình vuông cua mượt SS90 liên tục (SEARCH, straight=80 mm, R=90 mm)"},
    {"id": "CH_SS90_SQ_FAST", "cmd": "v18,3,1,5200,80,1;",
     "desc": "Hình vuông cua mượt SS90 liên tục (FAST, straight=80 mm, R=95 mm)"},
]


def summarize(test: dict, rows: list[dict[str, int]], end_fields: dict[str, str], elapsed_s: float) -> dict:
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    vm_start = rows[0]["vbat_mv"] if rows else 0
    vm_min = min(vms) if vms else 0
    dur_ms = rows[-1]["t_ms"] if rows else 0
    s_meas = 0.5 * (rows[-1]["cnt_l"] + rows[-1]["cnt_r"]) * MM_PER_COUNT if rows else 0.0
    yaw_deg = (rows[-1]["yaw_cd"] / 100.0) if rows else 0.0
    steps = rows[-1]["ref_l"] if rows else -1
    peak_pwm = max((max(abs(r["pwm_l"]), abs(r["pwm_r"])) for r in rows), default=0)
    return {
        "id": test["id"],
        "cmd": test["cmd"],
        "reason": end_fields.get("reason", "?"),
        "dur_ms": dur_ms,
        "elapsed_s": round(elapsed_s, 2),
        "samples": len(rows),
        "final_step": steps,
        "end_s_mm": round(s_meas, 2),
        "end_yaw_deg": round(yaw_deg, 2),
        "peak_pwm": peak_pwm,
        "vm_start_mv": vm_start,
        "vm_min_mv": vm_min,
        "sag_mv": vm_start - vm_min,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Chained closed-loop motion tests (v18) with compact SPP dump.")
    ap.add_argument("--port", default=None)
    ap.add_argument("--out", default="results/chain_v18_20261223")
    ap.add_argument("--only", nargs="*", default=None)
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not auto-detect Classic SPP port. Pass --port COMx.", file=sys.stderr)
        return 2

    tests = CHAIN_TESTS
    if args.only:
        wanted = set(args.only)
        tests = [t for t in CHAIN_TESTS if t["id"] in wanted]

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []

    print(f"Connecting to {port}...", flush=True)
    link = SPPLink(port)
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}", flush=True)
        link.navigate_to_1box_enc()
        print(f"Menu ready | Out: {out_dir} | {len(tests)} tests\n", flush=True)
        for idx, t in enumerate(tests, 1):
            print(f"[{idx}/{len(tests)}] {t['id']}: {t['desc']}", flush=True)
            t0 = time.monotonic()
            rows, end_fields = link.run_mtest(t["cmd"], timeout_s=45.0)
            elapsed = time.monotonic() - t0
            save_csv(out_dir / f"{t['id']}.csv", rows)
            s = summarize(t, rows, end_fields, elapsed)
            results.append(s)
            dump_s = max(0.0, s["elapsed_s"] - s["dur_ms"] * 0.001)
            print(
                f"  -> {s['reason']} | run={s['dur_ms']} ms (dump≈{dump_s:.1f}s, n={s['samples']}) | "
                f"steps={s['final_step']} | end_s={s['end_s_mm']} mm | yaw={s['end_yaw_deg']:+.2f}° | "
                f"peakPWM={s['peak_pwm']} | VM={s['vm_start_mv']}->{s['vm_min_mv']} mV",
                flush=True,
            )
            if s["reason"] != "DONE":
                print(f"SAFETY ABORT: {s['reason']}", flush=True)
                break
            time.sleep(0.5)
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
