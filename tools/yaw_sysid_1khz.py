#!/usr/bin/env python3
"""Phase 2.2 Yaw Dynamics (I_z, tau_res) 1 kHz Pivot-in-Place Capture Tool.

Spins the robot in place (CCW & CW pairs) using firmware RAM-buffered 1 kHz modes:
  - v10 (HR_STEP_COAST): powered spin -> Hi-Z coast
  - v15 (HR_SHORT_BRAKE): powered spin -> TB6612 short-brake

Logs synchronized: t_ms, pwm_l/r, pps_l/r, cnt_l/r, ref_l/r, yaw_cd, vbat_mv.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vm_1khz_debug import SPPLink, detect_outgoing_port, save_csv

MM_PER_COUNT = 0.397079  # D=34 mm, 269 PPR

YAW_TESTS = [
    {"id": "YW_COAST_300_CCW", "kind": "COAST", "cmd": "v10,-300,300,1100,450,0;",
     "desc": "CCW 300‰ (slew=20, 450 ms) -> Hi-Z Coast (650 ms)"},
    {"id": "YW_COAST_300_CW", "kind": "COAST", "cmd": "v10,300,-300,1100,450,0;",
     "desc": "CW  300‰ (slew=20, 450 ms) -> Hi-Z Coast (650 ms)"},
    {"id": "YW_COAST_400_CCW", "kind": "COAST", "cmd": "v10,-400,400,1100,400,0;",
     "desc": "CCW 400‰ (slew=20, 400 ms) -> Hi-Z Coast (700 ms)"},
    {"id": "YW_COAST_400_CW", "kind": "COAST", "cmd": "v10,400,-400,1100,400,0;",
     "desc": "CW  400‰ (slew=20, 400 ms) -> Hi-Z Coast (700 ms)"},
    {"id": "YW_COAST_500_CCW", "kind": "COAST", "cmd": "v10,-500,500,1100,350,0;",
     "desc": "CCW 500‰ (slew=20, 350 ms) -> Hi-Z Coast (750 ms)"},
    {"id": "YW_COAST_500_CW", "kind": "COAST", "cmd": "v10,500,-500,1100,350,0;",
     "desc": "CW  500‰ (slew=20, 350 ms) -> Hi-Z Coast (750 ms)"},
    {"id": "YW_COAST_400_STEP_CCW", "kind": "COAST", "cmd": "v10,-400,400,1100,350,1;",
     "desc": "CCW 400‰ (STEP, 350 ms) -> Hi-Z Coast (750 ms)"},
    {"id": "YW_COAST_400_STEP_CW", "kind": "COAST", "cmd": "v10,400,-400,1100,350,1;",
     "desc": "CW  400‰ (STEP, 350 ms) -> Hi-Z Coast (750 ms)"},
    {"id": "YW_BRAKE_400_CCW", "kind": "SHORT_BRAKE", "cmd": "v15,-400,400,1000,400,0;",
     "desc": "CCW 400‰ (slew=20, 400 ms) -> SHORT_BRAKE (600 ms)"},
    {"id": "YW_BRAKE_400_CW", "kind": "SHORT_BRAKE", "cmd": "v15,400,-400,1000,400,0;",
     "desc": "CW  400‰ (slew=20, 400 ms) -> SHORT_BRAKE (600 ms)"},
    {"id": "YW_BRAKE_600_CCW", "kind": "SHORT_BRAKE", "cmd": "v15,-600,600,1000,320,0;",
     "desc": "CCW 600‰ (slew=20, 320 ms) -> SHORT_BRAKE (680 ms)"},
    {"id": "YW_BRAKE_600_CW", "kind": "SHORT_BRAKE", "cmd": "v15,600,-600,1000,320,0;",
     "desc": "CW  600‰ (slew=20, 320 ms) -> SHORT_BRAKE (680 ms)"},
]


def summarize_yaw_run(test: dict, rows: list[dict[str, int]], end_fields: dict[str, str]) -> dict:
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    vm_start = rows[0]["vbat_mv"] if rows else 0
    vm_min = min(vms) if vms else 0
    dt_ok = sum(1 for i in range(1, len(rows)) if rows[i]["t_ms"] - rows[i - 1]["t_ms"] == 1)
    cut = int(test["cmd"].rstrip(";").split(",")[4])
    stop_ms = -1
    for r in rows:
        if r["t_ms"] > cut + 5 and abs(r["pps_l"]) < 30 and abs(r["pps_r"]) < 30:
            stop_ms = r["t_ms"] - cut
            break
    end_yaw_deg = round((rows[-1]["yaw_cd"] if rows else 0) / 100.0, 2)
    max_yaw_deg = round(max((abs(r["yaw_cd"]) for r in rows), default=0) / 100.0, 2)
    return {
        "id": test["id"],
        "kind": test["kind"],
        "cmd": test["cmd"],
        "samples": len(rows),
        "exact_1ms_steps": dt_ok,
        "reason": end_fields.get("reason", "?"),
        "vm_start_mv": vm_start,
        "vm_min_mv": vm_min,
        "sag_mv": vm_start - vm_min,
        "peak_pps_l": max((abs(r["pps_l"]) for r in rows), default=0),
        "peak_pps_r": max((abs(r["pps_r"]) for r in rows), default=0),
        "end_cnt_l": rows[-1]["cnt_l"] if rows else 0,
        "end_cnt_r": rows[-1]["cnt_r"] if rows else 0,
        "end_yaw_deg": end_yaw_deg,
        "max_yaw_deg": max_yaw_deg,
        "stop_after_cut_ms": stop_ms,
        "end_fields": end_fields,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Phase 2.2 Yaw Dynamics 1 kHz capture.")
    ap.add_argument("--port", default=None, help="Classic SPP COM port (e.g. COM4)")
    ap.add_argument("--out", default="results/yaw_sysid_1khz_20261223", help="Output directory")
    ap.add_argument("--only", nargs="*", default=None, help="Run specific test IDs only")
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not auto-detect Classic SPP port. Pass --port COMx.", file=sys.stderr)
        return 2

    tests = YAW_TESTS
    if args.only:
        wanted = set(args.only)
        tests = [t for t in YAW_TESTS if t["id"] in wanted]
        if not tests:
            print(f"ERROR: No matching test IDs for {args.only}", file=sys.stderr)
            return 2

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_path = out_dir / "summary.json"
    by_id: dict[str, dict] = {}
    if summary_path.exists():
        for s in json.loads(summary_path.read_text(encoding="utf-8")):
            if isinstance(s, dict) and "id" in s:
                by_id[s["id"]] = s

    print(f"Connecting to {port}...", flush=True)
    link = SPPLink(port)
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}", flush=True)
        link.navigate_to_1box_enc()
        print(f"Menu ready: 1 Box Forward -> Encoder Only | Out: {out_dir}", flush=True)
        print(f"Running {len(tests)} pivot-in-place 1 kHz yaw tests (PA0 or Ctrl+C to abort)...\n", flush=True)

        for idx, test in enumerate(tests, 1):
            print(f"[{idx}/{len(tests)}] {test['id']}: {test['desc']}", flush=True)
            t0 = time.monotonic()
            rows, end_fields = link.run_mtest(test["cmd"], timeout_s=45.0)
            elapsed = time.monotonic() - t0
            csv_path = out_dir / f"{test['id']}.csv"
            save_csv(csv_path, rows)
            s = summarize_yaw_run(test, rows, end_fields)
            s["elapsed_s"] = round(elapsed, 2)
            by_id[s["id"]] = s
            summary_path.write_text(json.dumps(list(by_id.values()), indent=2), encoding="utf-8")
            print(
                f"  -> {s['reason']} | n={s['samples']} (1ms={s['exact_1ms_steps']}) | "
                f"yaw={s['end_yaw_deg']:+.1f}° | peak=({s['peak_pps_l']}, {s['peak_pps_r']}) PPS | "
                f"VM={s['vm_start_mv']}->{s['vm_min_mv']} mV (sag {s['sag_mv']}) | "
                f"stop={s['stop_after_cut_ms']} ms | {csv_path.name}",
                flush=True,
            )
            if s["reason"] != "DONE":
                print(f"SAFETY ABORT: reason={s['reason']}", flush=True)
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\nInterrupted — sending Emergency Stop 'P'...", flush=True)
        try:
            link.write(b"P")
        except Exception:
            pass
        return 130
    finally:
        link.close()

    print(f"\nDone. Summary saved to {summary_path}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
