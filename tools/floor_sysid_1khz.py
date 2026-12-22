#!/usr/bin/env python3
"""Interactive bounded 1 kHz floor system-identification & SHORT_BRAKE capture tool.

Reuses SPPLink and firmware RAM-buffered 1 kHz capture modes:
  - v10 (MTEST_MODE_HR_STEP_COAST): powered drive -> Hi-Z coast
  - v15 (MTEST_MODE_HR_SHORT_BRAKE): powered drive -> TB6612 short-brake

Safety:
  - Pauses before every run so the user places the robot at the start line.
  - Each run is bounded to <= 1200 ms and moderate PWM (250..450 permille).
  - Emergency stop: hardware PA0 button on the robot, or Ctrl+C in terminal (sends 'P').

Usage:
    python tools/floor_sysid_1khz.py --port COM4
    python tools/floor_sysid_1khz.py --port COM4 --only FL_BRAKE_350_SLEW
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vm_1khz_debug import SPPLink, detect_outgoing_port, save_csv

MM_PER_COUNT = 0.397079  # D=34 mm, 269 PPR (include/encoder_onebox_core.h)

FLOOR_TESTS = [
    {
        "id": "FL_COAST_250_FWD",
        "kind": "COAST",
        "cmd": "v10,250,250,800,350,0;",
        "desc": "TIẾN 250‰ (slew 20, 350 ms) -> Hi-Z Coast (450 ms) [~12-15 cm]",
    },
    {
        "id": "FL_COAST_250_REV",
        "kind": "COAST",
        "cmd": "v10,-250,-250,800,350,0;",
        "desc": "LÙI -250‰ (slew 20, 350 ms) -> Hi-Z Coast (450 ms) [~12-15 cm]",
    },
    {
        "id": "FL_COAST_350_FWD",
        "kind": "COAST",
        "cmd": "v10,350,350,800,320,0;",
        "desc": "TIẾN 350‰ (slew 20, 320 ms) -> Hi-Z Coast (480 ms) [~18-23 cm]",
    },
    {
        "id": "FL_COAST_350_REV",
        "kind": "COAST",
        "cmd": "v10,-350,-350,800,320,0;",
        "desc": "LÙI -350‰ (slew 20, 320 ms) -> Hi-Z Coast (480 ms) [~18-23 cm]",
    },
    {
        "id": "FL_COAST_350_STEP_FWD",
        "kind": "COAST",
        "cmd": "v10,350,350,800,300,1;",
        "desc": "TIẾN 350‰ (STEP không slew, 300 ms) -> Hi-Z Coast (500 ms) [~18-23 cm]",
    },
    {
        "id": "FL_COAST_350_STEP_REV",
        "kind": "COAST",
        "cmd": "v10,-350,-350,800,300,1;",
        "desc": "LÙI -350‰ (STEP không slew, 300 ms) -> Hi-Z Coast (500 ms) [~18-23 cm]",
    },
    {
        "id": "FL_BRAKE_350_FWD",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,350,350,800,320,0;",
        "desc": "TIẾN 350‰ (slew 20, 320 ms) -> SHORT_BRAKE (480 ms) [~15-20 cm]",
    },
    {
        "id": "FL_BRAKE_350_REV",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,-350,-350,800,320,0;",
        "desc": "LÙI -350‰ (slew 20, 320 ms) -> SHORT_BRAKE (480 ms) [~15-20 cm]",
    },
    {
        "id": "FL_COAST_450_FWD",
        "kind": "COAST",
        "cmd": "v10,450,450,800,260,0;",
        "desc": "TIẾN 450‰ (slew 20, 260 ms) -> Hi-Z Coast (540 ms) [~20-26 cm]",
    },
    {
        "id": "FL_BRAKE_450_REV",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,-450,-450,800,260,0;",
        "desc": "LÙI -450‰ (slew 20, 260 ms) -> SHORT_BRAKE (540 ms) [~18-24 cm]",
    },
]


HIGHSPEED_TESTS = [
    {
        "id": "FL_COAST_350_SHORT_FWD",
        "kind": "COAST",
        "cmd": "v10,350,350,1150,220,1;",
        "desc": "TIẾN 350‰ (STEP, 220 ms) -> Hi-Z Coast (930 ms) [~20-25 cm, về 0]",
    },
    {
        "id": "FL_COAST_350_SHORT_REV",
        "kind": "COAST",
        "cmd": "v10,-350,-350,1150,220,1;",
        "desc": "LÙI -350‰ (STEP, 220 ms) -> Hi-Z Coast (930 ms) [~20-25 cm, về 0]",
    },
    {
        "id": "FL_BRAKE_350_STEP_FWD",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,350,350,1000,250,1;",
        "desc": "TIẾN 350‰ (STEP, 250 ms) -> SHORT_BRAKE (750 ms) [~15-20 cm]",
    },
    {
        "id": "FL_BRAKE_350_STEP_REV",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,-350,-350,1000,250,1;",
        "desc": "LÙI -350‰ (STEP, 250 ms) -> SHORT_BRAKE (750 ms) [~15-20 cm]",
    },
    {
        "id": "FL_BRAKE_600_STEP_FWD",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,600,600,1100,200,1;",
        "desc": "TIẾN 600‰ (STEP, 200 ms) -> SHORT_BRAKE (900 ms) [~22-28 cm]",
    },
    {
        "id": "FL_BRAKE_600_STEP_REV",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,-600,-600,1100,200,1;",
        "desc": "LÙI -600‰ (STEP, 200 ms) -> SHORT_BRAKE (900 ms) [~22-28 cm]",
    },
    {
        "id": "FL_BRAKE_800_STEP_FWD",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,800,800,1100,170,1;",
        "desc": "TIẾN 800‰ (STEP, 170 ms) -> SHORT_BRAKE (930 ms) [~25-33 cm]",
    },
    {
        "id": "FL_BRAKE_800_STEP_REV",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,-800,-800,1100,170,1;",
        "desc": "LÙI -800‰ (STEP, 170 ms) -> SHORT_BRAKE (930 ms) [~25-33 cm]",
    },
    {
        "id": "FL_BRAKE_1000_STEP_FWD",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,1000,1000,1150,150,1;",
        "desc": "TIẾN 1000‰ (STEP, 150 ms) -> SHORT_BRAKE (1000 ms) [~28-38 cm]",
    },
    {
        "id": "FL_BRAKE_1000_STEP_REV",
        "kind": "SHORT_BRAKE",
        "cmd": "v15,-1000,-1000,1150,150,1;",
        "desc": "LÙI -1000‰ (STEP, 150 ms) -> SHORT_BRAKE (1000 ms) [~28-38 cm]",
    },
]


def summarize_floor_run(test: dict, rows: list[dict[str, int]], end_fields: dict[str, str]) -> dict:
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    vm_start = rows[0]["vbat_mv"] if rows else 0
    vm_min = min(vms) if vms else 0
    dt_ok = sum(1 for i in range(1, len(rows)) if rows[i]["t_ms"] - rows[i - 1]["t_ms"] == 1)
    end_cnt_l = rows[-1]["cnt_l"] if rows else 0
    end_cnt_r = rows[-1]["cnt_r"] if rows else 0
    dist_l_mm = round(end_cnt_l * MM_PER_COUNT, 1)
    dist_r_mm = round(end_cnt_r * MM_PER_COUNT, 1)
    end_yaw_deg = round((rows[-1]["yaw_cd"] if rows else 0) / 100.0, 2)

    # Estimate time from coast/brake start (ref drops to 0) to near-stop (|pps| < 30).
    parts = test["cmd"].rstrip(";").split(",")
    cutoff_ms = int(parts[4])
    stop_ms = -1
    for r in rows:
        if r["t_ms"] > cutoff_ms + 5 and abs(r["pps_l"]) < 30 and abs(r["pps_r"]) < 30:
            stop_ms = r["t_ms"] - cutoff_ms
            break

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
        "end_cnt_l": end_cnt_l,
        "end_cnt_r": end_cnt_r,
        "dist_l_mm": dist_l_mm,
        "dist_r_mm": dist_r_mm,
        "end_yaw_deg": end_yaw_deg,
        "stop_after_cut_ms": stop_ms,
        "end_fields": end_fields,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Interactive 1 kHz floor sysid & SHORT_BRAKE capture.")
    ap.add_argument("--port", default=None, help="Windows Outgoing Classic SPP COM port (e.g. COM4)")
    ap.add_argument("--out", default="results/floor_sysid_1khz_20261223", help="Output directory")
    ap.add_argument("--suite", choices=("default", "highspeed"), default="default", help="Test suite to run")
    ap.add_argument("--max-mm", type=float, default=320.0, help="Safety abort distance limit (mm) in --no-pause mode")
    ap.add_argument("--only", nargs="*", default=None, help="Run only specific test IDs")
    ap.add_argument("--no-pause", action="store_true", help="Do not wait for Enter between runs")
    args = ap.parse_args()

    port = args.port or detect_outgoing_port()
    if not port:
        print("ERROR: Could not auto-detect Classic SPP port. Pass --port COMx.", file=sys.stderr)
        return 2

    tests = HIGHSPEED_TESTS if args.suite == "highspeed" else FLOOR_TESTS
    if args.only:
        wanted = set(args.only)
        tests = [t for t in FLOOR_TESTS if t["id"] in wanted]
        if not tests:
            print(f"ERROR: No matching test IDs for {args.only}", file=sys.stderr)
            return 2

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_path = out_dir / "summary.json"
    summaries: list[dict] = []
    if summary_path.exists():
        try:
            summaries = json.loads(summary_path.read_text(encoding="utf-8"))
        except Exception:
            summaries = []
    by_id = {s["id"]: s for s in summaries if isinstance(s, dict) and "id" in s}

    print(f"Connecting to {port}...")
    link = SPPLink(port)
    try:
        info = link.handshake()
        print(f"Connected: {info.get('vm', 'VM=?')}")
        link.navigate_to_1box_enc()
        print("Menu ready: 1 Box Forward -> Encoder Only")
        print(f"Output dir: {out_dir}")
        print(f"Total tests queued: {len(tests)}")
        print("SAFETY: Ensure ~1.0 m clear straight path on the floor. Press PA0 or Ctrl+C to abort.\n")

        net_mm = 0.0
        max_abs_mm = float(args.max_mm)
        for idx, test in enumerate(tests, 1):
            print(f"[{idx}/{len(tests)}] {test['id']}: {test['desc']}")
            if not args.no_pause:
                ans = input("  Đặt robot vào vạch xuất phát -> Enter để chạy (s=bỏ qua, q=thoát): ").strip().lower()
                if ans == "q":
                    print("Stopped by user.")
                    break
                if ans == "s":
                    print("  -> Skipped.\n")
                    continue

            t0 = time.monotonic()
            rows, end_fields = link.run_mtest(test["cmd"], timeout_s=45.0)
            elapsed = time.monotonic() - t0

            csv_path = out_dir / f"{test['id']}.csv"
            save_csv(csv_path, rows)
            s = summarize_floor_run(test, rows, end_fields)
            s["elapsed_s"] = round(elapsed, 2)
            by_id[s["id"]] = s
            summary_path.write_text(json.dumps(list(by_id.values()), indent=2), encoding="utf-8")

            avg_mm = 0.5 * (s["dist_l_mm"] + s["dist_r_mm"])
            net_mm += avg_mm
            print(
                f"  -> {s['reason']} | n={s['samples']} (1ms={s['exact_1ms_steps']}) | "
                f"dist=({s['dist_l_mm']}, {s['dist_r_mm']}) mm | net={net_mm:.1f} mm | yaw={s['end_yaw_deg']}° | "
                f"peak=({s['peak_pps_l']}, {s['peak_pps_r']}) PPS | "
                f"VM={s['vm_start_mv']}->{s['vm_min_mv']} mV (sag {s['sag_mv']}) | "
                f"stop={s['stop_after_cut_ms']} ms | {csv_path.name}\n",
                flush=True,
            )
            if args.no_pause:
                if s["reason"] != "DONE":
                    print(f"SAFETY ABORT: reason={s['reason']}")
                    break
                if max(abs(s["dist_l_mm"]), abs(s["dist_r_mm"])) > max_abs_mm:
                    print(f"SAFETY ABORT: single-run distance > {max_abs_mm} mm")
                    break
                if abs(net_mm) > max_abs_mm:
                    print(f"SAFETY ABORT: net displacement {net_mm:.1f} mm > {max_abs_mm} mm")
                    break
                time.sleep(0.8)
    except KeyboardInterrupt:
        print("\nInterrupted — sending Emergency Stop 'P'...")
        try:
            link.write(b"P")
        except Exception:
            pass
        return 130
    finally:
        link.close()

    print(f"Done. Summary saved to {summary_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
