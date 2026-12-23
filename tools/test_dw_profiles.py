#!/usr/bin/env python3
"""Automated Double Wall (5 cells x 3 rounds) sweep across 3 speed profiles.

Profiles (enc-269, 0.39735 mm/cnt):
  - SEARCH: 1130 PPS (~0.45 m/s), cap=350
  - FAST:   1760 PPS (~0.70 m/s), cap=420
  - SPEED:  2265 PPS (~0.90 m/s), cap=540
Each profile runs --trials times (default 3), each trial with cells=5, rounds=3.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
import time
from pathlib import Path

import serial

PROFILES = [
    {"name": "SEARCH", "kp": 1100.0, "ki": 0.0, "kd": 15.0, "cap": 300, "speed_pps": 1130, "kg": 4.5},  # ACCEPTED 23/12/2026: e_rms=0.058
    {"name": "FAST",   "kp":  950.0, "ki": 0.0, "kd": 18.0, "cap": 420, "speed_pps": 2517, "kg": 3.8},  # Retuned to remove bang-bang limit cycle
    {"name": "SPEED",  "kp":  850.0, "ki": 0.0, "kd": 16.0, "cap": 520, "speed_pps": 3775, "kg": 3.2},  # Retuned to stop -750<->+750 & PWM=1000 saturation
]


def parse_kv(line: str, prefix_parts: int = 2) -> dict[str, str]:
    d: dict[str, str] = {}
    for tok in line.split(",")[prefix_parts:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            d[k] = v
    return d


def drain(ser: serial.Serial, dur: float = 0.5) -> list[str]:
    end = time.monotonic() + dur
    out = []
    while time.monotonic() < end:
        ln = ser.readline().decode("ascii", "ignore").strip()
        if ln:
            out.append(ln)
    return out


def navigate_to_dw(ser: serial.Serial) -> None:
    def snap() -> str:
        ser.write(b"?"); ser.flush()
        for l in drain(ser, 0.45):
            if l.startswith("Menu snapshot:"):
                return l
        return ""

    def go_to(label: str, max_steps: int = 10) -> None:
        for _ in range(max_steps):
            s = snap()
            if f"focus={label}" in s:
                ser.write(b"K"); ser.flush()
                drain(ser, 0.6)
                return
            ser.write(b"N"); ser.flush()
            drain(ser, 0.25)
        raise RuntimeError(f"Could not find menu item: {label} (last snap: {snap()})")

    # Return to Main if currently in a submenu
    for _ in range(5):
        s = snap()
        if "Menu snapshot: Double Wall" in s and "selected=Calibrate + Run" in s:
            return
        if "Menu snapshot: Main" in s:
            break
        go_to("Back", max_steps=10)

    go_to("System Test")
    go_to("IR Test")
    go_to("Double Wall")
    go_to("Calibrate + Run")


def build_dw_cmd(p: dict, cells: int, rounds: int, front_align: int = 1, gyro_fb: int = 1) -> bytes:
    vals = [
        round(p["kp"] * 100),
        round(p["ki"] * 100),
        round(p["kd"] * 100),
        int(p["cap"]),
        int(p["speed_pps"]),
        int(cells),
        int(rounds),
        round(p["kg"] * 100),
        int(front_align),
        int(gyro_fb),
    ]
    return ("w" + "".join(f"{x:06d}" for x in vals) + ";").encode("ascii")


def analyze_csv(rows: list[dict[str, str]]) -> dict:
    if not rows:
        return {}
    errs = [int(r["e"]) / 10000.0 for r in rows if "e" in r]
    yaws = [abs(int(r["yaw"])) / 100.0 for r in rows if "yaw" in r]
    gzs = [abs(int(r["gz"])) / 100.0 for r in rows if "gz" in r]
    sps = [0.5 * (int(r["sp_l"]) + int(r["sp_r"])) for r in rows if "sp_l" in r and "sp_r" in r]
    pwms = [max(abs(int(r["pwm_l"])), abs(int(r["pwm_r"]))) for r in rows if "pwm_l" in r]
    e_rms = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else 0.0
    return {
        "samples": len(rows),
        "e_rms": round(e_rms, 4),
        "e_max": round(max((abs(e) for e in errs), default=0.0), 4),
        "yaw_max_deg": round(max(yaws, default=0.0), 2),
        "gz_max_dps": round(max(gzs, default=0.0), 1),
        "sp_mean_pps": round(statistics.mean(sps), 1) if sps else 0.0,
        "pwm_peak": max(pwms, default=0),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--cells", type=int, default=5)
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--trials", type=int, default=3)
    ap.add_argument("--out", default="results/dw_5cell_profiles_20261223")
    ap.add_argument("--front-align", type=int, default=1)
    ap.add_argument("--pause-s", type=float, default=1.2)
    ap.add_argument("--profiles", nargs="*", default=None)
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    ser = None
    for attempt in range(1, 5):
        try:
            ser = serial.Serial(args.port, 115200, timeout=0.25, write_timeout=1.5)
            break
        except Exception as exc:
            print(f"Open {args.port} attempt {attempt}/4 failed: {exc}", flush=True)
            time.sleep(1.5)
    if ser is None:
        return 1

    results: list[dict] = []
    try:
        drain(ser, 0.4)
        ser.write(b"]"); ser.flush()
        mass_lines = drain(ser, 0.5)
        mass_ack = next((l for l in mass_lines if "MASS," in l), "")
        print(f"Connected to {args.port}; mass={mass_ack or 'no-ack'}; navigating to Double Wall...", flush=True)
        navigate_to_dw(ser)
        print("Double Wall ready.\n", flush=True)

        chosen = [p for p in PROFILES if (not args.profiles or p["name"] in args.profiles)]
        for p in chosen:
            cmd = build_dw_cmd(p, args.cells, args.rounds, front_align=args.front_align)
            print(f"=== PROFILE {p['name']} ({p['speed_pps']} PPS, cap={p['cap']}, cells={args.cells}, rounds={args.rounds} x {args.trials}) ===", flush=True)
            ser.write(cmd); ser.flush()
            ack_lines = drain(ser, 1.5)
            ack = next((l for l in ack_lines if l.startswith("DW,VALUES,")), "")
            if not ack:
                print(f"  RAW_ACK_LINES: {ack_lines}", flush=True)
            print(f"  ACK: {ack}", flush=True)
            if f"cells={args.cells}" not in ack or f"speed_pps={p['speed_pps']}" not in ack:
                print(f"  ERROR: DW config ACK mismatch!", flush=True)
                return 2

            for t in range(1, args.trials + 1):
                tag = f"DW_{p['name']}_T{t}"
                ser.write(b"G"); ser.flush()
                last_hb = time.monotonic()
                rows: list[dict[str, str]] = []
                fa_ends: list[str] = []
                res_line = ""
                end_t = time.monotonic() + max(45.0, args.rounds * args.cells * 4.5)
                while time.monotonic() < end_t:
                    now_t = time.monotonic()
                    if now_t - last_hb >= 0.20:
                        ser.write(b"H"); ser.flush()
                        last_hb = now_t
                    ln = ser.readline().decode("ascii", "ignore").strip()
                    if not ln:
                        continue
                    if ln.startswith("DW_CSV,"):
                        rows.append(parse_kv(ln, 1))
                    elif ln.startswith("DW,FA_END,"):
                        fa_ends.append(ln)
                    elif ln.startswith(("DW,RESULT,", "DW,REJECT,")):
                        res_line = ln
                        break
                    elif ln.startswith(("DW,CAL_RESULT,",)) and "valid=0" in ln:
                        res_line = ln
                        break
                if rows:
                    csv_path = out_dir / f"{tag}.csv"
                    keys = list(rows[0].keys())
                    with csv_path.open("w", newline="", encoding="utf-8") as fh:
                        w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
                        w.writeheader()
                        w.writerows(rows)
                st = analyze_csv(rows)
                rd = parse_kv(res_line, 2) if res_line else {}
                rec = {
                    "tag": tag,
                    "profile": p["name"],
                    "trial": t,
                    "speed_pps": p["speed_pps"],
                    "reason": rd.get("reason", res_line or "TIMEOUT"),
                    "dur_ms": int(rd.get("ms", 0)) if rd.get("ms", "").isdigit() else 0,
                    "fa_ends": fa_ends,
                    **st,
                }
                results.append(rec)
                print(
                    f"  [{t}/{args.trials}] {rec['reason']:16s} t={rec['dur_ms']:5d}ms "
                    f"n={rec.get('samples',0):3d} e_rms={rec.get('e_rms',0):.3f} e_max={rec.get('e_max',0):.3f} "
                    f"yaw_max={rec.get('yaw_max_deg',0):5.1f}° sp_mean={rec.get('sp_mean_pps',0):6.1f} pwm_pk={rec.get('pwm_peak',0)}",
                    flush=True,
                )
                time.sleep(args.pause_s)
    finally:
        ser.close()

    (out_dir / "summary.json").write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"\nSaved: {out_dir / 'summary.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
