#!/usr/bin/env python3
"""Flash the 3 tuned Double Wall PID profiles into STM32 Flash via Classic SPP.

Usage:
    python tools/flash_dw_profiles.py --port COM4

Disconnect classic_spp_dashboard.py first (COM port can only have one owner),
and make sure the robot is in Mode 7 -> IR Test -> Double Wall (motor locked).
"""
from __future__ import annotations

import argparse
import sys
import time
import serial

PROFILES = [
    # (name, kp100, ki100, kd100, cap, speed_pps, cells, rounds, kg100, fa, gyro_fb, slot)
    ("SEARCH", 80000, 0, 2400, 280, 1510, 12, 3, 550, 1, 1, 0),
    ("FAST",   60000, 0, 2800, 420, 3775, 12, 3, 480, 1, 1, 1),
    ("SPEED",  52000, 0, 3200, 450, 5100, 12, 3, 450, 1, 1, 2),
]


def wait_for_dw_ack(ser: serial.Serial, timeout_s: float = 2.0) -> str:
    deadline = time.monotonic() + timeout_s
    buf = b""
    while time.monotonic() < deadline:
        chunk = ser.read(256)
        if chunk:
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", errors="replace").strip()
                if line.startswith(("DW,VALUES,", "DW,REJECT,")):
                    return line
    return ""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1, write_timeout=1.0)
    except Exception as exc:
        print(f"Không mở được {args.port}: {exc}")
        print("Hãy bấm Disconnect trên Dashboard trước rồi chạy lại script.")
        return 1

    with ser:
        time.sleep(0.25)
        ser.reset_input_buffer()
        ok = True
        for item in PROFILES:
            name, *vals = item
            frame = ("w" + "".join(f"{v:06d}" for v in vals) + ";").encode("ascii")
            ser.write(frame)
            ser.flush()
            ack = wait_for_dw_ack(ser, 2.5)
            print(f"[{name}] {ack or 'NO_ACK'}")
            if not ack.startswith("DW,VALUES,") or "flash=1" not in ack:
                ok = False
        return 0 if ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
