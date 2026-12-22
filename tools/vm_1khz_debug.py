#!/usr/bin/env python3
"""1 kHz RAM-buffered VM & motor transient debug pipeline + chart generator.

Runs bounded 1 kHz (1 ms/sample, up to 1200 samples) motor captures over Classic SPP
and plots VM(t), applied PWM(t), speed PPS(t), raw 1 ms encoder velocity, and
cumulative encoder counts to inspect VM sag/recovery on sudden steps, Hi-Z coast-down,
reversals, and closed-loop 4Q PID transitions.

Usage:
    python tools/vm_1khz_debug.py --port COM5
    python tools/vm_1khz_debug.py --plot results/vm_1khz_debug_20261216
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from classic_spp_ports import classify_port
from classic_spp_protocol import LineFramer, kv_fields
from spp_dual_log import MTEST_KEYS, sensor_test_csv


MENU_OPTIONS = {
    "Calibration": (
        "IR WALL/OPEN", "MPU Bias", "Side Center", "Front Center",
        "Post Sweep", "Wall Lost Sweep", "Wall Enter Sweep", "Save LC", "Cal Status",
        "Diag F -10", "Diag F -5", "Diag F 0", "Diag F +5", "Diag F +10",
        "Diag R -10", "Diag R -5", "Diag R 0", "Diag R +5", "Diag R +10", "Back",
    ),
    "Main": ("Calibration", "Run Slow", "Run Faster", "A* Run", "Speedrun", "Reset Map", "System Test"),
    "System Test": ("IR Test", "Encoder Test", "MPU Test", "All Sensors Test", "Motion Turn", "Back"),
    "IR Test": ("IR Log", "Double Wall", "Front Align", "Back"),
    "Double Wall": ("Calibrate + Run", "Back"),
    "Front Align": ("Calibrate + Run", "Run Saved", "Back"),
    "Motion Turn": ("SS90E", "SS90F", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90", "DIAG", "Back"),
    "Encoder Test": (
        "Log Receive", "1 Box Forward", "Multi Box Forward",
        "Pivot 90 Left", "Pivot 90 Right", "Pivot 180 Left", "Pivot 180 Right", "PID", "Back",
    ),
    "1 Box Forward": ("Encoder Only", "Encoder + MPU", "Back"),
    "Multi Box Forward": ("Encoder Only", "Encoder + MPU", "Back"),
    "MPU Test": (
        "MPU Log", "Pivot 90 Left", "Pivot 90 Right", "Pivot 180 Left",
        "Pivot 180 Right", "MPU PID Tuning", "MPU Heading Hold", "Back",
    ),
}

NAV_TARGET_PATH = [
    ("Main", "System Test"),
    ("System Test", "Encoder Test"),
    ("Encoder Test", "1 Box Forward"),
    ("1 Box Forward", "Encoder Only"),
]

# Default 1 kHz capture suite (wheels MUST be lifted off the ground).
TESTS = [
    {
        "id": "T1_INSTANT_STEP_COAST",
        "title": "T1: Instant 0 -> 100% PWM (600 ms) + Hi-Z Coast (600 ms)",
        "cmd": "v10,1000,1000,1200,600,1;",
    },
    {
        "id": "T2_SLEW20_STEP_COAST",
        "title": "T2: Default Slew 20/ms 0 -> 100% PWM (600 ms) + Hi-Z Coast (600 ms)",
        "cmd": "v10,1000,1000,1200,600,0;",
    },
    {
        "id": "T3_INSTANT_REVERSAL",
        "title": "T3: Instant +70% (500 ms) -> Reversal -70% (700 ms)",
        "cmd": "v11,700,700,1200,500,1;",
    },
    {
        "id": "T4_PID_TRANSITION",
        "title": "T4: Closed-Loop 4Q PID (2500 -> 6500 -> 2500 -> -2500 PPS)",
        "cmd": "v12,2500,6500,1200,0,0;",
    },
]


def detect_outgoing_port() -> str | None:
    from serial.tools import list_ports
    candidates = []
    for p in list_ports.comports():
        direction, _ = classify_port(p.hwid or "")
        desc = f"{p.description or ''} {p.manufacturer or ''}".lower()
        if direction == "outgoing" or "jdy-33" in desc or "nezumi_chan_spp" in desc:
            if direction != "incoming":
                candidates.append(p.device)
    return candidates[0] if len(candidates) == 1 else None


class SPPLink:
    def __init__(self, port: str, baud: int = 115200):
        import serial
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.05, write_timeout=1.5)
        self.framer = LineFramer()
        self.lines: list[str] = []

    def close(self):
        self.ser.close()

    def write(self, data: bytes):
        self.ser.write(data)
        self.ser.flush()

    def read_lines(self, max_wait_s: float = 0.05) -> list[str]:
        deadline = time.monotonic() + max_wait_s
        out: list[str] = []
        while True:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                for ln in self.framer.feed(chunk):
                    out.append(ln)
            if time.monotonic() >= deadline or not self.ser.in_waiting:
                if out or time.monotonic() >= deadline:
                    break
        return out

    def handshake(self, timeout_s: float = 12.0) -> dict[str, str]:
        deadline = time.monotonic() + timeout_s
        last_probe = 0.0
        info: dict[str, str] = {}
        while time.monotonic() < deadline:
            if time.monotonic() - last_probe >= 0.8:
                self.write(b"?")
                last_probe = time.monotonic()
            for ln in self.read_lines(0.1):
                if ln.strip() == "SPP CONNECTED":
                    info["connected"] = "1"
                elif ln.startswith("TEST,RESOURCES,"):
                    info.update(kv_fields(ln))
                elif ln.startswith("Menu snapshot: "):
                    info["snapshot"] = ln
                elif ln.startswith("VM,"):
                    info["vm"] = ln
            if info.get("connected") and "snapshot" in info and "IR" in info:
                return info
        raise RuntimeError(f"SPP handshake failed or incomplete: {info}")

    def navigate_to_1box_enc(self, timeout_s: float = 10.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.write(b"?")
            snap_line = None
            res_line = None
            t0 = time.monotonic()
            while time.monotonic() - t0 < 0.6:
                for ln in self.read_lines(0.05):
                    if ln.startswith("Menu snapshot: "):
                        snap_line = ln
                    elif ln.startswith("TEST,RESOURCES,"):
                        res_line = ln
                if snap_line and res_line:
                    break
            if not snap_line:
                continue
            parts = [p.strip() for p in snap_line[len("Menu snapshot: "):].split("|")]
            page = parts[0]
            kv = dict(p.split("=", 1) for p in parts[1:] if "=" in p)
            focus = kv.get("focus", "None")
            selected = kv.get("selected", "None")
            if page == "1 Box Forward" and selected == "Encoder Only":
                return
            if page == "Main" and selected == "Calibration":
                self.write(b"K")
                time.sleep(0.15)
                continue
            desired = next((opt for p, opt in NAV_TARGET_PATH if p == page), "Back")
            opts = MENU_OPTIONS.get(page)
            if not opts or desired not in opts:
                raise RuntimeError(f"Unexpected menu page={page}, focus={focus}, selected={selected}")
            idx_target = opts.index(desired)
            idx_cur = opts.index(focus) if focus in opts else -1
            steps = (idx_target + 1) if idx_cur < 0 else (idx_target - idx_cur) % len(opts)
            self.write((b"N" * steps) + b"K")
            time.sleep(0.18)
        raise RuntimeError("Timed out navigating to 1 Box Forward -> Encoder Only")

    def run_mtest(self, cmd: str, timeout_s: float = 45.0) -> tuple[list[dict[str, int]], dict[str, str]]:
        # Drain any stale buffered lines before starting.
        for _ in range(3):
            self.read_lines(0.03)
        self.write(cmd.encode("ascii"))
        rows: list[dict[str, int]] = []
        end_fields: dict[str, str] = {}
        started = False
        last_ping = time.monotonic()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now - last_ping >= 0.15:
                self.write(b"H")
                last_ping = now
            for ln in self.read_lines(0.05):
                if ln.startswith("MTEST,START,"):
                    started = True
                elif ln.startswith("MTEST,REJECT,"):
                    raise RuntimeError(f"Firmware rejected command {cmd}: {ln}")
                elif ln.startswith("MTEST,DATA,"):
                    rec = sensor_test_csv(ln)
                    if rec:
                        rows.append({k: int(v) for k, v in zip(rec[1], rec[2])})
                elif ln.startswith("D,"):
                    parts = ln.split(",")
                    if len(parts) == len(MTEST_KEYS) + 1:
                        try:
                            rows.append({k: int(v) for k, v in zip(MTEST_KEYS, parts[1:])})
                        except ValueError:
                            pass
                elif ln.startswith("MTEST,END,"):
                    end_fields = dict(x.split("=", 1) for x in ln.split(",")[2:] if "=" in x)
                    return rows, end_fields
        raise RuntimeError(f"Timeout waiting MTEST,END for {cmd} (started={started}, rows={len(rows)})")


def save_csv(path: Path, rows: list[dict[str, int]]):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(MTEST_KEYS)
        for r in rows:
            writer.writerow([r[k] for k in MTEST_KEYS])


def load_csv(path: Path) -> list[dict[str, int]]:
    with path.open("r", newline="", encoding="utf-8") as fh:
        return [{k: int(v) for k, v in row.items()} for row in csv.DictReader(fh)]


def summarize_run(test_id: str, rows: list[dict[str, int]], end_fields: dict[str, str]) -> dict:
    vms = [r["vbat_mv"] for r in rows if r["vbat_mv"] > 0]
    vm_start = rows[0]["vbat_mv"] if rows else 0
    vm_min = min(vms) if vms else 0
    vm_max = max(vms) if vms else 0
    t_min = next((r["t_ms"] for r in rows if r["vbat_mv"] == vm_min), -1)
    t_max = next((r["t_ms"] for r in rows if r["vbat_mv"] == vm_max), -1)
    vm_steady = round(sum(r["vbat_mv"] for r in rows[400:600]) / max(1, len(rows[400:600]))) if len(rows) > 400 else 0
    vm_tail = round(sum(r["vbat_mv"] for r in rows[-100:]) / max(1, len(rows[-100:]))) if len(rows) >= 100 else 0
    dt_ok = sum(1 for i in range(1, len(rows)) if rows[i]["t_ms"] - rows[i - 1]["t_ms"] == 1)
    return {
        "id": test_id,
        "samples": len(rows),
        "exact_1ms_steps": dt_ok,
        "reason": end_fields.get("reason", "?"),
        "vm_start_mv": vm_start,
        "vm_min_mv": vm_min,
        "t_vm_min_ms": t_min,
        "sag_from_start_mv": vm_start - vm_min,
        "vm_max_mv": vm_max,
        "t_vm_max_ms": t_max,
        "vm_400_600_avg_mv": vm_steady,
        "vm_tail_avg_mv": vm_tail,
        "peak_pps_l": max((abs(r["pps_l"]) for r in rows), default=0),
        "peak_pps_r": max((abs(r["pps_r"]) for r in rows), default=0),
        "end_cnt_l": rows[-1]["cnt_l"] if rows else 0,
        "end_cnt_r": rows[-1]["cnt_r"] if rows else 0,
    }


def raw_1ms_pps(rows: list[dict[str, int]], side: str) -> list[float]:
    key = f"cnt_{side}"
    out = [0.0]
    for i in range(1, len(rows)):
        dt = max(1, rows[i]["t_ms"] - rows[i - 1]["t_ms"])
        out.append((rows[i][key] - rows[i - 1][key]) * 1000.0 / dt)
    return out


def generate_charts(out_dir: Path, datasets: dict[str, list[dict[str, int]]]):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    # 1. Overview 2x2 grid (each cell shows VM, Applied PWM, and Speed)
    fig, axes = plt.subplots(4, 2, figsize=(16, 14), sharex="col")
    fig.suptitle("1 kHz (1 ms) VM Voltage vs Applied PWM & Wheel Speed (Wheels Lifted)", fontsize=14, fontweight="bold")
    order = [t["id"] for t in TESTS if t["id"] in datasets]
    titles = {t["id"]: t["title"] for t in TESTS}
    for idx, tid in enumerate(order):
        col = idx // 2
        r0 = (idx % 2) * 2
        rows = datasets[tid]
        t = [r["t_ms"] for r in rows]
        vm = [r["vbat_mv"] / 1000.0 for r in rows]
        pwm_l = [r["pwm_l"] for r in rows]
        ref_l = [r["ref_l"] for r in rows]
        pps_l = [r["pps_l"] for r in rows]
        pps_r = [r["pps_r"] for r in rows]

        ax_vm = axes[r0, col]
        ax_vm.plot(t, vm, color="#d62728", linewidth=1.6, label="VM [V] (PA7 1kHz)")
        ax_vm.set_title(titles[tid], fontsize=10, fontweight="bold")
        ax_vm.set_ylabel("VM [V]", color="#d62728")
        ax_vm.grid(True, alpha=0.3)
        ax_vm.legend(loc="upper right", fontsize=8)

        ax_sp = axes[r0 + 1, col]
        ax_sp.plot(t, pps_l, color="#1f77b4", linewidth=1.4, label="Speed L [PPS]")
        ax_sp.plot(t, pps_r, color="#17becf", linewidth=1.1, linestyle="--", label="Speed R [PPS]")
        ax_sp.set_ylabel("Speed [PPS]", color="#1f77b4")
        ax_sp.grid(True, alpha=0.3)
        ax_pw = ax_sp.twinx()
        ax_pw.plot(t, pwm_l, color="#2ca02c", linewidth=1.2, alpha=0.85, label="Applied PWM L [‰]")
        if tid != "T4_PID_TRANSITION":
            ax_pw.plot(t, ref_l, color="#7f7f7f", linewidth=0.9, linestyle=":", label="Cmd PWM [‰]")
        ax_pw.set_ylabel("PWM [‰]", color="#2ca02c")
        lines1, labels1 = ax_sp.get_legend_handles_labels()
        lines2, labels2 = ax_pw.get_legend_handles_labels()
        ax_sp.legend(lines1 + lines2, labels1 + labels2, loc="lower right", fontsize=7.5)
        if r0 + 1 == 3:
            ax_sp.set_xlabel("Time [ms]")

    plt.tight_layout(rect=[0, 0.02, 1, 0.96])
    overview_path = out_dir / "vm_1khz_overview.png"
    fig.savefig(overview_path, dpi=150)
    plt.close(fig)

    # 2. Zoomed Transients: Startup (0..150 ms), Coast-down (580..1200 ms), Reversal (480..750 ms)
    fig2, ax2 = plt.subplots(2, 2, figsize=(15, 10))
    fig2.suptitle("Zoomed 1 kHz Transients: Startup Sag, Slew Rate, Reversal & Hi-Z Coast", fontsize=14, fontweight="bold")

    # (0,0) Startup 0..150 ms: Instant Step vs Slew 20/ms
    a = ax2[0, 0]
    for tid, lbl, col in (
        ("T1_INSTANT_STEP_COAST", "T1 Instant Step (slew=1000)", "#d62728"),
        ("T2_SLEW20_STEP_COAST", "T2 Default Slew (20‰/ms)", "#1f77b4"),
    ):
        if tid in datasets:
            sub = [r for r in datasets[tid] if r["t_ms"] <= 150]
            a.plot([r["t_ms"] for r in sub], [r["vbat_mv"] / 1000.0 for r in sub], color=col, linewidth=1.8, label=lbl)
    a.set_title("A. Startup VM Sag (0 → 150 ms): Instant vs 20‰/ms Slew")
    a.set_xlabel("Time [ms]")
    a.set_ylabel("VM [V]")
    a.grid(True, alpha=0.3)
    a.legend(fontsize=8.5)

    # (0,1) Startup Applied PWM & Speed 0..150 ms
    a = ax2[0, 1]
    for tid, lbl, col in (
        ("T1_INSTANT_STEP_COAST", "T1 Speed L", "#d62728"),
        ("T2_SLEW20_STEP_COAST", "T2 Speed L", "#1f77b4"),
    ):
        if tid in datasets:
            sub = [r for r in datasets[tid] if r["t_ms"] <= 150]
            a.plot([r["t_ms"] for r in sub], [r["pps_l"] for r in sub], color=col, linewidth=1.6, label=lbl)
            a.plot([r["t_ms"] for r in sub], [r["pwm_l"] * 8.0 for r in sub], color=col, linestyle="--", alpha=0.65, label=f"{lbl.split()[0]} PWM×8")
    a.set_title("B. Startup Speed & Applied PWM (0 → 150 ms)")
    a.set_xlabel("Time [ms]")
    a.set_ylabel("PPS / (PWM×8)")
    a.grid(True, alpha=0.3)
    a.legend(fontsize=8)

    # (1,0) Sudden Reversal 480..750 ms
    a = ax2[1, 0]
    if "T3_INSTANT_REVERSAL" in datasets:
        sub = [r for r in datasets["T3_INSTANT_REVERSAL"] if 480 <= r["t_ms"] <= 750]
        t = [r["t_ms"] for r in sub]
        a.plot(t, [r["vbat_mv"] / 1000.0 for r in sub], color="#d62728", linewidth=1.8, label="VM [V]")
        a.set_ylabel("VM [V]", color="#d62728")
        a2 = a.twinx()
        a2.plot(t, [r["pwm_l"] for r in sub], color="#2ca02c", linewidth=1.3, label="Applied PWM L [‰]")
        a2.plot(t, [r["pps_l"] / 8.0 for r in sub], color="#1f77b4", linewidth=1.3, linestyle="--", label="Speed L / 8")
        a2.set_ylabel("PWM [‰] / (PPS/8)")
        l1, lb1 = a.get_legend_handles_labels()
        l2, lb2 = a2.get_legend_handles_labels()
        a.legend(l1 + l2, lb1 + lb2, loc="lower left", fontsize=8)
    a.set_title("C. Reversal +700‰ → -700‰ (480 → 750 ms, incl. 30 ms Hi-Z Gap)")
    a.set_xlabel("Time [ms]")
    a.grid(True, alpha=0.3)

    # (1,1) Coast-down Hi-Z 580..1200 ms + PID 4Q Brake
    a = ax2[1, 1]
    if "T1_INSTANT_STEP_COAST" in datasets:
        sub = [r for r in datasets["T1_INSTANT_STEP_COAST"] if 580 <= r["t_ms"] <= 1200]
        t = [r["t_ms"] for r in sub]
        a.plot(t, [r["vbat_mv"] / 1000.0 for r in sub], color="#d62728", linewidth=1.8, label="T1 Coast VM [V]")
        a.set_ylabel("VM [V]", color="#d62728")
        a2 = a.twinx()
        a2.plot(t, [r["pps_l"] for r in sub], color="#1f77b4", linewidth=1.4, label="T1 Coast Speed L [PPS]")
        a2.set_ylabel("Speed [PPS]", color="#1f77b4")
        l1, lb1 = a.get_legend_handles_labels()
        l2, lb2 = a2.get_legend_handles_labels()
        a.legend(l1 + l2, lb1 + lb2, loc="upper right", fontsize=8)
    a.set_title("D. Hi-Z Coast-Down After 100% Step (580 → 1200 ms)")
    a.set_xlabel("Time [ms]")
    a.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0.02, 1, 0.96])
    zoom_path = out_dir / "vm_1khz_zoom_transients.png"
    fig2.savefig(zoom_path, dpi=150)
    plt.close(fig2)
    return overview_path, zoom_path


def main() -> int:
    parser = argparse.ArgumentParser(description="1 kHz VM + Motor transient debug & plotting tool")
    parser.add_argument("--port", default="", help="Windows Outgoing SPP COM port (e.g. COM5)")
    parser.add_argument("--out", default="results/vm_1khz_debug_20261216", help="Output directory")
    parser.add_argument("--plot", default="", help="Plot existing CSVs from directory without capturing")
    args = parser.parse_args()

    out_dir = Path(args.plot or args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    datasets: dict[str, list[dict[str, int]]] = {}
    summaries: list[dict] = []

    if args.plot:
        for t in TESTS:
            csv_path = out_dir / f"{t['id']}.csv"
            if csv_path.is_file():
                rows = load_csv(csv_path)
                datasets[t["id"]] = rows
                summaries.append(summarize_run(t["id"], rows, {"reason": "LOADED"}))
    else:
        port = args.port or detect_outgoing_port()
        if not port:
            raise SystemExit("Could not auto-detect unique outgoing SPP port; pass --port COMx")
        print(f"[1kHz-DEBUG] Connecting to {port} ...")
        link = SPPLink(port)
        try:
            hs = link.handshake()
            print(f"[1kHz-DEBUG] Handshake OK: {hs.get('vm', '')} | {hs.get('snapshot', '')}")
            link.navigate_to_1box_enc()
            print("[1kHz-DEBUG] Armed 1 Box Forward (Encoder Only). Running 1 kHz suite...")
            for t in TESTS:
                print(f"[1kHz-DEBUG] Running {t['id']} ({t['cmd']}) ...")
                rows, end_fields = link.run_mtest(t["cmd"])
                csv_path = out_dir / f"{t['id']}.csv"
                save_csv(csv_path, rows)
                datasets[t["id"]] = rows
                summary = summarize_run(t["id"], rows, end_fields)
                summaries.append(summary)
                print(f"  -> {summary}")
                time.sleep(0.4)
        finally:
            link.close()

        summary_path = out_dir / "summary.json"
        summary_path.write_text(json.dumps(summaries, indent=2), encoding="utf-8")

    if not datasets:
        raise SystemExit("No datasets found to plot.")
    overview_path, zoom_path = generate_charts(out_dir, datasets)
    print(f"[1kHz-DEBUG] Charts saved:\n  {overview_path}\n  {zoom_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
