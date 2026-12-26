#!/usr/bin/env python3
"""JDY-33 Classic SPP dashboard with menu-only status and sensor data views.

Guarded menu commands, automatic Mode-1 WALL/OPEN and six-channel ADC bars.
Flash auto-save only for valid six-channel calibration.
Run: python tools/classic_spp_dashboard.py --port COM37
"""
from __future__ import annotations

import argparse
import csv
from decimal import Decimal, InvalidOperation
from wheel_plot_data import WheelPlotData
from mpu_angle_view import AngleSample, draw_angle
from mpu_calib_audit import parse_mpu_cal_line, record_mpu_cal_event
from wheel_speed_metrics import summarize_wheels, save_wheel_summary
import os
from collections import defaultdict, deque
from datetime import datetime
from pathlib import Path
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from classic_spp_protocol import (LineFramer, MazeState, MazeWriteSession, check_ascii_maze_reachable,
                                  encode_wall_edits, export_ascii_maze, kv_fields, numeric_fields,
                                  parse_ascii_maze, wall_edits_from_walls)
from classic_spp_handshake import SPPHandshake
from classic_spp_ports import classify_port
from spp_dual_log import (DualSessionLog, classify_spp_line,
                          data_to_csv_row, csv_row_text, CSV_COLUMNS,
                          TEST_CSV_COLUMNS, sensor_test_csv, is_menu_navigation_line,
                          decode_turn_observations, TURN_KEYS, TURN_OBS_KEYS, TURN_TRIGGER_KEYS,
                          ONEBOX_CELL_MM, ONEBOX_CELL_COUNTS)


BAUD = 115200
MASS_COMMANDS = {"120": b"[", "130": b"]"}
# Never assume a persistent Windows COM number; auto-pick only if unambiguous.
PREFERRED_PORT = ""
MAX_EVENTS = 4096
MAX_TERMINAL_LINES = 2500
PLOT_COLORS = ("#19b7a6", "#ffb65c")
TURN_FEATURES = ("Mất tường hoặc trụ", "Mất tường", "Trụ riêng")
TURN_SIDES = ("Theo chiều cua", "Trái L0", "Phải R0")


def available_ports():
    try:
        from serial.tools import list_ports
        return list(list_ports.comports())
    except ImportError:
        return []


def suggested_port(ports):
    """Pick a known JDY-33 port, or the sole outgoing Bluetooth COM.

    A Windows Bluetooth Incoming COM can appear in the same device list;
    never infer pairing/MCU readiness from a COM number alone.
    """
    named = []
    outgoing = []
    for port in ports:
        descriptor = " ".join(
            (port.description or "", port.manufacturer or "")
        ).lower()
        direction, _ = classify_port(port.hwid or "")
        if direction == "incoming":
            continue
        if "jdy-33" in descriptor or "nezumi_chan_spp" in descriptor:
            named.append(port.device)
        if direction == "outgoing":
            outgoing.append(port.device)
    if len(named) == 1:
        return named[0]
    if len(named) > 1:
        return None
    return outgoing[0] if len(outgoing) == 1 else None


class SPPReader:
    """Thread owns serial I/O. Tkinter is only touched by the main/UI thread."""

    def __init__(self, events: queue.Queue):
        self.events = events
        self.tx_guard = None
        self.stop = threading.Event()
        # Lease for supervised motion: MCU aborts if H stops for 1000ms.
        self.motion_lease = threading.Event()
        self.commands: queue.Queue[bytes] = queue.Queue(maxsize=32)
        self.thread: threading.Thread | None = None

    def _emit(self, kind: str, value):
        try:
            self.events.put_nowait((kind, value))
        except queue.Full:
            # Never block a serial receive thread on a slow GUI.
            pass

    def start(self, port: str, baud: int):
        if self.thread and self.thread.is_alive():
            raise RuntimeError("SPP reader already running")
        self.stop.clear()
        self.motion_lease.clear()
        while not self.commands.empty():
            try:
                self.commands.get_nowait()
            except queue.Empty:
                break
        self.thread = threading.Thread(target=self._run, args=(port, baud),
                                       daemon=True, name="jdy33-spp-reader")
        self.thread.start()

    def close(self):
        self.motion_lease.clear()
        self.stop.set()

    def send_menu(self, command: bytes) -> bool:
        if command not in (b"N", b"K", b"O", b"P", b"G", b"g", b"E", b"Y", b"I", b"V", b"R", b"C", *MASS_COMMANDS.values()) or not self.thread or not self.thread.is_alive():
            return False
        if command != b"P" and self.tx_guard and self.tx_guard(command):
            return False
        return self._enqueue(command)

    def send_pid(self, values):
        limits = (10000, 50000, 1000) * 2
        if len(values) != 6 or any(not isinstance(v, int) or not 0 <= v <= m
                                   for v, m in zip(values, limits)):
            return False
        frame = ("p" + "".join(f"{v:05d}" for v in values) + ";").encode("ascii")
        return self._enqueue(frame)

    def send_motion(self, values):
        if len(values) not in (8,10) or any(not isinstance(v,int) or not 0<=v<=99999 for v in values):
            return False
        return self._enqueue(("q"+"".join(f"{v:05d}" for v in values)+";").encode("ascii"))

    def send_cells(self, cells, speed=100):
        return isinstance(cells,int) and 1<=cells<=15 and isinstance(speed,int) and 42<=speed<=100 and self._enqueue(f"m{cells:02d}{speed:03d};".encode("ascii"))

    def send_lc_import(self, values):
        if len(values) != 12 or any(not isinstance(v, int) or v < 0 or v > 20000 for v in values):
            return False
        return self._enqueue(("j" + ",".join(str(v) for v in values) + ";").encode("ascii"))

    def _enqueue(self, command):
        if not self.thread or not self.thread.is_alive():
            return False
        try:
            self.commands.put_nowait(command)
            return True
        except queue.Full:
            return False

    def _run(self, port: str, baud: int):
        connected_at = None
        total_bytes = 0
        fault = None
        try:
            import serial
            with serial.Serial(port=port, baudrate=baud, timeout=0.02,
                               write_timeout=1.5) as link:
                connected_at = time.monotonic()
                self._emit("state", "%s COM open; verifying SPP firmware" % port)
                framer = LineFramer()
                handshake = SPPHandshake()
                last_motion_ping = 0.0
                ping_timeouts = 0
                while not self.stop.is_set():
                    # The first probe may be lost while Windows/RFCOMM or the
                    # MCU is becoming ready. Retry safely and rate-limit probes.
                    now = time.monotonic()
                    if handshake.should_probe(now):
                        link.write(b"?")
                        link.flush()  # Match the previously working two-pane SPP.
                        handshake.record_probe(now)
                        if handshake.attempts == handshake.fast_attempts:
                            self._emit("warning", (
                                "COM open, no SPP CONNECTED after %d probes; "
                                "%d RX bytes. Check firmware/MPU boot status "
                                "and COM Outgoing; use Reconnect COM if needed."
                                % (handshake.attempts, total_bytes)
                            ))
                    # All serial operations remain in this worker, never Tkinter.
                    for _ in range(4):
                        try:
                            command = self.commands.get_nowait()
                        except queue.Empty:
                            break
                        link.write(command)
                        ping_timeouts = 0
                    if self.motion_lease.is_set() and (
                            time.monotonic() - last_motion_ping >= 0.15):
                        last_motion_ping = time.monotonic()
                        try:
                            link.write(b"H")
                            ping_timeouts = 0
                        except serial.SerialTimeoutException:
                            ping_timeouts += 1
                            if ping_timeouts == 1:
                                self._emit("warning", "SPP TX stall on heartbeat; retrying")
                            elif ping_timeouts >= 3:
                                raise
                    chunk = link.read(link.in_waiting or 1)
                    if not chunk:
                        continue
                    total_bytes += len(chunk)
                    if total_bytes == len(chunk):
                        self._emit("state", "SPP RX data seen; waiting for firmware handshake")
                    if total_bytes <= len(chunk) or total_bytes % 512 < len(chunk):
                        self._emit("rx_bytes", total_bytes)
                    for line in framer.feed(chunk):
                        handshake.observe_line(line)
                        self._emit("line", line)
                    if framer.discarded:
                        self._emit("warning", "Line buffer overflow: %d" % framer.discarded)
                        framer.discarded = 0
        except Exception as exc:
            age = ("before COM opened" if connected_at is None else
                   "%.2fs after COM open" % (time.monotonic() - connected_at))
            fault = "%s: %s (%s; %d RX bytes)" % (type(exc).__name__,
                                                   exc, age, total_bytes)
            self._emit("warning", "SPP DISCONNECT: " + fault)
        finally:
            state = ("Disconnected after SPP error: " + fault if fault else
                     "Disconnected by user" if self.stop.is_set() else
                     "SPP port closed")
            self._emit("closed", state)


class Dashboard:
    def __init__(self, root: tk.Tk, default_port: str):
        self.root = root
        self.root.title("Nezumi Chan | Bluetooth Classic SPP")
        self.root.geometry("1160x760")
        self.root.minsize(880, 560)
        self.root.protocol("WM_DELETE_WINDOW", self.quit)

        self.events: queue.Queue = queue.Queue(maxsize=MAX_EVENTS)
        self.reader = SPPReader(self.events)
        self.maze = MazeState()
        self.wheel_data = WheelPlotData()
        self.angle_sample = AngleSample()
        self.angle_preview = False
        self.angle_last_rx = None
        self.angle_ready = False
        self.mpu_cal_state = 0
        self._last_mpu_cal_key = None
        self.wheel_preview = False
        self.wheel_dirty = True
        self.metrics = {}
        self.series = defaultdict(lambda: deque(maxlen=400))
        self.samples = 0
        self.total_lines = 0
        self._replaying = False
        self._last_auto_log = None
        self._logging_disabled = False
        self.dual_log = DualSessionLog(Path(__file__).resolve().parents[1] / "logs" / "spp_runs")
        self.maze_dirty = True
        self.plot_dirty = True
        self.last_plot = 0.0
        self.filter_text = tk.StringVar(value="")
        self.data_filter = tk.StringVar(value="All")
        self.status = tk.StringVar(value="Disconnected")
        self.port_value = tk.StringVar(value=default_port)
        self.baud_value = tk.StringVar(value=str(BAUD))
        self.map_status = tk.StringVar(value=self.maze.status)
        self.rx_count = tk.StringVar(value="0 lines")
        self.vbat_text = tk.StringVar(value="VM: -- V")
        self.vbat_mv = None
        self.menu_ready = False
        self.mass_timer = None
        self.onebox_capable = False
        self.mpu_boot_ok = True
        self.rx_byte_count = tk.StringVar(value="RX 0 bytes")
        self._reconnect_attempts = 0
        self.active_test_name = None
        self.test_stream_running = False
        self.onebox_start_pending = False
        self.quick_target = None
        self._quick_nav_expect_snap = False
        self._quick_nav_timer = None
        self._quick_nav_wait_until = 0.0
        self.quick_buttons = []
        self.active_data_stream = None
        self.sensor_mask = dict.fromkeys(("IR", "MPU", "ENC", "MOTOR"), False)
        self.sensor_live = {}
        self.cal_rows=deque(maxlen=1000)
        self.cal_live=(0,)*6
        self.cal_live_valid=False
        self.cal_monitoring=False
        self.cal_phase="IDLE"
        self.cal_stage="IDLE"
        self.cal_protocol_error=False
        self.cal_wall_state=[False]*6
        self.cal_thresholds={}
        self.cal_review=False
        self.cal_visible=False
        self.cal_hub_active=False
        self.cal_note=tk.StringVar(value="Mode 1: chọn để bắt đầu")
        self.plot_a = tk.StringVar(value="l0")
        self.plot_b = tk.StringVar(value="r0")

        style = ttk.Style()
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure("Title.TLabel", font=("Segoe UI", 15, "bold"))
        style.configure("Muted.TLabel", font=("Segoe UI", 9))
        self._build()
        self.refresh_ports()
        self.root.after(40, self.poll)
        self.root.after(150, self.redraw)

    def _build(self):
        outer = ttk.Frame(self.root, padding=12)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="Nezumi Chan · Classic SPP Console",
                  style="Title.TLabel").pack(anchor="w")
        ttk.Label(outer, text="JDY-33 · STM32 USART2 PA2/PA3 · '?' check, N=Next, K=Select, N=Retry / K=Exit in Mode 1. "
                  "Mode 1 is stationary: wall capture → open-space capture; motors remain locked.",
                  style="Muted.TLabel").pack(anchor="w", pady=(1, 8))
        bar = ttk.Frame(outer)
        bar.pack(fill="x", pady=(0, 8))
        ttk.Label(bar, text="SPP COM:").pack(side="left")
        self.ports_box = ttk.Combobox(bar, width=36, textvariable=self.port_value)
        self.ports_box.pack(side="left", padx=(5, 6))
        ttk.Button(bar, text="Refresh", command=self.refresh_ports).pack(side="left")
        ttk.Label(bar, text="Baud:").pack(side="left", padx=(12, 4))
        ttk.Combobox(bar, textvariable=self.baud_value, width=9,
                     values=("9600", "38400", "57600", "115200", "230400"),
                     state="readonly").pack(side="left")
        self.connect_btn = ttk.Button(bar, text="Connect", command=self.connect)
        self.connect_btn.pack(side="left", padx=(10, 4))
        ttk.Button(bar, text="Disconnect", command=self.disconnect).pack(side="left")
        ttk.Button(bar, text="Reconnect COM", command=self.reconnect).pack(side="left", padx=(4, 0))
        ttk.Button(bar, text="Replay CSV/log", command=self.open_log).pack(side="right")
        ttk.Button(bar, text="Open logs folder", command=self.open_logs_folder).pack(
            side="right", padx=(4, 4))

        info = ttk.Frame(outer)
        info.pack(fill="x", pady=(0, 7))
        ttk.Label(info, textvariable=self.status).pack(side="left")
        ttk.Label(info, textvariable=self.rx_count).pack(side="right")
        ttk.Label(info, textvariable=self.rx_byte_count).pack(side="right", padx=(0, 12))
        self.vbat_label = tk.Label(info, textvariable=self.vbat_text,
                                   font=("Segoe UI", 9, "bold"),
                                   fg="#64748b", padx=8, pady=1)
        self.vbat_label.pack(side="right", padx=(0, 12))

        self.tabs = ttk.Notebook(outer)
        self.tabs.pack(fill="both", expand=True)
        self.terminal_tab = ttk.Frame(self.tabs, padding=8)
        self.maze_tab = ttk.Frame(self.tabs, padding=8)
        self.telemetry_tab = ttk.Frame(self.tabs, padding=8)
        self.tabs.add(self.terminal_tab, text="Terminal")
        self.tabs.add(self.maze_tab, text="Maze viewer")
        self.tabs.add(self.telemetry_tab, text="PID Tuning")
        self.analysis_tab=ttk.Frame(self.tabs,padding=8)
        self.tabs.add(self.analysis_tab,text="Motion Analysis")
        self._terminal_widgets()
        self._maze_widgets()
        self._telemetry_widgets()
        self._analysis_widgets()

    def _terminal_widgets(self):
        quick = ttk.LabelFrame(self.terminal_tab, text="Chọn nhanh Mode (1-Click)", padding=3)
        quick.pack(fill="x", pady=(0, 3))
        qrow1 = ttk.Frame(quick)
        qrow1.pack(fill="x")
        quick_primary = (
            ("Double Wall (IR)", "DW"),
            ("Front Align (IR)", "FA"),
            ("1 Box (+MPU)", "1BOX_MPU"),
            ("Calib Mode 1", "CAL"),
            ("All Sensors", "ALL_SENSORS"),
        )
        quick_more = (
            ("1 Box (Enc)", "1BOX_ENC"),
            ("Multi-Box (Enc)", "MULTI_ENC"),
            ("Multi-Box (+MPU)", "MULTI_MPU"),
            ("Pivot 90° L", "PIVOT_90L"),
            ("Pivot 90° R", "PIVOT_90R"),
            ("Pivot 180° L", "PIVOT_180L"),
            ("IR Log", "IR_LOG"),
            ("MPU Log", "MPU_LOG"),
            ("Encoder Log", "ENC_LOG"),
        )
        for label, target_id in quick_primary:
            b = ttk.Button(qrow1, text=label, state="disabled",
                           command=lambda tid=target_id: self.quick_select_mode(tid))
            b.pack(side="left", padx=(0, 4))
            self.quick_buttons.append(b)
        self.more_modes_menu = tk.Menu(self.root, tearoff=0)
        for label, target_id in quick_more:
            self.more_modes_menu.add_command(
                label=label, command=lambda tid=target_id: self.quick_select_mode(tid))
        self.more_modes_btn = ttk.Button(
            qrow1, text="Mode khác ▾", state="disabled",
            command=lambda: self.more_modes_menu.tk_popup(
                self.more_modes_btn.winfo_rootx(),
                self.more_modes_btn.winfo_rooty() + self.more_modes_btn.winfo_height()))
        self.more_modes_btn.pack(side="left", padx=(0, 4))
        self.quick_buttons.append(self.more_modes_btn)

        self.ta_dir_left = tk.BooleanVar(value=True)
        self.turn_menu = tk.Menu(self.root, tearoff=0)
        self.turn_menu.add_checkbutton(
            label="Chiều: Trái (+1) (bỏ tích = Phải -1)",
            variable=self.ta_dir_left, command=self._on_ta_dir_changed)
        self.turn_menu.add_separator()
        for idx, (arc_code, arc_label) in enumerate((
            ("SS90E", "SS90E 90°"), ("SS90F", "SS90F Fast"), ("SS180", "SS180°"),
            ("SD45", "SD45 In"), ("DS45", "DS45 Out"), ("SD135", "SD135 In"),
            ("DS135", "DS135 Out"), ("DD90", "DD90 Diag"),
        )):
            self.turn_menu.add_command(
                label=arc_label,
                command=lambda k=idx, n=arc_code: self.quick_select_turn_arc(k, n))
        self.turn_menu.add_separator()
        self.turn_menu.add_command(
            label="Diag Straight", command=lambda: self.quick_select_mode("TURN_DIAG"))
        self.turn_drawer_btn = ttk.Button(
            qrow1, text="Motion Turn ▾", state="disabled",
            command=lambda: self.turn_menu.tk_popup(
                self.turn_drawer_btn.winfo_rootx(),
                self.turn_drawer_btn.winfo_rooty() + self.turn_drawer_btn.winfo_height()))
        self.turn_drawer_btn.pack(side="left", padx=(0, 4))
        self.quick_buttons.append(self.turn_drawer_btn)
        self.turn_drawer = ttk.Frame(quick)
        self.turn_drawer_open = False
        self.ta_dir_btn = ttk.Button(self.turn_drawer, text="Chiều: Trái (+1)")
        self.turn_arc_buttons = [self.turn_drawer_btn]
        self.diag_quick_btn = self.turn_drawer_btn
        controls = ttk.Frame(self.terminal_tab)
        controls.pack(fill="x", pady=(0, 4))
        self.main_split = ttk.PanedWindow(self.terminal_tab, orient="vertical")
        self.main_split.pack(fill="both", expand=True)
        panes = ttk.PanedWindow(self.main_split, orient="horizontal")
        self.main_split.add(panes, weight=3)
        term_pane = ttk.LabelFrame(panes, text="Terminal — trạng thái & sự kiện", padding=4)
        term_bar = ttk.Frame(term_pane)
        term_bar.pack(fill="x", pady=(0, 3))
        ttk.Label(term_bar, text="Log sự kiện & trả lời từ STM32", style="Muted.TLabel").pack(side="left")
        ttk.Button(term_bar, text="Clear", command=self.clear_status).pack(side="right")
        self.mass_button = ttk.Menubutton(term_bar, text="Robot: — g", state="disabled")
        mass_menu = tk.Menu(self.mass_button, tearoff=False)
        for grams, cmd in MASS_COMMANDS.items():
            mass_menu.add_command(label=f"Robot + pin: {grams} g",
                                  command=lambda c=cmd: self._set_robot_mass(c))
        self.mass_button.configure(menu=mass_menu)
        self.mass_button.pack(side="right", padx=6)
        self.status_text = self._make_log_text(term_pane, "word")
        left = ttk.LabelFrame(panes, text="Continuous data — sensor samples", padding=5)
        dashboard = self.sensor_dashboard = ttk.LabelFrame(left, text="Sensor Dashboard", padding=2)
        dashboard.rowconfigure(0, weight=1)
        for col, weight in enumerate((3, 2, 4)):
            dashboard.columnconfigure(col, weight=weight, uniform="sensor")
        self.ir_panel = ttk.LabelFrame(dashboard, text="IR — 6 ADC")
        self.ir_panel.grid(row=0, column=0, sticky="nsew", padx=3)
        self.ir_canvas = tk.Canvas(self.ir_panel, bg="#101923", highlightthickness=0, width=240, height=130)
        self.ir_canvas.pack(fill="both", expand=True)
        self.encoder_panel = ttk.LabelFrame(dashboard, text="Encoder / Motion")
        self.encoder_panel.grid(row=0, column=2, sticky="nsew", padx=3)
        self.encoder_summary = ttk.Label(self.encoder_panel, text="ENC DISABLED", justify="left")
        self.encoder_summary.pack(fill="x", padx=4, pady=2)
        right_outer = ttk.LabelFrame(panes, text="Mode selection", padding=4)
        self.left_log_frame = left
        panes.add(term_pane, weight=2)
        panes.add(left, weight=2)
        panes.add(right_outer, weight=2)
        right_canvas = tk.Canvas(right_outer, highlightthickness=0)
        right_vsb = ttk.Scrollbar(right_outer, orient="vertical", command=right_canvas.yview)
        right_canvas.configure(yscrollcommand=right_vsb.set)
        right_vsb.pack(side="right", fill="y")
        right_canvas.pack(side="left", fill="both", expand=True)
        right = ttk.Frame(right_canvas)
        right_win = right_canvas.create_window((0, 0), window=right, anchor="nw")
        right.bind("<Configure>", lambda _e: right_canvas.configure(scrollregion=right_canvas.bbox("all")))
        right_canvas.bind("<Configure>", lambda e: right_canvas.itemconfigure(right_win, width=e.width))
        right_canvas.bind("<Enter>", lambda _e: right_canvas.bind_all("<MouseWheel>", lambda ev: right_canvas.yview_scroll(int(-1 * (ev.delta / 120)), "units")))
        right_canvas.bind("<Leave>", lambda _e: right_canvas.unbind_all("<MouseWheel>"))

        data_bar = ttk.Frame(left)
        data_bar.pack(fill="x", pady=(0, 5))
        ttk.Label(data_bar, text="Stream:").pack(side="left")
        self.data_filter_combo = ttk.Combobox(
            data_bar, textvariable=self.data_filter, width=12,
            values=("All", "CAL_IR", "MPU", "PIVOT_CSV", "IR", "ENC",
                    "ONEBOX_CSV", "ALL", "ENC_CSV", "CSV", "DATA"),
            state="readonly")
        self.data_filter_combo.pack(side="left", padx=5)
        ttk.Button(data_bar, text="Clear data", command=self.clear_data).pack(side="right")
        self.data_split = ttk.PanedWindow(left, orient="vertical")
        self.data_split.pack(fill="both", expand=True)
        self.log_pane = ttk.Frame(self.data_split)
        self.data_split.add(self.log_pane, weight=1)
        self.data_text = self._make_log_text(self.log_pane, "none")
        self.data_text.configure(height=6)
        self.cal_pane=ttk.LabelFrame(self.ir_panel,text="Mode 1 — IR calibration (6 mắt)")
        ttk.Label(self.cal_pane,textvariable=self.cal_note).pack(anchor="w")
        self.cal_canvas=tk.Canvas(self.cal_pane,bg="#101923",height=125,highlightthickness=0)
        self.cal_canvas.pack(fill="both",expand=True)
        self.cal_canvas.bind("<Configure>",lambda event:self._draw_calibration_panel())
        cal_actions = ttk.Frame(self.cal_pane)
        cal_actions.pack(fill="x", pady=3)
        self.cal_open_btn = ttk.Button(
            cal_actions, text="Bắt đầu OPEN (O)", state="disabled",
            command=self.request_calibration_open)
        self.cal_open_btn.pack(side="left", padx=(0, 6))
        self.cal_again_btn = ttk.Button(
            cal_actions, text="Calibrate Again", state="disabled",
            command=self.request_calibration_again)
        self.cal_again_btn.pack(side="left")
        ttk.Label(cal_actions, text="KEY ngắn: đo lại | KEY giữ: thoát").pack(side="left", padx=6)
        self.wheel_pane = ttk.Frame(self.encoder_panel)
        self.wheel_pane.pack(fill="both", expand=True)
        self.wheel_pane.columnconfigure(0, weight=1, uniform="wheel")
        self.wheel_pane.columnconfigure(1, weight=1, uniform="wheel")
        self.wheel_pane.rowconfigure(1, weight=1)
        self.wheel_canvases = []
        self.wheel_checks = {}
        legend = ttk.Frame(self.wheel_pane)
        legend.grid(row=0, column=0, columnspan=2, sticky="ew")
        for key, label in (("ref", "REF"), ("speed", "SPEED"), ("error", "ERROR"), ("pwm", "PWM"), ("count", "ENC")):
            var = tk.BooleanVar(value=True)
            self.wheel_checks[key] = var
            ttk.Checkbutton(legend, text=label, variable=var,
                            command=self._mark_wheels).pack(side="left")
        for i, side in enumerate(("L", "R")):
            frame = ttk.LabelFrame(self.wheel_pane, text="Motor " + ("trái (L)" if i == 0 else "phải (R)"))
            frame.grid(row=1, column=i, sticky="nsew", padx=2)
            canvas = tk.Canvas(frame, bg="#101923", highlightthickness=0, width=145, height=145)
            canvas.pack(fill="both", expand=True)
            canvas.bind("<Configure>", lambda event: self._mark_wheels())
            self.wheel_canvases.append(canvas)
        self.angle_pane = ttk.LabelFrame(dashboard, text="MPU — Yaw / góc quay Micromouse")
        self.angle_pane.grid(row=0, column=1, sticky="nsew", padx=3)
        self.angle_canvas = tk.Canvas(self.angle_pane, bg="#081722", highlightthickness=0, height=160)
        self.angle_canvas.pack(fill="both", expand=True)
        self.angle_canvas.bind("<Configure>", lambda event: self._draw_angle_panel())
        # Header is selected when the first frame identifies ENC/IR/MPU.

        self.next_btn = ttk.Button(controls, text="Chuyển",
                                   command=lambda: self.send_menu(b"N"), state="disabled")
        self.next_btn.pack(side="left", padx=(0, 6))
        self.select_btn = ttk.Button(controls, text="Chọn",
                                     command=lambda: self.send_menu(b"K"), state="disabled")
        self.select_btn.pack(side="left")
        stream_bar = controls
        self.start_test_btn = ttk.Button(stream_bar, text="Start",
                                         command=lambda: self.send_test_control(b"G"),
                                         state="disabled")
        self.start_test_btn.pack(side="left", padx=(0, 6))
        self.stop_test_btn = ttk.Button(stream_bar, text="Stop",
                                        command=lambda: self.send_test_control(b"P"),
                                        state="disabled")
        self.stop_test_btn.pack(side="left")
        reset_bar = controls
        self.reset_enc_btn = ttk.Button(reset_bar, text="Reset ENC",
                                        command=lambda: self.send_sensor_reset(b"E", "Encoder Test"),
                                        state="disabled")
        self.reset_enc_btn.pack(side="left", padx=(0, 6))
        self.reset_yaw_btn = ttk.Button(reset_bar, text="Zero Yaw",
                                        command=lambda: self.send_sensor_reset(b"Y", "MPU Test"),
                                        state="disabled")
        self.reset_yaw_btn.pack(side="left", padx=(0, 6))
        self.calib_mpu_btn = ttk.Button(reset_bar, text="Calib MPU",
                                        command=self.send_mpu_calib,
                                        state="disabled")
        self.calib_mpu_btn.pack(side="left", padx=(0, 6))
        self.restart_ir_btn = ttk.Button(reset_bar, text="Reset IR",
                                         command=lambda: self.send_sensor_reset(b"I", "IR Test"),
                                         state="disabled")
        self.restart_ir_btn.pack(side="left")
        self.multi_panel=ttk.LabelFrame(right,text="Multi Box Forward",padding=5)
        self.multi_cells=tk.StringVar(value="5")
        self.multi_speed=tk.StringVar(value="100")
        self.multi_speed_ack=None
        self.multi_ack=None
        self.multi_pending=False
        self.multi_cruise=850
        self.multi_info=tk.StringVar(value="Waiting for STM32 settings")
        self.multi_progress=tk.StringVar(value="0 / 5 cells")
        self.multi_progress_value=tk.DoubleVar(value=0)
        multi_row=ttk.Frame(self.multi_panel);multi_row.pack(fill="x")
        ttk.Label(multi_row,text="Cells (1–15):").pack(side="left")
        self.multi_entry=ttk.Entry(multi_row,textvariable=self.multi_cells,width=5);self.multi_entry.pack(side="left",padx=4)
        ttk.Label(multi_row,text="Speed % (42–100):").pack(side="left")
        self.multi_speed_entry=ttk.Entry(multi_row,textvariable=self.multi_speed,width=5);self.multi_speed_entry.pack(side="left",padx=4)
        self.multi_apply=ttk.Button(multi_row,text="Apply",command=self.apply_cells);self.multi_apply.pack(side="left")
        ttk.Label(self.multi_panel,textvariable=self.multi_info,wraplength=300).pack(anchor="w")
        self.multi_mode_note=tk.StringVar(value="IR OFF")
        ttk.Label(self.multi_panel,textvariable=self.multi_mode_note).pack(anchor="w")
        ttk.Label(self.multi_panel,textvariable=self.multi_progress).pack(anchor="w")
        self.multi_bar=ttk.Progressbar(self.multi_panel,variable=self.multi_progress_value,maximum=100);self.multi_bar.pack(fill="x")
        self.multi_speed.trace_add("write",lambda *_:self._update_test_controls() if hasattr(self,"pid_status_bar") else None)
        self.multi_cells.trace_add("write",lambda *_:self._update_test_controls() if hasattr(self,"pid_status_bar") else None)
        self.mtest_panel = ttk.LabelFrame(right, text="Motor & Encoder Load Test (1500 RPM)", padding=5)
        self.mtest_running = False
        self.mtest_last = None
        self.mtest_baseline = None
        self.mtest_mode = tk.StringVar(value="0: PWM Step (‰)")
        self.mtest_wheel = tk.StringVar(value="0: Both")
        self.mtest_left = tk.StringVar(value="300")
        self.mtest_right = tk.StringVar(value="300")
        self.mtest_dur = tk.StringVar(value="1500")
        self.mtest_ramp = tk.StringVar(value="0")
        self.mtest_ppr = tk.StringVar(value="269")
        self.mtest_summary = tk.StringVar(value="Chọn preset hoặc nhập L/R rồi bấm Run Motor Test (Mode 5: L=counts, R=cruise PPS, ms=accel, Ramp=decel).")
        mt_r1 = ttk.Frame(self.mtest_panel); mt_r1.pack(fill="x", pady=1)
        ttk.Label(mt_r1, text="Mode:").pack(side="left")
        ttk.Combobox(mt_r1, textvariable=self.mtest_mode, state="readonly", width=18,
                     values=("0: PWM Step (‰)", "1: Speed PID (PPS)", "2: PWM Ramp (‰)",
                             "3: PID Multi-Step", "4: PWM Up/Down", "5: Straight+MPU")).pack(side="left", padx=3)
        ttk.Label(mt_r1, text="Bánh/MPU:").pack(side="left")
        ttk.Combobox(mt_r1, textvariable=self.mtest_wheel, state="readonly", width=9,
                     values=("0: Both/Enc", "1: L / +MPU", "2: Right")).pack(side="left", padx=3)
        mt_r2 = ttk.Frame(self.mtest_panel); mt_r2.pack(fill="x", pady=2)
        for lbl, var, w in (("L:", self.mtest_left, 6), ("R:", self.mtest_right, 6),
                            ("ms/Acc:", self.mtest_dur, 6), ("Rmp/Dec:", self.mtest_ramp, 6), ("PPR:", self.mtest_ppr, 4)):
            ttk.Label(mt_r2, text=lbl).pack(side="left")
            ttk.Entry(mt_r2, textvariable=var, width=w).pack(side="left", padx=2)
        mt_r3 = ttk.Frame(self.mtest_panel); mt_r3.pack(fill="x", pady=2)
        ttk.Button(mt_r3, text="MAX 100%", command=lambda: self._mtest_preset(0, 1000, 1000, 900, 0, 0)).pack(side="left", padx=1)
        ttk.Button(mt_r3, text="Up/Dn 100%", command=lambda: self._mtest_preset(4, 1000, 1000, 3200, 0, 0)).pack(side="left", padx=1)
        ttk.Button(mt_r3, text="PID 8500", command=lambda: self._mtest_preset(1, 8500, 8500, 1200, 0, 0)).pack(side="left", padx=1)
        ttk.Button(mt_r3, text="2v +MPU", command=lambda: self._mtest_preset(5, 538, 3000, 6000, 7000, 1)).pack(side="left", padx=1)
        ttk.Button(mt_r3, text="3v MAX+MPU", command=lambda: self._mtest_preset(5, 807, 8500, 12000, 14000, 1)).pack(side="left", padx=1)
        mt_r4 = ttk.Frame(self.mtest_panel); mt_r4.pack(fill="x", pady=2)
        self.mtest_run_btn = ttk.Button(mt_r4, text="Run Motor Test", command=self._mtest_start)
        self.mtest_run_btn.pack(side="left", padx=2)
        self.mtest_base_btn = ttk.Button(mt_r4, text="Save No-Load Baseline", command=self._mtest_save_baseline)
        self.mtest_base_btn.pack(side="left", padx=2)
        ttk.Button(mt_r4, text="Stop (P)", command=lambda: self.send_menu(b"P")).pack(side="left", padx=2)
        ttk.Label(self.mtest_panel, textvariable=self.mtest_summary, wraplength=340, justify="left").pack(anchor="w")
        self.pid_panel = ttk.LabelFrame(right, text="Wheel PID (RAM) — PPS / permille", padding=6)
        self.pid_values = [tk.StringVar(value=x) for x in ("0.09", "0.25", "0", "0.09", "0.25", "0")]
        self.pid_ready = False
        self.pid_pending = False
        self.pid_entries = []
        for col, side in enumerate(("L", "R")):
            ttk.Label(self.pid_panel, text="Motor " + ("trái" if col == 0 else "phải")).grid(row=0, column=col*2, columnspan=2, sticky="w")
            for row, gain in enumerate(("P", "I", "D"), 1):
                ttk.Label(self.pid_panel, text=f"{gain}_{side}").grid(row=row, column=col*2, padx=4, pady=2)
                entry = ttk.Entry(self.pid_panel, textvariable=self.pid_values[col*3+row-1], width=12)
                entry.grid(row=row, column=col*2+1, padx=4, pady=2, sticky="ew")
                self.pid_entries.append(entry)
        self.pid_apply_btn = ttk.Button(self.pid_panel, text="Áp dụng PID", command=self.apply_pid, state="disabled")
        self.pid_apply_btn.grid(row=4, column=0, columnspan=4, pady=4)
        self.motion_panel = ttk.LabelFrame(self.telemetry_tab, text="Motion tuning (RAM; select Encoder / PID first)", padding=4)
        self.motion_values=[tk.StringVar(value=str(v)) for v in (850,220,2200,450,3,220,40,2,35,2)]
        self.motion_entries=[]
        self.motion_ready=False
        self.motion_pending=False
        labels=("Cruise PPS","Min PPS","Accel PPS/s","Decel counts","Sync Kp","Sync cap PPS","Pivot Kp","Pivot Kd","Heading Kp","Heading Kd")
        for i,(label,var) in enumerate(zip(labels,self.motion_values)):
            col=(i%4)*2; row=i//4
            ttk.Label(self.motion_panel,text=label).grid(row=row,column=col,padx=2,pady=2)
            e=ttk.Entry(self.motion_panel,textvariable=var,width=7,state="disabled")
            e.grid(row=row,column=col+1,padx=2); self.motion_entries.append(e)
        self.motion_note=tk.StringVar(value="Select PID on STM32 to read values.")
        self.motion_apply=ttk.Button(self.motion_panel,text="Apply motion",command=self.apply_motion,state="disabled")
        self.motion_apply.grid(row=3,column=0,columnspan=2,pady=3)
        ttk.Label(self.motion_panel,textvariable=self.motion_note).grid(row=3,column=2,columnspan=6,sticky="w")
        self.pid_note = tk.StringVar(value="Chờ thông số từ STM32")
        ttk.Label(self.pid_panel, textvariable=self.pid_note, wraplength=360).grid(row=5, column=0, columnspan=4, sticky="w")
        status_bar = self.pid_status_bar = ttk.Frame(right)
        status_bar.pack(fill="x", pady=(0, 5))
        ttk.Label(status_bar, text="Menu / Calibration — trạng thái và thao tác",
                  style="Muted.TLabel").pack(side="left")
        ttk.Button(status_bar, text="Clear", command=self.clear_status).pack(side="right")
        self.dw_panel=ttk.LabelFrame(right,text="Wall PID + Gyro Fusion (Flash)",padding=5)
        self.dw_vars=[tk.StringVar(value="") for _ in range(8)]
        self.dw_profile=0;self.dw_flash_ready=False;self.dw_request_id=0;self.dw_expected=None
        self.dw_profile_names=("SEARCH","FAST","SPEED")
        self.dw_profile_buttons=[]
        self.dw_front_align=tk.BooleanVar(value=True)
        self.dw_gyro_fb=tk.BooleanVar(value=True)
        self.dw_entries=[];self.dw_ack=None;self.dw_pending=False;self.dw_valid=False
        self.dw_note=tk.StringVar(value="Waiting for STM32")
        for i,(label,var) in enumerate(zip(("Kp","Ki","Kd","Cap PPS","Speed PPS","Cells","Rounds","Kg (Gyro)"),self.dw_vars)):
            ttk.Label(self.dw_panel,text=label).grid(row=i//4*2,column=i%4)
            e=ttk.Entry(self.dw_panel,textvariable=var,width=8);e.grid(row=i//4*2+1,column=i%4,padx=2);self.dw_entries.append(e)
            var.trace_add("write",lambda *_:self._update_test_controls() if hasattr(self,"status_text") and not getattr(self,"dw_updating",False) else None)
        self.dw_fa_chk=ttk.Checkbutton(self.dw_panel,text="Front Align cuối hành lang (L90/R90 Flash)",variable=self.dw_front_align,command=lambda:self._update_test_controls() if hasattr(self,"status_text") and not getattr(self,"dw_updating",False) else None)
        self.dw_fa_chk.grid(row=4,column=0,columnspan=4,sticky="w",pady=(2,1))
        self.dw_gyro_chk=ttk.Checkbutton(self.dw_panel,text="Gyro khi mất 2 tường (mask=0 -> Heading Hold)",variable=self.dw_gyro_fb,command=lambda:self._update_test_controls() if hasattr(self,"status_text") and not getattr(self,"dw_updating",False) else None)
        self.dw_gyro_chk.grid(row=5,column=0,columnspan=4,sticky="w",pady=(1,2))
        for i,name in enumerate(self.dw_profile_names):
            b=ttk.Button(self.dw_panel,text=name,command=lambda j=i:self.select_dw_profile(j))
            b.grid(row=6,column=i,sticky="ew",padx=2,pady=3);self.dw_profile_buttons.append(b)
        self.dw_selected_note=tk.StringVar(value="No Flash profile loaded")
        ttk.Label(self.dw_panel,textvariable=self.dw_selected_note).grid(row=7,column=0,columnspan=4)
        self.dw_apply=ttk.Button(self.dw_panel,text="Save to Flash",command=self.apply_dw);self.dw_apply.grid(row=8,column=0,columnspan=4)
        ttk.Label(self.dw_panel,textvariable=self.dw_note,wraplength=350).grid(row=9,column=0,columnspan=4)

        self.fa_panel=ttk.LabelFrame(right,text="Front Wall Align — L90/R90 -> Flash + PID",padding=5)
        self.fa_vars=[tk.StringVar(value=v) for v in ("2200","220","55","2000","40","3.8","1600","620")]
        self.fa_hold=tk.BooleanVar(value=True)
        self.fa_entries=[];self.fa_ack=None;self.fa_pending=False;self.fa_saved=False;self.fa_updating=False
        self.fa_note=tk.StringVar(value="Waiting for STM32")
        for i,(label,var) in enumerate(zip(("Kp Dist","Ki Dist","Kd Dist","Kp Yaw","Kd Yaw","Kg Gyro","Max PPS","Max PWM"),self.fa_vars)):
            ttk.Label(self.fa_panel,text=label).grid(row=i//4*2,column=i%4)
            e=ttk.Entry(self.fa_panel,textvariable=var,width=8);e.grid(row=i//4*2+1,column=i%4,padx=2);self.fa_entries.append(e)
            var.trace_add("write",lambda *_:self._update_test_controls() if hasattr(self,"status_text") and not self.fa_updating else None)
        self.fa_hold_chk=ttk.Checkbutton(self.fa_panel,text="Hold liên tục (bỏ tích = tự dừng khi vào tâm)",variable=self.fa_hold,command=lambda:self._update_test_controls() if hasattr(self,"status_text") and not self.fa_updating else None)
        self.fa_hold_chk.grid(row=4,column=0,columnspan=4,sticky="w",pady=(2,2))
        self.fa_apply=ttk.Button(self.fa_panel,text="Apply FA Config",command=self.apply_fa);self.fa_apply.grid(row=5,column=0,columnspan=4)
        ttk.Label(self.fa_panel,textvariable=self.fa_note,wraplength=350).grid(row=6,column=0,columnspan=4)

        self.ta_panel=ttk.LabelFrame(right,text="Motion Turn Arc (RAM)",padding=5)
        self.ta_vars=[tk.StringVar(value=v) for v in ("180.0","300.0","2000","32.0","5.0","6.50","0.35","6.00","1000")]
        self.ta_kind_idx=0
        self.ta_entries=[];self.ta_ack=None;self.ta_pending=False;self.ta_updating=False
        self.ta_trigger_supported = False
        self.ta_course_ok = False
        self._ta_pending_dir_sync=None
        self.ta_note=tk.StringVar(value="Waiting for STM32")
        for i,(label,var) in enumerate(zip(("Speed mm/s","Max W dps","Alpha dps²","Entry mm","Exit mm","Angle Kp","Gyro Kg","Heading Kp","Max PWM"),self.ta_vars)):
            ttk.Label(self.ta_panel,text=label).grid(row=i//3*2,column=i%3)
            e=ttk.Entry(self.ta_panel,textvariable=var,width=9);e.grid(row=i//3*2+1,column=i%3,padx=2);self.ta_entries.append(e)
            var.trace_add("write",lambda *_:self._update_test_controls() if hasattr(self,"status_text") and not self.ta_updating else None)
        self.ta_dir_chk=ttk.Checkbutton(self.ta_panel,text="Chiều Trái (+1) (bỏ tích = Phải -1)",variable=self.ta_dir_left,command=self._on_ta_dir_changed)
        self.ta_dir_chk.grid(row=6,column=0,columnspan=3,sticky="w",pady=(2,2))
        self.ta_course = ttk.Frame(self.ta_panel)
        self.ta_course.grid(row=7,column=0,columnspan=3,sticky="ew",pady=4)
        self.ta_course.grid_remove()
        self.ta_feature = ttk.Combobox(self.ta_course, values=TURN_FEATURES, width=17, state="readonly")
        self.ta_side = ttk.Combobox(self.ta_course, values=TURN_SIDES, width=15, state="readonly")
        for column, (label, combo) in enumerate((("Sự kiện", self.ta_feature), ("Bên cảm biến", self.ta_side))):
            ttk.Label(self.ta_course, text=label).grid(row=0, column=column, sticky="w")
            combo.grid(row=1, column=column, sticky="w", padx=(0, 6))
            combo.current(0)
            combo.bind("<<ComboboxSelected>>", lambda _e: self._update_test_controls())
        self.ta_course_vars = [tk.StringVar(value="0.0") for _ in range(2)]
        for column, (label, var) in enumerate(zip(("Mốc sự kiện (mm)", "Đi tiếp sau mốc (mm)"), self.ta_course_vars)):
            ttk.Label(self.ta_course, text=label).grid(row=2, column=column, sticky="w")
            entry = ttk.Entry(self.ta_course, textvariable=var, width=12)
            entry.grid(row=3, column=column, sticky="w")
            self.ta_entries.append(entry)
            var.trace_add("write", lambda *_: self._update_test_controls() if hasattr(self,"status_text") and not self.ta_updating else None)
        ttk.Label(self.ta_course, text="Gốc đo là tâm trục bánh lúc Start. 0 / 0 dùng mốc tự động cho SS90E/F mặc định.",
                  wraplength=350, justify="left").grid(row=4, column=0, columnspan=2, sticky="w", pady=(3, 0))
        self.ta_apply=ttk.Button(self.ta_panel,text="Apply Turn Arc",command=self.apply_ta);self.ta_apply.grid(row=8,column=0,columnspan=3)
        ttk.Label(self.ta_panel,textvariable=self.ta_note,wraplength=350).grid(row=9,column=0,columnspan=3)

        self.diag_panel=ttk.LabelFrame(right,text="Diagonal Straight / SD45–DIAG–DS45 (RAM)",padding=5)
        self.diag_schema=0
        self.diag_speed_max=4000
        self.diag_extra=[tk.StringVar(value=v) for v in ("2","0","0")]
        self.diag_vars=[tk.StringVar(value=v) for v in ("2","5500","45.00","5.00","2500","350","1.50")]
        self.diag_post_en=tk.BooleanVar(value=False)
        self.diag_entries=[];self.diag_ack=None;self.diag_pending=False;self.diag_updating=False
        self.diag_note=tk.StringVar(value="Waiting for STM32")
        for i,(label,var) in enumerate(zip(("Half-cells","Speed PPS","Heading Kp","Gyro Kd","Cap PPS","Post Th","Post Kp"),self.diag_vars)):
            ttk.Label(self.diag_panel,text=label).grid(row=i//4*2,column=i%4)
            e=ttk.Entry(self.diag_panel,textvariable=var,width=8);e.grid(row=i//4*2+1,column=i%4,padx=2);self.diag_entries.append(e)
            var.trace_add("write",lambda *_:self._update_test_controls() if hasattr(self,"status_text") and not self.diag_updating else None)
        self.diag_post_chk=ttk.Checkbutton(self.diag_panel,text="Tránh cột L45/R45 (tắt hoàn toàn L0/R0)",variable=self.diag_post_en,command=lambda:self._update_test_controls() if hasattr(self,"status_text") and not self.diag_updating else None)
        self.diag_post_chk.grid(row=4,column=0,columnspan=4,sticky="w",pady=(2,2))
        self.diag_extra_widgets=[]
        for i,(label,var) in enumerate(zip(("M0–M3","Offset mm (+R)","Chain 0/1/2"),self.diag_extra)):
            w=ttk.Label(self.diag_panel,text=label);w.grid(row=5,column=i);self.diag_extra_widgets.append(w)
            e=ttk.Entry(self.diag_panel,textvariable=var,width=8);e.grid(row=6,column=i);self.diag_extra_widgets.append(e)
            self.diag_entries.append(e)
            var.trace_add("write",lambda *_:self._update_test_controls() if hasattr(self,"status_text") and not self.diag_updating else None)
        for w in self.diag_extra_widgets:w.grid_remove()
        self.diag_apply=ttk.Button(self.diag_panel,text="Apply Diag Straight",command=self.apply_diag);self.diag_apply.grid(row=7,column=0,columnspan=4)
        ttk.Label(self.diag_panel,textvariable=self.diag_note,wraplength=350).grid(row=8,column=0,columnspan=4)

        self.cal_hub_panel=ttk.LabelFrame(right,text="Mode 1 — Calibration (motor locked)",padding=5)
        self.cal_hub_choice=tk.StringVar(value="IR WALL/OPEN")
        self.cal_hub_status=tk.StringVar(value="Select calibration item")
        self.cal_hub_progress=tk.StringVar(value="IR / MPU / DW+FA / LC")
        self._cal_center_summary=""
        self.dgc_rows=[]
        self.dgc_dirty=False
        ttk.Combobox(self.cal_hub_panel,textvariable=self.cal_hub_choice,state="readonly",
                     values=("IR WALL/OPEN","MPU Bias","Center (DW+FA)","Post Sweep","Wall Lost Sweep","Wall Enter Sweep","Save LC","Cal Status","Diag F -10","Diag F -5","Diag F 0","Diag F +5","Diag F +10","Diag R -10","Diag R -5","Diag R 0","Diag R +5","Diag R +10","Front Distance Sweep"),width=20).grid(row=0,column=0,columnspan=2,sticky="ew")
        ttk.Button(self.cal_hub_panel,text="Select",command=lambda:self.quick_select_mode("CAL_"+self._CAL_UI_TARGET.get(self.cal_hub_choice.get(),self.cal_hub_choice.get()))).grid(row=0,column=2)
        ttk.Button(self.cal_hub_panel,text="Start / Save",command=lambda:self.reader.send_menu(b"G") if self.menu_ready else None).grid(row=1,column=0)
        ttk.Button(self.cal_hub_panel,text="Stop",command=lambda:self.reader.send_menu(b"P") if self.menu_ready else None).grid(row=1,column=1)
        ttk.Button(self.cal_hub_panel,text="Retake",command=lambda:self.reader.send_menu(b"R") if self.menu_ready else None).grid(row=1,column=2)
        self.cal_hub_open_btn=ttk.Button(self.cal_hub_panel,text="Bắt đầu đo OPEN (O)",state="disabled",command=self.request_calibration_open)
        self.cal_hub_open_btn.grid(row=2,column=0,columnspan=3,sticky="ew",pady=(3,2))
        self.cal_hub_import_btn=ttk.Button(self.cal_hub_panel,text="Import LC (9 CSV) → Flash",command=self.import_lc_from_folder)
        self.cal_hub_import_btn.grid(row=3,column=0,columnspan=3,sticky="ew",pady=(0,2))
        ttk.Label(self.cal_hub_panel,textvariable=self.cal_hub_progress,wraplength=350).grid(row=4,column=0,columnspan=3,sticky="w")
        ttk.Label(self.cal_hub_panel,textvariable=self.cal_hub_status,wraplength=350).grid(row=5,column=0,columnspan=3,sticky="w")
        self.dgc_canvas=tk.Canvas(self.cal_hub_panel,width=350,height=200,bg="#101923",highlightthickness=0)
        self.dgc_canvas.grid(row=6,column=0,columnspan=3,sticky="ew")
        self.dgc_canvas.grid_remove()
        self._sync_sensor_panels()

    def _data_header(self, stream=None):
        columns = TEST_CSV_COLUMNS.get(stream, CSV_COLUMNS)
        self.data_text.configure(state="normal")
        self.data_text.insert("end", ",".join(columns) + "\n")
        self.data_text.configure(state="disabled")

    @staticmethod
    def _make_log_text(parent, wrap):
        frame = ttk.Frame(parent)
        frame.pack(fill="both", expand=True)
        text = tk.Text(frame, wrap=wrap, state="disabled", bg="#101923",
                       fg="#d5e2ef", font=("Consolas", 10), relief="flat")
        scroll = ttk.Scrollbar(frame, orient="vertical", command=text.yview)
        text.configure(yscrollcommand=scroll.set)
        text.grid(row=0, column=0, sticky="nsew")
        scroll.grid(row=0, column=1, sticky="ns")
        if wrap == "none":
            horizontal = ttk.Scrollbar(frame, orient="horizontal", command=text.xview)
            text.configure(xscrollcommand=horizontal.set)
            horizontal.grid(row=1, column=0, sticky="ew")
        frame.columnconfigure(0, weight=1)
        frame.rowconfigure(0, weight=1)
        text.tag_configure("normal", foreground="#d5e2ef")
        text.tag_configure("error", foreground="#ff8686")
        text.tag_configure("map", foreground="#51d0be")
        return text

    def _maze_widgets(self):
        self.maze_armed = 0
        self.maze_running = False
        self.maze_recheck = tk.BooleanVar(value=False)
        self.wall_edit = tk.BooleanVar(value=False)
        self.wall_add = tk.BooleanVar(value=True)
        self.wall_draft = {}
        self.wall_base_crc = None
        self.wall_save_timer = None
        self.maze_write = MazeWriteSession()
        self.reader.tx_guard = self._reader_tx_blocked
        self.wall_note = tk.StringVar()
        self.maze_size = tk.StringVar(value="16")
        self.maze_goal = [tk.StringVar(value=v) for v in ("7","7","8","8")]
        self.maze_end = tk.StringVar(value="1")
        self.maze_speed = tk.StringVar(value="1130")
        self.maze_fast = tk.StringVar(value="1760")
        self.maze_note = tk.StringVar(value="Select Run Slow to explore or Run Faster to follow the verified map.")
        cfg = ttk.Frame(self.maze_tab)
        cfg.pack(fill="x")
        for label,var,w in (("Size",self.maze_size,3),("gx1",self.maze_goal[0],3),("gy1",self.maze_goal[1],3),
                             ("gx2",self.maze_goal[2],3),("gy2",self.maze_goal[3],3),
                             ("Base PPS",self.maze_speed,6),("Fast PPS",self.maze_fast,6)):
            ttk.Label(cfg,text=label).pack(side="left",padx=(4,1))
            ttk.Entry(cfg,textvariable=var,width=w).pack(side="left")
        ttk.Button(cfg,text="Center goal",command=self._maze_center).pack(side="left",padx=4)
        ttk.Button(cfg,text="Apply",command=self._maze_apply_config).pack(side="left")
        controls=ttk.Frame(self.maze_tab)
        controls.pack(fill="x",pady=4)
        ttk.Label(controls,text="End (0=Goal / 1=Return / 2=FullMap):").pack(side="left")
        ttk.Combobox(controls,textvariable=self.maze_end,values=("0","1","2"),state="readonly",width=3).pack(side="left")
        ttk.Button(controls,text="2. Run Slow",command=lambda:self._maze_select("RUN_SLOW")).pack(side="left",padx=3)
        ttk.Button(controls,text="3. Run Faster",command=lambda:self._maze_select("RUN_FASTER")).pack(side="left",padx=3)
        ttk.Button(controls,text="4. A* Run",command=lambda:self._maze_select("ASTAR_RUN")).pack(side="left",padx=3)
        ttk.Button(controls,text="5. Speedrun (Chéo)",command=lambda:self._maze_select("SPEEDRUN")).pack(side="left",padx=3)
        ttk.Button(controls,text="6. Reset Map",command=lambda:self._maze_select("RESET_MAP")).pack(side="left",padx=3)
        ttk.Button(controls,text="Start / Confirm",command=self._maze_start).pack(side="left",padx=3)
        ttk.Button(controls,text="Stop (P)",command=lambda:self.reader.send_menu(b"P")).pack(side="left",padx=3)
        ttk.Label(self.maze_tab,textvariable=self.maze_note).pack(anchor="w")
        walls = ttk.Frame(self.maze_tab)
        walls.pack(fill="x", pady=4)
        ttk.Checkbutton(walls, text="Sửa tường", variable=self.wall_edit,
                        command=self._maze_toggle_wall_edit).pack(side="left", padx=4)
        ttk.Radiobutton(walls, text="Thêm", variable=self.wall_add, value=True).pack(side="left")
        ttk.Radiobutton(walls, text="Xóa", variable=self.wall_add, value=False).pack(side="left")
        ttk.Button(walls, text="Bỏ bản nháp", command=self._maze_discard_walls).pack(side="left", padx=4)
        ttk.Button(walls, text="Lưu vào Flash", command=self._maze_save_walls).pack(side="left")
        ttk.Button(walls, text="Export Map...", command=self._maze_export_map).pack(side="left", padx=(8, 2))
        ttk.Button(walls, text="Import & Flash...", command=self._maze_import_map).pack(side="left", padx=2)
        ttk.Checkbutton(walls, text="Run Slow: Đo lại tường từng ô",
                        variable=self.maze_recheck).pack(side="left", padx=(16, 4))
        ttk.Label(self.maze_tab, textvariable=self.wall_note, wraplength=710).pack(anchor="w")
        row = ttk.Frame(self.maze_tab)
        row.pack(fill="x")
        ttk.Label(row, textvariable=self.map_status).pack(side="left")
        ttk.Button(row, text="Reset display", command=self.reset_map).pack(side="right")
        self.map_canvas = tk.Canvas(self.maze_tab, bg="#080e16", highlightthickness=0)
        self.map_canvas.pack(fill="both", expand=True, pady=(8, 0))
        self.map_canvas.bind("<Configure>", lambda event: self._mark_maze())
        self.map_canvas.bind("<Button-1>", lambda e:self._maze_click(e,bool(e.state&1)))
        self.map_canvas.bind("<Button-3>", lambda e:self._maze_click(e,True))

    def _maze_write_busy(self):
        return self.wall_save_timer is not None or self.maze_write.busy

    def _reader_tx_blocked(self, command: bytes) -> bool:
        if command == b"P":
            return False
        if self._maze_write_busy():
            return True
        if command in (b"G", b"g") and self.maze_write.verify_failed:
            return not (command == b"G" and self.maze_armed == 6)
        return False

    def _cancel_wall_save_timer(self):
        if self.wall_save_timer is not None:
            self.root.after_cancel(self.wall_save_timer)
            self.wall_save_timer = None

    def _arm_wall_save_timer(self):
        self._cancel_wall_save_timer()
        self.wall_save_timer = self.root.after(8000, self._maze_wall_save_timeout)

    def _maze_select(self, target):
        if self._maze_write_busy():
            self.maze_note.set("Đang ghi hoặc xác minh Flash bản đồ. Chờ hoàn tất trước khi đổi mode.")
            return
        if self.maze_running:
            self.maze_note.set("Stop the current maze run first.")
            return
        self.maze_armed=0
        self.quick_select_mode(target)

    def _maze_toggle_wall_edit(self):
        if self.wall_edit.get():
            self.wall_note.set("Chọn Thêm hoặc Xóa, rồi bấm gần cạnh ô để sửa bản nháp.")
        else:
            self.wall_note.set(f"{len(self.wall_draft)} cạnh chờ lưu." if self.wall_draft else "")
        self._mark_maze()

    def _maze_discard_walls(self):
        if self._maze_write_busy():
            return
        self.wall_draft.clear()
        self.wall_base_crc = None
        self._maze_toggle_wall_edit()

    def _maze_wall_click(self, x, y, rel_x, rel_y):
        if self._maze_write_busy():
            return
        if (not self.menu_ready or self.maze_running or self.maze_armed not in (2, 3, 4, 5, 6)
                or self.maze.map_crc is None or self.maze.pending_map):
            self.wall_note.set("Chọn một mode Maze trên STM32 đang dừng và chờ nhận đủ bản đồ.")
            return
        distance, x, y, d = min(((rel_y,x,y,0), (1-rel_x,x,y,1),
                                 (1-rel_y,x,y-1,0), (rel_x,x-1,y,1)))
        if distance > 0.28:
            self.wall_note.set("Bấm gần cạnh ô cần sửa.")
            return
        if x < 0 or y < 0 or (d == 0 and y == self.maze.n - 1) or (d == 1 and x == self.maze.n - 1):
            self.wall_note.set("Biên ngoài mê cung là tường cố định.")
            return
        self.wall_base_crc = self.maze.map_crc
        self.wall_draft[x, y, d] = self.wall_add.get()
        self.wall_note.set(f"{len(self.wall_draft)} cạnh chờ lưu. Vàng: thêm tường. Xanh nét đứt: mở cạnh.")
        self._mark_maze()

    def _maze_save_walls(self):
        if self._maze_write_busy():
            return
        if not self.wall_draft:
            self.wall_note.set("Chưa có cạnh nào trong bản nháp.")
            return
        if not self._maze_wall_save_ready():
            self.wall_note.set("Chọn mode Maze trên STM32 đang dừng và chờ đồng bộ bản đồ trước khi lưu.")
            return
        n, crc, draft = self.maze.n, self.wall_base_crc, dict(self.wall_draft)
        if not messagebox.askyesno("Xác nhận ghi Flash", f"Lưu {len(draft)} cạnh vào Flash STM32?\n"
                                   "Cạnh đã xóa sẽ được đánh dấu là lối đi mở (known).", parent=self.root):
            return
        if not self._maze_wall_save_ready() or crc != self.wall_base_crc or draft != self.wall_draft:
            self.wall_note.set("Bản đồ hoặc trạng thái robot đã thay đổi. Kiểm tra lại trước khi lưu.")
            return
        frame = self.maze_write.begin_write(self.maze, draft, complete_import=False)
        if self.reader._enqueue(frame):
            self.wall_note.set("Đã gửi bản nháp, đang chờ STM32 xác nhận ghi Flash…")
            self._arm_wall_save_timer()
        else:
            self.maze_write.on_disconnect(self.maze)
            self.wall_note.set("Chưa gửi được bản nháp qua SPP. Hãy thử lại.")

    def _maze_wall_save_ready(self):
        return (self.menu_ready and not self.maze_running and self.maze_armed in (2, 3, 4, 5, 6)
                and not self._maze_write_busy() and self.maze.pending_map is None
                and self.maze.map_crc is not None and self.maze.map_crc == self.wall_base_crc)

    def _maze_wall_save_timeout(self):
        self.wall_save_timer = None
        res = self.maze_write.on_timeout(self.maze)
        self.wall_draft.clear()
        self.wall_base_crc = None
        self.wall_note.set(res["message"])
        self._mark_maze()
        if res.get("query_map"):
            self.reader._enqueue(b"?")

    def _maze_export_map(self):
        n = self.maze.n
        unsynced = self.maze.map_crc is None or self.maze.pending_map is not None or self.maze.source == "WAITING"
        if unsynced:
            if not messagebox.askyesno(
                "Bản đồ chưa đồng bộ",
                "Bản đồ hiện tại chưa đồng bộ hoàn chỉnh từ STM32 (chỉ là hiển thị mặc định hoặc đang nhận dở).\n"
                "Bạn vẫn muốn Export file không?",
                parent=self.root,
            ):
                return
        known_cells = self.maze.config.get("known_cells") if self.maze.config.get("size") == n else None
        if not unsynced and known_cells is not None and known_cells < n * n:
            if not messagebox.askyesno(
                "Cảnh báo trạng thái Unknown (MAP1)",
                f"Bản đồ trên STM32 mới xác minh {known_cells}/{n * n} ô.\n"
                "Giao thức MAP1 không chứa bit 'known', nên các cạnh chưa khám phá sẽ trông giống cạnh mở trong file ASCII.\n"
                "Không dùng file này để backup map đang khám phá dở. Bạn vẫn muốn Export để xem/sửa?",
                parent=self.root,
            ):
                return
        path = filedialog.asksaveasfilename(
            parent=self.root,
            title="Export bản đồ ASCII",
            defaultextension=".map",
            initialfile=f"maze_{n}x{n}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.map",
            filetypes=[("Maze ASCII Map", "*.map *.txt"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            Path(path).write_text(export_ascii_maze(self.maze, self.wall_draft or None), encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("Lỗi Export bản đồ", str(exc), parent=self.root)
            self.wall_note.set(f"Lỗi export map: {exc}")
            return
        self.wall_note.set(f"Đã export bản đồ ra {Path(path).name}.")

    def _maze_import_map(self):
        if self._maze_write_busy():
            return
        if (not self.menu_ready or self.maze_running or self.maze_armed not in (2, 3, 4, 5, 6)
                or self.maze.map_crc is None or self.maze.pending_map or not self.maze.config):
            self.wall_note.set("Chọn một mode Maze trên STM32 đang dừng và chờ đồng bộ đầy đủ (MAP + VALUES) trước khi Import.")
            return
        if self.wall_draft:
            if not messagebox.askyesno(
                "Ghi đè bản nháp hiện tại",
                f"Đang có {len(self.wall_draft)} cạnh trong bản nháp chưa lưu.\n"
                "Import file mới sẽ thay thế bản nháp này. Tiếp tục?",
                parent=self.root,
            ):
                return
        path = filedialog.askopenfilename(
            parent=self.root,
            title="Import bản đồ hoàn chỉnh (ASCII) & Flash",
            filetypes=[("Maze ASCII Map", "*.map *.txt"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            parsed = parse_ascii_maze(Path(path).read_text(encoding="utf-8-sig"))
        except (OSError, ValueError) as exc:
            messagebox.showerror("Lỗi Import bản đồ", str(exc), parent=self.root)
            self.wall_note.set(f"Lỗi import map: {exc}")
            return

        target_n = parsed["n"]
        cur_cfg = self.maze.config
        cur_size = cur_cfg["size"]
        cur_goal = (cur_cfg["gx1"], cur_cfg["gy1"], cur_cfg["gx2"], cur_cfg["gy2"])
        cur_end = cur_cfg["end_mode"]
        target_goal = parsed["goal_rect"] if parsed["goal_source"] != "default" else cur_goal
        target_end = parsed["end_mode"] if parsed["end_mode"] is not None else cur_end

        mismatches = []
        if target_n != cur_size:
            mismatches.append(
                f"- Size: file {target_n}×{target_n} ≠ STM32 {cur_size}×{cur_size} "
                "(LƯU Ý: bấm Apply đổi Size trên STM32 sẽ xóa bản đồ hiện tại!)"
            )
        if target_goal != cur_goal:
            mismatches.append(f"- Goal: file {target_goal} ≠ STM32 {cur_goal}")
        if target_end != cur_end:
            mismatches.append(f"- End Mode: file {target_end} ≠ STM32 {cur_end}")
        if mismatches:
            msg = (
                "Cấu hình file chưa khớp STM32:\n"
                + "\n".join(mismatches)
                + "\nHãy chỉnh lại ở trên, bấm Apply và chờ nhận MAP PASS mới rồi Import lại."
            )
            messagebox.showwarning("Cấu hình chưa khớp STM32", msg, parent=self.root)
            self.wall_note.set("Cấu hình Size/Goal/End Mode chưa khớp STM32 — cần Apply thủ công trước khi Import.")
            return

        actual_reachable = check_ascii_maze_reachable(target_n, parsed["walls"], target_goal)
        edits = wall_edits_from_walls(target_n, parsed["walls"])
        changed = sum(
            1 for (x, y, d), w in edits.items() if bool(self.maze.walls[y][x] & (1 if d == 0 else 2)) != w
        )
        self.wall_base_crc = self.maze.map_crc
        self.wall_draft = dict(edits)
        self._mark_maze()

        details = [
            f"Import bản đồ HOÀN CHỈNH {target_n}×{target_n} từ {Path(path).name}:",
            f"- Toàn bộ {len(edits)} cạnh nội bộ ({changed} cạnh khác hiện tại) sẽ được đánh dấu KNOWN.",
            f"- Goal: {target_goal} | End mode: {target_end}",
        ]
        for warn in parsed["warnings"]:
            if "Không tìm thấy đường đi" in warn:
                continue
            details.append(f"- CẢNH BÁO: {warn}")
        if not actual_reachable:
            details.append(f"- CẢNH BÁO: Không tìm thấy đường đi từ (0,0) tới Goal thực tế {target_goal}.")
        details.append("Xác nhận bạn đã kiểm tra tất cả cạnh và muốn ghi Flash STM32?")

        if not messagebox.askyesno("Xác nhận Import & Flash", "\n".join(details), parent=self.root):
            self.wall_note.set(f"Đã nạp bản nháp từ {Path(path).name}. Bấm 'Lưu vào Flash' hoặc 'Bỏ bản nháp'.")
            return

        if (not self.menu_ready or self.maze_running or self.maze_armed not in (2, 3, 4, 5, 6)
                or self.maze.map_crc is None or self.maze.pending_map or self._maze_write_busy()):
            self.wall_note.set("Trạng thái STM32 hoặc bản đồ đã thay đổi. Hãy kiểm tra lại trước khi ghi.")
            return

        try:
            frame = self.maze_write.begin_write(self.maze, edits, complete_import=True)
        except ValueError as exc:
            self.wall_note.set(str(exc))
            return
        if self.reader._enqueue(frame):
            self.wall_note.set("Đã gửi bản đồ hoàn chỉnh (w...;), đang chờ STM32 xác nhận ghi Flash…")
            self._arm_wall_save_timer()
        else:
            self.maze_write.on_disconnect(self.maze)
            self.wall_note.set("Chưa gửi được bản đồ qua SPP. Hãy thử lại.")

    def _maze_center(self):
        try:
            n=int(self.maze_size.get())
            if not 2<=n<=16: raise ValueError()
            for var,v in zip(self.maze_goal,((n-1)//2,(n-1)//2,n//2,n//2)):
                var.set(str(v))
            self._mark_maze()
        except ValueError:
            self.maze_note.set("Size must be 2..16.")

    def _maze_click(self,event,extend=False):
        try:
            n=int(self.maze_size.get())
            if n!=self.maze.n:
                self.maze_note.set("Apply the new size first, then click the map.")
                return
            w,h=self.map_canvas.winfo_width(),self.map_canvas.winfo_height()
            side=min(w-40,h-40)
            if side<=20:return
            step=side/n
            x=int((event.x-(w-side)/2)//step)
            y=n-1-int((event.y-(h-side)/2)//step)
            if not 0<=x<n or not 0<=y<n:return
            if self.wall_edit.get():
                rel_x=(event.x-(w-side)/2)/step-x
                rel_y=(event.y-(h-side)/2)/step-(n-y-1)
                self._maze_wall_click(x,y,rel_x,rel_y)
                return
            if extend:
                a,b=int(self.maze_goal[0].get()),int(self.maze_goal[1].get())
                goal=(min(a,x),min(b,y),max(a,x),max(b,y))
            else:goal=(x,y,x,y)
            for var,v in zip(self.maze_goal,goal):var.set(str(v))
            self.maze_note.set("Goal draft — click Apply before Start.")
            self._mark_maze()
        except ValueError:pass

    def _maze_apply_config(self):
        if self._maze_write_busy():
            self.maze_note.set("Đang ghi hoặc xác minh Flash bản đồ. Chờ hoàn tất trước khi Apply.")
            return
        if self.wall_draft:
            self.maze_note.set("Lưu hoặc bỏ bản nháp tường trước khi áp dụng cấu hình.")
            return
        if self.maze_running or not self.menu_ready or self.maze_armed not in (2,3,4,5,6):
            self.maze_note.set("Select a Maze mode and stop before Apply.")
            return
        try:
            v=[int(self.maze_size.get()),*[int(x.get()) for x in self.maze_goal],
               int(self.maze_end.get()),int(self.maze_speed.get()),int(self.maze_fast.get())]
            n,a,b,c,d,e,exp,fast=v
            if not (2<=n<=16 and 0<=a<=c<n and 0<=b<=d<n and (c or d) and e in (0,1,2)
                    and 600<=exp<=4500 and 800<=fast<=4500):raise ValueError()
        except ValueError:
            self.maze_note.set("Invalid configuration: size 2..16, valid goal, base 600..4500 and fast 800..4500 PPS (enc-269).")
            return
        if self.reader._enqueue(("z"+"".join(f"{x:05d}" for x in v)+";").encode("ascii")):
            self.maze_note.set("Waiting for firmware configuration acknowledgement.")

    def _maze_start(self):
        blocked, block_reason = self.maze_write.blocks_start(self.maze_armed)
        if blocked or self.wall_save_timer is not None:
            self.maze_note.set(block_reason or "Đang ghi hoặc xác minh Flash bản đồ. Chưa thể Start.")
            return
        if self.wall_draft:
            self.maze_note.set("Lưu hoặc bỏ bản nháp tường trước khi chạy.")
            return
        if not self.menu_ready or self.maze_running or self.maze_armed not in (2,3,4,5,6):
            self.maze_note.set("Select an available Maze mode first.")
            return
        recheck = self.maze_armed == 2 and self.maze_recheck.get()
        if self.maze_armed==6:
            if not messagebox.askyesno("Reset Map","Erase the discovered map and save an empty map to Flash?"):
                return
        else:
            try:
                draft=[int(self.maze_size.get()),*[int(x.get()) for x in self.maze_goal],
                       int(self.maze_end.get()),int(self.maze_speed.get()),int(self.maze_fast.get())]
                ack=[self.maze.config[k] for k in ("size","gx1","gy1","gx2","gy2","end_mode","exp_pps","fast_pps")]
                if draft!=ack:
                    self.maze_note.set("Apply the configuration and wait for acknowledgement before Start.")
                    return
            except (ValueError,KeyError):
                self.maze_note.set("No valid firmware configuration received.")
                return
            mode_name = {2:"Run Slow",3:"Run Faster",4:"A* Run",5:"Speedrun (Đi chéo)"}.get(self.maze_armed,"Run Slow")
            if recheck:
                mode_name += " – Đo lại tường từng ô"
            if not messagebox.askyesno(mode_name,"Robot at (0,0), facing north, centered and stationary? Motor will move after 3 seconds."):
                return
        if self.reader.send_menu(b"g" if recheck else b"G"):
            self.maze_running=True
            self.maze_note.set("Waiting for firmware acknowledgement.")

    def _telemetry_widgets(self):
        self.motion_panel.pack(fill="x", pady=(0,4))
        controls = ttk.Frame(self.telemetry_tab)
        controls.pack(fill="x")
        ttk.Label(controls, text="Series A:").pack(side="left")
        self.a_box = ttk.Combobox(controls, textvariable=self.plot_a, width=22,
                                  state="readonly")
        self.a_box.pack(side="left", padx=(5, 15))
        ttk.Label(controls, text="Series B:").pack(side="left")
        self.b_box = ttk.Combobox(controls, textvariable=self.plot_b, width=22,
                                  state="readonly")
        self.b_box.pack(side="left", padx=5)
        ttk.Label(controls, text="Last 400 samples · shared Y axis",
                  style="Muted.TLabel").pack(side="right")
        self.plot_canvas = tk.Canvas(self.telemetry_tab, bg="#101923",
                                      highlightthickness=0, height=280)
        self.plot_canvas.pack(fill="both", expand=True, pady=(8, 8))
        self.plot_canvas.bind("<Configure>", lambda event: self._mark_plot())
        fields = ttk.Frame(self.telemetry_tab)
        fields.pack(fill="both", expand=True)
        ttk.Label(fields, text="Latest decoded numeric fields: dl/dr, sync, remain (counts or centidegrees), phase 1=ACC 2=CRUISE 3=DEC 4=SETTLE 5=END").pack(anchor="w")
        self.metric_table = ttk.Treeview(fields, columns=("name", "value"),
                                         show="headings", height=9)
        self.metric_table.heading("name", text="Field (units unchanged)")
        self.metric_table.heading("value", text="Latest value")
        self.metric_table.column("name", width=230)
        self.metric_table.column("value", width=150)
        self.metric_table.pack(fill="both", expand=True)

    def _analysis_widgets(self):
        from motion_analysis_view import MotionAnalysisView
        self.analysis_view=MotionAnalysisView(self.analysis_tab,self.wheel_data)

    def refresh_ports(self):
        ports = available_ports()
        choices = [p.device for p in ports]
        self.ports_box.configure(values=choices)
        current = self.port_value.get().upper().strip()
        if not current:
            match = suggested_port(ports)
            if match:
                self.port_value.set(match)
        # Keep manually entered ports; never silently choose among multiple
        # outgoing Bluetooth devices or assume a hard-coded COM number.

    def apply_pid(self):
        if not self.menu_ready or self.active_test_name != "PID" or not self.pid_ready or self.pid_pending:
            return
        limits = (10000, 20000, 1000) * 2
        try:
            values = []
            for var, limit in zip(self.pid_values, limits):
                raw = Decimal(var.get().strip()) * 10000
                if not raw.is_finite() or raw != raw.to_integral_value() or not 0 <= raw <= limit:
                    raise ValueError
                values.append(int(raw))
        except (InvalidOperation, ValueError, OverflowError):
            self.pid_note.set("P: 0..1; I: 0..2; D: 0..0.1; tối đa 4 chữ số thập phân.")
            return
        if self.reader.send_pid(values):
            self.pid_pending = True
            self.pid_note.set("Đã gửi; chờ STM32 xác nhận RAM...")
            self._update_test_controls()
            self.root.after(2000, self._pid_ack_timeout)
        else:
            self.pid_note.set("Không gửi được PID; kiểm tra SPP.")

    def apply_motion(self):
        if not self.menu_ready or self.active_test_name not in ("PID","MPU PID") or not self.motion_ready or self.motion_pending:
            return
        try:
            v=[Decimal(x.get().strip())*(100 if i in (4,6,7,8,9) else 1) for i,x in enumerate(self.motion_values)]
            if any(not x.is_finite() or x!=x.to_integral_value() for x in v): raise ValueError
            vals=list(map(int,v))
            lo=(80,20,100,20,0,0,100,0,0,0); hi=(6000,6000,50000,600,3000,1200,8000,3000,10000,1000)
            if any(not a<=x<=b for x,a,b in zip(vals,lo,hi)) or vals[1]>vals[0]: raise ValueError
        except (ValueError,InvalidOperation,OverflowError):
            self.motion_note.set("Invalid tuning values; cruise 80–6000 PPS, min <= cruise.")
            return
        if self.reader.send_motion(vals):
            self.motion_pending=True
            self.motion_note.set("Waiting for STM32 ACK...")
            self._update_test_controls()
            self.root.after(2000,self._motion_timeout)

    def _motion_timeout(self):
        if self.motion_pending:
            self.motion_pending=False
            self.motion_note.set("No ACK. Select PID again to read RAM.")
            self._update_test_controls()

    def _pid_ack_timeout(self):
        if self.pid_pending:
            self.pid_pending = False
            self.pid_note.set("Chưa nhận ACK; chọn lại PID để đọc RAM hoặc gửi lại.")
            self._update_test_controls()

    def apply_cells(self):
        if self.active_test_name not in ("Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or self.test_stream_running or self.onebox_start_pending or self.multi_pending: return
        try:
            n=int(self.multi_cells.get());speed=int(self.multi_speed.get())
            if not 1<=n<=15 or not 42<=speed<=100: raise ValueError
        except ValueError:
            self.multi_info.set("Enter an integer 1–15");return
        if self.reader.send_cells(n,speed):
            self.multi_pending=True;self.multi_ack=None
            self.multi_info.set("Waiting for STM32 ACK")
            self._update_test_controls()
            self.root.after(1600,self._multi_ack_timeout)
    def _multi_ack_timeout(self):
        if self.multi_pending:
            self.multi_pending=False;self.multi_info.set("No ACK — Apply again");self._update_test_controls()

    def dw_values(self):
        try:
            v=[float(x.get()) for x in self.dw_vars]
            if not all(0<=x<=lim for x,lim in zip(v,(3000,1000,100,3500,8000,15,10,20))) or v[4]<357 or v[5]<1 or v[6]<1 or any(x!=int(x) for x in v[3:7]):return None
            return tuple(round(x*100) for x in v[:3])+tuple(int(x) for x in v[3:7])+(round(v[7]*100), 1 if self.dw_front_align.get() else 0, 1 if self.dw_gyro_fb.get() else 0)
        except (ValueError,OverflowError):return None
    def _dw_request(self, profile, values=None):
        if self.dw_pending or self.test_stream_running or self.onebox_start_pending or not self.menu_ready or self.active_test_name not in ("Double Wall Forward","Double Wall Calibration"):return
        if not 0<=profile<3:return
        fields=(profile,) if values is None else tuple(values)+(profile,)
        if self.reader._enqueue(("w"+"".join(f"{x:06d}" for x in fields)+";").encode("ascii")):
            self.dw_pending=True;self.dw_ack=None;self.dw_flash_ready=False
            self.dw_expected=(profile,values);self.dw_request_id+=1
            self.dw_note.set("Reading profile from STM32 Flash..." if values is None else "Writing and verifying STM32 Flash...")
            self._update_test_controls()
            request=self.dw_request_id
            self.root.after(3500,lambda:self.dw_timeout(request))

    def select_dw_profile(self, profile):
        self._dw_request(profile)

    def apply_dw(self):
        v=self.dw_values()
        if v is None or not self.dw_flash_ready:return
        self._dw_request(self.dw_profile,v)

    def dw_timeout(self,request):
        if self.dw_pending and request==self.dw_request_id:
            self.dw_pending=False;self.dw_ack=None;self.dw_flash_ready=False;self.dw_expected=None
            self.dw_note.set("Flash ACK timeout; select profile to read actual value")
            self._update_test_controls()
    def fa_values(self):
        try:
            v=[float(x.get()) for x in self.fa_vars]
            if not all(0<=x<=lim for x,lim in zip(v,(9500,4000,500,9500,500,30,6000,850))):return None
            if v[6]<200 or v[7]<150 or any(x!=int(x) for x in v[6:8]):return None
            return tuple(round(x*100) for x in v[:6])+(int(v[6]),int(v[7]),1 if self.fa_hold.get() else 0)
        except (ValueError,OverflowError):return None
    def apply_fa(self):
        v=self.fa_values()
        if v is None or self.fa_pending or self.test_stream_running or self.onebox_start_pending or not self.menu_ready or self.active_test_name not in ("Front Align Calibrate","Front Align Saved"):return
        if self.reader._enqueue(("f"+"".join(f"{x:06d}" for x in v)+";").encode("ascii")):
            self.fa_pending=True;self.fa_ack=None;self.fa_note.set("Waiting for ACK");self._update_test_controls()
            self.root.after(1600,self.fa_timeout)
    def fa_timeout(self):
        if self.fa_pending:self.fa_pending=False;self.fa_ack=None;self.fa_note.set("ACK timeout; Apply again");self._update_test_controls()
    def _toggle_turn_drawer(self):
        self.turn_drawer_open = not self.turn_drawer_open
        if self.turn_drawer_open:
            self.turn_drawer.pack(fill="x", pady=(2, 0))
            self.turn_drawer_btn.configure(text="Motion Turn ▴")
        else:
            self.turn_drawer.pack_forget()
            self.turn_drawer_btn.configure(text="Motion Turn ▾")
    def _sync_ta_dir_labels(self):
        self.ta_dir_btn.configure(text="Chiều: Trái (+1)" if self.ta_dir_left.get() else "Chiều: Phải (-1)")
    def _toggle_ta_dir(self):
        self.ta_dir_left.set(not self.ta_dir_left.get())
        self._on_ta_dir_changed()
    def _on_ta_dir_changed(self):
        self._sync_ta_dir_labels()
        if hasattr(self, "status_text") and not self.ta_updating:
            self._update_test_controls()
    def quick_select_turn_arc(self, kind_idx: int, name: str):
        self.ta_kind_idx = kind_idx
        self._ta_pending_dir_sync = 1 if self.ta_dir_left.get() else 0
        self.quick_select_mode("TURN_" + name)
    def ta_values(self):
        try:
            v=[float(x.get()) for x in self.ta_vars]
            speed_limit = 1000
            lo=(80,60,200,0,0,1,0,0.5,200); hi=(speed_limit,1200,15000,120,120,20,5,20,1000)
            if any(not a<=x<=b for x,a,b in zip(v,lo,hi)) or v[8]!=int(v[8]):return None
            arc = (
                self.ta_kind_idx,
                1 if self.ta_dir_left.get() else 0,
                round(v[0]*10), round(v[1]*10), round(v[2]),
                round(v[3]*10), round(v[4]*10),
                round(v[5]*100), round(v[6]*100), round(v[7]*100),
                int(v[8]),
            )
            if not self.ta_trigger_supported:
                return arc
            feature = self.ta_feature.current()
            side = self.ta_side.current()
            landmark, lead = (float(var.get()) for var in self.ta_course_vars)
            if feature < 0 or side < 0 or not 0 <= landmark <= 420 or not 0 <= lead <= 420 or landmark + lead > 420:
                return None
            return arc + (feature, side, round(landmark * 10), round(lead * 10))
        except (ValueError,OverflowError):return None

    def ta_ready(self):
        values = self.ta_values()
        return (values is not None and values == self.ta_ack and not self.ta_pending
                and (not self.ta_trigger_supported or self.ta_course_ok))

    def apply_ta(self):
        v=self.ta_values()
        if v is None:
            self.ta_note.set("Thông số ngoài giới hạn (Speed 80..1000, Mốc+Đi tiếp <= 420mm)")
            return
        if self.ta_pending or self.test_stream_running or self.onebox_start_pending or not self.menu_ready or not (self.active_test_name or "").startswith("Motion Turn ") or self.active_test_name=="Motion Turn DIAG":return
        if self.reader._enqueue(("a"+"".join(f"{x:06d}" for x in v)+";").encode("ascii")):
            self.ta_pending=True;self.ta_ack=None;self.ta_note.set("Waiting for ACK");self._update_test_controls()
            self.root.after(1600,self.ta_timeout)
    def ta_timeout(self):
        if self.ta_pending:self.ta_pending=False;self.ta_ack=None;self.ta_note.set("ACK timeout; Apply again");self._update_test_controls()
    def diag_values(self):
        try:
            v=[float(x.get()) for x in self.diag_vars]
            lo=(1,357,0,0,0,50,0); hi=(20,8000,200,30,3500,3800,20)
            if any(not a<=x<=b for x,a,b in zip(v,lo,hi)):return None
            if any(v[i]!=int(v[i]) for i in (0,1,4,5)):return None
            base=(int(v[0]),int(v[1]),round(v[2]*100),round(v[3]*100),
                  int(v[4]),1 if self.diag_post_en.get() else 0,int(v[5]),round(v[6]*100))
            if self.diag_schema>=5:
                m,offset,chain=(float(x.get()) for x in self.diag_extra)
                if not (m in (0,1,2,3) and chain in (0,1,2) and -10<=offset<=10 and 1000<=v[1]<=self.diag_speed_max):return None
                if chain and (offset!=0 or v[1]<3300):return None
                return base+(int(m),round(offset*100)+1000,int(chain))
            return base
        except (ValueError,OverflowError):return None
    def apply_diag(self):
        v=self.diag_values()
        if v is None or self.diag_pending or self.test_stream_running or self.onebox_start_pending or not self.menu_ready or self.active_test_name!="Motion Turn DIAG":return
        if self.reader._enqueue(("d"+"".join(f"{x:06d}" for x in v)+";").encode("ascii")):
            self.diag_pending=True;self.diag_ack=None;self.diag_note.set("Waiting for ACK");self._update_test_controls()
            self.root.after(1600,self.diag_timeout)
    def diag_timeout(self):
        if self.diag_pending:self.diag_pending=False;self.diag_ack=None;self.diag_note.set("ACK timeout; Apply again");self._update_test_controls()
    def _update_test_controls(self):
        self._sync_cal_panel()
        self._sync_wheel_panel()
        self._sync_angle_panel()
        self._sync_sensor_panels()
        pid_visible = self.menu_ready and self.active_test_name == "PID"
        if pid_visible:
            if not self.pid_panel.winfo_manager():
                self.pid_panel.pack(fill="x", before=self.pid_status_bar, pady=(0, 6))
        else:
            self.pid_panel.pack_forget()
            self.pid_ready = self.pid_pending = False
        motion_visible=self.menu_ready and self.active_test_name in ("PID","MPU PID")
        if not motion_visible: self.motion_ready=self.motion_pending=False
        motion_editable=motion_visible and self.motion_ready and not self.motion_pending
        self.motion_apply.configure(state="normal" if motion_editable else "disabled")
        for entry in self.motion_entries: entry.configure(state="normal" if motion_editable else "disabled")
        pid_editable = pid_visible and self.pid_ready and not self.pid_pending
        self.pid_apply_btn.configure(state="normal" if pid_editable else "disabled")
        for entry in self.pid_entries:
            entry.configure(state="normal" if pid_editable else "disabled")
        can_control = self.menu_ready and self.active_test_name not in (None, "PID", "MPU PID", "Calibration")
        if (self.active_test_name in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or (self.active_test_name or "").startswith("Pivot ")):
            # This is an encoder + motor test, not an MPU test.
            can_control = can_control and self.onebox_capable
        multi_visible=self.menu_ready and self.active_test_name in ("Multi Box Forward + MPU","Multi Box Forward - Encoder Only")
        if multi_visible:
            if not self.multi_panel.winfo_manager(): self.multi_panel.pack(fill="x",before=self.pid_status_bar,pady=4)
            idle=not self.test_stream_running and not self.onebox_start_pending and not self.multi_pending
            self.multi_entry.configure(state="normal" if idle else "disabled")
            self.multi_speed_entry.configure(state="normal" if idle else "disabled")
            self.multi_mode_note.set("ENC only | MPU OFF | IR OFF" if self.active_test_name.endswith("Only") else "ENC + MPU | IR OFF | final Heading Hold")
            self.multi_apply.configure(state="normal" if idle else "disabled")
            try: confirmed=int(self.multi_cells.get())==self.multi_ack and int(self.multi_speed.get())==self.multi_speed_ack
            except ValueError: confirmed=False
        else:
            self.multi_panel.pack_forget();self.multi_ack=None;self.multi_pending=False
            confirmed=True
        mtest_visible = self.menu_ready and self.active_test_name in (
            "Encoder Test", "1 Box Forward", "1 Box Forward + MPU",
            "Multi Box Forward + MPU", "Multi Box Forward - Encoder Only",
        )
        if mtest_visible:
            if not self.mtest_panel.winfo_manager():
                self.mtest_panel.pack(fill="x", before=self.pid_status_bar, pady=4)
            self.mtest_run_btn.configure(state="normal" if (not self.mtest_running and not self.onebox_start_pending) else "disabled")
        else:
            self.mtest_panel.pack_forget()
            self.mtest_running = False
        dw_visible=self.menu_ready and self.active_test_name in ("Double Wall Forward","Double Wall Calibration")
        if dw_visible:
            if not self.dw_panel.winfo_manager():self.dw_panel.pack(fill="x",before=self.pid_status_bar,pady=4)
            selectable=not self.dw_pending and not self.test_stream_running and not self.onebox_start_pending
            editable=selectable and self.dw_flash_ready
            for i,b in enumerate(self.dw_profile_buttons):
                b.configure(state="normal" if selectable else "disabled",text=("● " if self.dw_flash_ready and i==self.dw_profile else "")+self.dw_profile_names[i])
            for e in self.dw_entries:e.configure(state="normal" if editable else "disabled")
            self.dw_fa_chk.configure(state="normal" if editable else "disabled")
            self.dw_gyro_chk.configure(state="normal" if editable else "disabled")
            self.dw_apply.configure(state="normal" if editable else "disabled")
            confirmed=self.dw_ack is not None and self.dw_values()==self.dw_ack and not self.dw_pending
        else:
            self.dw_panel.pack_forget();self.dw_ack=None;self.dw_pending=False;self.dw_flash_ready=False;self.dw_expected=None
        fa_visible=self.menu_ready and self.active_test_name in ("Front Align Calibrate","Front Align Saved")
        if fa_visible:
            if not self.fa_panel.winfo_manager():self.fa_panel.pack(fill="x",before=self.pid_status_bar,pady=4)
            editable=not self.fa_pending and not self.test_stream_running and not self.onebox_start_pending
            for e in self.fa_entries:e.configure(state="normal" if editable else "disabled")
            self.fa_hold_chk.configure(state="normal" if editable else "disabled")
            self.fa_apply.configure(state="normal" if editable else "disabled")
            confirmed=(self.fa_ack is not None and self.fa_values()==self.fa_ack and not self.fa_pending and
                       (self.active_test_name!="Front Align Saved" or self.fa_saved))
        else:
            self.fa_panel.pack_forget();self.fa_ack=None;self.fa_pending=False;self.fa_saved=False
        ta_visible=self.menu_ready and (self.active_test_name or "").startswith("Motion Turn ") and self.active_test_name != "Motion Turn DIAG"
        if ta_visible:
            if not self.ta_panel.winfo_manager():self.ta_panel.pack(fill="x",before=self.pid_status_bar,pady=4)
            editable=not self.ta_pending and not self.test_stream_running and not self.onebox_start_pending
            for e in self.ta_entries:e.configure(state="normal" if editable else "disabled")
            self.ta_dir_chk.configure(state="normal" if editable else "disabled")
            if self.ta_trigger_supported:
                self.ta_course.grid()
                for combo in (self.ta_feature, self.ta_side):
                    combo.configure(state="readonly" if editable else "disabled")
            else:
                self.ta_course.grid_remove()
            self.ta_apply.configure(state="normal" if editable else "disabled")
            confirmed=self.ta_ready()
        else:
            self.ta_panel.pack_forget();self.ta_ack=None;self.ta_pending=False
        diag_visible=self.menu_ready and self.active_test_name == "Motion Turn DIAG"
        if diag_visible:
            if not self.diag_panel.winfo_manager():self.diag_panel.pack(fill="x",before=self.pid_status_bar,pady=4)
            editable=not self.diag_pending and not self.test_stream_running and not self.onebox_start_pending
            for e in self.diag_entries:e.configure(state="normal" if editable else "disabled")
            self.diag_post_chk.configure(state="normal" if editable else "disabled")
            self.diag_apply.configure(state="normal" if editable else "disabled")
            confirmed=self.diag_ack is not None and self.diag_values()==self.diag_ack and not self.diag_pending
        else:
            self.diag_panel.pack_forget();self.diag_ack=None;self.diag_pending=False
        self.start_test_btn.configure(
            state="normal" if can_control and confirmed and not self.multi_pending and (not self.test_stream_running or (self.active_test_name=="1 Box Forward + MPU" and self.wheel_data.rows and self.wheel_data.rows[-1].get("phase")==6 and abs(self.wheel_data.rows[-1].get("angle",999))<=1))
                  and not self.onebox_start_pending else "disabled")
        self.stop_test_btn.configure(
            state="normal" if can_control and (self.test_stream_running or
                  self.onebox_start_pending) else "disabled")
        self.reset_enc_btn.configure(
            state="normal" if can_control and self.active_test_name == "Encoder Test" else "disabled")
        self.reset_yaw_btn.configure(
            state="normal" if can_control and self.active_test_name == "MPU Test"
                  and self.mpu_boot_ok else "disabled")
        self.calib_mpu_btn.configure(
            state="normal" if (self.menu_ready and self.mpu_boot_ok
                               and not self.test_stream_running
                               and not self.onebox_start_pending
                               and self.active_test_name != "Calibration") else "disabled")
        self.restart_ir_btn.configure(
            state="normal" if can_control and self.active_test_name == "IR Test" else "disabled")
        q_state = "normal" if (
            self.menu_ready and not self.onebox_start_pending and
            (not self.test_stream_running or self._is_passive_stream())
        ) else "disabled"
        for b in self.quick_buttons:
            b.configure(state=q_state)

    _CAL_UI_TARGET = {"Center (DW+FA)": "Front Center"}
    _CAL_UI_LABEL = {"Side Center": "Center (DW+FA)", "Front Center": "Center (DW+FA)"}
    _MENU_OPTIONS = {
        "Calibration": ("IR WALL/OPEN","MPU Bias","Side Center","Front Center","Post Sweep","Wall Lost Sweep","Wall Enter Sweep","Save LC","Cal Status","Diag F -10","Diag F -5","Diag F 0","Diag F +5","Diag F +10","Diag R -10","Diag R -5","Diag R 0","Diag R +5","Diag R +10","Front Distance Sweep","Back"),
        "Main": ("Calibration", "Run Slow", "Run Faster", "A* Run", "Speedrun", "Reset Map", "System Test"),
        "System Test": ("IR Test", "Encoder Test", "MPU Test", "All Sensors Test", "Motion Turn", "Back"),
        "IR Test": ("IR Log", "Double Wall", "Front Align", "Back"),
        "Double Wall": ("Calibrate + Run", "Back"),
        "Front Align": ("Calibrate + Run", "Run Saved", "Back"),
        "Motion Turn": ("SS90E", "SS90F", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90", "DIAG", "Back"),
        "Encoder Test": ("Log Receive", "1 Box Forward", "Multi Box Forward", "Pivot 90 Left", "Pivot 90 Right", "Pivot 180 Left", "Pivot 180 Right", "PID", "Back"),
        "1 Box Forward": ("Encoder Only", "Encoder + MPU", "Back"),
        "Multi Box Forward": ("Encoder Only", "Encoder + MPU", "Back"),
        "MPU Test": ("MPU Log", "Pivot 90 Left", "Pivot 90 Right", "Pivot 180 Left", "Pivot 180 Right", "MPU PID Tuning", "MPU Heading Hold", "Back"),
    }
    _QUICK_PATHS = {
        "RUN_SLOW": [("Main","Run Slow")],
        "RUN_FASTER": [("Main","Run Faster")],
        "ASTAR_RUN": [("Main","A* Run")],
        "SPEEDRUN": [("Main","Speedrun")],
        "RESET_MAP": [("Main","Reset Map")],
        "CAL": [("Main", "Calibration")],
        **{"CAL_"+n:[("Main","Calibration"),("Calibration",n)] for n in ("IR WALL/OPEN","MPU Bias","Side Center","Front Center","Post Sweep","Wall Lost Sweep","Wall Enter Sweep","Save LC","Cal Status","Diag F -10","Diag F -5","Diag F 0","Diag F +5","Diag F +10","Diag R -10","Diag R -5","Diag R 0","Diag R +5","Diag R +10","Front Distance Sweep")},
        "IR_LOG": [("Main", "System Test"), ("System Test", "IR Test"), ("IR Test", "IR Log")],
        "DW": [("Main", "System Test"), ("System Test", "IR Test"), ("IR Test", "Double Wall")],
        "FA": [("Main", "System Test"), ("System Test", "IR Test"), ("IR Test", "Front Align")],
        "ENC_LOG": [("Main", "System Test"), ("System Test", "Encoder Test"), ("Encoder Test", "Log Receive")],
        "1BOX_ENC": [("Main", "System Test"), ("System Test", "Encoder Test"), ("Encoder Test", "1 Box Forward"), ("1 Box Forward", "Encoder Only")],
        "1BOX_MPU": [("Main", "System Test"), ("System Test", "Encoder Test"), ("Encoder Test", "1 Box Forward"), ("1 Box Forward", "Encoder + MPU")],
        "MULTI_ENC": [("Main", "System Test"), ("System Test", "Encoder Test"), ("Encoder Test", "Multi Box Forward"), ("Multi Box Forward", "Encoder Only")],
        "MULTI_MPU": [("Main", "System Test"), ("System Test", "Encoder Test"), ("Encoder Test", "Multi Box Forward"), ("Multi Box Forward", "Encoder + MPU")],
        "MPU_LOG": [("Main", "System Test"), ("System Test", "MPU Test"), ("MPU Test", "MPU Log")],
        "PIVOT_90L": [("Main", "System Test"), ("System Test", "MPU Test"), ("MPU Test", "Pivot 90 Left")],
        "PIVOT_90R": [("Main", "System Test"), ("System Test", "MPU Test"), ("MPU Test", "Pivot 90 Right")],
        "PIVOT_180L": [("Main", "System Test"), ("System Test", "MPU Test"), ("MPU Test", "Pivot 180 Left")],
        "ALL_SENSORS": [("Main", "System Test"), ("System Test", "All Sensors Test")],
        **{f"TURN_{n}": [("Main", "System Test"), ("System Test", "Motion Turn"), ("Motion Turn", n)]
           for n in ("SS90E", "SS90F", "SS180", "SD45", "DS45", "SD135", "DS135", "DD90", "DIAG")},
    }

    def _is_passive_stream(self) -> bool:
        return bool(self.test_stream_running and self.active_test_name in (
            "IR Test", "Encoder Test", "MPU Test", "All Sensors Test"
        ))

    def _cancel_quick_nav(self, clear_target: bool = True):
        if self._quick_nav_timer is not None:
            try:
                self.root.after_cancel(self._quick_nav_timer)
            except tk.TclError:
                pass
            self._quick_nav_timer = None
        self._quick_nav_expect_snap = False
        if clear_target:
            self.quick_target = None
            self._quick_nav_wait_until = 0.0

    def _send_quick_nav_probe(self):
        self._quick_nav_timer = None
        if not self.quick_target or not self.menu_ready:
            self._cancel_quick_nav()
            return
        self._quick_nav_expect_snap = True
        self._quick_nav_wait_until = time.monotonic() + 1.2
        self.reader._enqueue(b"?")

    def _schedule_quick_nav_probe(self, delay_ms: int):
        self._cancel_quick_nav(clear_target=False)
        self._quick_nav_wait_until = time.monotonic() + max(1.2, delay_ms / 1000.0 + 0.8)
        self._quick_nav_timer = self.root.after(delay_ms, self._send_quick_nav_probe)

    def quick_select_mode(self, target_id: str):
        if self._maze_write_busy():
            self.status.set("Đang ghi hoặc xác minh Flash bản đồ — không thể chuyển mode.")
            return
        if not self.menu_ready:
            self.status.set("Chưa sẵn sàng menu SPP (kiểm tra kết nối COM).")
            return
        if self.onebox_start_pending or (self.test_stream_running and not self._is_passive_stream()):
            self.status.set("Đang chạy bài test chuyển động — nhấn Stop Test trước khi đổi mode.")
            return
        now = time.monotonic()
        if self.quick_target == target_id and now < self._quick_nav_wait_until:
            return
        self._cancel_quick_nav()
        self.quick_target = target_id
        if self._is_passive_stream():
            self.reader._enqueue(b"P")
            self.test_stream_running = False
            self.status.set(f"Đang dừng stream và chuyển nhanh tới {target_id} ...")
            self._update_test_controls()
            self._schedule_quick_nav_probe(80)
            return
        self.status.set(f"Đang chuyển nhanh tới {target_id} ...")
        self._send_quick_nav_probe()

    def _step_quick_nav(self, page: str, focus: str, selected: str):
        self._cancel_quick_nav(clear_target=False)
        target = self.quick_target
        if not target or target not in self._QUICK_PATHS:
            self.quick_target = None
            return
        path = self._QUICK_PATHS[target]
        final_page, final_opt = path[-1]
        if target=="CAL" and page=="Calibration":
            self.quick_target=None
            return
        if (target == "DW" and page == "Double Wall" and selected == "Calibrate + Run") or (
            target == "FA" and page == "Front Align" and selected == "Calibrate + Run"
        ) or (
            page == final_page and selected == final_opt and (final_page != "Main" or focus == final_opt or target == "CAL")
        ):
            self.quick_target = None
            return
        if page == "Main" and selected == "Calibration" and target != "CAL":
            self.reader._enqueue(b"K")
            self._schedule_quick_nav_probe(140)
            return
        desired = next((opt for p, opt in path if p == page), None)
        if desired is None:
            desired = "Back"
        opts = self._MENU_OPTIONS.get(page)
        if not opts or desired not in opts:
            self.quick_target = None
            return
        idx_target = opts.index(desired)
        idx_cur = opts.index(focus) if focus in opts else -1
        steps = (idx_target + 1) if idx_cur < 0 else (idx_target - idx_cur) % len(opts)
        cmd = (b"N" * steps) + b"K"
        self.reader._enqueue(cmd)
        self._schedule_quick_nav_probe(300 if (page == "Calibration" or steps >= 5) else 150)

    def _set_menu_ready(self, ready: bool):
        self.menu_ready = ready
        state = "normal" if ready else "disabled"
        # A missing MASS,VALUES snapshot must not lock out an explicit selection.
        self.mass_button.configure(state=state)
        if not ready:
            self._cancel_mass_timer()
            self.mass_button.configure(text="Robot: — g")
        self.next_btn.configure(state=state)
        self.select_btn.configure(state=state)
        if not ready:
            self._cancel_quick_nav()
            self._cancel_wall_save_timer()
            disc = self.maze_write.on_disconnect(self.maze)
            if disc is not None:
                self.wall_note.set(disc["message"])
            elif self.wall_draft:
                self.wall_note.set("SPP đã ngắt. Bản nháp đã được bỏ.")
            self.wall_draft.clear()
            self.wall_base_crc = None
            self.maze.map_crc = None
            self.maze.pending_map = None
            self._mark_maze()
            self.sensor_mask = dict.fromkeys(self.sensor_mask, False)
            self.sensor_live.clear()
            self.wheel_preview = False
            self.angle_preview = False
            self.angle_sample.clear()
            self.angle_last_rx = None
            self.angle_ready = False
            self.mpu_cal_state = 0
            self._last_mpu_cal_key = None
            self.wheel_data.clear()
            self.active_test_name = None
            self.test_stream_running = False
            self.onebox_start_pending = False
            self.reader.motion_lease.clear()
            self.mtest_running = False
            self.onebox_capable = False
            self.mpu_boot_ok = True
            self.cal_review = self.cal_visible = False
            self.cal_hub_active = False
            self.cal_phase = self.cal_stage = "IDLE"
            self.cal_rows.clear()
            self.cal_thresholds.clear()
            self.data_filter_combo.configure(state="readonly")
            self.data_filter.set("All")
            self.left_log_frame.configure(text="Continuous data — sensor samples")
            self._update_vbat_display(None)
        self._update_test_controls()

    def _update_vbat_display(self, mv, raw=None):
        if mv is None:
            self.vbat_mv = None
            self.vbat_text.set("VM: -- V")
            self.vbat_label.configure(fg="#64748b")
            return
        self.vbat_mv = mv
        volts = mv / 1000.0
        raw_suffix = f" (raw {raw})" if raw is not None else ""
        if mv < 1500:
            self.vbat_text.set(f"VM: {volts:.3f} V (OFF){raw_suffix}")
            self.vbat_label.configure(fg="#c62828")
        elif mv < 6800:
            self.vbat_text.set(f"VM: {volts:.3f} V (LOW!){raw_suffix}")
            self.vbat_label.configure(fg="#c62828")
        elif mv < 7400:
            self.vbat_text.set(f"VM: {volts:.3f} V{raw_suffix}")
            self.vbat_label.configure(fg="#c76a00")
        else:
            self.vbat_text.set(f"VM: {volts:.3f} V{raw_suffix}")
            self.vbat_label.configure(fg="#1b7f44")

    def _mtest_preset(self, mode: int, vl: int, vr: int, dur: int, ramp: int, wheel: int = 0):
        modes = ("0: PWM Step (‰)", "1: Speed PID (PPS)", "2: PWM Ramp (‰)",
                 "3: PID Multi-Step", "4: PWM Up/Down", "5: Straight+MPU")
        wheels = ("0: Both/Enc", "1: L / +MPU", "2: Right")
        self.mtest_mode.set(modes[mode])
        self.mtest_wheel.set(wheels[wheel])
        self.mtest_left.set(str(vl))
        self.mtest_right.set(str(vr))
        self.mtest_dur.set(str(dur))
        self.mtest_ramp.set(str(ramp))

    def _mtest_save_baseline(self):
        if not self.mtest_last:
            self.status.set("Chưa có kết quả Motor Test để lưu làm No-Load baseline.")
            return
        self.mtest_baseline = dict(self.mtest_last)
        self.mtest_summary.set(self._mtest_format_summary(self.mtest_last))
        self.status.set("Đã lưu No-Load Baseline — đặt xe lên sàn và chạy lại để so sánh tải.")

    def _mtest_format_summary(self, d: dict) -> str:
        try:
            ppr = max(1.0, float(self.mtest_ppr.get()))
        except ValueError:
            ppr = 286.0
        st_l = int(d.get("steady_l", 0))
        st_r = int(d.get("steady_r", 0))
        pk_l = int(d.get("peak_l", 0))
        pk_r = int(d.get("peak_r", 0))
        rpm_l = st_l * 60.0 / ppr
        rpm_r = st_r * 60.0 / ppr
        avg_st = (abs(st_l) + abs(st_r)) / 2.0
        bal = (1.0 - abs(abs(st_l) - abs(st_r)) / avg_st) * 100.0 if avg_st > 1.0 else 0.0
        dir_ok = "OK" if (st_l >= 0 and st_r >= 0) or (st_l <= 0 and st_r <= 0) else "NGƯỢC CHIỀU!"
        msg = (
            f"[{d.get('reason', '?')}] Steady L/R: {st_l}/{st_r} pps ({rpm_l:.0f}/{rpm_r:.0f} RPM) | "
            f"Peak: {pk_l}/{pk_r} | Cnt: {d.get('cnt_l', 0)}/{d.get('cnt_r', 0)} | "
            f"Yaw max/end: {int(d.get('max_yaw_cd', 0))/100.0:+.2f}°/{int(d.get('end_yaw_cd', 0))/100.0:+.2f}° | "
            f"Cân L/R: {bal:.1f}% | Dir: {dir_ok}"
        )
        if "vbat_mv" in d:
            try:
                vm_end = int(d["vbat_mv"]) / 1000.0
                vm_min = int(d.get("vbat_min_mv", d["vbat_mv"])) / 1000.0
                msg += f" | VM: {vm_end:.3f}V (min {vm_min:.3f}V)"
            except ValueError:
                pass
        if self.mtest_baseline and self.mtest_baseline is not d:
            bl_l = int(self.mtest_baseline.get("steady_l", 0))
            bl_r = int(self.mtest_baseline.get("steady_r", 0))
            if abs(bl_l) > 10 and abs(bl_r) > 10:
                drop_l = (abs(st_l) - abs(bl_l)) * 100.0 / abs(bl_l)
                drop_r = (abs(st_r) - abs(bl_r)) * 100.0 / abs(bl_r)
                msg += f"\nSo với No-Load: L {drop_l:+.1f}%, R {drop_r:+.1f}%"
        return msg

    def _mtest_start(self):
        if not self.menu_ready or self.active_test_name not in (
            "Encoder Test", "1 Box Forward", "1 Box Forward + MPU",
            "Multi Box Forward + MPU", "Multi Box Forward - Encoder Only",
        ):
            self.status.set("Hãy vào 7.System Test → Encoder Test → 1 Box Forward (Encoder Only) trước.")
            return
        if self._maze_write_busy() or self.mtest_running or self.onebox_start_pending:
            self.status.set("Đang bận hoặc đang ghi Flash — không thể chạy Motor Test.")
            return
        try:
            mode = int(self.mtest_mode.get().split(":", 1)[0])
            wheel = int(self.mtest_wheel.get().split(":", 1)[0])
            vl = int(self.mtest_left.get().strip())
            vr = int(self.mtest_right.get().strip())
            dur = int(self.mtest_dur.get().strip())
            ramp = int(self.mtest_ramp.get().strip())
        except ValueError:
            self.status.set("Giá trị L/R/ms/Ramp không hợp lệ.")
            return
        cmd = f"v{mode},{vl},{vr},{dur},{ramp},{wheel};".encode("ascii")
        if self.send_menu(cmd):
            self.mtest_summary.set(f"Đang gửi {cmd.decode('ascii')} ...")

    def _cancel_mass_timer(self):
        if self.mass_timer is not None:
            self.root.after_cancel(self.mass_timer)
            self.mass_timer = None

    def _mass_timeout(self):
        self.mass_timer = None
        self.mass_button.configure(text="Robot: — g")
        message = "Chưa có xác nhận khối lượng. Kiểm tra kết nối và nạp firmware feature/spp-robot-mass."
        self.status.set(message)
        self._append("MASS,TIMEOUT — " + message, datetime.now().strftime("%H:%M:%S"), "status")

    def _set_robot_mass(self, command: bytes):
        if self.mass_timer is not None:
            return
        if (self.test_stream_running or self.onebox_start_pending or self.mtest_running
                or self.maze_running or self.reader.motion_lease.is_set()):
            self.status.set("Dừng thử nghiệm trước khi đổi khối lượng robot.")
            return
        if self.send_menu(command):
            self.mass_timer = self.root.after(2500, self._mass_timeout)
            self.status.set("Đang chờ STM32 xác nhận khối lượng robot…")

    def send_menu(self, command: bytes):
        if command != b"P":
            if self._maze_write_busy():
                self.status.set("Đang ghi hoặc xác minh Flash bản đồ — chỉ cho phép Stop (P).")
                return False
            if command in (b"G", b"g") and self.maze_write.verify_failed and not (command == b"G" and self.maze_armed == 6):
                self.status.set("Xác minh bản đồ gần nhất thất bại — chưa cho phép Start.")
                return False
        if command in (b"N", b"K"):
            self.reader.motion_lease.clear()
        if not self.menu_ready or not self.reader.send_menu(command):
            self.status.set("SPP menu unavailable: wait for SPP CONNECTED")
            return False
        return True

    def send_test_control(self, command: bytes):
        # MCU acknowledgement is authoritative. For one-box, an in-flight
        # Start disables repeat Start clicks and still permits Stop.
        if command != b"P" and self._maze_write_busy():
            self.status.set("Đang ghi hoặc xác minh Flash bản đồ — chỉ cho phép Stop (P).")
            return
        if command in (b"G", b"g") and self.maze_write.verify_failed:
            self.status.set("Xác minh bản đồ gần nhất thất bại — chưa cho phép Start.")
            return
        if not self.menu_ready or self.active_test_name in (None, "PID", "MPU PID", "Calibration"):
            self.status.set("Select Log Receive, IR/MPU or 1 Box Forward before Start/Stop.")
            return
        if self.active_test_name in ("Double Wall Forward","Double Wall Calibration"):
            if command==b"G":
                if not self.dw_flash_ready or self.dw_ack is None or self.dw_values()!=self.dw_ack or self.dw_pending or self.test_stream_running or self.onebox_start_pending:return
                self.reader.motion_lease.set()
            if self.reader.send_menu(command):
                if command==b"G":self.onebox_start_pending=True
                self._update_test_controls()
            else:self.reader.motion_lease.clear()
            return
        if self.active_test_name in ("Front Align Calibrate","Front Align Saved"):
            if command==b"G":
                if self.fa_ack is None or self.fa_values()!=self.fa_ack or self.fa_pending or self.test_stream_running or self.onebox_start_pending:return
                if self.active_test_name=="Front Align Saved" and not self.fa_saved:return
                self.reader.motion_lease.set()
            elif command==b"P":
                self.reader.motion_lease.clear()
            if self.reader.send_menu(command):
                if command==b"G":self.onebox_start_pending=True
                self._update_test_controls()
            else:self.reader.motion_lease.clear()
            return
        if self.active_test_name == "Motion Turn DIAG":
            if command == b"G":
                if self.diag_ack is None or self.diag_values() != self.diag_ack or self.diag_pending or self.test_stream_running or self.onebox_start_pending:
                    return
                self.reader.motion_lease.set()
            elif command == b"P":
                self.reader.motion_lease.clear()
            if self.reader.send_menu(command):
                if command == b"G": self.onebox_start_pending = True
                self._update_test_controls()
            else:
                self.reader.motion_lease.clear()
            return
        if (self.active_test_name or "").startswith("Motion Turn "):
            if command == b"G":
                if not self.ta_ready() or self.test_stream_running or self.onebox_start_pending:
                    return
                self.reader.motion_lease.set()
            elif command == b"P":
                self.reader.motion_lease.clear()
            if self.reader.send_menu(command):
                if command == b"G": self.onebox_start_pending = True
                self._update_test_controls()
            else:
                self.reader.motion_lease.clear()
            return
        if command==b"G" and self.active_test_name in ("Multi Box Forward + MPU","Multi Box Forward - Encoder Only"):
            if self.multi_pending or self.multi_ack is None or self.multi_cells.get()!=str(self.multi_ack) or self.multi_speed.get()!=str(self.multi_speed_ack) or self.test_stream_running: return
        if (self.active_test_name in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or (self.active_test_name or "").startswith("Pivot ")) and not self.onebox_capable:
            self.status.set("1 Box Forward requires updated unified mode_menu_96m.")
            return
        if (self.active_test_name in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or (self.active_test_name or "").startswith("Pivot ")):
            if command == b"G":
                self.reader.motion_lease.set()
            elif command == b"P":
                self.reader.motion_lease.clear()
        if not self.reader.send_menu(command):
            self.reader.motion_lease.clear()
            self.onebox_start_pending = False
            self.status.set("Could not send test Start/Stop; check the SPP connection.")
        elif (self.active_test_name in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or (self.active_test_name or "").startswith("Pivot ")):
            self.onebox_start_pending = command == b"G"
            self._update_test_controls()

    def send_sensor_reset(self, command: bytes, expected_test: str):
        if not self.menu_ready or self.active_test_name != expected_test:
            self.status.set("Reset requires the corresponding active sensor test.")
            return
        if command == b"Y" and not self.mpu_boot_ok:
            self.status.set("MPU failed boot: yaw reset is unavailable.")
            return
        if not self.reader.send_menu(command):
            self.status.set("Could not send sensor reset over SPP.")

    def send_mpu_calib(self):
        if (not self.menu_ready or not self.mpu_boot_ok or
                self.test_stream_running or self.onebox_start_pending or
                self.active_test_name == "Calibration"):
            self.status.set("Stop current test before recalibrating MPU.")
            return
        if not self.reader.send_menu(b"C"):
            self.status.set("Could not send MPU recalibrate command over SPP.")
            return
        self.angle_ready = False
        self.mpu_cal_state = 1
        self._last_mpu_cal_key = None
        self.angle_sample.clear()
        self.angle_last_rx = None
        self.status.set("MPU recalibration started — keep robot completely still (~9 s)...")
        self._draw_angle_panel()

    def reconnect(self):
        # User-initiated RF/COM cycling. Do not flap COM automatically when
        # MCU is faulted or multiple devices share Windows Bluetooth.
        self.reader.close()
        self._set_menu_ready(False)
        self._reconnect_attempts = 0
        self.status.set("Reopening Outgoing SPP COM...")
        self.root.after(200, self._reconnect_when_closed)

    def _reconnect_when_closed(self):
        if self.reader.thread and self.reader.thread.is_alive():
            self._reconnect_attempts += 1
            if self._reconnect_attempts >= 25:
                self.status.set("COM did not close; disconnect manually and retry.")
                return
            self.root.after(150, self._reconnect_when_closed)
            return
        # Process the closed event before creating a new log session, so an
        # old session close cannot close the new recording.
        self.poll_pending_events()
        self.connect()

    def poll_pending_events(self):
        self._drain_events()

    def connect(self):
        if self.reader.thread and self.reader.thread.is_alive():
            self.status.set("SPP reader active. Disconnect, wait for it to close, then reconnect.")
            return
        self._set_menu_ready(False)
        self.rx_byte_count.set("RX 0 bytes")
        self._last_auto_log = None
        self._logging_disabled = False
        port = self.port_value.get().strip()
        if not port:
            messagebox.showerror("COM port", "Select the Windows SPP outgoing COM port.")
            return
        try:
            baud = int(self.baud_value.get())
            if not 1200 <= baud <= 921600:
                raise ValueError("invalid baud")
        except ValueError:
            messagebox.showerror("Baud", "Invalid baudrate.")
            return
        candidates = [p for p in available_ports() if p.device.lower() == port.lower()]
        if candidates and classify_port(candidates[0].hwid or "")[0] == "incoming":
            messagebox.showerror(
                "Incorrect Bluetooth COM",
                "%s is probably an INCOMING Windows Bluetooth serial port.\n"
                "It cannot initiate SPP to the JDY-33.\n\n"
                "Use Windows > More Bluetooth settings > COM Ports > "
                "Outgoing for Nezumi_Chan_SPP." % port
            )
            return
        if not candidates:
            if not messagebox.askyesno(
                "Unlisted COM", port + " is not in Windows serial port list.\n"
                "Try opening anyway? (COM37 is only a preference)"
            ):
                return
        try:
            self.dual_log.open_session(port)
        except OSError as exc:
            messagebox.showerror("SPP log files", str(exc))
            return
        try:
            self.reader.start(port, baud)
        except Exception:
            self.dual_log.close()
            raise
        self.status.set("Opening " + port + " ...")

    def disconnect(self):
        self._set_menu_ready(False)
        self.reader.close()
        self.status.set("Disconnect requested")

    def _append(self, line, ts, category=None, host_time=None):
        if line.startswith("TURN_OBS,"):
            return  # paired observations have their own CSV and feed the live IR view
        category = category or classify_spp_line(line)
        sensor_record = None
        if category == "data":
            selected = self.data_filter.get()
            if selected != "All" and not line.startswith(selected + ","):
                return
            widget = self.data_text
            sensor_record = sensor_test_csv(line, host_time=host_time)
            stream = sensor_record[0] if sensor_record else "LEGACY"
            if stream != self.active_data_stream:
                # Each test starts a clean CSV table: never mix columns
                # from another sensor into the active view.
                self._clear_log(self.data_text)
                self.active_data_stream = stream
                self._data_header(stream)
        else:
            # Menu navigation and discrete CAL events only; sensor samples
            # stay in the left terminal. Snapshots are display-only.
            if line.startswith("DW,MENU,") or not is_menu_navigation_line(line):
                return
            widget = self.status_text
        tag = "error" if "FAIL" in line or "ERROR" in line else "normal"
        widget.configure(state="normal")
        display = (",".join(sensor_record[2]) if sensor_record
                   else csv_row_text(data_to_csv_row(line)) if category == "data"
                   else "[%s] %s" % (ts, line))
        if category != "data" and line.startswith("DW,CAL_STAGE,COMPLETE,"):
            display = f"[{ts}] L0/R0 calibration complete. Motors locked; clear hands."
        elif category != "data" and line.startswith("DW,COUNTDOWN,"):
            try:
                sec=int(dict(x.split("=",1) for x in line.split(",")[2:])["seconds"])
                display=f"[{ts}] Automatic start in {sec} s..."
            except (ValueError,KeyError):pass
        widget.insert("end", display + "\n", tag)
        if int(widget.index("end-1c").split(".")[0]) > MAX_TERMINAL_LINES:
            widget.delete("1.0", "251.0")
        widget.see("end")
        widget.configure(state="disabled")

    def _draw_dgc(self):
        c=self.dgc_canvas
        c.delete("all")
        width=max(c.winfo_width(),350)
        x0,y0,x1,y1=34,16,width-10,158
        c.create_line(x0,y0,x0,y1,x1,y1,fill="#8293a3")
        for value in (0,1024,2048,3072,4095):
            y=y1-value*(y1-y0)/4095
            c.create_line(x0,y,x1,y,fill="#33414f")
            c.create_text(x0-3,y,text=str(value),fill="#aab5bf",anchor="e",font=("TkDefaultFont",8))
        for dist in (0,191,382,573,764):
            x=x0+dist*(x1-x0)/764
            c.create_text(x,y1+10,text=str(dist),fill="#aab5bf",font=("TkDefaultFont",8))
        colors=("#56c288","#e36b6b","#62b8ff","#f0a354","#bd93f9","#e6d970")
        for j,(name,color) in enumerate(zip(("l0","r0","l45","r45","l90","r90"),colors)):
            c.create_text(x0+j*(x1-x0)/6,y1+31,text=name.upper(),fill=color,anchor="w")
            coords=[]
            for row in self.dgc_rows:
                coords.extend((x0+max(0,min(764,row[0]))*(x1-x0)/764,y1-row[j+1]*(y1-y0)/4095))
            if len(coords)>=4:c.create_line(*coords,fill=color,width=1.5)
        self.dgc_dirty=False

    def _handle_mass(self, line: str):
        if line.startswith(("MASS,VALUES,", "MASS,APPLIED,")):
            grams = kv_fields(line).get("g")
            if self.menu_ready and grams in MASS_COMMANDS:
                if line.startswith("MASS,APPLIED,"):
                    self._cancel_mass_timer()
                self.mass_button.configure(text=f"Robot: {grams} g", state="normal")
                self.status.set(f"STM32 xác nhận khối lượng robot gồm pin: {grams} g")
        elif line == "MASS,REJECT,BUSY":
            self._cancel_mass_timer()
            self.status.set("STM32 đang bận. Dừng thử nghiệm rồi chọn lại khối lượng.")

    def handle_line(self, line: str):
        if line.startswith("MASS,"):
            self._handle_mass(line)
        if line.startswith("VM,"):
            f = kv_fields(line)
            try:
                mv = int(f["mv"])
                raw = int(f["raw"]) if "raw" in f else None
                self._update_vbat_display(mv, raw)
            except (KeyError, ValueError):
                pass
            return
        if line.startswith("FD,"):
            self.cal_hub_status.set(line)
        if line.startswith("DGC,START,"):
            self.dgc_rows=[]
            self.dgc_canvas.grid()
            self.dgc_dirty=True
            self.cal_hub_status.set(line)
        elif line.startswith("DGC_CSV,"):
            rec=sensor_test_csv(line)
            if rec:
                d=dict(zip(rec[1],map(int,rec[2])))
                self.dgc_rows.append((d["s100"]/100.0,*(d[k] for k in ("l0","r0","l45","r45","l90","r90"))))
                self.dgc_dirty=True
        elif line.startswith("DGC,"):
            self.cal_hub_status.set(line)
            if line.startswith("DGC,PROGRESS,"):
                f=kv_fields(line)
                try:
                    self.cal_hub_progress.set("Diagonal: %.1f / 764 mm | samples=%s drops=%s" % (int(f.get("s100","0"))/100.0,f.get("samples","?"),f.get("drops","?")))
                except ValueError:
                    pass

        if line.startswith("Menu snapshot: "):
            p=[part.strip() for part in line[len("Menu snapshot: "):].split("|")]
            kv=dict(x.split("=",1) for x in p[1:] if "=" in x)
            self.maze_armed={"Run Slow":2,"Run Faster":3,"A* Run":4,"Speedrun":5,"Reset Map":6}.get(kv.get("selected"),0) if p[0]=="Main" and kv.get("selected")==kv.get("focus") else 0
            if p[0]=="Calibration":
                self.cal_hub_active=True
                if not self.cal_hub_panel.winfo_manager():
                    self.cal_hub_panel.pack(fill="x",before=self.pid_status_bar,pady=4)
                sel=self._CAL_UI_LABEL.get(kv.get("selected","None"),kv.get("selected","None"))
                self.cal_hub_status.set("Selected: "+sel)
            else:
                self.cal_hub_active=False
                if self.cal_hub_panel.winfo_manager():
                    self.cal_hub_panel.pack_forget()
        elif line.startswith(("Mode ","Selected mode ","Selected test ","Selected encoder option ","Selected mpu option ")):
            self.maze_armed=0
        if line.startswith("CALH,MENU,"):
            self.cal_hub_active=True
            if not self.cal_hub_panel.winfo_manager():
                self.cal_hub_panel.pack(fill="x",before=self.pid_status_bar,pady=4)
            f=kv_fields(line)
            try:
                idx=int(f.get("active","255"))
                names=self._MENU_OPTIONS["Calibration"]
                if 0<=idx<len(names):
                    lbl=self._CAL_UI_LABEL.get(names[idx],names[idx])
                    self.cal_hub_choice.set(lbl)
                    self.cal_hub_status.set("Selected: "+lbl)
                    self._cal_center_summary=""
            except ValueError:pass
        elif line=="CALH,EXIT":
            self.cal_hub_active=False
            if self.cal_hub_panel.winfo_manager():
                self.cal_hub_panel.pack_forget()
        if line.startswith("CALH,STATUS,"):
            f=kv_fields(line)
            self.cal_hub_progress.set(" ".join(k.upper()+":"+("OK" if f.get(k)=="1" else "NEED") for k in ("ir","mpu","dw","fa","lc"))+
                " | Sweeps "+"/".join(f.get(k,"0")+"/3" for k in ("post","lost","enter")))
        elif line.startswith("CALH,CENTER,"):
            f=kv_fields(line)
            opt=f.get("option","")
            tag="DW" if opt=="2" else "FA"
            self._cal_center_summary=f"{tag}({f.get('left','?')}/{f.get('right','?')})"
        elif line.startswith("CALH,DW_AUTO,"):
            f=kv_fields(line)
            part=f"DW({f.get('l0','?')}/{f.get('r0','?')})"
            self._cal_center_summary=(self._cal_center_summary+" + "+part) if self._cal_center_summary else part
        elif line.startswith("CALH,FA_AUTO,"):
            f=kv_fields(line)
            part=f"FA({f.get('l90','?')}/{f.get('r90','?')})"
            self._cal_center_summary=(self._cal_center_summary+" + "+part) if self._cal_center_summary else part
        elif line.startswith(("CALH,START,","CALH,RETAKE,")):
            self._cal_center_summary=""
            self.cal_hub_status.set(line)
        elif line.startswith("CALH,RESULT,"):
            f=kv_fields(line)
            if f.get("reason")=="DONE" and self._cal_center_summary:
                self.cal_hub_status.set("DONE — "+self._cal_center_summary)
            else:
                self.cal_hub_status.set(line)
        elif line.startswith(("CALH,REJECT,","CALH,LC_SAVE,","CALH,LC_VALUES,","LC_CAL,START,","LC_CAL,PROGRESS,","LC_CAL,HOLD_START,","LC_CAL,HOLD_RESET,","LC_CAL,BAD_PUSH,","LC_CAL,RESULT,","LC_CAL,END,")):
            self.cal_hub_status.set(line)
        if line.startswith("MAZE,ARMED,"):
            try:self.maze_armed=int(kv_fields(line)["mode"])
            except (ValueError,KeyError):self.maze_armed=0
            self.maze_note.set(line)
        elif line.startswith(("MAZE,COUNTDOWN,","MAZE,START,")):
            self.maze_running=True
            self.maze_note.set(line)
        elif line.startswith(("MAZE,RESULT,","MAZE,REJECT,","MAZE,RESET,")):
            self.maze_running=False
            self.maze_note.set(line)
            if line.startswith("MAZE,RESET,"):
                self.maze_write.clear_failure()
        elif line.startswith(("MAZE,GOAL_REACHED,","MAZE,FLASH,")):
            self.maze_note.set(line)
        if line.startswith("Menu snapshot: ") and self.quick_target and self._quick_nav_expect_snap:
            try:
                parts = [p.strip() for p in line[len("Menu snapshot: "):].split("|")]
                snap_page = parts[0]
                kv = dict(p.split("=", 1) for p in parts[1:] if "=" in p)
                self._step_quick_nav(snap_page, kv.get("focus", "None"), kv.get("selected", "None"))
            except (ValueError, KeyError, IndexError):
                self._cancel_quick_nav()
        if line.startswith("DW,MENU,"):
            try:
                fields = dict(x.split("=", 1) for x in line.split(",")[2:])
                page, focus, active = (int(fields[k]) for k in ("page", "focus", "active"))
                stream = fields.get("stream", "0") == "1"
                choices = {5: ("IR Log", "Double Wall", "Front Align", "Back"),
                           6: ("Calibrate + Run", "Back"),
                           8: ("Calibrate + Run", "Run Saved", "Back")}
                names = choices.get(page, ())
                label = names[focus] if 0 <= focus < len(names) else "choose option"
                self.reader.motion_lease.clear()
                self.onebox_start_pending = False
                self.test_stream_running = page == 5 and active == 0 and stream
                self.dw_ack=None;self.dw_pending=False;self.dw_valid=False;self.dw_flash_ready=False;self.dw_expected=None
                self.fa_ack=None;self.fa_pending=False;self.fa_saved=False
                self.active_test_name = (
                    "IR Test" if page==5 and active==0 else
                    "Double Wall Forward" if page==6 and active==0 else
                    "Front Align Calibrate" if page==8 and active==0 else
                    "Front Align Saved" if page==8 and active==1 else None
                )
                self._update_test_controls()
                self.status.set(("IR Test" if page == 5 else "Double Wall" if page == 6 else "Front Align" if page == 8 else "System Test") + ": " + label)
            except (ValueError, KeyError):
                self.status.set("Invalid DW menu reply")
        if line.startswith("DW,VALUES,") and self.active_test_name in ("Double Wall Forward","Double Wall Calibration"):
            try:
                d=dict(x.split("=",1) for x in line.split(",")[2:])
                if "profile" not in d or "flash" not in d:
                    self.dw_pending=False;self.dw_flash_ready=False;self.dw_ack=None
                    self.dw_note.set("Update firmware: Flash profile protocol required");self._update_test_controls()
                    return
                profile=int(d["profile"])
                if not 0<=profile<3:raise ValueError("invalid profile")
                if d["flash"]!="1":
                    if not self.dw_pending:self.select_dw_profile(profile)
                    return
                v=tuple(int(d[k]) for k in ("kp100","ki100","kd100","cap","speed_pps","cells"))+(int(d["rounds"]),int(d["kg100"]),int(d["front_align"]),int(d["gyro_fb"]))
                expected=self.dw_expected
                match=expected is None or (profile==expected[0] and (expected[1] is None or v==expected[1]))
                self.dw_profile=profile;self.dw_flash_ready=True;self.dw_valid=d["valid"]=="1"
                self.dw_ack=v if match else None;self.dw_pending=False;self.dw_expected=None;self.dw_updating=True
                for i,x in enumerate(v[:8]):self.dw_vars[i].set(str(x/100 if (i<3 or i==7) else x))
                self.dw_front_align.set(v[8]==1);self.dw_gyro_fb.set(v[9]==1)
                self.dw_updating=False
                self.dw_selected_note.set(f"{self.dw_profile_names[profile]} | verified Flash")
                self.dw_note.set("Flash verified. Start: center robot, calibration, automatic drive." if match else "ACK mismatch; select profile again to confirm Flash.")
                self._update_test_controls()
            except (ValueError,KeyError):
                self.dw_updating=False;self.dw_ack=None;self.dw_flash_ready=False;self.dw_pending=False
                self.dw_note.set("Invalid Flash profile reply");self._update_test_controls()
        elif line.startswith("DW,CAL_STAGE,COMPLETE,"):
            self.dw_note.set("L0/R0 calibration complete — clear hands; automatic start")
        elif line.startswith("DW,COUNTDOWN,"):
            try:
                seconds=int(dict(x.split("=",1) for x in line.split(",")[2:])["seconds"])
                self.dw_note.set(f"Calibration complete — starting in {seconds} s")
            except (ValueError,KeyError):pass
        elif line.startswith("DW,GUARD_WAIT,"):
            self.dw_note.set("Waiting for fresh IR / at least one stable wall; motors locked")
        elif line.startswith(("DW,GUARD,","DW,CAL_STAGE,","DW,FA_BEGIN,","DW,FA_END,")):
            self.dw_note.set(line)
        elif line.startswith(("DW,START,","DW,CAL_START,")):
            self.onebox_start_pending=False;self.test_stream_running=True;self.wheel_data.clear();self.clear_data();self.dw_note.set("Running Double Wall corridor + front align" if line.startswith("DW,START,") else "Calibrating L0/R0 — keep centered and clear hands");self._update_test_controls()
        elif line.startswith("DW,CAL_RESULT,") and "valid=1" in line and "auto_run=1" in line:
            self.dw_valid=True;self.dw_note.set("L0/R0 calibration complete — waiting for countdown; clear hands")
            self.test_stream_running=True;self.onebox_start_pending=False;self._update_test_controls()
        elif line.startswith(("DW,RESULT,","DW,CAL_RESULT,","DW,REJECT,")):
            self.reader.motion_lease.clear();self.onebox_start_pending=False;self.test_stream_running=False;self.dw_pending=False
            if line.startswith("DW,CAL_RESULT,"):self.dw_valid="valid=1" in line
            if line.startswith("DW,REJECT,") and "PROFILE_" in line:
                self.dw_flash_ready=False;self.dw_ack=None;self.dw_expected=None
            self.dw_note.set(line);self._update_test_controls()
        elif line.startswith("FA,VALUES,") and self.active_test_name in ("Front Align Calibrate","Front Align Saved"):
            try:
                d=dict(x.split("=",1) for x in line.split(",")[2:])
                v=tuple(int(d[k]) for k in ("kp_d100","ki_d100","kd_d100","kp_y100","kd_y100","kg100","max_pps","max_pwm","hold"))
                self.fa_ack=v;self.fa_saved=d.get("saved")=="1";self.fa_pending=False;self.fa_updating=True
                for i,x in enumerate(v[:8]):self.fa_vars[i].set(str(x/100 if i<6 else x))
                self.fa_hold.set(v[8]==1)
                self.fa_updating=False
                ref_msg=f"Flash ref L90={d.get('l90_ref','0')}, R90={d.get('r90_ref','0')}" if self.fa_saved else "Chưa calib Flash — hãy chạy Calibrate + Run ở tâm ô"
                self.fa_note.set(ref_msg);self._update_test_controls()
            except (ValueError,KeyError):
                self.fa_updating=False;self.fa_ack=None;self.fa_note.set("FA protocol mismatch");self._update_test_controls()
        elif line.startswith("FA,CAL_STAGE,COMPLETE,"):
            self.fa_saved=True;self.fa_note.set("L90/R90 đã lưu Flash — thả tay, tự đếm ngược chạy...")
        elif line.startswith("FA,COUNTDOWN,"):
            try:
                seconds=int(dict(x.split("=",1) for x in line.split(",")[2:])["seconds"])
                self.fa_note.set(f"Chuẩn bị căn tường trước sau {seconds} s (mô-tơ khóa)")
            except (ValueError,KeyError):pass
        elif line.startswith(("FA,GUARD_WAIT,","FA,GUARD,","FA,CAL_SAVED,","FA,LOAD_FLASH,")):
            if line.startswith("FA,CAL_SAVED,"):self.fa_saved=True
            self.fa_note.set(line)
        elif line.startswith(("FA,START,","FA,CAL_START,")):
            self.onebox_start_pending=False;self.test_stream_running=True;self.wheel_data.clear();self.clear_data()
            self.fa_note.set("Đang căn tường trước L90/R90..." if line.startswith("FA,START,") else "Đang calib L90/R90 tại tâm ô (150 mẫu)...")
            self._update_test_controls()
        elif line.startswith("FA,CAL_RESULT,") and "valid=1" in line:
            self.fa_note.set("Calib L90/R90 hợp lệ — đang lưu Flash & đếm ngược")
            self.test_stream_running=True;self.onebox_start_pending=False;self._update_test_controls()
        elif line.startswith(("FA,RESULT,","FA,CAL_RESULT,","FA,CAL_SAVE_FAIL,","FA,REJECT,")):
            self.reader.motion_lease.clear();self.onebox_start_pending=False;self.test_stream_running=False;self.fa_pending=False
            self.fa_note.set(line);self._update_test_controls()
        elif line.startswith("TURN,MENU,"):
            try:
                fields=dict(x.split("=",1) for x in line.split(",")[2:])
                page,focus,active=(int(fields[k]) for k in ("page","focus","active"))
                names=("SS90E","SS90F","SS180","SD45","DS45","SD135","DS135","DD90","DIAG","Back")
                label=names[focus] if 0<=focus<len(names) else "choose arc"
                self.reader.motion_lease.clear();self.onebox_start_pending=False;self.test_stream_running=False
                self.ta_ack=None;self.ta_pending=False
                self.ta_trigger_supported = False
                self.ta_course_ok = False
                self.diag_ack=None;self.diag_pending=False
                self.active_test_name=(f"Motion Turn {names[active]}" if page==9 and 0<=active<9 else None)
                if 0<=active<8:self.ta_kind_idx=active
                self._update_test_controls()
                self.status.set(("Motion Turn" if page==9 else "System Test")+": "+label)
            except (ValueError,KeyError):
                self.status.set("Invalid TURN menu reply")
        elif line.startswith("TURN,VALUES,") and (self.active_test_name or "").startswith("Motion Turn ") and self.active_test_name != "Motion Turn DIAG":
            try:
                d=dict(x.split("=",1) for x in line.split(",")[2:])
                kind=int(d["kind"]);dir_bit=1 if int(d["dir"])>0 else 0
                v=(kind,dir_bit,int(d["speed10"]),int(d["max_w10"]),int(d["alpha"]),int(d["entry10"]),int(d["exit10"]),
                   int(d["akp100"]),int(d["gkp100"]),int(d["hkp100"]),int(d["max_pwm"]))
                trigger = tuple(int(d[key]) for key in TURN_TRIGGER_KEYS if key in d)
                if trigger and (len(trigger) != len(TURN_TRIGGER_KEYS) or
                                not 0 <= trigger[0] < len(TURN_FEATURES) or not 0 <= trigger[1] < len(TURN_SIDES)):
                    raise ValueError("Invalid Turn Arc trigger parameters")
                self.ta_trigger_supported = bool(trigger)
                self.ta_course_ok = d.get("course_ok") == "1"
                v += trigger
                self.ta_kind_idx=kind;self.ta_ack=v;self.ta_pending=False;self.ta_updating=True
                disp=(f"{v[2]/10:.1f}",f"{v[3]/10:.1f}",str(v[4]),f"{v[5]/10:.1f}",f"{v[6]/10:.1f}",
                      f"{v[7]/100:.2f}",f"{v[8]/100:.2f}",f"{v[9]/100:.2f}",str(v[10]))
                for var,val in zip(self.ta_vars,disp):var.set(val)
                if trigger:
                    self.ta_feature.current(trigger[0])
                    self.ta_side.current(trigger[1])
                    for var, value in zip(self.ta_course_vars, trigger[2:]):
                        var.set(f"{value / 10:.1f}")
                want_dir=self._ta_pending_dir_sync
                self._ta_pending_dir_sync=None
                if want_dir is not None and want_dir!=dir_bit:
                    self.ta_dir_left.set(want_dir==1);self._sync_ta_dir_labels();self.ta_updating=False
                    self.apply_ta()
                else:
                    self.ta_dir_left.set(dir_bit==1);self._sync_ta_dir_labels();self.ta_updating=False
                    dir_txt="Left (+1)" if dir_bit else "Right (-1)"
                    if not self.ta_trigger_supported:
                        tip = "Firmware cũ chạy cung từ vị trí đặt. Cập nhật firmware để dò mốc."
                    elif self.ta_ready():
                        tip = "Start để đi tiếp cận và dò sự kiện trong tối đa 2 ô."
                    else:
                        tip = "Chọn sự kiện, nhập mốc đo và quãng tiến sau mốc rồi Apply. Firmware giới hạn tốc độ 250 mm/s."
                    self.ta_note.set(f"{d.get('name','Arc')} | {dir_txt} — {tip}")
                    self._update_test_controls()
            except (ValueError,KeyError):
                self.ta_updating=False;self.ta_ack=None;self.ta_note.set("TURN protocol mismatch");self._update_test_controls()
        elif line.startswith("TURN,START,"):
            self.onebox_start_pending=False;self.test_stream_running=True;self.wheel_data.clear();self.wheel_dirty=True;self.clear_data()
            self.ta_note.set("Đang đi tiếp cận, dò cạnh tường/trụ." if self.ta_trigger_supported else "Đang chạy " + line.removeprefix("TURN,START,"))
            self._update_test_controls()
        elif line.startswith(("TURN,EDGE,", "TURN,TRIGGER,")):
            fields = kv_fields(line)
            try:
                if line.startswith("TURN,EDGE,"):
                    event = {1: "Mất tường", 2: "Trụ"}.get(int(fields["feature"]), "Sự kiện")
                    side = {1: "trái", -1: "phải"}.get(int(fields["side"]), "")
                    self.ta_note.set(f"{event} {side} ở {int(fields['event10']) / 10:.1f} mm. Mốc gọi cung {int(fields['trig10']) / 10:.1f} mm.")
                else:
                    self.ta_note.set(f"Đã gọi cung tại {int(fields['run_dist10']) / 10:.1f} mm.")
            except (ValueError, KeyError):
                self.ta_note.set(line)
        elif line.startswith(("TURN,RESULT,","TURN,REJECT,")):
            saved = self.dual_log.paths.get("TURN") if self.test_stream_running and line.startswith("TURN,RESULT,") else None
            self.reader.motion_lease.clear();self.onebox_start_pending=False;self.test_stream_running=False;self.ta_pending=False
            result = kv_fields(line)
            self.ta_note.set(f"Kết quả: {result.get('reason', 'UNKNOWN')}" + (". Xem CSV, observations và events cùng lượt chạy." if saved and self.ta_trigger_supported else ""))
            self.status.set(line+(f" | CSV: {saved}" if saved else ""))
            self._update_test_controls()
        elif line.startswith("DIAG,VALUES,") and self.active_test_name == "Motion Turn DIAG":
            try:
                d=dict(x.split("=",1) for x in line.split(",")[2:])
                v=(int(d["hcells"]),int(d["speed_pps"]),int(d["hkp100"]),int(d["gkd100"]),
                   int(d["cap"]),int(d["post_en"]),int(d["post_th"]),int(d["pkp100"]))
                self.diag_schema=int(d.get("schema",0))
                self.diag_speed_max=int(d.get("speed_max",4000))
                if self.diag_schema>=5:
                    v+= (int(d["variant"]),int(d["offset100"])+1000,int(d["chain"]))
                self.diag_ack=v;self.diag_pending=False;self.diag_updating=True
                disp=(str(v[0]),str(v[1]),f"{v[2]/100:.2f}",f"{v[3]/100:.2f}",str(v[4]),str(v[6]),f"{v[7]/100:.2f}")
                for var,val in zip(self.diag_vars,disp):var.set(val)
                self.diag_post_en.set(v[5]==1)
                if self.diag_schema>=5:
                    for var,val in zip(self.diag_extra,(str(v[8]),f"{(v[9]-1000)/100:.2f}",str(v[10]))):var.set(val)
                    for w in self.diag_extra_widgets:w.grid()
                    self.diag_post_chk.configure(text="IR 6 mắt (B2), legacy Post Th/Kp không dùng")
                else:
                    for w in self.diag_extra_widgets:w.grid_remove()
                    self.diag_post_chk.configure(text="Tránh cột L45/R45 (tắt hoàn toàn L0/R0)")
                self.diag_updating=False
                mm=round(v[0]*180*0.70710678)
                post_txt=("IR 6 mắt" if v[5] else "MPU+ENC") if self.diag_schema>=5 else (f"L45/R45 ON (th={v[6]})" if v[5] else "MPU+ENC thuần")
                if self.diag_schema>=5:post_txt+=f" | M{v[8]} | offset {(v[9]-1000)/100:+.1f} mm | chain {v[10]}"
                self.diag_note.set(f"{v[0]} half-cells (~{mm} mm) | {post_txt} — nhấn Start")
                self._update_test_controls()
            except (ValueError,KeyError):
                self.diag_updating=False;self.diag_ack=None;self.diag_note.set("DIAG protocol mismatch");self._update_test_controls()
        elif line.startswith("DIAG,START,"):
            self.onebox_start_pending=False;self.test_stream_running=True;self.wheel_data.clear();self.wheel_dirty=True;self.clear_data()
            self.diag_note.set("Đang chạy chéo "+line.partition("DIAG,START,")[2]);self._update_test_controls()
        elif line.startswith(("DIAG,RESULT,","DIAG,REJECT,")):
            self.reader.motion_lease.clear();self.onebox_start_pending=False;self.test_stream_running=False;self.diag_pending=False
            self.diag_note.set(line)
            saved=self.dual_log.last_saved_path
            self.status.set(line+(f" | CSV: {saved}" if saved else ""))
            self._update_test_controls()
        self._sensor_receive(line)
        if line.startswith(("DW_IR,","FA_IR,")): return
        if line.startswith("ENC_LIVE,"):
            return  # dashboard only, never terminal or CSV
        # Unlogged post-calibration dashboard frame. Ignore when another
        # mode owns the screen; never append to a finished calibration CSV.
        if line.startswith("CAL_LIVE,"):
            if self.active_test_name == "Calibration" and self.cal_visible:
                try:
                    fields=dict(part.split("=",1) for part in line.split(",")[1:] if "=" in part)
                    values=tuple(int(fields[k]) for k in ("L0","L45","L90","R0","R45","R90"))
                    if all(0<=v<=4095 for v in values):
                        self.cal_live=values
                        self.cal_live_valid=fields.get("valid")=="1"
                        self.cal_monitoring=True
                except (KeyError,ValueError):
                    self.cal_live_valid=False
            return
        # Retried '?' probes can produce multiple acknowledgements if the
        # firmware was briefly busy. Keep only the first status log entry.
        if line.strip() == "SPP CONNECTED" and self.menu_ready:
            return
        host_time = datetime.now().isoformat(timespec="milliseconds")
        ts = host_time[11:]
        self.total_lines += 1
        self.rx_count.set("%d lines" % self.total_lines)
        category = classify_spp_line(line)
        # An Encoder frame is displayable only while Log Receive was
        # explicitly selected. Ignore any queued frames from old tests.
        if category == "data" and line.startswith("CAL_IR,"):
            # Reject old three-placement CAL_IR,valid=... packets rather than
            # silently displaying them as a 360-degree capture.
            if sensor_test_csv(line,host_time=host_time) is None:
                self.cal_protocol_error=True
                self.cal_note.set("PROTOCOL ERROR: expected CAL_IR,stage=0|1,ms=...,L0=...,...")
                self.status.set("CAL_IR protocol mismatch: check stationary wall-open firmware.")
                self.reader.motion_lease.clear()
                return
            if self.active_test_name != "Calibration" or self.cal_phase not in ("WALL", "OPEN"):
                return
        if category == "data" and line.startswith("PIVOT_CSV,") and (not (self.active_test_name or "").startswith("Pivot ") or not self.test_stream_running):
            return
        if category == "data" and line.startswith("MPU,") and (
                self.active_test_name != "MPU Test" or not self.test_stream_running):
            return
        if category == "data" and line.startswith("ENC,") and (
                self.active_test_name != "Encoder Test" or
                not self.test_stream_running):
            return
        if category == "data" and line.startswith("ONEBOX_CSV,") and (
                self.active_test_name not in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or
                not self.test_stream_running):
            return
        if not self._replaying and not self._logging_disabled:
            try:
                data_path = self.dual_log.write(line, category, host_time=host_time)
                if data_path is not None and data_path != self._last_auto_log:
                    self._last_auto_log = data_path
                    # UI-only status: the status terminal is NOT saved to disk.
                    self.status.set("Auto-saving Continuous data: " + str(data_path.parent))
            except OSError as exc:
                # Disk permissions/full disk must never break SPP event processing.
                self._logging_disabled = True
                self.status.set("Auto-save failed: %s (reconnect to retry)" % exc)
        # Encoder parent is navigation only; never turn on logging here.
        if line == "Selected mode 1: Calibration":
            self.active_test_name="Calibration"
            self.cal_visible=True
            self.cal_review=False
            self.cal_rows.clear()
            self.cal_thresholds.clear()
            self.cal_wall_state=[False]*6
            self.cal_monitoring=False
            self.cal_live_valid=False
            self.cal_phase="SELECTED"
            self.cal_protocol_error=False
            self.cal_note.set("MODE 1 SELECTED — chờ CAL,START từ STM32")
            self.left_log_frame.configure(text="Mode 1 — CAL_IR / t_ms + 6 IR channels")
            self.data_filter.set("CAL_IR")
            self.data_filter_combo.configure(state="disabled")
            self.test_stream_running=False
            self._clear_log(self.data_text)
            self.active_data_stream=None
            self._update_test_controls()
        elif line.startswith("CAL,START,mode=1,stages=2"):
            self.cal_phase="WALL"
            self.cal_stage="WALL"
            self.cal_protocol_error=False
            self.active_test_name="Calibration"
            self.cal_visible=True
            self.cal_review=False
            self.cal_rows.clear()
            self.cal_thresholds.clear()
            self.cal_wall_state=[False]*6
            self.cal_monitoring=False
            self.cal_live=(0,)*6
            self.cal_live_valid=False
            self.data_filter.set("CAL_IR")
            self.data_filter_combo.configure(state="disabled")
            self._clear_log(self.data_text)
            self.active_data_stream=None
            self.left_log_frame.configure(text="Mode 1 — wall/open CAL_IR / t_ms, stage + 6 IR channels")
            self.cal_note.set("WALL CAPTURE — đặt xe đứng yên, tường trước + trái + phải, không có tường phía sau.")
            self.test_stream_running=True
            self.reader.motion_lease.clear()
            self._update_test_controls()
        elif line.startswith("CAL,START,"):
            self.cal_protocol_error=True
            self.cal_phase="MISMATCH"
            self.cal_note.set("PROTOCOL MISMATCH — cần firmware stationary wall/open calibration")
            self.status.set("CAL START protocol mismatch: expected mode=1,stages=2.")
            self.reader.motion_lease.clear()
        elif line.startswith("CAL,STAGE,WALL,"):
            self.cal_phase=self.cal_stage="WALL"
            self.cal_note.set("WALL CAPTURE — giữ xe đứng yên trong bố trí 3 mặt tường (trước/trái/phải), phía sau mở.")
        elif line.startswith("CAL,STAGE,OPEN,"):
            self.cal_phase=self.cal_stage="OPEN"
            self.cal_note.set("OPEN CAPTURE — đặt xe ở vùng trống, không có tường xung quanh; giữ xe đứng yên.")
        elif line.startswith("CAL,STAGE_DONE,stage=WALL"):
            self.cal_note.set("Đã thu đủ mẫu WALL. Di chuyển xe sang vùng trống ngay.")
        elif line.startswith("CAL,WAIT,stage=OPEN"):
            self.cal_phase="WAIT_OPEN"
            self.cal_stage="WAIT_OPEN"
            self.cal_note.set("WALL DONE — nhấc xe ra vùng trống rồi bấm 'Bắt đầu OPEN (O)'.")
            self.cal_hub_status.set("WALL xong — đặt xe ra vùng trống rồi bấm 'Bắt đầu đo OPEN (O)'.")
            self._update_test_controls()
        elif line.startswith("CAL,COUNTDOWN,seconds="):
            if self.cal_phase == "WAIT_OPEN":
                self.cal_note.set("Di chuyển xe ra vùng trống — còn " + line.rsplit("=", 1)[1] + " giây.")
        elif line.startswith("CAL,STAGE_DONE,stage=OPEN"):
            self.cal_note.set("Đã thu đủ mẫu OPEN. STM32 đang tính ngưỡng WALL_ON / WALL_OFF cho 6 mắt.")
        elif line.startswith("CAL,STAGE,"):
            self.cal_protocol_error=True
            self.cal_phase="MISMATCH"
            self.cal_note.set("UNKNOWN CALIBRATION STAGE — kiểm tra firmware.")
            self.reader.motion_lease.clear()
        elif line.startswith("CAL,THRESH,"):
            try:
                f=dict(item.split("=",1) for item in line.split(",")[2:] if "=" in item)
                i=int(f["index"])
                if 0<=i<6:
                    self.cal_thresholds[i]=(int(f["off"]),int(f["on"]))
                if len(self.cal_thresholds)==6 and self.dual_log.last_saved_path:
                    from ir_calibration_report import write_ir_report
                    report=write_ir_report(self.dual_log.last_saved_path,self.cal_thresholds)
                    self.status.set("Calibration plots and summary: "+str(report))
            except (KeyError,ValueError,OSError) as exc:
                self.status.set("Calibration report error: "+str(exc))
        elif line.startswith("CAL,REVIEW,"):
            self.reader.motion_lease.clear()
            self.test_stream_running=False
            self.cal_monitoring=True
            self.cal_review="quality=CANDIDATE_ONLY" in line
            self.cal_phase="REVIEW"
            self.cal_stage="REVIEW"
            self.cal_note.set("REVIEW — STM32 tự lưu nếu đạt. " + line)
            # Firmware emits all six CAL,THRESH frames before REVIEW. The
            # logger closes the completed two-stage CSV on REVIEW, so write
            # the report here when last_saved_path becomes available.
            if len(self.cal_thresholds)==6 and self.dual_log.last_saved_path:
                try:
                    from ir_calibration_report import write_ir_report
                    report=write_ir_report(self.dual_log.last_saved_path,self.cal_thresholds)
                    self.status.set("Wall/open calibration report: "+str(report))
                except (ValueError,OSError) as exc:
                    self.status.set("Calibration report error: "+str(exc))
            self._update_test_controls()
        elif line.startswith("CAL,WAIT_SAVE,"):
            self.cal_note.set("Firmware cũ: cần cập nhật firmware tự động lưu.")
        elif line == "CAL,EXIT":
            self.cal_visible=False
            self.cal_review=False
            self.cal_monitoring=False
            self.cal_phase=self.cal_stage="IDLE"
            self.active_test_name=None
            self.data_filter_combo.configure(state="readonly")
            self.data_filter.set("All")
            self.left_log_frame.configure(text="Continuous data — sensor samples")
            self._update_test_controls()
        elif line.startswith("CAL,RESTART_ACCEPTED"):
            self.cal_note.set("RESTART ACCEPTED — chuẩn bị phiên Calibration mới")
            self.cal_again_btn.configure(state="disabled")
        elif line.startswith("CAL,RESTART_REJECTED"):
            self.cal_note.set("RESTART REJECTED — " + line.partition(",")[2])
            self._update_test_controls()
        elif line.startswith("CAL,END,"):
            self.reader.motion_lease.clear()
            self.test_stream_running=False
            self.cal_phase="END"
            self.cal_stage="END"
            self.cal_monitoring=True
            self.cal_review=False
            self.cal_note.set("END — "+line.partition("CAL,END,")[2]+" · IR LIVE")
            self._update_test_controls()
        elif line.startswith(("CAL,FAULT,","CAL,SAVED,","CAL,SAVE_REJECT,")):
            self.reader.motion_lease.clear()
            self.test_stream_running=False
            self.cal_monitoring=True
            if line.startswith(("CAL,FAULT,","CAL,SAVED,")):self.cal_review=False
            self.cal_note.set(line)
            self._update_test_controls()
        if line.startswith("CAL_IR,") and self.active_test_name=="Calibration":
            rec=sensor_test_csv(line,host_time=host_time)
            if rec:
                self.cal_rows.append(tuple(map(int,rec[2])))
                self.cal_live=tuple(map(int,rec[2][2:]))
                self.cal_live_valid=True
        if line.startswith("Selected mode ") and not line.startswith("Selected mode 1:"):
            self.left_log_frame.configure(text="Continuous data — sensor samples")
            self.data_filter_combo.configure(state="readonly")
            self.data_filter.set("All")
            self.cal_visible=False
            self.cal_hub_active=False
            self.cal_review=False
            self.cal_monitoring=False
            self.cal_phase="IDLE"
            if self.active_test_name=="Calibration":
                self.active_test_name=None
                self._update_test_controls()
        is_encoder_log = line == "Selected encoder option 1: Log Receive"
        is_heading = line.startswith("Selected encoder option 9: 1 Box Forward + MPU")
        is_multi=line.startswith("Selected encoder option 3: Multi Box Forward")
        is_onebox = is_multi or is_heading or line.startswith("Selected encoder option 2: 1 Box Forward")
        is_ir_or_mpu = (line.startswith("Selected test ") and
                         line.split(": ", 1)[-1].strip() in
                         ("IR Test", "MPU Test", "All Sensors Test"))
        is_pivot = line.startswith("Selected mpu option ") and (line.partition(": ")[2].startswith("Pivot ") or line.partition(": ")[2]=="MPU Heading Hold")
        if is_pivot:
            self.angle_preview=False
            self.wheel_preview=False
            self.active_test_name=line.partition(": ")[2]
            self.test_stream_running=False
            self.onebox_start_pending=False
            self.reader.motion_lease.clear()
            self.angle_ready=False
            self.data_filter.set("All")
            self.clear_data()
            self._update_test_controls()
        elif line in ("Selected encoder option 8: PID","Selected mpu option 6: MPU PID Tuning"):
            self.angle_preview = False
            self.wheel_preview = False
            self.active_test_name = "MPU PID" if line.startswith("Selected mpu") else "PID"
            self.test_stream_running = False
            self.onebox_start_pending = False
            self.reader.motion_lease.clear()
            self.pid_ready = self.pid_pending = False
            self.pid_note.set("Chờ đọc hệ số đang lưu trong RAM...")
            self._update_test_controls()
        elif line.startswith("MULTI,VALUES,") and self.active_test_name in ("Multi Box Forward + MPU","Multi Box Forward - Encoder Only"):
            try:
                f=dict(x.split("=",1) for x in line.split(",")[2:]);n=int(f["cells"]);cruise=int(f["cruise"])
                if not 1<=n<=15 or int(f["target"])!=n*ONEBOX_CELL_COUNTS: raise ValueError
                self.multi_ack=n;self.multi_speed_ack=int(f.get("speed",100));self.multi_pending=False;self.multi_cruise=cruise;self.multi_cells.set(str(n));self.multi_speed.set(str(self.multi_speed_ack))
                self.multi_info.set(f"ACK: {n*int(ONEBOX_CELL_MM)} mm | {n*ONEBOX_CELL_COUNTS} counts | {cruise} PPS")
                self.multi_progress.set(f"0 / {n} cells");self.multi_progress_value.set(0)
            except (ValueError,KeyError): self.multi_ack=None;self.multi_pending=False
            self._update_test_controls()
        elif line.startswith("MULTI,REJECT,"):
            self.multi_pending=False;self.multi_ack=None;self.multi_info.set(line);self._update_test_controls()
        elif line.startswith(("MOTION,VALUES,","MOTION,APPLIED,")) and self.active_test_name in ("PID","MPU PID"):
            try:
                vals=list(map(int,line.split(",")[2:]))
                if len(vals) not in (8,10): raise ValueError
                for i,(var,v) in enumerate(zip(self.motion_values,vals)):
                    var.set(str(v/100 if i in (4,6,7,8,9) else v))
                self.motion_ready=True
                self.motion_pending=False
                self.motion_note.set("RAM values acknowledged by STM32")
                self._update_test_controls()
            except ValueError:
                self.motion_note.set("Invalid MOTION reply")
        elif line.startswith("MOTION,REJECT,"):
            self.motion_pending=False
            self.motion_note.set("STM32 rejected motion tuning")
            self._update_test_controls()
        elif line.startswith(("PID,VALUES,", "PID,APPLIED,")) and self.active_test_name == "PID":
            try:
                fields = line.split(",")
                vals = [int(x) for x in fields[2:]]
                if len(vals) != 6 or any(not 0 <= v <= m for v, m in zip(vals, (10000,20000,1000)*2)):
                    raise ValueError
                for var, value in zip(self.pid_values, vals):
                    var.set(f"{value / 10000:.4f}")
                self.pid_ready = True
                self.pid_pending = False
                self.pid_note.set("Đã áp dụng vào RAM STM32" if fields[1] == "APPLIED" else "Đã đọc PID từ RAM STM32")
                self._update_test_controls()
            except ValueError:
                self.pid_note.set("Bản tin PID không hợp lệ.")
        elif line.startswith("PID,REJECT,") and self.active_test_name == "PID":
            self.pid_pending = False
            self.pid_note.set("STM32 từ chối PID: kiểm tra mode, giới hạn hoặc trạng thái motor.")
            self._update_test_controls()
        elif is_encoder_log or is_onebox or is_ir_or_mpu:
            if is_multi: self.multi_ack=None;self.multi_pending=False;self.multi_info.set("Waiting for STM32 settings")
            self.angle_preview = False
            self.angle_sample.clear()
            self.angle_last_rx = None
            self.angle_ready = False
            self.mpu_cal_state = 0
            self.wheel_preview = False
            self.wheel_data.clear()
            self.wheel_dirty = True
            self.active_test_name = ("Encoder Test" if is_encoder_log else
                                     (("Multi Box Forward - Encoder Only" if "Encoder Only" in line else "Multi Box Forward + MPU") if is_multi else "1 Box Forward + MPU" if is_heading else "1 Box Forward") if is_onebox else
                                     line.split(": ", 1)[-1].strip())
            # Log Receive and 1 Box Forward arm IDLE: no data/motion yet.
            self.test_stream_running = not (is_encoder_log or is_onebox or self.active_test_name == "MPU Test")
            self.onebox_start_pending = False
            self.reader.motion_lease.clear()
            self.data_filter.set("All")
            self._clear_log(self.data_text)
            self.active_data_stream = None
            self.metrics.clear()
            self.series.clear()
            self.plot_dirty = True
            self._update_test_controls()
        elif (line.startswith("MPU Test:") or line.startswith("MPU Test option ") or
              line.startswith("Motion Turn:") or line.startswith("Motion Turn option ") or
              line.startswith("Encoder Test") or
              line.startswith("Selected encoder option ") or
              line.startswith("Selected test 2: Encoder Test") or
              line.startswith("System Test ") or
              line.startswith("Selected mode 7: System Test")):
            # Browsing or selecting a movement placeholder stops Encoder
            # streaming. Neither status messages nor motion placeholders
            # send any motor commands or create a CSV.
            self.angle_preview = False
            self.wheel_preview = False
            self.active_test_name = None
            self.test_stream_running = False
            self.onebox_start_pending = False
            self.reader.motion_lease.clear()
            self._update_test_controls()
            self.clear_data()
            self.metrics.clear()
            self.series.clear()
            self.plot_dirty = True
        elif line == "ONEBOX,PROFILE,ENABLED":
            self.onebox_capable = True
            self._update_test_controls()
            self.status.set("1 Box Forward firmware enabled: supervised motion available.")
        elif line == "ONEBOX,PROFILE,MOTOR_LOCKED":
            self.onebox_capable = False
            self.reader.motion_lease.clear()
            self._update_test_controls()
            self.status.set("Legacy motor-locked firmware detected; update unified mode_menu_96m.")
        elif line.startswith(("ONEBOX,START,","PIVOT,START,")):
            if (self.active_test_name in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or (self.active_test_name or "").startswith("Pivot ")):
                self.wheel_data.clear()
                self.wheel_dirty = True
                self.clear_data()
                self.onebox_start_pending = False
                self.test_stream_running = True
                self.reader.motion_lease.set()
                self._update_test_controls()
                self.status.set(self.active_test_name + " running (profile + synchronization, max 20% PWM).")
        elif line.startswith("MTEST,START,"):
            self.mtest_running = True
            self.reader.motion_lease.set()
            self._update_test_controls()
            self.status.set("Motor & Encoder Test running...")
        elif line.startswith("MTEST,REJECT,"):
            self.mtest_running = False
            self.reader.motion_lease.clear()
            self._update_test_controls()
            self.mtest_summary.set("Từ chối: " + line)
            self.status.set(line)
        elif line.startswith("MTEST,DATA,"):
            fields = kv_fields(line)
            if "vbat_mv" in fields:
                try:
                    self._update_vbat_display(int(fields["vbat_mv"]))
                except ValueError:
                    pass
        elif line.startswith("MTEST,END,"):
            self.mtest_running = False
            self.reader.motion_lease.clear()
            self._update_test_controls()
            fields = dict(x.split("=", 1) for x in line.split(",")[2:] if "=" in x)
            if "vbat_mv" in fields:
                try:
                    self._update_vbat_display(int(fields["vbat_mv"]))
                except ValueError:
                    pass
            self.mtest_last = fields
            self.mtest_summary.set(self._mtest_format_summary(fields))
            self.status.set(f"Motor Test xong ({fields.get('reason', '?')})")
        elif line.startswith(("ONEBOX,BUSY,","PIVOT,BUSY,")):
            self.onebox_start_pending=False
            self._update_test_controls()
            self.status.set(line)
        elif line.startswith(("ONEBOX,RESULT,", "ONEBOX,REJECT,", "PIVOT,RESULT,", "PIVOT,REJECT,")) and not (self.active_test_name == "Calibration" and line.startswith(("PIVOT,RESULT,", "PIVOT,REJECT,"))):
            self.reader.motion_lease.clear()
            self.onebox_start_pending = False
            # A result ends the run, not the firmware's motion capability.
            # Explicit Start is always checked by STM32, including driver watchdog.
            if (self.active_test_name in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or (self.active_test_name or "").startswith("Pivot ")):
                self.test_stream_running = False
                self._update_test_controls()
            saved = self.dual_log.last_saved_path
            if line.startswith("ONEBOX,RESULT,") and (self.active_test_name in ("1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") or (self.active_test_name or "").startswith("Pivot ")):
                metrics = summarize_wheels(self.wheel_data.rows, 200)
                self._append("WHEEL METRICS (applied PWM, sampled): " + str(metrics), ts, "status")
                if saved and saved.parent.name.startswith("mode 7 - encoder test - 1 box forward"):
                    try:
                        save_wheel_summary(saved, metrics, line)
                    except OSError as exc:
                        self._append("METRICS SAVE ERROR: " + str(exc), ts, "status")
            note = (" | CSV: " + str(saved)
                    if line.startswith("ONEBOX,RESULT,") and saved and
                    saved.parent.name.startswith("mode 7 - encoder test - 1 box forward")
                    else "")
            if line.startswith(("ONEBOX,RESULT,","PIVOT,RESULT,")) and saved and any("x_mm" in r for r in self.wheel_data.rows):
                try:
                    from motion_analysis_view import save_odometry
                    save_odometry(saved,self.wheel_data.rows)
                except OSError as exc:
                    self._append("ODOMETRY SAVE ERROR: "+str(exc),ts,"status")
            if line.startswith("PIVOT,RESULT,") and saved:
                note = " | CSV: " + str(saved)
                if self.angle_sample.valid:
                    note += f" | Relative yaw: {self.angle_sample.yaw:+.2f} deg"
            self.status.set(line + note + (" — check motor/clock watchdog before retry"
                                if "reason=MOTOR_UNLOCK_FAILED" in line or "reason=CLOCK_FAULT" in line else ""))
        elif line.startswith("TEST STREAM STOPPED: "):
            if line.partition(": ")[2].strip() == self.active_test_name:
                self.test_stream_running = False
                self._update_test_controls()
                if self.active_test_name == "Encoder Test":
                    saved = self.dual_log.last_saved_path
                    self.status.set("Encoder log saved: " + str(saved) if saved else
                                    "Encoder log stopped (no file opened).")
                else:
                    self.status.set("Test paused: " + self.active_test_name)
        elif line.startswith("TEST STREAM STARTED: "):
            if line.partition(": ")[2].strip() == self.active_test_name:
                self.test_stream_running = True
                if self.active_test_name == "MPU Test":
                    self.angle_preview = False
                    self.clear_data()
                self._update_test_controls()
                if self.active_test_name == "Encoder Test":
                    # A Start creates a new take, never appends to the last CSV.
                    self.clear_data()
                    self.metrics.clear()
                    self.series.clear()
                    self.plot_dirty = True
                    self.status.set("Encoder logging started: new timestamped CSV.")
                else:
                    self.status.set("Test resumed: " + self.active_test_name)
        elif line.startswith("BOOT,DEGRADED,"):
            self.mpu_boot_ok = False
            self._update_test_controls()
            self.status.set("SPP OK; STM32 MPU boot degraded. Encoder/IR tests remain available.")
        elif line.startswith("BOOT,READY,"):
            self.mpu_boot_ok = True
            self._update_test_controls()
        elif line.startswith("TEST,MPU,READY,"):
            self.angle_ready = True
            self.mpu_cal_state = 3
            cal = parse_mpu_cal_line(line)
            if cal and cal.get("bias_dps") is not None:
                cal_ms = cal.get("cal_ms") or 0
                prev_dps = cal.get("prev_bias_dps") or 0.0
                std_dps = cal.get("max_std_dps") or 0.0
                mspan_dps = cal.get("mean_span_dps") or 0.0
                retries = cal.get("retries") or 0
                cal_key = (cal_ms, round(cal["bias_dps"], 3), round(prev_dps, 3), retries)
                if not self._replaying and not self._logging_disabled and cal_key != self._last_mpu_cal_key:
                    self._last_mpu_cal_key = cal_key
                    try:
                        record_mpu_cal_event(self.dual_log.root, line, port=self.dual_log.port, host_time=host_time)
                    except OSError:
                        pass
                self.status.set(
                    f"MPU READY ({cal_ms / 1000.0:.2f}s): bias={cal['bias_dps']:+.3f} dps "
                    f"(prev {prev_dps:+.3f}), std={std_dps:.3f}, mean_span={mspan_dps:.3f}, retries={retries}"
                )
        elif line.startswith("TEST,MPU,CALIB_RESTART"):
            self.angle_ready = False
            self.mpu_cal_state = 1
            self.status.set("MPU recalibrating — keep robot completely still (~9 s)...")
        elif line.startswith("TEST,MPU,CALIB_REJECTED"):
            self.status.set(line)
        elif line.startswith("TEST,MPU,CAL,"):
            self.angle_ready = False
            cal = parse_mpu_cal_line(line)
            if cal:
                state = cal.get("state") or 0
                self.mpu_cal_state = state
                samples = cal.get("samples") or 0
                retries = cal.get("retries") or 0
                reason = cal.get("reason") or 0
                if state == 1:
                    self.status.set(f"MPU calibrating: warm-up (keep still, retries={retries})...")
                elif state == 2:
                    self.status.set(f"MPU calibrating: {samples}/4000 samples (retries={retries})...")
                elif state == 4:
                    if not self._replaying and not self._logging_disabled and ("FAILED", retries, reason) != self._last_mpu_cal_key:
                        self._last_mpu_cal_key = ("FAILED", retries, reason)
                        try:
                            record_mpu_cal_event(self.dual_log.root, line, port=self.dual_log.port, host_time=host_time)
                        except OSError:
                            pass
                    self.status.set(f"MPU calibration FAILED (reason={reason}, retries={retries}) — keep still & click Calib MPU")
        elif line == "MPU YAW RESET OK":
            self.angle_sample.clear()  # wait for the next measured sample
            self.angle_last_rx = None
            self.status.set(line)
        elif (line.startswith("ENCODER RESET OK") or
              line.startswith("MPU YAW RESET") or
              line.startswith("IR SCAN RESTARTED")):
            self.status.set(line)
        if category == "data" and (self.active_test_name in ("MPU Test","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU") or (self.active_test_name or "").startswith("Pivot ")):
            # A final invalid frame must not overwrite the last measured pivot angle.
            previous = self.angle_sample.yaw, self.angle_sample.valid, self.angle_sample.age
            if self.angle_sample.consume(line):
                if line.startswith(("PIVOT_CSV,","ONEBOX_CSV,")) and not self.angle_sample.valid and previous[1]:
                    self.angle_sample.yaw, self.angle_sample.valid, self.angle_sample.age = previous
                else:
                    self.angle_last_rx = time.monotonic()
        if category == "data" and not (line.startswith("ENC,") and self.wheel_data.kind == "LIVE") and self.wheel_data.add(line, host_time):
            self.wheel_dirty = True
            if self.active_test_name in ("Multi Box Forward + MPU","Multi Box Forward - Encoder Only"):
                r=self.wheel_data.rows[-1];n=r.get("cells",self.multi_ack or 1);p=max(0,min(n,r.get("cell_progress",0)))
                self.multi_progress.set(f"{p:.2f} / {n} cells | phase {r.get('phase',0):.0f}");self.multi_progress_value.set(100*p/n)
            if self.active_test_name=="1 Box Forward + MPU":
                phase=self.wheel_data.rows[-1].get("phase")
                hold_ready=phase==6 and abs(self.wheel_data.rows[-1].get("angle",999))<=1
                if hold_ready!=getattr(self,"_hold_ready",False):
                    self._hold_ready=hold_ready
                    self._update_test_controls()
        self._append(line, ts, category, host_time=host_time)
        changed = self.maze.apply(line)
        write_res = self.maze_write.on_line(line, self.maze, changed)
        if write_res is not None:
            if write_res.get("clear_draft"):
                self.wall_draft.clear()
                self.wall_base_crc = None
                self._mark_maze()
            if write_res.get("restart_timer"):
                self._arm_wall_save_timer()
            elif write_res["event"] in ("VERIFIED", "FAILED"):
                self._cancel_wall_save_timer()
                if write_res["event"] == "FAILED":
                    self.wall_draft.clear()
                    self.wall_base_crc = None
                    self._mark_maze()
            if write_res.get("query_map"):
                self.reader._enqueue(b"?")
            self.wall_note.set(write_res["message"])
        elif changed and changed.startswith("MAP PASS") and not self.maze_write.busy:
            if self.wall_draft and self.maze.map_crc != self.wall_base_crc:
                self.wall_draft.clear()
                self.wall_base_crc = None
                self.wall_note.set("Bản đồ STM32 đã đổi. Chọn lại các cạnh cần sửa.")
        if line.startswith("MAZE,VALUES,") and self.maze.config and changed and not changed.startswith("MAZE config ignored"):
            cfg=self.maze.config
            self.maze_size.set(str(cfg["size"]))
            for var,k in zip(self.maze_goal,("gx1","gy1","gx2","gy2")):var.set(str(cfg[k]))
            self.maze_end.set(str(cfg["end_mode"]))
            self.maze_speed.set(str(cfg["exp_pps"]))
            self.maze_fast.set(str(cfg["fast_pps"]))
            self.maze_running=kv_fields(line).get("busy")=="1"
            if self.maze_note.get().startswith("Waiting for firmware configuration"):
                self.maze_note.set(f"Config applied: size={cfg['size']}, end_mode={cfg['end_mode']}, base={cfg['exp_pps']}, fast={cfg['fast_pps']} — ready for Start.")
        if changed:
            self.map_status.set(changed)
            self.maze_dirty = True
        values = numeric_fields(line)
        sensor_record = sensor_test_csv(line, host_time=host_time)
        if sensor_record and sensor_record[0] == "ENC":
            values = {"ENC_L": float(sensor_record[2][1]),
                      "ENC_R": float(sensor_record[2][2])}
        if line.startswith("W,"):
            items = line.split(",")
            if len(items) == 10:
                try:
                    nums = [int(x) for x in items[1:]]
                    names = ("ms", "distance_0p1mm", "l0", "r0",
                             "wall_error_norm_1000", "speed_mm_s",
                             "setpoint_mm_s", "pwmL", "pwmR")
                    values = dict(zip(names, map(float, nums)))
                except ValueError:
                    pass
        if values:
            self.metrics.update(values)
            for name, value in values.items():
                self.series[name].append(value)
            self.samples += 1
            self.plot_dirty = True

    def _drain_events(self):
        for _ in range(160):
            try:
                kind, value = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == "line":
                self.handle_line(value)
                if value.strip() == "SPP CONNECTED":
                    self._set_menu_ready(True)
                    self.status.set("SPP CONNECTED: " + self.port_value.get().strip())
            else:
                if kind == "rx_bytes":
                    self.rx_byte_count.set("RX %d bytes" % value)
                    continue
                self.status.set(value)
                if kind == "closed":
                    self._set_menu_ready(False)
                    self.dual_log.close()
                if kind == "warning":
                    self._append("WARNING: " + value, datetime.now().strftime("%H:%M:%S"), "status")

    def poll(self):
        self._drain_events()
        self.root.after(40, self.poll)

    def redraw(self):
        now = time.monotonic()
        if self.dgc_dirty and self.dgc_canvas.winfo_ismapped():self._draw_dgc()
        if self.maze_dirty:
            self.draw_maze()
            self.maze_dirty = False
        if self.plot_dirty and now - self.last_plot > 0.14:
            self.draw_plot()
            self.last_plot = now
            self.plot_dirty = False
        if self.wheel_dirty:
            self.draw_wheels()
            self.wheel_dirty = False
        if self.tabs.select()==str(self.analysis_tab):
            self.analysis_view.draw("1 Box Forward + MPU" if self.active_test_name=="Multi Box Forward + MPU" else "1 Box Forward" if self.active_test_name=="Multi Box Forward - Encoder Only" else self.active_test_name, replay=self.wheel_preview)
        self._draw_sensor_dashboard(now)
        self._draw_angle_panel()
        if self.cal_visible and self.ir_panel.winfo_ismapped():self._draw_calibration_panel()
        self.root.after(150, self.redraw)

    def _sync_cal_panel(self):
        show=self.cal_visible and self.menu_ready and self.active_test_name=="Calibration"
        if show:
            self.ir_canvas.pack_forget()
            if not self.cal_pane.winfo_manager():
                self.cal_pane.pack(fill="both", expand=True)
        else:
            self.cal_pane.pack_forget()
            if not self.ir_canvas.winfo_manager():
                self.ir_canvas.pack(fill="both", expand=True)
        self.cal_again_btn.configure(state="normal" if show else "disabled")
        open_ready = bool(self.menu_ready and self.cal_phase == "WAIT_OPEN")
        self.cal_open_btn.configure(state="normal" if open_ready else "disabled")
        self.cal_hub_open_btn.configure(state="normal" if open_ready else "disabled")

    def request_calibration_open(self):
        if not self.menu_ready or self.cal_phase != "WAIT_OPEN":
            return
        if self.send_menu(b"O"):
            self.cal_note.set("OPEN REQUESTED — giữ xe yên ở vùng trống...")
            self.cal_hub_status.set("Đang gửi lệnh bắt đầu đo OPEN...")
        else:
            self.cal_note.set("Không gửi được lệnh đo OPEN qua SPP")

    def import_lc_from_folder(self):
        if not self.menu_ready or not self.reader:
            messagebox.showwarning("Import LC", "Chưa kết nối SPP với robot.")
            return
        if not (self.cal_hub_active or self.active_test_name == "Calibration"):
            messagebox.showwarning("Import LC", "Hãy vào Mode 1 — Calibration trước khi import LC.")
            return
        default_dir = Path(__file__).resolve().parents[1] / "logs" / "uet_map_calib"
        folder = filedialog.askdirectory(
            title="Chọn thư mục chứa post/, wall_lost/, wall_enter/",
            initialdir=str(default_dir if default_dir.is_dir() else Path.cwd()),
        )
        if not folder:
            return
        base = Path(folder)

        def load_bins(path: Path):
            with path.open("r", encoding="utf-8", errors="replace", newline="") as fp:
                rows = list(csv.DictReader(fp))
            if not rows or "x100" not in rows[0] or "L0" not in rows[0] or "R0" not in rows[0]:
                raise ValueError(f"Thiếu cột x100/L0/R0: {path.name}")
            bins_l, bins_r, seen = [0] * 91, [0] * 91, [False] * 91
            for r in rows:
                b = int(round((float(r["x100"]) / 100.0) / 2.0))
                if 0 <= b <= 90 and not seen[b]:
                    bins_l[b] = int(r["L0"])
                    bins_r[b] = int(r["R0"])
                    seen[b] = True
            if not seen[0] or not seen[90]:
                raise ValueError(f"Sweep chưa đủ quãng đường 0..180 mm: {path.name}")
            for arr in (bins_l, bins_r):
                last = arr[0]
                for i in range(91):
                    if seen[i]:
                        last = arr[i]
                    else:
                        arr[i] = last
            return bins_l, bins_r

        def pick_3(sub: str, optional: bool = False):
            d = base / sub
            if not d.is_dir():
                if optional:
                    return []
                raise ValueError(f"Thiếu thư mục con: {sub}/")
            files = sorted(d.glob("*.csv"))
            good = []
            for f in files:
                try:
                    good.append((f.name, load_bins(f)))
                except ValueError:
                    continue
            if len(good) < 3:
                if optional and len(good) == 0:
                    return []
                raise ValueError(f"{sub}/ cần ít nhất 3 CSV hợp lệ (tìm thấy {len(good)}).")
            return good[-3:]

        def fit_side(data, side: int, has_post: bool):
            start_k = 0 if has_post else 1
            noise, post_min, post_max, wall_min = 0, 4095, 0, 4095
            for k in range(start_k, 3):
                for _name, pair in data[k]:
                    v = pair[side]
                    peak = max(v)
                    if peak >= 4090:
                        raise ValueError("Bão hòa ADC (>=4090)")
                    for i in range(91):
                        if (k == 2 and i <= 10) or (k == 1 and i >= 80) or (k == 0 and (i <= 10 or i >= 80)):
                            noise = max(noise, v[i])
                    if k == 0:
                        post_min, post_max = min(post_min, peak), max(post_max, peak)
                    else:
                        wall_min = min(wall_min, peak)
            if has_post:
                if post_min < noise + 24 or wall_min < post_max + 30:
                    raise ValueError(f"Tách ngưỡng kém (noise={noise}, post={post_min}..{post_max}, wall_min={wall_min})")
                t_fall = noise + (post_min - noise) // 3
                t_post = noise + 2 * (post_min - noise) // 3
                t_wall = post_max + (wall_min - post_max) // 2
            else:
                if wall_min < noise + 60:
                    raise ValueError(f"Tách ngưỡng kém (noise={noise}, wall_min={wall_min})")
                t_fall = noise + (wall_min - noise) // 3
                t_wall = noise + 2 * (wall_min - noise) // 3
                t_post = (t_fall + t_wall) // 2
            t_fall = max(1, t_fall)
            pos = {}
            spreads = {}
            for k in range(start_k, 3):
                vals = []
                for name, pair in data[k]:
                    v = pair[side]
                    state, open_, events, px = 0, 0, 0, None
                    if k == 1 and v[0] <= t_wall:
                        raise ValueError(f"{name}: bắt đầu không có tường")
                    if k != 1 and v[0] >= t_fall:
                        raise ValueError(f"{name}: bắt đầu phải ở vùng trống")
                    if k == 2 and v[90] <= t_wall:
                        raise ValueError(f"{name}: kết thúc không có tường")
                    if k != 2 and v[90] >= t_fall:
                        raise ValueError(f"{name}: kết thúc phải ở vùng trống")
                    for i in range(91):
                        ev = 0
                        if v[i] > t_wall:
                            if state != 2 and open_:
                                ev = 3
                            state = 2
                        elif has_post and v[i] > t_post and state == 0:
                            state = 1
                        if v[i] < t_fall:
                            if state:
                                ev = 2 if state == 2 else 1
                            state = 0
                            open_ = 1
                        if ev:
                            events += 1
                            if ev != k + 1 or i == 0 or events != 1:
                                raise ValueError(f"{name}: phát hiện sự kiện không hợp lệ (ev={ev}, kỳ vọng={k+1})")
                            th = t_wall if ev == 3 else t_fall
                            delta = v[i] - v[i - 1]
                            if delta == 0:
                                raise ValueError(f"{name}: delta=0")
                            px = 2.0 * ((i - 1) + (th - v[i - 1]) / delta)
                    if events != 1 or px is None or not (90.0 <= px <= 165.0):
                        raise ValueError(f"{name}: vị trí cạnh ngoài khoảng 90..165 mm ({px})")
                    vals.append(px)
                svals = sorted(vals)
                pos[k] = svals[1]
                spreads[k] = svals[2] - svals[0]
            return (t_fall, t_post, t_wall,
                    pos[0] if has_post else 0.0, pos[1], pos[2], spreads)

        try:
            post = pick_3("post", optional=True)
            lost = pick_3("wall_lost")
            enter = pick_3("wall_enter")
            has_post = len(post) == 3
            data = {0: post, 1: lost, 2: enter}
            left = fit_side(data, 0, has_post)
            right = fit_side(data, 1, has_post)
        except Exception as exc:
            messagebox.showerror("Import LC thất bại", str(exc))
            return

        values = [
            int(left[0]), int(left[1]), int(left[2]),
            int(round(left[3] * 100)), int(round(left[4] * 100)), int(round(left[5] * 100)),
            int(right[0]), int(right[1]), int(right[2]),
            int(round(right[3] * 100)), int(round(right[4] * 100)), int(round(right[5] * 100)),
        ]
        max_spread = max(*left[6].values(), *right[6].values())
        warn = f"\n⚠ Độ lệch lặp lại tối đa: {max_spread:.1f} mm (> 8 mm)" if max_spread > 8.0 else f"\nĐộ lệch lặp lại tối đa: {max_spread:.1f} mm (OK)"
        msg = (
            f"Nguồn: {base.name} ({'9 sweep' if has_post else '6 sweep, không post'})\n\n"
            f"LEFT : fall={left[0]}, post={left[1]}, wall={left[2]} | "
            f"x_post={left[3]:.2f}, x_lost={left[4]:.2f}, x_enter={left[5]:.2f} mm\n"
            f"RIGHT: fall={right[0]}, post={right[1]}, wall={right[2]} | "
            f"x_post={right[3]:.2f}, x_lost={right[4]:.2f}, x_enter={right[5]:.2f} mm\n"
            f"{warn}\n\nGửi và lưu thẳng vào Flash STM32?"
        )
        if not messagebox.askokcancel("Xác nhận Import LC → Flash", msg):
            return
        if self.reader.send_lc_import(values):
            self.cal_hub_status.set("Đang gửi LC import → Flash STM32...")
        else:
            messagebox.showerror("Import LC", "Không gửi được lệnh import qua SPP.")

    def request_calibration_again(self):
        if (not self.menu_ready or self.active_test_name != "Calibration"):
            return
        self.cal_again_btn.configure(state="disabled")
        self.cal_note.set("RESTART REQUESTED — chờ STM32 xác nhận")
        if not self.send_menu(b"R"):
            self.cal_note.set("Không gửi được lệnh Calibration lại qua SPP")
            self._update_test_controls()

    def _draw_calibration_panel(self):
        c=self.cal_canvas
        c.delete("all")
        w=max(c.winfo_width(),340)
        h=max(c.winfo_height(),170)
        names=("L0","L45","L90","R0","R45","R90")
        current=self.cal_live
        if not self.cal_monitoring and self.cal_rows:
            current=self.cal_rows[-1][2:]
        invalid=self.cal_monitoring and not self.cal_live_valid
        top=47
        bottom=max(top+80,h-48)
        span=bottom-top
        step=(w-38)/6
        status=("END · LIVE ADC" if self.cal_phase=="END" else
                "REVIEW · AUTO SAVE" if self.cal_phase=="REVIEW" else
                "WALL · CAPTURING" if self.cal_phase=="WALL" else
                "OPEN · CAPTURING" if self.cal_phase=="OPEN" else
                "WAIT · MOVE TO OPEN SPACE" if self.cal_phase=="WAIT_OPEN" else "WAITING")
        c.create_text(12,8,anchor="nw",text="6 IR CHANNELS · LIVE ADC (0–4095)",
                      fill="#d9e9f6",font=("Segoe UI",10,"bold"))
        c.create_text(w-12,9,anchor="ne",text=status,
                      fill="#4ee2ad" if self.cal_monitoring else "#f2c66d",
                      font=("Segoe UI",9,"bold"))
        c.create_text(12,26,anchor="nw",
                      text="BLUE = WALL  |  GREY = NO WALL  |  YELLOW = ON threshold; GREY also means uncalibrated",
                      fill="#9babc1",font=("Segoe UI",8))
        for value in (0,1024,2048,3072,4095):
            y=bottom-(value/4095)*span
            c.create_line(30,y,w-8,y,fill="#29384b",dash=(2,5))
            c.create_text(27,y,anchor="e",text=str(value),fill="#8397aa",
                          font=("Consolas",7))
        for i,name in enumerate(names):
            x=34+i*step
            value=int(current[i])
            threshold=self.cal_thresholds.get(i)
            # A failed channel (0,0) is not a valid wall detector.
            if threshold and not (0 <= threshold[0] < threshold[1] <= 4095):
                threshold=None
                self.cal_wall_state[i]=False
            # Thresholds are calculated by firmware only after both labelled
            # placements have completed. Never infer a threshold from one stage.
            if threshold and not invalid:
                off,on=threshold
                if value>=on:self.cal_wall_state[i]=True
                elif value<=off:self.cal_wall_state[i]=False
            if invalid:self.cal_wall_state[i]=False
            detected=bool(threshold and self.cal_wall_state[i] and not invalid)
            color="#2196F3" if detected else "#788696"
            if invalid:
                color="#465364"
            bar_width=max(13,step-14)
            bar_height=value/4095*span
            c.create_rectangle(x+5,bottom-bar_height,x+5+bar_width,bottom,
                               fill=color,outline="")
            if threshold:
                off,on=threshold
                y=bottom-(on/4095)*span
                c.create_line(x+3,y,x+7+bar_width,y,fill="#f6c847",width=2)
            c.create_text(x+5+bar_width/2,bottom+11,text=name,fill="#e9f2ff",
                          font=("Consolas",9,"bold"))
            c.create_text(x+5+bar_width/2,bottom+29,text=str(value),fill=color,
                          font=("Consolas",9))
        if invalid:
            c.create_text(w/2,round((top+bottom)/2),text="IR INVALID · CHECK SCAN",
                          fill="#ffb86c",font=("Segoe UI",12,"bold"))

    def _mark_wheels(self):
        self.wheel_dirty = True

    def _sync_wheel_panel(self):
        self.wheel_dirty = True

    def _sync_angle_panel(self):
        self._sync_sensor_panels()

    def _sync_sensor_panels(self):
        # Firmware resources are authoritative; selected mode additionally
        # prevents stale resource frames from exposing unrelated panels.
        name=self.active_test_name or ""
        expected=({"Calibration":("IR",), "IR Test":("IR",), "Double Wall Forward":("IR",), "Double Wall Calibration":("IR",),
                   "Front Align Calibrate":("IR","ENC"), "Front Align Saved":("IR","ENC"),
                   "Encoder Test":("ENC",), "1 Box Forward":("ENC",), "1 Box Forward + MPU":("MPU","ENC"), "Multi Box Forward + MPU":("MPU","ENC"), "Multi Box Forward - Encoder Only":("ENC",),
                   "MPU Test":("MPU",), "MPU Heading Hold":("MPU","ENC"), "All Sensors Test":("IR","MPU","ENC"),
                   "Motion Turn DIAG":("IR","MPU","ENC")}
                  .get(name, ("IR","MPU","ENC") if name.startswith("Motion Turn ") else ("MPU","ENC") if name.startswith("Pivot ") else ()))
        visible=[k for k in expected if self.menu_ready and self.sensor_mask.get(k)]
        if self.angle_preview and "MPU" not in visible: visible.append("MPU")
        if self.wheel_preview and "ENC" not in visible: visible.append("ENC")
        panels={"IR":self.ir_panel,"MPU":self.angle_pane,"ENC":self.encoder_panel}
        for panel in panels.values(): panel.grid_remove()
        for col in range(3): self.sensor_dashboard.columnconfigure(col,weight=0,uniform="")
        for col,k in enumerate(visible):
            self.sensor_dashboard.columnconfigure(col,weight=2 if k=="ENC" else 1,uniform="")
            panels[k].grid(row=0,column=col,sticky="nsew",padx=3)
        mounted=bool(self.sensor_dashboard.winfo_manager())
        if visible and not mounted:
            self.sensor_dashboard.pack(fill="x", side="bottom", before=self.data_split)
        elif mounted and not visible:
            self.sensor_dashboard.pack_forget()
        self.wheel_dirty=True

    def _sensor_receive(self, line):
        fields = numeric_fields(line)
        tag = line.split(",", 1)[0]
        if line.startswith("TEST,RESOURCES,"):
            new = {k: fields.get(k) == 1 for k in self.sensor_mask}
            for key in ("IR", "MPU", "ENC"):
                if new[key] != self.sensor_mask[key]:
                    self.sensor_live.pop(key, None)
                    if key == "ENC":
                        self.wheel_data.clear()
                    elif key == "MPU":
                        self.angle_sample.clear()
            self.sensor_mask = new
            self._sync_sensor_panels()
            self.wheel_dirty = True
            return
        if line.startswith(("Mode ", "Selected mode ", "Selected test ", "Selected encoder option ",
                            "Selected mpu option ", "Selected Motion Turn option ", "System Test ", "CAL,EXIT",
                            "TEST STREAM STARTED:", "PIVOT,START,", "ONEBOX,START,", "TURN,START,", "DIAG,START,")):
            self.sensor_live.clear()
            self.wheel_data.clear()
            self.angle_sample.clear()
            self.wheel_dirty = True
        now = time.monotonic()
        def put(key, values, valid=True):
            if self.sensor_mask[key]:
                self.sensor_live[key] = (now, valid, values)
        if tag=="DW_IR":
            if all(k in fields for k in ("L0","L45","L90","R0","R45","R90")):put("IR",fields,fields.get("valid")==1)
        if tag=="FA_IR":
            if all(k in fields for k in ("L0","L45","L90","R0","R45","R90")):
                ir_fields=dict(fields)
                if fields.get("on_l",0)>0:
                    ir_fields["on_L90"]=fields["on_l"]
                    ir_fields["wall_L90"]=1 if fields["L90"]>=fields["on_l"] else 0
                if fields.get("on_r",0)>0:
                    ir_fields["on_R90"]=fields["on_r"]
                    ir_fields["wall_R90"]=1 if fields["R90"]>=fields["on_r"] else 0
                put("IR",ir_fields,fields.get("valid")==1)
        if tag in ("IR", "ALL", "CAL_IR", "CAL_LIVE"):
            names = ("L0","L45","L90","R0","R45","R90")
            if all(k in fields for k in names):
                put("IR", fields, tag == "CAL_IR" or fields.get("ir_valid" if tag == "ALL" else "valid") == 1)
        if tag in ("MPU", "ALL", "PIVOT_CSV") or (tag=="ONEBOX_CSV" and fields.get("heading")==1):
            valid = fields.get("mpu_valid" if tag == "ALL" else "valid") == 1
            put("MPU", fields, valid and ("yaw_cd" in fields or "angle_cd" in fields))
            if tag == "ALL" and self.sensor_mask["MPU"]:
                self.angle_sample.valid = valid and "yaw_cd" in fields
                self.angle_sample.yaw = fields.get("yaw_cd", 0)/100 if self.angle_sample.valid else None
                self.angle_sample.age = None
                self.angle_last_rx = now
        if tag == "TURN_CSV":
            valid = fields.get("imu") == 1
            put("MPU", fields, valid and "yaw_cd" in fields)
            self.angle_sample.valid = valid and "yaw_cd" in fields
            self.angle_sample.yaw = fields.get("yaw_cd", 0) / 100.0 if self.angle_sample.valid else None
            self.angle_sample.age = None
            if self.angle_sample.valid:
                self.angle_last_rx = now
            enc_fields = dict(fields)
            if "dl" in enc_fields: enc_fields["left"] = enc_fields["dl"]
            if "dr" in enc_fields: enc_fields["right"] = enc_fields["dr"]
            put("ENC", enc_fields, "sp_l" in fields and "sp_r" in fields)
        if tag == "TURN_OBS":
            obs = decode_turn_observations(line)
            if obs is not None:
                ir = {name.upper(): obs[name] for name in ("l0", "l45", "l90", "r0", "r45", "r90")}
                put("IR", ir, obs["ir"] == 1)
        if tag in ("ENC_LIVE", "ONEBOX_CSV", "PIVOT_CSV"):
            put("ENC", fields, "left" in fields and "right" in fields)
            if tag == "ENC_LIVE" and self.sensor_mask["ENC"] and self.active_test_name not in ("Double Wall Forward","Double Wall Calibration","Front Align Calibrate","Front Align Saved","1 Box Forward","1 Box Forward + MPU","MPU Heading Hold","Multi Box Forward + MPU","Multi Box Forward - Encoder Only") and not (self.active_test_name or "").startswith(("Pivot ", "Motion Turn ")):
                if self.wheel_data.add_live(fields, now):
                    self.wheel_dirty = True
        elif tag == "FA_CSV":
            previous = self.sensor_live.get("ENC")
            extra = dict(previous[2]) if previous and now-previous[0]<.3 else {}
            for k in ("ref_l","ref_r","pwm_l","pwm_r"):
                if k in fields: extra[k] = fields[k]
            if "sp_l" in fields: extra["speed_l"] = fields["sp_l"]
            if "sp_r" in fields: extra["speed_r"] = fields["sp_r"]
            put("ENC", extra, "sp_l" in fields and "sp_r" in fields)
        elif tag == "ENC":
            record = sensor_test_csv(line)
            if record:
                previous = self.sensor_live.get("ENC")
                extra = dict(previous[2]) if previous and now-previous[0]<.3 else {}
                extra.update(left=int(record[2][1]), right=int(record[2][2]))
                put("ENC", extra)
        elif tag == "ALL":
            previous = self.sensor_live.get("ENC")
            extra = dict(previous[2]) if previous and now-previous[0]<.3 else {}
            extra.update(left=fields.get("enc_l"), right=fields.get("enc_r"))
            put("ENC", extra, "enc_l" in fields and "enc_r" in fields)

    def _sensor_state(self, key, now):
        if not self.sensor_mask[key]:
            return "DISABLED", {}
        item = self.sensor_live.get(key)
        if item is None:
            return "WAITING", {}
        when, valid, fields = item
        if now-when > 1.5:
            return "STALE", fields
        return ("ACTIVE" if valid else "INVALID"), fields

    def _draw_sensor_dashboard(self, now):
        state, fields = self._sensor_state("IR", now)
        if not self.cal_visible and self.ir_panel.winfo_ismapped():
            c=self.ir_canvas
            c.delete("all")
            w,h=c.winfo_width(),c.winfo_height()
            if w>=100 and h>=90:
                c.create_text(8,8,anchor="nw",text="IR "+state,fill="#a5c5df")
                if state != "ACTIVE":
                    c.create_text(w/2,h/2,text=state,fill="#91a3b5")
                else:
                    bottom=h-35
                    for v in (0,1024,2048,3072,4095):
                        y=bottom-v/4095*(bottom-30)
                        c.create_line(30,y,w-5,y,fill="#405063")
                        c.create_text(27,y,text=str(v),anchor="e",fill="#abc0d0",font=("Consolas",7))
                    step=(w-35)/6
                    for i,k in enumerate(("L0","L45","L90","R0","R45","R90")):
                        v=int(fields[k]); x=30+(i+.5)*step
                        y=bottom-max(0,min(4095,v))/4095*(bottom-30)
                        threshold=fields.get("on_"+k)
                        color=("#2196F3" if fields.get("wall_"+k)==1 else "#788696") if threshold is not None else "#58c9ff"
                        c.create_rectangle(x-step*.32,y,x+step*.32,bottom,fill=color,outline="")
                        if threshold is not None and 0<threshold<=4095:
                            ty=bottom-threshold/4095*(bottom-30);c.create_line(x-step*.36,ty,x+step*.36,ty,fill="#f6c847",width=2)
                        c.create_text(x,bottom+9,text=k,fill="#d5e2ef",font=("Consolas",8))
                        c.create_text(x,bottom+23,text=str(v),fill="#d5e2ef",font=("Consolas",8))
        state,f=self._sensor_state("ENC",now)
        def val(k):
            return str(int(f[k])) if f.get(k) is not None else "--"
        phase={1:"ACC",2:"CRUISE",3:"DEC",4:"SETTLE",5:"END"}.get(f.get("phase"),"--")
        self.encoder_summary.configure(text=(
            f"ENC {state} | L {val('left')} / R {val('right')}\n"
            f"PPS {val('speed_l')}/{val('speed_r')} | PWM {val('pwm_l')}/{val('pwm_r')}\n"
            f"Sync {val('sync')} | Rem {val('remain')} | {phase}"))
        if state=="DISABLED" and not self.wheel_preview:
            for c in self.wheel_canvases:
                c.delete("all")
                c.create_text(c.winfo_width()/2,c.winfo_height()/2,text="DISABLED",fill="#91a3b5")

    def _draw_angle_panel(self):
        if not self.angle_pane.winfo_ismapped():
            return
        now = time.monotonic()
        if self.angle_preview:
            state="REPLAY"
        elif not self.sensor_mask["MPU"]:
            self.angle_sample.clear()
            state="DISABLED"
        elif not self.test_stream_running:
            if self.angle_sample.valid:
                state = "PAUSED"
            elif self.angle_ready:
                state = "READY — START"
            elif self.mpu_cal_state == 4:
                state = "CAL FAILED — RETRY"
            elif self.mpu_cal_state in (1, 2):
                state = "CALIBRATING..."
            else:
                state = "WAIT FOR MPU"
        elif self.angle_last_rx is None or now-self.angle_last_rx>.5:
            state="NO FRESH TELEMETRY"
        else:
            state="LIVE" if self.angle_sample.valid else "INVALID SAMPLE"
        draw_angle(self.angle_canvas, self.angle_sample, state)

    def draw_wheels(self):
        rows = list(self.wheel_data.rows)
        colors = {"ref":"#ffcf65", "speed":"#58c9ff", "error":"#ff8181",
                  "pwm":"#71dfa1", "count":"#c5a1ff"}
        keys = [k for k, var in self.wheel_checks.items() if var.get()]
        for c, side in zip(self.wheel_canvases, ("L", "R")):
            c.delete("all")
            w, h = c.winfo_width(), c.winfo_height()
            if w < 100 or h < 90:
                continue
            if not rows:
                c.create_text(w/2,h/2,text="Waiting for encoder data",fill="#91a3b5")
                continue
            labels = {"ref": "REF_"+side+"_PPS", "speed":"SPEED_"+side+"_PPS",
                      "error":"ERR_"+side+"_PPS", "pwm":"PWM_"+side,
                      "count":"ENC_"+side}
            groups = [(unit, [k for k in ks if k in keys and
                        any(row.get(k+"_"+side) is not None for row in rows)])
                      for unit, ks in (("PPS", ("ref","speed","error")),
                                       ("PWM ‰", ("pwm",)), ("count", ("count",)))]
            groups = [(unit,ks) for unit,ks in groups if ks]
            if not groups:
                c.create_text(w/2,h/2,text="No selected signals available",fill="#91a3b5")
                continue
            t0, t1 = rows[0]["t"], rows[-1]["t"]
            span = max(0.05, t1-t0)
            x0, x1 = 46, w-8
            band = (h-24)/len(groups)
            for index,(unit,ks) in enumerate(groups):
                top, bottom = index*band+24, (index+1)*band-4
                vals = [row[k+"_"+s] for row in rows for k in ks for s in ("L","R")
                        if row.get(k+"_"+s) is not None]
                lo, hi = min(0,min(vals)), max(0,max(vals))
                if hi==lo: hi=lo+1
                if unit=="PWM ‰": hi=max(200,hi)
                if unit=="PPS": hi=max(1100,hi)
                c.create_text(3,top-15,text=unit,anchor="nw",fill="#abc0d0",font=("Consolas",8))
                c.create_rectangle(x0,top,x1,bottom,outline="#405063")
                for frac in (0,0.5,1):
                    y=bottom-frac*(bottom-top)
                    c.create_line(x0,y,x1,y,fill="#273747",dash=(2,4))
                    c.create_text(x0-3,y,text="%.0f"%(lo+frac*(hi-lo)),anchor="e",fill="#abc0d0",font=("Consolas",8))
                for k in ks:
                    coords=[]
                    last=None
                    for row in rows:
                        v=row.get(k+"_"+side)
                        if v is None:
                            if len(coords)>=4: c.create_line(*coords,fill=colors[k],width=2)
                            coords=[]
                            continue
                        x=x0+(row["t"]-t0)/span*(x1-x0)
                        y=bottom-(v-lo)/(hi-lo)*(bottom-top)
                        coords.extend((x,y))
                        last=v
                    if len(coords)>=4: c.create_line(*coords,fill=colors[k],width=2,dash=(4,3) if k=="ref" else ())
                    elif len(coords)==2: c.create_oval(coords[0]-2,coords[1]-2,coords[0]+2,coords[1]+2,fill=colors[k],outline="")
                # Compact color legend, with full signal names available in the CSV.
                c.create_text(x0,top-3,text=" / ".join(k.upper() for k in ks),anchor="sw",fill="#c6d6e4",font=("Consolas",8))
            c.create_text(x0,h-8,text=f"{t0:.2f}s",anchor="w",fill="#abc0d0",font=("Consolas",8))
            c.create_text(x1,h-8,text=f"{t1:.2f}s",anchor="e",fill="#abc0d0",font=("Consolas",8))

    def _mark_maze(self):
        self.maze_dirty = True

    def _mark_plot(self):
        self.plot_dirty = True

    def reset_map(self):
        if self._maze_write_busy():
            self.wall_note.set("Đang ghi hoặc xác minh Flash bản đồ. Chờ hoàn tất trước khi đặt lại hiển thị.")
            return
        if self.wall_draft:
            self.wall_note.set("Lưu hoặc bỏ bản nháp tường trước khi đặt lại hiển thị.")
            return
        self.maze = MazeState()
        self.map_status.set(self.maze.status)
        self.maze_dirty = True

    def draw_maze(self):
        c, m = self.map_canvas, self.maze
        c.delete("all")
        width, height = c.winfo_width(), c.winfo_height()
        side = min(width - 40, height - 40)
        if side <= 20:
            return
        step = side / m.n
        sx = (width - side) / 2
        sy = (height - side) / 2
        a,b,d,e = m.goal_rect or m._center_goal(m.n)
        try:
            draft=tuple(int(v.get()) for v in self.maze_goal)
        except ValueError: draft=None
        for y in range(m.n):
            for x in range(m.n):
                left = sx + x * step
                top = sy + (m.n - y - 1) * step
                fill = ("#24462e" if a<=x<=d and b<=y<=e
                        else "#1c3a43" if (x, y) in m.visited else "#151e2a")
                c.create_rectangle(left, top, left + step, top + step,
                                   fill=fill, outline="#2b3542", width=1)
                if draft and draft!=(a,b,d,e) and draft[0]<=x<=draft[2] and draft[1]<=y<=draft[3]:
                    c.create_rectangle(left+2,top+2,left+step-2,top+step-2,outline="#ffb65c",dash=(3,2))
                if x==0 and y==0:
                    c.create_text(left+step/2,top+step/2,text="S",fill="#b7d8f3")
                w = m.walls[y][x]
                line = {"fill": "#ff6767", "width": max(2, int(step / 8))}
                if w & 1:
                    c.create_line(left, top, left + step, top, **line)
                if w & 2:
                    c.create_line(left + step, top, left + step, top + step, **line)
                if w & 4:
                    c.create_line(left, top + step, left + step, top + step, **line)
                if w & 8:
                    c.create_line(left, top, left, top + step, **line)
        if self.wall_base_crc == m.map_crc:
            for (x, y, d), wall in self.wall_draft.items():
                left = sx + x * step
                top = sy + (m.n - y - 1) * step
                edge = (left, top, left + step, top) if d == 0 else (
                    left + step, top, left + step, top + step)
                if wall:
                    c.create_line(*edge, fill="#ffc86a", width=max(3, int(step / 7)))
                else:
                    c.create_line(*edge, fill="#2b3542", width=max(3, int(step / 7)))
                    c.create_line(*edge, fill="#51d0be", width=2, dash=(4,2))
        x, y = sx + (m.x + 0.5) * step, sy + (m.n - m.y - 0.5) * step
        r = max(4, step * 0.27)
        c.create_oval(x - r, y - r, x + r, y + r,
                      fill="#45a5ff", outline="#bbdfff", width=2)
        dx, dy = ((0, -1), (1, 0), (0, 1), (-1, 0))[m.direction]
        c.create_line(x, y, x + dx * r * 1.3, y + dy * r * 1.3,
                      fill="white", width=2, arrow="last")
        c.create_text(8, 7, text="(%d,%d) %s · %d×%d" %
                      (m.x, m.y, "NESW"[m.direction], m.n, m.n),
                      anchor="nw", fill="#c6d6e4", font=("Consolas", 10))

    def draw_plot(self):
        keys = sorted(self.series)
        options = keys or ["l0", "r0"]
        self.a_box.configure(values=options)
        self.b_box.configure(values=options)
        c = self.plot_canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 100 or h < 80:
            return
        pad_left, pad_right, pad_top, pad_bottom = 75, 30, 20, 35
        c.create_rectangle(pad_left, pad_top, w - pad_right, h - pad_bottom,
                           outline="#506173", width=1)
        selected = [self.plot_a.get(), self.plot_b.get()]
        streams = [list(self.series.get(key, ())) for key in selected]
        all_values = [v for stream in streams for v in stream]
        if not all_values:
            c.create_text(w / 2, h / 2, text="Awaiting numeric telemetry",
                          fill="#91a3b5")
            return
        lo, hi = min(all_values), max(all_values)
        if hi == lo:
            lo -= 1.0
            hi += 1.0
        for i in range(5):
            yy = pad_top + (h - pad_top - pad_bottom) * i / 4
            c.create_line(pad_left, yy, w - pad_right, yy,
                          fill="#273747", dash=(2, 5))
            c.create_text(pad_left - 9, yy, text="%.2f" % (hi - (hi-lo)*i/4),
                          anchor="e", fill="#abc0d0", font=("Consolas", 9))
        for i, (key, stream) in enumerate(zip(selected, streams)):
            if not stream:
                continue
            coords = []
            for j, value in enumerate(stream):
                xx = pad_left + (w - pad_left - pad_right) * (
                    j / max(1, len(stream) - 1))
                yy = pad_top + (h - pad_top - pad_bottom) * (hi - value) / (hi - lo)
                coords.extend((xx, yy))
            if len(coords) > 2:
                c.create_line(*coords, fill=PLOT_COLORS[i], width=2)
            c.create_text(pad_left + i * 230, h - 12,
                          text="%s = %.3f" % (key, stream[-1]), anchor="w",
                          fill=PLOT_COLORS[i], font=("Consolas", 10))

        for item in self.metric_table.get_children():
            self.metric_table.delete(item)
        for name in sorted(self.metrics):
            self.metric_table.insert("", "end", values=(name, "%.5g" % self.metrics[name]))

    @staticmethod
    def _clear_log(widget):
        widget.configure(state="normal")
        widget.delete("1.0", "end")
        widget.configure(state="disabled")

    def clear_data(self):
        self.angle_sample.clear()
        self.angle_last_rx = None
        self.wheel_data.clear()
        if hasattr(self,"analysis_view"): self.analysis_view.reset()
        self.wheel_dirty = True
        self._clear_log(self.data_text)
        self.active_data_stream = None

    def clear_status(self):
        self._clear_log(self.status_text)

    def clear_view(self):
        self.clear_data()
        self.clear_status()

    def open_logs_folder(self):
        """Show the per-test auto-save directory (no duplicate raw log)."""
        root = self.dual_log.root
        root.mkdir(parents=True, exist_ok=True)
        try:
            if hasattr(os, "startfile"):
                os.startfile(str(root))
            else:
                self.status.set("Log directory: " + str(root))
        except OSError as exc:
            self.status.set("Cannot open log directory: " + str(exc))

    def open_log(self):
        """Replay new sensor CSV or older line-oriented logs to the left view.

        Playback never feeds the automatic logger and never duplicates files.
        """
        path = filedialog.askopenfilename(
            title="Replay Continuous data CSV or historical SPP log",
            filetypes=[("Sensor CSV", "*.csv"), ("Historical log", "*.log *.txt"),
                       ("All files", "*.*")])
        if not path:
            return
        if self.test_stream_running or self.onebox_start_pending:
            messagebox.showwarning("Replay", "Stop the live test before replaying CSV.")
            return
        path = Path(path)
        if path.name.endswith(".observations.csv"):
            path = path.with_name(path.name.removesuffix(".observations.csv") + ".csv")
        self.wheel_preview = False
        self.angle_preview = False
        self.clear_data()
        count = 0
        try:
            if path.suffix.lower() == ".csv":
                with open(path, "r", encoding="utf-8-sig", newline="") as file:
                    reader = csv.DictReader(file)
                    columns = set(reader.fieldnames or [])
                    turn_obs = {}
                    if set(TURN_KEYS) <= columns:
                        mode = "TURN"
                        self.wheel_data.clear()
                        obs_path = path.with_suffix(".observations.csv")
                        if obs_path.is_file():
                            with obs_path.open("r", encoding="utf-8-sig", newline="") as observations:
                                obs_reader = csv.DictReader(observations)
                                if set(TURN_OBS_KEYS) <= set(obs_reader.fieldnames or []):
                                    turn_obs = {row["ms"]: row for row in obs_reader}
                    elif {"angle_deg","target_deg","yaw_deg","ENC_L","ENC_R"} <= columns:
                        mode = "PIVOT"
                    elif {"timestamp", "t_ms", "ENC_L", "ENC_R",
                            "PWM_L", "PWM_R"} <= columns:
                        mode = "ONEBOX"
                    elif {"timestamp", "ENC_L", "ENC_R", "ir_valid",
                            "mpu_valid", "L0", "R0"} <= columns:
                        mode = "ALL"
                    elif {"timestamp", "ENC_L", "ENC_R"} <= columns:
                        mode = "ENC"
                    elif {"valid", "L0", "L45", "L90", "R0", "R45", "R90"} <= columns:
                        mode = "IR"
                    elif {"valid", "yaw_deg"} <= columns or {"valid", "yaw_cd", "gz_cd"} <= columns:
                        mode = "MPU"
                    else:
                        messagebox.showerror(
                            "Replay CSV", "Not a recognized System Test CSV.")
                        return
                    self.data_filter.set("All")
                    self.clear_data()
                    for row in reader:
                        try:
                            if mode == "TURN":
                                line = "TURN_CSV," + ",".join(f"{key}={int(row[key])}" for key in TURN_KEYS)
                            elif mode == "PIVOT":
                                keys=("mcu_ms","valid","age_us","target_deg","ENC_L","ENC_R","PWM_L","PWM_R","REF_L_PPS","REF_R_PPS","SPEED_L_PPS","SPEED_R_PPS")
                                names=("ms","valid","age_us","target","left","right","pwm_l","pwm_r","ref_l","ref_r","speed_l","speed_r")
                                line="PIVOT_CSV,"+",".join(f"{k}={int(row[col])}" for k,col in zip(names,keys))
                                for k,col in (("yaw_cd","yaw_deg"),("angle_cd","angle_deg"),("gz_cd","gz_dps")):
                                    line+=f",{k}={round(float(row[col])*100) if row.get(col) else 0}"
                            elif mode == "ONEBOX":
                                line = ("ONEBOX_CSV,ms=%d,left=%d,right=%d,"
                                        "pwm_l=%d,pwm_r=%d" %
                                        (int(row["t_ms"]), int(row["ENC_L"]),
                                         int(row["ENC_R"]), int(row["PWM_L"]),
                                         int(row["PWM_R"])))
                                if "angle_deg" in columns and "valid" in columns:
                                    line+=f",heading=1,valid={int(row['valid'])},age_us={int(row['age_us'])},angle_cd={round(float(row.get('angle_deg') or 0)*100)},gz_cd={round(float(row.get('gz_dps') or 0)*100)}"
                                speed_cols = ("REF_L_PPS", "REF_R_PPS", "SPEED_L_PPS", "SPEED_R_PPS")
                                if all(row.get(key) not in (None, "") for key in speed_cols):
                                    line += "," + ",".join(f"{key}={int(row[col])}" for key, col in zip(("ref_l", "ref_r", "speed_l", "speed_r"), speed_cols))
                            elif mode == "ALL":
                                keys = ("ir_valid", "L0", "L45", "L90",
                                        "R0", "R45", "R90", "mpu_valid",
                                        "yaw_cd", "gz_cd")
                                line = ("ALL,enc_l=%d,enc_r=%d," %
                                        (int(row["ENC_L"]), int(row["ENC_R"])))
                                line += ",".join(f"{key}={int(row[key])}" for key in keys)
                            elif mode == "ENC":
                                line = f"ENC,{int(row['ENC_L'])},{int(row['ENC_R'])}"
                            elif mode == "IR":
                                keys = ("valid", "L0", "L45", "L90", "R0", "R45", "R90")
                                line = "IR," + ",".join(f"{key}={int(row[key])}" for key in keys)
                            else:
                                line = f"MPU,valid={int(row['valid'])}"
                                for key, col in (("ms", "mcu_ms"), ("age_us", "age_us")):
                                    if row.get(col):
                                        line += f",{key}={int(row[col])}"
                                if row["valid"] == "1":
                                    if "yaw_deg" in row:
                                        line += f",yaw_cd={round(float(row['yaw_deg'])*100)}"
                                    else:
                                        line += (f",yaw_cd={int(row['yaw_cd'])},"
                                                 f"gz_cd={int(row['gz_cd'])}")
                            if mode in ("ONEBOX","PIVOT"):
                                extra=("DELTA_L","DELTA_R","SYNC_ERROR","ANGLE_ERROR_CD" if mode=="PIVOT" else "REMAIN_COUNTS","PHASE")
                                if all(row.get(k) not in (None,"") for k in extra):
                                    line+=","+",".join(f"{key}={int(row[k])}" for key,k in zip(("dl","dr","sync","remain","phase"),extra))
                            if mode=="ONEBOX" and row.get("TARGET_CELLS"):
                                line+=f",cells={int(row['TARGET_CELLS'])},base={int(row['BASE_REF_PPS'])},yaw_ref_cd={round(float(row['YAW_REF'])*100)},yaw_cd={round(float(row.get('YAW_ACTUAL') or 0)*100)}"
                            if mode in ("ONEBOX","PIVOT"):
                                for k,col in (("p","PD_P"),("d","PD_D"),("u","PD_OUT"),("hold","hold_only")):
                                    if row.get(col) not in (None,""): line+=f",{k}={int(row[col])}"
                            if mode=="MPU" and row.get("gz_dps") not in (None,""):
                                line+=f",gz_cd={round(float(row['gz_dps'])*100)}"
                            timestamp = row.get("timestamp") or datetime.now().isoformat(
                                timespec="milliseconds")
                            if (mode in ("MPU","PIVOT") or "heading=1" in line) and self.angle_sample.consume(line):
                                self.angle_preview = True
                            if self.wheel_data.add(line, timestamp):
                                self.wheel_preview = True
                                self.wheel_dirty = True
                                if mode == "TURN" and (obs := turn_obs.get(row["ms"])):
                                    observed = "TURN_OBS," + ",".join(f"{key}={obs[key]}" for key in TURN_OBS_KEYS)
                                    self.wheel_data.add(observed, timestamp)
                            self._append(line, timestamp[11:23], "data", host_time=timestamp)
                            count += 1
                        except (ValueError, TypeError, KeyError):
                            continue
            else:
                with open(path, "r", encoding="utf-8", errors="replace") as file:
                    for raw in file:
                        text = raw.strip()
                        if len(text) > 24 and text[4:5] == "-" and text[10:11] == "T":
                            text = text.split(" ", 1)[-1]
                        if text:
                            self._append(text, datetime.now().strftime("%H:%M:%S.%f")[:-3])
                            count += 1
        except OSError as exc:
            messagebox.showerror("Replay", str(exc))
            return
        self._sync_wheel_panel()
        self._sync_angle_panel()
        if self.wheel_preview: self.tabs.select(self.analysis_tab)
        self.status.set("Replayed %d rows from %s (not saved)" %
                        (count, path.name))

    def quit(self):
        self.reader.close()
        self.dual_log.close()
        self.root.destroy()


def main():
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--port", default=PREFERRED_PORT,
                     help="Windows outgoing SPP COM; auto-select only when unambiguous")
    args = arg.parse_args()
    root = tk.Tk()
    Dashboard(root, args.port)
    root.mainloop()


if __name__ == "__main__":
    main()
