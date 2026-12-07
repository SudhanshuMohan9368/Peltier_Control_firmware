#!/usr/bin/env python3
"""
Peltier Controller test/tuning GUI - version 2 (firmware 2.2.0+, Beluga 0x6Ax IDs).

The original peltier_gui.py is unchanged and still talks to firmware 2.1.0
(IDs 0x701/0x711/0x721). Use this one for firmware 2.2.0+.

Talks to the RP2040 firmware over either transport (pick one in the top bar):

  * Serial - plain text commands at 115200 baud (src/serial_cmd.cpp). Full
    feature set: PID/band tuning, autotune, save/config, live PWM + state.
  * CAN    - 500 kbps frames via python-can (src/can_bus.cpp), protocol v2:
    requests on the unit ID (0x6A1), ACK on ID+0x10 (0x6B1), PROCESSED /
    TARGET_REACHED events / heartbeat on ID+0x20 (0x6C1). The same buttons
    are translated to CAN commands (run/heat/stop/temp/fan/invert/hold mode/
    CAN ID/version/reached band) and the status is polled once a second. PID
    tuning, autotune, save and config only exist on serial.

Plots the live temperature stream and can log every sample to CSV.

Usage:
    pip install -r requirements.txt
    python peltier_gui.py
"""

import csv
import math
import queue
import re
import threading
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from tkinter import filedialog, messagebox, ttk

import serial
import serial.tools.list_ports
try:
    import can
except ImportError:          # CAN transport simply becomes unavailable
    can = None
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

BAUD = 115200
HISTORY_SECONDS = 600          # how much graph history to keep in memory
GRAPH_REFRESH_MS = 500
POLL_QUEUE_MS = 50
MAX_CONSOLE_LINES = 2000

# ---- CAN protocol (mirrors include/config.h / COMMANDS.md) ----
CAN_BITRATE = 500000
# GUI2: Beluga production IDs (firmware 2.2.0, include/can_protocol.h)
CAN_ID_DEFAULT = 0x6A1
CAN_ID_BROADCAST = 0x6A0
CAN_UNIT_ID_MIN, CAN_UNIT_ID_MAX = 0x6A1, 0x6A4
LEGACY_UNIT_IDS = range(0x701, 0x710)   # firmware 2.1.0 IDs (use peltier_gui.py)
# Device ID dropdown: the Beluga boards first (config.py PELTIER_0 / PELTIER_1).
CAN_ID_CHOICES = [
    "0x6A1  Peltier 0",
    "0x6A2  Peltier 1",
    "0x6A3",
    "0x6A4",
    "0x6A0  discovery",
]


def parse_dev_id(text: str) -> int:
    """'0x6A2  Peltier 1' or '0x6A2' -> 0x6A2 (ValueError if empty / not a number)."""
    parts = text.strip().split()
    if not parts:
        raise ValueError("Device ID is empty")
    return int(parts[0], 0)
CAN_ACK_OFFSET, CAN_RSP_OFFSET = 0x10, 0x20
CAN_PROTOCOL_VERSION = 2
CAN_INTERFACES = ["slcan", "pcan", "socketcan", "gs_usb", "kvaser", "vector", "virtual"]
CAN_TX_GAP_S = 0.02            # firmware queues 16 requests; a small gap is just politeness
CAN_POLL_S = 1.0
CAN_SILENCE_WARN_S = 5.0

CMD_HOT_SIDE = 0x0200
CMD_COOL_SIDE = 0x0201
CMD_SET_TEMPERATURE = 0x01FE
CMD_FAN_ON = 0x01FD
CMD_FAN_OFF = 0x01FC
CMD_PELTIER_OFF = 0x01FB
CMD_READ_TEMPERATURE = 0x01FA
CMD_READ_BOARD_TEMP = 0x01F9
CMD_SET_CAN_ID = 0x01F8
CMD_SET_POLARITY = 0x01F7
CMD_SET_HOLD_MODE = 0x01F6
CMD_SET_HEARTBEAT = 0x01F5
CMD_READ_VERSION = 0x01F4
CMD_READ_STATUS = 0x01F3
CMD_SET_REACHED_BAND = 0x01F2
EVT_TARGET_REACHED = 0x0300
MSG_REQUEST, MSG_ACK, MSG_PROCESSED, MSG_HEARTBEAT, MSG_EVENT = 0, 1, 2, 3, 4
RESULT_ERROR, RESULT_INVALID = 0xEE, 0xFF

# READ_STATUS / heartbeat status block: [3]=state [4]=flags [5]=runId [6]=target [7]=temp
STATE_NAMES = {0: "IDLE", 1: "RAMP", 2: "PID", 3: "BANG", 4: "AUTO", 5: "MAN"}
FLAG_REACHED, FLAG_IN_BAND, FLAG_HEAT, FLAG_FAN_ON, FLAG_FAN_MANUAL = 0x01, 0x02, 0x04, 0x08, 0x10

CMD_NAMES = {
    CMD_HOT_SIDE: "HOT_SIDE", CMD_COOL_SIDE: "COOL_SIDE",
    CMD_SET_TEMPERATURE: "SET_TEMPERATURE", CMD_FAN_ON: "FAN_ON",
    CMD_FAN_OFF: "FAN_OFF", CMD_PELTIER_OFF: "PELTIER_OFF",
    CMD_READ_TEMPERATURE: "READ_TEMPERATURE", CMD_READ_BOARD_TEMP: "READ_BOARD_TEMP",
    CMD_SET_CAN_ID: "SET_CAN_ID", CMD_SET_POLARITY: "SET_POLARITY",
    CMD_SET_HOLD_MODE: "SET_HOLD_MODE", CMD_SET_HEARTBEAT: "SET_HEARTBEAT",
    CMD_READ_VERSION: "READ_VERSION", CMD_READ_STATUS: "READ_STATUS",
    CMD_SET_REACHED_BAND: "SET_REACHED_BAND", EVT_TARGET_REACHED: "TARGET_REACHED",
}

# "[BANG|COOL] PWM:0 P:23.4C B:25.1C T:20.0C Fan:ON"
STATUS_RE = re.compile(
    r"\[(\w+)\|(\w+)\]\s+PWM:(-?\d+)\s+P:(-?[\d.]+)C\s+B:(-?[\d.]+)C\s+"
    r"T:(--|-?[\d.]+)C\s+Fan:(ON|OFF)"
)
# "PID: Kp=30.000 Ki=1.000 Kd=0.000" (boot banner + 'config' command)
GAINS_RE = re.compile(r"PID:\s*Kp=(-?[\d.]+)\s*Ki=(-?[\d.]+)\s*Kd=(-?[\d.]+)")
# "New PID gains -> Kp=... Ki=... Kd=..." (autotune result)
AUTOTUNE_GAINS_RE = re.compile(
    r"New PID gains -> Kp=(-?[\d.]+)\s*Ki=(-?[\d.]+)\s*Kd=(-?[\d.]+)"
)
# "TARGET REACHED run=3 T=5.9C target=4.0C" (serial, firmware 2.1+)
REACHED_RE = re.compile(r"TARGET REACHED run=(\d+)")
# "status" reply: "... Run=3 Reached=YES InBand=NO"
REACHED_STATUS_RE = re.compile(r"Reached=(YES|NO)")
# "Hysteresis band=1.00C  Adaptive tuning=ON"
BAND_RE = re.compile(r"Hysteresis band=(-?[\d.]+)C")
# "Adaptive: hysteresis band 1.00C -> 1.10C (...)"
BAND_ADAPT_RE = re.compile(r"hysteresis band -?[\d.]+C -> (-?[\d.]+)C")


class SerialWorker:
    """Owns the serial port. Reads on a background thread, writes are
    called directly from the GUI thread (pyserial handles that fine)."""

    def __init__(self, line_queue):
        self.ser = None
        self.line_queue = line_queue
        self._stop = threading.Event()
        self._thread = None

    def connect(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=1)
        self._stop.clear()
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def disconnect(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2)
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.ser = None

    def is_connected(self):
        return self.ser is not None and self.ser.is_open

    def send(self, text):
        if not self.is_connected():
            return
        self.ser.write((text.strip() + "\n").encode("utf-8"))

    def _read_loop(self):
        while not self._stop.is_set():
            try:
                raw = self.ser.readline()
            except serial.SerialException as exc:
                self.line_queue.put(("__error__", str(exc)))
                return
            if not raw:
                continue
            try:
                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
            except Exception:
                continue
            if line:
                self.line_queue.put(("line", line))


class CanWorker:
    """Same interface as SerialWorker, but speaks the firmware's CAN protocol.

    The GUI keeps sending the serial-style text commands ("run 20", "stop",
    ...); send() translates the ones that exist on CAN into frames. A poll
    thread asks for READ_STATUS (state, mode, fan, target, reached, Peltier
    temp) and READ_BOARD_TEMP once a second and pushes a synthesized status
    sample onto the queue. TARGET_REACHED events are shown as they arrive.
    PWM is not exposed over CAN.
    """

    def __init__(self, line_queue):
        self.bus = None
        self.line_queue = line_queue
        self.dev_id = CAN_ID_DEFAULT
        self._stop = threading.Event()
        self._poll_now = threading.Event()
        self._threads = []
        self._tx_lock = threading.Lock()
        self._last_tx = 0.0
        self._last_rx = 0.0
        self._warned_silent = False
        self._pending_new_id = None
        self._warned_v1 = False
        self._reset_state()

    def _reset_state(self):
        self.temp_p = float("nan")
        self.temp_b = float("nan")
        self.state, self.mode, self.target, self.fan = "?", "-", "--", "-"
        self.reached = "-"

    def _reply_ids(self):
        """(ACK ids, response ids) this GUI listens to: the unit's and the discovery ID's."""
        acks = {self.dev_id + CAN_ACK_OFFSET, CAN_ID_BROADCAST + CAN_ACK_OFFSET}
        rsps = {self.dev_id + CAN_RSP_OFFSET, CAN_ID_BROADCAST + CAN_RSP_OFFSET}
        return acks, rsps

    def connect(self, interface, channel, bitrate, dev_id):
        if can is None:
            raise RuntimeError("python-can is not installed (pip install python-can)")
        kwargs = {"interface": interface, "channel": channel, "bitrate": bitrate}
        if interface == "gs_usb" and str(channel).isdigit():
            kwargs["index"] = int(channel)
        self.bus = can.Bus(**kwargs)
        self.dev_id = dev_id
        self._reset_state()
        self._last_rx = time.monotonic()
        self._warned_silent = False
        self._warned_v1 = False
        self._stop.clear()
        self._threads = [
            threading.Thread(target=self._rx_loop, daemon=True),
            threading.Thread(target=self._poll_loop, daemon=True),
        ]
        for t in self._threads:
            t.start()
        if dev_id != CAN_ID_BROADCAST:
            self._tx(CMD_READ_VERSION)

    def disconnect(self):
        self._stop.set()
        self._poll_now.set()
        for t in self._threads:
            t.join(timeout=2)
        self._threads = []
        if self.bus:
            try:
                self.bus.shutdown()
            except Exception:
                pass
        self.bus = None

    def is_connected(self):
        return self.bus is not None

    def _note(self, text):
        self.line_queue.put(("line", text))

    def _fail(self, exc):
        self.line_queue.put(("__error__", str(exc)))

    # ---------------------------------------------------------------- tx
    def _tx(self, cmd, param=0, b3=0, b4=0):
        data = [cmd & 0xFF, cmd >> 8, MSG_REQUEST, b3, b4, 0, 0, param & 0xFF]
        with self._tx_lock:
            wait = CAN_TX_GAP_S - (time.monotonic() - self._last_tx)
            if wait > 0:
                time.sleep(wait)
            self.bus.send(can.Message(arbitration_id=self.dev_id, data=data,
                                      is_extended_id=False))
            self._last_tx = time.monotonic()

    @staticmethod
    def _u8(args, what):
        if not args:
            raise ValueError(f"{what}: missing value")
        val = float(args[0])
        if not 0 <= val <= 255:
            raise ValueError(f"{what}: {val:g} out of range 0-255 (CAN carries one byte)")
        return int(round(val))

    def send(self, text):
        if not self.is_connected():
            return
        parts = text.strip().lower().split()
        if not parts:
            return
        name, args = parts[0], parts[1:]
        try:
            if name == "run":
                self._tx(CMD_COOL_SIDE, self._u8(args, "run"))
            elif name == "heat":
                self._tx(CMD_HOT_SIDE, self._u8(args, "heat"))
            elif name == "temp":
                self._tx(CMD_SET_TEMPERATURE, self._u8(args, "temp"))
            elif name == "stop":
                self._tx(CMD_PELTIER_OFF)
            elif name == "fan_on":
                self._tx(CMD_FAN_ON)
            elif name == "fan_off":
                self._tx(CMD_FAN_OFF)
            elif name == "invert_on":
                self._tx(CMD_SET_POLARITY, 1)
            elif name == "invert_off":
                self._tx(CMD_SET_POLARITY, 0)
            elif name == "heartbeat_on":
                self._tx(CMD_SET_HEARTBEAT, 1)
            elif name == "heartbeat_off":
                self._tx(CMD_SET_HEARTBEAT, 0)
            elif name == "hold_bangbang":
                self._tx(CMD_SET_HOLD_MODE, 0)
            elif name == "hold_pid":
                self._tx(CMD_SET_HOLD_MODE, 1)
            elif name == "can_id":
                new_id = int(args[0], 0) if args else -1
                if not CAN_UNIT_ID_MIN <= new_id <= CAN_UNIT_ID_MAX:
                    raise ValueError("can_id: expected 0x6A1-0x6A4 (0x6B0-0x6C4 are reply IDs)")
                self._pending_new_id = new_id
                self._tx(CMD_SET_CAN_ID, 0, new_id & 0xFF, new_id >> 8)
            elif name == "version":
                self._tx(CMD_READ_VERSION)
            elif name == "reached_band":
                if not args:
                    raise ValueError("reached_band: missing value")
                tenths = int(round(float(args[0]) * 10))
                if not 1 <= tenths <= 100:
                    raise ValueError("reached_band: expected 0.1-10.0 C")
                self._tx(CMD_SET_REACHED_BAND, tenths)
            elif name == "status":
                self._poll_now.set()
            else:
                self._note(f"[CAN] '{name}' is serial-only (no CAN command) - "
                           "switch Transport to Serial for it")
        except ValueError as exc:
            self._note(f"[CAN] {exc}")
        except Exception as exc:
            self._fail(exc)

    # ---------------------------------------------------------------- rx
    def _rx_loop(self):
        while not self._stop.is_set():
            try:
                msg = self.bus.recv(timeout=0.2)
            except Exception as exc:
                self._fail(exc)
                return
            if (msg is None or msg.is_extended_id or msg.is_error_frame
                    or len(msg.data) < 8):
                continue
            acks, rsps = self._reply_ids()
            aid = msg.arbitration_id
            if aid in acks or aid in rsps:
                self._handle_rx(msg, aid in acks)
            elif aid == self.dev_id and msg.data[2] in (MSG_ACK, MSG_PROCESSED) and not self._warned_v1:
                # Protocol v1 firmware answers on the request ID itself.
                self._warned_v1 = True
                self._note(f"[CAN] board replies on 0x{aid:X}: it runs CAN protocol v1 firmware. "
                           "This GUI speaks v2 (replies on ID+0x10 / ID+0x20) - flash firmware 2.2.0+")

    def _apply_status(self, d):
        state, flags, run_id, target, temp = d[3], d[4], d[5], d[6], d[7]
        self.state = STATE_NAMES.get(state, f"?{state}")
        self.mode = "HEAT" if flags & FLAG_HEAT else "COOL"
        self.fan = ("ON" if flags & FLAG_FAN_ON else "OFF") + (" (man)" if flags & FLAG_FAN_MANUAL else "")
        self.target = "--" if target == RESULT_INVALID else str(target)
        self.temp_p = float("nan") if temp == RESULT_INVALID else float(temp)
        if state in (1, 2, 3):
            self.reached = (f"YES (run {run_id})" if flags & FLAG_REACHED
                            else f"no (run {run_id})")
        else:
            self.reached = "-"

    def _handle_rx(self, msg, is_ack_id):
        d = msg.data
        cmd, typ, param = d[0] | (d[1] << 8), d[2], d[7]
        if is_ack_id and typ != MSG_ACK:
            return
        if not is_ack_id and typ not in (MSG_PROCESSED, MSG_HEARTBEAT, MSG_EVENT):
            return
        self._last_rx = time.monotonic()
        self._warned_silent = False
        if typ == MSG_HEARTBEAT:
            self._apply_status(d)
            return
        if typ == MSG_EVENT:
            if cmd == EVT_TARGET_REACHED:
                self.reached = f"YES (run {d[5]})"
                self._note(f"RX EVENT TARGET_REACHED run={d[5]} T={param}C target={d[3]}C")
                self.line_queue.put(("reached", self.reached))
            else:
                self._note(f"RX EVENT 0x{cmd:04X}")
            return
        name = CMD_NAMES.get(cmd, f"0x{cmd:04X}")
        is_read = cmd in (CMD_READ_TEMPERATURE, CMD_READ_BOARD_TEMP, CMD_READ_STATUS)
        if typ == MSG_ACK:
            if not is_read:
                self._note(f"RX ACK {name}")
            return

        temp = float("nan") if param == RESULT_INVALID else float(param)
        if cmd == CMD_READ_STATUS:
            self._apply_status(d)
        elif cmd == CMD_READ_TEMPERATURE:
            self.temp_p = temp
        elif cmd == CMD_READ_BOARD_TEMP:
            self.temp_b = temp
        elif param == RESULT_ERROR:
            self._note(f"RX PROCESSED {name} -> rejected (0xEE)")
        elif cmd == CMD_READ_VERSION:
            self._note(f"Firmware {d[3]}.{d[4]}.{d[5]}  CAN protocol v{param}")
            if param != CAN_PROTOCOL_VERSION:
                self._note(f"[CAN] protocol mismatch: board v{param}, GUI v{CAN_PROTOCOL_VERSION}")
        else:
            self._apply_processed(cmd, param)
            extra = f" run={d[5]}" if cmd in (CMD_COOL_SIDE, CMD_HOT_SIDE, CMD_SET_TEMPERATURE) else ""
            self._note(f"RX PROCESSED {name} param={param}{extra}")

    def _apply_processed(self, cmd, param):
        if cmd in (CMD_COOL_SIDE, CMD_HOT_SIDE):
            self.state = "RUN"
            self.mode = "COOL" if cmd == CMD_COOL_SIDE else "HEAT"
            self.target = str(param)
        elif cmd == CMD_SET_TEMPERATURE:
            self.target = str(param)
        elif cmd == CMD_PELTIER_OFF:
            self.state, self.target, self.reached = "IDLE", "--", "-"
        elif cmd == CMD_FAN_ON:
            self.fan = "ON"
        elif cmd == CMD_FAN_OFF:
            self.fan = "OFF"
        elif cmd == CMD_SET_CAN_ID and self._pending_new_id is not None:
            # firmware replied on the old ID, then switched - follow it
            self.dev_id = self._pending_new_id
            self.line_queue.put(("can_id", f"0x{self.dev_id:X}"))
            self._pending_new_id = None

    # -------------------------------------------------------------- poll
    @staticmethod
    def _fmt(val):
        return "-" if math.isnan(val) else f"{val:.0f}"

    def _poll_loop(self):
        while not self._stop.is_set():
            try:
                if self.dev_id != CAN_ID_BROADCAST:     # nothing but config answers on 0x6A0
                    self._tx(CMD_READ_STATUS)
                    self._stop.wait(0.15)
                    self._tx(CMD_READ_BOARD_TEMP)
                    self._stop.wait(0.15)
            except Exception as exc:
                self._fail(exc)
                return
            self.line_queue.put(("status", (
                self.state, self.mode, "-", self._fmt(self.temp_p),
                self._fmt(self.temp_b), self.target, self.fan)))
            self.line_queue.put(("reached", self.reached))
            silent = time.monotonic() - self._last_rx
            if silent > CAN_SILENCE_WARN_S and not self._warned_silent:
                self._warned_silent = True
                self._note(f"[CAN] no reply from 0x{self.dev_id:X} for "
                           f"{silent:.0f}s - check wiring, bitrate and CAN ID. A board still on firmware 2.1.0 "
                           f"answers only on 0x701/0x702 (use peltier_gui.py, or flash 2.2.0)")
            self._poll_now.wait(CAN_POLL_S)
            self._poll_now.clear()


class PeltierGUI:
    def __init__(self, root):
        self.root = root
        root.title("Peltier Controller - Test / PID Tuning GUI 2 (fw 2.2.0, IDs 0x6Ax)")
        root.geometry("1180x760")

        self.line_queue = queue.Queue()
        self.serial_worker = SerialWorker(self.line_queue)
        self.can_worker = CanWorker(self.line_queue)
        self.transport_var = tk.StringVar(value="Serial")

        self.t0 = None
        self.hist_t = deque()
        self.hist_p = deque()
        self.hist_b = deque()
        self.hist_target = deque()
        self.hist_pwm = deque()

        self.csv_file = None
        self.csv_writer = None
        self.csv_rows = 0

        self.latest = {
            "state": "-", "mode": "-", "pwm": "-",
            "p": "-", "b": "-", "target": "-", "fan": "-", "reached": "-",
        }

        self._build_layout()
        self.root.after(POLL_QUEUE_MS, self._poll_queue)
        self.root.after(GRAPH_REFRESH_MS, self._redraw_graph)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    @property
    def worker(self):
        return self.can_worker if self.transport_var.get() == "CAN" else self.serial_worker

    # ------------------------------------------------------------ layout
    def _build_layout(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(side=tk.TOP, fill=tk.X)

        ttk.Label(top, text="Transport:").pack(side=tk.LEFT)
        self.transport_combo = ttk.Combobox(
            top, width=7, state="readonly", textvariable=self.transport_var,
            values=["Serial", "CAN"])
        self.transport_combo.pack(side=tk.LEFT, padx=(4, 10))
        self.transport_combo.bind("<<ComboboxSelected>>", lambda _e: self._on_transport_change())

        self.conn_container = ttk.Frame(top)
        self.conn_container.pack(side=tk.LEFT)

        self.serial_frame = ttk.Frame(self.conn_container)
        ttk.Label(self.serial_frame, text="Port:").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(self.serial_frame, width=18, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=4)
        ttk.Button(self.serial_frame, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT, padx=2)

        self.can_frame = ttk.Frame(self.conn_container)
        ttk.Label(self.can_frame, text="Interface:").pack(side=tk.LEFT)
        self.can_iface_combo = ttk.Combobox(self.can_frame, width=9, state="readonly",
                                            values=CAN_INTERFACES)
        self.can_iface_combo.set("slcan")
        self.can_iface_combo.pack(side=tk.LEFT, padx=(4, 8))
        self.can_iface_combo.bind("<<ComboboxSelected>>", lambda _e: self._on_can_iface_change())
        ttk.Label(self.can_frame, text="Channel:").pack(side=tk.LEFT)
        self.can_channel_combo = ttk.Combobox(self.can_frame, width=12)
        self.can_channel_combo.pack(side=tk.LEFT, padx=(4, 8))
        ttk.Label(self.can_frame, text="Bitrate:").pack(side=tk.LEFT)
        self.can_bitrate_entry = ttk.Entry(self.can_frame, width=8)
        self.can_bitrate_entry.insert(0, str(CAN_BITRATE))
        self.can_bitrate_entry.pack(side=tk.LEFT, padx=(4, 8))
        ttk.Label(self.can_frame, text="Device ID:").pack(side=tk.LEFT)
        # Dropdown with the Beluga boards preset; still editable for 0x6A3/0x6A4.
        self.can_id_var = tk.StringVar(value=CAN_ID_CHOICES[0])
        self.can_id_var.trace_add("write", lambda *_: self._sync_can_id())
        ttk.Combobox(self.can_frame, width=20, textvariable=self.can_id_var,
                     values=CAN_ID_CHOICES).pack(side=tk.LEFT, padx=4)

        self._refresh_ports()
        self.serial_frame.pack()

        self.connect_btn = ttk.Button(top, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side=tk.LEFT, padx=8)

        self.conn_status = ttk.Label(top, text="disconnected", foreground="red")
        self.conn_status.pack(side=tk.LEFT, padx=8)

        ttk.Separator(top, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=8)

        self.log_btn = ttk.Button(top, text="Start CSV Logging", command=self._toggle_logging)
        self.log_btn.pack(side=tk.LEFT, padx=4)
        self.log_status = ttk.Label(top, text="not logging")
        self.log_status.pack(side=tk.LEFT, padx=4)

        body = ttk.Frame(self.root, padding=(6, 0, 6, 6))
        body.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        left = ttk.Frame(body)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        self._build_readout(left)
        self._build_run_controls(left)
        self._build_tuning_controls(left)
        self._build_raw_command(left)

        right = ttk.Frame(body)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self._build_graph(right)
        self._build_console(right)

    def _build_readout(self, parent):
        box = ttk.LabelFrame(parent, text="Live status", padding=8)
        box.pack(fill=tk.X, pady=4)

        self.readout_vars = {}
        fields = [
            ("state", "State"), ("mode", "Mode"), ("pwm", "PWM"),
            ("p", "Peltier degC"), ("b", "Board degC"),
            ("target", "Target degC"), ("fan", "Fan"), ("reached", "Reached"),
        ]
        for i, (key, label) in enumerate(fields):
            ttk.Label(box, text=label + ":").grid(row=i, column=0, sticky="w")
            var = tk.StringVar(value="-")
            self.readout_vars[key] = var
            ttk.Label(box, textvariable=var, font=("Consolas", 11, "bold")).grid(
                row=i, column=1, sticky="w", padx=6)

    def _build_run_controls(self, parent):
        box = ttk.LabelFrame(parent, text="Run", padding=8)
        box.pack(fill=tk.X, pady=4)

        self.target_entry = self._labeled_entry(box, "Target degC:", "20.0", row=0)

        row = ttk.Frame(box)
        row.grid(row=1, column=0, columnspan=2, pady=4, sticky="w")
        ttk.Button(row, text="Run (COOL)", command=lambda: self._send(
            f"run {self._entry_val(self.target_entry)}")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="Heat", command=lambda: self._send(
            f"heat {self._entry_val(self.target_entry)}")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="Stop", command=lambda: self._send("stop")).pack(side=tk.LEFT, padx=2)

        row2 = ttk.Frame(box)
        row2.grid(row=2, column=0, columnspan=2, pady=2, sticky="w")
        ttk.Button(row2, text="Fan ON", command=lambda: self._send("fan_on")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="Fan OFF", command=lambda: self._send("fan_off")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="Fan AUTO", command=lambda: self._send("fan_auto")).pack(side=tk.LEFT, padx=2)

        row3 = ttk.Frame(box)
        row3.grid(row=3, column=0, columnspan=2, pady=2, sticky="w")
        ttk.Button(row3, text="Status", command=lambda: self._send("status")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row3, text="Config", command=lambda: self._send("config")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row3, text="Save to flash", command=lambda: self._send("save")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row3, text="Version", command=lambda: self._send("version")).pack(side=tk.LEFT, padx=2)

        self.reached_band_entry = self._labeled_entry(box, "Reached band C:", "2.0", row=4)
        ttk.Button(box, text="Apply reached band", command=lambda: self._send(
            f"reached_band {self._entry_val(self.reached_band_entry)}")).grid(
            row=5, column=0, columnspan=2, pady=(2, 0), sticky="w")

    def _build_tuning_controls(self, parent):
        box = ttk.LabelFrame(parent, text="PID / hold tuning", padding=8)
        box.pack(fill=tk.X, pady=4)

        self.kp_entry = self._labeled_entry(box, "Kp:", "", row=0)
        self.ki_entry = self._labeled_entry(box, "Ki:", "", row=1)
        self.kd_entry = self._labeled_entry(box, "Kd:", "", row=2)
        ttk.Button(box, text="Apply gains", command=self._apply_gains).grid(
            row=3, column=0, columnspan=2, pady=(2, 6), sticky="w")

        self.band_entry = self._labeled_entry(box, "Hysteresis band:", "", row=4)
        ttk.Button(box, text="Apply band", command=lambda: self._send(
            f"band {self._entry_val(self.band_entry)}")).grid(
            row=5, column=0, columnspan=2, pady=(2, 6), sticky="w")

        row = ttk.Frame(box)
        row.grid(row=6, column=0, columnspan=2, sticky="w")
        ttk.Button(row, text="Hold: Bang-Bang", command=lambda: self._send("hold_bangbang")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row, text="Hold: PID", command=lambda: self._send("hold_pid")).pack(side=tk.LEFT, padx=2)

        row2 = ttk.Frame(box)
        row2.grid(row=7, column=0, columnspan=2, pady=(4, 0), sticky="w")
        ttk.Button(row2, text="Adapt ON", command=lambda: self._send("adapt_on")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="Adapt OFF", command=lambda: self._send("adapt_off")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row2, text="Adapt reset", command=lambda: self._send("adapt_reset")).pack(side=tk.LEFT, padx=2)

        at = ttk.LabelFrame(box, text="Autotune", padding=6)
        at.grid(row=8, column=0, columnspan=2, pady=(8, 0), sticky="we")
        self.autotune_entry = self._labeled_entry(at, "Target degC:", "20.0", row=0)
        row3 = ttk.Frame(at)
        row3.grid(row=1, column=0, columnspan=2, pady=4, sticky="w")
        ttk.Button(row3, text="Autotune COOL", command=lambda: self._send(
            f"autotune cool {self._entry_val(self.autotune_entry)}")).pack(side=tk.LEFT, padx=2)
        ttk.Button(row3, text="Autotune HEAT", command=lambda: self._send(
            f"autotune heat {self._entry_val(self.autotune_entry)}")).pack(side=tk.LEFT, padx=2)

    def _build_raw_command(self, parent):
        box = ttk.LabelFrame(parent, text="Raw command", padding=8)
        box.pack(fill=tk.X, pady=4)
        self.raw_entry = ttk.Entry(box, width=22)
        self.raw_entry.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self.raw_entry.bind("<Return>", lambda evt: self._send_raw())
        ttk.Button(box, text="Send", command=self._send_raw).pack(side=tk.LEFT, padx=4)

    def _build_graph(self, parent):
        fig = Figure(figsize=(7, 4), dpi=100)
        self.ax_temp = fig.add_subplot(111)
        self.ax_pwm = self.ax_temp.twinx()

        self.ax_temp.set_xlabel("time (s)")
        self.ax_temp.set_ylabel("Temperature (degC)")
        self.ax_pwm.set_ylabel("PWM")

        (self.line_p,) = self.ax_temp.plot([], [], color="tab:blue", label="Peltier")
        (self.line_b,) = self.ax_temp.plot([], [], color="tab:orange", label="Board")
        (self.line_target,) = self.ax_temp.plot([], [], color="tab:green", linestyle="--", label="Target")
        (self.line_pwm,) = self.ax_pwm.plot([], [], color="tab:red", alpha=0.4, label="PWM")

        lines = [self.line_p, self.line_b, self.line_target, self.line_pwm]
        self.ax_temp.legend(lines, [l.get_label() for l in lines], loc="upper left", fontsize=8)
        fig.tight_layout()

        self.canvas = FigureCanvasTkAgg(fig, master=parent)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.fig = fig

    def _build_console(self, parent):
        box = ttk.LabelFrame(parent, text="Console", padding=4)
        box.pack(fill=tk.BOTH, expand=False, pady=(6, 0))

        self.console = tk.Text(box, height=10, state="disabled", bg="#111", fg="#0f0",
                                font=("Consolas", 9))
        self.console.pack(fill=tk.BOTH, expand=True)

    # -------------------------------------------------------------- misc
    def _labeled_entry(self, parent, label, default, row):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w")
        entry = ttk.Entry(parent, width=10)
        entry.insert(0, default)
        entry.grid(row=row, column=1, sticky="w", padx=6, pady=2)
        return entry

    @staticmethod
    def _entry_val(entry):
        return entry.get().strip()

    def _apply_gains(self):
        for prefix, entry in (("kp", self.kp_entry), ("ki", self.ki_entry), ("kd", self.kd_entry)):
            val = self._entry_val(entry)
            if val:
                self._send(f"{prefix} {val}")

    def _send(self, text):
        if not self.worker.is_connected():
            messagebox.showwarning("Not connected", f"Connect ({self.transport_var.get()}) first.")
            return
        self._append_console(f"> {text}")
        word = text.strip().lower().split()[0] if text.strip() else ""
        if word in ("run", "heat", "temp"):
            self.readout_vars["reached"].set("no (waiting)")
        elif word == "stop":
            self.readout_vars["reached"].set("-")
        self.worker.send(text)

    def _send_raw(self):
        text = self.raw_entry.get().strip()
        if text:
            self._send(text)
            self.raw_entry.delete(0, tk.END)

    # --------------------------------------------------------- serial IO
    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_combo.get():
            self.port_combo.current(0)
        self.can_channel_combo["values"] = ports   # slcan dongles show up as COM ports
        if ports and not self.can_channel_combo.get():
            self.can_channel_combo.set(ports[0])

    def _on_can_iface_change(self):
        """Pre-fill the channel that belongs to the chosen backend (you can still edit it)."""
        default = {"socketcan": "can0", "gs_usb": "0", "pcan": "PCAN_USBBUS1"}.get(self.can_iface_combo.get())
        if default:
            self.can_channel_combo.set(default)

    def _on_transport_change(self):
        for frame in (self.serial_frame, self.can_frame):
            frame.pack_forget()
        (self.can_frame if self.transport_var.get() == "CAN" else self.serial_frame).pack()

    def _sync_can_id(self):
        try:
            dev_id = parse_dev_id(self.can_id_var.get())
        except ValueError:
            return
        if dev_id == CAN_ID_BROADCAST or CAN_UNIT_ID_MIN <= dev_id <= CAN_UNIT_ID_MAX:
            self.can_worker.dev_id = dev_id

    def _set_connected_ui(self, label):
        self.connect_btn.config(text="Disconnect")
        self.conn_status.config(text=f"connected: {label}", foreground="green")
        self.transport_combo.config(state="disabled")

    def _set_disconnected_ui(self):
        self.connect_btn.config(text="Connect")
        self.conn_status.config(text="disconnected", foreground="red")
        self.transport_combo.config(state="readonly")

    def _toggle_connect(self):
        if self.worker.is_connected():
            self.worker.disconnect()
            self._set_disconnected_ui()
            return

        if self.transport_var.get() == "CAN":
            iface = self.can_iface_combo.get()
            channel = self.can_channel_combo.get().strip()
            try:
                bitrate = int(self.can_bitrate_entry.get().strip())
                dev_id = parse_dev_id(self.can_id_var.get())
                if not (dev_id == CAN_ID_BROADCAST or CAN_UNIT_ID_MIN <= dev_id <= CAN_UNIT_ID_MAX):
                    if dev_id in LEGACY_UNIT_IDS:
                        raise ValueError(f"0x{dev_id:X} is a firmware 2.1.0 ID. This GUI is for firmware 2.2.0 (0x6A1-0x6A4). Use peltier_gui.py for 2.1.0 boards, or flash 2.2.0 (0x701 becomes 0x6A1 automatically).")
                    raise ValueError("Device ID must be 0x6A1-0x6A4 (or 0x6A0 for discovery)")
            except ValueError as exc:
                messagebox.showwarning("Bad CAN settings", str(exc))
                return
            if not channel:
                messagebox.showwarning("No channel", "Enter the CAN adapter channel (e.g. COM5).")
                return
            try:
                self.can_worker.connect(iface, channel, bitrate, dev_id)
            except Exception as exc:
                messagebox.showerror("CAN connect failed", str(exc))
                return
            label = f"CAN {iface}:{channel} @ 0x{dev_id:X}"
        else:
            port = self.port_combo.get()
            if not port:
                messagebox.showwarning("No port", "Select a serial port first.")
                return
            try:
                self.serial_worker.connect(port)
            except serial.SerialException as exc:
                messagebox.showerror("Connect failed", str(exc))
                return
            label = port

        self._set_connected_ui(label)
        self.t0 = time.monotonic()
        self.hist_t.clear(); self.hist_p.clear(); self.hist_b.clear()
        self.hist_target.clear(); self.hist_pwm.clear()

    def _on_close(self):
        self._stop_logging()
        self.serial_worker.disconnect()
        self.can_worker.disconnect()
        self.root.destroy()

    # --------------------------------------------------------- csv log
    def _toggle_logging(self):
        if self.csv_file is None:
            self._start_logging()
        else:
            self._stop_logging()

    def _start_logging(self):
        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            initialfile=f"peltier_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
            filetypes=[("CSV files", "*.csv")],
        )
        if not path:
            return
        self.csv_file = open(path, "w", newline="", encoding="utf-8")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(
            ["timestamp", "elapsed_s", "state", "mode", "pwm",
             "temp_peltier_c", "temp_board_c", "target_c", "fan"]
        )
        self.csv_rows = 0
        self.log_btn.config(text="Stop CSV Logging")
        self.log_status.config(text=f"logging -> {path}")

    def _stop_logging(self):
        if self.csv_file:
            self.csv_file.close()
        self.csv_file = None
        self.csv_writer = None
        self.log_btn.config(text="Start CSV Logging")
        self.log_status.config(text=f"stopped ({self.csv_rows} rows)")

    def _log_row(self, elapsed, state, mode, pwm, p, b, target, fan):
        if not self.csv_writer:
            return
        self.csv_writer.writerow(
            [datetime.now().isoformat(timespec="seconds"), f"{elapsed:.2f}",
             state, mode, pwm, p, b, target, fan]
        )
        self.csv_rows += 1
        if self.csv_rows % 20 == 0:
            self.csv_file.flush()
            self.log_status.config(text=f"logging ({self.csv_rows} rows)")

    # ------------------------------------------------------------ queue
    def _poll_queue(self):
        try:
            while True:
                kind, payload = self.line_queue.get_nowait()
                if kind == "__error__":
                    self._append_console(f"[{self.transport_var.get().upper()} ERROR] {payload}")
                    self.worker.disconnect()
                    self._set_disconnected_ui()
                elif kind == "status":
                    self._update_status(*payload)
                elif kind == "can_id":
                    self.can_id_var.set(payload)
                elif kind == "reached":
                    self.readout_vars["reached"].set(payload)
                else:
                    self._handle_line(payload)
        except queue.Empty:
            pass
        self.root.after(POLL_QUEUE_MS, self._poll_queue)

    def _handle_line(self, line):
        self._append_console(line)

        m = STATUS_RE.search(line)
        if m:
            self._update_status(*m.groups())
            return

        m = REACHED_RE.search(line)
        if m:
            self.readout_vars["reached"].set(f"YES (run {m.group(1)})")
            return
        m = REACHED_STATUS_RE.search(line)
        if m:
            self.readout_vars["reached"].set("YES" if m.group(1) == "YES" else "no")

        m = AUTOTUNE_GAINS_RE.search(line) or GAINS_RE.search(line)
        if m:
            kp, ki, kd = m.groups()
            self.kp_entry.delete(0, tk.END); self.kp_entry.insert(0, kp)
            self.ki_entry.delete(0, tk.END); self.ki_entry.insert(0, ki)
            self.kd_entry.delete(0, tk.END); self.kd_entry.insert(0, kd)
            return

        m = BAND_ADAPT_RE.search(line) or BAND_RE.search(line)
        if m:
            band = m.group(1)
            self.band_entry.delete(0, tk.END); self.band_entry.insert(0, band)

    @staticmethod
    def _num(text):
        try:
            return float(text)
        except ValueError:
            return float("nan")      # "-" / "--" placeholders

    def _update_status(self, state, mode, pwm, p, b, target, fan):
        """One status sample, from the serial status line or a CAN poll."""
        for key, val in (("state", state), ("mode", mode), ("pwm", pwm), ("p", p),
                         ("b", b), ("target", target), ("fan", fan)):
            self.readout_vars[key].set(val)

        if self.t0 is None:
            self.t0 = time.monotonic()
        elapsed = time.monotonic() - self.t0

        self.hist_t.append(elapsed)
        self.hist_p.append(self._num(p))
        self.hist_b.append(self._num(b))
        self.hist_target.append(self._num(target))
        self.hist_pwm.append(self._num(pwm))
        self._trim_history()

        self._log_row(elapsed, state, mode, pwm, p, b, target, fan)

    def _trim_history(self):
        while self.hist_t and (self.hist_t[-1] - self.hist_t[0]) > HISTORY_SECONDS:
            self.hist_t.popleft()
            self.hist_p.popleft()
            self.hist_b.popleft()
            self.hist_target.popleft()
            self.hist_pwm.popleft()

    def _append_console(self, text):
        self.console.config(state="normal")
        self.console.insert(tk.END, text + "\n")
        line_count = int(self.console.index("end-1c").split(".")[0])
        if line_count > MAX_CONSOLE_LINES:
            self.console.delete("1.0", f"{line_count - MAX_CONSOLE_LINES}.0")
        self.console.see(tk.END)
        self.console.config(state="disabled")

    # ------------------------------------------------------------ graph
    def _redraw_graph(self):
        if self.hist_t:
            t = list(self.hist_t)
            self.line_p.set_data(t, list(self.hist_p))
            self.line_b.set_data(t, list(self.hist_b))
            self.line_target.set_data(t, list(self.hist_target))
            self.line_pwm.set_data(t, list(self.hist_pwm))

            self.ax_temp.set_xlim(max(0, t[-1] - HISTORY_SECONDS), max(t[-1], 1))
            temps = [v for v in (*self.hist_p, *self.hist_b, *self.hist_target)
                     if v == v]  # drop NaN (missing CAN reads, idle target)
            if temps:
                lo, hi = min(temps), max(temps)
                pad = max(1.0, (hi - lo) * 0.1)
                self.ax_temp.set_ylim(lo - pad, hi + pad)
            self.ax_pwm.set_ylim(0, 260)

            self.canvas.draw_idle()

        self.root.after(GRAPH_REFRESH_MS, self._redraw_graph)


def main():
    root = tk.Tk()
    PeltierGUI(root)
    root.mainloop()


if __name__ == "__main__":
    main()
