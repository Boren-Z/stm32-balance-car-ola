"""
Online tuning tool for the balance car (PC side)

    serial <──> tuner.py <──UDP──> VOFA+
                  │
                  └─ tuning UI (Kp/Ki/Kd/integral limit, enable/E-stop, target speed)

Why relay through Python: a COM port can be opened by only one program at a time.
tuner.py owns the serial port and forwards the raw bytes to VOFA+ over UDP, where
VOFA+ plots them with the JustFloat protocol; commands VOFA+ sends over UDP are
forwarded to the serial port.

Requires: pip install pyserial
Run:      python tuner.py
"""

import json
import queue
import socket
import struct
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    raise SystemExit("pyserial is missing, run: pip install pyserial")

# ─────────────────────────── Definitions that must match the firmware ───────────────────────────

BAUDRATE = 115200

# Channel order must match Online_Tuning_SendTelemetry() in Online_Tuning.c
CHANNELS = [
    "pitch", "pitch_ref", "pitch_dot", "pitch_dot_ref",
    "x_dot", "x_dot_ref", "omega_ref", "wheel_L",
    "wheel_R", "vbat", "cmd_ok", "enabled", "yaw_dot",
    "x", "v", "acc_ref", "mode", "yaw", "omega_diff",
]
FRAME_TAIL = b"\x00\x00\x80\x7f"
FRAME_LEN = len(CHANNELS) * 4

# (firmware loop name, UI label)
LOOPS = [
    ("VEL", "Velocity loop"),
    ("THETA", "Angle loop"),
    ("THETADOT", "Angular velocity loop"),
    ("MOTOR", "Motor loop (L/R)"),
    ("TURN", "Steering loop"),
]
FIELDS = ["KP", "KI", "KD", "ILIM"]

# Defaults = the PID_Init arguments in Control_Init()
DEFAULT_PARAMS = {
    "VEL":      {"KP": 6.0,  "KI": 3.0,  "KD": 0.0, "ILIM": 0.5},
    "THETA":    {"KP": 4.0,  "KI": 1.0,  "KD": 0.0, "ILIM": 0.2},
    "THETADOT": {"KP": 20.0, "KI": 0.0, "KD": 0.0, "ILIM": 125.7},
    "MOTOR":    {"KP": 0.5,  "KI": 3.0,  "KD": 0.0, "ILIM": 8.4},
    "TURN":     {"KP": 1.0,  "KI": 0.0,  "KD": 0.0, "ILIM": 2.0},
}

# PID_Init variable name and DT of each loop in Control_Init(), for "Copy C code"
C_INIT = {
    "VEL":      [("Para_Velocity", 0.005)],
    "THETA":    [("Para_Theta", 0.005)],
    "THETADOT": [("Para_ThetaDot", 0.005)],
    "MOTOR":    [("Para_MotorOmega_L", 0.001), ("Para_MotorOmega_R", 0.001)],
    "TURN":     [("Para_Turn", 0.005)],
}

DEFAULT_WLIM = 25.0  # Omega_Limit (rad/s)
DEFAULT_ZERO = 1.1    # Mechanical zero (deg), sent on connect
DEFAULT_ALPHA = 0.99  # ARLFA

PARAM_FILE = Path(__file__).with_name("tuner_params.json")
LOG_DIR = Path(__file__).with_name("logs")   # Recorded CSV files go here


# ─────────────────────────── JustFloat frame parsing ───────────────────────────

class JustFloatParser:
    """Split JustFloat frames out of the byte stream; frames of the wrong length (e.g. boot text) are dropped."""

    def __init__(self, frame_len=FRAME_LEN):
        self.frame_len = frame_len
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            idx = self.buf.find(FRAME_TAIL)
            if idx < 0:
                # Keep the buffer from growing forever if no frame tail is found
                if len(self.buf) > 4 * self.frame_len:
                    del self.buf[: -self.frame_len]
                return frames
            if idx >= self.frame_len:
                payload = bytes(self.buf[idx - self.frame_len: idx])
                frames.append(struct.unpack(f"<{len(CHANNELS)}f", payload))
            del self.buf[: idx + len(FRAME_TAIL)]


# ─────────────────────────── Serial / UDP bridge ───────────────────────────

class Bridge:
    """Serial reader thread: forwards to VOFA+ and parses the latest frame for the UI."""

    def __init__(self, log):
        self.log = log
        self.ser = None
        self.running = False
        self.parser = JustFloatParser()
        self.latest = None
        self.frame_count = 0
        self.lock = threading.Lock()
        self.vofa_addr = None
        self.udp = None
        self.recording = None    # While recording: list[(timestamp, *channels)]
        self.port = None
        self.session = None      # Session log: starts on connect, records every frame and command
        self.session_path = None
        self.session_t0 = 0.0
        self.last_flush = 0.0

    # ---- Session log ----
    def _session_open(self):
        LOG_DIR.mkdir(exist_ok=True)
        self.session_path = LOG_DIR / time.strftime("session_%Y%m%d_%H%M%S.csv")
        self.session = open(self.session_path, "w", encoding="utf-8", newline="")
        self.session_t0 = time.time()
        self.session.write("t," + ",".join(CHANNELS) + "\n")
        self.log(f"Auto-logging to {self.session_path.name} (nothing to do; keeps logging across reconnects)")

    def session_note(self, text):
        """Insert a comment line in the session log: sent commands, disconnects, reconnects."""
        with self.lock:
            if self.session:
                self.session.write(f"# {time.time() - self.session_t0:.3f} {text}\n")

    def _session_close(self):
        with self.lock:
            if self.session:
                self.session.close()
                self.session = None

    # ---- Serial ----
    def open(self, port, vofa_addr, listen_port):
        self.ser = serial.Serial(port, BAUDRATE, timeout=0.05)
        self.port = port
        self.vofa_addr = vofa_addr
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", listen_port))
        self.udp.settimeout(0.2)
        self.running = True
        self._session_open()
        threading.Thread(target=self._serial_loop, daemon=True).start()
        threading.Thread(target=self._udp_loop, daemon=True).start()

    def close(self):
        self.running = False
        time.sleep(0.25)
        if self.ser:
            self.ser.close()
            self.ser = None
        if self.udp:
            self.udp.close()
            self.udp = None
        self._session_close()

    @property
    def connected(self):
        return self.running

    @property
    def port_ok(self):
        return self.ser is not None and self.ser.is_open

    def send_line(self, line):
        if not self.running:
            self.log("Serial port not connected, command not sent: " + line)
            return False
        if not self.port_ok:
            self.log("Serial port lost (reconnecting automatically), command not sent: " + line)
            return False
        try:
            self.ser.write((line.strip() + "\n").encode("ascii"))
        except (serial.SerialException, OSError) as e:
            self.log(f"Failed to send command: {e}")
            return False
        self.session_note("cmd " + line.strip())
        return True

    def _reconnect(self):
        """After a USB serial dropout, retry the same port every 0.5 s until it opens or the user disconnects."""
        try:
            if self.ser:
                self.ser.close()
        except (serial.SerialException, OSError):
            pass
        self.ser = None
        self.session_note("event serial_lost")
        while self.running:
            time.sleep(0.5)
            try:
                self.ser = serial.Serial(self.port, BAUDRATE, timeout=0.05)
            except (serial.SerialException, OSError):
                continue
            self.parser = JustFloatParser()
            self.log(f"Reconnected to {self.port}")
            self.session_note("event serial_reconnected")
            return

    def _serial_loop(self):
        while self.running:
            try:
                data = self.ser.read(256)
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if not self.running:
                    break
                self.log(f"Serial port lost ({e.__class__.__name__}), reconnecting...")
                self._reconnect()
                continue
            if not data:
                continue
            if self.vofa_addr and self.udp:
                try:
                    self.udp.sendto(data, self.vofa_addr)
                except OSError:
                    pass
            frames = self.parser.feed(data)
            if frames:
                with self.lock:
                    self.latest = frames[-1]
                    self.frame_count += len(frames)
                    t = time.time()
                    if self.recording is not None:
                        self.recording.extend((t,) + f for f in frames)
                    if self.session:
                        ts = f"{t - self.session_t0:.3f},"
                        for f in frames:
                            self.session.write(ts + ",".join(f"{v:.5g}" for v in f) + "\n")
                        if t - self.last_flush > 0.5:   # Flush every 0.5 s
                            self.session.flush()
                            self.last_flush = t

    def _udp_loop(self):
        """Forward commands from VOFA+ over UDP (e.g. its command buttons/sliders) to the serial port as is."""
        while self.running:
            try:
                data, _ = self.udp.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            if self.port_ok:
                try:
                    self.ser.write(data)
                    self.session_note("cmd(vofa) " + data.decode("ascii", "replace").strip())
                except (serial.SerialException, OSError):
                    pass

    def snapshot(self):
        with self.lock:
            return self.latest, self.frame_count


# ─────────────────────────── UI ───────────────────────────

class TunerApp:
    STEPS = ["0.001", "0.01", "0.1", "0.5", "1", "5"]

    def __init__(self, root):
        self.root = root
        root.title("Balance Car Online Tuner")
        self.log_queue = queue.Queue()
        self.bridge = Bridge(self.log)
        self.sent_count = 0
        self.ok_base = None      # Firmware cmd_ok count at connect time
        self.last_ok = 0         # Last seen ack count (to detect a car reset)
        self.last_frames = 0
        self.last_fps_time = time.time()
        self.vars = {}           # (loop, field) -> tk.StringVar

        self._build_connection_bar()
        self._build_param_table()
        self._build_control_bar()
        self._build_status()
        self._build_log()

        self.load_params(silent=True)
        root.bind("<space>", lambda e: self.enable(False))   # Space = E-stop
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(100, self._tick)

    # ---- Layout ----
    def _build_connection_bar(self):
        f = ttk.LabelFrame(self.root, text="Connection")
        f.pack(fill="x", padx=8, pady=4)

        ttk.Label(f, text="Port").grid(row=0, column=0, padx=4)
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(f, textvariable=self.port_var, width=12)
        self.port_box.grid(row=0, column=1)
        ttk.Button(f, text="Refresh", command=self.refresh_ports).grid(row=0, column=2, padx=2)

        ttk.Label(f, text="VOFA+ UDP port").grid(row=0, column=3, padx=(12, 4))
        self.vofa_port = tk.StringVar(value="1347")
        ttk.Entry(f, textvariable=self.vofa_port, width=6).grid(row=0, column=4)

        ttk.Label(f, text="Local listen port").grid(row=0, column=5, padx=(12, 4))
        self.listen_port = tk.StringVar(value="1348")
        ttk.Entry(f, textvariable=self.listen_port, width=6).grid(row=0, column=6)

        self.conn_btn = ttk.Button(f, text="Connect", command=self.toggle_connect)
        self.conn_btn.grid(row=0, column=7, padx=8)
        self.refresh_ports()

    def _build_param_table(self):
        f = ttk.LabelFrame(self.root, text="PID parameters (press Enter or click the arrows to send)")
        f.pack(fill="x", padx=8, pady=4)

        ttk.Label(f, text="Step").grid(row=0, column=0, sticky="e")
        self.step_var = tk.StringVar(value="0.1")
        step_box = ttk.Combobox(f, textvariable=self.step_var, values=self.STEPS, width=6, state="readonly")
        step_box.grid(row=0, column=1, sticky="w")
        step_box.bind("<<ComboboxSelected>>", lambda e: self._apply_step())
        self.auto_send = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Auto send", variable=self.auto_send).grid(row=0, column=2, columnspan=2, sticky="w")

        for c, field in enumerate(FIELDS):
            ttk.Label(f, text=field).grid(row=1, column=c + 1)

        self.spinboxes = []
        for r, (loop, name) in enumerate(LOOPS):
            ttk.Label(f, text=name).grid(row=r + 2, column=0, sticky="w", padx=4)
            for c, field in enumerate(FIELDS):
                var = tk.StringVar(value=str(DEFAULT_PARAMS[loop][field]))
                self.vars[(loop, field)] = var
                sb = ttk.Spinbox(f, textvariable=var, from_=-1000, to=1000, increment=0.1, width=9,
                                 command=lambda l=loop, fd=field: self._on_change(l, fd))
                sb.grid(row=r + 2, column=c + 1, padx=2, pady=1)
                sb.bind("<Return>", lambda e, l=loop, fd=field: self.send_param(l, fd))
                self.spinboxes.append(sb)
            ttk.Button(f, text="Send row", command=lambda l=loop: self.send_loop(l)).grid(
                row=r + 2, column=len(FIELDS) + 1, padx=4)

        bar = ttk.Frame(f)
        bar.grid(row=len(LOOPS) + 2, column=0, columnspan=len(FIELDS) + 2, pady=4, sticky="w")
        ttk.Button(bar, text="Send all", command=self.send_all).pack(side="left", padx=2)
        ttk.Button(bar, text="Save params", command=self.save_params).pack(side="left", padx=2)
        ttk.Button(bar, text="Load params", command=self.load_params).pack(side="left", padx=2)
        ttk.Button(bar, text="Restore defaults", command=self.reset_defaults).pack(side="left", padx=2)
        ttk.Button(bar, text="Copy C code", command=self.copy_c_code).pack(side="left", padx=2)
        self.rec_btn = tk.Button(bar, text="● Start recording", command=self.toggle_record)
        self.rec_btn.pack(side="left", padx=(16, 2))

    def _build_control_bar(self):
        f = ttk.LabelFrame(self.root, text="Run")
        f.pack(fill="x", padx=8, pady=4)
        ttk.Button(f, text="Enable motors", command=lambda: self.enable(True)).pack(side="left", padx=4, pady=4)
        tk.Button(f, text="E-STOP (Space)", bg="#d9534f", fg="white",
                  command=lambda: self.enable(False)).pack(side="left", padx=4)
        ttk.Label(f, text="Target speed m/s").pack(side="left", padx=(16, 4))
        self.spd_var = tk.StringVar(value="0")
        spd = ttk.Entry(f, textvariable=self.spd_var, width=7)
        spd.pack(side="left")
        spd.bind("<Return>", lambda e: self.send_speed())
        ttk.Button(f, text="Send", command=self.send_speed).pack(side="left", padx=4)

        ttk.Label(f, text="Wheel limit rad/s").pack(side="left", padx=(16, 4))
        self.wlim_var = tk.StringVar(value=f"{DEFAULT_WLIM:g}")
        wlim = ttk.Entry(f, textvariable=self.wlim_var, width=6)
        wlim.pack(side="left")
        wlim.bind("<Return>", lambda e: self.send_wlim())

        ttk.Label(f, text="Mech. zero °").pack(side="left", padx=(16, 4))
        self.zero_var = tk.StringVar(value=f"{DEFAULT_ZERO:g}")
        zero = ttk.Spinbox(f, textvariable=self.zero_var, from_=-15, to=15, increment=0.5, width=6,
                           command=self.send_zero)
        zero.pack(side="left")
        zero.bind("<Return>", lambda e: self.send_zero())

        ttk.Label(f, text="Filter alpha").pack(side="left", padx=(16, 4))
        self.alpha_var = tk.StringVar(value=f"{DEFAULT_ALPHA:g}")
        alpha = ttk.Entry(f, textvariable=self.alpha_var, width=6)
        alpha.pack(side="left")
        alpha.bind("<Return>", lambda e: self.send_alpha())

        ttk.Label(f, text="Custom command").pack(side="left", padx=(16, 4))
        self.raw_var = tk.StringVar()
        raw = ttk.Entry(f, textvariable=self.raw_var, width=22)
        raw.pack(side="left")
        raw.bind("<Return>", lambda e: self.send_raw())

    def _build_status(self):
        f = ttk.LabelFrame(self.root, text="Live status (see VOFA+ for full waveforms)")
        f.pack(fill="x", padx=8, pady=4)
        self.status_vars = {}
        shown = ["pitch", "pitch_ref", "pitch_dot", "x_dot", "omega_ref", "yaw_dot", "vbat", "enabled", "mode"]
        for i, name in enumerate(shown):
            ttk.Label(f, text=name).grid(row=0, column=i, padx=6)
            v = tk.StringVar(value="-")
            ttk.Label(f, textvariable=v, width=8, anchor="center").grid(row=1, column=i)
            self.status_vars[name] = v
        self.link_var = tk.StringVar(value="Not connected")
        ttk.Label(f, textvariable=self.link_var).grid(row=2, column=0, columnspan=len(shown), sticky="w", padx=6)

    def _build_log(self):
        self.log_text = tk.Text(self.root, height=8, width=90, state="disabled")
        self.log_text.pack(fill="both", expand=True, padx=8, pady=4)

    # ---- Log (thread-safe) ----
    def log(self, msg):
        self.log_queue.put(time.strftime("%H:%M:%S ") + msg)

    def _flush_log(self):
        while not self.log_queue.empty():
            line = self.log_queue.get_nowait()
            self.log_text.configure(state="normal")
            self.log_text.insert("end", line + "\n")
            self.log_text.see("end")
            self.log_text.configure(state="disabled")

    # ---- Connection ----
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_box["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def toggle_connect(self):
        if self.bridge.connected:
            self.bridge.close()
            self.conn_btn.configure(text="Connect")
            self.link_var.set("Not connected")
            self.log("Disconnected")
            return
        try:
            vofa = ("127.0.0.1", int(self.vofa_port.get()))
            self.bridge.open(self.port_var.get(), vofa, int(self.listen_port.get()))
        except (serial.SerialException, OSError, ValueError) as e:
            messagebox.showerror("Connection failed", f"{e}\n\nIs the port already in use by VOFA+ or a serial terminal?")
            return
        self.ok_base = None
        self.last_ok = 0
        self.sent_count = 0
        self.conn_btn.configure(text="Disconnect")
        self.log(f"Connected to {self.port_var.get()}, forwarding data to VOFA+ UDP {vofa[1]}")

    # ---- Sending ----
    def _send(self, line):
        if self.bridge.send_line(line):
            self.sent_count += 1
            self.log("→ " + line)

    def _value(self, loop, field):
        return float(self.vars[(loop, field)].get())

    def send_param(self, loop, field):
        try:
            v = self._value(loop, field)
        except ValueError:
            self.log(f"{loop} {field} is not a valid number")
            return
        self._send(f"SET {loop} {field} {v:g}")

    def _on_change(self, loop, field):
        if self.auto_send.get():
            self.send_param(loop, field)

    def send_loop(self, loop):
        for field in FIELDS:
            self.send_param(loop, field)

    def send_all(self):
        for loop, _ in LOOPS:
            self.send_loop(loop)
        self.send_wlim()
        self.send_alpha()
        self.send_zero()

    def send_zero(self):
        try:
            self._send(f"ZERO {float(self.zero_var.get()):g}")
        except ValueError:
            self.log("Mechanical zero is not a valid number")

    def send_alpha(self):
        try:
            self._send(f"ALPHA {float(self.alpha_var.get()):g}")
        except ValueError:
            self.log("Filter coefficient is not a valid number")

    def send_wlim(self):
        try:
            self._send(f"WLIM {float(self.wlim_var.get()):g}")
        except ValueError:
            self.log("Wheel-speed limit is not a valid number")

    def enable(self, on):
        self._send("EN 1" if on else "EN 0")

    def send_speed(self):
        try:
            self._send(f"SPD {float(self.spd_var.get()):g}")
        except ValueError:
            self.log("Target speed is not a valid number")

    def send_raw(self):
        line = self.raw_var.get().strip()
        if line:
            self._send(line.upper())

    def _apply_step(self):
        for sb in self.spinboxes:
            sb.configure(increment=float(self.step_var.get()))

    # ---- Parameter files ----
    def _collect(self):
        p = {loop: {field: self._value(loop, field) for field in FIELDS} for loop, _ in LOOPS}
        p["WLIM"] = float(self.wlim_var.get())
        p["ALPHA"] = float(self.alpha_var.get())
        p["ZERO"] = float(self.zero_var.get())
        return p

    def _fill(self, params):
        for loop, _ in LOOPS:
            for field in FIELDS:
                if loop in params and field in params[loop]:
                    self.vars[(loop, field)].set(f"{params[loop][field]:g}")
        self.wlim_var.set(f"{params.get('WLIM', DEFAULT_WLIM):g}")
        self.alpha_var.set(f"{params.get('ALPHA', DEFAULT_ALPHA):g}")
        self.zero_var.set(f"{params.get('ZERO', DEFAULT_ZERO):g}")

    def save_params(self):
        try:
            PARAM_FILE.write_text(json.dumps(self._collect(), indent=2), encoding="utf-8")
            self.log(f"Parameters saved to {PARAM_FILE.name}")
        except ValueError:
            messagebox.showerror("Save failed", "Some parameters are not valid numbers")

    def load_params(self, silent=False):
        if not PARAM_FILE.exists():
            if not silent:
                self.log("No saved parameter file yet")
            return
        self._fill(json.loads(PARAM_FILE.read_text(encoding="utf-8")))
        self.log(f"Parameters loaded from {PARAM_FILE.name} (not sent yet)")

    def reset_defaults(self):
        self._fill(DEFAULT_PARAMS)
        self.log("Restored Control_Init() defaults (not sent yet)")

    def copy_c_code(self):
        try:
            p = self._collect()
        except ValueError:
            messagebox.showerror("Failed", "Some parameters are not valid numbers")
            return
        lines = []
        for loop, _ in LOOPS:
            v = p[loop]
            for var, dt in C_INIT[loop]:
                lim = abs(v["ILIM"])
                lines.append(f"    PID_Init(&{var}, {v['KP']:g}f, {v['KI']:g}f, {v['KD']:g}f, "
                             f"{lim:g}f, {-lim:g}f, {dt:g}f);")
        lines.append(f"    // Wheel speed limit: Control_Arrangement.c, static float Omega_Limit = {p['WLIM']:g}f;")
        lines.append(f"    // Mechanical zero: Control_Arrangement.c, static float Pitch_Zero_Deg = {p['ZERO']:g}f;")
        lines.append(f"    // Filter coefficient: ComplementaryFilter.h, #define ARLFA {p['ALPHA']:g}f")
        code = "\n".join(lines)
        self.root.clipboard_clear()
        self.root.clipboard_append(code)
        self.log("C code copied to the clipboard, paste it into Control_Init():\n" + code)

    # ---- Recording ----
    def toggle_record(self):
        with self.bridge.lock:
            if self.bridge.recording is None:
                self.bridge.recording = []
                try:
                    self.rec_params = self._collect()
                except ValueError:
                    self.rec_params = {}
                self.rec_btn.configure(text="■ Stop recording", bg="#d9534f", fg="white")
                self.log("Recording started...")
                return
            rows, self.bridge.recording = self.bridge.recording, None
        self.rec_btn.configure(text="● Start recording", bg="SystemButtonFace", fg="black")
        if not rows:
            self.log("No data recorded (is the serial port connected?)")
            return
        LOG_DIR.mkdir(exist_ok=True)
        path = LOG_DIR / time.strftime("rec_%Y%m%d_%H%M%S.csv")
        with open(path, "w", encoding="utf-8", newline="") as fp:
            fp.write("# params " + json.dumps(self.rec_params) + "\n")
            fp.write("t," + ",".join(CHANNELS) + "\n")
            t0 = rows[0][0]
            for r in rows:
                fp.write(f"{r[0] - t0:.3f}," + ",".join(f"{v:.5g}" for v in r[1:]) + "\n")
        self.log(f"Saved {len(rows)} frames (about {len(rows) / 100:.1f} s) to {path}")

    # ---- Periodic refresh ----
    def _tick(self):
        self._flush_log()
        latest, frames = self.bridge.snapshot()
        now = time.time()
        if self.bridge.connected and not self.bridge.port_ok:
            self.link_var.set("⚠ Serial port lost, reconnecting automatically... (check the USB cable)")
        elif self.bridge.connected:
            # USB serial is bursty, average over >= 1 s
            if now - self.last_fps_time >= 1.0:
                self.fps = (frames - self.last_frames) / (now - self.last_fps_time)
                self.last_frames, self.last_fps_time = frames, now
            fps = getattr(self, "fps", 0.0)
            if latest:
                d = dict(zip(CHANNELS, latest))
                for name, var in self.status_vars.items():
                    if name == "enabled":
                        var.set("STANDBY" if d[name] > 1.5 else "ON" if d[name] > 0.5 else "OFF")
                    elif name == "mode":
                        var.set("LQR" if d[name] > 0.5 else "PID")
                    else:
                        var.set(f"{d[name]:.3f}")
                cmd_ok = int(d["cmd_ok"])
                if self.ok_base is not None and cmd_ok < self.ok_base + (self.last_ok or 0):
                    # cmd_ok went down: the car was reset to its defaults
                    self.log("⚠ Car reboot detected (power loss/reset), firmware parameters are back to defaults; "
                             "re-sending the parameters shown in the panel...")
                    self.ok_base = cmd_ok
                    self.sent_count = 0
                    self.last_ok = 0
                    self.send_all()
                    self.root.after(200, self._tick)
                    return
                if self.ok_base is None:
                    # First frame: push the UI parameters to the car
                    self.ok_base = cmd_ok
                    self.log("Telemetry received, syncing panel parameters to the car...")
                    self.send_all()
                ok = cmd_ok - self.ok_base
                self.last_ok = ok
                self.link_var.set(f"Telemetry {fps:.0f} fps   sent {self.sent_count}, confirmed by firmware {ok}"
                                  + ("" if ok >= self.sent_count else "  (some commands not executed - check the format or wait)"))
            else:
                self.link_var.set("Connected, waiting for telemetry frames... (check the new firmware is flashed, baud rate 115200)")
        self.root.after(200, self._tick)

    def on_close(self):
        if self.bridge.connected:
            self.bridge.send_line("EN 0")   # E-stop before closing the window
            self.bridge.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    TunerApp(root)
    root.mainloop()
