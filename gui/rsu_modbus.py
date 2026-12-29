"""
Rudder Sensor Unit - Modbus RTU Tester
======================================

Windows/Linux desktop GUI for testing the Rudder Sensor Unit (firmware 1.1,
RudderSensorUnit_3V3.ino) over Modbus RTU / RS485. The PC acts as the Modbus
master. Every button sends one of the frames from the register map, shows the
request and reply in hex, checks the CRC and decodes the values.

Requires: Python 3.8+, tkinter, pyserial
Run:      python rsu_modbus.py
"""

import math
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial
import serial.tools.list_ports

APP_TITLE = "Rudder Sensor Unit - Modbus RTU Tester"
APP_VERSION = "1.0"

BAUD_RATES = ["115200", "57600", "38400", "19200", "9600", "4800"]
PARITIES = {"None": serial.PARITY_NONE, "Even": serial.PARITY_EVEN, "Odd": serial.PARITY_ODD}

# Colours (same as RAI-Config)
C_OK = "#1b7f3b"
C_WARN = "#b36b00"
C_ERR = "#c0262d"
C_MUTED = "#666666"
C_ACCENT = "#1f5fa8"

# Register map (firmware 1.1) -------------------------------------------------
INPUT_REGS = [  # address, name, unit/format
    (0, "Rudder angle", "0.01 deg, signed"),
    (1, "Status bits", "bit field"),
    (2, "Sensor angle", "0.01 deg"),
    (3, "Sensor voltage", "mV"),
    (4, "ADC raw count", "0.125 mV/count, signed"),
    (5, "Age of last good sample", "ms"),
    (6, "Firmware version", "high.low"),
]
HOLD_CENTRE, HOLD_DIR, HOLD_CMD = 0, 1, 2
CMD_SET_CENTRE = 0x5A5A
CENTRE_MIN, CENTRE_MAX, CENTRE_DEFAULT = 6000, 30000, 18000
ANGLE_INVALID = -32768

STATUS_BITS = [
    (0x0001, "Angle valid"),
    (0x0002, "ADS1115 not responding"),
    (0x0004, "Signal implausible (wire break/short)"),
    (0x0008, "Beyond \u00b145\u00b0 (held at 45)"),
]

EXCEPTIONS = {
    1: "illegal function",
    2: "illegal data address",
    3: "illegal data value",
    4: "slave device failure (cannot calibrate)",
}

# Error tests from section 8 of the register map: (name, request, expected reply or None)
ERROR_TESTS = [
    ("Unsupported function (01)", "01 01 00 00 00 01 FD CA", "01 81 01 81 90", False),
    ("Input register 7 (does not exist)", "01 04 00 07 00 01 80 0B", "01 84 02 C2 C1", False),
    ("Holding register 3 (does not exist)", "01 03 00 03 00 01 74 0A", "01 83 02 C0 F1", False),
    ("Direction = 2 (illegal value)", "01 06 00 01 00 02 59 CB", "01 86 03 02 61", False),
    ("Centre = 0.05 deg (illegal value)", "01 06 00 00 00 05 49 C9", "01 86 03 02 61", False),
    ("Set centre with sensor wire broken", "01 06 00 02 5A 5A 92 91", "01 86 04 43 A3", True),
    ("Another slave address (2)", "02 04 00 00 00 01 31 F9", None, False),
    ("Wrong CRC", "01 04 00 00 00 01 31 CB", None, False),
]

# Documented frames for the frame library (section 3, 6)
FRAME_LIBRARY = [
    ("Read input 0  Rudder angle", "01 04 00 00 00 01 31 CA"),
    ("Read input 1  Status bits", "01 04 00 01 00 01 60 0A"),
    ("Read input 2  Sensor angle", "01 04 00 02 00 01 90 0A"),
    ("Read input 3  Sensor voltage", "01 04 00 03 00 01 C1 CA"),
    ("Read input 4  ADC raw count", "01 04 00 04 00 01 70 0B"),
    ("Read input 5  Age of last good sample", "01 04 00 05 00 01 21 CB"),
    ("Read input 6  Firmware version", "01 04 00 06 00 01 D1 CB"),
    ("Read inputs 0-1  Angle + status", "01 04 00 00 00 02 71 CB"),
    ("Read inputs 0-6  All 7", "01 04 00 00 00 07 B1 C8"),
    ("Read holding 0  Centre angle", "01 03 00 00 00 01 84 0A"),
    ("Read holding 1  Direction", "01 03 00 01 00 01 D5 CA"),
    ("Read holding 2  Command", "01 03 00 02 00 01 25 CA"),
    ("Read holdings 0-2  All 3", "01 03 00 00 00 03 05 CB"),
    ("Write centre = 180.00 deg (default)", "01 06 00 00 46 50 BB 96"),
    ("Write centre = 187.00 deg (example)", "01 06 00 00 49 0C BE 5F"),
    ("Write direction normal", "01 06 00 01 00 00 D8 0A"),
    ("Write direction reversed", "01 06 00 01 00 01 19 CA"),
    ("Set present position as centre", "01 06 00 02 5A 5A 92 91"),
]


# ============================================================================
#  Modbus helpers
# ============================================================================
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def add_crc(body: bytes) -> bytes:
    c = crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


def crc_ok(frame: bytes) -> bool:
    if len(frame) < 4:
        return False
    c = crc16(frame[:-2])
    return frame[-2] == (c & 0xFF) and frame[-1] == (c >> 8)


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def parse_hex(text: str) -> bytes:
    t = text.replace(",", " ").replace("0x", " ").replace("0X", " ").replace("-", " ")
    t = "".join(t.split())
    if len(t) % 2:
        raise ValueError("odd number of hex digits")
    return bytes.fromhex(t)


def read_request(slave, fc, start, count):
    return add_crc(bytes([slave, fc, start >> 8, start & 0xFF, count >> 8, count & 0xFF]))


def write_request(slave, reg, value):
    value &= 0xFFFF
    return add_crc(bytes([slave, 6, reg >> 8, reg & 0xFF, value >> 8, value & 0xFF]))


def s16(v):
    return v - 65536 if v > 32767 else v


def expected_length(buf: bytes):
    """Length of a reply frame once enough of it has arrived, else None."""
    if len(buf) < 2:
        return None
    fc = buf[1]
    if fc & 0x80:
        return 5
    if fc in (1, 2, 3, 4):
        return 5 + buf[2] if len(buf) >= 3 else None
    if fc in (5, 6, 15, 16):
        return 8
    return None


class Result:
    def __init__(self, request):
        self.request = request
        self.reply = b""
        self.status = "timeout"   # ok / timeout / crc / exception / bad / sent
        self.exception = None
        self.registers = []
        self.elapsed_ms = 0.0
        self.detail = ""

    @property
    def ok(self):
        return self.status == "ok"

    def summary(self):
        if self.status == "ok":
            return "OK"
        if self.status == "timeout":
            return "No reply (timeout)"
        if self.status == "crc":
            return "CRC error in reply"
        if self.status == "exception":
            return f"Exception {self.exception:02X}: {EXCEPTIONS.get(self.exception, 'unknown')}"
        return self.detail or self.status


def check_reply(res: Result):
    """Validate res.reply against res.request; fills status/registers."""
    req, rep = res.request, res.reply
    if not rep:
        res.status = "timeout"
        return
    if len(rep) < 5 or not crc_ok(rep):
        res.status = "crc" if len(rep) >= 5 else "bad"
        res.detail = "Reply too short" if len(rep) < 5 else ""
        return
    if len(req) >= 2 and rep[0] != req[0]:
        res.status, res.detail = "bad", f"Reply from wrong address {rep[0]}"
        return
    if rep[1] & 0x80:
        res.status, res.exception = "exception", rep[2]
        return
    if len(req) >= 2 and rep[1] != req[1]:
        res.status, res.detail = "bad", f"Reply has function {rep[1]:02X}, expected {req[1]:02X}"
        return
    fc = rep[1]
    if fc in (3, 4):
        n = rep[2]
        want = (req[4] << 8 | req[5]) * 2 if len(req) >= 6 else n
        if n != want or len(rep) != 5 + n:
            res.status, res.detail = "bad", f"Byte count {n}, expected {want}"
            return
        res.registers = [rep[3 + 2 * i] << 8 | rep[4 + 2 * i] for i in range(n // 2)]
    elif fc == 6 and rep != req:
        res.status, res.detail = "bad", "Write reply differs from request"
        return
    res.status = "ok"


# ============================================================================
#  Modbus master link (worker thread, one transaction at a time)
# ============================================================================
class ModbusLink:
    def __init__(self, gui_queue):
        self.gq = gui_queue
        self.jobs = queue.Queue()
        self.ser = None
        self.echo = False
        self._stop = threading.Event()
        self._thread = None
        self.busy = False

    @property
    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port, baud, parity, stopbits):
        s = serial.Serial()
        s.port = port
        s.baudrate = baud
        s.bytesize = 8
        s.parity = parity
        s.stopbits = stopbits
        s.timeout = 0.002
        s.write_timeout = 1.0
        s.dtr = False
        s.rts = False
        s.open()
        self.ser = s
        self._stop.clear()
        self.jobs = queue.Queue()
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        self.jobs.put(None)
        if self._thread:
            self._thread.join(timeout=1.5)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self._thread = None

    def submit(self, frame, timeout_s, callback, expect_reply=True, tag=""):
        self.jobs.put((frame, timeout_s, callback, expect_reply, tag))

    def pending(self):
        return self.jobs.qsize() + (1 if self.busy else 0)

    def _worker(self):
        while not self._stop.is_set():
            job = self.jobs.get()
            if job is None:
                return
            frame, timeout_s, cb, expect_reply, tag = job
            self.busy = True
            try:
                res = self._transact(frame, timeout_s, expect_reply)
            except Exception as exc:
                self.busy = False
                self.gq.put(("error", str(exc)))
                return
            self.busy = False
            self.gq.put(("result", (res, cb, tag)))

    def _transact(self, frame, timeout_s, expect_reply):
        s = self.ser
        res = Result(frame)
        time.sleep(0.002)                 # >= 1.75 ms silence between frames
        s.reset_input_buffer()
        t0 = time.perf_counter()
        s.write(frame)
        s.flush()
        deadline = time.perf_counter() + timeout_s
        buf = b""
        if self.echo:                     # adapter echoes our own bytes: drop them
            while len(buf) < len(frame) and time.perf_counter() < deadline:
                buf += s.read(len(frame) - len(buf))
            if buf == frame:
                buf = b""
        last_rx = None
        while time.perf_counter() < deadline:
            n = s.in_waiting
            chunk = s.read(n if n else 1)
            now = time.perf_counter()
            if chunk:
                buf += chunk
                last_rx = now
                exp = expected_length(buf)
                if exp is not None and len(buf) >= exp:
                    buf = buf[:exp]
                    break
            elif buf and last_rx and now - last_rx > 0.02:
                break                     # silence after partial/unknown frame
        res.elapsed_ms = (time.perf_counter() - t0) * 1000
        res.reply = buf
        if not expect_reply and not buf:
            res.status = "sent"
            return res
        check_reply(res)
        return res


# ============================================================================
#  Widgets (same style as RAI-Config)
# ============================================================================
class RudderGauge(tk.Canvas):
    VIS = 1.6

    def __init__(self, master, **kw):
        super().__init__(master, width=300, height=175, bg="white",
                         highlightthickness=1, highlightbackground="#cccccc", **kw)
        self.cx, self.cy, self.r = 150, 150, 120
        self._draw_face()
        self.needle = self.create_line(self.cx, self.cy, self.cx, self.cy - self.r + 12,
                                       width=4, fill=C_ERR, capstyle=tk.ROUND)
        self.create_oval(self.cx - 8, self.cy - 8, self.cx + 8, self.cy + 8, fill="#333", outline="")
        self.value_text = self.create_text(self.cx, self.cy - 45, text="--",
                                           font=("Segoe UI", 18, "bold"), fill="#222")
        self.set_angle(None)

    def _pt(self, deg, radius):
        a = math.radians(deg * self.VIS)
        return self.cx + radius * math.sin(a), self.cy - radius * math.cos(a)

    def _draw_face(self):
        start = 90 - 45 * self.VIS
        self.create_arc(self.cx - self.r, self.cy - self.r, self.cx + self.r, self.cy + self.r,
                        start=start, extent=90 * self.VIS, style=tk.ARC, width=3, outline="#444")
        for d in range(-45, 46, 5):
            major = d % 15 == 0
            x1, y1 = self._pt(d, self.r)
            x2, y2 = self._pt(d, self.r - (14 if major else 7))
            self.create_line(x1, y1, x2, y2, width=2 if major else 1, fill="#444")
            if major:
                xt, yt = self._pt(d, self.r - 28)
                self.create_text(xt, yt, text=f"{d:+d}" if d else "0", font=("Segoe UI", 9), fill="#333")
        self.create_text(22, 160, text="PORT", font=("Segoe UI", 8, "bold"), fill=C_ERR, anchor="w")
        self.create_text(278, 160, text="STBD", font=("Segoe UI", 8, "bold"), fill=C_OK, anchor="e")

    def set_angle(self, deg, text=None):
        if deg is None:
            self.itemconfigure(self.value_text, text=text or "--", fill=C_ERR if text else "#222")
            self.itemconfigure(self.needle, state=tk.HIDDEN)
            return
        d = max(-50, min(50, deg))
        x, y = self._pt(d, self.r - 12)
        self.coords(self.needle, self.cx, self.cy, x, y)
        self.itemconfigure(self.needle, state=tk.NORMAL)
        self.itemconfigure(self.value_text, text=f"{deg:+.2f}\u00b0", fill="#222")


class Led(tk.Canvas):
    def __init__(self, master):
        bg = ttk.Style(master).lookup("TFrame", "background") or "#f0f0f0"
        super().__init__(master, width=16, height=16, highlightthickness=0, bg=bg)
        self.dot = self.create_oval(2, 2, 14, 14, fill="#cccccc", outline="#999999")

    def set(self, color):
        self.itemconfigure(self.dot, fill=color)


# ============================================================================
#  Main application
# ============================================================================
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(f"{APP_TITLE}  v{APP_VERSION}")
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        w, h = min(1180, sw - 40), min(760, sh - 80)
        self.geometry(f"{w}x{h}+{max(0, (sw - w) // 2)}+{max(0, (sh - h) // 3)}")
        self.minsize(min(1000, w), min(640, h))
        if sh < 820 and sys.platform.startswith("win"):
            self.state("zoomed")

        self.gq = queue.Queue()
        self.link = ModbusLink(self.gq)
        self.stats = {"req": 0, "ok": 0, "timeout": 0, "crc": 0, "exception": 0, "bad": 0}
        self.last_live = 0.0

        self._style()
        self._build_toolbar()
        body = ttk.Panedwindow(self, orient=tk.VERTICAL)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 4))
        top = ttk.Frame(body)
        body.add(top, weight=4)
        self._build_live(top)
        self._build_tabs(top)
        self._build_console(body)
        self.status = ttk.Label(self, text="Select the RS485 adapter's COM port and click Connect.",
                                relief=tk.SUNKEN, anchor="w", padding=(8, 3))
        self.status.pack(fill=tk.X, side=tk.BOTTOM)

        self.refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(30, self._poll_queue)
        self.after(200, self._poll_tick)

    # ------------------------------------------------------------------ style
    def _style(self):
        st = ttk.Style(self)
        if sys.platform.startswith("win") and "vista" in st.theme_names():
            st.theme_use("vista")
        elif "clam" in st.theme_names():
            st.theme_use("clam")
        st.configure("Head.TLabel", font=("Segoe UI", 10, "bold"))
        st.configure("Cal.TButton", font=("Segoe UI", 10, "bold"), padding=(10, 6))
        st.configure("Danger.TButton", foreground=C_ERR)
        st.configure("Small.TButton", padding=(6, 0))
        st.configure("TNotebook.Tab", padding=(14, 5))

    # ---------------------------------------------------------------- toolbar
    def _build_toolbar(self):
        bar = ttk.Frame(self, padding=(8, 8, 8, 2))
        bar.pack(fill=tk.X)
        ttk.Label(bar, text="Port:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=30)
        self.port_cb.pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="Refresh", command=self.refresh_ports).pack(side=tk.LEFT)
        self.conn_btn = ttk.Button(bar, text="Connect", command=self.toggle_connect, width=12)
        self.conn_btn.pack(side=tk.LEFT, padx=(12, 6))
        self.conn_lbl = ttk.Label(bar, text="\u25cf Disconnected", foreground=C_ERR,
                                  font=("Segoe UI", 10, "bold"))
        self.conn_lbl.pack(side=tk.LEFT, padx=6)

        bar2 = ttk.Frame(self, padding=(8, 2, 8, 6))
        bar2.pack(fill=tk.X)

        def combo(label, var, values, width):
            ttk.Label(bar2, text=label).pack(side=tk.LEFT, padx=(0, 3))
            ttk.Combobox(bar2, textvariable=var, values=values, width=width,
                         state="readonly").pack(side=tk.LEFT, padx=(0, 10))

        self.baud_var = tk.StringVar(value="115200")
        combo("Baud:", self.baud_var, BAUD_RATES, 8)
        self.parity_var = tk.StringVar(value="None")
        combo("Parity:", self.parity_var, list(PARITIES), 6)
        self.stop_var = tk.StringVar(value="1")
        combo("Stop bits:", self.stop_var, ["1", "2"], 3)
        ttk.Label(bar2, text="Slave ID:").pack(side=tk.LEFT, padx=(0, 3))
        self.slave_var = tk.StringVar(value="1")
        ttk.Spinbox(bar2, from_=1, to=247, textvariable=self.slave_var, width=4).pack(side=tk.LEFT, padx=(0, 10))
        ttk.Label(bar2, text="Timeout read/write:").pack(side=tk.LEFT, padx=(0, 3))
        self.to_read = tk.StringVar(value="100")
        ttk.Spinbox(bar2, from_=20, to=5000, increment=10, textvariable=self.to_read, width=5).pack(side=tk.LEFT)
        ttk.Label(bar2, text="/").pack(side=tk.LEFT, padx=2)
        self.to_write = tk.StringVar(value="500")
        ttk.Spinbox(bar2, from_=20, to=5000, increment=50, textvariable=self.to_write, width=5).pack(side=tk.LEFT)
        ttk.Label(bar2, text="ms").pack(side=tk.LEFT, padx=(3, 10))
        self.echo_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar2, text="Adapter echoes TX", variable=self.echo_var,
                        command=lambda: setattr(self.link, "echo", self.echo_var.get())).pack(side=tk.LEFT)

    # ------------------------------------------------------------- live panel
    def _build_live(self, parent):
        lf = ttk.LabelFrame(parent, text=" Live readings ", padding=8)
        lf.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8), pady=4)
        ttk.Label(lf, text="Rudder angle (input register 0)", style="Head.TLabel").pack(anchor="w")
        self.gauge = RudderGauge(lf)
        self.gauge.pack(anchor="w")

        sb = ttk.Frame(lf, padding=(0, 4, 0, 0))
        sb.pack(fill=tk.X)
        ttk.Label(sb, text="Status bits", style="Head.TLabel").grid(row=0, column=0, columnspan=2, sticky="w")
        self.status_hex = ttk.Label(sb, text="----", font=("Consolas", 10, "bold"))
        self.status_hex.grid(row=0, column=2, sticky="e")
        self.leds = []
        for i, (mask, text) in enumerate(STATUS_BITS):
            led = Led(sb)
            led.grid(row=1 + i, column=0, padx=(0, 6), pady=1)
            ttk.Label(sb, text=f"bit {i}  {text}", wraplength=290).grid(row=1 + i, column=1, columnspan=2,
                                                                        sticky="w")
            self.leds.append(led)
        self.fault_lbl = ttk.Label(lf, text="", font=("Segoe UI", 11, "bold"))
        self.fault_lbl.pack(anchor="w", pady=(4, 0))

        pl = ttk.Frame(lf, padding=(0, 6, 0, 0))
        pl.pack(fill=tk.X)
        self.poll_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(pl, text="Poll every", variable=self.poll_var).pack(side=tk.LEFT)
        self.poll_ms = tk.StringVar(value="250")
        ttk.Spinbox(pl, from_=50, to=10000, increment=50, textvariable=self.poll_ms, width=6).pack(side=tk.LEFT, padx=4)
        ttk.Label(pl, text="ms").pack(side=tk.LEFT)
        self.poll_what = tk.StringVar(value="2")
        ttk.Radiobutton(pl, text="Angle+status", value="2", variable=self.poll_what).pack(side=tk.LEFT, padx=(10, 0))
        ttk.Radiobutton(pl, text="All 7", value="7", variable=self.poll_what).pack(side=tk.LEFT, padx=4)

        st = ttk.Frame(lf, padding=(0, 4, 0, 0))
        st.pack(fill=tk.X)
        self.stats_lbl = ttk.Label(st, text="", foreground=C_MUTED)
        self.stats_lbl.pack(side=tk.LEFT)
        ttk.Button(st, text="Reset", style="Small.TButton", width=6,
                   command=self.reset_stats).pack(side=tk.RIGHT)
        self.update_stats()

    # ------------------------------------------------------------------- tabs
    def _build_tabs(self, parent):
        self.nb = ttk.Notebook(parent)
        self.nb.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, pady=4)
        self._tab_inputs(self.nb)
        self._tab_settings(self.nb)
        self._tab_errors(self.nb)
        self._tab_frames(self.nb)

    def _tab_inputs(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Input registers (04)")
        heads = ["Addr", "Name", "", "Raw", "Value"]
        for c, h in enumerate(heads):
            ttk.Label(t, text=h, style="Head.TLabel").grid(row=0, column=c, sticky="w", padx=4)
        self.in_raw, self.in_val = [], []
        for i, (addr, name, unit) in enumerate(INPUT_REGS):
            r = i + 1
            ttk.Label(t, text=f"{addr:04X}", font=("Consolas", 10)).grid(row=r, column=0, sticky="w", padx=4)
            ttk.Label(t, text=f"{name}").grid(row=r, column=1, sticky="w", padx=4)
            ttk.Button(t, text="Read", width=6, style="Small.TButton",
                       command=lambda a=addr: self.read_inputs(a, 1)).grid(row=r, column=2, padx=4, pady=2)
            raw = ttk.Label(t, text="----", font=("Consolas", 10, "bold"), width=6)
            raw.grid(row=r, column=3, sticky="w", padx=4)
            val = ttk.Label(t, text="--", font=("Segoe UI", 10, "bold"), width=26)
            val.grid(row=r, column=4, sticky="w", padx=4)
            self.in_raw.append(raw)
            self.in_val.append(val)
        b = ttk.Frame(t, padding=(0, 12, 0, 0))
        b.grid(row=len(INPUT_REGS) + 1, column=0, columnspan=5, sticky="w")
        ttk.Button(b, text="Read angle + status (0-1)", style="Cal.TButton",
                   command=lambda: self.read_inputs(0, 2)).pack(side=tk.LEFT)
        ttk.Button(b, text="Read all 7 (0-6)", style="Cal.TButton",
                   command=lambda: self.read_inputs(0, 7)).pack(side=tk.LEFT, padx=8)
        ttk.Label(t, text="Rudder angle: signed, \u00f7100 deg. -32768 (8000 hex) = invalid. "
                          "Status bit 0 = 0 means the angle is not valid (fault).",
                  foreground=C_MUTED, wraplength=520).grid(row=len(INPUT_REGS) + 2, column=0, columnspan=5,
                                                           sticky="w", pady=(10, 0))

    def _tab_settings(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Settings & calibration (03/06)")

        cur = ttk.LabelFrame(t, text=" Holding registers ", padding=(10, 6))
        cur.pack(fill=tk.X)
        for c, h in enumerate(["Addr", "Name", "On device", "New value", ""]):
            ttk.Label(cur, text=h, style="Head.TLabel").grid(row=0, column=c, sticky="w", padx=4)

        ttk.Label(cur, text="0000", font=("Consolas", 10)).grid(row=1, column=0, sticky="w", padx=4)
        ttk.Label(cur, text="Centre angle").grid(row=1, column=1, sticky="w", padx=4)
        self.h_centre = ttk.Label(cur, text="--", font=("Segoe UI", 10, "bold"), width=15)
        self.h_centre.grid(row=1, column=2, sticky="w", padx=4)
        f = ttk.Frame(cur)
        f.grid(row=1, column=3, sticky="w", padx=4)
        self.centre_new = tk.StringVar(value="180.00")
        ttk.Entry(f, textvariable=self.centre_new, width=8).pack(side=tk.LEFT)
        ttk.Label(f, text="deg", foreground=C_MUTED).pack(side=tk.LEFT, padx=4)
        ttk.Button(cur, text="Write", width=7, command=self.write_centre).grid(row=1, column=4, padx=4, pady=3)

        ttk.Label(cur, text="0001", font=("Consolas", 10)).grid(row=2, column=0, sticky="w", padx=4)
        ttk.Label(cur, text="Direction").grid(row=2, column=1, sticky="w", padx=4)
        self.h_dir = ttk.Label(cur, text="--", font=("Segoe UI", 10, "bold"), width=16)
        self.h_dir.grid(row=2, column=2, sticky="w", padx=4)
        f = ttk.Frame(cur)
        f.grid(row=2, column=3, sticky="w", padx=4)
        self.dir_new = tk.StringVar(value="0")
        ttk.Radiobutton(f, text="Normal (0)", value="0", variable=self.dir_new).pack(side=tk.LEFT)
        ttk.Radiobutton(f, text="Reversed (1)", value="1", variable=self.dir_new).pack(side=tk.LEFT, padx=6)
        ttk.Button(cur, text="Write", width=7, command=self.write_dir).grid(row=2, column=4, padx=4, pady=3)

        ttk.Label(cur, text="0002", font=("Consolas", 10)).grid(row=3, column=0, sticky="w", padx=4)
        ttk.Label(cur, text="Command").grid(row=3, column=1, sticky="w", padx=4)
        self.h_cmd = ttk.Label(cur, text="--", font=("Segoe UI", 10, "bold"), width=16)
        self.h_cmd.grid(row=3, column=2, sticky="w", padx=4)
        ttk.Label(cur, text="5A5A = set centre here", foreground=C_MUTED).grid(row=3, column=3, sticky="w", padx=4)

        b = ttk.Frame(cur, padding=(0, 8, 0, 0))
        b.grid(row=4, column=0, columnspan=5, sticky="w")
        ttk.Button(b, text="Read all 3", command=lambda: self.read_holding(0, 3)).pack(side=tk.LEFT)
        ttk.Label(cur, text="Centre: 60.00 to 300.00 deg.  Direction: 0 = normal, 1 = reversed.",
                  foreground=C_MUTED).grid(row=5, column=0, columnspan=5, sticky="w", pady=(6, 0))
        ttk.Button(b, text="Restore default centre (180.00\u00b0)", style="Danger.TButton",
                   command=self.restore_centre).pack(side=tk.LEFT, padx=8)

        cal = ttk.LabelFrame(t, text=" Calibrate centre with the sensor ", padding=(10, 8))
        cal.pack(fill=tk.X, pady=(8, 0))
        ttk.Label(cal, text="1. Put the rudder at its centre (midships) position.").grid(row=0, column=0, sticky="w")
        ttk.Label(cal, text="2. Click the button. The present sensor angle becomes the new centre.").grid(
            row=1, column=0, sticky="w")
        ttk.Button(cal, text="Set present position as centre", style="Cal.TButton",
                   command=self.set_centre_here).grid(row=2, column=0, sticky="w", pady=(8, 0))
        ttk.Label(cal, text="Sends 01 06 00 02 5A 5A. Settings are kept after power-off.",
                  foreground=C_MUTED, wraplength=520).grid(row=3, column=0, sticky="w", pady=(6, 0))

    def _tab_errors(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Error tests")
        for c, h in enumerate(["Test  (request \u2192 expected reply)", "", "Result", "Received"]):
            ttk.Label(t, text=h, style="Head.TLabel").grid(row=1, column=c, sticky="w", padx=4)
        self.err_rx, self.err_res = [], []
        for i, (name, req, exp, risky) in enumerate(ERROR_TESTS):
            r = i + 2
            f = ttk.Frame(t)
            f.grid(row=r, column=0, sticky="w", padx=4, pady=0)
            ttk.Label(f, text=name + (" *" if risky else "")).pack(anchor="w")
            ttk.Label(f, text=f"{req} \u2192 {exp or 'No reply'}", font=("Consolas", 8),
                      foreground=C_MUTED).pack(anchor="w")
            ttk.Button(t, text="Run", width=5, style="Small.TButton",
                       command=lambda k=i: self.run_error_test(k)).grid(row=r, column=1, padx=4)
            res = ttk.Label(t, text="", font=("Segoe UI", 9, "bold"), width=5)
            res.grid(row=r, column=2, sticky="w", padx=4)
            rx = ttk.Label(t, text="", font=("Consolas", 8))
            rx.grid(row=r, column=3, sticky="w", padx=4)
            self.err_rx.append(rx)
            self.err_res.append(res)
        b = ttk.Frame(t, padding=(0, 6, 0, 0))
        b.grid(row=len(ERROR_TESTS) + 2, column=0, columnspan=4, sticky="w")
        ttk.Button(b, text="Run all safe tests", style="Cal.TButton", command=self.run_all_errors).pack(side=tk.LEFT)
        ttk.Label(b, text="* Run only with the sensor wire disconnected: with a working sensor it "
                          "really sets the centre.", foreground=C_WARN, wraplength=340).pack(side=tk.LEFT, padx=12)

    def _tab_frames(self, nb):
        t = ttk.Frame(nb, padding=10)
        nb.add(t, text="Raw frames")
        lib = ttk.LabelFrame(t, text=" Documented commands ", padding=(10, 6))
        lib.pack(fill=tk.X)
        self.lib_var = tk.StringVar(value=FRAME_LIBRARY[7][0])
        cb = ttk.Combobox(lib, textvariable=self.lib_var, values=[n for n, _ in FRAME_LIBRARY],
                          state="readonly", width=36)
        cb.grid(row=0, column=0, sticky="w")
        self.lib_hex = ttk.Label(lib, text="", font=("Consolas", 10))
        self.lib_hex.grid(row=1, column=0, sticky="w", pady=(4, 0))
        ttk.Button(lib, text="Send", command=self.send_library).grid(row=0, column=1, padx=8)
        cb.bind("<<ComboboxSelected>>", lambda e: self._lib_changed())
        self._lib_changed()

        cus = ttk.LabelFrame(t, text=" Custom frame (hex) ", padding=(10, 6))
        cus.pack(fill=tk.X, pady=(8, 0))
        self.raw_var = tk.StringVar(value="01 04 00 00 00 02")
        ent = ttk.Entry(cus, textvariable=self.raw_var, width=34, font=("Consolas", 10))
        ent.grid(row=0, column=0, sticky="w")
        ent.bind("<Return>", lambda e: self.send_custom())
        self.raw_crc = tk.BooleanVar(value=True)
        ttk.Checkbutton(cus, text="Append CRC", variable=self.raw_crc,
                        command=self._raw_preview).grid(row=0, column=1, padx=8)
        ttk.Button(cus, text="Send", command=self.send_custom).grid(row=0, column=2, padx=4)
        self.raw_prev = ttk.Label(cus, text="", font=("Consolas", 9), foreground=C_MUTED)
        self.raw_prev.grid(row=1, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self.raw_var.trace_add("write", lambda *a: self._raw_preview())
        self._raw_preview()

        rep = ttk.LabelFrame(t, text=" Last reply ", padding=(10, 6))
        rep.pack(fill=tk.X, pady=(8, 0))
        self.last_tx = ttk.Label(rep, text="TX  --", font=("Consolas", 10))
        self.last_tx.pack(anchor="w")
        self.last_rx = ttk.Label(rep, text="RX  --", font=("Consolas", 10))
        self.last_rx.pack(anchor="w")
        self.last_dec = ttk.Label(rep, text="", font=("Segoe UI", 10, "bold"), wraplength=520, justify=tk.LEFT)
        self.last_dec.pack(anchor="w", pady=(4, 0))

        calc = ttk.LabelFrame(t, text=" Angle \u2194 hex  (type degrees, e.g. -45.00, or 4 hex digits, e.g. EE6C) ",
                              padding=(10, 6))
        calc.pack(fill=tk.X, pady=(8, 0))
        self.calc_var = tk.StringVar(value="-45.00")
        ttk.Entry(calc, textvariable=self.calc_var, width=12).pack(side=tk.LEFT)
        self.calc_out = ttk.Label(calc, text="", font=("Consolas", 10))
        self.calc_out.pack(side=tk.LEFT, padx=10)
        self.calc_var.trace_add("write", lambda *a: self._calc())

        self._calc()

    # ---------------------------------------------------------------- console
    def _build_console(self, paned):
        lf = ttk.LabelFrame(paned, text=" Modbus traffic ", padding=6)
        paned.add(lf, weight=1)
        fr = ttk.Frame(lf)
        fr.pack(fill=tk.BOTH, expand=True)
        self.console = tk.Text(fr, height=4, font=("Consolas", 9), wrap="none", state=tk.DISABLED, bg="#fbfbfb")
        sb = ttk.Scrollbar(fr, command=self.console.yview)
        self.console.configure(yscrollcommand=sb.set)
        self.console.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.console.tag_configure("tx", foreground=C_ACCENT)
        self.console.tag_configure("err", foreground=C_ERR)
        self.console.tag_configure("ok", foreground=C_OK)
        self.console.tag_configure("muted", foreground="#999999")
        row = ttk.Frame(lf, padding=(0, 6, 0, 0))
        row.pack(fill=tk.X)
        self.log_poll = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="Log polling traffic", variable=self.log_poll).pack(side=tk.LEFT)
        ttk.Button(row, text="Clear", command=self.clear_console).pack(side=tk.RIGHT)
        ttk.Button(row, text="Copy log", command=self.copy_log).pack(side=tk.RIGHT, padx=6)

    # ============================================================ connection
    def refresh_ports(self):
        ports = []
        for p in serial.tools.list_ports.comports():
            desc = p.description if p.description and p.description != "n/a" else ""
            ports.append(f"{p.device}  -  {desc}" if desc else p.device)
        self.port_cb["values"] = ports
        if ports and not self.port_var.get():
            pref = [p for p in ports if any(k in p.upper() for k in ("USB", "485", "CH340", "CP210", "FTDI", "FT232"))]
            self.port_var.set((pref or ports)[0])
        self.set_status(f"{len(ports)} serial port(s) found." if ports else
                        "No serial ports found. Plug in the RS485 adapter and click Refresh.")

    def toggle_connect(self):
        if self.link.is_open:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_var.get().split("  -  ")[0].strip()
        if not port:
            messagebox.showwarning(APP_TITLE, "Select a COM port first.")
            return
        try:
            self.link.echo = self.echo_var.get()
            self.link.open(port, int(self.baud_var.get()), PARITIES[self.parity_var.get()],
                           serial.STOPBITS_TWO if self.stop_var.get() == "2" else serial.STOPBITS_ONE)
        except Exception as exc:
            messagebox.showerror(APP_TITLE, f"Could not open {port}:\n\n{exc}")
            return
        fmt = f"{self.baud_var.get()} 8{self.parity_var.get()[0]}{self.stop_var.get()}"
        self.conn_btn.configure(text="Disconnect")
        self.conn_lbl.configure(text=f"\u25cf Connected to {port}  ({fmt})", foreground=C_OK)
        self.log(f"--- opened {port} {fmt}, slave {self.slave()} ---", "muted")
        self.set_status(f"Connected to {port}. Reading the sensor...")
        self.read_inputs(0, 7)
        self.read_holding(0, 3)

    def disconnect(self, reason=None):
        self.poll_var.set(False)
        self.link.close()
        self.conn_btn.configure(text="Connect")
        self.conn_lbl.configure(text="\u25cf Disconnected", foreground=C_ERR)
        self.log("--- closed ---" + (f" ({reason})" if reason else ""), "muted")
        self.set_status("Disconnected." + (f" {reason}" if reason else ""), C_ERR if reason else None)

    def on_close(self):
        self.link.close()
        self.destroy()

    # ============================================================== settings
    def slave(self):
        try:
            v = int(self.slave_var.get())
            return v if 1 <= v <= 247 else 1
        except ValueError:
            return 1

    def _ms(self, var, default):
        try:
            return max(10, int(float(var.get()))) / 1000.0
        except ValueError:
            return default / 1000.0

    # =============================================================== sending
    def submit(self, frame, callback=None, write=False, tag="", quiet=False, expect_reply=True):
        if not self.link.is_open:
            self.set_status("Not connected - select a port and click Connect.", C_ERR)
            return False
        timeout = self._ms(self.to_write if write else self.to_read, 500 if write else 100)
        if not quiet:
            self.log(f"TX  {hexs(frame)}" + (f"   ({tag})" if tag else ""), "tx")
        self.link.submit(frame, timeout, (callback, quiet), expect_reply, tag)
        return True

    def read_inputs(self, start, count, quiet=False):
        self.submit(read_request(self.slave(), 4, start, count),
                    lambda r: self.on_inputs(r, start), tag=f"read input {start}" +
                    (f"-{start + count - 1}" if count > 1 else ""), quiet=quiet)

    def read_holding(self, start, count):
        self.submit(read_request(self.slave(), 3, start, count),
                    lambda r: self.on_holding(r, start), tag=f"read holding {start}" +
                    (f"-{start + count - 1}" if count > 1 else ""))

    def write_reg(self, reg, value, tag):
        self.submit(write_request(self.slave(), reg, value),
                    lambda r: self.on_write(r, reg, value), write=True, tag=tag)

    def write_centre(self):
        s = self.centre_new.get().strip().replace(",", ".")
        try:
            deg = float(s)
        except ValueError:
            messagebox.showwarning(APP_TITLE, "Enter the centre angle in degrees, e.g. 180.00")
            return
        v = int(round(deg * 100))
        if not CENTRE_MIN <= v <= CENTRE_MAX:
            messagebox.showwarning(APP_TITLE, "Centre angle must be between 60.00 and 300.00 degrees.")
            return
        self.write_reg(HOLD_CENTRE, v, f"centre = {v / 100:.2f} deg")

    def write_dir(self):
        v = int(self.dir_new.get())
        self.write_reg(HOLD_DIR, v, "direction " + ("reversed" if v else "normal"))

    def restore_centre(self):
        if messagebox.askyesno(APP_TITLE, "Write the default centre angle (180.00\u00b0)?", icon="warning"):
            self.write_reg(HOLD_CENTRE, CENTRE_DEFAULT, "centre = 180.00 deg (default)")

    def set_centre_here(self):
        if messagebox.askyesno(APP_TITLE, "Set the PRESENT sensor position as the new centre (0\u00b0)?\n\n"
                                          "Make sure the rudder is at midships first.", icon="warning"):
            self.write_reg(HOLD_CMD, CMD_SET_CENTRE, "set present position as centre")

    def send_library(self):
        name = self.lib_var.get()
        frame = bytes.fromhex(dict(FRAME_LIBRARY)[name].replace(" ", ""))
        if "Set present position" in name and not messagebox.askyesno(
                APP_TITLE, "This sets the present sensor position as the new centre. Continue?", icon="warning"):
            return
        self.submit(frame, self.on_raw, write=frame[1] == 6, tag=name.strip())

    def _lib_changed(self):
        self.lib_hex.configure(text=dict(FRAME_LIBRARY)[self.lib_var.get()])

    def _custom_frame(self):
        b = parse_hex(self.raw_var.get())
        if self.raw_crc.get():
            b = add_crc(b)
        return b

    def _raw_preview(self):
        try:
            b = self._custom_frame()
            if not b:
                raise ValueError("empty")
            extra = "" if self.raw_crc.get() else ("   CRC ok" if crc_ok(b) else "   CRC does NOT match")
            self.raw_prev.configure(text=f"Will send: {hexs(b)}{extra}", foreground=C_MUTED)
        except ValueError as exc:
            self.raw_prev.configure(text=f"Not valid hex ({exc})", foreground=C_ERR)

    def send_custom(self):
        try:
            b = self._custom_frame()
        except ValueError as exc:
            messagebox.showwarning(APP_TITLE, f"Not valid hex: {exc}")
            return
        if len(b) < 4:
            messagebox.showwarning(APP_TITLE, "A frame needs at least address, function and CRC.")
            return
        if len(b) >= 6 and b[1] == 6 and b[2:4] == b"\x00\x02" and b[4:6] == b"\x5a\x5a" and not \
                messagebox.askyesno(APP_TITLE, "This frame sets the present sensor position as the new centre. "
                                               "Continue?", icon="warning"):
            return
        self.submit(b, self.on_raw, write=len(b) > 1 and b[1] == 6, tag="custom")

    def run_error_test(self, k):
        name, req, exp, risky = ERROR_TESTS[k]
        if risky and not messagebox.askyesno(
                APP_TITLE, "Run this test ONLY with the sensor wire disconnected.\n\nWith a working sensor, "
                           "this request really sets the present position as the new centre.\n\n"
                           "Is the sensor wire disconnected?", icon="warning"):
            return
        frame = bytes.fromhex(req.replace(" ", ""))
        self.err_rx[k].configure(text="...")
        self.err_res[k].configure(text="")
        self.submit(frame, lambda r, k=k: self.on_error_test(r, k), write=frame[1] == 6,
                    tag=f"error test: {name}", expect_reply=exp is not None)

    def run_all_errors(self):
        for k, t in enumerate(ERROR_TESTS):
            if not t[3]:
                self.run_error_test(k)

    # ============================================================= receiving
    def _poll_queue(self):
        try:
            for _ in range(100):
                kind, data = self.gq.get_nowait()
                if kind == "result":
                    res, (cb, quiet), tag = data
                    self.on_result(res, quiet)
                    if cb:
                        cb(res)
                elif kind == "error":
                    self.disconnect(f"Connection lost: {data}")
        except queue.Empty:
            pass
        self.after(30, self._poll_queue)

    def _poll_tick(self):
        interval = 200
        if self.poll_var.get() and self.link.is_open:
            try:
                interval = max(50, int(float(self.poll_ms.get())))
            except ValueError:
                interval = 250
            if self.link.pending() == 0:
                self.read_inputs(0, int(self.poll_what.get()), quiet=not self.log_poll.get())
        self.after(interval, self._poll_tick)

    def on_result(self, res, quiet):
        self.stats["req"] += 1
        key = res.status if res.status in self.stats else ("ok" if res.status == "sent" else "bad")
        self.stats[key] += 1
        self.update_stats()
        tag = "ok" if res.status in ("ok", "sent") else "err"
        if not quiet or not res.ok:
            if quiet:
                self.log(f"TX  {hexs(res.request)}   (poll)", "tx")
            rx = hexs(res.reply) if res.reply else "(nothing)"
            self.log(f"RX  {rx}   {res.summary()}  [{res.elapsed_ms:.0f} ms]", tag)
        if not res.ok and res.status != "sent":
            self.set_status(res.summary(), C_ERR)
        elif not quiet:
            self.set_status(f"OK  ({res.elapsed_ms:.0f} ms)", C_OK)
        if res.status in ("timeout",) and not quiet:
            self.gauge_fault("NO REPLY")

    def on_inputs(self, res, start):
        if not res.ok:
            if res.status == "timeout":
                self.gauge_fault("NO REPLY")
            return
        for i, v in enumerate(res.registers):
            self.show_input(start + i, v)
        self.last_live = time.time()

    def show_input(self, addr, v):
        if not 0 <= addr < len(INPUT_REGS):
            return
        self.in_raw[addr].configure(text=f"{v:04X}")
        col = "#222"
        if addr == 0:
            a = s16(v)
            if a == ANGLE_INVALID:
                text, col = "INVALID", C_ERR
                self.gauge.set_angle(None, "INVALID")
            else:
                text = f"{a / 100:+.2f}\u00b0"
                self.gauge.set_angle(a / 100)
        elif addr == 1:
            text = self.decode_status(v)
            col = C_OK if v == 1 else (C_WARN if v & 1 else C_ERR)
            self.show_status(v)
        elif addr == 2:
            text = f"{v / 100:.2f}\u00b0"
        elif addr == 3:
            text = f"{v} mV  ({v / 1000:.3f} V)"
        elif addr == 4:
            text = f"{s16(v)} counts  ({s16(v) * 0.125:.1f} mV)"
        elif addr == 5:
            text = "none yet / too old" if v == 65535 else f"{v} ms"
            col = C_ERR if v == 65535 else "#222"
        else:
            text = f"{v >> 8}.{v & 0xFF}"
        self.in_val[addr].configure(text=text, foreground=col)

    def decode_status(self, v):
        if v == 1:
            return "Valid, no faults"
        names = [t.split(" (")[0] for m, t in STATUS_BITS if v & m and m != 1]
        return ("Valid; " if v & 1 else "NOT valid; ") + (", ".join(names) or "no fault bits")

    def show_status(self, v):
        self.status_hex.configure(text=f"{v:04X}")
        for i, (mask, _) in enumerate(STATUS_BITS):
            on = bool(v & mask)
            if mask == 1:
                self.leds[i].set(C_OK if on else C_ERR)
            else:
                self.leds[i].set((C_WARN if mask == 8 else C_ERR) if on else "#dddddd")
        if not v & 1:
            self.fault_lbl.configure(text="\u26a0 SENSOR FAULT - angle not valid", foreground=C_ERR)
        elif v & 8:
            self.fault_lbl.configure(text="Beyond \u00b145\u00b0 - angle held at limit", foreground=C_WARN)
        else:
            self.fault_lbl.configure(text="Angle valid", foreground=C_OK)

    def gauge_fault(self, text):
        self.gauge.set_angle(None, text)
        self.fault_lbl.configure(text=f"\u26a0 {text} from slave {self.slave()}", foreground=C_ERR)

    def on_holding(self, res, start):
        if not res.ok:
            return
        for i, v in enumerate(res.registers):
            a = start + i
            if a == 0:
                self.h_centre.configure(text=f"{v / 100:.2f}\u00b0  ({v:04X})")
                self.centre_new.set(f"{v / 100:.2f}")
            elif a == 1:
                self.h_dir.configure(text={0: "0  Normal", 1: "1  Reversed"}.get(v, f"{v} ?"))
                if v in (0, 1):
                    self.dir_new.set(str(v))
            elif a == 2:
                self.h_cmd.configure(text=f"{v:04X}")

    def on_write(self, res, reg, value):
        if res.ok:
            self.set_status(f"Write OK: register {reg} = {value} ({value:04X}), reply matches request.", C_OK)
            self.read_holding(0, 3)
            self.read_inputs(0, 2)
        elif res.status == "exception":
            messagebox.showwarning(APP_TITLE, f"The sensor rejected the write:\n\n{res.summary()}")

    def on_raw(self, res):
        self.last_tx.configure(text=f"TX  {hexs(res.request)}")
        self.last_rx.configure(text=f"RX  {hexs(res.reply) if res.reply else '(nothing)'}")
        dec = res.summary()
        if res.ok and res.registers:
            fc = res.request[1]
            start = res.request[2] << 8 | res.request[3]
            parts = []
            for i, v in enumerate(res.registers):
                a = start + i
                if fc == 4 and a < len(INPUT_REGS):
                    self.show_input(a, v)
                    parts.append(f"{INPUT_REGS[a][1]} = {self.in_val[a].cget('text')}")
                else:
                    parts.append(f"reg {a} = {v} ({v:04X})")
            if fc == 3:
                self.on_holding(res, start)
            dec += ":  " + ";  ".join(parts)
        elif res.ok and res.request[1] == 6:
            dec += ": write accepted (reply equals request)"
        self.last_dec.configure(text=dec, foreground=C_OK if res.ok else C_ERR)

    def on_error_test(self, res, k):
        name, req, exp, risky = ERROR_TESTS[k]
        got = hexs(res.reply) if res.reply else "No reply"
        self.err_rx[k].configure(text=got)
        if exp is None:
            passed = not res.reply
        else:
            passed = got == exp
        self.err_res[k].configure(text="PASS" if passed else "FAIL", foreground=C_OK if passed else C_ERR)

    # ================================================================ helpers
    def _calc(self):
        s = self.calc_var.get().strip().replace(",", ".")
        try:
            if len(s) == 4 and all(c in "0123456789abcdefABCDEF" for c in s) and not s.lstrip("+-").isdigit():
                v = int(s, 16)
                self.calc_out.configure(text=f"{s.upper()} = {v} unsigned = {s16(v) / 100:+.2f} deg signed")
            else:
                d = float(s)
                v = int(round(d * 100)) & 0xFFFF
                self.calc_out.configure(text=f"{d:+.2f} deg = {int(round(d * 100))} = {v:04X} hex")
        except ValueError:
            self.calc_out.configure(text="")

    def update_stats(self):
        s = self.stats
        self.stats_lbl.configure(text=f"Requests {s['req']}   OK {s['ok']}   Timeouts {s['timeout']}   "
                                      f"CRC {s['crc']}   Exceptions {s['exception']}")

    def reset_stats(self):
        for k in self.stats:
            self.stats[k] = 0
        self.update_stats()

    def log(self, text, tag=None):
        ts = time.strftime("%H:%M:%S")
        self.console.configure(state=tk.NORMAL)
        self.console.insert(tk.END, f"{ts}  {text}\n", (tag,) if tag else ())
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > 3000:
            self.console.delete("1.0", f"{lines - 3000}.0")
        self.console.see(tk.END)
        self.console.configure(state=tk.DISABLED)

    def clear_console(self):
        self.console.configure(state=tk.NORMAL)
        self.console.delete("1.0", tk.END)
        self.console.configure(state=tk.DISABLED)

    def copy_log(self):
        self.clipboard_clear()
        self.clipboard_append(self.console.get("1.0", tk.END))
        self.set_status("Log copied to the clipboard.")

    def set_status(self, text, color=None):
        self.status.configure(text=text, foreground=color or "#222")


def resource_path(name):
    import os
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, name)


def main():
    if sys.platform.startswith("win"):
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    app = App()
    try:
        app.iconbitmap(resource_path("rai_icon.ico"))
    except Exception:
        pass
    if "--selftest" in sys.argv:
        def done():
            import os
            with open(os.path.join(os.getcwd(), "selftest_ok.txt"), "w") as f:
                f.write(f"{APP_TITLE} v{APP_VERSION} started OK; ports: {app.port_cb['values']}; "
                        f"crc(01 04 00 00 00 02) = {hexs(add_crc(bytes.fromhex('010400000002'))[-2:])}\n")
            app.destroy()
        app.after(2000, done)
    app.mainloop()


if __name__ == "__main__":
    main()
