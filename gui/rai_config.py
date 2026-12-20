"""
Rudder Angle Indicator - Configuration Tool
===========================================

Windows/Linux desktop GUI for the ESP32-C3 Rudder Angle + Hydraulic Oil Level
Indicator firmware. Every button sends the matching serial command (the same
commands you would type in a serial terminal), and the replies are parsed to
show live values and the stored calibration.

Requires: Python 3.8+, tkinter, pyserial
Run:      python rai_config.py
"""

import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import serial
import serial.tools.list_ports

APP_TITLE = "Rudder Angle Indicator - Configuration Tool"
APP_VERSION = "1.0"
BAUD_RATES = ["115200", "57600", "38400", "19200", "9600"]
NUM_LEVELS = 13
RUDDER_SPAN = 45.0          # MAX = +45, MIN = -45
NEEDLE_RANGE = 315.0

# Colours
C_OK = "#1b7f3b"
C_WARN = "#b36b00"
C_ERR = "#c0262d"
C_MUTED = "#666666"
C_ACCENT = "#1f5fa8"


# ============================================================================
#  Serial link (background reader thread -> queue)
# ============================================================================
class SerialLink:
    def __init__(self, rx_queue):
        self.q = rx_queue
        self.ser = None
        self._stop = threading.Event()
        self._thread = None

    @property
    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def open(self, port, baud):
        s = serial.Serial()
        s.port = port
        s.baudrate = baud
        s.timeout = 0.1
        s.write_timeout = 1.0
        # Keep DTR/RTS released so opening the port does not reset the board.
        s.dtr = False
        s.rts = False
        s.open()
        self.ser = s
        self._stop.clear()
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=1.0)
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self._thread = None

    def send(self, text):
        if not self.is_open:
            raise IOError("Not connected")
        self.ser.write((text + "\n").encode("ascii", errors="replace"))

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(256)
            except Exception as exc:  # unplugged, etc.
                self.q.put(("error", str(exc)))
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.q.put(("line", line.decode("utf-8", errors="replace").rstrip("\r")))
            if len(buf) > 4096:     # no newline for a long time: flush
                self.q.put(("line", buf.decode("utf-8", errors="replace")))
                buf = b""


# ============================================================================
#  Reply parsers (formats printed by the firmware)
# ============================================================================
RE_MONITOR = re.compile(
    r"RUDDER\s+([+-]?\d+(?:\.\d+)?)\s+deg\s+\(([-\d.]+)\s*V\)\s*\|\s*NEEDLE\s+([\d.]+)\s+deg"
    r"(?:\s*\[(\w+)\])?\s*\|\s*OIL\s+(.*?)\s*\|\s*VDD\s+([\d.]+)\s*V\s*(.*)$")
RE_MON_LEVEL = re.compile(r"LEVEL\s+(\d+)/(\d+)\s+\(\s*(\d+)%\)\s+([-\d.]+)\s*V")
RE_MON_FAULT = re.compile(r"^(.*?)\s+([-\d.]+)\s*V$")
RE_CAL = re.compile(r"^Cal (CENTRE|MAX|MIN)\b.*:\s*([-\d.]+)\s*V")
RE_RUDDER = re.compile(r"^Rudder angle\s*:\s*([+-]?[\d.]+) deg \(unclamped ([+-]?[\d.]+), limit \+-([\d.]+)\)")
RE_METER = re.compile(r"^Centre/Scale/Dir\s*:\s*([\d.]+) deg / ([\d.]+) / ([+-]?\d+), motor reverse (\d)")
RE_THRESH = re.compile(r"^Thresholds\s*:\s*SHORT < ([\d.]+) V, OPEN > ([\d.]+) V")
RE_SUPPLY = re.compile(r"^Supply\s*:.*ratiometric (ON|OFF)")
RE_RAWPINS = re.compile(r"AIN0\s+([-\d.]+).*?AIN1\s+([-\d.]+).*?AIN2\s+([-\d.]+).*?AIN3\s+([-\d.]+)")
RE_FLOATV = re.compile(r"^Float voltage\s*:\s*([-\d.]+) V \(instant\), ([-\d.]+) V")
RE_FLOATR = re.compile(r"^Float resistance\s*:\s*(.*)$")
RE_WIRE = re.compile(r"^Wire state\s*:\s*(.*)$")
RE_NEEDLE = re.compile(r"^Needle\s*:\s*([\d.]+) deg \(target ([\d.]+)\), homed (\w+), mode (\w+)")
RE_LEVEL_ROW = re.compile(r"^\s+(\d{1,2})\s+([-\d.]+)\s+(\S+)\s+([-\d.]+)(\s+<-- current)?\s*$")
RE_LEVELS_TH = re.compile(r"SHORT below ([\d.]+) V, OPEN above ([\d.]+) V")


# ============================================================================
#  Small widgets
# ============================================================================
class RudderGauge(tk.Canvas):
    """Semicircular dial: -45 .. +45 degrees."""

    VIS = 1.6   # visual exaggeration of the dial (45 deg drawn as 72 deg)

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
        import math
        a = math.radians(deg * self.VIS)
        return self.cx + radius * math.sin(a), self.cy - radius * math.cos(a)

    def _draw_face(self):
        import math
        start = 90 - RUDDER_SPAN * self.VIS
        extent = 2 * RUDDER_SPAN * self.VIS
        self.create_arc(self.cx - self.r, self.cy - self.r, self.cx + self.r, self.cy + self.r,
                        start=start, extent=extent, style=tk.ARC, width=3, outline="#444")
        for d in range(-45, 46, 5):
            major = d % 15 == 0
            x1, y1 = self._pt(d, self.r)
            x2, y2 = self._pt(d, self.r - (14 if major else 7))
            self.create_line(x1, y1, x2, y2, width=2 if major else 1, fill="#444")
            if major:
                xt, yt = self._pt(d, self.r - 28)
                self.create_text(xt, yt, text=f"{d:+d}" if d else "0", font=("Segoe UI", 9), fill="#333")
        _ = math

    def set_angle(self, deg):
        if deg is None:
            self.itemconfigure(self.value_text, text="--")
            self.itemconfigure(self.needle, state=tk.HIDDEN)
            return
        d = max(-RUDDER_SPAN - 5, min(RUDDER_SPAN + 5, deg))
        x, y = self._pt(d, self.r - 12)
        self.coords(self.needle, self.cx, self.cy, x, y)
        self.itemconfigure(self.needle, state=tk.NORMAL)
        self.itemconfigure(self.value_text, text=f"{deg:+.1f}\u00b0")


class LevelBar(tk.Canvas):
    """13-segment vertical oil level bar."""

    def __init__(self, master, **kw):
        super().__init__(master, width=70, height=175, bg="white",
                         highlightthickness=1, highlightbackground="#cccccc", **kw)
        self.rects = []
        h = 165 / NUM_LEVELS
        for i in range(NUM_LEVELS):
            y2 = 170 - i * h
            self.rects.append(self.create_rectangle(10, y2 - h + 2, 38, y2, fill="#eeeeee", outline="#bbbbbb"))
            self.create_text(54, y2 - h / 2 + 1, text=str(i + 1), font=("Segoe UI", 7), fill="#555")
        self.set_level(None)

    def set_level(self, level, fault=False):
        for i, r in enumerate(self.rects):
            if fault:
                col = "#f3c7c9"
            elif level is not None and i < level:
                col = "#2e8b57" if level > 2 else "#d08a00"
            else:
                col = "#eeeeee"
            self.itemconfigure(r, fill=col)


def labeled_entry(parent, row, text, width=10, unit=""):
    ttk.Label(parent, text=text).grid(row=row, column=0, sticky="w", padx=(0, 6), pady=3)
    var = tk.StringVar()
    ent = ttk.Entry(parent, textvariable=var, width=width)
    ent.grid(row=row, column=1, sticky="w", pady=3)
    if unit:
        ttk.Label(parent, text=unit, foreground=C_MUTED).grid(row=row, column=2, sticky="w", padx=(3, 8))
    return var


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
            self.state("zoomed")   # small screens: start maximised

        self.rxq = queue.Queue()
        self.link = SerialLink(self.rxq)
        self.last_monitor = 0.0

        self._style()
        self._build_toolbar()
        body = ttk.Panedwindow(self, orient=tk.VERTICAL)
        body.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 4))
        top = ttk.Frame(body)
        body.add(top, weight=4)
        self._build_live(top)
        self._build_tabs(top)
        self._build_console(body)
        self._build_statusbar()

        self.refresh_ports()
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(50, self._poll_rx)
        self.after(1000, self._watchdog)

    # ------------------------------------------------------------------ style
    def _style(self):
        st = ttk.Style(self)
        if sys.platform.startswith("win") and "vista" in st.theme_names():
            st.theme_use("vista")
        elif "clam" in st.theme_names():
            st.theme_use("clam")
        st.configure("Big.TLabel", font=("Segoe UI", 16, "bold"))
        st.configure("Head.TLabel", font=("Segoe UI", 10, "bold"))
        st.configure("Cal.TButton", font=("Segoe UI", 10, "bold"), padding=(10, 6))
        st.configure("Danger.TButton", foreground=C_ERR)
        st.configure("Small.TButton", padding=(6, 0))
        st.configure("TNotebook.Tab", padding=(14, 5))

    # ---------------------------------------------------------------- toolbar
    def _build_toolbar(self):
        bar = ttk.Frame(self, padding=(8, 8, 8, 6))
        bar.pack(fill=tk.X)
        ttk.Label(bar, text="Port:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=34)
        self.port_cb.pack(side=tk.LEFT, padx=(4, 4))
        ttk.Button(bar, text="Refresh", command=self.refresh_ports).pack(side=tk.LEFT)
        ttk.Label(bar, text="Baud:").pack(side=tk.LEFT, padx=(14, 4))
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(bar, textvariable=self.baud_var, values=BAUD_RATES, width=8,
                     state="readonly").pack(side=tk.LEFT)
        self.conn_btn = ttk.Button(bar, text="Connect", command=self.toggle_connect, width=12)
        self.conn_btn.pack(side=tk.LEFT, padx=(14, 6))
        self.conn_lbl = ttk.Label(bar, text="\u25cf Disconnected", foreground=C_ERR,
                                  font=("Segoe UI", 10, "bold"))
        self.conn_lbl.pack(side=tk.LEFT, padx=6)
        ttk.Button(bar, text="Read all settings", command=self.read_all).pack(side=tk.RIGHT)

    # ------------------------------------------------------------- live panel
    def _build_live(self, parent):
        lf = ttk.LabelFrame(parent, text=" Live readings ", padding=8)
        lf.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8), pady=4)

        row = ttk.Frame(lf)
        row.pack(fill=tk.X)
        g = ttk.Frame(row)
        g.pack(side=tk.LEFT)
        ttk.Label(g, text="Rudder angle", style="Head.TLabel").pack(anchor="w")
        self.gauge = RudderGauge(g)
        self.gauge.pack()
        o = ttk.Frame(row)
        o.pack(side=tk.LEFT, padx=(10, 0))
        ttk.Label(o, text="Oil level", style="Head.TLabel").pack(anchor="w")
        self.levelbar = LevelBar(o)
        self.levelbar.pack()

        grid = ttk.Frame(lf, padding=(0, 8, 0, 0))
        grid.pack(fill=tk.X)
        self.live = {}
        items = [("rudder", "Rudder"), ("sensv", "Rudder sensor"), ("needle", "Needle position"),
                 ("oil", "Oil level"), ("oilv", "Float voltage"), ("vdd", "Supply (VDD)"),
                 ("mode", "Mode")]
        for i, (key, text) in enumerate(items):
            ttk.Label(grid, text=text + ":").grid(row=i, column=0, sticky="w", pady=1)
            lbl = ttk.Label(grid, text="--", font=("Segoe UI", 10, "bold"))
            lbl.grid(row=i, column=1, sticky="w", padx=(8, 0), pady=1)
            self.live[key] = lbl
        self.oil_state_lbl = ttk.Label(lf, text="", font=("Segoe UI", 11, "bold"),
                                       wraplength=380, justify=tk.LEFT)
        self.oil_state_lbl.pack(fill=tk.X, pady=(6, 0))

    # ------------------------------------------------------------------- tabs
    def _build_tabs(self, parent):
        nb = ttk.Notebook(parent)
        nb.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, pady=4)
        self._tab_rudder(nb)
        self._tab_float(nb)
        self._tab_meter(nb)
        self._tab_device(nb)

    def _tab_rudder(self, nb):
        t = ttk.Frame(nb, padding=12)
        nb.add(t, text="Rudder calibration")

        steps = ttk.LabelFrame(t, text=" Calibrate with the sensor (recommended) ", padding=(10, 6))
        steps.pack(fill=tk.X)
        rows = [
            ("1.", "Put the rudder sensor at the CENTRE position", "needle moves to 180\u00b0",
             "Set CENTRE  (0\u00b0)", "CENTRE"),
            ("2.", "Turn the sensor to the +45\u00b0 (MAX) position", "needle moves to 225\u00b0",
             "Set MAX  (+45\u00b0)", "MAX"),
            ("3.", "Turn the sensor to the -45\u00b0 (MIN) position", "needle moves to 135\u00b0",
             "Set MIN  (-45\u00b0)", "MIN"),
        ]
        for i, (n, txt, note, btn, cmd) in enumerate(rows):
            ttk.Label(steps, text=n, style="Head.TLabel").grid(row=i, column=0, sticky="w", pady=3)
            f = ttk.Frame(steps)
            f.grid(row=i, column=1, sticky="w", padx=6)
            ttk.Label(f, text=txt).pack(anchor="w")
            ttk.Label(f, text=note, foreground=C_MUTED).pack(anchor="w")
            ttk.Button(steps, text=btn, style="Cal.TButton", width=18,
                       command=lambda c=cmd: self.send_and_refresh(c)).grid(row=i, column=2, padx=8, pady=3)
        ttk.Label(steps, text="Each step averages 32 readings and is saved to the device automatically.",
                  foreground=C_MUTED).grid(row=3, column=0, columnspan=3, sticky="w", pady=(6, 0))

        cur = ttk.LabelFrame(t, text=" Stored calibration voltages ", padding=(10, 6))
        cur.pack(fill=tk.X, pady=(10, 0))
        ttk.Label(cur, text="Point", style="Head.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Label(cur, text="On device", style="Head.TLabel").grid(row=0, column=1, sticky="w", padx=10)
        ttk.Label(cur, text="New value (V)", style="Head.TLabel").grid(row=0, column=2, sticky="w")
        self.cal_lbl, self.cal_new = {}, {}
        for i, (key, text) in enumerate([("CENTRE", "CENTRE  (0\u00b0)"), ("MAX", "MAX  (+45\u00b0)"),
                                          ("MIN", "MIN  (-45\u00b0)")], start=1):
            ttk.Label(cur, text=text).grid(row=i, column=0, sticky="w", pady=3)
            lbl = ttk.Label(cur, text="--", font=("Consolas", 10, "bold"))
            lbl.grid(row=i, column=1, sticky="w", padx=10)
            self.cal_lbl[key] = lbl
            var = tk.StringVar()
            ttk.Entry(cur, textvariable=var, width=10).grid(row=i, column=2, sticky="w")
            ttk.Button(cur, text="Write", width=8,
                       command=lambda k=key, v=var: self.write_angle(k, v)).grid(row=i, column=3, padx=6)
            self.cal_new[key] = var
        ttk.Label(cur, text="Type a voltage and click Write to enter a value by hand.",
                  foreground=C_MUTED).grid(row=4, column=0, columnspan=4, sticky="w", pady=(6, 0))

        bot = ttk.Frame(cur, padding=(24, 0, 0, 0))
        bot.grid(row=1, column=4, rowspan=3, sticky="n")
        ttk.Button(bot, text="Read from device", command=lambda: self.send("STATUS")).pack(fill=tk.X)
        ttk.Button(bot, text="Restore defaults", style="Danger.TButton",
                   command=lambda: self.confirm_send(
                       "DEFAULTS ANGLE",
                       "Restore the default rudder calibration?\n\nCENTRE 1.650 V, MAX 2.0625 V, MIN 1.2375 V"
                   )).pack(fill=tk.X, pady=(6, 0))

    def _tab_float(self, nb):
        t = ttk.Frame(nb, padding=12)
        nb.add(t, text="Float sensor (13 levels)")

        top = ttk.Frame(t)
        top.pack(fill=tk.X)
        ttk.Label(top, text="Put the float at a level and click \u201cRecord\u201d on that row, "
                            "or type a voltage and click \u201cWrite\u201d.",
                  foreground=C_MUTED).pack(side=tk.LEFT)

        mid = ttk.Frame(t, padding=(0, 6, 0, 0))
        mid.pack(fill=tk.BOTH, expand=True)
        tbl = ttk.Frame(mid)
        tbl.pack(side=tk.LEFT, anchor="n")
        side = ttk.Frame(mid, padding=(12, 0, 0, 0))
        side.pack(side=tk.LEFT, anchor="n", fill=tk.X)
        heads = ["Level", "On device", "\u2248 Ohm", "", "New (V)", "", "Default"]
        for c, h in enumerate(heads):
            ttk.Label(tbl, text=h, style="Head.TLabel").grid(row=0, column=c, sticky="w", padx=4)
        self.lv_lbl, self.lv_ohm, self.lv_new, self.lv_def, self.lv_name = [], [], [], [], []
        for i in range(NUM_LEVELS):
            r = i + 1
            name = ttk.Label(tbl, text=f"{i + 1:2d}", font=("Consolas", 10, "bold"))
            name.grid(row=r, column=0, sticky="w", padx=4)
            lv = ttk.Label(tbl, text="--", font=("Consolas", 10))
            lv.grid(row=r, column=1, sticky="w", padx=4)
            oh = ttk.Label(tbl, text="--", font=("Consolas", 10), foreground=C_MUTED)
            oh.grid(row=r, column=2, sticky="w", padx=4)
            ttk.Button(tbl, text="Record", width=8, style="Small.TButton",
                       command=lambda n=i + 1: self.send_and_refresh(f"LEVEL {n}", levels=True)
                       ).grid(row=r, column=3, padx=4, pady=1)
            var = tk.StringVar()
            ttk.Entry(tbl, textvariable=var, width=7).grid(row=r, column=4, sticky="w", padx=4)
            ttk.Button(tbl, text="Write", width=6, style="Small.TButton",
                       command=lambda n=i + 1, v=var: self.write_level(n, v)).grid(row=r, column=5, padx=4)
            df = ttk.Label(tbl, text="--", font=("Consolas", 10), foreground=C_MUTED)
            df.grid(row=r, column=6, sticky="w", padx=4)
            self.lv_name.append(name)
            self.lv_lbl.append(lv)
            self.lv_ohm.append(oh)
            self.lv_new.append(var)
            self.lv_def.append(df)

        th = ttk.LabelFrame(side, text=" Wire fault thresholds ", padding=8)
        th.pack(fill=tk.X)
        self.short_var = labeled_entry(th, 0, "Short below", width=7, unit="V")
        ttk.Button(th, text="Write", width=7, command=lambda: self.write_thresh("SHORTV", self.short_var)
                   ).grid(row=0, column=3, padx=4)
        self.open_var = labeled_entry(th, 1, "Open above", width=7, unit="V")
        ttk.Button(th, text="Write", width=7, command=lambda: self.write_thresh("OPENV", self.open_var)
                   ).grid(row=1, column=3, padx=4)
        ttk.Label(th, text="0 V = wire shorted\n~3.3 V = wire disconnected",
                  foreground=C_MUTED, justify=tk.LEFT).grid(row=2, column=0, columnspan=4, sticky="w", pady=(4, 0))

        bot = ttk.Frame(side, padding=(0, 12, 0, 0))
        bot.pack(fill=tk.X)
        ttk.Button(bot, text="Read levels from device", command=lambda: self.send("LEVELS")
                   ).pack(fill=tk.X)
        ttk.Button(bot, text="Restore default level table", style="Danger.TButton",
                   command=lambda: self.confirm_send("DEFAULTS LEVEL",
                                                     "Restore the default 13-level table and fault thresholds?\n\n"
                                                     "All recorded level voltages will be replaced."
                                                     )).pack(fill=tk.X, pady=(6, 0))

    def _tab_meter(self, nb):
        t = ttk.Frame(nb, padding=12)
        nb.add(t, text="Meter & motor")

        cfg = ttk.LabelFrame(t, text=" Meter settings ", padding=(10, 6))
        cfg.pack(fill=tk.X)
        self.m_centre = labeled_entry(cfg, 0, "Needle angle for rudder 0", unit="deg  (default 180)")
        ttk.Button(cfg, text="Write", width=7,
                   command=lambda: self.write_num("METER CENTRE", self.m_centre, 0, NEEDLE_RANGE)
                   ).grid(row=0, column=3, padx=4)
        self.m_scale = labeled_entry(cfg, 1, "Needle degrees per rudder degree", unit="(default 1.0)")
        ttk.Button(cfg, text="Write", width=7,
                   command=lambda: self.write_num("METER SCALE", self.m_scale, 0.001, 5)
                   ).grid(row=1, column=3, padx=4)
        self.m_limit = labeled_entry(cfg, 2, "Limit displayed rudder angle to \u00b1", unit="deg  (default 45)")
        ttk.Button(cfg, text="Write", width=7,
                   command=lambda: self.write_num("METER LIMIT", self.m_limit, 0.1, 180)
                   ).grid(row=2, column=3, padx=4)

        ttk.Label(cfg, text="Needle direction").grid(row=3, column=0, sticky="w", pady=6)
        self.m_dir = tk.StringVar(value="1")
        d = ttk.Frame(cfg)
        d.grid(row=3, column=1, columnspan=2, sticky="w")
        ttk.Radiobutton(d, text="Normal", value="1", variable=self.m_dir).pack(side=tk.LEFT)
        ttk.Radiobutton(d, text="Reversed", value="-1", variable=self.m_dir).pack(side=tk.LEFT, padx=8)
        ttk.Button(cfg, text="Write", width=7,
                   command=lambda: self.send_and_refresh(f"METER DIR {self.m_dir.get()}")
                   ).grid(row=3, column=3, padx=4)

        ttk.Label(cfg, text="Motor coil sequence").grid(row=4, column=0, sticky="w", pady=6)
        self.m_rev = tk.StringVar(value="0")
        d = ttk.Frame(cfg)
        d.grid(row=4, column=1, columnspan=2, sticky="w")
        ttk.Radiobutton(d, text="Normal", value="0", variable=self.m_rev).pack(side=tk.LEFT)
        ttk.Radiobutton(d, text="Reversed", value="1", variable=self.m_rev).pack(side=tk.LEFT, padx=8)
        ttk.Button(cfg, text="Write", width=7, command=self.write_motor_rev).grid(row=4, column=3, padx=4)
        ttk.Label(cfg, text="Use \u201cReversed\u201d if homing drives the needle away from its stop.",
                  foreground=C_MUTED).grid(row=5, column=0, columnspan=4, sticky="w")

        test = ttk.LabelFrame(t, text=" Needle test (stops rudder tracking until AUTO) ", padding=(10, 6))
        test.pack(fill=tk.X, pady=(10, 0))
        self.test_var = tk.DoubleVar(value=180.0)
        self.test_lbl = ttk.Label(test, text="180.0\u00b0", width=7, font=("Segoe UI", 11, "bold"))
        sc = ttk.Scale(test, from_=0, to=NEEDLE_RANGE, variable=self.test_var, length=380)
        self.test_var.trace_add("write", lambda *a: self.test_lbl.configure(
            text=f"{self.test_var.get():.1f}\u00b0"))
        sc.grid(row=0, column=0, columnspan=5, sticky="we")
        self.test_lbl.grid(row=0, column=5, padx=6)
        ttk.Button(test, text="Move needle", command=self.test_move).grid(row=0, column=6, padx=4)
        q = ttk.Frame(test)
        q.grid(row=1, column=0, columnspan=7, sticky="w", pady=(8, 0))
        for deg in (0, 135, 180, 225, 315):
            ttk.Button(q, text=f"{deg}\u00b0", width=6,
                       command=lambda x=deg: (self.test_var.set(x), self.test_move())
                       ).pack(side=tk.LEFT, padx=(0, 4))
        act = ttk.Frame(test)
        act.grid(row=2, column=0, columnspan=7, sticky="w", pady=(10, 0))
        ttk.Button(act, text="Full sweep test", command=lambda: self.send("SWEEP")).pack(side=tk.LEFT)
        ttk.Button(act, text="Home needle", command=lambda: self.send("HOME")).pack(side=tk.LEFT, padx=6)
        ttk.Button(act, text="Resume rudder tracking (AUTO)", style="Cal.TButton",
                   command=lambda: self.send("AUTO")).pack(side=tk.LEFT, padx=6)

    def _tab_device(self, nb):
        t = ttk.Frame(nb, padding=12)
        nb.add(t, text="Device")

        info = ttk.LabelFrame(t, text=" Diagnostics ", padding=10)
        info.pack(fill=tk.X)
        ttk.Button(info, text="Detailed status", command=lambda: self.send("STATUS")).grid(row=0, column=0, padx=(0, 6))
        ttk.Button(info, text="Raw ADC voltages", command=lambda: self.send("RAW")).grid(row=0, column=1, padx=6)
        ttk.Button(info, text="Command list (HELP)", command=lambda: self.send("HELP")).grid(row=0, column=2, padx=6)
        self.raw_lbls = {}
        for i, (k, txt) in enumerate([("AIN0", "AIN0  rudder sensor"), ("AIN1", "AIN1  float sensor"),
                                       ("AIN2", "AIN2  GND reference"), ("AIN3", "AIN3  VDD reference")]):
            ttk.Label(info, text=txt).grid(row=1 + i, column=0, sticky="w", pady=2)
            lbl = ttk.Label(info, text="--", font=("Consolas", 10, "bold"))
            lbl.grid(row=1 + i, column=1, sticky="w", padx=6)
            self.raw_lbls[k] = lbl

        ratio = ttk.LabelFrame(t, text=" Supply correction ", padding=10)
        ratio.pack(fill=tk.X, pady=(12, 0))
        self.ratio_var = tk.StringVar(value="ON")
        ttk.Radiobutton(ratio, text="ON (correct readings using measured VDD on AIN3)", value="ON",
                        variable=self.ratio_var).grid(row=0, column=0, sticky="w")
        ttk.Radiobutton(ratio, text="OFF", value="OFF", variable=self.ratio_var).grid(row=1, column=0, sticky="w")
        ttk.Button(ratio, text="Write", width=7,
                   command=lambda: self.send_and_refresh(f"RATIO {self.ratio_var.get()}")
                   ).grid(row=0, column=1, rowspan=2, padx=10)

        mem = ttk.LabelFrame(t, text=" Settings memory ", padding=10)
        mem.pack(fill=tk.X, pady=(12, 0))
        ttk.Button(mem, text="Save to flash", command=lambda: self.send("SAVE")).grid(row=0, column=0, padx=(0, 6))
        ttk.Button(mem, text="Reload from flash", command=lambda: self.send_and_refresh("LOAD", levels=True)
                   ).grid(row=0, column=1, padx=6)
        ttk.Button(mem, text="Factory defaults (everything)", style="Danger.TButton",
                   command=lambda: self.confirm_send(
                       "DEFAULTS ALL",
                       "Reset EVERYTHING to factory defaults?\n\n"
                       "Rudder calibration, all 13 float levels, thresholds and meter settings "
                       "will be lost.", levels=True)).grid(row=0, column=2, padx=6)
        ttk.Label(mem, text="Calibration and settings are saved automatically when written.",
                  foreground=C_MUTED).grid(row=1, column=0, columnspan=3, sticky="w", pady=(8, 0))

    # ---------------------------------------------------------------- console
    def _build_console(self, paned):
        lf = ttk.LabelFrame(paned, text=" Serial console ", padding=6)
        paned.add(lf, weight=1)
        txt_frame = ttk.Frame(lf)
        txt_frame.pack(fill=tk.BOTH, expand=True)
        self.console = tk.Text(txt_frame, height=5, font=("Consolas", 9), wrap="none",
                               state=tk.DISABLED, bg="#fbfbfb")
        sb = ttk.Scrollbar(txt_frame, command=self.console.yview)
        self.console.configure(yscrollcommand=sb.set)
        self.console.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.console.tag_configure("tx", foreground=C_ACCENT)
        self.console.tag_configure("err", foreground=C_ERR)
        self.console.tag_configure("ok", foreground=C_OK)
        self.console.tag_configure("muted", foreground="#999999")

        row = ttk.Frame(lf, padding=(0, 6, 0, 0))
        row.pack(fill=tk.X)
        ttk.Label(row, text="Command:").pack(side=tk.LEFT)
        self.cmd_var = tk.StringVar()
        ent = ttk.Entry(row, textvariable=self.cmd_var, width=28)
        ent.pack(side=tk.LEFT, padx=4)
        ent.bind("<Return>", lambda e: self.send_manual())
        ttk.Button(row, text="Send", command=self.send_manual).pack(side=tk.LEFT)
        self.show_mon = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="Show live lines", variable=self.show_mon).pack(side=tk.LEFT, padx=10)
        ttk.Button(row, text="Clear", command=self.clear_console).pack(side=tk.RIGHT)
        ttk.Separator(row, orient=tk.VERTICAL).pack(side=tk.RIGHT, fill=tk.Y, padx=10)
        ttk.Button(row, text="Apply", command=self.apply_monitor, width=6).pack(side=tk.RIGHT, padx=(4, 0))
        ttk.Label(row, text="ms").pack(side=tk.RIGHT)
        self.mon_ms = tk.StringVar(value="500")
        ttk.Spinbox(row, from_=100, to=10000, increment=100, textvariable=self.mon_ms,
                    width=6).pack(side=tk.RIGHT, padx=4)
        self.mon_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(row, text="Live updates", variable=self.mon_var,
                        command=self.apply_monitor).pack(side=tk.RIGHT)

    def _build_statusbar(self):
        self.status = ttk.Label(self, text="Select the device's COM port and click Connect.",
                                relief=tk.SUNKEN, anchor="w", padding=(8, 3))
        self.status.pack(fill=tk.X, side=tk.BOTTOM)

    # ============================================================ connection
    def refresh_ports(self):
        ports = []
        for p in serial.tools.list_ports.comports():
            desc = p.description if p.description and p.description != "n/a" else ""
            ports.append(f"{p.device}  -  {desc}" if desc else p.device)
        self.port_cb["values"] = ports
        if ports and not self.port_var.get():
            preferred = [p for p in ports if any(k in p.upper() for k in ("USB", "JTAG", "CH340", "CP210", "ESP"))]
            self.port_var.set((preferred or ports)[0])
        self.set_status(f"{len(ports)} serial port(s) found." if ports else "No serial ports found. "
                        "Plug in the device and click Refresh.")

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
            self.link.open(port, int(self.baud_var.get()))
        except Exception as exc:
            messagebox.showerror(APP_TITLE, f"Could not open {port}:\n\n{exc}")
            return
        self.conn_btn.configure(text="Disconnect")
        self.conn_lbl.configure(text=f"\u25cf Connected to {port}", foreground=C_OK)
        self.log(f"--- connected to {port} @ {self.baud_var.get()} ---", "muted")
        self.set_status(f"Connected to {port}. Reading settings...")
        self.after(300, self.read_all)

    def disconnect(self, reason=None):
        self.link.close()
        self.conn_btn.configure(text="Connect")
        self.conn_lbl.configure(text="\u25cf Disconnected", foreground=C_ERR)
        self.log("--- disconnected ---" + (f" ({reason})" if reason else ""), "muted")
        self.set_status("Disconnected." + (f" {reason}" if reason else ""), C_ERR if reason else None)
        self.gauge.set_angle(None)

    def on_close(self):
        self.link.close()
        self.destroy()

    # =============================================================== sending
    def send(self, cmd, quiet=False):
        if not self.link.is_open:
            self.set_status("Not connected - select a port and click Connect.", C_ERR)
            return False
        try:
            self.link.send(cmd)
        except Exception as exc:
            self.disconnect(str(exc))
            return False
        if not quiet:
            self.log(f"\u2192 {cmd}", "tx")
            self.set_status(f"Sent: {cmd}")
        return True

    def send_and_refresh(self, cmd, levels=False):
        if self.send(cmd):
            self.send("STATUS", quiet=True)
            if levels:
                self.send("LEVELS", quiet=True)

    def confirm_send(self, cmd, question, levels=True):
        if messagebox.askyesno(APP_TITLE, question, icon="warning"):
            self.send_and_refresh(cmd, levels=levels)

    def send_manual(self):
        cmd = self.cmd_var.get().strip()
        if cmd:
            self.send(cmd)
            self.cmd_var.set("")

    def read_all(self):
        if self.send("STATUS"):
            self.send("LEVELS", quiet=True)
            self.apply_monitor(quiet=True)

    def apply_monitor(self, quiet=False):
        if not self.link.is_open:
            return
        if self.mon_var.get():
            try:
                ms = max(100, int(float(self.mon_ms.get())))
            except ValueError:
                ms = 500
                self.mon_ms.set("500")
            self.send(f"MON {ms}", quiet=quiet)
        else:
            self.send("MON OFF", quiet=quiet)

    # ------------------------------------------------------ validated writes
    def _num(self, var, lo, hi, what):
        s = var.get().strip().replace(",", ".")
        try:
            v = float(s)
        except ValueError:
            messagebox.showwarning(APP_TITLE, f"Enter a number for {what}.")
            return None
        if not (lo <= v <= hi):
            messagebox.showwarning(APP_TITLE, f"{what} must be between {lo:g} and {hi:g}.")
            return None
        return v

    def write_angle(self, key, var):
        v = self._num(var, 0.0, 3.5, f"the {key} voltage")
        if v is not None:
            self.send_and_refresh(f"ANGLE {key} {v:.4f}")

    def write_level(self, n, var):
        v = self._num(var, 0.0, 3.5, f"the level {n} voltage")
        if v is not None:
            self.send_and_refresh(f"LEVEL {n} {v:.4f}", levels=True)

    def write_thresh(self, cmd, var):
        v = self._num(var, 0.0, 3.3, "the threshold")
        if v is not None:
            self.send_and_refresh(f"{cmd} {v:.3f}", levels=True)

    def write_num(self, cmd, var, lo, hi):
        v = self._num(var, lo, hi, cmd.title())
        if v is not None:
            self.send_and_refresh(f"{cmd} {v:g}")

    def write_motor_rev(self):
        if messagebox.askyesno(APP_TITLE, "Change the motor coil sequence?\n\nThe needle will re-home "
                                          "(drive against its end stop) after this change."):
            self.send_and_refresh(f"MOTOR REV {self.m_rev.get()}")

    def test_move(self):
        self.send(f"TEST {self.test_var.get():.1f}")

    # ============================================================= receiving
    def _poll_rx(self):
        try:
            for _ in range(200):
                kind, data = self.rxq.get_nowait()
                if kind == "line":
                    self.handle_line(data)
                elif kind == "error":
                    self.disconnect(f"Connection lost: {data}")
        except queue.Empty:
            pass
        self.after(50, self._poll_rx)

    def _watchdog(self):
        if self.link.is_open and self.mon_var.get() and self.last_monitor and \
                time.time() - self.last_monitor > 5:
            self.live["mode"].configure(text="no live data", foreground=C_WARN)
        self.after(1000, self._watchdog)

    def handle_line(self, line):
        s = line.strip()
        if not s:
            return

        m = RE_MONITOR.search(s)
        if m:
            self.on_monitor(m)
            if self.show_mon.get():
                self.log(line, "muted")
            return

        if s.startswith("> "):                 # firmware echo of our command
            return

        tag = None
        if s.startswith("!!") or s.startswith("ERROR"):
            tag = "err"
        elif s.startswith("OK") or s.startswith("--"):
            tag = "ok"
        self.log(line, tag)

        if s.startswith("ERROR") or s.startswith("Unknown command"):
            self.set_status(s, C_ERR)
        elif s.startswith("OK"):
            self.set_status(s, C_OK)
        elif s.startswith("!!"):
            self.set_status(s, C_ERR)
        elif s.startswith("WARNING"):
            self.set_status(s, C_WARN)
        elif s.startswith("!! ADS1115"):
            self.set_status(s, C_ERR)

        self.parse_info(s, line)

    def on_monitor(self, m):
        self.last_monitor = time.time()
        rudder, sens_v, needle, mode, oil, vdd, vdd_state = m.groups()
        rudder = float(rudder)
        self.gauge.set_angle(rudder)
        self.live["rudder"].configure(text=f"{rudder:+.1f}\u00b0", foreground="#222")
        self.live["sensv"].configure(text=f"{float(sens_v):.4f} V", foreground="#222")
        self.live["needle"].configure(text=f"{float(needle):.1f}\u00b0", foreground="#222")
        self.live["mode"].configure(text=(mode or "AUTO"), foreground=C_WARN if mode else "#222")
        vdd_state = vdd_state.strip()
        col = C_OK if vdd_state == "OK" else (C_WARN if vdd_state == "WARN" else C_ERR)
        self.live["vdd"].configure(text=f"{float(vdd):.3f} V  {vdd_state}", foreground=col)

        lm = RE_MON_LEVEL.search(oil)
        if lm:
            lvl, total, pct, v = lm.groups()
            lvl = int(lvl)
            self.levelbar.set_level(lvl)
            self.live["oil"].configure(text=f"Level {lvl} / {total}   ({pct}%)", foreground=C_OK)
            self.live["oilv"].configure(text=f"{float(v):.4f} V", foreground="#222")
            self.oil_state_lbl.configure(text="Float sensor: NORMAL", foreground=C_OK)
            self.highlight_level(lvl - 1)
        else:
            fm = RE_MON_FAULT.search(oil)
            state, v = (fm.group(1), fm.group(2)) if fm else (oil, None)
            fault = state.upper() != "UNKNOWN"
            self.levelbar.set_level(None, fault=fault)
            self.live["oil"].configure(text="---", foreground=C_ERR if fault else C_MUTED)
            if v is not None:
                self.live["oilv"].configure(text=f"{float(v):.4f} V", foreground="#222")
            self.oil_state_lbl.configure(text=f"Float sensor: {state}",
                                         foreground=C_ERR if fault else C_MUTED)
            self.highlight_level(None)

    def highlight_level(self, idx):
        for i, lbl in enumerate(self.lv_name):
            lbl.configure(foreground=C_OK if i == idx else "#222",
                          text=f"{i + 1:2d}" + (" \u25c0" if i == idx else ""))

    def parse_info(self, s, raw):
        m = RE_CAL.search(s)
        if m:
            self.cal_lbl[m.group(1)].configure(text=f"{float(m.group(2)):.4f} V")
            return
        m = RE_METER.search(s)
        if m:
            c, sc, d, rev = m.groups()
            self.m_centre.set(f"{float(c):g}")
            self.m_scale.set(f"{float(sc):g}")
            self.m_dir.set("-1" if int(d) < 0 else "1")
            self.m_rev.set("1" if rev == "1" else "0")
            return
        m = RE_RUDDER.search(s)
        if m:
            self.m_limit.set(f"{float(m.group(3)):g}")
            return
        m = RE_THRESH.search(s) or RE_LEVELS_TH.search(s)
        if m:
            self.short_var.set(m.group(1))
            self.open_var.set(m.group(2))
            return
        m = RE_SUPPLY.search(s)
        if m:
            self.ratio_var.set(m.group(1))
            return
        m = RE_RAWPINS.search(s)
        if m:
            for k, v in zip(("AIN0", "AIN1", "AIN2", "AIN3"), m.groups()):
                self.raw_lbls[k].configure(text=f"{float(v):.4f} V")
            return
        m = RE_LEVEL_ROW.match(raw)
        if m:
            n = int(m.group(1))
            if 1 <= n <= NUM_LEVELS:
                self.lv_lbl[n - 1].configure(text=f"{float(m.group(2)):.4f}")
                ohm = m.group(3)
                self.lv_ohm[n - 1].configure(text=ohm if ohm.lower().startswith("inf") else f"{float(ohm):.1f}")
                self.lv_def[n - 1].configure(text=f"{float(m.group(4)):.4f}")
            return

    # ================================================================ helpers
    def log(self, text, tag=None):
        self.console.configure(state=tk.NORMAL)
        self.console.insert(tk.END, text + "\n", (tag,) if tag else ())
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > 3000:
            self.console.delete("1.0", f"{lines - 3000}.0")
        self.console.see(tk.END)
        self.console.configure(state=tk.DISABLED)

    def clear_console(self):
        self.console.configure(state=tk.NORMAL)
        self.console.delete("1.0", tk.END)
        self.console.configure(state=tk.DISABLED)

    def set_status(self, text, color=None):
        self.status.configure(text=text, foreground=color or "#222")


def resource_path(name):
    """Path to a bundled file (works from source and from a PyInstaller .exe)."""
    import os
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, name)


def main():
    if sys.platform.startswith("win"):
        try:  # crisp text on high-DPI screens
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
        # Used by the build: open the window, list ports, then close and
        # write a marker file so the build can check the .exe really starts.
        def done():
            import os
            with open(os.path.join(os.getcwd(), "selftest_ok.txt"), "w") as f:
                f.write(f"{APP_TITLE} v{APP_VERSION} started OK; ports: {app.port_cb['values']}\n")
            app.destroy()
        app.after(2000, done)
    app.mainloop()


if __name__ == "__main__":
    main()
