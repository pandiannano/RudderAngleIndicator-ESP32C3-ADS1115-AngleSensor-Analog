"""
Device simulator for testing the configuration GUI without hardware (Linux/macOS).

Creates a virtual serial port (pty) and answers the same commands with the
same output formats as RudderAngleIndicator.ino. Run it, then type the printed
port path (e.g. /dev/pts/5) into the GUI's Port box.

    python device_simulator.py [--link /tmp/rai-sim]

Simulated sensors: the rudder sweeps slowly between about -30 and +30 degrees,
and the float voltage moves through the levels. Send SIM OPEN / SIM SHORT /
SIM OK to fake float wire faults.
"""
import argparse
import math
import os
import pty
import select
import time
import tty

N = 13
DEF_LEVELS = [0.0919, 0.1789, 0.2612, 0.3394, 0.4136, 0.4842, 0.5514,
              0.6155, 0.6766, 0.7351, 0.7909, 0.8444, 0.8957]


class Device:
    def __init__(self):
        self.defaults()
        self.monitor = True
        self.mon_ms = 1000
        self.mode = "AUTO"
        self.needle = 180.0
        self.fault = None          # None / "OPEN" / "SHORT"
        self.t0 = time.time()

    def defaults(self, what="ALL"):
        if what in ("ALL", "ANGLE"):
            self.c, self.mx, self.mn = 1.65, 2.0625, 1.2375
        if what in ("ALL", "LEVEL"):
            self.levels = list(DEF_LEVELS)
            self.shortv, self.openv = 0.030, 2.800
        if what == "ALL":
            self.mcentre, self.mscale, self.limit, self.mdir, self.rev, self.ratio = 180.0, 1.0, 45.0, 1, 0, 1

    # ---- simulated sensors ----
    def angle_v(self):
        t = time.time() - self.t0
        return 1.65 + 0.275 * math.sin(t / 6.0)

    def float_v(self):
        if self.fault == "OPEN":
            return 3.30
        if self.fault == "SHORT":
            return 0.001
        t = time.time() - self.t0
        return 0.09 + 0.80 * (0.5 + 0.5 * math.sin(t / 15.0))

    def rudder(self):
        v = self.angle_v()
        dmax, dmin, d = self.mx - self.c, self.mn - self.c, v - self.c
        r = 45 * d / dmax if d * dmax >= 0 else -45 * d / dmin
        return max(-self.limit, min(self.limit, r))

    def level(self, v):
        return min(range(N), key=lambda i: abs(v - self.levels[i]))

    def oil_state(self, v):
        if v <= self.shortv:
            return "SHORT CIRCUIT (wire shorted to GND)"
        if v >= self.openv:
            return "OPEN CIRCUIT (wire disconnected)"
        return None

    def ohm(self, v):
        return "inf" if v >= 3.299 else f"{510 * v / (3.3 - v):.1f}"

    # ---- output ----
    def status_line(self):
        r = self.rudder()
        if self.mode == "AUTO":
            self.needle = max(0, min(315, self.mcentre + self.mdir * self.mscale * r))
        fv = self.float_v()
        st = self.oil_state(fv)
        tag = "" if self.mode == "AUTO" else f" [{self.mode}]"
        s = f"RUDDER {r:+6.1f} deg ({self.angle_v():.4f} V) | NEEDLE {self.needle:5.1f} deg{tag} | OIL "
        if st:
            s += f"{st} {fv:.4f} V"
        else:
            lv = self.level(fv)
            s += f"LEVEL {lv + 1:2d}/{N} ({round(100 * lv / 12):3d}%) {fv:.4f} V"
        return s + " | VDD 3.298 V OK"

    def status(self):
        fv = self.float_v()
        st = self.oil_state(fv) or "NORMAL"
        r = self.rudder()
        out = ["", "================ STATUS ================",
               f"Raw pins          : AIN0 {self.angle_v():.4f}  AIN1 {fv:.4f}  AIN2 0.0003  AIN3 3.2980 V",
               f"Supply            : VDD 3.2980 V (OK), GND 0.0003 V (OK), ratiometric {'ON' if self.ratio else 'OFF'}",
               "--- Rudder ---",
               f"Sensor voltage    : {self.angle_v():.4f} V (normalised, filtered)",
               f"Rudder angle      : {r:+.2f} deg (unclamped {r:+.2f}, limit +-{self.limit:.1f})",
               f"Cal CENTRE (0)    : {self.c:.4f} V",
               f"Cal MAX  (+45)    : {self.mx:.4f} V",
               f"Cal MIN  (-45)    : {self.mn:.4f} V",
               "--- Meter ---",
               f"Needle            : {self.needle:.1f} deg (target {self.needle:.1f}), homed yes, mode {self.mode}",
               f"Centre/Scale/Dir  : {self.mcentre:.1f} deg / {self.mscale:.3f} / {self.mdir:+d}, motor reverse {self.rev}",
               "--- Oil level ---",
               f"Float voltage     : {fv:.4f} V (instant), {fv:.4f} V (filtered)",
               f"Float resistance  : {self.ohm(fv)} ohm (estimated)",
               f"Wire state        : {st}",
               f"Thresholds        : SHORT < {self.shortv:.3f} V, OPEN > {self.openv:.3f} V",
               "========================================"]
        return out

    def levels_out(self):
        fv = self.float_v()
        cur = None if self.oil_state(fv) else self.level(fv)
        out = ["", "Float sensor calibration (normalised to 3.300 V):", "  Level   Volts     ~Ohm   Default"]
        for i in range(N):
            v = self.levels[i]
            ohm = self.ohm(v)
            out.append(f"  {i + 1:2d}    {v:.4f}  {ohm:>7}   {DEF_LEVELS[i]:.4f}" + ("   <-- current" if i == cur else ""))
        out.append(f"  SHORT below {self.shortv:.3f} V, OPEN above {self.openv:.3f} V")
        return out

    # ---- commands ----
    def handle(self, line):
        line = line.strip().upper()
        if not line:
            return []
        t = line.replace("=", " ").replace(",", " ").split()
        c, n = t[0], len(t)
        out = [f"> {line}"]

        def fnum(x):
            try:
                return float(x)
            except ValueError:
                return None

        if c in ("STATUS", "S"):
            return out + self.status()
        if c == "LEVELS":
            return out + self.levels_out()
        if c in ("HELP", "?"):
            return out + ["(help text)"]
        if c in ("CENTRE", "CENTER", "ZERO") or (c == "SET" and n > 1 and fnum(t[1]) == 0):
            v = self.angle_v()
            d = v - self.c
            self.c, self.mx, self.mn = v, self.mx + d, self.mn + d
            self.mode = "AUTO"
            return out + [f"OK CENTRE = {v:.4f} V  -> rudder 0, needle {self.mcentre:.0f} deg", "   Saved to flash."]
        if c in ("MAX", "MIN") or (c == "SET" and n > 1 and fnum(t[1]) in (45, -45)):
            which = c if c in ("MAX", "MIN") else ("MAX" if fnum(t[1]) > 0 else "MIN")
            v = self.angle_v() + (0.41 if which == "MAX" else -0.41)
            if which == "MAX":
                self.mx = v
            else:
                self.mn = v
            self.mode = "AUTO"
            return out + [f"OK {which} = {v:.4f} V  -> rudder {45 if which == 'MAX' else -45:+d}", "   Saved to flash."]
        if c == "ANGLE" and n >= 3 and fnum(t[2]) is not None:
            v = fnum(t[2])
            if t[1] in ("CENTRE", "CENTER", "ZERO"):
                self.c = v
            elif t[1] == "MAX":
                self.mx = v
            elif t[1] == "MIN":
                self.mn = v
            else:
                return out + ["ERROR: ANGLE CENTRE|MAX|MIN <volts>"]
            return out + [f"OK ANGLE {t[1]} = {v:.4f} V", "   Saved to flash."]
        if c == "LEVEL" and n >= 2:
            try:
                lv = int(t[1])
            except ValueError:
                lv = 0
            if not 1 <= lv <= N:
                return out + [f"ERROR: level must be 1..{N}"]
            v = fnum(t[2]) if n >= 3 else self.float_v()
            if v is None:
                return out + ["ERROR: LEVEL <n> <volts>"]
            if v <= self.shortv:
                return out + [f"ERROR: {v:.4f} V is at/below the SHORT threshold ({self.shortv:.3f} V) - wire shorted?"]
            if v >= self.openv:
                return out + [f"ERROR: {v:.4f} V is at/above the OPEN threshold ({self.openv:.3f} V) - wire disconnected?"]
            self.levels[lv - 1] = v
            return out + [f"OK LEVEL {lv} = {v:.4f} V (~{self.ohm(v)} ohm)", "   Saved to flash."]
        if c in ("SHORTV", "OPENV") and n >= 2 and fnum(t[1]) is not None:
            v = fnum(t[1])
            if c == "SHORTV":
                if v >= min(self.levels):
                    return out + [f"ERROR: must be 0 .. below level minimum ({min(self.levels):.3f} V)"]
                self.shortv = v
                return out + [f"OK SHORT threshold = {v:.3f} V", "   Saved to flash."]
            if v <= max(self.levels):
                return out + [f"ERROR: must be above level maximum ({max(self.levels):.3f} V) and <= 3.3 V"]
            self.openv = v
            return out + [f"OK OPEN threshold = {v:.3f} V", "   Saved to flash."]
        if c == "METER" and n >= 3 and fnum(t[2]) is not None:
            v = fnum(t[2])
            if t[1] in ("CENTRE", "CENTER"):
                self.mcentre = v
            elif t[1] == "SCALE":
                self.mscale = v
            elif t[1] == "DIR":
                self.mdir = -1 if v < 0 else 1
            elif t[1] == "LIMIT":
                self.limit = v
            else:
                return out + ["ERROR: METER CENTRE|SCALE|DIR|LIMIT <value>"]
            return out + [f"OK METER {t[1]} = {v:g}", "   Saved to flash."]
        if c == "MOTOR" and n >= 3 and t[1] == "REV":
            self.rev = 1 if t[2] != "0" else 0
            return out + [f"OK MOTOR REV = {self.rev} - re-homing", "   Saved to flash."]
        if c == "HOME":
            return out + ["Homing needle..."]
        if c == "TEST" and n >= 2 and fnum(t[1]) is not None:
            self.mode, self.needle = "TEST", fnum(t[1])
            return out + [f"TEST: needle -> {self.needle:.1f} deg (send AUTO to resume tracking)"]
        if c == "SWEEP":
            self.mode = "SWEEP"
            return out + ["SWEEP test started"]
        if c == "AUTO":
            self.mode = "AUTO"
            return out + ["AUTO: tracking rudder sensor"]
        if c == "RAW":
            return out + [f"AIN0 {self.angle_v():.5f} V | AIN1 {self.float_v():.5f} V | AIN2 0.00031 V | AIN3 3.29800 V"]
        if c == "MON" and n >= 2:
            if t[1] == "ON":
                self.monitor = True
            elif t[1] == "OFF":
                self.monitor = False
            elif t[1].isdigit() and int(t[1]) >= 100:
                self.mon_ms, self.monitor = int(t[1]), True
            return out + [f"Monitor {'ON' if self.monitor else 'OFF'}, every {self.mon_ms} ms"]
        if c == "RATIO" and n >= 2:
            self.ratio = 1 if t[1] in ("ON", "1") else 0
            return out + [f"OK ratiometric correction {'ON' if self.ratio else 'OFF'}", "   Saved to flash."]
        if c == "SAVE":
            return out + ["   Saved to flash."]
        if c == "LOAD":
            return out + ["OK loaded from flash"]
        if c == "DEFAULTS":
            what = t[1] if n >= 2 else ""
            if what in ("ANGLE", "LEVEL", "LEVELS", "ALL"):
                self.defaults("LEVEL" if what == "LEVELS" else what)
                return out + [f"OK defaults {what}", "   Saved to flash."]
            return out + ["Use: DEFAULTS ANGLE | DEFAULTS LEVEL | DEFAULTS ALL"]
        if c == "SIM" and n >= 2:
            self.fault = None if t[1] == "OK" else t[1]
            return out + [f"-- simulated float fault: {self.fault}"]
        return out + [f"Unknown command '{line}' - type HELP"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--link", help="also create a symlink to the pty at this path")
    a = ap.parse_args()
    master, slave = pty.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    if a.link:
        try:
            os.unlink(a.link)
        except FileNotFoundError:
            pass
        os.symlink(path, a.link)
    print(f"Simulated device on {path}" + (f" (link {a.link})" if a.link else ""), flush=True)

    dev = Device()
    buf, last = b"", 0.0

    def write(lines):
        os.write(master, ("".join(x + "\r\n" for x in lines)).encode())

    write(["", "Rudder Angle + Hydraulic Oil Level Indicator  (simulator)", "ADS1115 found.",
           "Type HELP for commands."])
    while True:
        r, _, _ = select.select([master], [], [], 0.05)
        if r:
            try:
                data = os.read(master, 1024)
            except OSError:
                data = b""
            buf += data
            while b"\n" in buf or b"\r" in buf:
                i = min(x for x in (buf.find(b"\n"), buf.find(b"\r")) if x >= 0)
                line, buf = buf[:i], buf[i + 1:]
                if line.strip():
                    write(dev.handle(line.decode(errors="replace")))
        if dev.monitor and time.time() - last >= dev.mon_ms / 1000:
            last = time.time()
            write([dev.status_line()])


if __name__ == "__main__":
    main()
