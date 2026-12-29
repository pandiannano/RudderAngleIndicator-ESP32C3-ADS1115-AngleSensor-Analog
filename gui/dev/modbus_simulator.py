"""
Modbus RTU slave simulator of the Rudder Sensor Unit (firmware 1.1), for
testing rsu_modbus.py without hardware (Linux/macOS).

Creates a virtual serial port (pty) and answers like the register map:
slave address 1, functions 03 / 04 / 06, exceptions 01-04, no reply to other
addresses or bad CRC.

    python modbus_simulator.py [--link PATH] [--mode-file PATH]

The sensor condition comes from the mode file (re-read on every request):
  a number   sensor angle in degrees, e.g. 225 (default), 180, 230, 190.5
  sweep      angle moves slowly between 140 and 220 deg
  wire       sensor wire broken
  ads        ADS1115 disconnected
"""
import argparse
import math
import os
import pty
import select
import time
import tty


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def frame(body):
    c = crc16(body)
    return bytes(body) + bytes([c & 0xFF, c >> 8])


class Sensor:
    def __init__(self, mode_file):
        self.mode_file = mode_file
        self.centre = 18000
        self.direction = 0
        self.t0 = time.time()

    def mode(self):
        try:
            with open(self.mode_file) as f:
                return f.read().strip() or "225"
        except (OSError, TypeError):
            return "225"

    def inputs(self):
        m = self.mode()
        if m == "ads":
            return [0x8000, 0x0002, 0, 0, 0, 65535, 0x0101]
        if m == "wire":
            return [0x8000, 0x0004, 0, 3, 24, 65535, 0x0101]
        if m == "sweep":
            deg = 180 + 40 * math.sin((time.time() - self.t0) / 4)
        else:
            deg = float(m)
        sens = int(round(deg * 100))
        mv = int(deg / 360 * 3300)
        raw = int(round(deg / 360 * 3300 * 8))
        r = sens - self.centre
        if self.direction:
            r = -r
        status = 1
        if abs(r) > 6000:
            return [0x8000, 0x0004, sens, mv, raw, 4, 0x0101]
        if abs(r) > 4500:
            status |= 8
            r = 4500 if r > 0 else -4500
        return [r & 0xFFFF, status, sens, mv, raw, 4, 0x0101]

    def holding(self):
        return [self.centre, self.direction, 0]


def handle(req, s):
    if len(req) < 4 or crc16(req[:-2]) != (req[-2] | req[-1] << 8):
        return None                                   # bad CRC: no reply
    addr, fc = req[0], req[1]
    if addr != 1:
        return None                                   # other slave / broadcast
    if fc not in (3, 4, 6):
        return frame([1, fc | 0x80, 1])
    if len(req) != 8:
        return frame([1, fc | 0x80, 3])
    a, v = req[2] << 8 | req[3], req[4] << 8 | req[5]
    if fc in (3, 4):
        regs = s.inputs() if fc == 4 else s.holding()
        if v < 1 or a + v > len(regs):
            return frame([1, fc | 0x80, 2])
        data = []
        for x in regs[a:a + v]:
            data += [x >> 8 & 0xFF, x & 0xFF]
        return frame([1, fc, 2 * v] + data)
    # function 06
    if a == 0:
        if not 6000 <= v <= 30000:
            return frame([1, 0x86, 3])
        s.centre = v
    elif a == 1:
        if v not in (0, 1):
            return frame([1, 0x86, 3])
        s.direction = v
    elif a == 2:
        if v != 0x5A5A:
            return frame([1, 0x86, 3])
        regs = s.inputs()
        if not regs[1] & 1 and regs[2] == 0:
            return frame([1, 0x86, 4])                # cannot calibrate
        s.centre = regs[2]
    else:
        return frame([1, 0x86, 2])
    time.sleep(0.02)                                  # flash write
    return bytes(req)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--link")
    ap.add_argument("--mode-file")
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
    print(f"Modbus slave simulator on {path}" + (f" (link {a.link})" if a.link else ""), flush=True)
    s = Sensor(a.mode_file)
    buf, last = b"", 0.0
    while True:
        r, _, _ = select.select([master], [], [], 0.001)
        now = time.time()
        if r:
            try:
                buf += os.read(master, 256)
            except OSError:
                pass
            last = now
        elif buf and now - last > 0.003:              # end of frame (silence)
            reply = handle(buf, s)
            buf = b""
            if reply:
                time.sleep(0.003)
                os.write(master, reply)


if __name__ == "__main__":
    main()
