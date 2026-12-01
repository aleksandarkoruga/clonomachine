#!/usr/bin/env python3
"""The ESP's watchdog on the board, through the pass-through (load build/esp32_passthru/
passthru.bit first): resets the ESP, keeps its REPL (Ctrl-C in main.py's first second), starts
the cutter and stalls its link task for 5 s (cutter.stall), then listens at 3 Mbaud. Expected:
hellos (the ESP started after a reset), silence, then hellos again that say it started after the
task watchdog, stuck in mutex (esp/mpy/cutter/modcutter.c).

  host/esp32/wdt_test.py [--time=15]
"""
import os
import sys
import time

import pyftdi.serialext

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from listen import URL, opt, summary  # noqa: E402

ser = pyftdi.serialext.serial_for_url(URL, baudrate=115200, timeout=0.02)
ser.dtr = False
ser.rts = True  # RTS alone: EN low (reset)
time.sleep(0.2)
ser.rts = False
text = b""
end = time.time() + 2.0
while time.time() < end:  # main.py waits a second for Ctrl-C
    ser.write(b"\x03")
    text += ser.read(4096)
    time.sleep(0.05)
ser.write(b"import cutter, time; cutter.start(); time.sleep(2); cutter.stall(5000)\r\n")
time.sleep(0.05)
text += ser.read(4096)
ser.baudrate = 3000000  # the link from cutter.start() on
data, t0, marks = b"", time.time(), []
end = t0 + float(opt("time", "15"))
while time.time() < end:
    chunk = ser.read(4096)
    if chunk:
        marks.append(round(time.time() - t0, 1))
    data += chunk
ser.close()
print("REPL before the start:", text.decode(errors="replace").strip()[-200:] or "(nothing)")
print(f"3 Mbaud for {end - t0:.0f} s; bytes arrived at (s): {marks[:3]} ... {marks[-3:]}")
gaps = [(a, b) for a, b in zip(marks, marks[1:]) if b - a > 1.5]
print("silences over 1.5 s:", gaps or "none")
print(summary(data))
