#!/usr/bin/env python3
"""The ESP's watchdog and crash record on the board, through the pass-through (load
build/esp32_passthru/passthru.bit first; the board isn't running then, nothing goes to the card):
resets the ESP, keeps its REPL (Ctrl-C in main.py's first second), starts the cutter and stalls
its link task for 5 s (cutter.stall), then plays the FPGA at 3 Mbaud (ticks, so the ESP knows
someone is listening). Expected: hellos, silence, hellos again that say the ESP started after
the task watchdog, stuck in mutex, and its crash record in pieces (decoded here with the ELF);
then the record is acknowledged as the FPGA would after writing it, and the ESP stops sending it.
--keep leaves it unacknowledged (the board then gets it and writes it to the card).

  host/esp32/wdt_test.py [--time=15] [--keep]
"""
import os
import sys
import time

import pyftdi.serialext

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from listen import URL, frames, opt, slip, summary  # noqa: E402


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


def play(secs, step0):
    """ticks as the FPGA sends them, while reading"""
    data, marks, step, t0 = b"", [], step0, time.time()
    nxt = t0
    while time.time() < t0 + secs:
        if time.time() >= nxt:
            ser.write(slip(11, chan=1, a=1, value=step))
            step += 1
            nxt += 60 / 175 / 8
        chunk = ser.read(4096)
        if chunk:
            marks.append(round(time.time() - t0, 1))
        data += chunk
    return data, marks, step


data, marks, step = play(float(opt("time", "15")), 0)
print("REPL before the start:", text.decode(errors="replace").strip()[-120:] or "(nothing)")
print(f"bytes arrived at (s): {marks[:3]} ... {marks[-3:]}")
gaps = [(a, b) for a, b in zip(marks, marks[1:]) if b - a > 1.5]
print("silences over 1.5 s:", gaps or "none")
print(summary(data))
seqs = sorted({f[1] for f in frames(data) if len(f) >= 9 and f[0] == 18})
if seqs and "--keep" not in sys.argv:
    for s in seqs:
        ser.write(slip(18, chan=s, a=255))
    after, _, _ = play(5, step)
    left = [f for f in frames(after) if len(f) >= 9 and f[0] == 18]
    print(f"acknowledged crash record(s) {seqs}: {'the ESP stopped sending it' if not left else 'STILL SENT'}")
ser.close()
