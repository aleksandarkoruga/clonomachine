#!/usr/bin/env python3
"""The board's side of the ESP's crash records without a crash and without the card: over the
console, with "esp log 0" (nothing to the card) and "esp sim 1" (the PC stands in for the ESP),
sends a crash record in EV_ESP_CRASH pieces as the ESP would, then shows "esp crash" and "esp",
and puts "esp sim 0" / "esp log 1" back. The record: the raw: line of a log (default
build/test_esplog.txt, written by host/test_esplog.c).

  host/esp32/crash_inject.py [log.txt] [--card]    --card: logging stays on, the board writes it to
                                                   the card (/logs/esp_crash_NNN.txt)
"""
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from crash_decode import raw_from  # noqa: E402
from ftdi_console import open_console  # noqa: E402
from listen import slip  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
card = "--card" in sys.argv
args = [a for a in sys.argv[1:] if a != "--card"]
src = args[0] if args else os.path.join(ROOT, "build", "test_esplog.txt")
raw = raw_from(open(src).read())
n = (len(raw) + 3) // 4
raw += b"\0" * (4 * n - len(raw))
seq = raw[8]  # the record's seq, low byte
f = open_console()
out = b""


def say(line, wait=0.6):
    global out
    f.write_data(line.encode() + b"\r")
    end = time.time() + wait
    while time.time() < end:
        out += f.read_data(4096) or b""


say("esp log 1" if card else "esp log 0")
say("esp sim 1")
for i in range(n):
    f.write_data(slip(18, chan=seq, a=i, b=n, value=struct.unpack("<i", raw[4 * i:4 * i + 4])[0]))
    time.sleep(0.002)
say("", 3.0 if card else 1.0)
say("esp crash", 1.0)
say("esp")
say("esp sim 0")
say("esp log 1")
f.close()
text = out.decode(errors="replace")
print("\n".join(line for line in text.splitlines() if "raw:" not in line))
if card:
    ok = "crash record received" in text and "esp: crash log /logs/esp_crash_" in text
    print("\nboard side:", "ok (received, formatted, written to the card)" if ok else "FAILED")
else:
    ok = "crash record received" in text and "esp: not written (esp log 0)" in text and "Backtrace:" in text
    print("\nboard side:", "ok (received, formatted, kept off the card)" if ok else "FAILED")
sys.exit(0 if ok else 1)
