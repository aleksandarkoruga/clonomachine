#!/usr/bin/env python3
"""Reset the board (it boots from its flash) and print what its console says while it boots.

  host/boot_log.py [seconds] [-t]     default 20; -t: each line with the seconds since the reset
                                      nothing else may hold the console
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ftdi_console import open_console


def main():
    args = [a for a in sys.argv[1:] if a != "-t"]
    stamps = "-t" in sys.argv[1:]
    secs = float(args[0]) if args else 20.0
    t0 = time.time()
    loader = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools", "oss-cad-suite", "bin", "openFPGALoader")
    subprocess.run([loader if os.path.exists(loader) else "openFPGALoader", "-b", "ulx3s", "--reset"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    f = open_console()
    lines, cur, cur_t, end = [], b"", None, time.time() + secs
    while time.time() < end:
        d = f.read_data(4096)
        if not d:
            time.sleep(0.01)
            continue
        now = time.time() - t0
        for ch in d.replace(b"\r", b""):
            if cur_t is None:
                cur_t = now
            if ch == 10:
                lines.append((cur_t, cur))
                cur, cur_t = b"", None
            else:
                cur += bytes([ch])
    f.close()
    if cur:
        lines.append((cur_t, cur))
    for t, s in lines:
        s = s.decode(errors="replace")
        print(f"{t:6.2f}  {s}" if stamps else s)


if __name__ == "__main__":
    main()
