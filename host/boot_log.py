#!/usr/bin/env python3
"""Reset the board (it boots from its flash) and print what its console says while it boots.

  host/boot_log.py [seconds]          default 20; nothing else may hold the console
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ftdi_console import open_console


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    subprocess.run(["openFPGALoader", "-b", "ulx3s", "--reset"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    f = open_console()
    out, end = b"", time.time() + secs
    while time.time() < end:
        d = f.read_data(4096)
        if d:
            out += d
        else:
            time.sleep(0.01)
    f.close()
    sys.stdout.write(out.decode(errors="replace").replace("\r", ""))


if __name__ == "__main__":
    main()
