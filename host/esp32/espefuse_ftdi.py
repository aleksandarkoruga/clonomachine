#!/usr/bin/env python3
"""espefuse through the ULX3S FT231X, as host/esp32/esptool_ftdi.py does for esptool (pyftdi; the
pass-through bitstream loaded first: host/esp32/esp.sh). Reading is harmless; burning is for
ever (an efuse can't be cleared).

  host/esp32/espefuse_ftdi.py summary
"""
import sys

import pyftdi.serialext  # noqa: F401  registers ftdi:// URLs with pyserial
import esptool.loader
import espefuse

esptool.loader.UnixTightReset = esptool.loader.ClassicReset

URL = "ftdi://ftdi:0x6015/1"

if __name__ == "__main__":
    args = sys.argv[1:]
    if "--port" not in args and "-p" not in args:
        args = ["--port", URL, "--chip", "esp32"] + args
    sys.exit(espefuse.main(args))
