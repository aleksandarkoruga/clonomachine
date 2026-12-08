#!/usr/bin/env python3
"""Listen to the on-board ESP32 through the pass-through (load build/esp32_passthru/passthru.bit
first) WITHOUT resetting it: DTR and RTS are released in the order that never takes EN low
(host/esp32/passthru.v: RTS alone = reset), so a stuck ESP stays as it is.

At 3 Mbaud it decodes the link's SLIP frames (what the cutter sends the FPGA: hellos, events);
at 115200 it prints the text (the ROM's boot messages, MicroPython's REPL) and with --poke sends
a few lines to the REPL (a running link task has the REPL's input cut off: no answer then).
With --ticks=N (3 Mbaud) it plays the FPGA: the cutter on voice 0, the bpm, then N 32nds at
175 bpm, so a link task that is alive answers with the cutter's hits.

  host/esp32/listen.py [--baud=3000000|115200] [--time=3] [--ticks=N] [--poke "line" ...]
"""
import glob
import os
import struct
import sys
import time

import pyftdi.serialext

URL = "ftdi://ftdi:0x6015/1"
TYPES = {0: "note on", 1: "note off", 2: "cc", 9: "raw param", 10: "load buf", 13: "hello", 14: "syn note",
         16: "harmony offset", 18: "crash piece"}


def opt(name, default):
    return next((a.split("=", 1)[1] for a in sys.argv[1:] if a.startswith(f"--{name}=")), default)


def frames(data):
    out, cur, esc, inside = [], bytearray(), False, False
    for c in data:
        if c == 0xC0:
            if inside and cur:
                out.append(bytes(cur))
            cur, esc, inside = bytearray(), False, True
        elif not inside:
            continue
        elif esc:
            cur.append(0xC0 if c == 0xDC else 0xDB if c == 0xDD else c)
            esc = False
        elif c == 0xDB:
            esc = True
        else:
            cur.append(c)
    return out


REASONS = {0: "unknown", 1: "power on", 2: "reset pin", 3: "restart", 4: "panic", 5: "interrupt watchdog",
           6: "task watchdog", 7: "watchdog", 9: "brownout"}
WHERE = ["", "waiting", "mutex", "uart read", "cut_rx", "harm_rx", "harmony out", "cut due", "uart write", "hello", "gen_rx", "generators out"]


def why(chan):
    """a hello's chan: why the ESP last started, where its link task was stuck"""
    r, w = chan & 15, chan >> 4
    return REASONS.get(r, f"reason {r}") + (f", stuck in {WHERE[w] if w < len(WHERE) else w}" if w else "")


def summary(data):
    fr = [f for f in frames(data) if len(f) >= 9 and (len(f) - 1) % 8 == 0 and crc8(f[:-1]) == f[-1]]
    kinds, hellos, pieces = {}, {}, {}
    for f in fr:
        for i in range(0, len(f) - 1, 8):
            k = TYPES.get(f[i], f"type {f[i]}")
            kinds[k] = kinds.get(k, 0) + 1
            if f[i] == 13:
                hellos[why(f[i + 1])] = hellos.get(why(f[i + 1]), 0) + 1
            if f[i] == 18:  # a crash record piece: chan seq, a index, b count, value 4 bytes
                seq, idx, cnt = f[i + 1], f[i + 2], f[i + 3]
                pieces.setdefault((seq, cnt), {})[idx] = f[i + 4:i + 8]
    out = f"{len(fr)} link frames: " + (", ".join(f"{k} {n}" for k, n in sorted(kinds.items())) or "none")
    for w, n in hellos.items():
        out += f"\n  {n} hellos say the ESP started after: {w}"
    for (seq, cnt), got in pieces.items():
        if len(got) < cnt:
            out += f"\n  crash record {seq}: {len(got)} of {cnt} pieces"
            continue
        import crash_decode as cd
        raw = b"".join(got[i] for i in range(cnt))[:struct.calcsize(cd.FMT)]
        keep = os.path.join(cd.ROOT, "build", f"esp32_crash_{raw.hex()[-8:]}.hex")  # crash_decode.py --hex "$(cat ..)"
        with open(keep, "w") as fh:
            fh.write(raw.hex())
        out += f"\n  saved {os.path.relpath(keep, cd.ROOT)}"
        r = cd.parse(raw)
        cands = glob.glob(os.path.join(cd.ROOT, "build/esp32_elfs", r["elf_sha"].hex()[:8] + "*.elf"))
        names = cd.symbolize(cands[0] if cands else None, r["bt_pc"][:r["nbt"]])
        tnames = cd.symbolize(cands[0] if cands else None, r["task_pc"][:r["task_nbt"]])
        out += (f"\n  crash record {seq}: {'ok' if r['sum_ok'] else 'BROKEN'}, "
                f"{cd.REASONS.get(r['reason'], r['reason'])}, link task in {cd.WHERE[r['where']]}, core {r['core']}, "
                f"firmware {r['elf_sha'].hex()} ({'ELF found' if cands else 'no ELF in build/esp32_elfs'})")
        out += "\n   what ran on that core:"
        for pc in r["bt_pc"][:r["nbt"]]:
            out += f"\n    0x{pc:08x} {names.get(pc, '').splitlines()[0] if names.get(pc) else ''}"
        out += f"\n   the link task ({ {1: 'blocked', 2: 'interrupted'}.get(r['task_kind'], 'not seen') }):"
        for pc in r["task_pc"][:r["task_nbt"]]:
            out += f"\n    0x{pc:08x} {tnames.get(pc, '').splitlines()[0] if tnames.get(pc) else ''}"
    return out


def crc8(b):
    c = 0
    for x in b:
        c ^= x
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def slip(ev_type, chan=0, a=0, b=0, value=0):
    raw = struct.pack("<BBBBi", ev_type, chan, a, b, value)
    raw += bytes([crc8(raw)])
    return b"\xc0" + raw.replace(b"\xdb", b"\xdb\xdd").replace(b"\xc0", b"\xdb\xdc") + b"\xc0"


def main():
    baud, secs = int(opt("baud", "3000000")), float(opt("time", "3"))
    pokes = sys.argv[sys.argv.index("--poke") + 1:] if "--poke" in sys.argv else []
    ser = pyftdi.serialext.serial_for_url(URL, baudrate=baud, timeout=0.05)
    ser.rts = False  # first: (DTR alone) at worst holds GPIO0 low for a moment, harmless while running
    ser.dtr = False
    data = b""
    ticks = int(opt("ticks", "0"))
    if ticks:
        ser.write(slip(5, value=175000) + slip(12, a=0, b=1, value=32))  # bpm, owner: the cutter
        for st in range(ticks):
            ser.write(slip(11, chan=1, a=1, value=st))
            t = time.time() + 60 / 175 / 8
            while time.time() < t:
                data += ser.read(4096)
    end = time.time() + secs
    while time.time() < end:
        data += ser.read(4096)
    for line in pokes:
        ser.write(line.encode() + b"\r\n")
        t = time.time() + 1.0
        while time.time() < t:
            data += ser.read(4096)
    ser.close()
    print(f"{len(data)} bytes in {secs:.1f} s at {baud} baud")
    if baud >= 1000000:
        fr = [f for f in frames(data) if len(f) >= 9 and (len(f) - 1) % 8 == 0]
        print(summary(data))
    else:
        print(data.decode(errors="replace"))


if __name__ == "__main__":
    main()
