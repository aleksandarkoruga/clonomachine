#!/usr/bin/env python3
"""Decode the ESP's crash log (/logs/esp_crash_NNN.txt on the card, or console "esp crash"): the
record's raw hex (include/esp_crash.h) -> why, where, the registers, and the backtrace as
functions and source lines from the ELF of the build that crashed (build/esp32_elfs/<sha>.elf,
kept by host/esp32/build.sh), plus a hint whether it looks like a code path or like garbage
(which points at the hardware: the flash at 1.8 V).

  host/esp32/crash_decode.py esp_crash_001.txt [--elf build/esp32/micropython.elf]
  host/esp32/crash_decode.py --hex <raw hex>
"""
import glob
import os
import re
import struct
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
BT, TBT, STACK = 24, 16, 448
FMT = "<8I5I16I2I%dI%dI1I6I2I%dI%dI3I%ds8sI" % (BT, BT, TBT, TBT, STACK)
REASONS = {4: "panic", 5: "interrupt watchdog", 6: "task watchdog", 7: "other watchdog", 9: "brownout"}
WHERE = ["-", "waiting", "mutex", "uart read", "cut_rx", "harm_rx", "harmony out", "cut due", "uart write", "hello", "gen_rx",
         "generators out"]
CAUSES = {0: "IllegalInstruction", 2: "InstructionFetchError", 3: "LoadStoreError", 4: "Level1Interrupt",
          6: "IntegerDivideByZero", 9: "LoadStoreAlignment", 20: "InstrFetchProhibited", 28: "LoadProhibited",
          29: "StoreProhibited"}


def parse(raw):
    if len(raw) != struct.calcsize(FMT):
        raise SystemExit(f"the record is {len(raw)} bytes, this decoder expects {struct.calcsize(FMT)}")
    v = list(struct.unpack(FMT, raw))
    r = dict(zip(["magic", "size", "seq", "reason", "where", "captured", "core", "exception",
                  "pc", "ps", "sar", "exccause", "excvaddr"], v[:13]))
    r["a"] = v[13:29]
    r["alive_ms"], r["nbt"] = v[29:31]
    r["bt_pc"], r["bt_sp"] = v[31:31 + BT], v[31 + BT:31 + 2 * BT]
    i = 31 + 2 * BT
    r["bt_corrupt"], r["uart1"], (r["task_kind"], r["task_nbt"]) = v[i], v[i + 1:i + 7], v[i + 7:i + 9]
    i += 9
    r["task_pc"], r["task_sp"] = v[i:i + TBT], v[i + TBT:i + 2 * TBT]
    i += 2 * TBT
    r["stack_free"] = v[i]
    i += 1
    r["stack_sp"], r["nstack"] = v[i:i + 2]
    r["stack"], r["elf_sha"], r["sum"] = v[i + 2:]
    h = 2166136261
    for b in raw[:-4]:
        h = ((h ^ b) * 16777619) & 0xFFFFFFFF
    r["sum_ok"] = h == r["sum"] and r["magic"] == 0x31524345
    return r


def raw_from(text):
    m = re.search(r"raw:\s*([0-9a-fA-F]+)", text)
    if not m:
        raise SystemExit("no raw: line (an ESP crash log from fw/esplog.c?)")
    return bytes.fromhex(m.group(1))


def tool(name):
    hits = glob.glob(os.path.join(ROOT, "tools/esp/espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin", name))
    return hits[0] if hits else None


def symbolize(elf, addrs):
    a2l = tool("xtensa-esp32-elf-addr2line")
    if not (elf and a2l and addrs):
        return {}
    out = subprocess.run([a2l, "-pfiaC", "-e", elf] + [f"0x{a:08x}" for a in addrs], capture_output=True, text=True).stdout
    res, cur = {}, None
    for line in out.splitlines():
        m = re.match(r"0x([0-9a-f]+): (.*)", line)
        if m:
            cur = int(m.group(1), 16)
            res[cur] = m.group(2)
        elif cur is not None and line.strip():
            res[cur] += "\n" + " " * 16 + line.strip()
    return res


def code_ranges(elf):
    """the ELF's executable sections: (start, end)"""
    od = tool("xtensa-esp32-elf-objdump")
    if not (elf and od):
        return []
    out = subprocess.run([od, "-h", elf], capture_output=True, text=True).stdout.splitlines()
    rng = []
    for i, line in enumerate(out):
        p = line.split()
        if len(p) >= 7 and p[0].isdigit() and i + 1 < len(out) and "CODE" in out[i + 1]:
            start, size = int(p[3], 16), int(p[2], 16)
            rng.append((start, start + size))
    return rng


def main():
    args = sys.argv[1:]
    elf = None
    if "--elf" in args:
        elf = args[args.index("--elf") + 1]
    if "--hex" in args:
        raw = bytes.fromhex(args[args.index("--hex") + 1])
    else:
        files = [a for a in args if not a.startswith("--") and a != elf]
        if not files:
            raise SystemExit(__doc__)
        raw = raw_from(open(files[0]).read())
    r = parse(raw)
    sha = r["elf_sha"].hex()
    if not elf:
        cands = glob.glob(os.path.join(ROOT, "build/esp32_elfs", sha[:8] + "*.elf"))  # 4 bytes known
        elf = cands[0] if cands else None
    print(f"record: {'ok' if r['sum_ok'] else 'BROKEN (sum or magic)'}, the ESP's crash {r['seq']} since its power-on")
    print(f"why: {REASONS.get(r['reason'], r['reason'])}; the link task was in: {WHERE[r['where']] if r['where'] < len(WHERE) else r['where']}")
    print(f"firmware: ELF sha256 {sha}... -> {elf or 'NOT FOUND (build/esp32_elfs): names need that build'}")
    if not r["captured"]:
        print("no CPU state (no panic handler: a brownout resets without one)")
        return
    print(f"the ESP up {r['alive_ms'] / 1000:.3f} s at the link task's last loop; core {r['core']}")
    print(f"exccause {r['exccause']} ({CAUSES.get(r['exccause'], '?')}), excvaddr 0x{r['excvaddr']:08x}, pc 0x{r['pc']:08x}")
    pcs = r["bt_pc"][:r["nbt"]]
    tpcs = r["task_pc"][:r["task_nbt"]]
    names = symbolize(elf, pcs + tpcs)
    print("backtrace of what ran on that core" + (" (stopped on a frame that made no sense)" if r["bt_corrupt"] else "") + ":")
    for pc, sp in zip(pcs, r["bt_sp"][:r["nbt"]]):
        print(f"  0x{pc:08x} sp 0x{sp:08x}  {names.get(pc, '')}")
    kind = {1: "blocked: where it waited", 2: "interrupted: where it ran"}.get(r["task_kind"], "not seen")
    print(f"the link task ({kind}; {r['stack_free']} bytes of its stack never used):")
    for pc, sp in zip(tpcs, r["task_sp"][:r["task_nbt"]]):
        print(f"  0x{pc:08x} sp 0x{sp:08x}  {names.get(pc, '')}")
    pcs = pcs + tpcs
    u = r["uart1"]
    fifo, ena, raw_e = u[0] >> 16 & 0xFF, u[2] >> 1 & 1, u[1] >> 1 & 1
    print(f"link UART: TX FIFO {fifo}/128, TX-empty interrupt {'on' if ena else 'off'} (pending {raw_e}), "
          f"threshold {u[5] >> 8 & 0x7F}; int raw 0x{u[1]:08x} ena 0x{u[2]:08x} st 0x{u[3]:08x}")
    if r["where"] == 8:  # stuck writing the UART
        if fifo >= 120:
            print("  the FIFO is full and not emptying: the UART stopped sending (hardware side)")
        elif not ena:
            print("  the FIFO has room but the driver's TX-empty interrupt is off: the driver lost track of "
                  "its buffer (a software bug: ESP-IDF's driver or how it is used)")
        else:
            print("  the FIFO has room and the interrupt is on and pending: it wasn't served (interrupts "
                  "blocked or the handler lost)")
    rng = code_ranges(elf)
    if rng and r["reason"] == 6:  # the task watchdog: the core's frame is a snapshot, its exccause means nothing
        inside = [any(a <= pc < b for a, b in rng) or pc < 0x40060000 for pc in tpcs]  # (low: the ROM)
        print()
        if tpcs and all(inside):
            print("hint: the link task's backtrace is all real code: it waited or looped there (a code path, "
                  "not garbage); its last frames say on what")
        else:
            print("hint: the link task's backtrace leaves the code: its stack or saved context was corrupted")
    elif rng:
        inside = [any(a <= pc < b for a, b in rng) for pc in pcs]
        print()
        if all(inside) and not r["bt_corrupt"] and r["exccause"] in (4, 6, 9, 28, 29):
            print("hint: every address is the firmware's own code and the stack walks cleanly: a real code path "
                  "(a bug, or a wait that never ended) rather than corrupted memory")
        elif not all(inside) or r["exccause"] in (0, 2, 3, 20):
            print("hint: addresses outside the code, or an illegal / failed instruction fetch: the CPU ran garbage, "
                  "as a flash read gone wrong would (the 1.8 V question)")
        else:
            print("hint: mixed: read the backtrace")


if __name__ == "__main__":
    main()
