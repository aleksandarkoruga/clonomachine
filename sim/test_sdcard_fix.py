#!/usr/bin/env python3
"""soc/sdcard_fix.py in Migen's simulator: the write PHY's token and busy timeouts, and the DMA
frontends' FIFOs cleared on disable (with litesdcard's originals for comparison).

  . ./env.sh; python3 sim/test_sdcard_fix.py
"""
import os
import sys

from migen import *

from litex.soc.interconnect import wishbone

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "soc"))
from sdcard_fix import SDPHYDATAWFix, SDMem2BlockDMAFix, SDBlock2MemDMAFix
from litesdcard.phy import _sdpads_layout
from litesdcard.common import *
from litesdcard.frontend.dma import SDMem2BlockDMA, SDBlock2MemDMA

FAILS = []


def check(cond, what):
    print(("  ok    " if cond else "  FAIL  ") + what)
    if not cond:
        FAILS.append(what)


# ---- the write PHY --------------------------------------------------------------------------

def phy_case(name, card, busy_s=1e-3, token_clks=64):
    """card(dat0_bits): the DAT0 levels from the CRC state on, one per SD clock (then 1)."""
    width = Signal(2, reset=SD_PHY_SPEED_4X)
    dut = SDPHYDATAWFix(_sdpads_layout(4), width, sys_clk_freq=1e6, busy_s=busy_s, token_clks=token_clks)
    in_crc = dut.fsm.ongoing("CRC")
    idle = dut.fsm.ongoing("IDLE")
    out = {"status": [], "acked": 0, "idle_at": None}
    data = [(i * 7 + 3) & 0xff for i in range(512)]

    def clocks():  # the clocker's ce and the input sampling, every other cycle
        for _ in range(20000):
            yield dut.pads_out.ready.eq(1)
            yield dut.pads_in.valid.eq(1)
            yield
            yield dut.pads_out.ready.eq(0)
            yield dut.pads_in.valid.eq(0)
            yield

    def feed():
        i = 0
        while i < 512:
            yield dut.sink.valid.eq(1)
            yield dut.sink.data.eq(data[i])
            yield dut.sink.last.eq(i == 511)
            yield dut.sink.last_block.eq(1)
            yield
            if (yield dut.sink.ready):
                i += 1
                out["acked"] = i
        yield dut.sink.valid.eq(0)

    def status():
        for _ in range(40000):
            yield dut.source.ready.eq(1)
            if (yield dut.source.valid):
                out["status"].append((yield dut.source.status))
            yield

    def dat0():
        yield dut.pads_in.data.i.eq(0b1111)
        while not (yield in_crc):
            yield
        for bit in card():
            # one level per SD clock: hold it across a valid tick
            yield dut.pads_in.data.i.eq(0b1110 | bit)
            yield
            while not (yield dut.pads_in.valid):
                yield
            yield
        yield dut.pads_in.data.i.eq(0b1111)

    def watch():
        started = False
        for c in range(40000):
            if not (yield idle):
                started = True
            elif started and out["idle_at"] is None:
                out["idle_at"] = c
            yield

    run_simulation(dut, [clocks(), feed(), status(), dat0(), watch()])
    return out


def phy_tests():
    print("write PHY (soc/sdcard_fix.py SDPHYDATAWFix)")
    # 1: start bit, token 010 (accepted), end bit, busy for 30 clocks, then ready
    o = phy_case("accepted", lambda: [0, 0, 1, 0, 1] + [0] * 30)
    check(o["status"] == [SDCARD_STREAM_STATUS_DATAACCEPTED], f"token 010 -> accepted (statuses {o['status']})")
    check(o["acked"] == 512 and o["idle_at"] is not None, "all 512 bytes taken, back to idle after the busy")
    # 2: CRC error token 101
    o = phy_case("crc", lambda: [0, 1, 0, 1, 1])
    check(o["status"] == [SDCARD_STREAM_STATUS_CRCERROR], f"token 101 -> crc error (statuses {o['status']})")
    # 3: no token at all: a timeout, and the block let go
    o = phy_case("no token", lambda: [])
    check(o["status"] == [SDCARD_STREAM_STATUS_TIMEOUT], f"no token -> timeout (statuses {o['status']})")
    check(o["acked"] == 512 and o["idle_at"] is not None, "no token: the block let go, back to idle")
    # 4: accepted, then busy forever: a timeout after busy_s (1000 cycles here)
    o = phy_case("busy", lambda: [0, 0, 1, 0, 1] + [0] * 5000)
    check(o["status"] == [SDCARD_STREAM_STATUS_DATAACCEPTED, SDCARD_STREAM_STATUS_TIMEOUT],
          f"busy forever -> accepted then timeout (statuses {o['status']})")
    check(o["acked"] == 512 and o["idle_at"] is not None, "busy forever: the block let go, back to idle")


# ---- the DMA frontends ----------------------------------------------------------------------

def mem2block_case(cls):
    """A transfer cut short (nothing consumed, then disabled), then a fresh one: what comes out."""
    words_a = [0xA0000000 | i for i in range(128)]
    words_b = [0xB0000000 | i for i in range(128)]
    bus = wishbone.Interface(data_width=32, adr_width=30)
    dut = cls(bus, endianness="little")
    dut.submodules.sram = wishbone.SRAM(1024 * 4, init=words_a + words_b + [0] * (1024 - 256), bus=bus)
    got = []

    def gen():
        d = dut.dma
        yield dut.source.ready.eq(0)
        yield d._base.storage.eq(0)
        yield d._length.storage.eq(512)
        yield d._enable.storage.eq(1)
        for _ in range(3000):
            yield
        done1 = (yield d._done.status)
        yield d._enable.storage.eq(0)  # cut short: block A never consumed
        for _ in range(10):
            yield
        yield d._base.storage.eq(512)
        yield d._length.storage.eq(512)
        yield d._enable.storage.eq(1)
        for _ in range(4000):
            yield dut.source.ready.eq(1)
            if (yield dut.source.valid):
                got.append((yield dut.source.data))
            yield
        got.insert(0, done1)

    run_simulation(dut, gen())
    done1, data = got[0], got[1:]
    first = sum(data[i] << (8 * (i % 4)) for i in range(4)) if len(data) >= 4 else None
    return done1, len(data), first


def block2mem_case(cls):
    """300 bytes of a block, the DMA disabled, then a whole block: what lands in memory."""
    bus = wishbone.Interface(data_width=32, adr_width=30)
    dut = cls(bus, endianness="little")
    dut.submodules.sram = wishbone.SRAM(1024 * 4, init=[0] * 1024, bus=bus)
    sram = dut.sram

    def send(vals):
        for i, v in enumerate(vals):
            yield dut.sink.valid.eq(1)
            yield dut.sink.first.eq(i == 0)
            yield dut.sink.last.eq(i == len(vals) - 1)
            yield dut.sink.data.eq(v)
            yield
            while not (yield dut.sink.ready):
                yield
        yield dut.sink.valid.eq(0)

    def gen():
        d = dut.dma
        yield d._base.storage.eq(0)
        yield d._length.storage.eq(512)
        yield d._enable.storage.eq(1)
        # half a block, with the bus kept busy so bytes wait in the FIFO: 301 is not a whole word
        yield from send([0x11] * 301)
        yield d._enable.storage.eq(0)
        for _ in range(10):
            yield
        yield d._base.storage.eq(2048)
        yield d._length.storage.eq(512)
        yield d._enable.storage.eq(1)
        yield from send([(i * 5 + 1) & 0xff for i in range(512)])
        for _ in range(3000):
            yield
        words = []
        for a in range(512, 512 + 128):
            words.append((yield sram.mem[a]))
        gen.words = words

    run_simulation(dut, gen())
    want = [(i * 5 + 1) & 0xff for i in range(512)]
    got = [(gen.words[i // 4] >> (8 * (i % 4))) & 0xff for i in range(512)]
    return got == want, got[:6]


def dma_tests():
    print("write DMA (memory -> card), a transfer cut short then a fresh one")
    done1, n, first = mem2block_case(SDMem2BlockDMA)
    print(f"  litesdcard's: first word out {first:#010x}, {n} bytes out")
    check(n > 512, f"litesdcard's: {n - 512} stale bytes come out before the fresh block (the fault)")
    done1, n, first = mem2block_case(SDMem2BlockDMAFix)
    print(f"  fixed:        first word out {first:#010x}, {n} bytes out")
    check(first == 0xB0000000 and n == 512, "fixed: only the fresh block comes out")
    print("read DMA (card -> memory), a block cut short then a whole one")
    ok, head = block2mem_case(SDBlock2MemDMA)
    print(f"  litesdcard's: memory starts {[hex(x) for x in head]}")
    check(not ok, "litesdcard's: the second block lands shifted (the fault)")
    ok, head = block2mem_case(SDBlock2MemDMAFix)
    print(f"  fixed:        memory starts {[hex(x) for x in head]}")
    check(ok, "fixed: the second block lands exactly")


if __name__ == "__main__":
    phy_tests()
    dma_tests()
    print("ALL PASS" if not FAILS else f"{len(FAILS)} FAILED")
    sys.exit(1 if FAILS else 0)
