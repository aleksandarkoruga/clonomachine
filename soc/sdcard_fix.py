#
# litesdcard's write PHY and DMA frontends with the fault handling the board needs (2026-12-02).
#
# Derived from litesdcard (phy.py SDPHYDATAW, frontend/dma.py SDBlock2MemDMA / SDMem2BlockDMA):
# Copyright (c) 2017-2023 Florent Kermarrec <florent@enjoy-digital.fr>
# Copyright (c) 2017 Pierre-Olivier Vauboin <po@lambdaconcept.com>
# SPDX-License-Identifier: BSD-2-Clause
#
# Changes:
#  - SDPHYDATAWFix: the card's CRC status token is awaited for TOKEN_CLKS SD clocks and its busy
#    for BUSY_S seconds, not forever; either timeout is reported as a data error (the core's
#    data_event error bit) and the block is let go, so the controller can't hang the board.
#  - the DMA frontends: their byte FIFO and width converter (and the reader's word FIFO) are
#    cleared whenever the DMA is disabled. Before, a transfer cut short left bytes behind that
#    the next transfer delivered first: every later block shifted.
# install() puts them in place of litesdcard's (before add_sdcard). fw/sdc.c works with either.

from migen import *

from litex.gen import *

from litex.soc.interconnect.csr import *
from litex.soc.interconnect import stream
from litex.soc.cores.dma import WishboneDMAReader, WishboneDMAWriter

from litesdcard.crc import CRC16
from litesdcard.common import *
from litesdcard.phy import SDPHYR

TOKEN_CLKS = 64   # the token starts 2 SD clocks after the block's end bit (N_CRC); 64 is generous
BUSY_S     = 4.0  # a card's busy after a block: 250 ms max for SDHC, 500 ms SDXC


class SDPHYDATAWFix(LiteXModule):
    def __init__(self, sdpads_layout, data_width, sys_clk_freq=50e6, busy_s=BUSY_S, token_clks=TOKEN_CLKS):
        self.pads_in  = pads_in  = stream.Endpoint(sdpads_layout)
        self.pads_out = pads_out = stream.Endpoint(sdpads_layout)
        self.sink     = sink     = stream.Endpoint([("data", 8), ("last_block", 1)])
        self.source   = source   = stream.Endpoint([("status", 3)])
        self.stop     = Signal()

        self.status   = CSRStatus(fields=[
            CSRField("accepted",    size=1, offset=0),
            CSRField("crc_error",   size=1, offset=1),
            CSRField("write_error", size=1, offset=2),
            CSRField("timeout",     size=1, offset=3),
        ])

        # # #

        count = Signal(8)

        accepted    = Signal()
        crc_error   = Signal()
        write_error = Signal()
        timeout     = Signal()
        self.comb += self.status.fields.accepted.eq(accepted)
        self.comb += self.status.fields.crc_error.eq(crc_error)
        self.comb += self.status.fields.write_error.eq(write_error)
        self.comb += self.status.fields.timeout.eq(timeout)

        busy_cycles = int(busy_s * sys_clk_freq)
        busy_count  = Signal(max=busy_cycles + 1)

        self.crc = SDPHYR(sdpads_layout, data=True, data_width=1, skip_start_bit=True)
        self.comb += self.crc.pads_in.eq(pads_in)

        crc16_data = Signal(len(pads_out.data.o))
        self.crc16 = crc16 = CRC16(crc16_data, count)

        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            NextValue(count, 0),
            If(sink.valid & pads_out.ready,
                NextValue(accepted, 0),
                NextValue(crc_error, 0),
                NextValue(write_error, 0),
                NextValue(timeout, 0),
                NextState("CLK2")
            )
        )
        fsm.act("CLK2",
            pads_out.clk.eq(1),
            pads_out.cmd.oe.eq(1),
            pads_out.cmd.o.eq(1),
            If(pads_out.ready,
                NextValue(count, count + 1),
                If(count == (2-1),
                    NextValue(count, 0),
                    NextState("START")
                )
            )
        )
        fsm.act("START",
            pads_out.clk.eq(1),
            pads_out.data.oe.eq(1),
            pads_out.data.o.eq(0),
            crc16.reset.eq(1),
            If(pads_out.ready,
                NextState("DATA")
            )
        )

        data_cases = {}
        data_cases["default"] = [
            Case(count, {
                0 : crc16_data[0].eq(sink.data[7]),
                1 : crc16_data[0].eq(sink.data[6]),
                2 : crc16_data[0].eq(sink.data[5]),
                3 : crc16_data[0].eq(sink.data[4]),
                4 : crc16_data[0].eq(sink.data[3]),
                5 : crc16_data[0].eq(sink.data[2]),
                6 : crc16_data[0].eq(sink.data[1]),
                7 : crc16_data[0].eq(sink.data[0]),
            }),
            pads_out.data.o[0].eq(crc16_data[0]),
            If(pads_out.ready,
                If(count == (8-1),
                    NextValue(count, 0),
                    If(sink.last,
                        NextState("CRC16")
                    ).Else(
                        sink.ready.eq(1)
                    )
                ).Else(
                    NextValue(count, count + 1),
                )
            )
        ]
        if len(pads_out.data.o) >= 4:
            data_cases[SD_PHY_SPEED_4X] = [
                Case(count, {
                    0: crc16_data[:4].eq(sink.data[4:8]),
                    1: crc16_data[:4].eq(sink.data[0:4]),
                }),
                pads_out.data.o[:4].eq(crc16_data[:4]),
                If(pads_out.ready,
                    If(count == (2-1),
                        NextValue(count, 0),
                        If(sink.last,
                            NextState("CRC16")
                        ).Else(
                            sink.ready.eq(1)
                        )
                    ).Else(
                        NextValue(count, count + 1),
                    )
                )
            ]
        if len(pads_out.data.o) >= 8:
            data_cases[SD_PHY_SPEED_8X] = [
                crc16_data[:8].eq(sink.data[:8]),
                pads_out.data.o[:8].eq(crc16_data[:8]),
                If(pads_out.ready,
                    If(sink.last,
                        NextState("CRC16")
                    ).Else(
                        sink.ready.eq(1)
                    )
                )
            ]

        fsm.act("DATA",
            self.stop.eq(~sink.valid),
            pads_out.clk.eq(1),
            pads_out.data.oe.eq(1),
            Case(data_width, data_cases),
            crc16.enable.eq(pads_out.ready),
        )
        fsm.act("CRC16",
            pads_out.clk.eq(1),
            pads_out.data.oe.eq(1),
            pads_out.data.o.eq(crc16.data_pads_out),
            If(pads_out.ready,
                NextValue(count, count + 1),
                If(count == (16-1),
                    NextValue(count, 0),
                    NextState("STOP")
                )
            )
        )
        fsm.act("STOP",
            pads_out.clk.eq(1),
            pads_out.data.oe.eq(1),
            pads_out.data.o.eq(Replicate(C(1), len(pads_out.data.o))),
            If(pads_out.ready,
                self.crc.reset.eq(1),
                NextState("CRC")
            )
        )
        # The card's CRC status token, within TOKEN_CLKS SD clocks; none: a data error.
        fsm.act("CRC",
            pads_out.clk.eq(1),
            If(pads_out.ready,
                NextValue(count, count + 1),
            ),
            If(self.crc.source.valid,
                source.valid.eq(1),
                Case(self.crc.source.data[5:], {
                    0b010: [NextValue(accepted, 1), source.status.eq(SDCARD_STREAM_STATUS_DATAACCEPTED)],
                    0b101: [NextValue(crc_error, 1), source.status.eq(SDCARD_STREAM_STATUS_CRCERROR)],
                    0b110: [NextValue(write_error, 1), source.status.eq(SDCARD_STREAM_STATUS_WRITEERROR)],
                }),
                NextValue(count, 0),
                If(sink.last_block,
                    NextState("CLK8"),
                ).Else(
                    NextState("BUSY"),
                )
            ).Elif(count == (token_clks - 1),
                source.valid.eq(1),
                source.status.eq(SDCARD_STREAM_STATUS_TIMEOUT),
                NextValue(timeout, 1),
                NextValue(count, 0),
                If(sink.last_block,
                    NextState("CLK8"),
                ).Else(
                    NextState("BUSY"),
                )
            )
        )
        fsm.act("CLK8",
            pads_out.clk.eq(1),
            pads_out.cmd.oe.eq(1),
            pads_out.cmd.o.eq(1),
            If(pads_out.ready,
                NextValue(count, count + 1),
                If(count == (8-1),
                    NextValue(count, 0),
                    NextState("BUSY")
                )
            )
        )
        # The card's busy (DAT0 low) after the block, at most BUSY_S; longer: a data error, and
        # the block is let go all the same (the core moves on).
        fsm.act("BUSY",
            pads_out.clk.eq(1),
            NextValue(count, 0),
            NextValue(busy_count, busy_count + 1),
            If(pads_in.valid & pads_in.data.i[0],
                sink.ready.eq(1),
                NextValue(busy_count, 0),
                If(sink.last_block,
                    NextState("IDLE"),
                ).Else(
                    NextState("CLK2"),
                )
            ).Elif(busy_count == busy_cycles,
                sink.ready.eq(1),
                source.valid.eq(1),
                source.status.eq(SDCARD_STREAM_STATUS_TIMEOUT),
                NextValue(timeout, 1),
                NextValue(busy_count, 0),
                If(sink.last_block,
                    NextState("IDLE"),
                ).Else(
                    NextState("CLK2"),
                )
            )
        )


class SDBlock2MemDMAFix(LiteXModule):
    """Block to Memory DMA (litesdcard's), its FIFO and converter cleared while disabled."""
    def __init__(self, bus, endianness, fifo_depth=512):
        self.bus  = bus
        self.sink = stream.Endpoint([("data", 8)])
        self.irq  = Signal()

        # # #

        fifo      = ResetInserter()(stream.SyncFIFO([("data", 8)], fifo_depth, buffered=True))
        converter = ResetInserter()(stream.Converter(8, bus.data_width, reverse=True))
        self.submodules += fifo, converter
        self.dma = WishboneDMAWriter(bus, with_csr=True, endianness=endianness)
        self.comb += [fifo.reset.eq(~self.dma._enable.storage), converter.reset.eq(~self.dma._enable.storage)]

        start   = Signal()
        connect = Signal()
        self.comb += start.eq(self.sink.valid & self.sink.first)
        self.sync += [
            If(~self.dma._enable.storage,
                connect.eq(0)
            ).Elif(start,
                connect.eq(1)
            )
        ]
        self.comb += [
            If(self.dma._enable.storage & (start | connect),
                self.sink.connect(fifo.sink)
            ).Else(
                self.sink.ready.eq(1)
            ),
            fifo.source.connect(converter.sink),
            converter.source.connect(self.dma.sink),
        ]

        done_d = Signal()
        self.sync += done_d.eq(self.dma._done.status)
        self.sync += self.irq.eq(self.dma._done.status & ~done_d)


class SDMem2BlockDMAFix(LiteXModule):
    """Memory to Block DMA (litesdcard's), its FIFOs and converter cleared while disabled."""
    def __init__(self, bus, endianness, fifo_depth=512):
        self.bus    = bus
        self.source = stream.Endpoint([("data", 8)])
        self.irq    = Signal()

        # # #

        self.dma = WishboneDMAReader(bus, with_csr=True, endianness=endianness)
        converter = ResetInserter()(stream.Converter(bus.data_width, 8, reverse=True))
        fifo      = ResetInserter()(stream.SyncFIFO([("data", 8)], fifo_depth, buffered=True))
        self.submodules += converter, fifo
        off = ~self.dma._enable.storage
        self.comb += [converter.reset.eq(off), fifo.reset.eq(off)]
        # the reader's own word FIFO (bus reads in flight) too: transformed in place
        ResetInserter()(self.dma.fifo)
        self.comb += self.dma.fifo.reset.eq(off)

        self.comb += [
            self.dma.source.connect(converter.sink),
            converter.source.connect(fifo.sink),
            fifo.source.connect(self.source),
        ]

        done_d = Signal()
        self.sync += done_d.eq(self.dma._done.status)
        self.sync += self.irq.eq(self.dma._done.status & ~done_d)


def install(sys_clk_freq):
    """litesdcard's write PHY and DMA frontends replaced by these (call before add_sdcard)."""
    import litesdcard.phy
    import litesdcard.frontend.dma
    litesdcard.phy.SDPHYDATAW = lambda layout, data_width: SDPHYDATAWFix(layout, data_width, sys_clk_freq)
    litesdcard.frontend.dma.SDBlock2MemDMA = SDBlock2MemDMAFix
    litesdcard.frontend.dma.SDMem2BlockDMA = SDMem2BlockDMAFix
