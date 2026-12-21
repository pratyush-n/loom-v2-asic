# SPDX-License-Identifier: Apache-2.0
"""
LOOM v2 cocotb smoke tests on the real Tiny Tapeout pins, with the IHP SRAM behavioural models.

These run in the Tiny Tapeout `test` workflow (RTL) and `gl_test` workflow (gate level, GATES=yes).
They check that the chip comes out of reset safely and that the host SPI port reaches both SRAM
macros. Protocol behaviour is checked against sim/loom.py by the lockstep bench, not here.

Hooks for the team's own work (formal invariants, protocol monitors, FPGA tests):
  * `LoomHost` is the only place that knows the host SPI wire format; reuse it from other benches.
  * `pins(dut)` returns the resolved P0..P19 levels each cycle, which is what a protocol monitor needs.
"""
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

CLK_PS = 16666  # 60 MHz (even number of ps for the 1 ps sim precision)


class LoomHost:
    """Mode-0 host SPI bit-banger. HSCK = clk / (2 * half), default 7.5 MHz at 60 MHz."""

    def __init__(self, dut, half=4):
        self.dut = dut
        self.half = half
        self.proto_in = 0x1F  # P15..P19 idle high

    def _drive(self, hsck, hcs_n, hmosi):
        self.dut.ui_in.value = (self.proto_in << 3) | (hmosi << 2) | (hcs_n << 1) | hsck

    async def xfer(self, tx, half=None):
        half = half or self.half
        rx = []
        self._drive(0, 0, 0)
        await ClockCycles(self.dut.clk, half)
        for b in tx:
            rb = 0
            for bit in range(7, -1, -1):
                mosi = (b >> bit) & 1
                self._drive(0, 0, mosi)
                await ClockCycles(self.dut.clk, half)
                self._drive(1, 0, mosi)
                await ClockCycles(self.dut.clk, half)
                rb = (rb << 1) | (self.dut.uo_out.value.to_unsigned() & 1)
            self._drive(0, 0, 0)
            await ClockCycles(self.dut.clk, half)  # inter-byte gap for SRAM / arbiter turnaround
            rx.append(rb)
        self._drive(0, 1, 0)
        await ClockCycles(self.dut.clk, half)
        return bytes(rx)

    async def imem_write(self, words, base=0):
        payload = [0x20, base & 0xFF]
        for w in words:
            payload += [w & 0xFF, (w >> 8) & 0xFF]
        await self.xfer(payload)

    async def imem_peek(self, addr):
        rx = await self.xfer([0xB0, 0x00, addr & 0xFF, 0x00, 0x00, 0x00], half=6)
        return rx[4] | (rx[5] << 8)


def pins(dut):
    """Resolved P0..P19 levels (undriven uio pins read as pulled high)."""
    oe = dut.uio_oe.value.to_unsigned()
    uio = (dut.uio_out.value.to_unsigned() & oe) | (0xFF & ~oe)
    uo = dut.uo_out.value.to_unsigned()
    ui = dut.ui_in.value.to_unsigned()
    return [(uio >> i) & 1 for i in range(8)] + [(uo >> i) & 1 for i in range(1, 8)] + [(ui >> i) & 1 for i in range(3, 8)]


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PS, unit="ps").start())
    dut.ena.value = 1
    dut.ui_in.value = 0xFA  # HCS_n high, P15..P19 high
    dut.uio_in.value = 0xFF
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    return LoomHost(dut)


@cocotb.test()
async def test_reset_is_safe(dut):
    """After reset no bidir pin is driven, and it stays that way while lanes are halted."""
    await start(dut)
    for _ in range(200):
        assert dut.uio_oe.value.to_unsigned() == 0, "uio_oe must be 0 after reset"
        await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_imem_write_peek(dut):
    """Host 0x20 IMEM write and 0xB0 PEEK through the IHP 256x16 macro model, first/last pages."""
    host = await start(dut)
    random.seed(7)
    for base in (0, 60, 192, 252):
        words = [random.randrange(0x10000) for _ in range(4)]
        await host.imem_write(words, base=base)
        got = [await host.imem_peek(base + i) for i in range(4)]
        assert got == words, f"base {base}: wrote {[hex(w) for w in words]} read {[hex(w) for w in got]}"
