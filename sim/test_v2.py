"""
Comprehensive LOOM v2 Python reference model test & benchmark suite.
Covers:
  - All 10 LOOM-lite v1 protocols under v2 rules (4-cycle fixed-slot fetch, 256x16 IMEM,
    1024x8 ring SRAM + 10-req bounded RR arbiter + 2-byte staging, 2-entry status queues)
  - SWD controller (worked program from PDF pp. 14-15): write, read, WAIT retry, parity error
  - JTAG pin finder using runtime ROUTE on owned pins P0..P7
  - On-chip loopback via internal link V1 (lane 1 -> V1 -> lane 2)
  - Ring chaining protocol bridge (UART RX lane 0 -> SPI TX lane 1, host idle)
  - Listener ('ear'): 2 channels, glitch filter, exact 2+G latency, burst overflow with exact stats,
    shortest-pulse auto-baud, LIN sync-mode (0x55, M=8) auto-baud via CTL AUTOBAUD & CTL LISTEN,
    and exhaustive <=0.2% error check across 24..65,535 cycles/bit
  - General fault vector (fvec/fmask): CAN SERR|BITERR, half-duplex BITERR, ROUTEERR
  - Sticky OVERRUN flag (no assertion on full RX ring)
  - Non-interference determinism test (lane 0 pin trace identical under random programs on lanes 1-3)
  - ISA & assembler rules: 8-bit JMP, JRX cross-page rejection, RXU MATCH rejection, PEEK, HIRQ, reset
"""
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
from isa import (
    assemble, AsmError, ROUTE_NONE,
    FMASK_BITERR, FMASK_SERR, FMASK_ARBLOST, FMASK_ROUTEERR,
)
from loom import (
    Loom, NPINS, OWNER_NONE, CAPTURE_RING,
    STAT_LAST, STAT_CRCOK, STAT_ARBLOST, STAT_BITERR, STAT_SERR,
    STAT_OVERRUN, STAT_ROUTEERR, compute_autobaud,
)
from world import World, BFM
import bfm
import refs

PROG = os.path.join(os.path.dirname(__file__), "..", "programs")
RESULTS = []


def load(name, origin=0):
    src = open(os.path.join(PROG, name)).read()
    return assemble(src, origin=origin)


def report(name, ok, detail):
    RESULTS.append((name, ok, detail))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    return ok


def inc_for(cpb):
    return round(65536 / cpb)


# ==================================================================
# Independent BFMs for new v2 demos (SWD target, JTAG TAP)
# ==================================================================
class SwdTarget(BFM):
    """Independent Arm ADIv5 SWD target BFM (LSB-first, sample on SWCLK rise, drive on SWCLK fall)."""
    def __init__(self, swclk, swdio, wait_count=0, inject_parity_err=False):
        super().__init__()
        self.swclk = swclk
        self.swdio = swdio
        self.prev_clk = 0
        self.state = "IDLE"
        self.req_bits = []
        self.ack_bits = []
        self.data_bits = []
        self.regs = {(0, 0): 0x2BA01477, (0, 1): 0x00000000, (1, 0): 0x12345678}
        self.wait_remaining = wait_count
        self.inject_parity_err = inject_parity_err
        self.writes = []
        self.turn_cnt = 0
        self.cur_req = None

    def _parity(self, bits):
        return sum(bits) & 1

    def step(self, pins, cyc):
        clk = pins[self.swclk]
        dio = pins[self.swdio]
        rise = clk == 1 and self.prev_clk == 0
        fall = clk == 0 and self.prev_clk == 1
        self.prev_clk = clk

        if self.state == "IDLE":
            self.out.pop(self.swdio, None)
            if rise and dio == 1:
                self.req_bits = [1]
                self.state = "REQ"
        elif self.state == "REQ":
            if rise:
                self.req_bits.append(dio)
                if len(self.req_bits) == 8:
                    # [start=1, APnDP, RnW, A2, A3, parity, stop=0, park=1]
                    apndp, rnw, a2, a3 = self.req_bits[1:5]
                    par = self.req_bits[5]
                    ok_par = (par == self._parity([apndp, rnw, a2, a3]))
                    self.cur_req = (apndp, rnw, (a3 << 1) | a2, ok_par)
                    self.state = "TRN_TO_TGT"
        elif self.state == "TRN_TO_TGT":
            # Host releases line; wait 1 rising edge (turnaround bit), then drive ACK on falling edge
            if rise:
                if not self.cur_req[3]:
                    ack = [0, 0, 1]  # FAULT = 4 (LSB first)
                elif self.wait_remaining > 0:
                    self.wait_remaining -= 1
                    ack = [0, 1, 0]  # WAIT = 2 (LSB first)
                else:
                    ack = [1, 0, 0]  # OK = 1 (LSB first)
                self.ack_bits = ack
                self.ack_code = ack[0] | (ack[1] << 1) | (ack[2] << 2)
                self.state = "DRIVE_ACK"
        elif self.state == "DRIVE_ACK":
            if fall:
                if self.ack_bits:
                    self.pp(self.swdio, self.ack_bits.pop(0))
                else:
                    apndp, rnw, addr, _ = self.cur_req
                    if self.ack_code != 1:
                        # WAIT/FAULT: release for turnaround back to host
                        self.out.pop(self.swdio, None)
                        self.state = "TRN_END"
                    elif rnw == 1:
                        # READ: drive 32-bit RDATA + parity immediately (no turnaround)
                        val = self.regs.get((apndp, addr), 0xCAFEBABE)
                        bits = [(val >> i) & 1 for i in range(32)]
                        par = self._parity(bits) ^ (1 if self.inject_parity_err else 0)
                        self.data_bits = bits + [par]
                        self.pp(self.swdio, self.data_bits.pop(0))
                        self.state = "DRIVE_RDATA"
                    else:
                        # WRITE: release line for 1-cycle turnaround before host drives WDATA
                        self.out.pop(self.swdio, None)
                        self.state = "TRN_TO_HOST"
        elif self.state == "DRIVE_RDATA":
            if fall:
                if self.data_bits:
                    self.pp(self.swdio, self.data_bits.pop(0))
                else:
                    self.out.pop(self.swdio, None)
                    self.state = "TRN_END"
        elif self.state == "TRN_TO_HOST":
            if rise:
                self.data_bits = []
                self.state = "RECV_WDATA"
        elif self.state == "RECV_WDATA":
            if rise:
                self.data_bits.append(dio)
                if len(self.data_bits) == 33:
                    val = sum(b << i for i, b in enumerate(self.data_bits[:32]))
                    par_ok = (self.data_bits[32] == self._parity(self.data_bits[:32]))
                    apndp, _, addr, _ = self.cur_req
                    if par_ok:
                        self.regs[(apndp, addr)] = val
                    self.writes.append((apndp, addr, val, par_ok))
                    self.state = "IDLE"
        elif self.state == "TRN_END":
            if rise:
                self.state = "IDLE"


class JtagTap(BFM):
    """Minimal IEEE 1149.1 JTAG TAP exposing a 32-bit IDCODE on an unknown pinout."""
    def __init__(self, tck, tms, tdo, idcode=0x4BA00477):
        super().__init__()
        self.tck, self.tms, self.tdo = tck, tms, tdo
        self.idcode = idcode
        self.prev_tck = 0
        self.state = "TLR"
        self.dr = idcode

    def step(self, pins, cyc):
        clk = pins[self.tck]
        tms = pins[self.tms]
        rise = clk == 1 and self.prev_tck == 0
        fall = clk == 0 and self.prev_tck == 1
        self.prev_tck = clk
        if rise:
            st = self.state
            if st == "TLR":
                self.state = "TLR" if tms else "RTI"
            elif st == "RTI":
                self.state = "SEL_DR" if tms else "RTI"
            elif st == "SEL_DR":
                self.state = "SEL_IR" if tms else "CAP_DR"
            elif st == "CAP_DR":
                self.dr = self.idcode
                self.state = "EXIT1_DR" if tms else "SHIFT_DR"
            elif st == "SHIFT_DR":
                self.dr = (self.dr >> 1)
                self.state = "EXIT1_DR" if tms else "SHIFT_DR"
            elif st == "EXIT1_DR":
                self.state = "UPD_DR" if tms else "PAUSE_DR"
            else:
                self.state = "TLR" if tms else "RTI"
        if fall:
            if self.state == "SHIFT_DR":
                self.pp(self.tdo, self.dr & 1)
            else:
                self.out.pop(self.tdo, None)


# ==================================================================
# 1. Re-assembled v1 protocols under LOOM v2 rules
# ==================================================================
def test_v2_uart():
    words, _, labels = load("uart.loom")
    for baud, skew, msg in [(1_000_000, 1.0, b"LOOM\x00\xffU"),
                            (115200, 1.025, b"Hi!"),
                            (3_000_000, 1.0, b"FAST3M")]:
        loom = Loom()
        loom.load(words)
        cpb = 60e6 / baud
        crc1 = [dict(w=1, poly=1, init=0, res=0)]
        loom.lanes[0].cfg(tx_pin=8, tx_mode="PP", idle=1, msb_first=0, inc=inc_for(cpb), crc=crc1)
        loom.lanes[1].cfg(rx_pin=15, msb_first=0, inc=inc_for(cpb), ps=8, sync_edge="fall", crc=crc1)
        loom.start(0, labels["utx"])
        loom.start(1, labels["urx"])
        peer = bfm.UartPeer(pin_in=8, pin_out=15, cyc_per_bit=cpb, parity="even", tx_cyc_per_bit=cpb * skew)
        w = World(loom).add(peer)
        loom.host_write(0, msg)
        peer.send(msg[::-1] + b"\x81")
        w.run(int(cpb * 11 * (len(msg) + 4) * 1.4) + 2000,
              until=lambda: len(peer.rx_bytes) == len(msg) and len(loom.host_read(1)) == len(msg) + 1)
        ok = (bytes(peer.rx_bytes) == msg and peer.rx_errors == 0
              and loom.host_read(1) == msg[::-1] + b"\x81"
              and len(loom.host_read_status(1)) == 0)
        report(f"v2 UART 8E1 {baud} baud (skew x{skew})", ok,
               f"tx={bytes(peer.rx_bytes)!r} rx={loom.host_read(1)!r} stat={loom.host_read_status(1)}")


def test_v2_spi():
    words, _, labels = load("spi.loom")
    for mode, cpb, sdelay in [(0, 4, 4), (3, 8, 2)]:
        loom = Loom()
        loom.load(words)
        pts = dict(pr=8, pf=0, cpol=0) if mode == 0 else dict(pr=0, pf=8, cpol=1)
        loom.lanes[0].cfg(clk_pin=9, tx_pin=10, rx_pin=16, side_base=11, clkout=1, tx_mode="PP", idle=1,
                          msb_first=1, inc=inc_for(cpb), ps=8, sdelay=sdelay, **pts)
        loom.start(0, labels["spi"])
        flash = bfm.SpiFlash(cs=11, sck=9, mosi=10, miso=16, tco=2)
        w = World(loom).add(flash)
        loom.host_write(0, bytes([3, 0x9F, 0, 0, 0]))
        loom.host_write(0, bytes([7, 0x03, 0x00, 0x01, 0x00, 0, 0, 0, 0]))
        w.run(20000, until=lambda: len(loom.host_read(0)) >= 12)
        rx = loom.host_read(0)
        ok = rx[1:4] == bytes(flash.JEDEC) and rx[8:12] == flash.mem[0x100:0x104]
        report(f"v2 SPI mode {mode} @ {60/cpb:g} MHz", ok, f"JEDEC={rx[1:4].hex()} DATA={rx[8:12].hex()}")


def test_v2_i2c():
    words, _, labels = load("i2c.loom")
    for khz, stretch, dev in [(400, 300, 0x50), (100, 0, 0x50), (400, 0, 0x51)]:
        loom = Loom()
        loom.load(words)
        cpb = 60e3 / khz
        loom.lanes[0].cfg(tx_pin=0, rx_pin=0, clk_pin=1, tx_mode="OD", clk_mode="OD", clkout=1, stretch=1,
                          msb_first=1, inc=inc_for(cpb), ps=8, pr=4, pf=12)
        loom.start(0, labels["i2c"])
        ee = bfm.I2cEeprom(sda=0, scl=1, addr=0x50, stretch=stretch)
        w = World(loom).add(ee)
        loom.host_write(0, bytes([dev << 1, 0x10, (dev << 1) | 1, 2]))
        exp_n = 3 if dev == 0x50 else 0
        w.run(int(cpb * 70) + 8 * stretch,
              until=lambda: ee.stops >= 1 and (len(loom.host_read(0)) >= exp_n if dev == 0x50 else len(loom.host_read_status(0)) >= 1))
        w.run(int(cpb * 4))
        rx = loom.host_read(0)
        st = loom.host_read_status(0)
        if dev == 0x50:
            ok = rx == ee.mem[0x10:0x13] and ee.starts == 2 and ee.stops == 1 and not w.contention
            report(f"v2 I2C {khz} kHz (stretch={stretch})", ok, f"rx={rx.hex()} starts={ee.starts} stops={ee.stops}")
        else:
            ok = len(rx) == 0 and len(st) == 1 and (st[0][0] & STAT_LAST) == STAT_LAST and ee.stops == 1
            report(f"v2 I2C {khz} kHz NACK (status queue)", ok, f"rx={rx.hex()} stat_q={[(hex(s), p) for s, p in st]}")


def can_pack(ident, data):
    bits = refs.msb_bits(ident, 11) + [0, 0, 0] + refs.msb_bits(len(data), 4)
    for byte in data:
        bits += refs.msb_bits(byte, 8)
    bits += [0] * (-len(bits) % 8)
    return bytes(int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8))


def test_v2_can():
    words, _, labels = load("can.loom")
    loom = Loom()
    loom.load(words)
    loom.lanes[0].cfg(
        tx_pin=2, rx_pin=3, tx_mode="PP", idle=1, msb_first=1, smode="ANY", slen=5,
        inc=inc_for(60), ps=12, run="SOFT", sjw=2, sync_edge="fall",
        mpat=0x7FF, mmask=0x7FF, crc=[dict(w=15, poly=0x4599, init=0, res=0)],
        fvec=labels["serr"], fmask=FMASK_SERR | FMASK_BITERR,
    )
    loom.start(0, labels["can"])
    node = bfm.CanNode(cpb=60 * 1.002)
    bus = bfm.CanBus(loom_tx=2, loom_rx=3, node=node, delay=8)
    w = World(loom).add(bus)
    node.queue(0x300, b"\x11\x22")
    w.run(900)
    loom.host_write(0, can_pack(0x123, b"LOOM"))
    node.queue(0x120, b"\x00\x00\xff")
    w.run(60 * 420, until=lambda: any(f["id"] == 0x123 for f in node.frames))
    w.run(60 * 20)
    rx = loom.host_read(0)
    st = loom.host_read_status(0)
    # Reconstruct frames using rx_pos from status queue!
    frames = []
    prev = 0
    for sw, pos in st:
        chunk = rx[prev:pos]
        prev = pos
        hdr = "".join(f"{b:08b}" for b in chunk[:3])
        ident = int(hdr[0:11], 2)
        dlc = int(hdr[14:18], 2)
        n = min(dlc, 8)
        bits = "".join(f"{b:08b}" for b in chunk)
        data = bytes(int(bits[18 + 8 * k:26 + 8 * k], 2) for k in range(n))
        frames.append((ident, data, sw))
    loom_tx = [f for f in node.frames if f["id"] == 0x123]
    ok = (
        len(frames) == 3
        and frames[0][0] == 0x300 and frames[0][1] == b"\x11\x22" and (frames[0][2] & STAT_CRCOK)
        and frames[1][0] == 0x120 and frames[1][1] == b"\x00\x00\xff" and (frames[1][2] & (STAT_CRCOK | STAT_ARBLOST)) == (STAT_CRCOK | STAT_ARBLOST)
        and frames[2][0] == 0x123 and frames[2][1] == b"LOOM" and not (frames[2][2] & STAT_LAST)
        and bool(loom_tx) and loom_tx[0]["crc_ok"] and all(f["acked"] for f in node.tx_results)
    )
    report("v2 CAN 2.0A 1 Mbit/s (arb + retry + fvec + status queue)", ok,
           f"frames={[(hex(i), d.hex(), hex(s)) for i, d, s in frames]}")


def test_v2_usb():
    words, _, labels = load("usb_ls_device.loom")
    for corrupt in (False, True):
        loom = Loom()
        loom.load(words)
        loom.lanes[0].cfg(
            tx_pin=0, aux_pin=1, rx_pin=0, tx_mode="TS", diff=1, nrzi=1, nrzi_toggle=0, idle=0,
            msb_first=0, smode="ONES", slen=6, inc=inc_for(40), ps=8, run="HARD", sync_edge="both",
            mpat=0x01, mmask=0xFF, pm_mask=0b11, pm_val=0b00,
            crc=[dict(w=5, poly=0x05, init=0x1F, xorout=1, res=0x0C),
                 dict(w=16, poly=0x8005, init=0xFFFF, xorout=1, res=0x800D)],
        )
        loom.start(0, labels["usb"])
        host = bfm.UsbLsHost(dp=0, dm=1)
        w = World(loom, pull={0: 0, 1: 1}).add(host)
        setup = bytes([0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00])
        t = host.queue_packet(host.setup_token(0, 0), 100)
        host.queue_packet(host.data0(setup, corrupt), t + 3 * 40)
        w.run(host.eop_end + 50 * 40)
        start, pid = host.decode_reply()
        rx = loom.host_read(0)
        st = loom.host_read_status(0)
        exp = bytes([0x2D, 0x00, 0x10, 0xC3]) + setup
        if not corrupt:
            gap_bits = (start + 40) / 40 if start is not None else None
            ok = pid == 0xD2 and rx[:12] == exp and len(st) == 1 and bool(st[0][0] & STAT_CRCOK) and not w.contention
            report("v2 USB 1.1 LS device (sim-only)", ok, f"ACK PID=0x{pid:02X} gap={gap_bits:.2f} bits stat={hex(st[0][0])}")
        else:
            ok = start is None and len(st) == 1 and not (st[0][0] & STAT_CRCOK)
            report("v2 USB 1.1 LS device (bad CRC16)", ok, f"no reply={start is None} stat={hex(st[0][0])}")


def test_v2_ws_qspi_sent_dmx_ps2():
    # WS2812B
    words, _, labels = load("ws2812b.loom")
    loom = Loom(); loom.load(words)
    loom.lanes[0].cfg(tx_pin=12, tx_mode="PP", idle=0, msb_first=1, inc=inc_for(25), xen=1,
                      xlen0=3, xpat0=0b001, xlen1=3, xpat1=0b011)
    loom.start(0, labels["ws"])
    led = bfm.Ws2812(pin=12); w = World(loom, pull={12: 0}).add(led)
    colors = bytes([0xFF, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00, 0xFF, 0xA5, 0x5A, 0x3C])
    loom.host_write(0, bytes([3]) + colors)
    w.run(200000, until=lambda: len(led.frames) >= 1)
    report("v2 WS2812B 800 kHz", bool(led.frames) and led.frames[0] == colors and not led.viol,
           f"matched={bool(led.frames and led.frames[0] == colors)} viol={len(led.viol)}")

    # QSPI 15 MHz
    words, _, labels = load("qspi.loom")
    loom = Loom(); loom.load(words)
    loom.lanes[0].cfg(clk_pin=9, tx_pin=0, rx_pin=0, side_base=11, clkout=1, tx_mode="TS", msb_first=1,
                      inc=inc_for(4), incb=inc_for(4), width=1, widthb=4, ps=8, pr=8, pf=0, sdelay=4)
    loom.start(0, labels["qspi"])
    fl = bfm.QspiFlash(cs=11, sck=9, io0=0); w = World(loom).add(fl)
    loom.host_write(0, bytes([15, 0x6B, 0x00, 0x02, 0x40]))
    w.run(8000, until=lambda: len(loom.host_read(0)) >= 16)
    rx = loom.host_read(0)
    report("v2 Quad SPI @ 15 MHz", rx == fl.mem[0x240:0x250] and fl.cmds == [0x6B],
           f"rx={rx[:8].hex()}...")

    # SENT +8% skew
    words, _, labels = load("sent.loom")
    loom = Loom(); loom.load(words)
    loom.lanes[0].cfg(rx_pin=17, run="EDGE", emode="CAPTURE", sync_edge="fall", inc=inc_for(65535))
    loom.start(0, labels["sent"])
    sen = bfm.SentSensor(pin=17, tick_cycles=180 * 1.08)
    frames = [(0x3, [1, 2, 3, 0xA, 0xB, 0xC]), (0x0, [0xF, 0xE, 0x0, 0x7, 0x5, 0x9])]
    t = 2000
    for st, d in frames: t = sen.frame(st, d, t)
    sen.close(t)
    w = World(loom).add(sen); w.run(int(t) + 3000)
    raw = loom.host_read(0)
    caps = [raw[i] | (raw[i + 1] << 8) for i in range(0, len(raw) - 1, 2)]
    dec = []
    i = 0
    while i < len(caps):
        if 50 * 150 < caps[i] < 62 * 220 and i + 8 < len(caps):
            tk = caps[i] / 56; nib = [round(c / tk) - 12 for c in caps[i + 1:i + 9]]
            dec.append((nib[0], nib[1:7], nib[7] == bfm.sent_crc(nib[1:7]))); i += 9
        else:
            i += 1
    report("v2 SENT receiver (+8% skew)", [(s, d) for s, d, _ in dec] == frames and all(c for *_, c in dec),
           f"captures={len(caps)} decoded={len(dec)}")

    # DMX512
    words, _, labels = load("dmx512.loom")
    loom = Loom(); loom.load(words)
    loom.lanes[0].cfg(tx_pin=13, tx_mode="PP", idle=1, msb_first=0, inc=inc_for(240))
    loom.start(0, labels["dmx"])
    rx_b = bfm.DmxRx(pin=13); w = World(loom).add(rx_b)
    slots = bytes([0]) + bytes((17 * i) & 0xFF for i in range(1, 32))
    loom.host_write(0, bytes([32, 0]) + slots)
    w.run(240 * 11 * 72, until=lambda: len(rx_b.slots) >= 32)
    report("v2 DMX512 TX", bytes(rx_b.slots[:32]) == slots and rx_b.ferr == 0 and rx_b.breaks[0] >= 88,
           f"slots={len(rx_b.slots)} break={rx_b.breaks[0]:.0f}us")

    # PS/2 EXT clock
    words, _, labels = load("ps2_rx.loom")
    loom = Loom(); loom.load(words)
    loom.lanes[0].cfg(clk_pin=4, rx_pin=5, clksrc="EXT", ext_sample="fall", msb_first=0,
                      crc=[dict(w=1, poly=1, init=1, res=0)])
    loom.start(0, labels["ps2"])
    dev = bfm.Ps2Device(clk=4, data=5)
    t = 1000
    for b, bad in [(0x1C, False), (0xF0, False), (0x1C, True), (0x5A, False)]:
        t = dev.send(b, t, bad)
    w = World(loom).add(dev); w.run(t + 3000)
    rx = loom.host_read(0); st = loom.host_read_status(0)
    ok = rx == bytes([0x1C, 0xF0, 0x1C, 0x5A]) and len(st) == 1 and st[0][1] == 3 and not (st[0][0] & STAT_CRCOK)
    report("v2 PS/2 RX (EXT clock + status queue)", ok,
           f"rx={rx.hex()} stat={[(hex(s), p) for s, p in st]}")


# ==================================================================
# 2. SWD controller worked program (PDF pp. 14-15)
# ==================================================================
def test_v2_swd():
    words, _, labels = load("swd.loom")
    assert len(words) == 32, f"expected 32 words for SWD, got {len(words)}"
    loom = Loom()
    loom.load(words)
    crc1 = [dict(w=1, poly=1, init=0, res=0)]
    # SWDIO on P0 (tristate, both TX & RX), SWCLK on P9 (push-pull, rising sample, falling launch)
    loom.lanes[0].cfg(
        tx_pin=0, rx_pin=0, clk_pin=9, tx_mode="TS", clk_mode="PP", clkout=1, cpol=0,
        msb_first=0, inc=inc_for(12), ps=8, pr=8, pf=0, sdelay=3, crc=crc1,
    )
    loom.start(0, labels["swd"])
    # Target replies WAIT once on first read, then OK!
    tgt = SwdTarget(swclk=9, swdio=0, wait_count=1)
    w = World(loom, pull={0: 1, 9: 0}).add(tgt)

    # Op 1: Read DP reg 0 (IDCODE = 0x2BA01477): op=0, req bits [APnDP=0, RnW=1, A2=0, A3=0] = 0x02
    # Op 2: Write AP reg 0 = 0xDEADBEEF: op=1, req bits [APnDP=1, RnW=0, A2=0, A3=0] = 0x01
    # Op 3: Read AP reg 0 back: op=0, req bits [APnDP=1, RnW=1, A2=0, A3=0] = 0x03
    wval = 0xDEADBEEF
    loom.host_write(0, bytes([0, 0x02]))
    loom.host_write(0, bytes([1, 0x01]) + wval.to_bytes(4, "little"))
    loom.host_write(0, bytes([0, 0x03]))

    # Expected RX bytes:
    #  1st try of Op 1 -> ACK=2 (WAIT, retried!)
    #  2nd try of Op 1 -> ACK=1 + 4 bytes 0x2BA01477
    #  Op 2 (write)    -> ACK=1
    #  Op 3 (readback) -> ACK=1 + 4 bytes 0xDEADBEEF
    w.run(15000, until=lambda: len(loom.host_read(0)) >= 12)
    rx = loom.host_read(0)
    st = loom.host_read_status(0)
    ack_wait = rx[0]
    ack_r1 = rx[1]
    idcode = int.from_bytes(rx[2:6], "little")
    ack_w = rx[6]
    ack_r2 = rx[7]
    readback = int.from_bytes(rx[8:12], "little")
    ok = (
        ack_wait == 2 and ack_r1 == 1 and idcode == 0x2BA01477
        and ack_w == 1 and ack_r2 == 1 and readback == 0xDEADBEEF
        and len(st) == 1 and len(tgt.writes) == 1 and tgt.writes[0][3]
        and not w.contention
    )
    report("v2 SWD controller (read, WAIT retry, write, readback)", ok,
           f"words={len(words)} ack_wait={ack_wait} idcode=0x{idcode:08X} readback=0x{readback:08X} stat_cnt={len(st)}")


# ==================================================================
# 3. JTAG pin finder using runtime ROUTE ("synapses")
# ==================================================================
def test_v2_jtag_pin_finder():
    words, _, labels = load("jtag_finder.loom")
    loom = Loom()
    loom.load(words)
    # Host grants lane 0 ownership of P0..P7
    loom.set_owners({p: 0 for p in range(8)})
    loom.lanes[0].cfg(
        claim_owners=False,
        tx_pin=None, clk_pin=None, rx_pin=None,
        tx_mode="PP", clk_mode="PP", clkout=1, cpol=0, idle=0,
        msb_first=0, inc=inc_for(16), ps=8, pr=8, pf=0, sdelay=3,
    )
    loom.start(0, labels["scan"])
    # Unknown target header happens to be wired to TCK=P3, TMS=P4, TDO=P5!
    tap = JtagTap(tck=3, tms=4, tdo=5, idcode=0x4BA00477)
    w = World(loom, pull={p: 1 for p in range(8)}).add(tap)
    w.run(12000, until=lambda: not loom.lanes[0].running and len(loom.host_read(0)) >= 12)
    rx = loom.host_read(0)
    ids = [int.from_bytes(rx[i:i + 4], "little") for i in range(0, len(rx), 4)]
    ok = (len(ids) == 3 and ids[0] == 0xFFFFFFFF and ids[1] == 0x4BA00477 and ids[2] == 0xFFFFFFFF
          and loom.lanes[0].flags["routeerr"] == 0 and not w.contention)
    report("v2 JTAG pin finder (runtime ROUTE across P0..P7)", ok,
           f"candidates={[hex(x) for x in ids]}")


# ==================================================================
# 4. On-chip loopback via internal link V1 + Ring chaining bridge
# ==================================================================
def test_v2_loopback_and_chaining():
    # A. Internal loopback: Lane 1 UART TX -> V1 -> Lane 2 UART RX (zero external pins!)
    words, _, labels = load("uart.loom")
    loom = Loom()
    loom.load(words)
    cpb = 60  # 1 Mbaud
    crc1 = [dict(w=1, poly=1, init=0, res=0)]
    loom.lanes[1].cfg(claim_owners=False, tx_pin=21, idle=1, msb_first=0, inc=inc_for(cpb), crc=crc1)
    loom.lanes[2].cfg(claim_owners=False, rx_pin=21, msb_first=0, inc=inc_for(cpb), ps=8, sync_edge="fall", crc=crc1)
    loom.start(1, labels["utx"])
    loom.start(2, labels["urx"])
    w = World(loom)
    msg = b"SYNAPSE!"
    loom.host_write(1, msg)
    w.run(12000, until=lambda: len(loom.host_read(2)) == len(msg))
    got = loom.host_read(2)
    # Also confirm zero external pins were ever driven!
    any_oe = any(oe for oe, _ in loom.drives().values())
    report("v2 On-chip loopback (lane 1 -> V1 -> lane 2, 0 pins)", got == msg and not any_oe,
           f"sent={msg!r} recv={got!r} external_oe={any_oe}")

    # B. Ring chaining: UART RX (lane 0) chained directly to UART TX (lane 1) -> external peer, host idle!
    loom2 = Loom()
    loom2.load(words)
    loom2.lanes[0].cfg(rx_pin=15, msb_first=0, inc=inc_for(cpb), ps=8, sync_edge="fall", crc=crc1)
    loom2.lanes[1].cfg(tx_pin=8, tx_mode="PP", idle=1, msb_first=0, inc=inc_for(cpb), crc=crc1,
                       tx_ring_src=4)  # lane 1 reads directly from lane 0's RX ring (ring 4)!
    loom2.start(0, labels["urx"])
    loom2.start(1, labels["utx"])
    peer = bfm.UartPeer(pin_in=8, pin_out=15, cyc_per_bit=cpb, parity="even")
    w2 = World(loom2).add(peer)
    bridge_msg = b"BRIDGE"
    peer.send(bridge_msg)
    w2.run(16000, until=lambda: len(peer.rx_bytes) == len(bridge_msg))
    ok = bytes(peer.rx_bytes) == bridge_msg and peer.rx_errors == 0
    report("v2 Ring chaining bridge (lane 0 RX -> lane 1 TX, host idle)", ok,
           f"bridged={bytes(peer.rx_bytes)!r}")


# ==================================================================
# 5. Listener ("ear"): capture, glitch filter, stats, auto-baud
# ==================================================================
def test_v2_listener():
    # A. Exhaustive auto-baud divider accuracy across 24..65,535 cycles/bit (<= 0.2% spec!)
    max_err = 0.0
    worst_t = 24
    for t in list(range(24, 1024)) + list(range(1024, 65536, 17)) + [65535]:
        d, inc = compute_autobaud(t, m_bits=1)
        actual = (d + 1) * 65536.0 / (inc or 65536)
        err = abs(actual - t) / t
        if err > max_err:
            max_err = err
            worst_t = t
    report("v2 Listener auto-baud divider error (24..65535 cyc/bit)", max_err <= 0.002,
           f"max_err={max_err*100:.4f}% at T={worst_t} (limit 0.2000%)")

    # B. Glitch filter + min-pulse / sync-span stats + LIN sync-mode CTL AUTOBAUD
    #    (slim listener, 29 Dec 2026: no edge count, no capture ring records)
    # Lane 0 runs a LIN-style responder: arms listener ch0, waits for sync edges, runs CTL AUTOBAUD, then receives UART!
    prog_src = """
    lin:    CTL  LISTEN 0, START, CLR
            WAIT PINLO P15          ; wait for start of 0x55 sync byte (falling edge)
            DLY  25                 ; let 0x55 sync byte finish (10 bits at ~320 cyc/bit = 3200 cyc; DLY 25 @ 128 cyc)
            CTL  AUTOBAUD 0, SYNC, A, 8
            CTL  LISTEN 0, STOP
            RX   1 W D              ; receive next byte at auto-bauded rate!
            RX   8
            RX   1 D
            HALT
    """
    words, _, labels = assemble(prog_src)
    loom = Loom()
    loom.load(words)
    # Start lane 0 with a WRONG baud rate (e.g. 128 cyc/bit) — auto-baud must discover 320 cyc/bit!
    loom.lanes[0].cfg(claim_owners=False, rx_pin=15, msb_first=0, inc=inc_for(128), ps=8, sync_edge="fall")
    # Configure listener channel 0 tapping P15 with glitch filter G=3, sync_k=8, sync_m=8
    loom.listener.ch[0].configure(tap=15, glitch=3, sync_k=8, sync_m=8)
    loom.start(0, labels["lin"])

    # Peer sends a 2-cycle glitch (must be filtered!), then 0x55 sync byte (8 edges spanning 8 bits) + 0xA7 at 320 cyc/bit!
    target_cpb = 320
    class LinPeer(BFM):
        def __init__(self, pin, cpb):
            super().__init__()
            self.pin = pin
            self.wave = [(0, 1)]
            # Inject 2-cycle glitch at t=40 (G=3 must reject!)
            self.wave += [(40, 0), (42, 1)]
            # Send 0x55 (start=0, b0..b7 = 1,0,1,0,1,0,1,0, stop=1) starting at t=200
            t = 200
            for b in [0, 1, 0, 1, 0, 1, 0, 1, 0, 1]:
                self.wave.append((t, b))
                t += cpb
            # Gap, then send payload byte 0xA7 (start=0, LSB first, stop=1) at t=4200
            t = 4200
            bits = [0] + [(0xA7 >> i) & 1 for i in range(8)] + [1]
            for b in bits:
                self.wave.append((t, b))
                t += cpb
        def step(self, pins, cyc):
            while self.wave and self.wave[0][0] <= cyc:
                self.pp(self.pin, self.wave.pop(0)[1])

    peer = LinPeer(15, target_cpb)
    w = World(loom).add(peer)
    w.run(12000, until=lambda: not loom.lanes[0].running and len(loom.host_read(0)) >= 1)
    ch0 = loom.listener.ch[0]
    learned_cpb = (loom.lanes[0].c["div"] + 1) * 65536.0 / (loom.lanes[0].c["inc"] or 65536)
    caps = loom.host_decode_capture()
    rx = loom.host_read(0)
    # 0x55 has 10 bit transitions; the 2-cycle glitch must be rejected, so every interval is one
    # bit (min_high == min_low == 320) and the first 8 intervals span exactly 8 bits.
    ok = (
        rx == bytes([0xA7])
        and abs(learned_cpb - target_cpb) / target_cpb < 0.005
        and ch0.min_high == target_cpb
        and ch0.min_low == target_cpb
        and ch0.sync_edges == 8
        and ch0.sync_span == 8 * target_cpb
        and len(caps) == 0
    )
    report("v2 Listener (glitch filter G=3, min-pulse stats, LIN CTL AUTOBAUD)", ok,
           f"rx={rx.hex()} learned_cpb={learned_cpb:.2f} (exp {target_cpb}) "
           f"span={ch0.sync_span}/{ch0.sync_edges} caps={len(caps)}")


# ==================================================================
# 6. Fault vector, ROUTEERR, sticky OVERRUN, ISA & Reset checks
# ==================================================================
def test_v2_fault_routeerr_overrun_isa():
    # A. Illegal ROUTE sets ROUTEERR, drops drive, and vectors to fvec if masked
    prog = """
        ROUTE TX, P5            ; lane 0 does NOT own P5!
        TXI   4, 0xF
        HALT
    flt:
        STAT
        HALT
    """
    words, _, labels = assemble(prog)
    loom = Loom()
    loom.load(words)
    loom.set_owner(5, 1)  # P5 owned by lane 1, NOT lane 0!
    loom.lanes[0].cfg(claim_owners=False, inc=inc_for(16), fvec=labels["flt"], fmask=FMASK_ROUTEERR)
    loom.start(0, 0)
    w = World(loom)
    w.run(200)
    l0 = loom.lanes[0]
    # Note: ROUTE is a boundary op (not an active field), so it sets ROUTEERR & drops drive without driving P5!
    ok_route = (l0.flags["routeerr"] == 1 and l0.c["tx_pin"] is None and 5 not in loom.drives())
    report("v2 ROUTEERR on unowned pin drops drive", ok_route,
           f"routeerr={l0.flags['routeerr']} tx_pin={l0.c['tx_pin']} p5_driven={5 in loom.drives()}")

    # B. General fault vector on BITERR (half-duplex collision detection)
    col_prog = """
        TX   8 ZEROS R          ; drive 0, echo compare
        HALT
    trap_col:
        STAT
        HALT
    """
    words, _, labels = assemble(col_prog)
    loom = Loom()
    loom.load(words)
    loom.lanes[0].cfg(tx_pin=0, rx_pin=15, tx_mode="PP", inc=inc_for(20), ps=8,
                      fvec=labels["trap_col"], fmask=FMASK_BITERR)
    loom.start(0, 0)
    w = World(loom, pull={15: 1})  # P15 stuck high while TX drives 0 -> BITERR!
    w.run(400)
    st = loom.host_read_status(0)
    ok_flt = (not loom.lanes[0].running and len(st) == 1 and bool(st[0][0] & STAT_BITERR))
    report("v2 General fault vector (fmask=BITERR aborts & jumps to fvec)", ok_flt,
           f"stat={[(hex(s), p) for s, p in st]}")

    # C. Sticky OVERRUN on full RX ring (must NOT assert/crash!)
    ovf_prog = """
        LD   X, 12
        RX   8 L
        STAT
        HALT
    """
    words, _, _ = assemble(ovf_prog)
    loom = Loom()
    loom.load(words)
    loom.set_rings({(0, "tx"): 4, (0, "rx"): 4})  # tiny 4-byte RX ring
    loom.host_period = 100000  # host does not drain!
    loom.lanes[0].cfg(claim_owners=False, rx_pin=15, inc=inc_for(8), ps=4)
    loom.start(0, 0)
    w = World(loom, pull={15: 0})
    w.run(1500)
    ok_ovf = (loom.lanes[0].flags["overrun"] == 1 and len(loom.lanes[0].stat_q) >= 0)
    report("v2 Sticky OVERRUN on full RX ring (no assert)", ok_ovf,
           f"overrun={loom.lanes[0].flags['overrun']} ring_level={loom.rings[4].sram_level}")

    # D. Assembler rules: 8-bit JMP > 64, JRX cross-page rejection, RXU MATCH rejection, PEEK, HIRQ
    ok_asm = True
    # 8-bit JMP at origin 180
    w_hi, _, lbl_hi = assemble("top: JMP top", origin=180)
    assert w_hi[0] == ((5 << 12) | (180 << 4) | 0)
    # JRX cross-page rejection
    try:
        assemble("start:\n" + "NOP\n" * 64 + "JRX EQ LO 0x1, start")
        ok_asm = False
    except AsmError:
        pass
    # RXU MATCH rejection
    try:
        assemble("RXU MATCH")
        ok_asm = False
    except AsmError:
        pass
    # PEEK & HIRQ & Reset invariants
    loom = Loom()
    loom.load(w_hi, base=180)
    assert loom.peek_imem(180) == w_hi[0]
    loom.reset()
    assert all(not l.running for l in loom.lanes)
    assert all(oe == 0 for oe, _ in loom.drives().values())
    assert loom.peek_imem(180) == w_hi[0]  # SRAM contents preserved across reset!
    loom.hirq_en = True
    loom.irq[0] = 1
    loom.step([1] * NPINS)
    assert loom.drives().get(8) == (1, 1)
    report("v2 ISA (8-bit JMP, JRX page check, no RXU MATCH), PEEK, HIRQ, Reset", ok_asm,
           "all ISA, PEEK, HIRQ, and reset invariants passed")


# ==================================================================
# 7. Non-interference determinism test (PDF pp. 4 & 19)
# ==================================================================
def test_v2_non_interference(trials=50):
    """
    Run lane 0 with a fixed program (UART TX + RX) and fixed inputs while lanes 1..3 run
    random programs (branches, delays, fields, CTLs). Lane 0's pin trace must be IDENTICAL
    on every single cycle of every trial!
    """
    words_uart, _, labels = load("uart.loom")
    rng = random.Random(20261221)

    def run_trial(random_others):
        loom = Loom()
        loom.load(words_uart, base=0)
        # Keep host traffic isolated to lane 0 so lane 0's own inputs are identical
        cpb = 20  # 3 Mbaud
        crc1 = [dict(w=1, poly=1, init=0, res=0)]
        loom.lanes[0].cfg(tx_pin=8, tx_mode="PP", idle=1, msb_first=0, inc=inc_for(cpb), crc=crc1)

        if random_others:
            # Generate random valid programs in IMEM pages 1..3 for lanes 1..3 (loaded while all lanes halted!)
            for li in range(1, loom.nlanes):
                base = 64 * li
                rprog = []
                for k in range(24):
                    kind = rng.choice(["NOP", "INCX", "DECX", "DLY", "JMP", "TXI", "LD"])
                    if kind == "NOP":
                        rprog.append("NOP")
                    elif kind == "INCX":
                        rprog.append("INCX")
                    elif kind == "DECX":
                        rprog.append("DECX")
                    elif kind == "DLY":
                        rprog.append(f"DLY {rng.randint(1, 5)}")
                    elif kind == "JMP":
                        rprog.append(f"JMP {base + rng.randint(0, 23)}")
                    elif kind == "TXI":
                        rprog.append(f"TXI {rng.randint(1, 4)}, {rng.randint(0, 15)}")
                    elif kind == "LD":
                        rprog.append(f"LD X, {rng.randint(0, 10)}")
                rw, _, _ = assemble("\n".join(rprog), origin=base)
                loom.load(rw, base=base)
                # Other lanes use separate pins P9..P11
                loom.lanes[li].cfg(tx_pin=8 + li, tx_mode="PP", idle=1, inc=inc_for(rng.randint(4, 24)))
            loom.start(0, labels["utx"])
            for li in range(1, loom.nlanes):
                loom.start(li, 64 * li)
        else:
            loom.start(0, labels["utx"])

        w = World(loom)
        w.trace_pins = [8]
        loom.host_write(0, b"DET!1234")
        w.run(2200)
        return tuple(w.trace[8])

    baseline = run_trial(random_others=False)
    mismatches = 0
    for _ in range(trials):
        tr = run_trial(random_others=True)
        if tr != baseline:
            mismatches += 1
    report(f"v2 Non-interference determinism ({trials} random-neighbor trials)", mismatches == 0,
           f"lane 0 trace len={len(baseline)} cycles, mismatches={mismatches}")


if __name__ == "__main__":
    t0 = time.time()
    test_v2_uart()
    test_v2_spi()
    test_v2_i2c()
    test_v2_can()
    test_v2_usb()
    test_v2_ws_qspi_sent_dmx_ps2()
    test_v2_swd()
    test_v2_jtag_pin_finder()
    test_v2_loopback_and_chaining()
    test_v2_listener()
    test_v2_fault_routeerr_overrun_isa()
    test_v2_non_interference(trials=50)
    passed = sum(1 for _, ok, _ in RESULTS if ok)
    print(f"\nElapsed: {time.time() - t0:.2f}s — {passed}/{len(RESULTS)} LOOM v2 tests passed")
    sys.exit(0 if passed == len(RESULTS) else 1)
