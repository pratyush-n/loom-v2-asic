"""
LOOM v2 cycle-accurate reference model (one step() = one 60 MHz clock).

Implements the LOOM v2 architecture draft:
  1. 256 x 16 single-port instruction SRAM, 8-bit PC, fixed-slot fetch (lane i reads on cycle i mod 4)
     with 1-cycle registered read and 2-entry prefetch buffer; 1 control op every 4 cycles per lane.
  2. 128 x 8 single-port ring memory (flops) holding up to 10 rings (4 TX, 4 RX, capture ring 8, spare ring 9),
     10-requester bounded round-robin arbiter (worst wait 10 cycles), 2-byte staging buffers per lane
     per direction, sticky OVERRUN flag, and per-lane 2-entry status queues in flops ({status16, rx_pos}).
  3. LOOM-lite cuts: no CRC cascade (1..16-bit per lane), no RXU MATCH lookahead, no DDR clock,
     no XPAND collapse. Keeps EXT clock mode and EDGE (SAMPLE / INTERVAL / CAPTURE) modes.
  4. General fault vector (fvec 8-bit, fmask 6-bit over BITERR, SERR, ARBLOST, EDGETO, TIMEOUT, ROUTEERR).
  5. Add-on 1 — Route table ("synapses"): 24 sources (P0..P19 + internal links V0..V3), per-pin 3-bit
     owner field (host-writable only when halted), runtime ROUTE role, src at chip boundary with
     owner enforcement and sticky ROUTEERR, optional ring chaining.
  6. Add-on 2 — Listener ("ear"): 2 channels, 24-to-1 tap, G-cycle glitch filter (G=0..15), shared
     prescaler (1/16/256/4096), 4-entry event queue writing 3-byte records to capture ring 8,
     exact statistics (edge_count, min_high, min_low, max_interval, sync_span), shared 16-cycle
     auto-baud divider (<=0.2% error across 24..65,535 cycles/bit), CTL AUTOBAUD & CTL LISTEN.
  7. Reset semantics: every flop reset to deterministic state (lanes halted, uio_oe=0, route table
     empty, rings empty); SRAM contents preserved across reset.
  8. Host SPI command interface (0x1L CFG, 0x20 IMEM, 0x30 RING, 0x4m RUN, 0x5L STREAM, 0x6r SELRX,
     0x7x STATUS, 0x80 ROUTE, 0x9c LISTEN, 0xA0 STATS, 0xB0 PEEK) + optional P8 HIRQ.
"""
from collections import deque
from isa import (
    decode, CTL_SUB, IMEM_SIZE, ROUTE_NONE,
    FMASK_BITERR, FMASK_SERR, FMASK_ARBLOST, FMASK_EDGETO, FMASK_TIMEOUT, FMASK_ROUTEERR,
)

NPINS = 20
NVIRTS = 4
NSRCS = NPINS + NVIRTS        # 0..19 = P0..P19, 20..23 = V0..V3
OWNER_NONE = 7
RING_POOL_SIZE = 128   # 128 x 8 flop ring memory (31 Dec 2026: was the 1024x8 SRAM macro)
NRINGS = 10                   # 0..3 lane TX, 4..7 lane RX, 8 capture, 9 spare
CAPTURE_RING = 8
SPARE_RING = 9
PIN_CAP = ["io"] * 8 + ["o"] * 7 + ["i"] * 5  # P0-7 uio, P8-14 uo_out[7:1], P15-19 ui_in[7:3]

CTL = {v: k for k, v in CTL_SUB.items()}
CTL_NOP_WORD = (8 << 12) | (CTL_SUB["NOP"] << 7)

# Status word bit definitions (16-bit entry in 2-entry per-lane status queue)
STAT_LAST = 1 << 0
STAT_CRCOK = 1 << 1
STAT_ARBLOST = 1 << 2
STAT_BITERR = 1 << 3
STAT_SERR = 1 << 4
STAT_TIMEOUT = 1 << 5
STAT_UNDERRUN = 1 << 6
STAT_MARKER = 1 << 7          # always 1 (matches v1 bit 7)
STAT_OVERRUN = 1 << 8
STAT_EDGETO = 1 << 9
STAT_ROUTEERR = 1 << 10


def crc_default():
    return dict(w=16, poly=0x1021, init=0xFFFF, xorout=0, res=0)


DEFAULT_CFG = dict(
    tx_pin=None, aux_pin=None, clk_pin=None, rx_pin=None, side_base=None,
    tx_mode="PP", clk_mode="PP", side_mode="PP", idle=1, tx_inv=0, rx_inv=0, diff=0,
    div=0, inc=4096, xen=0, divb=0, incb=4096, xenb=0, width=1, widthb=1,
    ps=8, pr=None, pf=None, sdelay=0, clkout=0, cpol=0, stretch=0,
    clksrc="INT", ext_launch="fall", ext_sample="rise", ext_pre=1,
    run="OFF", sync_edge="fall", sync_src="RX", sph=0, hold=0, sjw=2, emode="SAMPLE", thr=8,
    nrzi=0, nrzi_toggle=0, smode="OFF", slen=6,
    xlen0=1, xpat0=0, xlen1=1, xpat1=1, xsamp=0, xorlev=0,
    msb_first=1,
    mpat=0, mmask=0, pm_mask=0, pm_val=0,
    fvec=0, fmask=0,          # general fault vector (replaces v1 CAN-only trap)
    edge_latch=15,
    tx_ring_src=None,         # None = own TX ring (lane idx), or 4..7 for ring chaining
)


class RingDesc:
    """Descriptor for one ring partitioned inside the 128 x 8 ring memory."""
    def __init__(self, base=0, size=0):
        self.base = base
        self.size = size
        self.reset_ptrs()

    def reset_ptrs(self):
        self.wr_ptr = 0
        self.rd_ptr = 0
        self.sram_level = 0
        self.marked = False
        self.mark_ptr = 0
        self.mark_held = 0
        self.stage_held = 0
        self.total_written = 0

    def protected(self):
        return self.sram_level + (self.mark_held if self.marked else self.stage_held)

    def space(self):
        if self.size == 0:
            return 0
        return max(0, self.size - self.protected())


class Stuff:
    def __init__(self):
        self.reset()

    def reset(self):
        self.val, self.run = None, 0

    def due(self, mode, n):
        return mode != "OFF" and self.run >= n

    @staticmethod
    def value(mode, val):
        return {"ONES": 0, "ZEROS": 1}.get(mode, 1 - (val or 0))

    def data(self, mode, b):
        if mode == "ONES":
            self.run = self.run + 1 if b == 1 else 0
        elif mode == "ZEROS":
            self.run = self.run + 1 if b == 0 else 0
        elif mode == "ANY":
            if b == self.val:
                self.run += 1
            else:
                self.val, self.run = b, 1

    def stuffed(self, mode, b):
        if mode == "ANY":
            self.val, self.run = b, 1
        else:
            self.run = 0


class Field:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def _src_to_cfg(src):
    if src is None or src >= NSRCS:
        return None
    return src


def _cfg_to_src(val):
    if val is None:
        return ROUTE_NONE
    return val


def compute_autobaud(t_total_cycles, m_bits=1):
    """
    Exact arithmetic of the shared 16-cycle auto-baud divider.
    Given measured span `t_total_cycles` across `m_bits` bit times, returns (div, inc)
    with rounding error <= 0.2% across 24..65,535 cycles/bit.
    """
    if m_bits < 1:
        m_bits = 1
    if t_total_cycles < 24 * m_bits:
        t_total_cycles = 24 * m_bits
    t_bit_approx = t_total_cycles // m_bits
    if t_bit_approx > 65535:
        t_bit_approx = 65535
    div = (t_bit_approx >> 8) & 0xFF
    num = ((div + 1) * m_bits) << 16
    # 16-cycle restoring division with rounding (half-up)
    q = (num + (t_total_cycles >> 1)) // t_total_cycles
    if q >= 65536:
        inc = 0
    elif q < 1:
        inc = 1
    else:
        inc = q
    return div, inc


class ListenerChannel:
    """One channel of the LOOM v2 Listener ('ear')."""
    def __init__(self, idx):
        self.idx = idx
        self.reset()

    def reset(self):
        self.en = False
        self.tap = ROUTE_NONE       # 0..23 or ROUTE_NONE
        self.glitch = 0             # G in 0..15 cycles
        self.sync_k = 8             # edges to span in sync mode
        self.sync_m = 8             # bit count M in sync mode
        self.filt_level = 1
        self.filt_cnt = 0
        self.filt_init = False
        self.interval = 0
        self.sat = 0
        self.seen_first = False
        self.clear_stats()

    def clear_stats(self):
        self.edge_count = 0
        self.min_high = 0xFFFF
        self.min_low = 0xFFFF
        self.max_interval = 0
        self.sync_span = 0
        self.sync_edges = 0
        self.sync_done = False
        self.seen_first = False
        self.interval = 0
        self.sat = 0

    def configure(self, tap=None, glitch=None, en=None, sync_k=None, sync_m=None, clear=False):
        if tap is not None:
            self.tap = tap
            self.filt_init = False
            self.filt_cnt = 0
        if glitch is not None:
            self.glitch = glitch & 0xF
        if sync_k is not None:
            self.sync_k = sync_k & 0xFF
        if sync_m is not None:
            self.sync_m = sync_m & 0xF
        if clear:
            self.clear_stats()
        if en is not None:
            self.en = bool(en)


class Listener:
    """
    Add-on 2: listener ('ear'), slim version (29 Dec 2026): ONE channel with glitch filter,
    prescaler, min_high/min_low/sync-span statistics and the 16-cycle auto-baud divider.
    Channel 1, the event queue / capture ring 8 records, edge_count and max_interval were cut
    to fit the 8x4 tile. Every channel number aliases the one channel (self.ch[0] is self.ch[1]).
    Auto-baud: request registered, T/M setup next cycle, then 16 divider steps (AB_LATENCY cycles
    busy); div/inc are written back one cycle after busy drops, 18 cycles after the request.
    """
    AB_LATENCY = 17
    PRESC_DIVS = (1, 16, 256, 4096)

    def __init__(self, loom):
        self.loom = loom
        ch0 = ListenerChannel(0)
        self.ch = [ch0, ch0]
        self.reset()

    def reset(self):
        self.ch[0].reset()
        self.presc_sel = 0          # 0=1, 1=16, 2=256, 3=4096
        self.presc_cnt = 0
        self.ev_q = deque()         # 4-entry queue of 3-byte tuples
        self.tx_bytes = deque()     # bytes unpacked from front of ev_q waiting for ring arbiter
        self.queue_ovf = False
        # Shared 16-cycle auto-baud divider state
        self.div_busy = False
        self.div_wb = None
        self.div_rem = 0
        self.div_lane = 0
        self.div_prof = 0
        self.div_res_div = 0
        self.div_res_inc = 4096

    def set_prescaler(self, sel):
        self.presc_sel = sel & 3
        self.presc_cnt = 0

    def start_autobaud(self, lane_idx, ch_idx, prof, mode, m_override=0):
        if self.div_busy:
            return False
        c = self.ch[ch_idx & 1]
        scale = self.PRESC_DIVS[self.presc_sel]
        if mode == 1:
            m = m_override if m_override else (c.sync_m or 8)
            t_total = c.sync_span * scale
            if t_total == 0:
                t_total = 24 * m
            d, inc = compute_autobaud(t_total, m_bits=m)
        else:
            shortest = min(c.min_high, c.min_low)
            if shortest == 0xFFFF:
                shortest = 24
            t_total = shortest * scale
            d, inc = compute_autobaud(t_total, m_bits=1)
        self.div_busy = True
        self.div_rem = self.AB_LATENCY
        self.div_lane = lane_idx
        self.div_prof = prof & 1
        self.div_res_div = d
        self.div_res_inc = inc
        return True

    def has_pending_byte(self):
        return False

    def pop_capture_byte(self):
        if not self.tx_bytes and self.ev_q:
            b0, b1, b2 = self.ev_q.popleft()
            self.tx_bytes.extend((b0, b1, b2))
        if self.tx_bytes:
            return self.tx_bytes.popleft()
        return None

    def step(self, src_now):
        # 1. Shared prescaler tick
        div = self.PRESC_DIVS[self.presc_sel]
        tick = (self.presc_cnt == 0)
        self.presc_cnt = (div - 1) if tick else (self.presc_cnt - 1)

        # 2. Shared 16-cycle auto-baud divider. Busy for AB_LATENCY cycles (request register,
        #    T/M setup, 16 divider steps); the profile write-back lands one cycle after busy drops
        #    (RTL: ab_done is registered, then cfg_regs writes div/inc).
        wb = self.div_wb
        self.div_wb = None
        if self.div_busy:
            self.div_rem -= 1
            if self.div_rem <= 0:
                self.div_busy = False
                # Latched like the RTL's ab_done_* registers, so a new request can start now
                self.div_wb = (self.div_lane, self.div_prof, self.div_res_div, self.div_res_inc)
        if wb:
            wl, wp, wd, wi = wb
            lane = self.loom.lanes[wl]
            if wp == 0:
                lane.c["div"] = wd
                lane.c["inc"] = wi
            else:
                lane.c["divb"] = wd
                lane.c["incb"] = wi
            lane.autobaud_done = True

        # 3. Per-channel tap -> glitch filter -> interval/stats/event queue
        for c in self.ch[:1]:
            if not c.en or c.tap >= NSRCS:
                continue
            val = src_now[c.tap]
            if not c.filt_init:
                c.filt_level = val
                c.filt_cnt = 0
                c.filt_init = True
                continue
            edge = False
            if val != c.filt_level:
                if c.glitch == 0:
                    c.filt_level = val
                    c.filt_cnt = 0
                    edge = True
                elif c.filt_cnt + 1 >= c.glitch:
                    c.filt_level = val
                    c.filt_cnt = 0
                    edge = True
                else:
                    c.filt_cnt += 1
            else:
                c.filt_cnt = 0

            if tick and c.seen_first:
                if c.interval < 0xFFFF:
                    c.interval += 1
                else:
                    c.sat = 1

            if edge:
                ivl = c.interval
                sat = c.sat
                if c.seen_first:
                    if c.filt_level == 0:
                        if ivl < c.min_high:
                            c.min_high = ivl
                    else:
                        if ivl < c.min_low:
                            c.min_low = ivl
                    if c.sync_edges < c.sync_k:
                        c.sync_span += ivl
                        c.sync_edges += 1
                        if c.sync_edges >= c.sync_k:
                            c.sync_done = True
                c.seen_first = True
                c.interval = 0
                c.sat = 0


class Lane:
    def __init__(self, loom, idx):
        self.loom, self.idx = loom, idx
        self.c = dict(DEFAULT_CFG)
        self.c["crc"] = [crc_default(), crc_default()]
        self.reset_state()

    # ---------------- reset ----------------
    def reset_state(self):
        self.phi = 0
        self.presc = 0
        self.prof = 0
        self.wait_start = False
        self.hold_active = False
        self.edge_armed = False
        self.clk_level = 0
        self.clk_free = False
        self.slot_active = False
        self.slot_tx = False
        self.slot_bit = 1
        self.slot_stuff = False
        self.slot_rx = False
        self.rx_bnd_seen = False
        self.tx_level = self.c["idle"] if hasattr(self, "c") else 1
        self.prev_slot_tx = False
        self.chip_idx = 0
        self.sym_len = 1
        self.sym_pat = 0
        self.nrzi_rx_prev = 1
        self.stuff = Stuff()
        self.txbits = deque()
        self.tx_stage = deque()        # 2-byte TX staging buffer
        self.rx_stage = deque()        # 2-byte RX staging buffer
        self.rxacc = 0
        self.rxcnt = 0
        self.rxhist = 0
        self.lastbyte = 0
        self.crcbank = 0
        self.crcreg = self.c["crc"][0]["init"] if hasattr(self, "c") else 0
        self.H = 0
        self.pend = deque()
        self.par = None
        self.cap = 0
        self.flags = dict(
            last=0, arblost=0, biterr=0, serr=0, timeout=0, underrun=0,
            edgeto=0, overrun=0, routeerr=0,
        )
        self.stat_q = deque()          # 2-entry status queue in flops: (status16, rx_pos)
        self.X = 0
        self.Y = 0
        self.T = 0
        self.T64 = False
        self.t64cnt = 0
        self.ovr = {}
        self.side = [None] * 4
        self.staged = None
        self.bnd_set = None
        self.bnd_route = None
        self.fault_release_pending = False
        self.autobaud_wait = None
        self.autobaud_done = False
        self.autobaud_issued = False
        self.ldr = None                # serial LDR from TX FIFO in progress

        # Fixed-slot fetch + 2-entry prefetch state
        self.running = False
        self.fetch_pc = 0              # 8-bit fetch PC
        self.pf = deque()              # 2-entry prefetch queue of (word, pc)
        self.ir = None
        self.ir_pc = 0
        self.flushed_this_cycle = False

        self.field = None
        self.dly = None
        self.waiting = None
        self.hunting = False
        self.stats = dict(instr=0, fields=0, fetch_stall=0)
        self.last_edge = -10**9
        self.last_retire = -10**9

    # ---------------- config helpers ----------------
    def cfg(self, claim_owners=True, **kw):
        for k, v in kw.items():
            if k == "crc":
                self.c["crc"] = [
                    dict(crc_default(), **v[0]),
                    dict(crc_default(), **(v[1] if len(v) > 1 else v[0])),
                ]
            elif k == "trap":
                # Convenience alias from v1 tests: trap=addr maps to fvec=addr, fmask |= FMASK_SERR
                if v is not None:
                    self.c["fvec"] = v & 0xFF
                    self.c["fmask"] |= FMASK_SERR
            else:
                assert k in DEFAULT_CFG, f"unknown or removed v2 config key: {k}"
                self.c[k] = v
        self.crcreg = self.c["crc"][self.crcbank]["init"]
        self.tx_level = self.c["idle"]
        # In halted config mode, optionally claim unowned output pins in the route table
        if claim_owners and not self.loom.any_running():
            wmax = max(self.c["width"], self.c["widthb"])
            if self.c["tx_pin"] is not None:
                for i in range(wmax):
                    p = self.c["tx_pin"] + i
                    if 0 <= p < NPINS and PIN_CAP[p] != "i" and self.loom.pin_owner[p] == OWNER_NONE:
                        self.loom.pin_owner[p] = self.idx
            if self.c["aux_pin"] is not None and (self.c["diff"] or self.c["aux_pin"] < NPINS):
                p = self.c["aux_pin"]
                if 0 <= p < NPINS and PIN_CAP[p] != "i" and self.loom.pin_owner[p] == OWNER_NONE:
                    self.loom.pin_owner[p] = self.idx
            if self.c["clk_pin"] is not None and (self.c["clkout"] or self.c["clksrc"] == "INT"):
                p = self.c["clk_pin"]
                if 0 <= p < NPINS and PIN_CAP[p] != "i" and self.loom.pin_owner[p] == OWNER_NONE:
                    self.loom.pin_owner[p] = self.idx
            if self.c["side_base"] is not None:
                for i in range(4):
                    p = self.c["side_base"] + i
                    if 0 <= p < NPINS and PIN_CAP[p] != "i" and self.loom.pin_owner[p] == OWNER_NONE:
                        self.loom.pin_owner[p] = self.idx

    def tx_ring_id(self):
        return self.idx if self.c["tx_ring_src"] is None else self.c["tx_ring_src"]

    def rx_ring_id(self):
        return 4 + self.idx

    def profile(self):
        c = self.c
        if self.prof == 0:
            return c["div"], c["inc"], c["xen"]
        return c["divb"], c["incb"], c["xenb"]

    def width(self):
        return self.c["width"] if self.prof == 0 else self.c["widthb"]

    def inp(self, pin, src=None):
        if pin is None or pin >= NSRCS:
            return 1
        vec = src if src is not None else self.loom.src_now
        return vec[pin]

    def sync_src_val(self, s):
        c = self.c
        sel = c["sync_src"]
        if sel == "RX":
            return self.inp(c["rx_pin"], s) ^ c["rx_inv"]
        if sel == "CLK":
            return self.inp(c["clk_pin"], s)
        if sel == "AUX":
            return self.inp(c["aux_pin"], s)
        a = self.inp(c["rx_pin"], s)
        b = self.inp(c["aux_pin"], s)
        return (a & b) if sel == "RX&AUX" else (a | b)

    # ---------------- CRC (1..16-bit, no cascade in LOOM-lite v2) ----------------
    def crc(self):
        return self.c["crc"][self.crcbank]

    def crc_feed(self, b):
        cc = self.crc()
        w = cc["w"]
        assert 1 <= w <= 16, "LOOM v2 has no CRC cascade (w must be 1..16)"
        mask = (1 << w) - 1
        fb = ((self.crcreg >> (w - 1)) & 1) ^ b
        self.crcreg = (self.crcreg << 1) & mask
        if fb:
            self.crcreg ^= cc["poly"]

    def crc_out(self):
        cc = self.crc()
        w = cc["w"]
        mask = (1 << w) - 1
        b = (self.crcreg >> (w - 1)) & 1
        self.crcreg = (self.crcreg << 1) & mask
        return b ^ (cc["xorout"] & 1)

    def crc_ok(self):
        cc = self.crc()
        mask = (1 << cc["w"]) - 1
        return (self.crcreg & mask) == (cc["res"] & mask)

    # ---------------- Staging-backed TX/RX bitstreams ----------------
    def tx_avail_bits(self):
        r = self.loom.rings[self.tx_ring_id()]
        return len(self.txbits) + 8 * (len(self.tx_stage) + r.sram_level)

    def tx_staged_bits(self):
        return len(self.txbits) + 8 * len(self.tx_stage)

    def tx_pull_byte(self):
        b = self.tx_stage.popleft()
        r = self.loom.rings[self.tx_ring_id()]
        if r.stage_held > 0:
            r.stage_held -= 1
        bits = [(b >> (7 - i)) & 1 for i in range(8)] if self.c["msb_first"] else [(b >> i) & 1 for i in range(8)]
        self.txbits.extend(bits)

    def tx_pop_bit(self):
        if not self.txbits:
            if not self.tx_stage:
                self.flags["underrun"] = 1
                return 1
            self.tx_pull_byte()
        return self.txbits.popleft()

    def rx_push_byte(self, byte_val):
        byte_val &= 0xFF
        self.lastbyte = byte_val
        if len(self.rx_stage) < 2:
            self.rx_stage.append(byte_val)
        else:
            self.flags["overrun"] = 1

    def rx_push_bit(self, b):
        if self.c["msb_first"]:
            self.rxacc = (self.rxacc << 1) | b
        else:
            self.rxacc |= b << self.rxcnt
        self.rxcnt += 1
        if self.rxcnt == 8:
            self.rx_push_byte(self.rxacc)
            self.rxacc = 0
            self.rxcnt = 0

    def rx_flush(self):
        if self.rxcnt:
            v = self.rxacc << (8 - self.rxcnt) if self.c["msb_first"] else self.rxacc
            self.rx_push_byte(v)
            self.rxacc = 0
            self.rxcnt = 0

    def push_status(self):
        f = self.flags
        w = (
            (f["last"] & 1)
            | ((1 if self.crc_ok() else 0) << 1)
            | ((f["arblost"] & 1) << 2)
            | ((f["biterr"] & 1) << 3)
            | ((f["serr"] & 1) << 4)
            | ((f["timeout"] & 1) << 5)
            | ((f["underrun"] & 1) << 6)
            | STAT_MARKER
            | ((f["overrun"] & 1) << 8)
            | ((f["edgeto"] & 1) << 9)
            | ((f["routeerr"] & 1) << 10)
        )
        r = self.loom.rings[self.rx_ring_id()]
        rx_pos = (r.total_written + len(self.rx_stage)) & 0x3FF
        if len(self.stat_q) < 2:
            self.stat_q.append((w, rx_pos))
        else:
            self.flags["overrun"] = 1

    def pinmatch(self):
        c = self.c
        v = (
            self.inp(c["rx_pin"])
            | (self.inp(c["aux_pin"]) << 1)
            | (self.inp(c["clk_pin"]) << 2)
            | (self.inp(c["side_base"]) << 3)
        )
        return (v & c["pm_mask"]) == c["pm_val"]

    # ---------------- Fault vector ----------------
    def raise_flag(self, name, mask_bit):
        """Set a sticky flag; if enabled in fmask during an active field, abort and vector to fvec."""
        self.flags[name] = 1
        if self.field is not None and (self.c["fmask"] & mask_bit):
            self.field = None
            self.wait_start = False
            self.hunting = False
            self.dly = None
            self.waiting = None
            self.fault_release_pending = True  # driver released at next chip boundary
            self.branch_to(self.c["fvec"] & 0xFF)
            return True
        return False

    # ---------------- Frame plane & fixed-slot fetch ----------------
    def branch_to(self, target_pc):
        self.fetch_pc = target_pc & 0xFF
        self.pf.clear()
        self.ir = None
        self.ldr = None
        self.flushed_this_cycle = True

    def retire(self, next_pc, taken_branch=False):
        self.stats["instr"] += 1
        if self.field is not None:
            self.last_retire = self.loom.cycle
        self.field = None
        self.dly = None
        self.waiting = None
        self.hunting = False
        self.autobaud_wait = None
        self.autobaud_done = False
        self.autobaud_issued = False
        self.ldr = None
        if taken_branch:
            self.branch_to(next_pc)
        else:
            self.ir = None

    def is_issue_slot(self):
        return (self.loom.cycle & 3) == ((self.idx + 1) & 3)

    def _ldr_write(self, dst, xf, v):
        if xf == 1:
            v = min(v, 8)
        elif xf == 2:
            v = [0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64][v & 15]
        elif xf == 3:
            v = max(v - 1, 0)
        if dst == 0:
            self.X = v
        elif dst == 1:
            self.Y = v
        else:
            self.T = v
            self.T64 = (dst == 3)
            self.t64cnt = 0

    def _ldr_step(self):
        """One cycle of a serial LDR pull from TX staging."""
        q = self.ldr
        if self.tx_staged_bits() == 0:
            return
        b = self.tx_pop_bit()
        if self.c["msb_first"]:
            q["acc"] = ((q["acc"] << 1) | b) & 0xFFFF
        else:
            q["acc"] |= b << q["idx"]
        q["idx"] += 1
        q["rem"] -= 1
        if q["rem"] == 0:
            self.ldr = None
            self._ldr_write(q["dst"], q["xf"], q["acc"])
            self.retire((self.ir_pc + 1) & 0xFF)

    def execute(self):
        """Frame-plane step (called once per 60 MHz cycle)."""
        if not self.running:
            return

        # Ongoing multi-cycle operations progress every cycle
        if self.field is not None:
            if self.field.state == "avail":
                self.try_arm_field()
            return
        if self.waiting is not None:
            self.eval_wait()
            return
        if self.dly is not None:
            return
        if self.ldr is not None:
            self._ldr_step()
            return
        if self.autobaud_wait is not None:
            if self.autobaud_done:
                self.retire((self.ir_pc + 1) & 0xFF)
            elif not self.autobaud_issued and not self.loom.listener.div_busy:
                # Issue once, like the RTL's ab_wait_issued; then wait for this lane's write-back
                ch, prof, mode, m_val = self.autobaud_wait
                self.autobaud_issued = self.loom.listener.start_autobaud(self.idx, ch, prof, mode, m_val)
            return

        # Need a new instruction (or stalled on LDR waiting for TX data)
        if self.ir is None:
            # Straight-line code in the 2-entry prefetch buffer starts at once;
            # steady-state rate is bounded to 1 op / 4 cycles by the fixed-slot SRAM fetch (cycle % 4 == i).
            if not self.pf:
                self.stats["fetch_stall"] += 1
                return
            self.ir, self.ir_pc = self.pf.popleft()

        d = decode(self.ir)
        op = d["op"]
        nxt = (self.ir_pc + 1) & 0xFF
        c = self.c

        if op == 0 or op == 2:                      # TX / TXI
            if op == 0:
                f = Field(
                    kind="TX", n=d["n"], src=d["sel"], C=d["C"], S=d["S"], R=d["f2"], A=d["f1"], L=d["L"],
                    D=0, W=0, mode=0, imm=None,
                )
            else:
                f = Field(
                    kind="TX", n=d["n"], src=4, C=0, S=d["S"], R=0, A=0, L=0, D=0, W=0, mode=0, imm=d["imm"],
                )
            f.has_tx = True
            f.has_rx = bool(f.R or f.A)
            self.start_field(f)
        elif op == 1:                               # RX / RXU
            if d["sel"] == 1:
                raise RuntimeError(f"lane {self.idx}: RXU MATCH (mode 1) removed in LOOM v2")
            f = Field(
                kind="RX", n=d["n"], src=None, C=d["C"], S=d["S"], R=0, A=0, L=d["L"], W=d["f2"], D=d["f1"],
                mode=d["sel"], imm=None,
            )
            f.has_tx = False
            f.has_rx = True
            self.start_field(f)
        elif op == 3:                               # WAIT
            self.waiting = dict(cond=d["cond"], arg=d["arg"], has_to=self.T > 0)
            self.flags["timeout"] = 0
            if d["cond"] == 4:                      # MATCH: start hunting
                if d["arg"] & 1:
                    self.H = (~c["mpat"]) & 0xFFFF
                self.hunting = True
            self.eval_wait()
        elif op == 4:                               # SET
            if d["mode"] == 3:                      # BND: apply on next chip boundary
                self.dly = 1
                self.bnd_set = d
            else:
                self.do_set(d)
                self.retire(nxt)
        elif op == 5:                               # JMP (8-bit target)
            if self.jmp_cond(d["cond"]):
                self.retire(d["addr"] & 0xFF, taken_branch=True)
            else:
                self.retire(nxt)
        elif op == 6:                               # LD
            if d["dst"] == 0:
                self.X = d["imm"]
            elif d["dst"] == 1:
                self.Y = d["imm"]
            else:
                self.T = d["imm"]
                self.T64 = (d["dst"] == 3)
                self.t64cnt = 0
            self.retire(nxt)
        elif op == 7:                               # DLY
            self.dly = d["n"]
        elif op == 8:                               # CTL
            self.do_ctl(d)
        elif op == 9:                               # LDR
            if d["src"] in (1, 2):
                # LDR from the TX FIFO pulls one bit per cycle from TX staging, starting the cycle
                # after issue and pausing while staging is empty (matches lane_seq.v; decided
                # 22 Dec 2026: the model follows the RTL here). Finishes in _ldr_step().
                self.ldr = dict(rem=8 if d["src"] == 1 else 16, acc=0, idx=0, dst=d["dst"], xf=d["xf"])
                return
            self._ldr_write(d["dst"], d["xf"], self.rxhist & ((1 << d["k"]) - 1))
            self.retire(nxt)
        elif op == 10:                              # JRX (page-local 64-word page)
            nib = (self.lastbyte >> 4) & 15 if d["hi"] else self.lastbyte & 15
            hit = (nib == d["imm"]) ^ bool(d["ne"])
            target = (self.ir_pc & 0xC0) | (d["addr"] & 0x3F)
            if hit:
                self.retire(target, taken_branch=True)
            else:
                self.retire(nxt)
        elif op == 11:                              # ROUTE role, src (applies at next chip boundary)
            self.dly = 1
            self.bnd_route = (d["role"], d["src"])
        else:
            raise RuntimeError(f"lane {self.idx}: bad opcode {op:x} at {self.ir_pc}")

    def apply_route(self, role, src):
        """Apply a runtime ROUTE instruction at a chip boundary with pin-owner enforcement."""
        val = _src_to_cfg(src)
        role_map = {0: "tx_pin", 1: "aux_pin", 2: "clk_pin", 3: "rx_pin", 4: "side_base"}
        if role not in role_map:
            return
        # Check pin ownership for output roles (TX=0, AUX=1, CLK=2, SIDE=4)
        if role in (0, 1, 2, 4) and val is not None and val < NPINS:
            if self.loom.pin_owner[val] != self.idx or PIN_CAP[val] == "i":
                # Drop drive (set role to None) and set sticky ROUTEERR
                self.c[role_map[role]] = None
                self.raise_flag("routeerr", FMASK_ROUTEERR)
                return
        self.c[role_map[role]] = val

    def do_ctl(self, d):
        sub = CTL.get(d["sub"], "NOP")
        nxt = (self.ir_pc + 1) & 0xFF
        arg = d["arg"]
        if sub in ("CRCA", "CRCB"):
            self.crcbank = 0 if sub == "CRCA" else 1
            self.crcreg = self.crc()["init"]
            for k in ("arblost", "biterr", "serr", "timeout", "underrun", "edgeto"):
                self.flags[k] = 0
        elif sub == "FLUSH":
            self.rx_flush()
        elif sub == "STAT":
            self.push_status()
        elif sub == "PROFA":
            self.prof = 0
        elif sub == "PROFB":
            self.prof = 1
        elif sub == "CLKON":
            self.clk_free = True
        elif sub == "CLKOFF":
            self.clk_free = False
        elif sub == "INCX":
            self.X = (self.X + 1) & 0xFFFF
        elif sub == "DECX":
            self.X = (self.X - 1) & 0xFFFF
        elif sub == "PUSHX":
            self.rx_push_byte(self.X & 0xFF)
        elif sub == "CLRF":
            for k in self.flags:
                self.flags[k] = 0
        elif sub == "NRST":
            self.tx_level = self.c["idle"]
        elif sub == "HALT":
            self.running = False
            self.ir = None
            self.pf.clear()
            self.stats["instr"] += 1
            return
        elif sub == "TXMARK":
            r = self.loom.rings[self.tx_ring_id()]
            if r.size > 0:
                r.mark_ptr = (r.rd_ptr - r.stage_held) % r.size
            else:
                r.mark_ptr = 0
            r.mark_held = r.stage_held
            r.marked = True
            self.txbits.clear()
        elif sub == "TXREWIND":
            r = self.loom.rings[self.tx_ring_id()]
            if r.marked:
                r.rd_ptr = r.mark_ptr
                r.sram_level += r.mark_held
                r.mark_held = 0
                r.stage_held = 0
                self.tx_stage.clear()
            self.txbits.clear()
        elif sub == "TXCOMMIT":
            r = self.loom.rings[self.tx_ring_id()]
            r.marked = False
            r.mark_held = 0
        elif sub == "TXALIGN":
            self.txbits.clear()
        elif sub == "RXDROP":
            self.rxacc = 0
            self.rxcnt = 0
        elif sub == "MOVXY":
            self.X = self.Y
        elif sub == "AUTOBAUD":
            ch = arg & 1
            prof = (arg >> 1) & 1
            mode = (arg >> 2) & 1
            m_val = (arg >> 3) & 0xF
            self.autobaud_wait = (ch, prof, mode, m_val)
            self.autobaud_done = False
            self.autobaud_issued = False
            if not self.loom.listener.div_busy:
                self.autobaud_issued = self.loom.listener.start_autobaud(self.idx, ch, prof, mode, m_val)
            return
        elif sub == "LISTEN":
            ch = arg & 1
            en = (arg >> 1) & 1
            clr = (arg >> 2) & 1
            self.loom.listener.ch[ch].configure(en=bool(en), clear=bool(clr))
        self.retire(nxt)

    def do_set(self, d):
        mask, val, mode, grp = d["mask"], d["val"], d["mode"], d["group"]
        if grp == 2:
            for b in range(4):
                if (mask >> b) & 1:
                    if mode == 0:
                        self.loom.irq[b] = (val >> b) & 1
            return
        if mode == 2:
            self.staged = (grp, mask, val)
            return
        self.apply_set(grp, mask, val, mode)

    def apply_set(self, grp, mask, val, mode):
        names = ["TX", "CLK", "AUX", None]
        for b in range(4):
            if not ((mask >> b) & 1):
                continue
            v = (val >> b) & 1
            if grp == 0:
                self.side[b] = None if mode == 1 else v
            elif grp == 1 and names[b]:
                if mode == 1:
                    self.ovr.pop(names[b], None)
                else:
                    self.ovr[names[b]] = v

    def jmp_cond(self, c):
        f = self.flags
        if c == 0: return True
        if c == 1: return self.X == 0
        if c == 2:
            self.X = (self.X - 1) & 0xFFFF; return self.X != 0
        if c == 3:
            self.Y = (self.Y - 1) & 0xFFFF; return self.Y != 0
        if c == 4: return f["last"] == 0
        if c == 5: return f["last"] == 1
        if c == 6: return self.crc_ok()
        if c == 7: return not self.crc_ok()
        if c == 8: return f["arblost"] == 1
        if c == 9: return f["timeout"] == 1
        if c == 10: return f["biterr"] == 1
        if c == 11: return f["serr"] == 1
        if c == 12: return self.tx_avail_bits() == 0
        if c == 13: return self.tx_avail_bits() > 0
        if c == 14: return self.loom.irq[0] == 1
        if c == 15: return self.X != 0
        return False

    def eval_wait(self):
        w = self.waiting
        cond, arg = w["cond"], w["arg"]
        s2, s1 = self.loom.src_now, self.loom.src_prev
        ok = False
        if cond == 0: ok = (arg < NSRCS and s2[arg] == 1)
        elif cond == 1: ok = (arg < NSRCS and s2[arg] == 0)
        elif cond == 2: ok = (arg < NSRCS and s2[arg] == 1 and s1[arg] == 0)
        elif cond == 3: ok = (arg < NSRCS and s2[arg] == 0 and s1[arg] == 1)
        elif cond == 4: ok = w.get("matched", False)
        elif cond == 5: ok = self.T == 0
        elif cond == 6: ok = self.tx_avail_bits() >= 8 * max(arg, 1)
        elif cond == 7: ok = self.loom.irq[arg & 3] == 1
        elif cond == 8: ok = self.pinmatch()
        elif cond == 9: ok = self.loom.irq[arg & 3] == 0
        if ok:
            self.retire((self.ir_pc + 1) & 0xFF)
        elif w["has_to"] and self.T == 0 and cond != 5:
            self.flags["timeout"] = 1
            self.retire((self.ir_pc + 1) & 0xFF)

    # ---------------- fields ----------------
    def start_field(self, f):
        f.state = "avail"
        f.tx_rem = f.n if f.has_tx else 0
        f.rx_rem = f.n if f.has_rx else 0
        f.lost = False
        f.tx_done = not f.has_tx
        f.rx_done = not f.has_rx
        f.imm_i = 0
        f.first = True
        f.sym_done = True
        if not f.S:
            self.stuff.reset()
        self.field = f
        self.try_arm_field()

    def try_arm_field(self):
        f = self.field
        if f.has_tx and f.src == 0:
            if self.tx_avail_bits() < f.n:
                return
            # Ensure at least the first byte is staged in flops before arming
            if self.tx_staged_bits() < min(f.n, 8):
                return
        f.state = "armed"
        self.stats["fields"] += 1
        if f.W:
            age = self.loom.cycle - self.last_edge
            if self.last_edge > self.last_retire and age <= self.c["edge_latch"]:
                div, inc, _ = self.profile()
                self.phi = ((self.c["sph"] << 12) + (age // (div + 1)) * (inc or 65536)) & 0xFFFF
                self.stuff.reset()
                f.state = "run"
                self.slot_active = True
                self.slot_tx = False
                self.slot_rx = True
                self.hold_active = self.c["hold"] > 0
                return
            self.wait_start = True
            f.tmo = self.T > 0
        elif f.kind == "RX" and (self.c["run"] == "EDGE" or self.c["clksrc"] == "EXT"):
            f.state = "run"
        elif (
            f.kind == "RX"
            and not f.W
            and not self.c["clkout"]
            and self.rx_bnd_seen
            and not self.slot_tx
            and self.phi < (self.c["ps"] << 12)
        ):
            # Previous RX retired at ps; boundary W of the next bit already passed and ps is ahead
            f.state = "run"
            self.slot_rx = True
            self.slot_active = True
            self.rx_bnd_seen = False

    def field_finish_check(self):
        f = self.field
        if f is None or not (f.tx_done and f.rx_done):
            return
        if f.L and self.X != 0:
            self.X -= 1
            f.tx_rem = f.n if f.has_tx else 0
            f.rx_rem = f.n if f.has_rx else 0
            f.tx_done = not f.has_tx
            f.rx_done = not f.has_rx
            f.imm_i = 0
            if f.has_tx and f.src == 0 and (self.tx_avail_bits() < f.n or self.tx_staged_bits() < min(f.n, 8)):
                f.state = "avail"
            else:
                f.state = "run"
            return
        self.retire((self.ir_pc + 1) & 0xFF)

    def next_tx_bit(self, f):
        if f.src == 0: return self.tx_pop_bit()
        if f.src == 1: return self.crc_out()
        if f.src == 2: return 0
        if f.src == 3: return 1
        b = (f.imm >> f.imm_i) & 1
        f.imm_i += 1
        return b

    def emit_chip(self, chip):
        c = self.c
        if c["nrzi"]:
            if chip == c["nrzi_toggle"]:
                self.tx_level ^= 1
        else:
            self.tx_level = chip

    def on_boundary(self):
        c = self.c
        f = self.field
        was_tx = self.slot_tx
        self.slot_active = False
        self.slot_rx = False
        if self.fault_release_pending:
            self.slot_tx = False
            self.fault_release_pending = False
            was_tx = False

        # Timers
        if self.T > 0:
            if self.T64:
                self.t64cnt += 1
                if self.t64cnt == 64:
                    self.t64cnt = 0
                    self.T -= 1
            else:
                self.T -= 1

        if self.dly is not None:
            self.dly -= 1
            if self.dly <= 0:
                if self.bnd_set is not None:
                    bs = self.bnd_set
                    self.apply_set(bs["group"], bs["mask"], bs["val"], 0)
                    self.bnd_set = None
                if self.bnd_route is not None:
                    role, src = self.bnd_route
                    self.bnd_route = None
                    self.apply_route(role, src)
                self.retire((self.ir_pc + 1) & 0xFF)
                return

        if f is None or f.state not in ("armed", "run"):
            self.slot_tx = False
            if not was_tx and not c["clkout"]:
                self.rx_bnd_seen = True
            else:
                self.rx_bnd_seen = False
            return
        self.rx_bnd_seen = False
        if f.state == "armed" and f.W and self.wait_start and getattr(f, "tmo", False) and self.T == 0:
            self.wait_start = False
            if self.raise_flag("timeout", FMASK_TIMEOUT):
                return
            self.retire((self.ir_pc + 1) & 0xFF)
            return
        if f.state == "armed":
            if f.W and self.wait_start:
                self.slot_tx = False
                return
            f.state = "run"

        _, _, xen = self.profile()
        # ---- TX side ----
        launched = False
        if f.has_tx:
            if xen and not f.sym_done:
                self.chip_idx += 1
                chip = (self.sym_pat >> self.chip_idx) & 1
                self.emit_chip(chip)
                launched = True
                if self.chip_idx >= self.sym_len - 1:
                    f.sym_done = True
            else:
                stuff_due = f.S and self.stuff.due(c["smode"], c["slen"])
                if stuff_due or f.tx_rem > 0:
                    if c["nrzi"] and not was_tx:
                        self.tx_level = c["idle"]
                    if f.first and self.staged:
                        g, m, v = self.staged
                        self.apply_set(g, m, v, 0)
                        self.staged = None
                    f.first = False
                    if stuff_due:
                        b = Stuff.value(c["smode"], self.stuff.val)
                        self.slot_stuff = True
                        if not f.A:
                            self.stuff.stuffed(c["smode"], b)
                    elif self.width() > 1:
                        wdt = self.width()
                        grp = [self.next_tx_bit(f) for _ in range(wdt)]
                        self.par = grp
                        b = grp[-1]
                        self.slot_stuff = False
                        f.tx_rem -= wdt
                    else:
                        b = 1 if f.lost else self.next_tx_bit(f)
                        self.slot_stuff = False
                        f.tx_rem -= 1
                        if not f.A:
                            if f.C and f.src != 1:
                                self.crc_feed(b)
                            if f.S:
                                self.stuff.data(c["smode"], b)
                    self.slot_bit = b
                    if self.width() == 1:
                        self.par = None
                    if xen:
                        idx = b ^ (self.tx_level if c["xorlev"] else 0)
                        self.sym_len = c["xlen1"] if idx else c["xlen0"]
                        self.sym_pat = c["xpat1"] if idx else c["xpat0"]
                        self.chip_idx = 0
                        f.sym_done = (self.sym_len <= 1)
                        self.emit_chip(self.sym_pat & 1)
                    else:
                        self.emit_chip(b)
                    launched = True
            if launched:
                self.slot_tx = not f.lost
                self.slot_active = True
            else:
                self.slot_tx = False
            if not f.has_rx:
                more_stuff = f.S and self.stuff.due(c["smode"], c["slen"])
                if f.tx_rem == 0 and f.sym_done and not more_stuff:
                    f.tx_done = True
            elif f.rx_done and f.tx_rem == 0 and f.sym_done:
                f.tx_done = True
        else:
            self.slot_tx = False
        self.prev_slot_tx = was_tx

        # ---- RX side ----
        if f.has_rx and not f.rx_done:
            if f.has_tx:
                self.slot_rx = launched
            else:
                outstanding = f.rx_rem - len(self.pend)
                self.slot_rx = (
                    f.mode != 0
                    or outstanding > 0
                    or (f.rx_rem == 0 and not self.pend and f.S and self.stuff.due(c["smode"], c["slen"]))
                )
                self.slot_stuff = False
            self.slot_active = self.slot_active or self.slot_rx
        if f.has_tx:
            self.field_finish_check()

    def sample_event(self):
        c = self.c
        if not (self.hunting or self.slot_rx or c["run"] == "EDGE" or c["clksrc"] == "EXT"):
            return
        if self.c["sdelay"] == 0:
            self.on_sample()
            return
        self.pend.append((self.loom.cycle + self.c["sdelay"], self.slot_bit, self.slot_stuff, self.chip_idx))

    def run_pending(self):
        while self.pend and self.pend[0][0] <= self.loom.cycle:
            _, sb, ss, ci = self.pend.popleft()
            keep = (self.slot_bit, self.slot_stuff, self.chip_idx)
            self.slot_bit, self.slot_stuff, self.chip_idx = sb, ss, ci
            self.on_sample()
            self.slot_bit, self.slot_stuff, self.chip_idx = keep

    def on_sample(self, decided=None):
        self.rx_bnd_seen = False
        c = self.c
        f = self.field
        rx_active = f is not None and f.state == "run" and f.has_rx and not f.rx_done
        if not (rx_active or self.hunting):
            return
        _, _, xen = self.profile()
        if rx_active and f.has_tx and xen and self.chip_idx != c["xsamp"]:
            return
        if rx_active and f.mode == 2 and self.pinmatch():
            f.rx_done = True
            f.tx_done = True
            self.field_finish_check()
            return
        if decided is None and self.width() > 1 and rx_active:
            wdt = self.width()
            for i in reversed(range(wdt)):
                bb = self.inp(c["rx_pin"] + i)
                self.rxhist = ((self.rxhist << 1) | bb) & 0xFFFF
                self.flags["last"] = bb
                if not f.D and (f.kind == "RX" or f.R):
                    self.rx_push_bit(bb)
            if f.mode == 0:
                f.rx_rem -= wdt
            self.after_rx_bit(f, stuffed=False)
            return
        if decided is None:
            s = self.inp(c["rx_pin"]) ^ c["rx_inv"]
            if c["nrzi"]:
                d = (1 - c["nrzi_toggle"]) if s == self.nrzi_rx_prev else c["nrzi_toggle"]
                self.nrzi_rx_prev = s
            else:
                d = s
        else:
            d = decided
        self.H = ((self.H << 1) | d) & 0xFFFF
        if self.hunting and self.waiting is not None:
            if (self.H & c["mmask"]) == (c["mpat"] & c["mmask"]):
                self.waiting["matched"] = True
            return

        # Echo compare (fields that transmit and capture/arbitrate)
        if f.has_tx:
            if self.slot_bit == 1 and d == 0:
                if f.A and not f.lost:
                    f.lost = True
                    self.slot_tx = False
                    if self.raise_flag("arblost", FMASK_ARBLOST):
                        return
                elif not f.lost:
                    if self.raise_flag("biterr", FMASK_BITERR):
                        return
            elif self.slot_bit == 0 and d == 1 and not f.lost:
                if self.raise_flag("biterr", FMASK_BITERR):
                    return

        # Stuff handling
        bus_view = (not f.has_tx) or f.A or f.lost
        if f.S and c["smode"] != "OFF":
            if f.has_tx and not bus_view:
                is_stuff = self.slot_stuff
            else:
                is_stuff = self.stuff.due(c["smode"], c["slen"])
            if is_stuff:
                exp = Stuff.value(c["smode"], self.stuff.val)
                if bus_view:
                    if d != exp:
                        if self.raise_flag("serr", FMASK_SERR):
                            return
                    self.stuff.stuffed(c["smode"], d)
                self.after_rx_bit(f, stuffed=True)
                return
            if bus_view:
                self.stuff.data(c["smode"], d)

        # Data bit
        if f.C and bus_view and not (f.has_tx and f.src == 1 and not f.lost):
            self.crc_feed(d)
        self.rxhist = ((self.rxhist << 1) | d) & 0xFFFF
        self.flags["last"] = d
        if not f.D and (f.kind == "RX" or f.R):
            self.rx_push_bit(d)
        if f.mode == 0:
            f.rx_rem -= 1
        self.after_rx_bit(f, stuffed=False)

    def after_rx_bit(self, f, stuffed):
        c = self.c
        if f.mode != 0:
            return
        if f.rx_rem <= 0:
            if f.S and self.stuff.due(c["smode"], c["slen"]):
                return
            f.rx_done = True
            if f.has_tx:
                f.tx_done = (f.tx_rem == 0 and f.sym_done)
            self.field_finish_check()

    # ---------------- per-cycle ----------------
    def step(self):
        c = self.c
        L = self.loom
        self.flushed_this_cycle = False
        self.execute()
        if self.pend:
            self.run_pending()
        div, inc, _ = self.profile()
        inc = inc or 65536

        # ---- sync edge detection ----
        sv, sp = self.sync_src_val(L.src_now), self.sync_src_val(L.src_prev)
        rise, fall = sv and not sp, (not sv) and sp
        q = (rise and c["sync_edge"] in ("rise", "both")) or (fall and c["sync_edge"] in ("fall", "both"))
        f = self.field
        if q and f is not None and f.has_tx and not f.lost and f.state == "run" and self.slot_tx:
            if not f.has_rx or self.tx_level == 0:
                q = False
        synced = False
        events = []
        if q:
            self.last_edge = L.cycle
        if q and self.wait_start:
            self.phi = c["sph"] << 12
            self.wait_start = False
            synced = True
            self.stuff.reset()
            self.hold_active = c["hold"] > 0
            if f is not None and f.state == "armed":
                f.state = "run"
                self.slot_active = True
                self.slot_tx = False
                self.slot_rx = True
        elif q and not (self.hold_active and self.phi < (c["hold"] << 12)):
            run = c["run"]
            if run == "HARD":
                e = self.phi
                tgt = c["sph"] << 12
                if e >= 32768:
                    events = self.crossings(e, 65536 + tgt)
                self.phi = tgt
                synced = True
            elif run == "SOFT":
                e = self.phi
                sjw = c["sjw"] << 12
                if e < 32768:
                    self.phi = e - min(e, sjw)
                else:
                    adv = min(65536 - e, sjw)
                    events = self.crossings(e, e + adv)
                    self.phi = (e + adv) & 0xFFFF
                synced = True
            elif run == "EDGE":
                if c["emode"] == "CAPTURE":
                    fl = self.field
                    if fl is not None and fl.state == "run" and fl.has_rx and not fl.rx_done:
                        v = min(self.cap, 0xFFFF)
                        self.rx_push_byte(v & 0xFF)
                        self.rx_push_byte((v >> 8) & 0xFF)
                        fl.rx_rem -= 1
                        if fl.rx_rem <= 0:
                            fl.rx_done = True
                            self.field_finish_check()
                    self.cap = 0
                    self.phi = 0
                    synced = True
                elif c["emode"] == "INTERVAL":
                    bit = 1 if self.phi >= (c["thr"] << 12) else 0
                    if c["xorlev"]:
                        bit ^= (1 - sv)
                    self.phi = 0
                    synced = True
                    self.hold_active = c["hold"] > 0
                    self.on_sample(decided=bit)
                else:
                    self.phi = 0
                    synced = True
                    self.edge_armed = True
                    if c["ps"] == 0:
                        self.edge_armed = False
                        self.on_sample()
            if synced:
                self.hold_active = c["hold"] > 0

        # ---- clock stretch ----
        stall = False
        if c["stretch"] and self.clk_level == 1 and c["clk_pin"] is not None and self.inp(c["clk_pin"]) == 0:
            stall = True

        # ---- NCO advance ----
        if self.presc == 0:
            self.cap += 1
            self.presc = div
            if not synced and not stall:
                old = self.phi
                new = old + inc
                events += self.crossings(old, new)
                self.phi = new & 0xFFFF
        else:
            self.presc -= 1
        if self.hold_active and (self.phi >= (c["hold"] << 12) or "W" in events):
            self.hold_active = False

        for ev in events:
            if ev == "W":
                if c["run"] == "EDGE":
                    self.edge_armed = False
                    if self.raise_flag("edgeto", FMASK_EDGETO):
                        continue
                    fl = self.field
                    if fl is not None and fl.state == "run" and fl.has_rx and fl.mode == 3:
                        fl.rx_done = True
                        fl.tx_done = True
                        self.field_finish_check()
                if c["clksrc"] == "INT":
                    self.on_boundary()
            elif ev == "S":
                if c["clksrc"] == "INT":
                    if c["run"] == "EDGE" and c["emode"] == "SAMPLE":
                        if self.edge_armed:
                            self.edge_armed = False
                            self.sample_event()
                    elif c["run"] != "EDGE" or self.hunting:
                        self.sample_event()
            elif ev == "R":
                if self.slot_active or self.clk_free:
                    self.clk_level = 1
            elif ev == "F":
                self.clk_level = 0

        # ---- EXT clock mode ----
        if c["clksrc"] == "EXT":
            cv, cp = self.inp(c["clk_pin"]), self.inp(c["clk_pin"], L.src_prev)
            er, ef = cv and not cp, (not cv) and cp
            def hit(which):
                return (er and c[which] == "rise") or (ef and c[which] == "fall")
            fl = self.field
            if fl is not None and fl.state == "armed" and fl.has_tx and c["ext_pre"]:
                self.on_boundary()
            if hit("ext_sample"):
                self.sample_event()
            if hit("ext_launch"):
                fl = self.field
                if fl is not None and fl.state == "run":
                    self.on_boundary()

        if c["clksrc"] == "EXT" and "W" in events and self.dly is not None:
            self.dly -= 1
            if self.dly <= 0:
                if self.bnd_set is not None:
                    bs = self.bnd_set
                    self.apply_set(bs["group"], bs["mask"], bs["val"], 0)
                    self.bnd_set = None
                if self.bnd_route is not None:
                    role, src = self.bnd_route
                    self.bnd_route = None
                    self.apply_route(role, src)
                self.retire((self.ir_pc + 1) & 0xFF)

    def crossings(self, old, new):
        c = self.c
        pts = [("S", c["ps"]), ("R", c["pr"]), ("F", c["pf"])]
        pts = [(n, p << 12) for n, p in pts if p is not None]
        ev = []
        if new < 65536:
            for n, p in sorted(pts, key=lambda x: x[1]):
                if old < p <= new:
                    ev.append(n)
        else:
            new -= 65536
            for n, p in sorted(pts, key=lambda x: x[1]):
                if p > old:
                    ev.append(n)
            ev.append("W")
            for n, p in sorted(pts, key=lambda x: x[1]):
                if p <= new:
                    ev.append(n)
        return ev

    # ---------------- outputs & internal link Vi ----------------
    def virt_tx_level(self):
        """Internal link Vi: lane's TX line after coding, before the pad."""
        c = self.c
        if "TX" in self.ovr:
            return self.ovr["TX"]
        if self.slot_tx:
            return self.tx_level ^ (0 if c["nrzi"] else c["tx_inv"])
        return c["idle"]

    def drives(self):
        """Return {pin: (oe, val)} strictly filtered by route table pin_owner."""
        c = self.c
        out = {}
        owners = self.loom.pin_owner

        def put(pin, mode, level, driving):
            if pin is None or pin < 0 or pin >= NPINS:
                return
            # Single-owner check: a lane drives pin p ONLY when it owns p and p is not input-only
            if owners[pin] != self.idx or PIN_CAP[pin] == "i":
                return
            if mode == "PP":
                out[pin] = (1, level if driving else c["idle"])
            elif mode == "OD":
                out[pin] = (1, 0) if (driving and level == 0) else (0, 1)
            else:
                out[pin] = (1, level) if driving else (0, 1)

        # TX
        if "TX" in self.ovr:
            lvl, drv = self.ovr["TX"], True
        else:
            lvl, drv = self.tx_level ^ (0 if c["nrzi"] else c["tx_inv"]), self.slot_tx
        if self.par is not None and "TX" not in self.ovr:
            if c["tx_pin"] is not None:
                for i, bb in enumerate(reversed(self.par)):
                    put(c["tx_pin"] + i, c["tx_mode"], bb, drv)
        else:
            put(c["tx_pin"], c["tx_mode"], lvl, drv)

        # AUX
        if c["aux_pin"] is not None and (c["diff"] or "AUX" in self.ovr):
            if "AUX" in self.ovr:
                put(c["aux_pin"], c["tx_mode"], self.ovr["AUX"], True)
            elif c["diff"]:
                put(c["aux_pin"], c["tx_mode"], 1 - lvl, drv)

        # CLK
        if c["clk_pin"] is not None and (c["clkout"] or "CLK" in self.ovr):
            if "CLK" in self.ovr:
                lvl2 = self.ovr["CLK"]
            else:
                lvl2 = self.clk_level ^ c["cpol"]
            if 0 <= c["clk_pin"] < NPINS and owners[c["clk_pin"]] == self.idx and PIN_CAP[c["clk_pin"]] != "i":
                if c["clk_mode"] == "OD":
                    out[c["clk_pin"]] = (1, 0) if lvl2 == 0 else (0, 1)
                else:
                    out[c["clk_pin"]] = (1, lvl2)

        # SIDE pins
        if c["side_base"] is not None:
            for i, v in enumerate(self.side):
                if v is None:
                    continue
                p = c["side_base"] + i
                if 0 <= p < NPINS and owners[p] == self.idx and PIN_CAP[p] != "i":
                    if c["side_mode"] == "OD":
                        out[p] = (1, 0) if v == 0 else (0, 1)
                    else:
                        out[p] = (1, v)
        return out


class Loom:
    """Top-level LOOM v2 chip model (matches tt_um_pratyush_n_loom)."""
    def __init__(self, nlanes=3, pool=RING_POOL_SIZE):
        assert nlanes in (2, 3, 4), "NLANES must be 2, 3 or 4"
        self.nlanes = nlanes
        self.pool = pool
        # SRAM macros (not cleared on reset, per v2 spec)
        self.imem = [CTL_NOP_WORD] * IMEM_SIZE
        self.ring_mem = bytearray(pool)
        self.lanes = [Lane(self, i) for i in range(nlanes)]
        self.listener = Listener(self)
        self.reset()

    def reset(self):
        """Synchronised reset: every flop reset, lanes halted, uio_oe=0, route table & rings empty."""
        self.pin_owner = [OWNER_NONE] * NPINS
        self.hirq_en = False
        self.selrx = 0
        self.rings = [RingDesc(0, 0) for _ in range(NRINGS)]
        # Default equal partition: 8 lane rings x (pool / 8) B, capture and spare rings empty
        per = self.pool // 8
        self._apply_ring_sizes([per] * 8 + [0, 0])
        for l in self.lanes:
            l.reset_state()
        self.listener.reset()
        self.s1 = [1] * NPINS
        self.s2 = [1] * NPINS
        self.s_prev = [1] * NPINS
        self.virt_now = [1] * NVIRTS
        self.virt_prev = [1] * NVIRTS
        self.src_now = self.s2 + self.virt_now
        self.src_prev = self.s_prev + self.virt_prev
        self.out_reg = {p: (0, 1) for p in range(NPINS)}
        self.irq = [0] * 4
        self.cycle = 0
        self.imem_pend = None          # (lane_idx, pc, word) registered SRAM read
        self.ring_rr = 0               # 10-requester bounded round-robin arbiter
        self.host_tx = {i: deque() for i in range(self.nlanes)}
        self.host_rx = {i: [] for i in range(self.nlanes)}
        self.host_stat = {i: [] for i in range(self.nlanes)}
        self.host_capture = []
        self.host_period = 32
        self.host_phase = 0
        self.host_rr_tx = 0
        self.host_rr_rx = 0
        self.host_sram_queue = deque() # pending host ring accesses served by arbiter slot 9
        self.fetches = 0
        self.ring_accesses = 0

    def any_running(self):
        return any(l.running for l in self.lanes)

    # ---------------- Host port commands (0x1L..0xB0) ----------------
    def load(self, words, base=0):
        """0x20 IMEM: write instruction words (only while all lanes halted)."""
        if self.any_running():
            raise RuntimeError("IMEM writes allowed only while all lanes are halted")
        if base < 0 or base + len(words) > IMEM_SIZE:
            raise ValueError(f"IMEM write [{base}..{base + len(words)}) exceeds {IMEM_SIZE}")
        for i, w in enumerate(words):
            self.imem[base + i] = w & 0xFFFF

    def peek_imem(self, addr):
        """0xB0 PEEK (IMEM)."""
        return self.imem[addr & 0xFF]

    def peek_ring(self, addr):
        """0xB0 PEEK (ring SRAM byte)."""
        return self.ring_mem[addr % self.pool]

    def _apply_ring_sizes(self, sizes10):
        assert len(sizes10) == NRINGS
        tot = sum(sizes10)
        assert tot <= self.pool, f"ring sizes {tot} exceed pool {self.pool}"
        base = 0
        for i, sz in enumerate(sizes10):
            self.rings[i] = RingDesc(base, sz)
            base += sz

    def set_rings(self, sizes):
        """
        0x30 RING: partition the ring pool (RING_POOL_SIZE bytes).
        Accepts either a 10-element list/tuple or a dict keyed by (lane, 'tx'|'rx') / 'capture' / 'spare' / 0..9.
        """
        if isinstance(sizes, (list, tuple)):
            arr = list(sizes) + [0] * (NRINGS - len(sizes))
        else:
            arr = [r.size for r in self.rings]
            # Start fresh from 0 for unspecified keys if dict doesn't cover everything
            arr = [0] * NRINGS
            for k, v in sizes.items():
                if isinstance(k, tuple):
                    lane, d = k
                    idx = lane if d == "tx" else (4 + lane)
                elif k == "capture":
                    idx = CAPTURE_RING
                elif k == "spare":
                    idx = SPARE_RING
                else:
                    idx = int(k)
                arr[idx] = v
            # Leave remaining pool for capture ring if not explicitly set and space remains
            if "capture" not in sizes and CAPTURE_RING not in sizes:
                rem = self.pool - sum(arr)
                if rem > 0:
                    arr[CAPTURE_RING] = min(rem, 256)
        self._apply_ring_sizes(arr)
        for l in self.lanes:
            l.tx_stage.clear()
            l.rx_stage.clear()
            l.txbits.clear()

    def set_owner(self, pin, lane_idx):
        """0x80 ROUTE: set single pin owner (only while all lanes halted)."""
        if self.any_running():
            raise RuntimeError("pin_owner writable only while all lanes are halted")
        assert 0 <= pin < NPINS
        self.pin_owner[pin] = OWNER_NONE if lane_idx is None else (lane_idx & 7)

    def set_owners(self, mapping):
        for p, owner in mapping.items():
            self.set_owner(p, owner)

    def start(self, lane, pc):
        """0x4m RUN (single lane helper)."""
        l = self.lanes[lane]
        l.running = True
        l.fetch_pc = pc & 0xFF
        l.pf.clear()
        l.ir = None
        l.field = None
        l.dly = None
        l.waiting = None
        l.autobaud_wait = None
        l.ldr = None

    def run_mask(self, mask, pcs):
        """0x4m RUN: mask=0 stops all lanes; else starts each lane in mask with PC from pcs."""
        if mask == 0:
            for l in self.lanes:
                l.running = False
                l.ir = None
                l.pf.clear()
                l.field = None
            return
        it = iter(pcs)
        for i in range(self.nlanes):
            if (mask >> i) & 1:
                self.start(i, next(it))

    def ring(self, lane, d):
        return self.rings[lane if d == "tx" else (4 + lane)]

    def host_write(self, lane, data):
        self.host_tx[lane].extend(bytes(data))

    def host_read(self, lane):
        return bytes(self.host_rx[lane])

    def host_read_status(self, lane):
        """Return list of (status16, rx_pos) entries emitted by STAT on this lane."""
        return list(self.host_stat[lane])

    def host_read_capture(self):
        """Return raw bytes read from capture ring 8 (3 bytes per listener event)."""
        return bytes(self.host_capture)

    def host_decode_capture(self):
        """Decode raw capture ring bytes into list of dicts."""
        raw = self.host_capture
        out = []
        for i in range(0, len(raw) - 2, 3):
            b0, b1, b2 = raw[i], raw[i + 1], raw[i + 2]
            out.append(dict(
                interval=b0 | (b1 << 8),
                sat=(b2 >> 7) & 1,
                level=(b2 >> 6) & 1,
                ch=(b2 >> 5) & 1,
                glitch=(b2 >> 1) & 0xF,
                ovf=b2 & 1,
            ))
        return out

    def hirq(self):
        """Host interrupt line (optional on P8 when hirq_en=True)."""
        return 1 if (
            any(len(l.stat_q) > 0 for l in self.lanes)
            or self.rings[CAPTURE_RING].sram_level > 0
            or self.irq[0]
        ) else 0

    # ---------------- Ring SRAM bounded round-robin arbiter (10 requesters) ----------------
    def _ring_push_sram(self, ring_idx, byte_val):
        r = self.rings[ring_idx]
        if r.space() > 0:
            self.ring_mem[(r.base + r.wr_ptr) % self.pool] = byte_val & 0xFF
            r.wr_ptr = (r.wr_ptr + 1) % r.size
            r.sram_level += 1
            r.total_written = (r.total_written + 1) & 0x3FF
            return True
        return False

    def _ring_pop_sram(self, ring_idx, to_stage=False):
        r = self.rings[ring_idx]
        if r.sram_level <= 0 or r.size == 0:
            return None
        b = self.ring_mem[(r.base + r.rd_ptr) % self.pool]
        r.rd_ptr = (r.rd_ptr + 1) % r.size
        r.sram_level -= 1
        if to_stage:
            r.stage_held += 1
            if r.marked:
                r.mark_held += 1
        return b

    def _enqueue_host_sram(self):
        """Host port queues TX pushes, RX/capture pops, and drains status queues."""
        # Status queues live in flops (read via 0x7x STATUS without SRAM contention)
        for l in self.lanes:
            while l.stat_q:
                self.host_stat[l.idx].append(l.stat_q.popleft())

        self.host_phase += 1
        if self.host_phase < self.host_period:
            return
        self.host_phase = 0
        n = self.nlanes
        for k in range(n):
            i = (self.host_rr_tx + k) % n
            if self.host_tx[i] and self.rings[i].space() > 0:
                self.host_sram_queue.append(("tx", i, self.host_tx[i].popleft()))
                self.host_rr_tx = (i + 1) % n
                break
        # Drain RX rings (skip rings chained to another lane's TX!)
        chained_rx = {l.c["tx_ring_src"] for l in self.lanes if l.c["tx_ring_src"] is not None}
        for k in range(n):
            i = (self.host_rr_rx + k) % n
            ridx = 4 + i
            if ridx not in chained_rx and self.rings[ridx].sram_level > 0:
                self.host_sram_queue.append(("rx", i, 0))
                self.host_rr_rx = (i + 1) % n
                break
        if self.rings[CAPTURE_RING].sram_level > 0:
            self.host_sram_queue.append(("cap", CAPTURE_RING, 0))

    def _step_ring_arbiter(self):
        """
        10-requester bounded round-robin arbiter for the single-port ring memory:
          0..3: lane 0..3 TX staging buffer refill
          4..7: lane 0..3 RX staging buffer drain
          8:    listener capture queue drain
          9:    host port
        Worst-case wait = 10 cycles.
        """
        for k in range(10):
            req = (self.ring_rr + k) % 10
            if req < 4:
                if req < self.nlanes:
                    l = self.lanes[req]
                    src_r = self.rings[l.tx_ring_id()]
                    if len(l.tx_stage) < 2 and src_r.sram_level > 0:
                        b = self._ring_pop_sram(l.tx_ring_id(), to_stage=True)
                        l.tx_stage.append(b)
                        self.ring_rr = (req + 1) % 10
                        self.ring_accesses += 1
                        return
            elif req < 8:
                li = req - 4
                if li < self.nlanes:
                    l = self.lanes[li]
                    if l.rx_stage:
                        b = l.rx_stage.popleft()
                        if not self._ring_push_sram(l.rx_ring_id(), b):
                            l.flags["overrun"] = 1
                        self.ring_rr = (req + 1) % 10
                        self.ring_accesses += 1
                        return
            elif req == 8:
                if self.listener.has_pending_byte():
                    b = self.listener.pop_capture_byte()
                    if not self._ring_push_sram(CAPTURE_RING, b):
                        self.listener.queue_ovf = True
                    self.ring_rr = (req + 1) % 10
                    self.ring_accesses += 1
                    return
            else:  # req == 9: host port
                if self.host_sram_queue:
                    kind, idx, val = self.host_sram_queue.popleft()
                    if kind == "tx":
                        self._ring_push_sram(idx, val)
                    elif kind == "rx":
                        b = self._ring_pop_sram(4 + idx, to_stage=False)
                        if b is not None:
                            self.host_rx[idx].append(b)
                    elif kind == "cap":
                        b = self._ring_pop_sram(CAPTURE_RING, to_stage=False)
                        if b is not None:
                            self.host_capture.append(b)
                    self.ring_rr = (req + 1) % 10
                    self.ring_accesses += 1
                    return

    # ---------------- Per-cycle chip step ----------------
    def step(self, resolved):
        # 1. Input 2-FF synchronizers + registered internal links V0..V3
        self.s_prev = self.s2
        self.s2 = self.s1
        self.s1 = list(resolved)
        self.virt_prev = self.virt_now
        self.virt_now = [self.lanes[i].virt_tx_level() if i < self.nlanes else 1 for i in range(NVIRTS)]
        self.src_prev = self.s_prev + self.virt_prev
        self.src_now = self.s2 + self.virt_now

        # 2. Deliver registered IMEM read from cycle-1 into target lane's 2-entry prefetch buffer
        if self.imem_pend is not None:
            li, pc, word = self.imem_pend
            self.imem_pend = None
            l = self.lanes[li]
            if l.running and len(l.pf) < 2:
                l.pf.append((word, pc))

        # 3. Host SRAM queue + single-port ring SRAM arbiter
        self._enqueue_host_sram()
        self._step_ring_arbiter()

        # 4. Step listener ('ear')
        self.listener.step(self.src_now)

        # 5. Step all lanes (frame plane + symbol plane)
        for l in self.lanes:
            l.step()

        # 6. Fixed-slot instruction fetch: lane i = cycle mod 4 owns SRAM read this cycle
        slot = self.cycle & 3
        if slot < self.nlanes:
            l = self.lanes[slot]
            # Issue registered read if lane is running and prefetch has room (and not flushed this cycle?
            # Note: on a branch/fault at (slot+1)%4, the lane's next fetch slot is 3 cycles later, never this cycle!)
            if l.running and len(l.pf) < 2 and not l.flushed_this_cycle:
                addr = l.fetch_pc & 0xFF
                self.imem_pend = (slot, addr, self.imem[addr])
                l.fetch_pc = (addr + 1) & 0xFF
                self.fetches += 1

        # 7. Register outputs (1-cycle output latency after route selector, per v2 timing table)
        self.out_reg = self._compute_drives()

        self.cycle += 1

    def _compute_drives(self):
        out = {}
        for l in self.lanes:
            for p, v in l.drives().items():
                # By construction pin_owner guarantees at most one driver per pin
                if p in out and out[p][0] and v[0]:
                    raise RuntimeError(f"pin P{p} driven by two lanes (owner bug)")
                if p not in out or v[0]:
                    out[p] = v
        # Optional P8 = HIRQ
        if self.hirq_en:
            out[8] = (1, self.hirq())
        for p, (oe, _) in out.items():
            if oe and PIN_CAP[p] == "i":
                raise RuntimeError(f"P{p} is input-only")
        return out

    def drives(self):
        return self.out_reg
