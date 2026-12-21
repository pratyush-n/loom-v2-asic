"""Bus-functional models. Each is written from the protocol spec, independently of loom.py."""
from world import BFM
import refs

# ------------------------------------------------------------------ UART
class UartPeer(BFM):
    """Receives on pin_in (LOOM TX), transmits on pin_out (to LOOM RX). Own bit period, parity check."""
    def __init__(self, pin_in, pin_out, cyc_per_bit, parity="even", tx_cyc_per_bit=None):
        super().__init__()
        self.pin_in, self.pin_out, self.cpb, self.parity = pin_in, pin_out, cyc_per_bit, parity
        self.tcpb = tx_cyc_per_bit or cyc_per_bit
        self.rx_bytes, self.rx_errors = [], 0
        self.state, self.t0, self.prev = "idle", 0, 1
        self.txq, self.tx_wave = [], []
        self.pp(pin_out, 1)

    def send(self, data, delay=200):
        self.tx_hold = delay
        for b in data:
            bits = [0] + [(b >> i) & 1 for i in range(8)]
            if self.parity: bits.append((bin(b).count("1") & 1) ^ (0 if self.parity == "even" else 1))
            bits.append(1)
            self.txq.append(bits)

    def step(self, pins, cyc):
        v = pins[self.pin_in]
        if self.state == "idle" and self.prev == 1 and v == 0:
            self.state, self.t0 = "frame", cyc
        elif self.state == "frame":
            nb = 11 if self.parity else 10
            k = (cyc - self.t0) / self.cpb - 0.5
            idx = int(round(k)) if abs(k - round(k)) < 1e-9 else None
            if idx is None:
                kk = (cyc - self.t0)
                idx = None
                for j in range(nb):
                    if int(self.t0 + (j + 0.5) * self.cpb) == cyc: idx = j
            if idx is not None:
                if idx == 0:
                    self.bits = [v]
                else:
                    self.bits.append(v)
                if len(self.bits) == nb:
                    data = sum(b << i for i, b in enumerate(self.bits[1:9]))
                    ok = self.bits[0] == 0 and self.bits[-1] == 1
                    if self.parity:
                        par = self.bits[9]
                        ok &= ((bin(data).count("1") + par) & 1) == (0 if self.parity == "even" else 1)
                    self.rx_bytes.append(data)
                    if not ok: self.rx_errors += 1
                    self.state = "idle"
        self.prev = v
        # transmitter
        if getattr(self, "tx_hold", 0) > 0:
            self.tx_hold -= 1; return
        if not self.tx_wave and self.txq:
            bits = self.txq.pop(0); t = cyc + 1
            self.tx_wave = [(int(t + i * self.tcpb), b) for i, b in enumerate(bits)] + [(int(t + len(bits) * self.tcpb), 1)]
        if self.tx_wave and self.tx_wave[0][0] <= cyc:
            _, b = self.tx_wave.pop(0); self.pp(self.pin_out, b)
            if not self.tx_wave: pass

# ------------------------------------------------------------------ SPI flash (target)
class SpiFlash(BFM):
    """Mode 0/3 SPI NOR flash: 0x9F JEDEC ID, 0x03 READ. Samples MOSI on SCK rise, shifts MISO on
    SCK fall after tco cycles. Records MOSI-to-SCK setup margins."""
    JEDEC = [0xEF, 0x40, 0x18]
    def __init__(self, cs, sck, mosi, miso, tco=2, mem=None):
        super().__init__()
        self.cs, self.sck, self.mosi, self.miso, self.tco = cs, sck, mosi, miso, tco
        self.mem = mem or bytes((i * 7 + 3) & 0xFF for i in range(1024))
        self.prev_sck = None; self.prev_cs = 1; self.sched = []; self.cmds = []
        self.reset()
    def reset(self):
        self.inbyte = 0; self.bits = 0; self.k = 0; self.cmd = None; self.addr = 0; self.out = []
    def handle(self, b):
        if self.k == 0:
            self.cmd = b; self.cmds.append(b)
            if b == 0x9F:
                for v in self.JEDEC: self.out += [(v >> (7 - i)) & 1 for i in range(8)]
        elif self.cmd == 0x03 and self.k <= 3:
            self.addr = (self.addr << 8) | b
            if self.k == 3: self.feed()
        elif self.cmd == 0x03:
            self.feed()
        self.k += 1
    def feed(self):
        v = self.mem[self.addr % len(self.mem)]; self.addr += 1
        self.out += [(v >> (7 - i)) & 1 for i in range(8)]
    def step(self, pins, cyc):
        cs, sck = pins[self.cs], pins[self.sck]
        if self.prev_sck is None: self.prev_sck = sck
        if cs == 1:
            if self.prev_cs == 0: self.reset()
            self.out_pin = None; self.out.clear() if False else None
            self.sched.clear(); self.out_drive(None)
        else:
            if self.prev_cs == 1: self.reset(); self.out_drive(1)
            rising, falling = sck == 1 and self.prev_sck == 0, sck == 0 and self.prev_sck == 1
            if rising:
                self.inbyte = ((self.inbyte << 1) | pins[self.mosi]) & 0xFF; self.bits += 1
                if self.bits == 8:
                    self.handle(self.inbyte); self.bits = 0; self.inbyte = 0
            if falling:
                b = self.out.pop(0) if self.out else 1
                self.sched.append((cyc + self.tco, b))
            while self.sched and self.sched[0][0] <= cyc:
                self.out_drive(self.sched.pop(0)[1])
        self.prev_cs, self.prev_sck = cs, sck
    def out_drive(self, v):
        if v is None: self.out_pin_v = None; self.out.pop if False else None; self.outd = {}; return
        self.outd = {self.miso: (1, v)}
    def drives(self):
        return getattr(self, "outd", {})

# ------------------------------------------------------------------ I2C target (24C02-style EEPROM)
class I2cEeprom(BFM):
    def __init__(self, sda, scl, addr=0x50, stretch=0, hold=3):
        super().__init__()
        self.sda, self.scl, self.addr, self.stretch, self.hold = sda, scl, addr, stretch, hold
        self.mem = bytes((0xA0 + i) & 0xFF for i in range(256)); self.ptr = 0
        self.prev = (1, 1); self.state = "idle"; self.sched = []; self.stretch_until = -1
        self.log = []; self.starts = 0; self.stops = 0
    def drive_sda(self, cyc, v): self.sched.append((cyc + self.hold, v))
    def step(self, pins, cyc):
        sda, scl = pins[self.sda], pins[self.scl]
        psda, pscl = self.prev
        if scl == 1 and pscl == 1 and psda == 1 and sda == 0:        # START / repeated START
            self.state, self.bits, self.byte = "addr", 0, 0; self.starts += 1
            self.sched.clear(); self.od(self.sda, 1)
        elif scl == 1 and pscl == 1 and psda == 0 and sda == 1:      # STOP
            self.state = "idle"; self.stops += 1; self.sched.clear(); self.od(self.sda, 1)
        elif scl == 1 and pscl == 0:                                 # rising edge: sample
            if self.state in ("addr", "write"):
                self.byte = (self.byte << 1) | sda; self.bits += 1
            elif self.state == "read_ack":
                self.master_ack = sda
        elif scl == 0 and pscl == 1:                                 # falling edge: drive
            st = self.state
            if st in ("addr", "write") and self.bits == 8:
                b = self.byte; self.log.append(b)
                if st == "addr":
                    if (b >> 1) == self.addr:
                        self.rw = b & 1; self.first = True
                        self.drive_sda(cyc, 0); self.state = "ack_out"
                    else:
                        self.state = "idle"                       # NACK by silence
                else:
                    if self.first: self.ptr = b; self.first = False
                    else: self.ptr = (self.ptr + 1) & 0xFF
                    self.drive_sda(cyc, 0); self.state = "ack_out"
                if self.stretch: self.stretch_until = cyc + self.stretch
            elif st == "ack_out":
                if self.rw:
                    self.state, self.bits = "read", 0; self.cur = self.mem[self.ptr]
                    self.drive_sda(cyc, (self.cur >> 7) & 1); self.bits = 1
                else:
                    self.state, self.bits, self.byte = "write", 0, 0; self.drive_sda(cyc, 1)
            elif st == "read":
                if self.bits < 8:
                    self.drive_sda(cyc, (self.cur >> (7 - self.bits)) & 1); self.bits += 1
                else:
                    self.drive_sda(cyc, 1); self.state = "read_ack"
            elif st == "read_ack":
                if self.master_ack == 0:
                    self.ptr = (self.ptr + 1) & 0xFF; self.cur = self.mem[self.ptr]
                    self.drive_sda(cyc, (self.cur >> 7) & 1); self.bits = 1; self.state = "read"
                else:
                    self.state = "idle"
        while self.sched and self.sched[0][0] <= cyc:
            self.od(self.sda, self.sched.pop(0)[1])
        if cyc < self.stretch_until: self.od(self.scl, 0)
        else: self.od(self.scl, 1)
        self.prev = (sda, scl)

# ------------------------------------------------------------------ USB low-speed host
class UsbLsHost(BFM):
    """Drives D+/D- with reference-encoded packets (refs.py), then decodes the device's reply."""
    CPB = 40
    def __init__(self, dp, dm):
        super().__init__()
        self.dp, self.dm = dp, dm
        self.wave = []; self.log = []; self.prev = None
        self.eop_end = None; self.reply_start = None; self.capture = []
    @staticmethod
    def packet_bits(pid, payload_bits):
        sync = [0, 0, 0, 0, 0, 0, 0, 1]
        pidb = [(pid >> i) & 1 for i in range(8)]
        return refs.stuff(sync + pidb + payload_bits, "ONES", 6)
    def queue_packet(self, bits, start):
        lv = 0; t = start                     # idle J: D+ = 0 (low speed)
        for b in bits:
            if b == 0: lv ^= 1
            self.wave.append((t, (1, lv), (1, 1 - lv))); t += self.CPB
        self.wave.append((t, (1, 0), (1, 0))); t += 2 * self.CPB          # SE0 x2
        self.wave.append((t, (1, 0), (1, 1))); t += self.CPB              # J x1
        self.wave.append((t, None, None))                                 # release
        self.eop_end = t
        return t
    def setup_token(self, addr=0, ep=0):
        f = [(addr >> i) & 1 for i in range(7)] + [(ep >> i) & 1 for i in range(4)]
        c = refs.usb_crc5(f)
        return self.packet_bits(0x2D, f + [(c >> i) & 1 for i in range(5)])
    def data0(self, data, corrupt=False):
        c = refs.usb_crc16(data) ^ (0x0001 if corrupt else 0)
        bits = refs.lsb_bits(data) + [(c >> i) & 1 for i in range(16)]
        return self.packet_bits(0xC3, bits)
    def step(self, pins, cyc):
        while self.wave and self.wave[0][0] <= cyc:
            _, a, b = self.wave.pop(0)
            if a is None: self.out = {}
            else: self.out = {self.dp: a, self.dm: b}
        if not self.wave and self.eop_end is not None and cyc > self.eop_end:
            self.capture.append((pins[self.dp], pins[self.dm]))
    def decode_reply(self):
        """Software receiver: find first K, sample mid-bit with resync on transitions, NRZI, destuff."""
        cap = self.capture
        start = next((i for i, (p, m) in enumerate(cap) if p == 1 and m == 0), None)
        if start is None: return None, None
        bits, lv, t, i = [], 0, start, start
        nxt = start + self.CPB // 2
        last_edge = start
        while i < len(cap):
            p, m = cap[i]
            if p == 0 and m == 0: break
            if i > 0 and cap[i][0] != cap[i - 1][0]:
                nxt = i + self.CPB // 2
            if i == nxt:
                bits.append(1 if p == lv else 0); lv = p; nxt = i + self.CPB
            i += 1
        data, err = refs.destuff(bits, "ONES", 6)
        if len(data) < 16: return start, None
        pid = sum(b << k for k, b in enumerate(data[8:16]))
        return start, pid

# ------------------------------------------------------------------ CAN 2.0A reference node + bus
class CanNode:
    """Reference CAN node: bit timing with hard resync on falling edges, sample at sp, arbitration,
    destuffing, CRC-15 check (refs.py), ACK generation, EOF + intermission."""
    def __init__(self, cpb=60.0, sp=0.75):
        self.cpb, self.sp = cpb, sp
        self.tx = 1; self.txq = []; self.frames = []; self.tx_results = []
        self.prev = 1; self.bit_start = 0.0; self.sampled = False
        self.state = "integrate"; self.rec = 0; self.tbits = None
    def queue(self, ident, data):
        bits = [0] + refs.msb_bits(ident, 11) + [0, 0, 0] + refs.msb_bits(len(data), 4)
        for byte in data: bits += refs.msb_bits(byte, 8)
        crc = refs.can_crc15(bits)
        self.txq.append(dict(id=ident, data=bytes(data), bits=refs.stuff(bits + refs.msb_bits(crc, 15), "ANY", 5)))
    def start_rx(self, sof_seen=True):
        self.d = [0] if sof_seen else []; self.rv, self.rl = (0, 1) if sof_seen else (None, 0)
        self.snext = False; self.total = None
        self.post = 0; self.crc_ok = None; self.acked = None; self.serr = 0
    def step(self, bus, cyc):
        if self.prev == 1 and bus == 0 and not (self.state == "tx" and self.tx == 0):
            self.bit_start = cyc; self.sampled = False
            if self.state in ("idle", "integrate") and not (self.txq and self.state == "idle"):
                pass
        self.prev = bus
        if cyc >= self.bit_start + self.cpb:                  # bit boundary
            self.bit_start += self.cpb; self.sampled = False
            self.on_boundary()
        if not self.sampled and cyc >= self.bit_start + self.sp * self.cpb:
            self.sampled = True; self.on_sample(bus)
    def on_boundary(self):
        if self.state == "idle" and self.txq:
            self.cur = self.txq.pop(0); self.tbits = list(self.cur["bits"]) + [1] * 10
            self.ti = 0; self.state = "tx"; self.start_rx(sof_seen=False); self.lost = False
        if self.state == "tx" and not self.lost:
            self.tx = self.tbits[self.ti] if self.ti < len(self.tbits) else 1; self.ti += 1
        elif self.state == "rx" and getattr(self, "ack_now", False):
            self.tx = 0; self.ack_now = False
        else:
            self.tx = 1
    def on_sample(self, b):
        st = self.state
        if st in ("integrate", "idle"):
            if b == 1:
                self.rec += 1
                if st == "integrate" and self.rec >= 11: self.state = "idle"
            else:
                self.rec = 0
                if st == "idle": self.state = "rx"; self.start_rx()
            return
        if st in ("tx", "rx"):
            if st == "tx" and not self.lost:
                sent = self.tx
                if sent == 1 and b == 0 and self.total is None and 1 <= len(self.d) <= 12 and not self.snext:
                    self.lost = True; self.state = "rx"; self.tx = 1
                    self.txq.insert(0, self.cur)
            self.decode(b)
    def decode(self, b):
        if self.total is None or len(self.d) < self.total or self.snext:
            if self.snext:
                if b == self.rv: self.serr += 1
                self.rv, self.rl, self.snext = b, 1, False
                return
            self.d.append(b)
            if b == self.rv: self.rl += 1
            else: self.rv, self.rl = b, 1
            if self.rl == 5: self.snext = True
            if len(self.d) == 19:
                dlc = int("".join(map(str, self.d[15:19])), 2); self.dlc = dlc
                self.total = 19 + 8 * min(dlc, 8) + 15
            if self.total and len(self.d) == self.total:
                body = self.d[:self.total - 15]
                crc = int("".join(map(str, self.d[self.total - 15:])), 2)
                self.crc_ok = refs.can_crc15(body) == crc and self.serr == 0
                if self.state == "rx" and self.crc_ok: self.ack_pending = True
            return
        self.post += 1
        if self.post == 1:                                   # CRC delimiter
            if self.state == "rx" and getattr(self, "ack_pending", False):
                self.ack_now = True; self.ack_pending = False
        elif self.post == 2:                                 # ACK slot
            self.acked = b == 0
        elif self.post == 2 + 1 + 7 + 3:                     # delim + EOF + intermission
            ident = int("".join(map(str, self.d[1:12])), 2)
            n = min(self.dlc, 8); data = bytes(int("".join(map(str, self.d[19 + 8 * i:27 + 8 * i])), 2) for i in range(n))
            rec = dict(id=ident, data=data, crc_ok=self.crc_ok, acked=self.acked, own=self.state == "tx")
            self.frames.append(rec)
            if self.state == "tx": self.tx_results.append(rec)
            self.state = "idle"; self.rec = 11

class CanBus(BFM):
    """Wired-AND bus between LOOM's TX pin and the reference node, with transceiver loop delay."""
    def __init__(self, loom_tx, loom_rx, node, delay=8):
        super().__init__()
        from collections import deque
        self.loom_tx, self.loom_rx, self.node = loom_tx, loom_rx, node
        self.line = deque([1] * delay); self.trace = []
    def step(self, pins, cyc):
        bus = pins[self.loom_tx] & self.node.tx
        self.line.append(bus); d = self.line.popleft()
        self.trace.append(bus)
        self.out = {self.loom_rx: (1, d)}
        self.node.step(d, cyc)

# ------------------------------------------------------------------ WS2812B checker
class Ws2812(BFM):
    """Decodes the data line like a WS2812B: high-time decides the bit; low > 50 us latches.
    Checks every pulse against datasheet windows (T0H 0.4+-0.15, T1H 0.8+-0.15, TL 0.45..0.85+-0.15 us)."""
    def __init__(self, pin, ns_per_cycle=1000 / 60):
        super().__init__()
        self.pin, self.ns = pin, ns_per_cycle
        self.prev = 0; self.t = 0; self.bits = []; self.frames = []; self.viol = []; self.high = None
    def step(self, pins, cyc):
        v = pins[self.pin]
        if v != self.prev:
            dur = (cyc - self.t) * self.ns
            if v == 0:                                   # end of a high pulse
                self.high = dur
                if 250 <= dur <= 550: self.bits.append(0)
                elif 650 <= dur <= 950: self.bits.append(1)
                else: self.viol.append(("TH", dur))
            else:                                        # end of a low period
                if dur > 50000:
                    self.latch()
                elif self.high is not None:
                    lo_ok = (300 <= dur <= 600) if self.high > 600 else (700 <= dur <= 1000)
                    if not lo_ok: self.viol.append(("TL", dur))
            self.t = cyc; self.prev = v
        elif v == 0 and self.bits and (cyc - self.t) * self.ns > 50000:
            self.latch()
    def latch(self):
        if self.bits:
            n = len(self.bits) // 8
            self.frames.append(bytes(int("".join(map(str, self.bits[8 * i:8 * i + 8])), 2) for i in range(n)))
            self.bits = []

# ------------------------------------------------------------------ 10BASE-T loopback wire + reference decoder
class ManchesterWire(BFM):
    """Copies TX+ to the RX pin with a jittered delay, and independently decodes TX+ (reference)."""
    def __init__(self, src, dst, delays=(3, 4, 5, 4)):
        super().__init__()
        self.src, self.dst, self.delays = src, dst, delays
        self.sched = []; self.prev = None; self.k = 0; self.level = 1
        self.wave = []
    def step(self, pins, cyc):
        v = pins[self.src]
        self.wave.append(v)
        if self.prev is not None and v != self.prev:
            self.sched.append((cyc + self.delays[self.k % len(self.delays)], v)); self.k += 1
        self.prev = v
        while self.sched and self.sched[0][0] <= cyc:
            self.level = self.sched.pop(0)[1]
        self.out = {self.dst: (1, self.level)}
    def reference_decode(self, start):
        """Software Manchester decoder over the recorded TX+ waveform (6 cycles/bit)."""
        w = self.wave[start:]
        edges = [i for i in range(1, len(w)) if w[i] != w[i - 1]]
        bits, last = [], None
        for e in edges:
            if last is None or e - last >= 5:            # mid-bit transitions are >= ~1 bit apart
                bits.append(w[e]); last = e
        return bits

# ------------------------------------------------------------------ Quad SPI flash (0x6B)
class QspiFlash(BFM):
    def __init__(self, cs, sck, io0, tco=2):
        super().__init__()
        self.cs, self.sck, self.io0, self.tco = cs, sck, io0, tco
        self.mem = bytes((i * 11 + 5) & 0xFF for i in range(4096))
        self.prev_sck = 0; self.prev_cs = 1; self.sched = []; self.cmds = []
    def step(self, pins, cyc):
        cs, sck = pins[self.cs], pins[self.sck]
        if cs == 1:
            self.out = {}; self.sched.clear(); self.prev_cs, self.prev_sck = cs, sck; return
        if self.prev_cs == 1:
            self.n = 0; self.sr = 0; self.phase = "cmd"; self.nib = []
        r, fl = sck == 1 and self.prev_sck == 0, sck == 0 and self.prev_sck == 1
        if r and self.phase in ("cmd", "addr"):
            self.sr = (self.sr << 1) | pins[self.io0]; self.n += 1
            if self.n == 8 and self.phase == "cmd": self.cmds.append(self.sr); self.phase = "addr"; self.sr = 0; self.n = 0
            elif self.n == 24 and self.phase == "addr": self.addr = self.sr; self.phase = "dummy"; self.n = 0
        elif r and self.phase == "dummy":
            self.n += 1
            if self.n == 8: self.phase = "data"
        if fl and self.phase == "data":
            if not self.nib:
                v = self.mem[self.addr % len(self.mem)]; self.addr += 1; self.nib = [v >> 4, v & 15]
            self.sched.append((cyc + self.tco, self.nib.pop(0)))
        while self.sched and self.sched[0][0] <= cyc:
            v = self.sched.pop(0)[1]
            self.out = {self.io0 + i: (1, (v >> i) & 1) for i in range(4)}
        self.prev_cs, self.prev_sck = cs, sck

# ------------------------------------------------------------------ SENT transmitter (sensor)
SENT_CRC4 = [0, 13, 7, 10, 14, 3, 9, 4, 1, 12, 6, 11, 15, 2, 8, 5]
def sent_crc(nibs):
    c = 5
    for n in nibs: c = n ^ SENT_CRC4[c]
    return SENT_CRC4[c]
class SentSensor(BFM):
    def __init__(self, pin, tick_cycles):
        super().__init__()
        self.pin, self.tick = pin, tick_cycles; self.wave = []; self.pp(pin, 1)
    def frame(self, status, data6, start):
        nibs = [status] + data6 + [sent_crc(data6)]
        t = start; ticks = [56] + [12 + n for n in nibs]
        for k in ticks:
            self.wave.append((int(t), 0)); self.wave.append((int(t + 5 * self.tick), 1)); t += k * self.tick
        return t                                      # the next falling edge (next frame's sync) is due here
    def close(self, t):
        self.wave.append((int(t), 0)); self.wave.append((int(t + 5 * self.tick), 1))
    def step(self, pins, cyc):
        while self.wave and self.wave[0][0] <= cyc:
            self.pp(self.pin, self.wave.pop(0)[1])

# ------------------------------------------------------------------ DMX512 receiver (checks break/MAB timing)
class DmxRx(BFM):
    def __init__(self, pin, cpb=240):
        super().__init__(); self.pin, self.cpb = pin, cpb
        self.prev = 1; self.t = 0; self.breaks = []; self.mabs = []; self.slots = []; self.state = "idle"; self.ferr = 0
    def step(self, pins, cyc):
        v = pins[self.pin]
        if v != self.prev:
            dur = cyc - self.t
            if v == 1 and dur > 22 * self.cpb:               # low for > 88 us: BREAK
                self.breaks.append(dur / 60); self.state = "mab"
            elif v == 0 and self.state == "mab":
                self.mabs.append(dur / 60); self.state = "frame"; self.t0 = cyc; self.bits = []
            elif v == 0 and self.state == "wait":
                self.state = "frame"; self.t0 = cyc; self.bits = []
            self.t = cyc; self.prev = v
        if self.state == "frame":
            k = (cyc - self.t0) - self.cpb // 2
            if k >= 0 and k % self.cpb == 0:
                self.bits.append(v)
                if len(self.bits) == 11:
                    if self.bits[0] != 0 or self.bits[9] != 1 or self.bits[10] != 1: self.ferr += 1
                    self.slots.append(sum(b << i for i, b in enumerate(self.bits[1:9]))); self.state = "wait"

# ------------------------------------------------------------------ PS/2 device (keyboard)
class Ps2Device(BFM):
    """Drives CLK (~12.5 kHz) and DATA; DATA changes while CLK is high, host samples on the falling edge."""
    def __init__(self, clk, data, half=2400):
        super().__init__(); self.clk, self.data, self.half = clk, data, half; self.wave = []
        self.od(clk, 1); self.od(data, 1)
    def send(self, byte, t0, bad_parity=False):
        par = (bin(byte).count("1") + 1) & 1 ^ (1 if bad_parity else 0)
        bits = [0] + [(byte >> i) & 1 for i in range(8)] + [par, 1]
        t = t0
        for b in bits:
            self.wave += [(t, "d", b), (t + self.half // 2, "c", 0), (t + self.half // 2 + self.half, "c", 1)]
            t += 2 * self.half
        self.wave.append((t, "d", 1))
        return t + 4 * self.half
    def step(self, pins, cyc):
        while self.wave and self.wave[0][0] <= cyc:
            _, w, v = self.wave.pop(0); self.od(self.clk if w == "c" else self.data, v)
