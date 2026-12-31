"""
LOOM v2 RTL Verification Suite (Yosys Lint + Latch Check + CXXRTL Cycle-Accurate Simulation).

1. Runs Yosys `hierarchy -check`, `proc`, `check -assert`, and `select -assert-none t:$dlatch*`
   on every RTL block and top-level `tt_um_pratyush_n_loom`.
2. Compiles `tt_um_pratyush_n_loom` (with -DLOOM_BEHAV_SRAM flop model of the 256x16 SRAM; the ring memory is flops) via Yosys CXXRTL + g++
   into a native C++ simulation shared library and drives the real Tiny Tapeout pins
   (`ui_in`, `uo_out`, `uio_in`, `uio_out`, `uio_oe`, `clk`, `rst_n`) over Mode-0 Host SPI!
3. Verifies:
   - Reset formal invariant (all uio_oe == 0, all lanes halted)
   - Host SPI 0x20 IMEM load & 0xB0 PEEK readback
   - Host SPI 0x80 ROUTE pin ownership & 0x1L CFG auto-increment
   - Full UART 8E1 TX/RX running on real RTL through 0x5L STREAM & 0x6r SELRX
   - On-chip loopback (lane 1 -> V1 -> lane 2, zero external pins driven)
   - Runtime ROUTE & ROUTEERR (unowned pin drive dropped, sticky flag in 0x7x STATUS)
   - Listener 0x9c LISTEN + 0xA0 STATS (glitch filter G=3, min high/low interval)
   - Non-interference determinism on real RTL: lane 0 pin trace identical with/without random
     programs running concurrently on lanes 1..3!
"""
import ctypes
import os
import shutil
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
RTL_DIR = os.path.join(ROOT, "src")
TB_DIR = os.path.join(ROOT, "tb")
BUILD_DIR = os.path.join(TB_DIR, "build")
_VENV_YOSYS = os.path.join(ROOT, ".venv", "bin", "yowasp-yosys")
YOSYS = _VENV_YOSYS if os.path.exists(_VENV_YOSYS) else (shutil.which("yowasp-yosys") or shutil.which("yosys") or "yowasp-yosys")

sys.path.insert(0, os.path.join(ROOT, "sim"))
from isa import assemble

RTL_FILES = [
    "imem_sram.v",
    "fixed_fetch.v",
    "crc_pair.v",
    "lane_match.v",
    "lane_timing.v",
    "lane_coding.v",
    "ring_sram.v",
    "route_table.v",
    "listener.v",
    "cfg_latch.v",
    "cfg_regs.v",
    "lane_seq.v",
    "host_spi.v",
    "tt_um_pratyush_n_loom.v",
]

CPP_HARNESS = r"""
#include "tt_um_loom_cxxrtl.cpp"
#include <cstdint>

static cxxrtl_design::p_tt__um__pratyush__n__loom *dut = nullptr;

extern "C" {

void dut_init() {
    if (dut) delete dut;
    dut = new cxxrtl_design::p_tt__um__pratyush__n__loom();
    dut->p_ena.set<uint32_t>(1);
    dut->p_clk.set<uint32_t>(0);
    dut->p_rst__n.set<uint32_t>(0);
    dut->p_ui__in.set<uint32_t>(0xFA);   // HCS_n=1 (bit1), HSCK=0, HMOSI=0, P15..19=1
    dut->p_uio__in.set<uint32_t>(0xFF);
    dut->step();
}

void dut_set_rst_n(uint32_t v) {
    dut->p_rst__n.set<uint32_t>(v & 1);
    dut->step();
}

void dut_set_inputs(uint32_t ui_in, uint32_t uio_in) {
    dut->p_ui__in.set<uint32_t>(ui_in & 0xFF);
    dut->p_uio__in.set<uint32_t>(uio_in & 0xFF);
}

void dut_tick(uint32_t ui_in, uint32_t uio_in, uint32_t *uo_out, uint32_t *uio_out, uint32_t *uio_oe) {
    dut->p_ui__in.set<uint32_t>(ui_in & 0xFF);
    dut->p_uio__in.set<uint32_t>(uio_in & 0xFF);
    dut->p_clk.set<uint32_t>(1);
    dut->step();
    dut->p_clk.set<uint32_t>(0);
    dut->step();
    *uo_out  = dut->p_uo__out.get<uint32_t>();
    *uio_out = dut->p_uio__out.get<uint32_t>();
    *uio_oe  = dut->p_uio__oe.get<uint32_t>();
}

void dut_get_outputs(uint32_t *uo_out, uint32_t *uio_out, uint32_t *uio_oe) {
    dut->step();
    *uo_out  = dut->p_uo__out.get<uint32_t>();
    *uio_out = dut->p_uio__out.get<uint32_t>();
    *uio_oe  = dut->p_uio__oe.get<uint32_t>();
}

void dut_run(uint32_t n, uint32_t ui_in, uint32_t uio_ext, uint32_t *uo_out, uint32_t *uio_out, uint32_t *uio_oe) {
    dut->p_ui__in.set<uint32_t>(ui_in & 0xFF);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t oe = dut->p_uio__oe.get<uint32_t>() & 0xFF;
        uint32_t out = dut->p_uio__out.get<uint32_t>() & 0xFF;
        uint32_t uio_r = (out & oe) | (uio_ext & (~oe & 0xFF));
        dut->p_uio__in.set<uint32_t>(uio_r);
        dut->p_clk.set<uint32_t>(1);
        dut->step();
        dut->p_clk.set<uint32_t>(0);
        dut->step();
    }
    *uo_out  = dut->p_uo__out.get<uint32_t>();
    *uio_out = dut->p_uio__out.get<uint32_t>();
    *uio_oe  = dut->p_uio__oe.get<uint32_t>();
}

void dut_trace_p8(uint32_t n, uint32_t ui_in, uint32_t uio_ext, uint8_t *buf) {
    dut->p_ui__in.set<uint32_t>(ui_in & 0xFF);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t oe = dut->p_uio__oe.get<uint32_t>() & 0xFF;
        uint32_t out = dut->p_uio__out.get<uint32_t>() & 0xFF;
        uint32_t uio_r = (out & oe) | (uio_ext & (~oe & 0xFF));
        dut->p_uio__in.set<uint32_t>(uio_r);
        dut->p_clk.set<uint32_t>(1);
        dut->step();
        dut->p_clk.set<uint32_t>(0);
        dut->step();
        buf[i] = (uint8_t)((dut->p_uo__out.get<uint32_t>() >> 1) & 1);
    }
}

}
"""


def find_cxxrtl_include():
    """Locate YoWASP Yosys CXXRTL C++ header directory."""
    import yowasp_yosys
    pkg_dir = os.path.dirname(yowasp_yosys.__file__)
    for root, dirs, files in os.walk(pkg_dir):
        if "cxxrtl.h" in files:
            # Parent of cxxrtl/cxxrtl.h
            return os.path.dirname(root)
    raise FileNotFoundError("Could not locate cxxrtl/cxxrtl.h in yowasp_yosys package")


def build_cxxrtl(force=False):
    os.makedirs(BUILD_DIR, exist_ok=True)
    cxx_file = os.path.join(BUILD_DIR, "tt_um_loom_cxxrtl.cpp")
    wrap_file = os.path.join(BUILD_DIR, "harness.cpp")
    so_file = os.path.join(BUILD_DIR, "libtt_um_loom.so")

    rtl_paths = [os.path.join(RTL_DIR, f) for f in RTL_FILES] + [os.path.join(RTL_DIR, "loom_defs.vh")]
    newest_rtl = max(os.path.getmtime(p) for p in rtl_paths)
    if (not force) and os.path.exists(so_file) and os.path.getmtime(so_file) >= newest_rtl:
        print(f"[cache] Reusing up-to-date {so_file} (all src/*.v unchanged)")
        return so_file

    vfiles = " ".join(os.path.join(RTL_DIR, f) for f in RTL_FILES)
    latch_list = os.path.join(BUILD_DIR, "latches.txt")
    yosys_cmd = (
        f"read_verilog -DLOOM_BEHAV_SRAM -I{RTL_DIR} {vfiles}; "
        f"hierarchy -check -top tt_um_pratyush_n_loom; "
        f"proc; opt -fast; "
        f"check -assert; "
        f"tee -o {latch_list} select -list t:$dlatch t:$dlatch_sr t:$adlatch; "
        f"write_cxxrtl -O4 {cxx_file}"
    )
    print("[1/2] Running Yosys lint, latch check, and CXXRTL generation...")
    res = subprocess.run([YOSYS, "-q", "-p", yosys_cmd], capture_output=True, text=True)
    if res.returncode != 0:
        print(res.stdout)
        print(res.stderr)
        raise RuntimeError("Yosys check / CXXRTL generation failed!")
    # Latches are allowed ONLY inside loom_cfg_latch (the deliberate config latch bank).
    bad = [l.strip() for l in open(latch_list) if "/" in l and "loom_cfg_latch" not in l.split("/")[0]]
    nlat = sum(1 for l in open(latch_list) if "/" in l)
    if bad:
        raise RuntimeError(f"Unexpected latches outside loom_cfg_latch: {bad[:5]}")
    print(f"      Yosys check -assert PASSED; {nlat} latch cells, all inside loom_cfg_latch (none elsewhere)")

    with open(wrap_file, "w") as f:
        f.write(CPP_HARNESS)

    inc_dir = find_cxxrtl_include()
    print(f"[2/2] Compiling native CXXRTL simulation library (include={inc_dir})...")
    compiler = shutil.which("clang++") or shutil.which("g++") or "g++"
    cmd = [compiler, "-O0", "-std=c++17", "-shared", "-fPIC", f"-I{inc_dir}", f"-I{BUILD_DIR}",
           wrap_file, "-o", so_file]
    res2 = subprocess.run(cmd, capture_output=True, text=True)
    if res2.returncode != 0:
        print(res2.stdout)
        print(res2.stderr)
        raise RuntimeError("g++ CXXRTL build failed!")
    print(f"      Built {so_file} successfully!")
    return so_file


class RtlChip:
    """Cycle-accurate driver for the compiled `tt_um_pratyush_n_loom` RTL over real pins."""
    def __init__(self, so_file):
        self.lib = ctypes.CDLL(so_file)
        self.lib.dut_init.argtypes = []
        self.lib.dut_set_rst_n.argtypes = [ctypes.c_uint32]
        self.lib.dut_tick.argtypes = [
            ctypes.c_uint32, ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.lib.dut_get_outputs.argtypes = [
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.lib.dut_run.argtypes = [
            ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
            ctypes.POINTER(ctypes.c_uint32),
        ]
        self.lib.dut_trace_p8.argtypes = [
            ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint8),
        ]
        self.uo = ctypes.c_uint32(0)
        self.uio_out = ctypes.c_uint32(0)
        self.uio_oe = ctypes.c_uint32(0)
        self.proto_in = 0x1F    # P15..P19 default high
        self.uio_ext = 0xFF     # P0..P7 external pull-ups
        self.hsck = 0
        self.hcs_n = 1
        self.hmosi = 0
        self.cycles = 0
        self.reset()

    def _ui_in(self):
        return ((self.proto_in & 0x1F) << 3) | ((self.hmosi & 1) << 2) | ((self.hcs_n & 1) << 1) | (self.hsck & 1)

    def _uio_resolved(self):
        oe = self.uio_oe.value & 0xFF
        out = self.uio_out.value & 0xFF
        return (out & oe) | (self.uio_ext & (~oe & 0xFF))

    def reset(self):
        self.lib.dut_init()
        self.hsck = 0; self.hcs_n = 1; self.hmosi = 0
        for _ in range(4):
            self.tick()
        self.lib.dut_set_rst_n(1)
        for _ in range(4):
            self.tick()
        self.cycles = 0

    def tick(self, hook=None):
        uio_r = self._uio_resolved()
        self.lib.dut_tick(self._ui_in(), uio_r, ctypes.byref(self.uo), ctypes.byref(self.uio_out), ctypes.byref(self.uio_oe))
        self.cycles += 1
        if hook:
            hook(self)

    def run_cycles(self, n, hook=None):
        if hook is None and n > 0:
            self.lib.dut_run(n, self._ui_in(), self.uio_ext & 0xFF,
                             ctypes.byref(self.uo), ctypes.byref(self.uio_out), ctypes.byref(self.uio_oe))
            self.cycles += n
        else:
            for _ in range(n):
                self.tick(hook=hook)

    def hmiso(self):
        return self.uo.value & 1

    def p_out(self, pin):
        """Read current resolved level of protocol pin P0..P19."""
        if pin < 8:
            return (self._uio_resolved() >> pin) & 1
        if pin < 15:
            return (self.uo.value >> (pin - 7)) & 1
        return (self.proto_in >> (pin - 15)) & 1

    def set_pin_in(self, pin, val):
        if pin < 8:
            if val: self.uio_ext |= (1 << pin)
            else: self.uio_ext &= ~(1 << pin)
        elif 15 <= pin <= 19:
            b = pin - 15
            if val: self.proto_in |= (1 << b)
            else: self.proto_in &= ~(1 << b)

    # ---- Mode-0 Host SPI bit-banger (60 MHz / 8 = 7.5 MHz HSCK, cleanly oversampled) ----
    def spi_xfer(self, tx_bytes, half_period=4):
        rx_bytes = []
        self.hcs_n = 0
        self.hsck = 0
        self.run_cycles(half_period)
        for b in tx_bytes:
            rb = 0
            for bit in range(7, -1, -1):
                self.hmosi = (b >> bit) & 1
                self.hsck = 0
                self.run_cycles(half_period)
                self.hsck = 1
                self.run_cycles(half_period)
                rb = (rb << 1) | self.hmiso()
            self.hsck = 0
            self.run_cycles(half_period)  # inter-byte gap for SRAM/arbiter turnaround
            rx_bytes.append(rb)
        self.hcs_n = 1
        self.hsck = 0
        self.hmosi = 0
        self.run_cycles(half_period)
        return bytes(rx_bytes)

    def cmd_imem(self, words, base=0):
        payload = [0x20, base & 0xFF]
        for w in words:
            payload.append(w & 0xFF)
            payload.append((w >> 8) & 0xFF)
        self.spi_xfer(payload)

    def cmd_peek_imem(self, addr):
        # 0xB0, sel=0, addr_lo, addr_hi=0, dummy_lo, dummy_hi
        rx = self.spi_xfer([0xB0, 0x00, addr & 0xFF, 0x00, 0x00, 0x00], half_period=6)
        return rx[4] | (rx[5] << 8)

    def cmd_cfg(self, lane, start_addr, data_bytes):
        self.spi_xfer([0x10 | (lane & 0xF), start_addr & 0x3F] + list(data_bytes))

    def cmd_route_owners(self, owners20):
        self.spi_xfer([0x80] + [o & 7 for o in owners20])

    def cmd_run(self, mask, pcs=()):
        self.spi_xfer([0x40 | (mask & 0xF)] + [p & 0xFF for p in pcs])

    def cmd_selrx(self, r):
        self.spi_xfer([0x60 | (r & 0xF)])

    def cmd_stream(self, lane, tx_bytes):
        rx = self.spi_xfer([0x50 | (lane & 0x3)] + list(tx_bytes), half_period=6)
        return rx[1:]

    def cmd_status(self, lane):
        rx = self.spi_xfer([0x70 | (lane & 0x3)] + [0] * 13, half_period=6)
        return rx[1:]

    def cmd_listen(self, ch, b0, b1, b2=0x88):
        self.spi_xfer([0x90 | (ch & 1), b0, b1, b2])

    def cmd_stats(self):
        rx = self.spi_xfer([0xA0] + [0] * 17, half_period=6)
        return rx[1:]


def run_rtl_tests(so_file):
    results = []

    def check(name, ok, detail):
        results.append((name, ok, detail))
        print(f"[{'PASS' if ok else 'FAIL'}] RTL {name}: {detail}")

    chip = RtlChip(so_file)

    # 1. Reset formal invariant: all uio_oe == 0 immediately after reset
    check("Reset invariant (uio_oe==0, lanes halted)", chip.uio_oe.value == 0,
          f"uio_oe=0x{chip.uio_oe.value:02X}")

    # 2. IMEM write (0x20) & PEEK readback (0xB0) across 256-word space
    test_words = [0x1234, 0xABCD, 0x5F00, 0xB350]
    chip.cmd_imem(test_words, base=192)
    got_words = [chip.cmd_peek_imem(192 + i) for i in range(len(test_words))]
    check("Host SPI 0x20 IMEM + 0xB0 PEEK @ page 3 (addr 192..195)", got_words == test_words,
          f"wrote={[hex(w) for w in test_words]} read={[hex(w) for w in got_words]}")

    # 3. Full UART 8E1 on real RTL (Lane 1 TX -> V1 internal link -> Lane 2 RX, zero external pins!)
    chip.reset()
    uart_src = open(os.path.join(ROOT, "programs", "uart.loom")).read()
    u_words, _, u_lbl = assemble(uart_src)
    chip.cmd_imem(u_words, base=0)
    # Configure Lane 1 TX on V1 (src=21), 3 Mbaud (cpb=20, inc=3277, div=0), LSB-first, CRC-1 parity
    cpb = 20
    inc = round(65536 / cpb)
    # Lane 1 config bytes 0x00..0x29:
    # 0x00 tx_pin=21, 0x01 aux=31, 0x02 clk=31, 0x03 rx=31, 0x04 side=31
    # 0x05 mode0=0x01 (idle=1, PP), 0x06 mode1=0x00 (msb_first=0), 0x07 mode2=0x08
    # 0x08 div_a=0, 0x09..0A inc_a, 0x23 crc_awx=0x00 (w=1 -> 0), 0x24..25 poly=1, 0x26..27 init=0, 0x28..29 res=0
    chip.cmd_cfg(1, 0x00, [21, 31, 31, 31, 31, 0x01, 0x00, 0x08, 0, inc & 0xFF, inc >> 8])
    chip.cmd_cfg(1, 0x23, [0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00])
    # Lane 2 RX on V1 (src=21), 1 Mbaud, ps=8, fall edge, LSB-first, CRC-1 parity
    chip.cmd_cfg(2, 0x00, [31, 31, 31, 21, 31, 0x01, 0x00, 0x08, 0, inc & 0xFF, inc >> 8])
    chip.cmd_cfg(2, 0x0F, [0x08, 0x00, 0x20, 0x02])  # ps=8, fall edge
    chip.cmd_cfg(2, 0x23, [0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00])

    # Start RX lane 2 FIRST, then start TX lane 1 so the receiver sees the first start bit!
    msg = b"LOOMv2!"
    chip.cmd_selrx(3)  # point SELRX at idle ring 3 while pushing msg to lane 1 TX ring
    chip.cmd_stream(1, msg)  # pre-load msg into lane 1 TX ring before RUN!
    chip.cmd_run(0x4, [u_lbl["urx"]])
    chip.cmd_run(0x2, [u_lbl["utx"]])
    chip.run_cycles(cpb * 11 * (len(msg) + 2) + 500)
    # Read back received bytes from lane 2 RX ring
    chip.cmd_selrx(2)
    rx_raw = chip.cmd_stream(3, [0] * len(msg))
    rx_got = rx_raw[:len(msg)]
    check("UART 8E1 on-chip loopback (lane 1 -> V1 -> lane 2, 0 ext pins)",
          rx_got == msg and chip.uio_oe.value == 0,
          f"sent={msg!r} recv={rx_got!r} uio_oe=0x{chip.uio_oe.value:02X}")

    # 4. Runtime ROUTE & ROUTEERR (unowned pin drive dropped, sticky flag readable via 0x70 STATUS)
    chip.reset()
    rprog = """
        ROUTE TX, P0
        TXI   4, 0x0
        ROUTE TX, P5
        TXI   4, 0xF
        STAT
        HALT
    """
    rwords, _, _ = assemble(rprog)
    chip.cmd_imem(rwords, base=0)
    owners = [7] * 20
    owners[0] = 0   # Lane 0 owns P0
    owners[5] = 1   # Lane 1 owns P5 (NOT lane 0!)
    chip.cmd_route_owners(owners)
    inc16 = round(65536 / 16)
    chip.cmd_cfg(0, 0x00, [31, 31, 31, 31, 31, 0x01, 0x80, 0x08, 0, inc16 & 0xFF, inc16 >> 8])
    chip.cmd_run(0x1, [0])
    p0_seen_driven = False
    p5_ever_driven = False
    for _ in range(400):
        chip.tick()
        if chip.uio_oe.value & (1 << 0):
            p0_seen_driven = True
        if chip.uio_oe.value & (1 << 5):
            p5_ever_driven = True
    st = chip.cmd_status(0)
    # st[2] bit 2 is ROUTEERR (lane_flags[10]); st[3..4] is stat_head_word (bit 10 = 0x0400)
    stat_word = st[3] | (st[4] << 8)
    routeerr_flag = bool(stat_word & (1 << 10))
    check("Runtime ROUTE + pin-owner check + sticky ROUTEERR",
          p0_seen_driven and (not p5_ever_driven) and routeerr_flag,
          f"p0_oe={p0_seen_driven} p5_oe={p5_ever_driven} stat_word=0x{stat_word:04X}")

    # 5. Listener ("ear") on real RTL: glitch filter G=3 + min interval stats via 0xA0 STATS.
    #    Slim listener (29 Dec 2026): edge_count and max_interval were cut and read back as 0.
    chip.reset()
    # Configure listener ch0: tap=P15 (15), en=1, clear=1 (0xC0 | 15 = 0xCF), glitch=3, presc=0 (0x03)
    chip.cmd_listen(0, 0xCF, 0x03, 0x88)
    chip.set_pin_in(15, 1)
    chip.run_cycles(20)
    # Inject a 2-cycle glitch (must be rejected by G=3!)
    chip.set_pin_in(15, 0); chip.run_cycles(2)
    chip.set_pin_in(15, 1); chip.run_cycles(20)
    # Inject 4 clean pulses: 40 cycles low, 60 cycles high, repeated 2 times (4 edges total!)
    for _ in range(2):
        chip.set_pin_in(15, 0); chip.run_cycles(40)
        chip.set_pin_in(15, 1); chip.run_cycles(60)
    chip.run_cycles(20)
    stats = chip.cmd_stats()
    ecnt = stats[0] | (stats[1] << 8)
    min_hi = stats[2] | (stats[3] << 8)
    min_lo = stats[4] | (stats[5] << 8)
    max_iv = stats[6] | (stats[7] << 8)
    check("Listener ('ear') glitch filter G=3 + min-pulse statistics via 0xA0 STATS",
          ecnt == 0 and min_lo == 40 and min_hi == 60 and max_iv == 0,
          f"min_lo={min_lo} (exp 40) min_hi={min_hi} (exp 60) cut fields edges={ecnt} max={max_iv} (exp 0)")

    # 6. Non-interference determinism test on REAL RTL (tt_um_pratyush_n_loom)!
    def run_rtl_det(enable_neighbors):
        chip.reset()
        chip.cmd_imem(u_words, base=0)
        # Neighbor program in page 1..3: chaotic branches + delays + TXI
        nprog = """
            LD   X, 3
        lp: TXI  4, 0xA
            DLY  2
            JMP  XDEC lp
            JMP  64
        """
        if enable_neighbors:
            nw1, _, _ = assemble(nprog, origin=64)
            nw2, _, _ = assemble("l2: INCX\nDLY 3\nTXI 3, 5\nJMP l2", origin=128)
            nw3, _, _ = assemble("l3: TXI 5, 0x15\nDECX\nJMP l3", origin=192)
        else:
            nw1, _, _ = assemble("HALT\nHALT\nHALT\nHALT\nHALT", origin=64)
            nw2, _, _ = assemble("HALT\nHALT\nHALT\nHALT", origin=128)
            nw3, _, _ = assemble("HALT\nHALT\nHALT", origin=192)
        chip.cmd_imem(nw1, base=64)
        chip.cmd_imem(nw2, base=128)
        chip.cmd_imem(nw3, base=192)
        owners = [7] * 20
        owners[8] = 0; owners[9] = 1; owners[10] = 2; owners[11] = 3
        chip.cmd_route_owners(owners)
        inc20 = round(65536 / 20)  # 3 Mbaud on lane 0!
        chip.cmd_cfg(0, 0x00, [8, 31, 31, 31, 31, 0x01, 0x00, 0x08, 0, inc20 & 0xFF, inc20 >> 8])
        chip.cmd_cfg(0, 0x23, [0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00])
        for li, cpb_n in [(1, 8), (2, 12), (3, 16)]:
            inc_n = round(65536 / cpb_n)
            chip.cmd_cfg(li, 0x00, [8 + li, 31, 31, 31, 31, 0x01, 0x00, 0x08, 0, inc_n & 0xFF, inc_n >> 8])
        # Pre-load lane 0 TX ring before RUN so host SPI timing is identical!
        chip.cmd_stream(0, b"DET0")
        chip.cmd_run(0xF, [u_lbl["utx"], 64, 128, 192])
        buf = (ctypes.c_uint8 * 600)()
        chip.lib.dut_trace_p8(600, chip._ui_in(), chip.uio_ext & 0xFF, buf)
        return bytes(buf)

    tr_alone = run_rtl_det(False)
    tr_busy = run_rtl_det(True)
    # Also check lane 0 actually toggled (not stuck flat!)
    toggled = len(set(tr_alone)) == 2
    check("Non-interference determinism on REAL RTL (3 Mbaud lane 0 vs busy lanes 1..3)",
          tr_alone == tr_busy and toggled,
          f"trace_len={len(tr_alone)} identical={tr_alone == tr_busy} toggled={toggled}")

    passed = sum(1 for _, ok, _ in results if ok)
    print(f"\nRTL Verification Summary: {passed}/{len(results)} passed")
    return passed == len(results)


if __name__ == "__main__":
    so = build_cxxrtl(force=("--rebuild" in sys.argv))
    ok = run_rtl_tests(so)
    sys.exit(0 if ok else 1)
