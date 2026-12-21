"""
LOOM v2 ISA: 16-bit instructions, two-pass assembler, disassembler.

Changes from v1 (per LOOM v2 architecture draft):
  - PC widened from 6 bits to 8 bits (256-word instruction SRAM).
  - Op 5 JMP:  [11:4] addr (8 bits), [3:0] cond (4 bits)  (reaches all 256 words).
  - Op A JRX:  [11:6] addr (6 bits within current 64-word page); assembler rejects cross-page targets.
  - Op B ROUTE: [11:9] role (3 bits), [8:4] src (5 bits), [3:0] 0000 (runtime rewiring at chip boundary).
  - Op 8 CTL:  adds AUTOBAUD (20) and LISTEN (21).
  - Op 1 RXU MATCH (mode 1) removed in LOOM-lite; assembler rejects RXU MATCH.

Instruction formats:
  op  [15:12]
  0 TX    [11:7] n-1 (1..32) [6:5] src 0=FIFO 1=CRC 2=ZEROS 3=ONES [4]C [3]S [2]R [1]A [0]L
  1 RX    [11:7] n-1         [6:5] mode 0=count 2=until PINMATCH 3=until EDGE-timeout (1 removed)
                             [4]C [3]S [2]W [1]D [0]L
  2 TXI   [11:9] n-1 (1..8)  [8:1] imm8, sent LSB first    [0]S
  3 WAIT  [11:8] cond        [7:0] arg
  4 SET   [11:8] mask        [7:4] value  [3:2] mode 0=DRV 1=REL 2=STG 3=BND [1:0] group 0=SIDE 1=DATA 2=IRQ
  5 JMP   [11:4] addr8       [3:0] cond
  6 LD    [11:10] dst 0=X 1=Y 2=T 3=T64  [9:0] imm10
  7 DLY   [11:0] n chips (0 means 4096)
  8 CTL   [11:7] sub         [6:0] arg
  9 LDR   [11:10] dst 0=X 1=Y 2=T 3=T64  [9:8] src 0=RXBITS 1=TXBYTE 2=TXWORD  [7:5] k-1  [4:3] xform 0=none 1=CLAMP8 2=FDDLC 3=M1
  A JRX   [11:6] addr6 (page-local)  [5] 1=NE  [4] 1=high nibble  [3:0] imm4
  B ROUTE [11:9] role (0=TX,1=AUX,2=CLK,3=RX,4=SIDE) [8:4] src (0..19=P0..19, 20..23=V0..3, 31=NONE) [3:0] 0
  C-F reserved
"""
import re

IMEM_SIZE = 256
PAGE_SIZE = 64

OPS = dict(TX=0, RX=1, TXI=2, WAIT=3, SET=4, JMP=5, LD=6, DLY=7, CTL=8, LDR=9, JRX=10, ROUTE=11)
TX_SRC = dict(FIFO=0, CRC=1, ZEROS=2, ONES=3)
RX_MODE = dict(COUNT=0, PIN=2, EDGE=3)  # MATCH (1) removed in LOOM-lite v2
WAIT_COND = dict(PINHI=0, PINLO=1, RISE=2, FALL=3, MATCH=4, TIMER=5, TXAVAIL=6, IRQ=7, PINMATCH=8, IRQCLR=9)
JMP_COND = dict(
    ALWAYS=0, XZ=1, XDEC=2, YDEC=3, LAST0=4, LAST1=5, CRCOK=6, CRCBAD=7,
    ARBLOST=8, TIMEOUT=9, BITERR=10, SERR=11, TXEMPTY=12, TXNE=13, IRQ0=14, XNZ=15,
)
CTL_SUB = dict(
    CRCA=0, CRCB=1, FLUSH=2, STAT=3, PROFA=4, PROFB=5, CLKON=6, CLKOFF=7,
    INCX=8, DECX=9, PUSHX=10, CLRF=11, NRST=12, HALT=13,
    TXMARK=14, TXREWIND=15, TXCOMMIT=16, TXALIGN=17, RXDROP=18, MOVXY=19,
    AUTOBAUD=20, LISTEN=21, NOP=31,
)
SET_MODE = dict(DRV=0, REL=1, STG=2, BND=3)
SET_PINS = {
    "S0": (0, 0), "S1": (0, 1), "S2": (0, 2), "S3": (0, 3),
    "TX": (1, 0), "CLK": (1, 1), "AUX": (1, 2),
    "IRQ0": (2, 0), "IRQ1": (2, 1), "IRQ2": (2, 2), "IRQ3": (2, 3),
}
LD_DST = dict(X=0, Y=1, T=2, T64=3)
LDR_XFORM = dict(NONE=0, CLAMP8=1, FDDLC=2, M1=3)

ROUTE_ROLE = dict(TX=0, AUX=1, CLK=2, RX=3, SIDE=4)
ROUTE_NONE = 31

# Fault mask bits (for lane config fmask)
FMASK_BITERR = 1 << 0
FMASK_SERR = 1 << 1
FMASK_ARBLOST = 1 << 2
FMASK_EDGETO = 1 << 3
FMASK_TIMEOUT = 1 << 4
FMASK_ROUTEERR = 1 << 5


class AsmError(Exception):
    pass


def _num(s):
    s = s.strip().replace("_", "")
    return int(s, 0)


def parse_route_src(tok):
    u = tok.upper()
    if u in ("NONE", "OFF", "-"):
        return ROUTE_NONE
    if u.startswith("P") and u[1:].isdigit():
        v = int(u[1:])
        if not 0 <= v <= 19:
            raise AsmError(f"pin {tok} out of range P0..P19")
        return v
    if u.startswith("V") and u[1:].isdigit():
        v = int(u[1:])
        if not 0 <= v <= 3:
            raise AsmError(f"internal link {tok} out of range V0..V3")
        return 20 + v
    v = _num(tok)
    if not (0 <= v <= 23 or v == ROUTE_NONE):
        raise AsmError(f"route source {tok} out of range")
    return v


def assemble(src, origin=0):
    """Two-pass assembler for LOOM v2. Returns (words, listing, labels)."""
    if not 0 <= origin < IMEM_SIZE:
        raise AsmError(f"origin {origin} out of range 0..{IMEM_SIZE - 1}")
    lines = []
    for ln, raw in enumerate(src.splitlines(), 1):
        line = raw.split(";")[0].strip()
        if not line:
            continue
        while True:
            m = re.match(r"^([A-Za-z_][\w]*):\s*(.*)$", line)
            if not m:
                break
            lines.append((ln, m.group(1) + ":", raw))
            line = m.group(2).strip()
        if line:
            lines.append((ln, line, raw))
    labels, pc = {}, origin
    for ln, line, raw in lines:
        if line.endswith(":"):
            labels[line[:-1]] = pc
        else:
            pc += 1
    if pc > IMEM_SIZE:
        raise AsmError(f"program ends at {pc}; store holds {IMEM_SIZE} words")
    words, listing, pc = [], [], origin
    for ln, line, raw in lines:
        if line.endswith(":"):
            listing.append(f"{'':10s}{line}")
            continue
        try:
            w = encode(line, labels, pc=pc)
        except AsmError as e:
            raise AsmError(f"line {ln}: {e}: {raw.strip()}")
        except Exception as e:
            raise AsmError(f"line {ln}: {type(e).__name__} {e}: {raw.strip()}")
        words.append(w)
        listing.append(f"{pc:03d}: {w:04X}    {line}")
        pc += 1
    return words, "\n".join(listing), labels


def _encode_autobaud_arg(args, up):
    """
    CTL AUTOBAUD syntax:
      AUTOBAUD ch, profile[, mode[, M]]
      AUTOBAUD ch, mode, profile[, M]
    arg[0]=ch (0/1), arg[1]=profile (0=A/1=B), arg[2]=mode (0=SHORT/1=SYNC), arg[6:3]=M (0..15)
    """
    ch = _num(args[0]) & 1
    prof = 0
    mode = 0
    m_val = 0
    rest = up[1:]
    idx = 0
    if idx < len(rest):
        if rest[idx] in ("A", "PROFA", "0"):
            prof = 0; idx += 1
        elif rest[idx] in ("B", "PROFB", "1"):
            prof = 1; idx += 1
        elif rest[idx] in ("SHORT", "PULSE"):
            mode = 0; idx += 1
            if idx < len(rest):
                prof = 1 if rest[idx] in ("B", "PROFB", "1") else 0; idx += 1
        elif rest[idx] == "SYNC":
            mode = 1; idx += 1
            if idx < len(rest):
                prof = 1 if rest[idx] in ("B", "PROFB", "1") else 0; idx += 1
    if idx < len(rest):
        if rest[idx] in ("SHORT", "PULSE"):
            mode = 0; idx += 1
        elif rest[idx] == "SYNC":
            mode = 1; idx += 1
    if idx < len(rest):
        m_val = _num(args[1 + idx]) & 0xF
    return (m_val << 3) | (mode << 2) | (prof << 1) | ch


def _encode_listen_arg(args, up):
    """
    CTL LISTEN syntax:
      LISTEN ch, START|STOP[, CLR]
    arg[0]=ch (0/1), arg[1]=en (1=START, 0=STOP), arg[2]=clr
    """
    ch = _num(args[0]) & 1
    en = 1
    clr = 0
    if len(up) > 1:
        if up[1] in ("STOP", "OFF", "0"):
            en = 0
        elif up[1] in ("START", "ON", "1"):
            en = 1
        else:
            en = _num(args[1]) & 1
    if len(up) > 2 and up[2] in ("CLR", "CLEAR", "1"):
        clr = 1
    return (clr << 2) | (en << 1) | ch


def encode(line, labels, pc=0):
    toks = [t for t in re.split(r"[,\s]+", line.strip()) if t]
    m = toks[0].upper()
    args = toks[1:]
    up = [a.upper() for a in args]

    def flags(allowed):
        f = {k: 0 for k in allowed}
        for a in up:
            if a in f:
                f[a] = 1
        return f

    def label(a):
        if a in labels:
            return labels[a]
        return _num(a)

    # Support explicit "CTL <subop> [args...]" form as well as bare subop mnemonics
    if m == "CTL":
        if not args:
            raise AsmError("CTL requires a sub-operation")
        m = up[0]
        args = args[1:]
        up = up[1:]
        if m not in CTL_SUB:
            raise AsmError(f"unknown CTL sub-op {m}")

    if m in CTL_SUB:
        if m == "AUTOBAUD" and args:
            arg = _encode_autobaud_arg(args, up)
        elif m == "LISTEN" and args:
            arg = _encode_listen_arg(args, up)
        else:
            arg = _num(args[0]) if args else 0
        return (8 << 12) | (CTL_SUB[m] << 7) | (arg & 0x7F)

    if m == "TX":
        n = _num(args[0])
        src = TX_SRC[up[1]] if len(up) > 1 and up[1] in TX_SRC else 0
        f = flags("CSRAL")
        if not 1 <= n <= 32:
            raise AsmError("TX n out of range (1..32)")
        return (0 << 12) | ((n - 1) << 7) | (src << 5) | (f["C"] << 4) | (f["S"] << 3) | (f["R"] << 2) | (f["A"] << 1) | f["L"]

    if m in ("RX", "RXU"):
        if m == "RX":
            n = _num(args[0]); mode = 0
        else:
            if up[0] == "MATCH":
                raise AsmError("RXU MATCH was removed in LOOM v2 (LOOM-lite)")
            if up[0] not in RX_MODE:
                raise AsmError(f"unknown RXU mode {up[0]}")
            n = 1; mode = RX_MODE[up[0]]
        f = flags("CSWDL")
        if not 1 <= n <= 32:
            raise AsmError("RX n out of range (1..32)")
        return (1 << 12) | ((n - 1) << 7) | (mode << 5) | (f["C"] << 4) | (f["S"] << 3) | (f["W"] << 2) | (f["D"] << 1) | f["L"]

    if m == "TXI":
        n = _num(args[0]); imm = _num(args[1]); s = 1 if "S" in up[2:] else 0
        if not 1 <= n <= 8:
            raise AsmError("TXI n out of range (1..8)")
        return (2 << 12) | ((n - 1) << 9) | ((imm & 0xFF) << 1) | s

    if m == "WAIT":
        c = WAIT_COND[up[0]]
        arg = 0
        if len(args) > 1:
            if up[1] == "CLR":
                arg = 1
            elif up[0] in ("PINHI", "PINLO", "RISE", "FALL"):
                arg = parse_route_src(args[1])
            else:
                arg = _num(args[1])
        return (3 << 12) | (c << 8) | (arg & 0xFF)

    if m == "SET":
        mode = SET_MODE[up[0]]
        group, mask, val = None, 0, 0
        for a in up[1:]:
            name, _, v = a.partition("=")
            g, b = SET_PINS[name]
            if group is None:
                group = g
            if g != group:
                raise AsmError("SET mixes pin groups")
            mask |= 1 << b
            if v and int(v):
                val |= 1 << b
        return (4 << 12) | (mask << 8) | (val << 4) | (mode << 2) | group

    if m == "JMP":
        if len(args) == 1:
            c, tgt = 0, args[0]
        else:
            c, tgt = JMP_COND[up[0]], args[1]
        a = label(tgt)
        if not 0 <= a < IMEM_SIZE:
            raise AsmError(f"JMP target {a} out of 8-bit range")
        return (5 << 12) | ((a & 0xFF) << 4) | (c & 0xF)

    if m == "LD":
        return (6 << 12) | (LD_DST[up[0]] << 10) | (_num(args[1]) & 0x3FF)

    if m == "DLY":
        n = _num(args[0])
        if not 1 <= n <= 4096:
            raise AsmError("DLY out of range (1..4096)")
        return (7 << 12) | (n & 0xFFF)

    if m == "LDR":
        dst = LD_DST[up[0]]
        if up[1] in ("TXBYTE", "TXWORD"):
            return (9 << 12) | (dst << 10) | ((1 if up[1] == "TXBYTE" else 2) << 8)
        k = _num(args[2]); xf = LDR_XFORM[up[3]] if len(up) > 3 else 0
        return (9 << 12) | (dst << 10) | (0 << 8) | ((k - 1) << 5) | (xf << 3)

    if m == "JRX":
        ne = 1 if up[0] == "NE" else 0
        hi = 1 if up[1] == "HI" else 0
        imm = _num(args[2]); a = label(args[3])
        if not 0 <= a < IMEM_SIZE:
            raise AsmError(f"JRX target {a} out of range")
        if (a >> 6) != (pc >> 6):
            raise AsmError(f"JRX target {a} (page {a >> 6}) is not in current 64-word page {pc >> 6}")
        return (10 << 12) | ((a & 63) << 6) | (ne << 5) | (hi << 4) | (imm & 15)

    if m == "ROUTE":
        if len(args) != 2:
            raise AsmError("ROUTE expects: ROUTE role, src")
        if up[0] not in ROUTE_ROLE:
            raise AsmError(f"unknown ROUTE role {up[0]}")
        role = ROUTE_ROLE[up[0]]
        src = parse_route_src(args[1])
        return (11 << 12) | ((role & 7) << 9) | ((src & 31) << 4)

    raise AsmError(f"unknown mnemonic {m}")


def decode(w):
    op = (w >> 12) & 0xF
    d = dict(op=op, w=w)
    if op in (0, 1):
        d.update(
            n=((w >> 7) & 31) + 1, sel=(w >> 5) & 3,
            C=(w >> 4) & 1, S=(w >> 3) & 1, f2=(w >> 2) & 1, f1=(w >> 1) & 1, L=w & 1,
        )
    elif op == 2:
        d.update(n=((w >> 9) & 7) + 1, imm=(w >> 1) & 0xFF, S=w & 1)
    elif op == 3:
        d.update(cond=(w >> 8) & 15, arg=w & 0xFF)
    elif op == 4:
        d.update(mask=(w >> 8) & 15, val=(w >> 4) & 15, mode=(w >> 2) & 3, group=w & 3)
    elif op == 5:
        d.update(addr=(w >> 4) & 0xFF, cond=w & 0xF)
    elif op == 6:
        d.update(dst=(w >> 10) & 3, imm=w & 0x3FF)
    elif op == 7:
        d.update(n=(w & 0xFFF) or 4096)
    elif op == 8:
        d.update(sub=(w >> 7) & 31, arg=w & 0x7F)
    elif op == 9:
        d.update(dst=(w >> 10) & 3, src=(w >> 8) & 3, k=((w >> 5) & 7) + 1, xf=(w >> 3) & 3)
    elif op == 10:
        d.update(addr=(w >> 6) & 63, ne=(w >> 5) & 1, hi=(w >> 4) & 1, imm=w & 15)
    elif op == 11:
        d.update(role=(w >> 9) & 7, src=(w >> 4) & 31)
    return d
