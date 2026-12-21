"""Independent reference algorithms (software, byte/bit oriented) used by the bus models to
cross-check LOOM's hardware LFSR, stuffing and line coding. Nothing here is shared with loom.py."""
import zlib

def crc_reflected(data_bits, width, poly_reflected, init, xorout):
    """Reflected (LSB-first) CRC over a list of bits in transmission order."""
    reg = init
    for b in data_bits:
        if (reg ^ b) & 1: reg = (reg >> 1) ^ poly_reflected
        else: reg >>= 1
    return reg ^ xorout

def crc_msb(data_bits, width, poly, init=0):
    reg = init; top = 1 << (width - 1); mask = (1 << width) - 1
    for b in data_bits:
        fb = (1 if reg & top else 0) ^ b
        reg = (reg << 1) & mask
        if fb: reg ^= poly
    return reg

def usb_crc5(bits11):            # USB CRC5 over 11 bits (LSB-first field order); returns 5-bit value
    return crc_reflected(bits11, 5, 0x14, 0x1F, 0x1F)

def usb_crc16(data):             # over bytes
    bits = [(byte >> i) & 1 for byte in data for i in range(8)]
    return crc_reflected(bits, 16, 0xA001, 0xFFFF, 0xFFFF)

def can_crc15(bits):
    return crc_msb(bits, 15, 0x4599, 0)

def eth_fcs(data):
    return zlib.crc32(bytes(data)) & 0xFFFFFFFF

def lsb_bits(data, nbits=None):
    out = [(b >> i) & 1 for b in data for i in range(8)]
    return out if nbits is None else out[:nbits]

def msb_bits(value, n):
    return [(value >> (n - 1 - i)) & 1 for i in range(n)]

def stuff(bits, mode, n):
    """Return stuffed bit list. mode 'ONES' (insert 0 after n ones) or 'ANY' (complement after n equal)."""
    out = []; run = 0; val = None
    for b in bits:
        out.append(b)
        if mode == "ONES":
            run = run + 1 if b else 0
            if run == n: out.append(0); run = 0
        else:
            if b == val: run += 1
            else: val, run = b, 1
            if run == n:
                s = 1 - b; out.append(s); val, run = s, 1
    return out

def destuff(bits, mode, n):
    out = []; run = 0; val = None; skip = False; errors = 0
    for b in bits:
        if skip:
            if mode == "ONES" and b != 0: errors += 1
            if mode == "ANY" and b == val: errors += 1
            skip = False
            if mode == "ONES": run = 0
            else: val, run = b, 1
            continue
        out.append(b)
        if mode == "ONES":
            run = run + 1 if b else 0
            if run == n: skip = True
        else:
            if b == val: run += 1
            else: val, run = b, 1
            if run == n: skip = True
    return out, errors

def nrzi_encode(bits, start_level):  # USB: 0 -> transition
    lvl = start_level; out = []
    for b in bits:
        if b == 0: lvl ^= 1
        out.append(lvl)
    return out
