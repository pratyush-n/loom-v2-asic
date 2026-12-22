"""
Encode a LOOM v2 model lane configuration (Lane.c dict in sim/loom.py) into the 0x1L CFG byte map
(0x00..0x31) documented in src/loom_defs.vh. Used by the lockstep bench so the RTL and the model
are configured from one source.

encode_lane_cfg(c) -> bytes of length 0x32
"""
ROUTE_NONE = 31
MODE = {"PP": 0, "OD": 1, "TS": 2}
WIDTH = {1: 0, 2: 1, 4: 2, 8: 3}
RUN = {"OFF": 0, "HARD": 1, "SOFT": 2, "EDGE": 3}
EMODE = {"SAMPLE": 0, "INTERVAL": 1, "CAPTURE": 2}
SEDGE = {"rise": 1, "fall": 2, "both": 3}
SYNC_SRC = {"RX": 0, "CLK": 1, "AUX": 2, "RX&AUX": 3, "RX|AUX": 4}
SMODE = {"OFF": 0, "ONES": 1, "ZEROS": 2, "ANY": 3}
NCFG = 0x32


def _pin(v):
    return ROUTE_NONE if v is None else v & 0x1F


def encode_lane_cfg(c):
    b = [0] * NCFG
    b[0x00] = _pin(c["tx_pin"])
    b[0x01] = _pin(c["aux_pin"])
    b[0x02] = _pin(c["clk_pin"])
    b[0x03] = _pin(c["rx_pin"])
    b[0x04] = _pin(c["side_base"])
    b[0x05] = (MODE[c["side_mode"]] << 6) | (MODE[c["clk_mode"]] << 4) | (MODE[c["tx_mode"]] << 2) \
        | ((c["diff"] & 1) << 1) | (c["idle"] & 1)
    b[0x06] = ((c["msb_first"] & 1) << 7) | ((c["xorlev"] & 1) << 6) | ((c["nrzi_toggle"] & 1) << 5) \
        | ((c["nrzi"] & 1) << 4) | ((c["clkout"] & 1) << 3) | ((c["cpol"] & 1) << 2) \
        | ((c["rx_inv"] & 1) << 1) | (c["tx_inv"] & 1)
    b[0x07] = ((c["stretch"] & 1) << 7) | ((c["clksrc"] == "EXT") << 6) | ((c["ext_launch"] == "rise") << 5) \
        | ((c["ext_sample"] == "rise") << 4) | ((c["ext_pre"] & 1) << 3)
    b[0x08] = c["div"] & 0xFF
    b[0x09], b[0x0A] = c["inc"] & 0xFF, (c["inc"] >> 8) & 0xFF
    b[0x0B] = c["divb"] & 0xFF
    b[0x0C], b[0x0D] = c["incb"] & 0xFF, (c["incb"] >> 8) & 0xFF
    b[0x0E] = (WIDTH[c["widthb"]] << 6) | ((c["xenb"] & 1) << 5) | (WIDTH[c["width"]] << 2) | ((c["xen"] & 1) << 1)
    pr = c["pr"] if c["pr"] is not None else 0
    pf = c["pf"] if c["pf"] is not None else 0
    b[0x0F] = ((pr & 0xF) << 4) | (c["ps"] & 0xF)
    b[0x10] = ((c["sph"] & 0xF) << 4) | (pf & 0xF)
    b[0x11] = ((c["sjw"] & 0xF) << 4) | (c["hold"] & 0xF)
    b[0x12] = ((c["pr"] is not None) << 7) | ((c["pf"] is not None) << 6) | (RUN[c["run"]] << 4) \
        | (EMODE[c["emode"]] << 2) | SEDGE[c["sync_edge"]]
    b[0x13] = (SYNC_SRC[c["sync_src"]] << 5) | ((c["sdelay"] & 7) << 2)
    b[0x14] = ((c["edge_latch"] & 0xF) << 4) | (c["thr"] & 0xF)
    b[0x15] = ((c["slen"] & 0xF) << 4) | (SMODE[c["smode"]] << 2)
    b[0x16] = (((c["xlen1"] - 1) & 0xF) << 4) | ((c["xlen0"] - 1) & 0xF)
    b[0x17], b[0x18] = c["xpat0"] & 0xFF, (c["xpat0"] >> 8) & 0xFF
    b[0x19], b[0x1A] = c["xpat1"] & 0xFF, (c["xpat1"] >> 8) & 0xFF
    b[0x1B] = c["xsamp"] & 0xF
    b[0x1C], b[0x1D] = c["mpat"] & 0xFF, (c["mpat"] >> 8) & 0xFF
    b[0x1E], b[0x1F] = c["mmask"] & 0xFF, (c["mmask"] >> 8) & 0xFF
    b[0x20] = ((c["pm_val"] & 0xF) << 4) | (c["pm_mask"] & 0xF)
    b[0x21] = c["fvec"] & 0xFF
    b[0x22] = c["fmask"] & 0x3F
    for base, crc in ((0x23, c["crc"][0]), (0x2A, c["crc"][1])):
        b[base] = ((1 if crc["xorout"] else 0) << 7) | ((crc["w"] - 1) & 0xF)
        b[base + 1], b[base + 2] = crc["poly"] & 0xFF, (crc["poly"] >> 8) & 0xFF
        b[base + 3], b[base + 4] = crc["init"] & 0xFF, (crc["init"] >> 8) & 0xFF
        b[base + 5], b[base + 6] = crc["res"] & 0xFF, (crc["res"] >> 8) & 0xFF
    src = c["tx_ring_src"]
    b[0x31] = 0 if src is None else (((src & 0xF) << 1) | 1)
    return bytes(b)
