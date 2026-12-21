// LOOM v2 shared constants, opcodes, config byte map, and bit definitions.
// Normative match with sim/isa.py and sim/loom.py.
`ifndef LOOM_DEFS_VH
`define LOOM_DEFS_VH

// ---- Architecture sizes ----
`define LOOM_NPINS      20
`define LOOM_NVIRTS     4
`define LOOM_NSRCS      24
`define LOOM_OWNER_NONE 3'd7
`define LOOM_ROUTE_NONE 5'd31
`define LOOM_IMEM_WORDS 256
`define LOOM_RING_BYTES 1024
`define LOOM_NRINGS     10
`define LOOM_CAP_RING   4'd8
`define LOOM_SPARE_RING 4'd9

// ---- Opcodes [15:12] ----
`define OP_TX           4'h0
`define OP_RX           4'h1
`define OP_TXI          4'h2
`define OP_WAIT         4'h3
`define OP_SET          4'h4
`define OP_JMP          4'h5
`define OP_LD           4'h6
`define OP_DLY          4'h7
`define OP_CTL          4'h8
`define OP_LDR          4'h9
`define OP_JRX          4'hA
`define OP_ROUTE        4'hB

// ---- CTL sub-ops [11:7] ----
`define CTL_CRCA        5'd0
`define CTL_CRCB        5'd1
`define CTL_FLUSH       5'd2
`define CTL_STAT        5'd3
`define CTL_PROFA       5'd4
`define CTL_PROFB       5'd5
`define CTL_CLKON       5'd6
`define CTL_CLKOFF      5'd7
`define CTL_INCX        5'd8
`define CTL_DECX        5'd9
`define CTL_PUSHX       5'd10
`define CTL_CLRF        5'd11
`define CTL_NRST        5'd12
`define CTL_HALT        5'd13
`define CTL_TXMARK      5'd14
`define CTL_TXREWIND    5'd15
`define CTL_TXCOMMIT    5'd16
`define CTL_TXALIGN     5'd17
`define CTL_RXDROP      5'd18
`define CTL_MOVXY       5'd19
`define CTL_AUTOBAUD    5'd20
`define CTL_LISTEN      5'd21
`define CTL_NOP         5'd31

// ---- ROUTE roles [11:9] ----
`define ROLE_TX         3'd0
`define ROLE_AUX        3'd1
`define ROLE_CLK        3'd2
`define ROLE_RX         3'd3
`define ROLE_SIDE       3'd4

// ---- Fault mask bits ----
`define FMASK_BITERR    0
`define FMASK_SERR      1
`define FMASK_ARBLOST   2
`define FMASK_EDGETO    3
`define FMASK_TIMEOUT   4
`define FMASK_ROUTEERR  5

// ---- Status word bits (16-bit status queue entry) ----
`define STAT_LAST       0
`define STAT_CRCOK      1
`define STAT_ARBLOST    2
`define STAT_BITERR     3
`define STAT_SERR       4
`define STAT_TIMEOUT    5
`define STAT_UNDERRUN   6
`define STAT_MARKER     7
`define STAT_OVERRUN    8
`define STAT_EDGETO     9
`define STAT_ROUTEERR   10

// ---- Host SPI commands ----
`define CMD_CFG_HI      4'h1
`define CMD_IMEM        8'h20
`define CMD_RING        8'h30
`define CMD_RUN_HI      4'h4
`define CMD_STREAM_HI   4'h5
`define CMD_SELRX_HI    4'h6
`define CMD_STATUS_HI   4'h7
`define CMD_ROUTE       8'h80
`define CMD_LISTEN_HI   4'h9
`define CMD_STATS       8'hA0
`define CMD_PEEK        8'hB0

// ---- Per-lane configuration byte map (64 bytes, 0x00..0x3F) ----
// 0x00: tx_pin[4:0]
// 0x01: aux_pin[4:0]
// 0x02: clk_pin[4:0]
// 0x03: rx_pin[4:0]
// 0x04: side_base[4:0]
// 0x05: {side_mode[1:0], clk_mode[1:0], tx_mode[1:0], diff, idle}  (mode: 0=PP, 1=OD, 2=TS)
// 0x06: {msb_first, xorlev, nrzi_toggle, nrzi, clkout, cpol, rx_inv, tx_inv}
// 0x07: {stretch, clksrc_ext, ext_launch_rise, ext_sample_rise, ext_pre, tx_ring_src[2:0]} (tx_ring_src=0..3 own, 4..7 chain)
// 0x08: div_a[7:0]
// 0x09: inc_a[7:0]
// 0x0A: inc_a[15:8]
// 0x0B: div_b[7:0]
// 0x0C: inc_b[7:0]
// 0x0D: inc_b[15:8]
// 0x0E: {width_b[1:0], xen_b, 1'b0, width_a[1:0], xen_a, 1'b0} (width encoding: 0=1b, 1=2b, 2=4b, 3=8b)
// 0x0F: {pr[3:0], ps[3:0]}
// 0x10: {sph[3:0], pf[3:0]}
// 0x11: {sjw[3:0], hold[3:0]}
// 0x12: {pr_en, pf_en, run_mode[1:0], emode[1:0], sedge[1:0]} (run: 0=OFF,1=HARD,2=SOFT,3=EDGE; sedge: b0=rise,b1=fall)
// 0x13: {sync_src[2:0], sdelay[2:0], 2'b0}  (sync_src: 0=RX,1=CLK,2=AUX,3=RX&AUX,4=RX|AUX)
// 0x14: {edge_latch[3:0], thr[3:0]}
// 0x15: {slen[3:0], smode[1:0], 2'b0}       (smode: 0=OFF,1=ONES,2=ZEROS,3=ANY)
// 0x16: {xlen1[3:0], xlen0[3:0]}            (stored as len-1: 0..15 => 1..16)
// 0x17: xpat0[7:0]
// 0x18: xpat0[15:8]
// 0x19: xpat1[7:0]
// 0x1A: xpat1[15:8]
// 0x1B: {4'b0, xsamp[3:0]}
// 0x1C: mpat[7:0]
// 0x1D: mpat[15:8]
// 0x1E: mmask[7:0]
// 0x1F: mmask[15:8]
// 0x20: {pm_val[3:0], pm_mask[3:0]}
// 0x21: fvec[7:0]
// 0x22: {2'b0, fmask[5:0]}
// 0x23: {crc_a_xorout, 3'b0, crc_a_w[3:0]}  (w stored as w-1: 0..15 => 1..16)
// 0x24: crc_a_poly[7:0]
// 0x25: crc_a_poly[15:8]
// 0x26: crc_a_init[7:0]
// 0x27: crc_a_init[15:8]
// 0x28: crc_a_res[7:0]
// 0x29: crc_a_res[15:8]
// 0x2A: {crc_b_xorout, 3'b0, crc_b_w[3:0]}
// 0x2B: crc_b_poly[7:0]
// 0x2C: crc_b_poly[15:8]
// 0x2D: crc_b_init[7:0]
// 0x2E: crc_b_init[15:8]
// 0x2F: crc_b_res[7:0]
// 0x30: crc_b_res[15:8]
// 0x31: tx_ring_chain_en (bit 0) + tx_ring_src[3:0] (bits 4:1)

`endif
