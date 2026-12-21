// Block 3: LOOM v2 Configuration and Status Registers, including Per-Lane 2-Entry Status Queues.
// - Per-lane configuration byte bank (0x00..0x31), written by host 0x1L CFG (auto-increment).
// - Accepts runtime ROUTE role updates (on chip boundary) and Listener auto-baud profile writebacks.
// - Per-lane 2-entry status queue in flops: each entry holds {status16[15:0], rx_pos[9:0]}.
// - Global registers: hirq_en (0x1F CFG addr 0), selrx (0x6r SELRX), shared irq[3:0].
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module cfg_regs #(
    parameter NLANES = 4
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Host CFG writes (0x1L: L=0..3 lane, L=15 global)
    input  wire                    cfg_we,
    input  wire [3:0]              cfg_lane,
    input  wire [5:0]              cfg_addr,
    input  wire [7:0]              cfg_data,

    // Host SELRX command (0x6r)
    input  wire                    selrx_we,
    input  wire [3:0]              selrx_val,
    output reg  [3:0]              selrx_q,
    output reg                     hirq_en_q,

    // Shared 4-bit inter-lane IRQ flags (set/cleared by lane SET DRV/REL IRQ)
    input  wire [NLANES*4-1:0]     lane_irq_mask,
    input  wire [NLANES*4-1:0]     lane_irq_val,
    output reg  [3:0]              irq_q,

    // Runtime ROUTE role update from lanes (applied at chip boundary after owner check)
    input  wire [NLANES-1:0]       lane_route_we,
    input  wire [NLANES*3-1:0]     lane_route_role,
    input  wire [NLANES*5-1:0]     lane_route_src,

    // Auto-baud writeback from listener
    input  wire                    ab_done,
    input  wire [1:0]              ab_done_lane,
    input  wire                    ab_done_prof,
    input  wire [7:0]              ab_res_div,
    input  wire [15:0]             ab_res_inc,

    // Per-lane 2-entry status queue push (from lane CTL STAT) and pop (from host 0x7x STATUS)
    input  wire [NLANES-1:0]       stat_push,
    input  wire [NLANES*16-1:0]    stat_push_word,
    input  wire [NLANES*10-1:0]    stat_push_pos,
    output wire [NLANES-1:0]       stat_push_ovf,

    input  wire [NLANES-1:0]       stat_pop,
    output wire [NLANES*2-1:0]     stat_count,
    output wire [NLANES*16-1:0]    stat_head_word,
    output wire [NLANES*10-1:0]    stat_head_pos,
    output wire                    any_stat_nonempty,

    // Flattened per-lane configuration outputs
    output wire [NLANES*5-1:0]     tx_pin,
    output wire [NLANES*5-1:0]     aux_pin,
    output wire [NLANES*5-1:0]     clk_pin,
    output wire [NLANES*5-1:0]     rx_pin,
    output wire [NLANES*5-1:0]     side_base,
    output wire [NLANES*2-1:0]     tx_mode,
    output wire [NLANES*2-1:0]     clk_mode,
    output wire [NLANES*2-1:0]     side_mode,
    output wire [NLANES-1:0]       idle_lvl,
    output wire [NLANES-1:0]       diff_en,
    output wire [NLANES-1:0]       tx_inv,
    output wire [NLANES-1:0]       rx_inv,
    output wire [NLANES-1:0]       cpol,
    output wire [NLANES-1:0]       clkout,
    output wire [NLANES-1:0]       nrzi_en,
    output wire [NLANES-1:0]       nrzi_toggle,
    output wire [NLANES-1:0]       xorlev,
    output wire [NLANES-1:0]       msb_first,
    output wire [NLANES-1:0]       stretch_en,
    output wire [NLANES-1:0]       clksrc_ext,
    output wire [NLANES-1:0]       ext_launch_rise,
    output wire [NLANES-1:0]       ext_sample_rise,
    output wire [NLANES-1:0]       ext_pre,
    output wire [NLANES-1:0]       chain_en,
    output wire [NLANES*4-1:0]     tx_ring_src,
    output wire [NLANES*8-1:0]     div_a,
    output wire [NLANES*16-1:0]    inc_a,
    output wire [NLANES*8-1:0]     div_b,
    output wire [NLANES*16-1:0]    inc_b,
    output wire [NLANES-1:0]       xen_a,
    output wire [NLANES-1:0]       xen_b,
    output wire [NLANES*2-1:0]     width_a,
    output wire [NLANES*2-1:0]     width_b,
    output wire [NLANES*4-1:0]     ps,
    output wire [NLANES*4-1:0]     pr,
    output wire [NLANES*4-1:0]     pf,
    output wire [NLANES-1:0]       pr_en,
    output wire [NLANES-1:0]       pf_en,
    output wire [NLANES*4-1:0]     sph,
    output wire [NLANES*4-1:0]     hold,
    output wire [NLANES*4-1:0]     sjw,
    output wire [NLANES*4-1:0]     thr,
    output wire [NLANES*4-1:0]     edge_latch,
    output wire [NLANES*2-1:0]     run_mode,
    output wire [NLANES*2-1:0]     emode,
    output wire [NLANES*2-1:0]     sedge,
    output wire [NLANES*3-1:0]     sync_src,
    output wire [NLANES*3-1:0]     sdelay,
    output wire [NLANES*2-1:0]     smode,
    output wire [NLANES*4-1:0]     slen,
    output wire [NLANES*4-1:0]     xlen0,
    output wire [NLANES*4-1:0]     xlen1,
    output wire [NLANES*16-1:0]    xpat0,
    output wire [NLANES*16-1:0]    xpat1,
    output wire [NLANES*4-1:0]     xsamp,
    output wire [NLANES*16-1:0]    mpat,
    output wire [NLANES*16-1:0]    mmask,
    output wire [NLANES*4-1:0]     pm_mask,
    output wire [NLANES*4-1:0]     pm_val,
    output wire [NLANES*8-1:0]     fvec,
    output wire [NLANES*6-1:0]     fmask,
    output wire [NLANES*4-1:0]     crc_wa,
    output wire [NLANES*16-1:0]    crc_pa,
    output wire [NLANES*16-1:0]    crc_ia,
    output wire [NLANES*16-1:0]    crc_ra,
    output wire [NLANES-1:0]       crc_xa,
    output wire [NLANES*4-1:0]     crc_wb,
    output wire [NLANES*16-1:0]    crc_pb,
    output wire [NLANES*16-1:0]    crc_ib,
    output wire [NLANES*16-1:0]    crc_rb,
    output wire [NLANES-1:0]       crc_xb
);
    // Per-lane config register arrays
    reg [4:0]  r_tx_pin     [0:NLANES-1];
    reg [4:0]  r_aux_pin    [0:NLANES-1];
    reg [4:0]  r_clk_pin    [0:NLANES-1];
    reg [4:0]  r_rx_pin     [0:NLANES-1];
    reg [4:0]  r_side_base  [0:NLANES-1];
    wire [NLANES*8-1:0] r_mode0_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_mode1_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_mode2_w; // latch-backed (loom_cfg_latch)
    reg [7:0]  r_div_a      [0:NLANES-1];
    reg [15:0] r_inc_a      [0:NLANES-1];
    reg [7:0]  r_div_b      [0:NLANES-1];
    reg [15:0] r_inc_b      [0:NLANES-1];
    wire [NLANES*8-1:0] r_prof_misc_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_pts0_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_pts1_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_pts2_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_sync0_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_sync1_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_sync2_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_stuff_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_xlen_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_xpat0_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_xpat1_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*4-1:0] r_xsamp_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_mpat_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_mmask_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_pm_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*8-1:0] r_fvec_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*6-1:0] r_fmask_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*5-1:0] r_crc_awx_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_crc_pa_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_crc_ia_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_crc_ra_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*5-1:0] r_crc_bwx_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_crc_pb_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_crc_ib_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*16-1:0] r_crc_rb_w; // latch-backed (loom_cfg_latch)
    wire [NLANES*5-1:0] r_chain_w; // latch-backed (loom_cfg_latch)

    // Per-lane 2-entry status queues in flops
    reg [15:0] sq_w0   [0:NLANES-1];
    reg [9:0]  sq_p0   [0:NLANES-1];
    reg [15:0] sq_w1   [0:NLANES-1];
    reg [9:0]  sq_p1   [0:NLANES-1];
    reg [1:0]  sq_cnt  [0:NLANES-1];
    reg [NLANES-1:0] sq_ovf;

    assign stat_push_ovf = sq_ovf;

    integer ic, b, i;
    reg [3:0] irq_nxt;
    always @* begin
        irq_nxt = irq_q;
        for (ic = 0; ic < NLANES; ic = ic + 1) begin
            for (b = 0; b < 4; b = b + 1) begin
                if (lane_irq_mask[ic*4 + b])
                    irq_nxt[b] = lane_irq_val[ic*4 + b];
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            selrx_q   <= 4'd0;
            hirq_en_q <= 1'b0;
            irq_q     <= 4'd0;
            sq_ovf    <= {NLANES{1'b0}};
            for (i = 0; i < NLANES; i = i + 1) begin
                r_tx_pin[i]    <= `LOOM_ROUTE_NONE;
                r_aux_pin[i]   <= `LOOM_ROUTE_NONE;
                r_clk_pin[i]   <= `LOOM_ROUTE_NONE;
                r_rx_pin[i]    <= `LOOM_ROUTE_NONE;
                r_side_base[i] <= `LOOM_ROUTE_NONE;
                r_div_a[i]     <= 8'd0;
                r_inc_a[i]     <= 16'd4096;
                r_div_b[i]     <= 8'd0;
                r_inc_b[i]     <= 16'd4096;
                sq_w0[i]       <= 16'd0;
                sq_p0[i]       <= 10'd0;
                sq_w1[i]       <= 16'd0;
                sq_p1[i]       <= 10'd0;
                sq_cnt[i]      <= 2'd0;
            end
        end else begin
            irq_q  <= irq_nxt;
            sq_ovf <= {NLANES{1'b0}};

            if (selrx_we)
                selrx_q <= selrx_val;

            // Host CFG writes
            if (cfg_we) begin
                if (cfg_lane == 4'hF) begin
                    if (cfg_addr == 6'h00)
                        hirq_en_q <= cfg_data[0];
                end else if (cfg_lane < NLANES[3:0]) begin
                    case (cfg_addr)
                        6'h00: r_tx_pin[cfg_lane]     <= cfg_data[4:0];
                        6'h01: r_aux_pin[cfg_lane]    <= cfg_data[4:0];
                        6'h02: r_clk_pin[cfg_lane]    <= cfg_data[4:0];
                        6'h03: r_rx_pin[cfg_lane]     <= cfg_data[4:0];
                        6'h04: r_side_base[cfg_lane]  <= cfg_data[4:0];
                        6'h08: r_div_a[cfg_lane]      <= cfg_data;
                        6'h09: r_inc_a[cfg_lane][7:0] <= cfg_data;
                        6'h0A: r_inc_a[cfg_lane][15:8]<= cfg_data;
                        6'h0B: r_div_b[cfg_lane]      <= cfg_data;
                        6'h0C: r_inc_b[cfg_lane][7:0] <= cfg_data;
                        6'h0D: r_inc_b[cfg_lane][15:8]<= cfg_data;
                        default: ;
                    endcase
                end
            end

            // Auto-baud writeback from listener
            if (ab_done && ({2'b00, ab_done_lane} < NLANES[3:0])) begin
                if (!ab_done_prof) begin
                    r_div_a[ab_done_lane] <= ab_res_div;
                    r_inc_a[ab_done_lane] <= ab_res_inc;
                end else begin
                    r_div_b[ab_done_lane] <= ab_res_div;
                    r_inc_b[ab_done_lane] <= ab_res_inc;
                end
            end

            // Runtime ROUTE role updates & 2-entry status queues
            for (i = 0; i < NLANES; i = i + 1) begin
                if (lane_route_we[i]) begin
                    case (lane_route_role[i*3 +: 3])
                        `ROLE_TX:   r_tx_pin[i]    <= lane_route_src[i*5 +: 5];
                        `ROLE_AUX:  r_aux_pin[i]   <= lane_route_src[i*5 +: 5];
                        `ROLE_CLK:  r_clk_pin[i]   <= lane_route_src[i*5 +: 5];
                        `ROLE_RX:   r_rx_pin[i]    <= lane_route_src[i*5 +: 5];
                        `ROLE_SIDE: r_side_base[i] <= lane_route_src[i*5 +: 5];
                        default: ;
                    endcase
                end

                // 2-entry status queue push/pop
                if (stat_push[i] && stat_pop[i]) begin
                    if (sq_cnt[i] == 2'd1) begin
                        sq_w0[i]  <= stat_push_word[i*16 +: 16];
                        sq_p0[i]  <= stat_push_pos[i*10 +: 10];
                        sq_cnt[i] <= 2'd1;
                    end else if (sq_cnt[i] == 2'd2) begin
                        sq_w0[i]  <= sq_w1[i];
                        sq_p0[i]  <= sq_p1[i];
                        sq_w1[i]  <= stat_push_word[i*16 +: 16];
                        sq_p1[i]  <= stat_push_pos[i*10 +: 10];
                        sq_cnt[i] <= 2'd2;
                    end else begin
                        sq_w0[i]  <= stat_push_word[i*16 +: 16];
                        sq_p0[i]  <= stat_push_pos[i*10 +: 10];
                        sq_cnt[i] <= 2'd1;
                    end
                end else if (stat_push[i]) begin
                    if (sq_cnt[i] == 2'd0) begin
                        sq_w0[i]  <= stat_push_word[i*16 +: 16];
                        sq_p0[i]  <= stat_push_pos[i*10 +: 10];
                        sq_cnt[i] <= 2'd1;
                    end else if (sq_cnt[i] == 2'd1) begin
                        sq_w1[i]  <= stat_push_word[i*16 +: 16];
                        sq_p1[i]  <= stat_push_pos[i*10 +: 10];
                        sq_cnt[i] <= 2'd2;
                    end else begin
                        sq_ovf[i] <= 1'b1;
                    end
                end else if (stat_pop[i]) begin
                    if (sq_cnt[i] == 2'd2) begin
                        sq_w0[i]  <= sq_w1[i];
                        sq_p0[i]  <= sq_p1[i];
                        sq_cnt[i] <= 2'd1;
                    end else if (sq_cnt[i] == 2'd1) begin
                        sq_cnt[i] <= 2'd0;
                    end
                end
            end
        end
    end

    wire [NLANES-1:0] sq_ne;
    assign any_stat_nonempty = |sq_ne;


    // ---- Latch-backed lane configuration (21 Dec 2026, area) ----
    // Host-only config bytes are stored in reset latches (sg13cmos5l_dlhrq_1, 27 um^2) instead of
    // enable flops (~67 um^2 incl. mux). Fields also written at run time (pins by ROUTE, div/inc
    // by AUTOBAUD) and the status queues stay in flops.
    // Write protocol, glitch-free by construction:
    //   edge 1: wr_lane_q/wr_addr_q/wr_data_q <= host write, lat_pend_q <= 1
    //   edge 2: lat_gate_q <= 1 -> exactly one latch byte opens (decode inputs already stable)
    //   edge 3: lat_gate_q <= 0 -> latch closes while D and decode are still stable
    // A new latch write is not accepted while one is in flight (host SPI bytes are >= 32 cycles
    // apart, so this never drops a write in practice). The value is visible one cycle later than a
    // flop write would be; config is written while lanes are halted.
    reg       lat_pend_q, lat_gate_q;
    reg [1:0] wr_lane_q;
    reg [5:0] wr_addr_q;
    reg [7:0] wr_data_q;
    wire      lat_addr = (cfg_addr == 6'h05) || (cfg_addr == 6'h06) || (cfg_addr == 6'h07) || ((cfg_addr >= 6'h0E) && (cfg_addr <= 6'h31));
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lat_pend_q <= 1'b0;
            lat_gate_q <= 1'b0;
            wr_lane_q  <= 2'd0;
            wr_addr_q  <= 6'd0;
            wr_data_q  <= 8'd0;
        end else begin
            lat_gate_q <= lat_pend_q;
            lat_pend_q <= 1'b0;
            if (cfg_we && (cfg_lane < NLANES[3:0]) && lat_addr && !lat_pend_q && !lat_gate_q) begin
                wr_lane_q  <= cfg_lane[1:0];
                wr_addr_q  <= cfg_addr;
                wr_data_q  <= cfg_data;
                lat_pend_q <= 1'b1;
            end
        end
    end

    genvar gl;
    generate
        for (gl = 0; gl < NLANES; gl = gl + 1) begin : gen_cfg_lat
            localparam [1:0] g = gl;
            loom_cfg_latch #(.W(8), .RST(8'h1), .USED(8'hFF)) u_l05 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h05)),
                .d(wr_data_q), .q(r_mode0_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h80), .USED(8'hFF)) u_l06 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h06)),
                .d(wr_data_q), .q(r_mode1_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h8), .USED(8'hF8)) u_l07 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h07)),
                .d(wr_data_q), .q(r_mode2_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hEE)) u_l0e (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h0E)),
                .d(wr_data_q), .q(r_prof_misc_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h8), .USED(8'hFF)) u_l0f (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h0F)),
                .d(wr_data_q), .q(r_pts0_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l10 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h10)),
                .d(wr_data_q), .q(r_pts1_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h20), .USED(8'hFF)) u_l11 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h11)),
                .d(wr_data_q), .q(r_pts2_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h2), .USED(8'hFF)) u_l12 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h12)),
                .d(wr_data_q), .q(r_sync0_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFC)) u_l13 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h13)),
                .d(wr_data_q), .q(r_sync1_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'hF8), .USED(8'hFF)) u_l14 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h14)),
                .d(wr_data_q), .q(r_sync2_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h60), .USED(8'hFC)) u_l15 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h15)),
                .d(wr_data_q), .q(r_stuff_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l16 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h16)),
                .d(wr_data_q), .q(r_xlen_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l17 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h17)),
                .d(wr_data_q), .q(r_xpat0_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l18 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h18)),
                .d(wr_data_q), .q(r_xpat0_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h1), .USED(8'hFF)) u_l19 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h19)),
                .d(wr_data_q), .q(r_xpat1_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l1a (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h1A)),
                .d(wr_data_q), .q(r_xpat1_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(4), .RST(4'h0), .USED(4'hF)) u_l1b (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h1B)),
                .d(wr_data_q[3:0]), .q(r_xsamp_w[gl*4+0 +: 4]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l1c (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h1C)),
                .d(wr_data_q), .q(r_mpat_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l1d (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h1D)),
                .d(wr_data_q), .q(r_mpat_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l1e (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h1E)),
                .d(wr_data_q), .q(r_mmask_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l1f (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h1F)),
                .d(wr_data_q), .q(r_mmask_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l20 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h20)),
                .d(wr_data_q), .q(r_pm_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l21 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h21)),
                .d(wr_data_q), .q(r_fvec_w[gl*8+0 +: 8]));
            loom_cfg_latch #(.W(6), .RST(6'h0), .USED(6'h3F)) u_l22 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h22)),
                .d(wr_data_q[5:0]), .q(r_fmask_w[gl*6+0 +: 6]));
            loom_cfg_latch #(.W(5), .RST(5'hF), .USED(5'h1F)) u_l23 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h23)),
                .d({wr_data_q[7], wr_data_q[3:0]}), .q(r_crc_awx_w[gl*5+0 +: 5]));
            loom_cfg_latch #(.W(8), .RST(8'h21), .USED(8'hFF)) u_l24 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h24)),
                .d(wr_data_q), .q(r_crc_pa_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h10), .USED(8'hFF)) u_l25 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h25)),
                .d(wr_data_q), .q(r_crc_pa_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'hFF), .USED(8'hFF)) u_l26 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h26)),
                .d(wr_data_q), .q(r_crc_ia_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'hFF), .USED(8'hFF)) u_l27 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h27)),
                .d(wr_data_q), .q(r_crc_ia_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l28 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h28)),
                .d(wr_data_q), .q(r_crc_ra_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l29 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h29)),
                .d(wr_data_q), .q(r_crc_ra_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(5), .RST(5'hF), .USED(5'h1F)) u_l2a (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h2A)),
                .d({wr_data_q[7], wr_data_q[3:0]}), .q(r_crc_bwx_w[gl*5+0 +: 5]));
            loom_cfg_latch #(.W(8), .RST(8'h21), .USED(8'hFF)) u_l2b (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h2B)),
                .d(wr_data_q), .q(r_crc_pb_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h10), .USED(8'hFF)) u_l2c (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h2C)),
                .d(wr_data_q), .q(r_crc_pb_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'hFF), .USED(8'hFF)) u_l2d (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h2D)),
                .d(wr_data_q), .q(r_crc_ib_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'hFF), .USED(8'hFF)) u_l2e (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h2E)),
                .d(wr_data_q), .q(r_crc_ib_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l2f (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h2F)),
                .d(wr_data_q), .q(r_crc_rb_w[gl*16+0 +: 8]));
            loom_cfg_latch #(.W(8), .RST(8'h0), .USED(8'hFF)) u_l30 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h30)),
                .d(wr_data_q), .q(r_crc_rb_w[gl*16+8 +: 8]));
            loom_cfg_latch #(.W(5), .RST(5'h0), .USED(5'h1F)) u_l31 (
                .rst_n(rst_n), .gate(lat_gate_q && (wr_lane_q == g) && (wr_addr_q == 6'h31)),
                .d(wr_data_q[4:0]), .q(r_chain_w[gl*5+0 +: 5]));
        end
    endgenerate

    genvar g;
    generate
        for (g = 0; g < NLANES; g = g + 1) begin : gen_cfg_out
            assign sq_ne[g]                   = (sq_cnt[g] != 2'd0);
            assign stat_count[g*2 +: 2]       = sq_cnt[g];
            assign stat_head_word[g*16 +: 16] = sq_w0[g];
            assign stat_head_pos[g*10 +: 10]  = sq_p0[g];

            assign tx_pin[g*5 +: 5]           = r_tx_pin[g];
            assign aux_pin[g*5 +: 5]          = r_aux_pin[g];
            assign clk_pin[g*5 +: 5]          = r_clk_pin[g];
            assign rx_pin[g*5 +: 5]           = r_rx_pin[g];
            assign side_base[g*5 +: 5]        = r_side_base[g];
            assign idle_lvl[g]                = r_mode0_w[g*8+0 +: 1];
            assign diff_en[g]                 = r_mode0_w[g*8+1 +: 1];
            assign tx_mode[g*2 +: 2]          = r_mode0_w[g*8+2 +: 2];
            assign clk_mode[g*2 +: 2]         = r_mode0_w[g*8+4 +: 2];
            assign side_mode[g*2 +: 2]        = r_mode0_w[g*8+6 +: 2];
            assign tx_inv[g]                  = r_mode1_w[g*8+0 +: 1];
            assign rx_inv[g]                  = r_mode1_w[g*8+1 +: 1];
            assign cpol[g]                    = r_mode1_w[g*8+2 +: 1];
            assign clkout[g]                  = r_mode1_w[g*8+3 +: 1];
            assign nrzi_en[g]                 = r_mode1_w[g*8+4 +: 1];
            assign nrzi_toggle[g]             = r_mode1_w[g*8+5 +: 1];
            assign xorlev[g]                  = r_mode1_w[g*8+6 +: 1];
            assign msb_first[g]               = r_mode1_w[g*8+7 +: 1];
            assign ext_pre[g]                 = r_mode2_w[g*8+3 +: 1];
            assign ext_sample_rise[g]         = r_mode2_w[g*8+4 +: 1];
            assign ext_launch_rise[g]         = r_mode2_w[g*8+5 +: 1];
            assign clksrc_ext[g]              = r_mode2_w[g*8+6 +: 1];
            assign stretch_en[g]              = r_mode2_w[g*8+7 +: 1];
            assign chain_en[g]                = r_chain_w[g*5+0 +: 1];
            assign tx_ring_src[g*4 +: 4]      = r_chain_w[g*5+1 +: 4];
            assign div_a[g*8 +: 8]            = r_div_a[g];
            assign inc_a[g*16 +: 16]          = r_inc_a[g];
            assign div_b[g*8 +: 8]            = r_div_b[g];
            assign inc_b[g*16 +: 16]          = r_inc_b[g];
            assign xen_a[g]                   = r_prof_misc_w[g*8+1 +: 1];
            assign width_a[g*2 +: 2]          = r_prof_misc_w[g*8+2 +: 2];
            assign xen_b[g]                   = r_prof_misc_w[g*8+5 +: 1];
            assign width_b[g*2 +: 2]          = r_prof_misc_w[g*8+6 +: 2];
            assign ps[g*4 +: 4]               = r_pts0_w[g*8+0 +: 4];
            assign pr[g*4 +: 4]               = r_pts0_w[g*8+4 +: 4];
            assign pf[g*4 +: 4]               = r_pts1_w[g*8+0 +: 4];
            assign sph[g*4 +: 4]              = r_pts1_w[g*8+4 +: 4];
            assign hold[g*4 +: 4]             = r_pts2_w[g*8+0 +: 4];
            assign sjw[g*4 +: 4]              = r_pts2_w[g*8+4 +: 4];
            assign sedge[g*2 +: 2]            = r_sync0_w[g*8+0 +: 2];
            assign emode[g*2 +: 2]            = r_sync0_w[g*8+2 +: 2];
            assign run_mode[g*2 +: 2]         = r_sync0_w[g*8+4 +: 2];
            assign pf_en[g]                   = r_sync0_w[g*8+6 +: 1];
            assign pr_en[g]                   = r_sync0_w[g*8+7 +: 1];
            assign sdelay[g*3 +: 3]           = r_sync1_w[g*8+2 +: 3];
            assign sync_src[g*3 +: 3]         = r_sync1_w[g*8+5 +: 3];
            assign thr[g*4 +: 4]              = r_sync2_w[g*8+0 +: 4];
            assign edge_latch[g*4 +: 4]       = r_sync2_w[g*8+4 +: 4];
            assign smode[g*2 +: 2]            = r_stuff_w[g*8+2 +: 2];
            assign slen[g*4 +: 4]             = r_stuff_w[g*8+4 +: 4];
            assign xlen0[g*4 +: 4]            = r_xlen_w[g*8+0 +: 4];
            assign xlen1[g*4 +: 4]            = r_xlen_w[g*8+4 +: 4];
            assign xpat0[g*16 +: 16]          = r_xpat0_w[g*16 +: 16];
            assign xpat1[g*16 +: 16]          = r_xpat1_w[g*16 +: 16];
            assign xsamp[g*4 +: 4]            = r_xsamp_w[g*4 +: 4];
            assign mpat[g*16 +: 16]           = r_mpat_w[g*16 +: 16];
            assign mmask[g*16 +: 16]          = r_mmask_w[g*16 +: 16];
            assign pm_mask[g*4 +: 4]          = r_pm_w[g*8+0 +: 4];
            assign pm_val[g*4 +: 4]           = r_pm_w[g*8+4 +: 4];
            assign fvec[g*8 +: 8]             = r_fvec_w[g*8 +: 8];
            assign fmask[g*6 +: 6]            = r_fmask_w[g*6 +: 6];
            assign crc_wa[g*4 +: 4]           = r_crc_awx_w[g*5+0 +: 4];
            assign crc_xa[g]                  = r_crc_awx_w[g*5+4 +: 1];
            assign crc_pa[g*16 +: 16]         = r_crc_pa_w[g*16 +: 16];
            assign crc_ia[g*16 +: 16]         = r_crc_ia_w[g*16 +: 16];
            assign crc_ra[g*16 +: 16]         = r_crc_ra_w[g*16 +: 16];
            assign crc_wb[g*4 +: 4]           = r_crc_bwx_w[g*5+0 +: 4];
            assign crc_xb[g]                  = r_crc_bwx_w[g*5+4 +: 1];
            assign crc_pb[g*16 +: 16]         = r_crc_pb_w[g*16 +: 16];
            assign crc_ib[g*16 +: 16]         = r_crc_ib_w[g*16 +: 16];
            assign crc_rb[g*16 +: 16]         = r_crc_rb_w[g*16 +: 16];
        end
    endgenerate
endmodule
