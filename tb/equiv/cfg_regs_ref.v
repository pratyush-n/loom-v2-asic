// Block 3: LOOM v2 Configuration and Status Registers, including Per-Lane 2-Entry Status Queues.
// - Per-lane configuration byte bank (0x00..0x31), written by host 0x1L CFG (auto-increment).
// - Accepts runtime ROUTE role updates (on chip boundary) and Listener auto-baud profile writebacks.
// - Per-lane 2-entry status queue in flops: each entry holds {status16[15:0], rx_pos[9:0]}.
// - Global registers: hirq_en (0x1F CFG addr 0), selrx (0x6r SELRX), shared irq[3:0].
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module cfg_regs_ref #(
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
    reg [7:0]  r_mode0      [0:NLANES-1]; // 0x05
    reg [7:0]  r_mode1      [0:NLANES-1]; // 0x06
    reg [7:0]  r_mode2      [0:NLANES-1]; // 0x07
    reg [7:0]  r_div_a      [0:NLANES-1];
    reg [15:0] r_inc_a      [0:NLANES-1];
    reg [7:0]  r_div_b      [0:NLANES-1];
    reg [15:0] r_inc_b      [0:NLANES-1];
    reg [7:0]  r_prof_misc  [0:NLANES-1]; // 0x0E
    reg [7:0]  r_pts0       [0:NLANES-1]; // 0x0F {pr, ps}
    reg [7:0]  r_pts1       [0:NLANES-1]; // 0x10 {sph, pf}
    reg [7:0]  r_pts2       [0:NLANES-1]; // 0x11 {sjw, hold}
    reg [7:0]  r_sync0      [0:NLANES-1]; // 0x12
    reg [7:0]  r_sync1      [0:NLANES-1]; // 0x13
    reg [7:0]  r_sync2      [0:NLANES-1]; // 0x14
    reg [7:0]  r_stuff      [0:NLANES-1]; // 0x15
    reg [7:0]  r_xlen       [0:NLANES-1]; // 0x16
    reg [15:0] r_xpat0      [0:NLANES-1];
    reg [15:0] r_xpat1      [0:NLANES-1];
    reg [3:0]  r_xsamp      [0:NLANES-1];
    reg [15:0] r_mpat       [0:NLANES-1];
    reg [15:0] r_mmask      [0:NLANES-1];
    reg [7:0]  r_pm         [0:NLANES-1];
    reg [7:0]  r_fvec       [0:NLANES-1];
    reg [5:0]  r_fmask      [0:NLANES-1];
    reg [4:0]  r_crc_awx    [0:NLANES-1];
    reg [15:0] r_crc_pa     [0:NLANES-1];
    reg [15:0] r_crc_ia     [0:NLANES-1];
    reg [15:0] r_crc_ra     [0:NLANES-1];
    reg [4:0]  r_crc_bwx    [0:NLANES-1];
    reg [15:0] r_crc_pb     [0:NLANES-1];
    reg [15:0] r_crc_ib     [0:NLANES-1];
    reg [15:0] r_crc_rb     [0:NLANES-1];
    reg [4:0]  r_chain      [0:NLANES-1]; // {tx_ring_src[3:0], chain_en}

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
                r_mode0[i]     <= 8'h01;     // idle=1, PP modes
                r_mode1[i]     <= 8'h80;     // msb_first=1
                r_mode2[i]     <= 8'h08;     // ext_pre=1
                r_div_a[i]     <= 8'd0;
                r_inc_a[i]     <= 16'd4096;
                r_div_b[i]     <= 8'd0;
                r_inc_b[i]     <= 16'd4096;
                r_prof_misc[i] <= 8'h00;
                r_pts0[i]      <= 8'h08;     // ps=8
                r_pts1[i]      <= 8'h00;
                r_pts2[i]      <= 8'h20;     // sjw=2
                r_sync0[i]     <= 8'h02;     // fall edge
                r_sync1[i]     <= 8'h00;
                r_sync2[i]     <= 8'hF8;     // edge_latch=15, thr=8
                r_stuff[i]     <= 8'h60;     // slen=6, smode=OFF
                r_xlen[i]      <= 8'h00;
                r_xpat0[i]     <= 16'd0;
                r_xpat1[i]     <= 16'd1;
                r_xsamp[i]     <= 4'd0;
                r_mpat[i]      <= 16'd0;
                r_mmask[i]     <= 16'd0;
                r_pm[i]        <= 8'd0;
                r_fvec[i]      <= 8'd0;
                r_fmask[i]     <= 6'd0;
                r_crc_awx[i]   <= 5'h0F;     // w=16 (15), xorout=0
                r_crc_pa[i]    <= 16'h1021;
                r_crc_ia[i]    <= 16'hFFFF;
                r_crc_ra[i]    <= 16'h0000;
                r_crc_bwx[i]   <= 5'h0F;
                r_crc_pb[i]    <= 16'h1021;
                r_crc_ib[i]    <= 16'hFFFF;
                r_crc_rb[i]    <= 16'h0000;
                r_chain[i]     <= 5'd0;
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
                        6'h05: r_mode0[cfg_lane]      <= cfg_data;
                        6'h06: r_mode1[cfg_lane]      <= cfg_data;
                        6'h07: r_mode2[cfg_lane]      <= cfg_data;
                        6'h08: r_div_a[cfg_lane]      <= cfg_data;
                        6'h09: r_inc_a[cfg_lane][7:0] <= cfg_data;
                        6'h0A: r_inc_a[cfg_lane][15:8]<= cfg_data;
                        6'h0B: r_div_b[cfg_lane]      <= cfg_data;
                        6'h0C: r_inc_b[cfg_lane][7:0] <= cfg_data;
                        6'h0D: r_inc_b[cfg_lane][15:8]<= cfg_data;
                        6'h0E: r_prof_misc[cfg_lane]  <= cfg_data;
                        6'h0F: r_pts0[cfg_lane]       <= cfg_data;
                        6'h10: r_pts1[cfg_lane]       <= cfg_data;
                        6'h11: r_pts2[cfg_lane]       <= cfg_data;
                        6'h12: r_sync0[cfg_lane]      <= cfg_data;
                        6'h13: r_sync1[cfg_lane]      <= cfg_data;
                        6'h14: r_sync2[cfg_lane]      <= cfg_data;
                        6'h15: r_stuff[cfg_lane]      <= cfg_data;
                        6'h16: r_xlen[cfg_lane]       <= cfg_data;
                        6'h17: r_xpat0[cfg_lane][7:0] <= cfg_data;
                        6'h18: r_xpat0[cfg_lane][15:8]<= cfg_data;
                        6'h19: r_xpat1[cfg_lane][7:0] <= cfg_data;
                        6'h1A: r_xpat1[cfg_lane][15:8]<= cfg_data;
                        6'h1B: r_xsamp[cfg_lane]      <= cfg_data[3:0];
                        6'h1C: r_mpat[cfg_lane][7:0]  <= cfg_data;
                        6'h1D: r_mpat[cfg_lane][15:8] <= cfg_data;
                        6'h1E: r_mmask[cfg_lane][7:0] <= cfg_data;
                        6'h1F: r_mmask[cfg_lane][15:8]<= cfg_data;
                        6'h20: r_pm[cfg_lane]         <= cfg_data;
                        6'h21: r_fvec[cfg_lane]       <= cfg_data;
                        6'h22: r_fmask[cfg_lane]      <= cfg_data[5:0];
                        6'h23: r_crc_awx[cfg_lane]    <= {cfg_data[7], cfg_data[3:0]};
                        6'h24: r_crc_pa[cfg_lane][7:0]  <= cfg_data;
                        6'h25: r_crc_pa[cfg_lane][15:8] <= cfg_data;
                        6'h26: r_crc_ia[cfg_lane][7:0]  <= cfg_data;
                        6'h27: r_crc_ia[cfg_lane][15:8] <= cfg_data;
                        6'h28: r_crc_ra[cfg_lane][7:0]  <= cfg_data;
                        6'h29: r_crc_ra[cfg_lane][15:8] <= cfg_data;
                        6'h2A: r_crc_bwx[cfg_lane]    <= {cfg_data[7], cfg_data[3:0]};
                        6'h2B: r_crc_pb[cfg_lane][7:0]  <= cfg_data;
                        6'h2C: r_crc_pb[cfg_lane][15:8] <= cfg_data;
                        6'h2D: r_crc_ib[cfg_lane][7:0]  <= cfg_data;
                        6'h2E: r_crc_ib[cfg_lane][15:8] <= cfg_data;
                        6'h2F: r_crc_rb[cfg_lane][7:0]  <= cfg_data;
                        6'h30: r_crc_rb[cfg_lane][15:8] <= cfg_data;
                        6'h31: r_chain[cfg_lane]      <= cfg_data[4:0];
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
            assign idle_lvl[g]                = r_mode0[g][0];
            assign diff_en[g]                 = r_mode0[g][1];
            assign tx_mode[g*2 +: 2]          = r_mode0[g][3:2];
            assign clk_mode[g*2 +: 2]         = r_mode0[g][5:4];
            assign side_mode[g*2 +: 2]        = r_mode0[g][7:6];
            assign tx_inv[g]                  = r_mode1[g][0];
            assign rx_inv[g]                  = r_mode1[g][1];
            assign cpol[g]                    = r_mode1[g][2];
            assign clkout[g]                  = r_mode1[g][3];
            assign nrzi_en[g]                 = r_mode1[g][4];
            assign nrzi_toggle[g]             = r_mode1[g][5];
            assign xorlev[g]                  = r_mode1[g][6];
            assign msb_first[g]               = r_mode1[g][7];
            assign ext_pre[g]                 = r_mode2[g][3];
            assign ext_sample_rise[g]         = r_mode2[g][4];
            assign ext_launch_rise[g]         = r_mode2[g][5];
            assign clksrc_ext[g]              = r_mode2[g][6];
            assign stretch_en[g]              = r_mode2[g][7];
            assign chain_en[g]                = r_chain[g][0];
            assign tx_ring_src[g*4 +: 4]      = r_chain[g][4:1];
            assign div_a[g*8 +: 8]            = r_div_a[g];
            assign inc_a[g*16 +: 16]          = r_inc_a[g];
            assign div_b[g*8 +: 8]            = r_div_b[g];
            assign inc_b[g*16 +: 16]          = r_inc_b[g];
            assign xen_a[g]                   = r_prof_misc[g][1];
            assign width_a[g*2 +: 2]          = r_prof_misc[g][3:2];
            assign xen_b[g]                   = r_prof_misc[g][5];
            assign width_b[g*2 +: 2]          = r_prof_misc[g][7:6];
            assign ps[g*4 +: 4]               = r_pts0[g][3:0];
            assign pr[g*4 +: 4]               = r_pts0[g][7:4];
            assign pf[g*4 +: 4]               = r_pts1[g][3:0];
            assign sph[g*4 +: 4]              = r_pts1[g][7:4];
            assign hold[g*4 +: 4]             = r_pts2[g][3:0];
            assign sjw[g*4 +: 4]              = r_pts2[g][7:4];
            assign sedge[g*2 +: 2]            = r_sync0[g][1:0];
            assign emode[g*2 +: 2]            = r_sync0[g][3:2];
            assign run_mode[g*2 +: 2]         = r_sync0[g][5:4];
            assign pf_en[g]                   = r_sync0[g][6];
            assign pr_en[g]                   = r_sync0[g][7];
            assign sdelay[g*3 +: 3]           = r_sync1[g][4:2];
            assign sync_src[g*3 +: 3]         = r_sync1[g][7:5];
            assign thr[g*4 +: 4]              = r_sync2[g][3:0];
            assign edge_latch[g*4 +: 4]       = r_sync2[g][7:4];
            assign smode[g*2 +: 2]            = r_stuff[g][3:2];
            assign slen[g*4 +: 4]             = r_stuff[g][7:4];
            assign xlen0[g*4 +: 4]            = r_xlen[g][3:0];
            assign xlen1[g*4 +: 4]            = r_xlen[g][7:4];
            assign xpat0[g*16 +: 16]          = r_xpat0[g];
            assign xpat1[g*16 +: 16]          = r_xpat1[g];
            assign xsamp[g*4 +: 4]            = r_xsamp[g];
            assign mpat[g*16 +: 16]           = r_mpat[g];
            assign mmask[g*16 +: 16]          = r_mmask[g];
            assign pm_mask[g*4 +: 4]          = r_pm[g][3:0];
            assign pm_val[g*4 +: 4]           = r_pm[g][7:4];
            assign fvec[g*8 +: 8]             = r_fvec[g];
            assign fmask[g*6 +: 6]            = r_fmask[g];
            assign crc_wa[g*4 +: 4]           = r_crc_awx[g][3:0];
            assign crc_xa[g]                  = r_crc_awx[g][4];
            assign crc_pa[g*16 +: 16]         = r_crc_pa[g];
            assign crc_ia[g*16 +: 16]         = r_crc_ia[g];
            assign crc_ra[g*16 +: 16]         = r_crc_ra[g];
            assign crc_wb[g*4 +: 4]           = r_crc_bwx[g][3:0];
            assign crc_xb[g]                  = r_crc_bwx[g][4];
            assign crc_pb[g*16 +: 16]         = r_crc_pb[g];
            assign crc_ib[g*16 +: 16]         = r_crc_ib[g];
            assign crc_rb[g*16 +: 16]         = r_crc_rb[g];
        end
    endgenerate
endmodule
