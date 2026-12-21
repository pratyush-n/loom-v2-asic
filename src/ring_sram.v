// Block 11: LOOM v2 Ring SRAM Wrapper (1024 x 8 single port), 10-Requester Bounded
// Round-Robin Arbiter (worst wait = 10 cycles), 10 Ring Controllers, and Per-Lane
// 2-Byte Staging Buffers (TX & RX). Optional ring chaining (ENABLE_RING_CHAIN).
// Every flop is reset (async assert, sync release); SRAM contents are not reset. Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module sram_1024x8 (
    input  wire       clk,
    input  wire       ce,
    input  wire       we,
    input  wire [9:0] addr,
    input  wire [7:0] wdata,
    output reg  [7:0] rdata
);
`ifdef LOOM_BEHAV_SRAM
    reg [7:0] mem [0:1023];

    always @(posedge clk) begin
        if (ce) begin
            if (we)
                mem[addr] <= wdata;
            else
                rdata <= mem[addr];
        end
    end
`else
    wire [7:0] macro_dout;
    RM_IHPSG13_1P_1024x8_c2_bm_bist u_sram_1024x8 (
        .A_CLK      (clk),
        .A_MEN      (ce),
        .A_WEN      (we),
        .A_REN      (ce & ~we),
        .A_ADDR     (addr),
        .A_DIN      (wdata),
        .A_DLY      (1'b1),
        .A_DOUT     (macro_dout),
        .A_BM       (8'hFF),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(10'd0),
        .A_BIST_DIN (8'd0),
        .A_BIST_BM  (8'd0)
    );
    always @* rdata = macro_dout;
`endif
endmodule

module ring_sram #(
    parameter NLANES            = 4,
    parameter ENABLE_RING_CHAIN = 1
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Ring partition setup (0x30 RING)
    input  wire                    ring_cfg_we,
    input  wire [3:0]              ring_cfg_idx,      // 0..9
    input  wire [10:0]             ring_cfg_base,     // 0..1023
    input  wire [10:0]             ring_cfg_size,     // 0..1024
    input  wire                    ring_reset_ptrs,   // pulse to reset all ring pointers

    // Optional per-lane TX ring chaining config (if chain_en, lane reads from tx_ring_src[3:0])
    input  wire [NLANES-1:0]       lane_chain_en,
    input  wire [NLANES*4-1:0]     lane_tx_ring_src,

    // Per-lane TX staging interface (2-byte staging buffer per lane)
    input  wire [NLANES-1:0]       lane_tx_pop,       // lane consumes 1 byte from tx_stage
    input  wire [NLANES-1:0]       lane_tx_mark,      // TXMARK
    input  wire [NLANES-1:0]       lane_tx_rewind,    // TXREWIND
    input  wire [NLANES-1:0]       lane_tx_commit,    // TXCOMMIT
    output wire [NLANES-1:0]       lane_tx_stage_vld, // at least 1 byte in tx_stage
    output wire [NLANES*2-1:0]     lane_tx_stage_cnt, // 0..2
    output wire [NLANES*8-1:0]     lane_tx_stage_data,
    output wire [NLANES*11-1:0]    lane_tx_avail_bytes, // tx_stage_cnt + sram_level

    // Per-lane RX staging interface (2-byte staging buffer per lane)
    input  wire [NLANES-1:0]       lane_rx_push,      // lane pushes 1 byte into rx_stage
    input  wire [NLANES*8-1:0]     lane_rx_data,
    output wire [NLANES-1:0]       lane_rx_overrun,   // 1-cycle pulse when rx_stage or RX ring full
    output wire [NLANES*10-1:0]    lane_rx_pos,       // (total_written + rx_stage_cnt) mod 1024

    // Listener capture interface (writes to ring 8)
    input  wire                    cap_push_req,
    input  wire [7:0]              cap_push_data,
    output wire                    cap_push_grant,
    output reg                     cap_overrun,

    // Host port interface (STREAM TX push, STREAM RX/capture pop, PEEK read)
    input  wire                    host_tx_req,
    input  wire [3:0]              host_tx_ring,      // 0..9
    input  wire [7:0]              host_tx_data,
    output reg                     host_tx_ack,

    input  wire                    host_rx_req,
    input  wire [3:0]              host_rx_ring,      // 0..9
    output reg                     host_rx_valid,
    output reg  [7:0]              host_rx_data,

    input  wire                    host_peek_req,
    input  wire [9:0]              host_peek_addr,
    output reg                     host_peek_valid,
    output reg  [7:0]              host_peek_data,

    // Ring level observability (for STATUS & HIRQ)
    output wire [10:0]             cap_ring_level,
    output wire [NLANES*11-1:0]    rx_ring_level,
    output wire [NLANES*11-1:0]    tx_ring_level
);
    // ------------------------------------------------------------------------------------------
    // Area-reduced implementation (21 Dec 2026). Same ports and cycle behaviour as the original.
    //  * The single-port SRAM serves one requester per cycle, so all grant-path ring updates share
    //    ONE descriptor read mux, ONE free-space check, ONE pointer incrementer and ONE write-back
    //    port indexed by the granted ring (the original duplicated these per requester type).
    //  * TX consumer state (stage_held, mark, mark_ptr, mark_held) is kept per LANE instead of per
    //    ring: only the consuming lane ever changes it. A ring's protected byte count looks up the
    //    lane that consumes it. Equivalent to the per-ring model while each ring has at most one
    //    consuming lane (always true unless two lanes chain onto the same ring, which the host
    //    must not configure).
    // Checked cycle-for-cycle against the original by tb/equiv (random differential sim).
    // ------------------------------------------------------------------------------------------
    localparam NR = 10;

    // Per-ring descriptors
    reg [9:0]  r_base   [0:NR-1];
    reg [10:0] r_size   [0:NR-1];
    reg [9:0]  r_wr_ptr [0:NR-1];
    reg [9:0]  r_rd_ptr [0:NR-1];
    reg [10:0] r_level  [0:NR-1];
    reg [9:0]  r_tot_wr [0:NLANES-1];   // only RX rings (4..3+NLANES) report a write position

    // Per-lane TX consumer state
    reg            l_marked     [0:NLANES-1];
    reg [9:0]      l_mark_ptr   [0:NLANES-1];
    reg [10:0]     l_mark_held  [0:NLANES-1];
    reg [1:0]      l_stage_held [0:NLANES-1];

    // Per-lane 2-byte TX & RX staging buffers
    reg [7:0]  tx_s0  [0:NLANES-1];
    reg [7:0]  tx_s1  [0:NLANES-1];
    reg [1:0]  tx_cnt [0:NLANES-1];
    reg [7:0]  rx_s0  [0:NLANES-1];
    reg [7:0]  rx_s1  [0:NLANES-1];
    reg [1:0]  rx_cnt [0:NLANES-1];
    reg [NLANES-1:0] rx_ovf_pulse;

    reg [3:0] rr_ptr;
    reg       rd_pend;
    reg [1:0] rd_kind;  // 0=lane_tx_stage, 1=host_rx, 2=host_peek
    reg [1:0] rd_lane;


    function [9:0] ptr_inc;
        input [9:0]  p;
        input [10:0] sz;
        begin
            if ({1'b0, p} + 11'd1 >= sz)
                ptr_inc = 10'd0;
            else
                ptr_inc = p + 10'd1;
        end
    endfunction

    function [9:0] ptr_sub2;
        input [9:0]  p;
        input [1:0]  n;
        input [10:0] sz;
        begin
            if (sz == 11'd0)
                ptr_sub2 = 10'd0;
            else if (p >= {8'd0, n})
                ptr_sub2 = p - {8'd0, n};
            else
                ptr_sub2 = sz[9:0] + p - {8'd0, n};
        end
    endfunction

    integer k, i;

    reg [3:0]  eff   [0:NLANES-1];
    reg [NR-1:0] lvl_nz;
    always @* begin
        // Written out (not via eff_tx_ring) so @* sees lane_chain_en / lane_tx_ring_src:
        // Verilog-2001 @* does not look inside functions, which made Icarus miss chaining updates.
        for (k = 0; k < NLANES; k = k + 1)
            eff[k] = (ENABLE_RING_CHAIN && lane_chain_en[k]) ? lane_tx_ring_src[k*4 +: 4] : k[3:0];
        for (k = 0; k < NR; k = k + 1)
            lvl_nz[k] = (r_level[k] != 11'd0);
    end

    // Host request gating (unchanged)
    wire host_peek_pend = (rd_pend && (rd_kind == 2'd2)) || host_peek_valid;
    wire host_rx_pend   = (rd_pend && (rd_kind == 2'd1)) || host_rx_valid;
    wire host_peek_eff  = host_peek_req && !host_peek_pend;
    wire host_tx_eff    = host_tx_req   && !host_tx_ack;
    wire host_rx_eff    = host_rx_req   && !host_rx_pend;

    // 10 requesters
    reg [9:0] req_vec;
    always @* begin
        req_vec = 10'd0;
        for (k = 0; k < NLANES; k = k + 1) begin
            if ((tx_cnt[k] + ((rd_pend && rd_kind == 2'd0 && rd_lane == k[1:0]) ? 2'd1 : 2'd0) < 2'd2)
                && lvl_nz[eff[k]]
                && !lane_tx_rewind[k])
                req_vec[k] = 1'b1;
            if (rx_cnt[k] != 2'd0)
                req_vec[4 + k] = 1'b1;
        end
        req_vec[8] = cap_push_req;
        req_vec[9] = host_peek_eff || host_tx_eff || host_rx_eff;
    end

    // Bounded round-robin (unchanged)
    reg       grant_vld;
    reg [3:0] grant_id;
    reg [3:0] cand;
    integer k2;
    always @* begin
        grant_vld = 1'b0;
        grant_id  = 4'd0;
        for (k2 = 0; k2 < 10; k2 = k2 + 1) begin
            if (!grant_vld) begin
                cand = (rr_ptr + k2[3:0] >= 4'd10) ? (rr_ptr + k2[3:0] - 4'd10) : (rr_ptr + k2[3:0]);
                if (req_vec[cand]) begin
                    grant_vld = 1'b1;
                    grant_id  = cand;
                end
            end
        end
    end

    // ---- Shared grant datapath ----
    wire g_tx    = grant_vld && (grant_id < 4'd4);                       // lane TX refill (read)
    wire g_rx    = grant_vld && (grant_id >= 4'd4) && (grant_id < 4'd8); // lane RX drain (write)
    wire g_cap   = grant_vld && (grant_id == 4'd8);                      // capture (write)
    wire g_host  = grant_vld && (grant_id == 4'd9);
    wire g_hpeek = g_host && host_peek_eff;
    wire g_htx   = g_host && !host_peek_eff && host_tx_eff;
    wire g_hrx   = g_host && !host_peek_eff && !host_tx_eff && host_rx_eff;

    reg [3:0] gr;   // granted ring
    always @* begin
        if (g_tx)        gr = eff[grant_id[1:0]];
        else if (g_htx)  gr = host_tx_ring;
        else if (g_hrx)  gr = host_rx_ring;
        else             gr = grant_id;   // 4..7 RX rings, 8 capture
    end

    wire [9:0]  g_base  = r_base[gr];
    wire [10:0] g_size  = r_size[gr];
    wire [10:0] g_level = r_level[gr];
    wire        g_is_rd = g_tx || g_hrx;
    wire [9:0]  g_ptr   = g_is_rd ? r_rd_ptr[gr] : r_wr_ptr[gr];
    wire [9:0]  g_ptr_n = ptr_inc(g_ptr, g_size);

    // Bytes held by the lane consuming ring gr (0 if none)
    reg [10:0] g_held;
    always @* begin
        g_held = 11'd0;
        for (k = 0; k < NLANES; k = k + 1)
            if (eff[k] == gr)
                g_held = l_marked[k] ? l_mark_held[k] : {9'd0, l_stage_held[k]};
    end
    wire [10:0] g_prot  = g_level + g_held;
    wire        g_space = (g_size > g_prot);

    wire g_do_wr = (g_rx || g_cap || g_htx) && g_space;
    wire g_do_rd = g_tx || (g_hrx && (g_level != 11'd0));

    reg        sram_ce, sram_we;
    reg [9:0]  sram_addr;
    reg [7:0]  sram_wdata;
    wire [7:0] sram_rdata;
    always @* begin
        sram_ce    = g_hpeek || g_do_wr || g_do_rd;
        sram_we    = g_do_wr;
        sram_addr  = g_hpeek ? host_peek_addr : (g_base + g_ptr);
        sram_wdata = g_cap ? cap_push_data : (g_htx ? host_tx_data : rx_s0[grant_id[1:0]]);
    end

    sram_1024x8 u_ring_sram (
        .clk   (clk),
        .ce    (sram_ce),
        .we    (sram_we),
        .addr  (sram_addr),
        .wdata (sram_wdata),
        .rdata (sram_rdata)
    );

    assign cap_push_grant = g_cap;

    reg [3:0] rtx;
    reg       tx_fill_i, rx_drain_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rr_ptr          <= 4'd0;
            rd_pend         <= 1'b0;
            rd_kind         <= 2'd0;
            rd_lane         <= 2'd0;
            cap_overrun     <= 1'b0;
            host_tx_ack     <= 1'b0;
            host_rx_valid   <= 1'b0;
            host_rx_data    <= 8'd0;
            host_peek_valid <= 1'b0;
            host_peek_data  <= 8'd0;
            rx_ovf_pulse    <= {NLANES{1'b0}};
            // Default partition after reset: 8 lane rings x 96 B + capture 256 B + spare 0 B
            for (i = 0; i < NR; i = i + 1) begin
                if (i < 8) begin
                    r_base[i] <= i * 10'd96;
                    r_size[i] <= 11'd96;
                end else if (i == 8) begin
                    r_base[i] <= 10'd768;
                    r_size[i] <= 11'd256;
                end else begin
                    r_base[i] <= 10'd0;
                    r_size[i] <= 11'd0;
                end
                r_wr_ptr[i] <= 10'd0;
                r_rd_ptr[i] <= 10'd0;
                r_level[i]  <= 11'd0;
            end
            for (i = 0; i < NLANES; i = i + 1) begin
                r_tot_wr[i]     <= 10'd0;
                l_marked[i]     <= 1'b0;
                l_mark_ptr[i]   <= 10'd0;
                l_mark_held[i]  <= 11'd0;
                l_stage_held[i] <= 2'd0;
                tx_s0[i]  <= 8'd0;
                tx_s1[i]  <= 8'd0;
                tx_cnt[i] <= 2'd0;
                rx_s0[i]  <= 8'd0;
                rx_s1[i]  <= 8'd0;
                rx_cnt[i] <= 2'd0;
            end
        end else begin
            host_tx_ack     <= 1'b0;
            host_rx_valid   <= 1'b0;
            host_peek_valid <= 1'b0;
            rx_ovf_pulse    <= {NLANES{1'b0}};
            rd_pend         <= 1'b0;

            // 1. Deliver registered SRAM read from previous cycle
            if (rd_pend) begin
                if (rd_kind == 2'd1) begin
                    host_rx_valid <= 1'b1;
                    host_rx_data  <= sram_rdata;
                end else if (rd_kind == 2'd2) begin
                    host_peek_valid <= 1'b1;
                    host_peek_data  <= sram_rdata;
                end
            end

            // 2. Ring configuration update
            if (ring_cfg_we && ring_cfg_idx < 4'd10) begin
                r_base[ring_cfg_idx] <= ring_cfg_base[9:0];
                r_size[ring_cfg_idx] <= ring_cfg_size;
            end

            if (ring_reset_ptrs) begin
                cap_overrun <= 1'b0;
                for (i = 0; i < NR; i = i + 1) begin
                    r_wr_ptr[i] <= 10'd0;
                    r_rd_ptr[i] <= 10'd0;
                    r_level[i]  <= 11'd0;
                end
                for (i = 0; i < NLANES; i = i + 1) begin
                    r_tot_wr[i]     <= 10'd0;
                    l_marked[i]     <= 1'b0;
                    l_mark_ptr[i]   <= 10'd0;
                    l_mark_held[i]  <= 11'd0;
                    l_stage_held[i] <= 2'd0;
                    tx_cnt[i] <= 2'd0;
                    rx_cnt[i] <= 2'd0;
                end
            end else begin
                // 3. Arbiter grant: one shared descriptor write-back
                if (grant_vld)
                    rr_ptr <= (grant_id == 4'd9) ? 4'd0 : (grant_id + 4'd1);

                if (g_do_wr) begin
                    r_wr_ptr[gr] <= g_ptr_n;
                    r_level[gr]  <= g_level + 11'd1;
                end
                if (g_do_rd) begin
                    r_rd_ptr[gr] <= g_ptr_n;
                    r_level[gr]  <= g_level - 11'd1;
                end
                // Write position of RX rings counts every write (lane drain or host push)
                if (g_do_wr && (gr >= 4'd4) && (gr < 4'd4 + NLANES))
                    r_tot_wr[gr[1:0]] <= r_tot_wr[gr[1:0]] + 10'd1;
                if (g_rx && !g_space)
                    rx_ovf_pulse[grant_id[1:0]] <= 1'b1;
                if (g_cap && !g_space)
                    cap_overrun <= 1'b1;

                if (g_tx) begin
                    l_stage_held[grant_id[1:0]] <= l_stage_held[grant_id[1:0]] + 2'd1;
                    if (l_marked[grant_id[1:0]])
                        l_mark_held[grant_id[1:0]] <= l_mark_held[grant_id[1:0]] + 11'd1;
                    rd_pend <= 1'b1;
                    rd_kind <= 2'd0;
                    rd_lane <= grant_id[1:0];
                end
                if (g_hpeek) begin
                    rd_pend <= 1'b1;
                    rd_kind <= 2'd2;
                end
                if (g_htx)
                    host_tx_ack <= 1'b1;
                if (g_hrx) begin
                    if (g_level != 11'd0) begin
                        rd_pend <= 1'b1;
                        rd_kind <= 2'd1;
                    end else begin
                        host_rx_valid <= 1'b1;
                        host_rx_data  <= 8'd0;
                    end
                end

                // 4. Per-lane TX/RX staging and TXMARK/REWIND/COMMIT (later writes win, as before)
                for (i = 0; i < NLANES; i = i + 1) begin
                    rtx        = eff[i];
                    tx_fill_i  = rd_pend && (rd_kind == 2'd0) && (rd_lane == i[1:0]);
                    rx_drain_i = grant_vld && (grant_id == (4'd4 + i[3:0]));

                    if (lane_tx_mark[i]) begin
                        l_mark_ptr[i]  <= ptr_sub2(r_rd_ptr[rtx], l_stage_held[i], r_size[rtx]);
                        l_mark_held[i] <= {9'd0, l_stage_held[i]};
                        l_marked[i]    <= 1'b1;
                    end else if (lane_tx_commit[i]) begin
                        l_marked[i]    <= 1'b0;
                        l_mark_held[i] <= 11'd0;
                    end

                    if (lane_tx_rewind[i]) begin
                        if (l_marked[i]) begin
                            r_rd_ptr[rtx]   <= l_mark_ptr[i];
                            r_level[rtx]    <= r_level[rtx] + l_mark_held[i];
                            l_mark_held[i]  <= 11'd0;
                            l_stage_held[i] <= 2'd0;
                        end
                        tx_cnt[i] <= 2'd0;
                    end else begin
                        if (lane_tx_pop[i] && l_stage_held[i] != 2'd0) begin
                            if (!(grant_vld && grant_id == i[3:0]))
                                l_stage_held[i] <= l_stage_held[i] - 2'd1;
                            else
                                l_stage_held[i] <= l_stage_held[i];
                        end
                        if (tx_fill_i && lane_tx_pop[i]) begin
                            if (tx_cnt[i] == 2'd2) begin
                                tx_s0[i]  <= tx_s1[i];
                                tx_s1[i]  <= sram_rdata;
                                tx_cnt[i] <= 2'd2;
                            end else begin
                                tx_s0[i]  <= sram_rdata;
                                tx_cnt[i] <= 2'd1;
                            end
                        end else if (tx_fill_i) begin
                            if (tx_cnt[i] == 2'd0) begin
                                tx_s0[i]  <= sram_rdata;
                                tx_cnt[i] <= 2'd1;
                            end else if (tx_cnt[i] == 2'd1) begin
                                tx_s1[i]  <= sram_rdata;
                                tx_cnt[i] <= 2'd2;
                            end
                        end else if (lane_tx_pop[i]) begin
                            if (tx_cnt[i] == 2'd2) begin
                                tx_s0[i]  <= tx_s1[i];
                                tx_cnt[i] <= 2'd1;
                            end else if (tx_cnt[i] == 2'd1) begin
                                tx_cnt[i] <= 2'd0;
                            end
                        end
                    end

                    if (lane_rx_push[i] && rx_drain_i) begin
                        if (rx_cnt[i] == 2'd2) begin
                            rx_s0[i]  <= rx_s1[i];
                            rx_s1[i]  <= lane_rx_data[i*8 +: 8];
                            rx_cnt[i] <= 2'd2;
                        end else begin
                            rx_s0[i]  <= lane_rx_data[i*8 +: 8];
                            rx_cnt[i] <= 2'd1;
                        end
                    end else if (lane_rx_push[i]) begin
                        if (rx_cnt[i] == 2'd0) begin
                            rx_s0[i]  <= lane_rx_data[i*8 +: 8];
                            rx_cnt[i] <= 2'd1;
                        end else if (rx_cnt[i] == 2'd1) begin
                            rx_s1[i]  <= lane_rx_data[i*8 +: 8];
                            rx_cnt[i] <= 2'd2;
                        end else begin
                            rx_ovf_pulse[i] <= 1'b1;
                        end
                    end else if (rx_drain_i) begin
                        if (rx_cnt[i] == 2'd2) begin
                            rx_s0[i]  <= rx_s1[i];
                            rx_cnt[i] <= 2'd1;
                        end else if (rx_cnt[i] == 2'd1) begin
                            rx_cnt[i] <= 2'd0;
                        end
                    end
                end
            end
        end
    end

    assign cap_ring_level = r_level[8];

    genvar g;
    generate
        for (g = 0; g < NLANES; g = g + 1) begin : gen_ring_out
            assign lane_tx_stage_vld[g]            = (tx_cnt[g] != 2'd0);
            assign lane_tx_stage_cnt[g*2 +: 2]     = tx_cnt[g];
            assign lane_tx_stage_data[g*8 +: 8]    = tx_s0[g];
            assign lane_tx_avail_bytes[g*11 +: 11] = r_level[eff[g]] + {9'd0, tx_cnt[g]};
            assign lane_rx_overrun[g]              = rx_ovf_pulse[g];
            assign lane_rx_pos[g*10 +: 10]         = r_tot_wr[g] + {8'd0, rx_cnt[g]};
            assign tx_ring_level[g*11 +: 11]       = r_level[g];
            assign rx_ring_level[g*11 +: 11]       = r_level[4 + g];
        end
    endgenerate
endmodule
