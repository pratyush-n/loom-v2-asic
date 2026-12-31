// Block 11: LOOM v2 Ring SRAM Wrapper (1024 x 8 single port), 10-Requester Bounded
// Round-Robin Arbiter (worst wait = 10 cycles), 10 Ring Controllers, and Per-Lane
// 2-Byte Staging Buffers (TX & RX). Optional ring chaining (ENABLE_RING_CHAIN).
// Every flop is reset (async assert, sync release); SRAM contents are not reset. Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module sram_1024x8_ref (
    input  wire       clk,
    input  wire       ce,
    input  wire       we,
    input  wire [9:0] addr,
    input  wire [7:0] wdata,
    output reg  [7:0] rdata
);
`ifdef LOOM_BEHAV_SRAM
    // 31 Dec 2026: pool cut to 128 bytes to match src/ring_sram.v (addresses wrap modulo 128)
    reg [7:0] mem [0:127];

    always @(posedge clk) begin
        if (ce) begin
            if (we)
                mem[addr[6:0]] <= wdata;
            else
                rdata <= mem[addr[6:0]];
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

module ring_sram_ref #(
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
    localparam NR = 10;

    // 10 ring descriptors (10-bit pointers + 11-bit size/level)
    reg [9:0]  r_base      [0:NR-1];
    reg [10:0] r_size      [0:NR-1];
    reg [9:0]  r_wr_ptr    [0:NR-1];
    reg [9:0]  r_rd_ptr    [0:NR-1];
    reg [10:0] r_level     [0:NR-1];
    reg        r_marked    [0:NR-1];
    reg [9:0]  r_mark_ptr  [0:NR-1];
    reg [10:0] r_mark_held [0:NR-1];
    reg [1:0]  r_stage_held[0:NR-1];
    reg [9:0]  r_tot_wr    [0:NR-1];

    // Per-lane 2-byte TX & RX staging buffers
    reg [7:0]  tx_s0  [0:NLANES-1];
    reg [7:0]  tx_s1  [0:NLANES-1];
    reg [1:0]  tx_cnt [0:NLANES-1];
    reg [7:0]  rx_s0  [0:NLANES-1];
    reg [7:0]  rx_s1  [0:NLANES-1];
    reg [1:0]  rx_cnt [0:NLANES-1];
    reg [NLANES-1:0] rx_ovf_pulse;

    // 10-requester bounded round-robin pointer
    reg [3:0] rr_ptr;

    // Registered SRAM read tracking (1-cycle latency)
    reg       rd_pend;
    reg [1:0] rd_kind;  // 0=lane_tx_stage, 1=host_rx, 2=host_peek
    reg [1:0] rd_lane;

    // TB copy: effr[] mirrors eff_tx_ring() with explicit sensitivity (Icarus @* skips function reads)
    reg [3:0] effr [0:3];
    integer ke;
    always @(lane_chain_en or lane_tx_ring_src)
        for (ke = 0; ke < 4; ke = ke + 1)
            effr[ke] = (ke < NLANES && ENABLE_RING_CHAIN && lane_chain_en[ke]) ? lane_tx_ring_src[ke*4 +: 4] : ke[3:0];
    // Helper: effective TX ring index for lane i
    function [3:0] eff_tx_ring;
        input [1:0] li;
        begin
            if (ENABLE_RING_CHAIN && lane_chain_en[li])
                eff_tx_ring = lane_tx_ring_src[li*4 +: 4];
            else
                eff_tx_ring = {2'b00, li};
        end
    endfunction

    // Helper: compute protected bytes & free space for ring idx
    function [10:0] ring_space;
        input [3:0] idx;
        reg   [10:0] prot;
        begin
            prot = r_level[idx] + (r_marked[idx] ? r_mark_held[idx] : {9'd0, r_stage_held[idx]});
            if (r_size[idx] > prot)
                ring_space = r_size[idx] - prot;
            else
                ring_space = 11'd0;
        end
    endfunction

    // TB copy: per-ring free-space flags as continuous assigns (Icarus @* skips function reads)
    wire [9:0] space_nz;
    genvar gs;
    generate for (gs = 0; gs < 10; gs = gs + 1) begin : gen_sp
        wire [10:0] protw = r_level[gs] + (r_marked[gs] ? r_mark_held[gs] : {9'd0, r_stage_held[gs]});
        assign space_nz[gs] = (r_size[gs] > protw);
    end endgenerate
    // Helper: wrap pointer + 1 mod size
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

    // Helper: wrap pointer - n mod size (n in 0..2)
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

    // Gate host level-sensitive requests while an ack/read is already in flight
    wire host_peek_pend = (rd_pend && (rd_kind == 2'd2)) || host_peek_valid;
    wire host_rx_pend   = (rd_pend && (rd_kind == 2'd1)) || host_rx_valid;
    wire host_peek_eff  = host_peek_req && !host_peek_pend;
    wire host_tx_eff    = host_tx_req   && !host_tx_ack;
    wire host_rx_eff    = host_rx_req   && !host_rx_pend;

    // Build 10 requester vector
    reg [9:0] req_vec;
    integer k;
    always @* begin
        req_vec = 10'd0;
        for (k = 0; k < NLANES; k = k + 1) begin
            // 0..3: TX staging refill (account for in-flight read to this lane!)
            if ((tx_cnt[k] + ((rd_pend && rd_kind == 2'd0 && rd_lane == k[1:0]) ? 2'd1 : 2'd0) < 2'd2)
                && (r_level[effr[k[1:0]]] > 11'd0)
                && !lane_tx_rewind[k]) begin
                req_vec[k] = 1'b1;
            end
            // 4..7: RX staging drain
            if (rx_cnt[k] > 2'd0) begin
                req_vec[4 + k] = 1'b1;
            end
        end
        // 8: Listener capture drain
        req_vec[8] = cap_push_req;
        // 9: Host port (peek, tx push, or rx pop)
        req_vec[9] = host_peek_eff || host_tx_eff || host_rx_eff;
    end

    // Bounded round-robin grant selection (scans starting at rr_ptr)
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

    // SRAM control signals derived from grant_id
    reg        sram_ce;
    reg        sram_we;
    reg [9:0]  sram_addr;
    reg [7:0]  sram_wdata;
    wire [7:0] sram_rdata;
    reg [3:0]  grant_ring;

    always @* begin
        sram_ce    = 1'b0;
        sram_we    = 1'b0;
        sram_addr  = 10'd0;
        sram_wdata = 8'd0;
        grant_ring = 4'd0;
        if (grant_vld) begin
            if (grant_id < 4'd4) begin
                // Lane TX staging read
                grant_ring = effr[grant_id[1:0]];
                sram_ce    = 1'b1;
                sram_we    = 1'b0;
                sram_addr  = r_base[grant_ring] + r_rd_ptr[grant_ring];
            end else if (grant_id < 4'd8) begin
                // Lane RX staging write
                grant_ring = grant_id;
                if (space_nz[grant_ring]) begin
                    sram_ce    = 1'b1;
                    sram_we    = 1'b1;
                    sram_addr  = r_base[grant_ring] + r_wr_ptr[grant_ring];
                    sram_wdata = rx_s0[grant_id[1:0]];
                end
            end else if (grant_id == 4'd8) begin
                // Listener capture write to ring 8
                grant_ring = 4'd8;
                if (space_nz[4'd8]) begin
                    sram_ce    = 1'b1;
                    sram_we    = 1'b1;
                    sram_addr  = r_base[8] + r_wr_ptr[8];
                    sram_wdata = cap_push_data;
                end
            end else begin
                // Host port (priority: peek -> tx -> rx)
                if (host_peek_eff) begin
                    sram_ce   = 1'b1;
                    sram_we   = 1'b0;
                    sram_addr = host_peek_addr;
                end else if (host_tx_eff) begin
                    grant_ring = host_tx_ring;
                    if (space_nz[host_tx_ring]) begin
                        sram_ce    = 1'b1;
                        sram_we    = 1'b1;
                        sram_addr  = r_base[host_tx_ring] + r_wr_ptr[host_tx_ring];
                        sram_wdata = host_tx_data;
                    end
                end else if (host_rx_eff) begin
                    grant_ring = host_rx_ring;
                    if (r_level[host_rx_ring] > 11'd0) begin
                        sram_ce   = 1'b1;
                        sram_we   = 1'b0;
                        sram_addr = r_base[host_rx_ring] + r_rd_ptr[host_rx_ring];
                    end
                end
            end
        end
    end

    sram_1024x8_ref u_ring_sram (
        .clk   (clk),
        .ce    (sram_ce),
        .we    (sram_we),
        .addr  (sram_addr),
        .wdata (sram_wdata),
        .rdata (sram_rdata)
    );

    assign cap_push_grant = grant_vld && (grant_id == 4'd8);

    integer i;
    reg [3:0] rtx;
    reg       rx_drain_i;
    reg       tx_fill_i;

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
            // Default partition after reset: 8 lane rings x 96 B + capture 256 B + spare 0 B = 1024 B
            for (i = 0; i < NR; i = i + 1) begin
                if (i < 8) begin
                    r_base[i] <= i * 10'd16;   // 31 Dec 2026: default 8 x 16 B (128 B pool)
                    r_size[i] <= 11'd16;
                end else if (i == 8) begin
                    r_base[i] <= 10'd0;
                    r_size[i] <= 11'd0;
                end else begin
                    r_base[i] <= 10'd0;
                    r_size[i] <= 11'd0;
                end
                r_wr_ptr[i]     <= 10'd0;
                r_rd_ptr[i]     <= 10'd0;
                r_level[i]      <= 11'd0;
                r_marked[i]     <= 1'b0;
                r_mark_ptr[i]   <= 10'd0;
                r_mark_held[i]  <= 11'd0;
                r_stage_held[i] <= 2'd0;
                r_tot_wr[i]     <= 10'd0;
            end
            for (i = 0; i < NLANES; i = i + 1) begin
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

            // ---- 1. Deliver registered SRAM read from previous cycle ----
            if (rd_pend) begin
                if (rd_kind == 2'd1) begin
                    host_rx_valid <= 1'b1;
                    host_rx_data  <= sram_rdata;
                end else if (rd_kind == 2'd2) begin
                    host_peek_valid <= 1'b1;
                    host_peek_data  <= sram_rdata;
                end
                // rd_kind == 2'd0 handled jointly with lane_tx_pop below
            end

            // ---- 2. Ring configuration update ----
            if (ring_cfg_we && ring_cfg_idx < 4'd10) begin
                r_base[ring_cfg_idx] <= ring_cfg_base[9:0];
                r_size[ring_cfg_idx] <= ring_cfg_size;
            end
            if (ring_reset_ptrs) begin
                cap_overrun <= 1'b0;
                for (i = 0; i < NR; i = i + 1) begin
                    r_wr_ptr[i]     <= 10'd0;
                    r_rd_ptr[i]     <= 10'd0;
                    r_level[i]      <= 11'd0;
                    r_marked[i]     <= 1'b0;
                    r_mark_ptr[i]   <= 10'd0;
                    r_mark_held[i]  <= 11'd0;
                    r_stage_held[i] <= 2'd0;
                    r_tot_wr[i]     <= 10'd0;
                end
                for (i = 0; i < NLANES; i = i + 1) begin
                    tx_cnt[i] <= 2'd0;
                    rx_cnt[i] <= 2'd0;
                end
            end else begin
                // ---- 3. Execute arbiter grant ----
                if (grant_vld) begin
                    rr_ptr <= (grant_id == 4'd9) ? 4'd0 : (grant_id + 4'd1);
                    if (grant_id < 4'd4) begin
                        // Pop from TX ring into registered SRAM read pipeline
                        rtx = effr[grant_id[1:0]];
                        r_rd_ptr[rtx]     <= ptr_inc(r_rd_ptr[rtx], r_size[rtx]);
                        r_level[rtx]      <= r_level[rtx] - 11'd1;
                        r_stage_held[rtx] <= r_stage_held[rtx] + 2'd1;
                        if (r_marked[rtx])
                            r_mark_held[rtx] <= r_mark_held[rtx] + 11'd1;
                        rd_pend <= 1'b1;
                        rd_kind <= 2'd0;
                        rd_lane <= grant_id[1:0];
                    end else if (grant_id < 4'd8) begin
                        // Drain RX staging byte into RX ring
                        if (space_nz[grant_id]) begin
                            r_wr_ptr[grant_id] <= ptr_inc(r_wr_ptr[grant_id], r_size[grant_id]);
                            r_level[grant_id]  <= r_level[grant_id] + 11'd1;
                            r_tot_wr[grant_id] <= r_tot_wr[grant_id] + 10'd1;
                        end else begin
                            rx_ovf_pulse[grant_id[1:0]] <= 1'b1;
                        end
                    end else if (grant_id == 4'd8) begin
                        if (space_nz[4'd8]) begin
                            r_wr_ptr[8] <= ptr_inc(r_wr_ptr[8], r_size[8]);
                            r_level[8]  <= r_level[8] + 11'd1;
                            r_tot_wr[8] <= r_tot_wr[8] + 10'd1;
                        end else begin
                            cap_overrun <= 1'b1;
                        end
                    end else begin
                        // Host grant
                        if (host_peek_eff) begin
                            rd_pend <= 1'b1;
                            rd_kind <= 2'd2;
                        end else if (host_tx_eff) begin
                            host_tx_ack <= 1'b1;
                            if (space_nz[host_tx_ring]) begin
                                r_wr_ptr[host_tx_ring] <= ptr_inc(r_wr_ptr[host_tx_ring], r_size[host_tx_ring]);
                                r_level[host_tx_ring]  <= r_level[host_tx_ring] + 11'd1;
                                r_tot_wr[host_tx_ring] <= r_tot_wr[host_tx_ring] + 10'd1;
                            end
                        end else if (host_rx_eff) begin
                            if (r_level[host_rx_ring] > 11'd0) begin
                                r_rd_ptr[host_rx_ring] <= ptr_inc(r_rd_ptr[host_rx_ring], r_size[host_rx_ring]);
                                r_level[host_rx_ring]  <= r_level[host_rx_ring] - 11'd1;
                                rd_pend                <= 1'b1;
                                rd_kind                <= 2'd1;
                            end else begin
                                host_rx_valid <= 1'b1;
                                host_rx_data  <= 8'd0;
                            end
                        end
                    end
                end

                // ---- 4. Per-lane TX/RX staging buffer updates & TXMARK/REWIND/COMMIT ----
                for (i = 0; i < NLANES; i = i + 1) begin
                    rtx       = effr[i[1:0]];
                    tx_fill_i = rd_pend && (rd_kind == 2'd0) && (rd_lane == i[1:0]);
                    rx_drain_i = grant_vld && (grant_id == (4'd4 + i[3:0]));

                    // TXMARK / TXREWIND / TXCOMMIT
                    if (lane_tx_mark[i]) begin
                        r_mark_ptr[rtx]  <= ptr_sub2(r_rd_ptr[rtx], r_stage_held[rtx], r_size[rtx]);
                        r_mark_held[rtx] <= {9'd0, r_stage_held[rtx]};
                        r_marked[rtx]    <= 1'b1;
                    end else if (lane_tx_commit[i]) begin
                        r_marked[rtx]    <= 1'b0;
                        r_mark_held[rtx] <= 11'd0;
                    end

                    if (lane_tx_rewind[i]) begin
                        if (r_marked[rtx]) begin
                            r_rd_ptr[rtx]     <= r_mark_ptr[rtx];
                            r_level[rtx]      <= r_level[rtx] + r_mark_held[rtx];
                            r_mark_held[rtx]  <= 11'd0;
                            r_stage_held[rtx] <= 2'd0;
                        end
                        tx_cnt[i] <= 2'd0;
                    end else begin
                        // Update TX staging buffer (push from SRAM + pop by lane)
                        if (lane_tx_pop[i] && r_stage_held[rtx] > 2'd0) begin
                            // Account for simultaneous arbiter refill increment
                            if (!(grant_vld && grant_id == i[3:0]))
                                r_stage_held[rtx] <= r_stage_held[rtx] - 2'd1;
                            else
                                r_stage_held[rtx] <= r_stage_held[rtx];
                        end
                        if (tx_fill_i && lane_tx_pop[i]) begin
                            if (tx_cnt[i] == 2'd1) begin
                                tx_s0[i]  <= sram_rdata;
                                tx_cnt[i] <= 2'd1;
                            end else if (tx_cnt[i] == 2'd2) begin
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

                    // Update RX staging buffer (push by lane + drain to SRAM)
                    if (lane_rx_push[i] && rx_drain_i) begin
                        if (rx_cnt[i] == 2'd1) begin
                            rx_s0[i]  <= lane_rx_data[i*8 +: 8];
                            rx_cnt[i] <= 2'd1;
                        end else if (rx_cnt[i] == 2'd2) begin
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
            wire [3:0] r_src = effr[g];
            assign lane_tx_stage_vld[g]           = (tx_cnt[g] != 2'd0);
            assign lane_tx_stage_cnt[g*2 +: 2]    = tx_cnt[g];
            assign lane_tx_stage_data[g*8 +: 8]   = tx_s0[g];
            assign lane_tx_avail_bytes[g*11 +: 11]= r_level[r_src] + {9'd0, tx_cnt[g]};
            assign lane_rx_overrun[g]             = rx_ovf_pulse[g];
            assign lane_rx_pos[g*10 +: 10]        = r_tot_wr[4 + g] + {8'd0, rx_cnt[g]};
            assign tx_ring_level[g*11 +: 11]      = r_level[g];
            assign rx_ring_level[g*11 +: 11]      = r_level[4 + g];
        end
    endgenerate
endmodule
