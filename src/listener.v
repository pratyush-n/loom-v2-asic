// Block 13: LOOM v2 Listener ("ear"), slim version (29 Dec 2026).
// - ONE channel tapping any of the 24 sources (P0..P19 + V0..V3) without owning them.
//   The channel-select bit in 0x9c LISTEN, CTL LISTEN and CTL AUTOBAUD is ignored: every
//   channel number refers to this one channel.
// - Programmable glitch filter (G = 0..15 cycles; constant 2+G latency reported).
// - Free-running prescaler (1, 16, 256, 4096).
// - Statistics: min_high, min_low and the sync span over K edges (what auto-baud needs).
// - Shared 16-cycle restoring auto-baud divider computing {div[7:0], inc[15:0]} with <=0.2% error
//   across 24..65,535 cycles/bit (shortest-pulse mode & sync mode over K edges / M bits).
//   The request is registered first (stats sampled on the request cycle), the T/M setup runs on
//   the next cycle, then 16 divider steps: the result is written back 18 cycles after the request.
// Cut from the 2-channel version to fit the 8x4 tile: channel 1, the 4-entry event queue and
// capture ring 8 records, edge_count and max_interval. Those outputs are kept on the port list
// (tied to 0) so 0xA0 STATS keeps its byte layout.
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module listener (
    input  wire        clk,
    input  wire        rst_n,

    // 24 synchronized sources (0..19=P0..P19, 20..23=V0..V3)
    input  wire [23:0] src_now,

    // Host configuration (0x9c LISTEN)
    input  wire        cfg_we,
    input  wire        cfg_ch,           // ignored (one channel)
    input  wire [2:0]  cfg_addr,         // 0=ctrl/tap, 1=glitch/presc, 2=sync_k/sync_m
    input  wire [7:0]  cfg_data,

    // Lane CTL LISTEN (start/stop/clear)
    input  wire        ctl_listen_en,
    input  wire        ctl_listen_ch,    // ignored
    input  wire        ctl_listen_run,
    input  wire        ctl_listen_clr,

    // Lane CTL AUTOBAUD request
    input  wire        ab_req,
    input  wire [1:0]  ab_lane,
    input  wire        ab_ch,            // ignored
    input  wire        ab_prof,
    input  wire        ab_mode,          // 0=shortest-pulse, 1=sync
    input  wire [3:0]  ab_m_ovr,         // 0=use sync_m, else 1..15
    output wire        ab_busy,
    output reg         ab_done,
    output reg  [1:0]  ab_done_lane,
    output reg         ab_done_prof,
    output reg  [7:0]  ab_res_div,
    output reg  [15:0] ab_res_inc,

    // Capture ring 8 interface (unused in the slim listener)
    output wire        cap_push_req,
    output wire [7:0]  cap_push_data,
    input  wire        cap_push_grant,

    // Statistics readback (0xA0 STATS)
    output wire [15:0] ch0_edge_cnt,
    output wire [15:0] ch0_min_high,
    output wire [15:0] ch0_min_low,
    output wire [15:0] ch0_max_ivl,
    output wire [15:0] ch1_edge_cnt,
    output wire [15:0] ch1_min_high,
    output wire [15:0] ch1_min_low,
    output wire [15:0] ch1_max_ivl,
    output wire        queue_ovf
);
    // Prescaler (0=1, 1=16, 2=256, 3=4096)
    reg [1:0]  presc_sel;
    reg [11:0] presc_cnt;
    wire       tick = (presc_cnt == 12'd0);
    wire [11:0] presc_reload = (presc_sel == 2'd0) ? 12'd0 :
                               (presc_sel == 2'd1) ? 12'd15 :
                               (presc_sel == 2'd2) ? 12'd255 : 12'd4095;

    // Channel config & state
    reg        en;
    reg [4:0]  tap;
    reg [3:0]  glitch;
    reg [7:0]  sync_k;
    reg [3:0]  sync_m;
    reg        filt_init;
    reg        filt_lvl;
    reg [3:0]  filt_cnt;
    reg        seen_first;
    reg [15:0] ivl;
    reg [15:0] min_hi;
    reg [15:0] min_lo;
    reg [19:0] sync_span;
    reg [7:0]  sync_edges;

    assign cap_push_req  = 1'b0;
    assign cap_push_data = 8'd0;
    assign queue_ovf     = 1'b0;
    assign ch0_edge_cnt  = 16'd0;
    assign ch0_min_high  = min_hi;
    assign ch0_min_low   = min_lo;
    assign ch0_max_ivl   = 16'd0;
    assign ch1_edge_cnt  = 16'd0;
    assign ch1_min_high  = 16'd0;
    assign ch1_min_low   = 16'd0;
    assign ch1_max_ivl   = 16'd0;

    // Edge detection
    wire        tap_ok  = (tap < 5'd24);
    wire        tap_v   = tap_ok ? src_now[tap] : 1'b1;
    wire        active  = en && tap_ok;
    wire        edge_now = active && filt_init && (tap_v != filt_lvl) &&
                           ((glitch == 4'd0) || ({1'b0, filt_cnt} + 5'd1 >= {1'b0, glitch}));
    wire [15:0] ivl_now = (tick && seen_first && (ivl != 16'hFFFF)) ? (ivl + 16'd1) : ivl;
    wire        clr_stats = (cfg_we && (cfg_addr == 3'd0) && cfg_data[6]) ||
                            (ctl_listen_en && ctl_listen_clr);

    // ---- Auto-baud stage 0: sample stats on the request cycle (cheap logic only) ----
    reg [19:0] ab_ticks;
    reg [23:0] ab_t_cyc;
    reg [3:0]  ab_m_eff;
    reg [15:0] ab_short;
    always @* begin
        ab_short = (min_hi < min_lo) ? min_hi : min_lo;
        ab_m_eff = (ab_m_ovr != 4'd0) ? ab_m_ovr : ((sync_m != 4'd0) ? sync_m : 4'd8);
        if (ab_mode) begin
            ab_ticks = (sync_span != 20'd0) ? sync_span : 20'd192;
        end else begin
            ab_ticks = (ab_short != 16'hFFFF) ? {4'd0, ab_short} : 20'd24;
            ab_m_eff = 4'd1;
        end
        case (presc_sel)
            2'd0: ab_t_cyc = {4'd0, ab_ticks};
            2'd1: ab_t_cyc = {ab_ticks, 4'd0};
            2'd2: ab_t_cyc = {ab_ticks[15:0], 8'd0};
            default: ab_t_cyc = {ab_ticks[11:0], 12'd0};
        endcase
        if (ab_t_cyc < ({16'd0, ab_m_eff} * 24'd24))
            ab_t_cyc = {16'd0, ab_m_eff} * 24'd24;
    end

    // ---- Auto-baud stage 1: T/M and numerator from the registered request ----
    reg        ab_pend;
    reg [23:0] ab_t_q;
    reg [3:0]  ab_m_q;
    reg [1:0]  ab_lane_q;
    reg        ab_prof_q;
    wire [15:0] ab_t_bit    = (ab_m_q == 4'd1) ? ab_t_q[15:0] :
                              (ab_m_q == 4'd8) ? ab_t_q[18:3] :
                              (ab_t_q[19:0] / {16'd0, ab_m_q});
    wire [7:0]  ab_div_calc = ab_t_bit[15:8];
    // Numerator = ((div + 1) * M) << 16; the upper bits seed the restoring divider
    wire [12:0] ab_num_top  = ({5'd0, ab_div_calc} + 13'd1) * {9'd0, ab_m_q};

    // ---- Restoring divider (1 quotient bit per cycle over 16 cycles) ----
    reg        div_busy;
    reg [4:0]  div_step;
    reg [1:0]  div_lane_r;
    reg        div_prof_r;
    reg [7:0]  div_out_r;
    reg [23:0] div_rem;
    reg [23:0] div_den;
    reg [15:0] div_quot;

    assign ab_busy = ab_pend | div_busy;

    wire [24:0] div_rem_sh  = {div_rem, 1'b0};
    wire        div_ge      = (div_rem_sh >= {1'b0, div_den});
    wire [23:0] div_rem_nxt = div_ge ? (div_rem_sh[23:0] - div_den) : div_rem_sh[23:0];
    wire [15:0] div_q_nxt   = {div_quot[14:0], div_ge};
    wire        round_up    = ({div_rem_nxt, 1'b0} >= {1'b0, div_den});
    wire [16:0] final_inc   = {1'b0, div_q_nxt} + {16'd0, round_up};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            presc_sel    <= 2'd0;
            presc_cnt    <= 12'd0;
            en           <= 1'b0;
            tap          <= `LOOM_ROUTE_NONE;
            glitch       <= 4'd0;
            sync_k       <= 8'd8;
            sync_m       <= 4'd8;
            filt_init    <= 1'b0;
            filt_lvl     <= 1'b1;
            filt_cnt     <= 4'd0;
            seen_first   <= 1'b0;
            ivl          <= 16'd0;
            min_hi       <= 16'hFFFF;
            min_lo       <= 16'hFFFF;
            sync_span    <= 20'd0;
            sync_edges   <= 8'd0;
            ab_pend      <= 1'b0;
            ab_t_q       <= 24'd0;
            ab_m_q       <= 4'd1;
            ab_lane_q    <= 2'd0;
            ab_prof_q    <= 1'b0;
            div_busy     <= 1'b0;
            div_step     <= 5'd0;
            div_lane_r   <= 2'd0;
            div_prof_r   <= 1'b0;
            div_out_r    <= 8'd0;
            div_rem      <= 24'd0;
            div_den      <= 24'd1;
            div_quot     <= 16'd0;
            ab_done      <= 1'b0;
            ab_done_lane <= 2'd0;
            ab_done_prof <= 1'b0;
            ab_res_div   <= 8'd0;
            ab_res_inc   <= 16'd4096;
        end else begin
            ab_done   <= 1'b0;
            presc_cnt <= tick ? presc_reload : (presc_cnt - 12'd1);

            // ---- Glitch filter, interval timer, statistics ----
            if (active) begin
                if (!filt_init) begin
                    filt_lvl  <= tap_v;
                    filt_cnt  <= 4'd0;
                    filt_init <= 1'b1;
                end else if (edge_now) begin
                    filt_lvl <= tap_v;
                    filt_cnt <= 4'd0;
                    if (seen_first) begin
                        if (!tap_v) begin
                            if (ivl_now < min_hi) min_hi <= ivl_now;
                        end else begin
                            if (ivl_now < min_lo) min_lo <= ivl_now;
                        end
                        if (sync_edges < sync_k) begin
                            sync_span  <= sync_span + {4'd0, ivl_now};
                            sync_edges <= sync_edges + 8'd1;
                        end
                    end
                    seen_first <= 1'b1;
                    ivl        <= 16'd0;
                end else begin
                    filt_cnt <= (tap_v != filt_lvl) ? (filt_cnt + 4'd1) : 4'd0;
                    ivl      <= ivl_now;
                end
            end

            // ---- Host config writes (after the datapath so they win) ----
            if (cfg_we) begin
                case (cfg_addr)
                    3'd0: begin
                        en        <= cfg_data[7];
                        tap       <= cfg_data[4:0];
                        filt_init <= 1'b0;
                        filt_cnt  <= 4'd0;
                    end
                    3'd1: begin
                        glitch    <= cfg_data[3:0];
                        presc_sel <= cfg_data[5:4];
                        presc_cnt <= 12'd0;
                    end
                    3'd2: begin
                        sync_k <= {4'd0, cfg_data[3:0]};
                        sync_m <= cfg_data[7:4];
                    end
                    default: ;
                endcase
            end

            // ---- Lane CTL LISTEN ----
            if (ctl_listen_en)
                en <= ctl_listen_run;

            if (clr_stats) begin
                min_hi     <= 16'hFFFF;
                min_lo     <= 16'hFFFF;
                sync_span  <= 20'd0;
                sync_edges <= 8'd0;
                seen_first <= 1'b0;
                ivl        <= 16'd0;
            end

            // ---- Auto-baud ----
            if (ab_req && !ab_pend && !div_busy) begin
                ab_pend   <= 1'b1;
                ab_t_q    <= ab_t_cyc;
                ab_m_q    <= ab_m_eff;
                ab_lane_q <= ab_lane;
                ab_prof_q <= ab_prof;
            end else if (ab_pend) begin
                ab_pend    <= 1'b0;
                div_busy   <= 1'b1;
                div_step   <= 5'd16;
                div_lane_r <= ab_lane_q;
                div_prof_r <= ab_prof_q;
                div_out_r  <= ab_div_calc;
                div_rem    <= {11'd0, ab_num_top};
                div_den    <= ab_t_q;
                div_quot   <= 16'd0;
            end else if (div_busy) begin
                div_rem  <= div_rem_nxt;
                div_quot <= div_q_nxt;
                if (div_step == 5'd1) begin
                    div_busy     <= 1'b0;
                    ab_done      <= 1'b1;
                    ab_done_lane <= div_lane_r;
                    ab_done_prof <= div_prof_r;
                    ab_res_div   <= div_out_r;
                    ab_res_inc   <= final_inc[16] ? 16'd0 :
                                    (final_inc[15:0] == 16'd0 ? 16'd1 : final_inc[15:0]);
                end
                div_step <= div_step - 5'd1;
            end
        end
    end
endmodule
