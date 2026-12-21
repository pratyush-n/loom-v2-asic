// Block 13: LOOM v2 Listener ("ear").
// - 2 independent channels tapping any of the 24 sources (P0..P19 + V0..V3) without owning them.
// - Per-channel programmable glitch filter (G = 0..15 cycles; constant 2+G latency reported).
// - Shared free-running prescaler (1, 16, 256, 4096).
// - 4-entry 24-bit event queue draining 3-byte records into Capture Ring 8.
// - Per-channel exact 16-bit statistics (edge_count, min_high, min_low, max_interval, sync_span)
//   updated on EVERY accepted edge even if event queue overflows (Formal property #8).
// - Shared 16-cycle restoring auto-baud divider computing {div[7:0], inc[15:0]} with <=0.2% error
//   across 24..65,535 cycles/bit (shortest-pulse mode & sync mode over K edges / M bits).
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
    input  wire        cfg_ch,           // 0 or 1
    input  wire [2:0]  cfg_addr,         // 0=ctrl/tap, 1=glitch/presc, 2=sync_k/sync_m
    input  wire [7:0]  cfg_data,

    // Lane CTL LISTEN (start/stop/clear channel)
    input  wire        ctl_listen_en,
    input  wire        ctl_listen_ch,
    input  wire        ctl_listen_run,
    input  wire        ctl_listen_clr,

    // Lane CTL AUTOBAUD request
    input  wire        ab_req,
    input  wire [1:0]  ab_lane,
    input  wire        ab_ch,
    input  wire        ab_prof,
    input  wire        ab_mode,          // 0=shortest-pulse, 1=sync
    input  wire [3:0]  ab_m_ovr,         // 0=use channel sync_m, else 1..15
    output wire        ab_busy,
    output reg         ab_done,
    output reg  [1:0]  ab_done_lane,
    output reg         ab_done_prof,
    output reg  [7:0]  ab_res_div,
    output reg  [15:0] ab_res_inc,

    // Capture ring 8 drain interface (to ring_sram requester 8)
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
    output reg         queue_ovf
);
    // Shared prescaler (0=1, 1=16, 2=256, 3=4096)
    reg [1:0]  presc_sel;
    reg [11:0] presc_cnt;
    wire       tick = (presc_cnt == 12'd0);
    wire [11:0] presc_reload = (presc_sel == 2'd0) ? 12'd0 :
                               (presc_sel == 2'd1) ? 12'd15 :
                               (presc_sel == 2'd2) ? 12'd255 : 12'd4095;

    // Per-channel config & state (2 channels)
    reg        ch_en         [0:1];
    reg [4:0]  ch_tap        [0:1];
    reg [3:0]  ch_glitch     [0:1];
    reg [7:0]  ch_sync_k     [0:1];
    reg [3:0]  ch_sync_m     [0:1];
    reg        ch_filt_init  [0:1];
    reg        ch_filt_lvl   [0:1];
    reg [3:0]  ch_filt_cnt   [0:1];
    reg        ch_seen_first [0:1];
    reg [15:0] ch_ivl        [0:1];
    reg        ch_sat        [0:1];
    reg [15:0] ch_ecnt       [0:1];
    reg [15:0] ch_min_hi     [0:1];
    reg [15:0] ch_min_lo     [0:1];
    reg [15:0] ch_max_iv     [0:1];
    reg [19:0] ch_sync_span  [0:1];
    reg [7:0]  ch_sync_edges [0:1];

    // 4-entry 24-bit event queue + 2-bit byte index (0..2)
    reg [23:0] ev_mem [0:3];
    reg [1:0]  ev_rd;
    reg [1:0]  ev_wr;
    reg [2:0]  ev_cnt;
    reg [1:0]  byte_idx;

    wire [23:0] ev_head = ev_mem[ev_rd];
    assign cap_push_req  = (ev_cnt != 3'd0);
    assign cap_push_data = (byte_idx == 2'd0) ? ev_head[7:0]   :
                           (byte_idx == 2'd1) ? ev_head[15:8]  : ev_head[23:16];

    assign ch0_edge_cnt = ch_ecnt[0];
    assign ch0_min_high = ch_min_hi[0];
    assign ch0_min_low  = ch_min_lo[0];
    assign ch0_max_ivl  = ch_max_iv[0];
    assign ch1_edge_cnt = ch_ecnt[1];
    assign ch1_min_high = ch_min_hi[1];
    assign ch1_min_low  = ch_min_lo[1];
    assign ch1_max_ivl  = ch_max_iv[1];

    // Shared 16-cycle restoring auto-baud divider
    reg        div_busy;
    reg [4:0]  div_step;      // counts 16 down to 0
    reg [1:0]  div_lane_r;
    reg        div_prof_r;
    reg [7:0]  div_out_r;
    reg [23:0] div_rem;       // remainder
    reg [23:0] div_den;       // denominator (T_total_cycles)
    reg [15:0] div_num_sh;    // numerator shifted out MSB-first
    reg [15:0] div_quot;

    assign ab_busy = div_busy;

    // Combinational edge detection for both channels
    reg [1:0]  ch_edge;
    reg [1:0]  ch_new_lvl;
    reg [15:0] ch_ivl_now [0:1];
    reg [1:0]  ch_sat_now;
    reg [23:0] ch_rec [0:1];
    reg        tap_v;
    integer cc, c;
    always @* begin
        ch_edge       = 2'b00;
        ch_new_lvl    = 2'b00;
        ch_ivl_now[0] = 16'd0;
        ch_ivl_now[1] = 16'd0;
        ch_sat_now    = 2'b00;
        ch_rec[0]     = 24'd0;
        ch_rec[1]     = 24'd0;
        for (cc = 0; cc < 2; cc = cc + 1) begin
            tap_v = (ch_tap[cc] < 5'd24) ? src_now[ch_tap[cc]] : 1'b1;
            ch_new_lvl[cc] = tap_v;
            if (tick && ch_seen_first[cc]) begin
                if (ch_ivl[cc] == 16'hFFFF) begin
                    ch_ivl_now[cc] = 16'hFFFF;
                    ch_sat_now[cc] = 1'b1;
                end else begin
                    ch_ivl_now[cc] = ch_ivl[cc] + 16'd1;
                    ch_sat_now[cc] = ch_sat[cc];
                end
            end else begin
                ch_ivl_now[cc] = ch_ivl[cc];
                ch_sat_now[cc] = ch_sat[cc];
            end
            if (ch_en[cc] && (ch_tap[cc] < 5'd24) && ch_filt_init[cc]) begin
                if (tap_v != ch_filt_lvl[cc]) begin
                    if ((ch_glitch[cc] == 4'd0) || ({1'b0, ch_filt_cnt[cc]} + 5'd1 >= {1'b0, ch_glitch[cc]})) begin
                        ch_edge[cc] = 1'b1;
                    end
                end
            end
            ch_rec[cc] = {ch_sat_now[cc], tap_v, cc[0], ch_glitch[cc], queue_ovf, ch_ivl_now[cc]};
        end
    end

    // Combinational auto-baud setup when ab_req fires
    reg [19:0] ab_ticks;
    reg [23:0] ab_t_cyc;
    reg [3:0]  ab_m_eff;
    reg [15:0] ab_t_bit;
    reg [7:0]  ab_div_calc;
    reg [23:0] ab_num_top;
    reg [15:0] ab_short;

    always @* begin
        ab_short = (ch_min_hi[ab_ch] < ch_min_lo[ab_ch]) ? ch_min_hi[ab_ch] : ch_min_lo[ab_ch];
        ab_m_eff = (ab_m_ovr != 4'd0) ? ab_m_ovr : ((ch_sync_m[ab_ch] != 4'd0) ? ch_sync_m[ab_ch] : 4'd8);
        if (ab_mode) begin
            ab_ticks = (ch_sync_span[ab_ch] != 20'd0) ? ch_sync_span[ab_ch] : 20'd192;
        end else begin
            ab_ticks = (ab_short != 16'hFFFF) ? {4'd0, ab_short} : 20'd24;
            ab_m_eff = 4'd1;
        end
        // Scale by prescaler (1, 16, 256, 4096)
        case (presc_sel)
            2'd0: ab_t_cyc = {4'd0, ab_ticks};
            2'd1: ab_t_cyc = {ab_ticks, 4'd0};
            2'd2: ab_t_cyc = {ab_ticks[15:0], 8'd0};
            default: ab_t_cyc = {ab_ticks[11:0], 12'd0};
        endcase
        if (ab_t_cyc < ({16'd0, ab_m_eff} * 24'd24))
            ab_t_cyc = {16'd0, ab_m_eff} * 24'd24;
        // Approximate bit period for div = T_bit >> 8
        ab_t_bit    = (ab_m_eff == 4'd1) ? ab_t_cyc[15:0] :
                      (ab_m_eff == 4'd8) ? ab_t_cyc[18:3] :
                      (ab_t_cyc[19:0] / {16'd0, ab_m_eff});
        ab_div_calc = ab_t_bit[15:8];
        // Numerator = ((div + 1) * M) << 16; we feed upper bits into restoring divider
        ab_num_top  = ({15'd0, ab_div_calc} + 24'd1) * {20'd0, ab_m_eff};
    end

    // One restoring divider step (computes 1 quotient bit per cycle over 16 cycles)
    wire [24:0] div_rem_sh  = {div_rem, 1'b0};
    wire        div_ge      = (div_rem_sh >= {1'b0, div_den});
    wire [23:0] div_rem_nxt = div_ge ? (div_rem_sh[23:0] - div_den) : div_rem_sh[23:0];
    wire [15:0] div_q_nxt   = {div_quot[14:0], div_ge};
    // Round half-up on the final step
    wire        round_up    = ({div_rem_nxt, 1'b0} >= {1'b0, div_den});
    wire [16:0] final_inc   = {1'b0, div_q_nxt} + {16'd0, round_up};

    reg [1:0] ev_push_cnt;
    reg       ev_pop;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            presc_sel    <= 2'd0;
            presc_cnt    <= 12'd0;
            ev_rd        <= 2'd0;
            ev_wr        <= 2'd0;
            ev_cnt       <= 3'd0;
            byte_idx     <= 2'd0;
            queue_ovf    <= 1'b0;
            div_busy     <= 1'b0;
            div_step     <= 5'd0;
            div_lane_r   <= 2'd0;
            div_prof_r   <= 1'b0;
            div_out_r    <= 8'd0;
            div_rem      <= 24'd0;
            div_den      <= 24'd1;
            div_num_sh   <= 16'd0;
            div_quot     <= 16'd0;
            ab_done      <= 1'b0;
            ab_done_lane <= 2'd0;
            ab_done_prof <= 1'b0;
            ab_res_div   <= 8'd0;
            ab_res_inc   <= 16'd4096;
            for (c = 0; c < 4; c = c + 1) ev_mem[c] <= 24'd0;
            for (c = 0; c < 2; c = c + 1) begin
                ch_en[c]         <= 1'b0;
                ch_tap[c]        <= `LOOM_ROUTE_NONE;
                ch_glitch[c]     <= 4'd0;
                ch_sync_k[c]     <= 8'd8;
                ch_sync_m[c]     <= 4'd8;
                ch_filt_init[c]  <= 1'b0;
                ch_filt_lvl[c]   <= 1'b1;
                ch_filt_cnt[c]   <= 4'd0;
                ch_seen_first[c] <= 1'b0;
                ch_ivl[c]        <= 16'd0;
                ch_sat[c]        <= 1'b0;
                ch_ecnt[c]       <= 16'd0;
                ch_min_hi[c]     <= 16'hFFFF;
                ch_min_lo[c]     <= 16'hFFFF;
                ch_max_iv[c]     <= 16'd0;
                ch_sync_span[c]  <= 20'd0;
                ch_sync_edges[c] <= 8'd0;
            end
        end else begin
            ab_done <= 1'b0;

            // ---- 1. Shared prescaler ----
            presc_cnt <= tick ? presc_reload : (presc_cnt - 12'd1);

            // ---- 2. Host config writes ----
            if (cfg_we) begin
                case (cfg_addr)
                    3'd0: begin
                        ch_en[cfg_ch]  <= cfg_data[7];
                        ch_tap[cfg_ch] <= cfg_data[4:0];
                        ch_filt_init[cfg_ch] <= 1'b0;
                        ch_filt_cnt[cfg_ch]  <= 4'd0;
                        if (cfg_data[6]) begin
                            ch_ecnt[cfg_ch]       <= 16'd0;
                            ch_min_hi[cfg_ch]     <= 16'hFFFF;
                            ch_min_lo[cfg_ch]     <= 16'hFFFF;
                            ch_max_iv[cfg_ch]     <= 16'd0;
                            ch_sync_span[cfg_ch]  <= 20'd0;
                            ch_sync_edges[cfg_ch] <= 8'd0;
                            ch_seen_first[cfg_ch] <= 1'b0;
                            ch_ivl[cfg_ch]        <= 16'd0;
                            ch_sat[cfg_ch]        <= 1'b0;
                            queue_ovf             <= 1'b0;
                        end
                    end
                    3'd1: begin
                        ch_glitch[cfg_ch] <= cfg_data[3:0];
                        presc_sel         <= cfg_data[5:4];
                        presc_cnt         <= 12'd0;
                    end
                    3'd2: begin
                        ch_sync_k[cfg_ch] <= {4'd0, cfg_data[3:0]};
                        ch_sync_m[cfg_ch] <= cfg_data[7:4];
                    end
                    default: ;
                endcase
            end

            // ---- 3. Lane CTL LISTEN ----
            if (ctl_listen_en) begin
                ch_en[ctl_listen_ch] <= ctl_listen_run;
                if (ctl_listen_clr) begin
                    ch_ecnt[ctl_listen_ch]       <= 16'd0;
                    ch_min_hi[ctl_listen_ch]     <= 16'hFFFF;
                    ch_min_lo[ctl_listen_ch]     <= 16'hFFFF;
                    ch_max_iv[ctl_listen_ch]     <= 16'd0;
                    ch_sync_span[ctl_listen_ch]  <= 20'd0;
                    ch_sync_edges[ctl_listen_ch] <= 8'd0;
                    ch_seen_first[ctl_listen_ch] <= 1'b0;
                    ch_ivl[ctl_listen_ch]        <= 16'd0;
                    ch_sat[ctl_listen_ch]        <= 1'b0;
                end
            end

            // ---- 4. Per-channel glitch filter, interval timer, and EXACT statistics ----
            for (c = 0; c < 2; c = c + 1) begin
                if (ch_en[c] && (ch_tap[c] < 5'd24)) begin
                    if (!ch_filt_init[c]) begin
                        ch_filt_lvl[c]  <= src_now[ch_tap[c]];
                        ch_filt_cnt[c]  <= 4'd0;
                        ch_filt_init[c] <= 1'b1;
                    end else begin
                        if (ch_edge[c]) begin
                            ch_filt_lvl[c] <= ch_new_lvl[c];
                            ch_filt_cnt[c] <= 4'd0;
                            // Formal property #8: edge_count increments by EXACTLY 1 per accepted edge
                            ch_ecnt[c] <= ch_ecnt[c] + 16'd1;
                            if (ch_seen_first[c]) begin
                                if (!ch_new_lvl[c]) begin
                                    if (ch_ivl_now[c] < ch_min_hi[c]) ch_min_hi[c] <= ch_ivl_now[c];
                                end else begin
                                    if (ch_ivl_now[c] < ch_min_lo[c]) ch_min_lo[c] <= ch_ivl_now[c];
                                end
                                if (ch_ivl_now[c] > ch_max_iv[c]) ch_max_iv[c] <= ch_ivl_now[c];
                                if (ch_sync_edges[c] < ch_sync_k[c]) begin
                                    ch_sync_span[c]  <= ch_sync_span[c] + {4'd0, ch_ivl_now[c]};
                                    ch_sync_edges[c] <= ch_sync_edges[c] + 8'd1;
                                end
                            end
                            ch_seen_first[c] <= 1'b1;
                            ch_ivl[c]        <= 16'd0;
                            ch_sat[c]        <= 1'b0;
                        end else begin
                            if (src_now[ch_tap[c]] != ch_filt_lvl[c])
                                ch_filt_cnt[c] <= ch_filt_cnt[c] + 4'd1;
                            else
                                ch_filt_cnt[c] <= 4'd0;

                            if (tick && ch_seen_first[c]) begin
                                if (ch_ivl[c] == 16'hFFFF)
                                    ch_sat[c] <= 1'b1;
                                else
                                    ch_ivl[c] <= ch_ivl[c] + 16'd1;
                            end
                        end
                    end
                end
            end

            // ---- 5. 4-entry event queue push & byte-by-byte drain ----
            ev_pop = cap_push_grant && (ev_cnt != 3'd0) && (byte_idx == 2'd2);
            if (cap_push_grant && (ev_cnt != 3'd0)) begin
                if (byte_idx == 2'd2) begin
                    byte_idx <= 2'd0;
                    ev_rd    <= ev_rd + 2'd1;
                end else begin
                    byte_idx <= byte_idx + 2'd1;
                end
            end

            ev_push_cnt = 2'd0;
            if (ch_edge[0]) begin
                if ((ev_cnt - {2'd0, ev_pop}) < 3'd4) begin
                    ev_mem[ev_wr] <= ch_rec[0];
                    ev_push_cnt   = 2'd1;
                end else begin
                    queue_ovf <= 1'b1;
                end
            end
            if (ch_edge[1]) begin
                if ((ev_cnt + {1'b0, ev_push_cnt} - {2'd0, ev_pop}) < 3'd4) begin
                    ev_mem[ev_wr + ev_push_cnt] <= ch_rec[1];
                    ev_push_cnt = ev_push_cnt + 2'd1;
                end else begin
                    queue_ovf <= 1'b1;
                end
            end
            ev_wr  <= ev_wr + ev_push_cnt;
            ev_cnt <= ev_cnt + {1'b0, ev_push_cnt} - {2'd0, ev_pop};

            // ---- 6. Shared 16-cycle restoring auto-baud divider ----
            if (ab_req && !div_busy) begin
                div_busy   <= 1'b1;
                div_step   <= 5'd16;
                div_lane_r <= ab_lane;
                div_prof_r <= ab_prof;
                div_out_r  <= ab_div_calc;
                div_rem    <= ab_num_top; // integer part above 2^16
                div_den    <= ab_t_cyc;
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
