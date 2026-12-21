// Block 2: LOOM v2 Host SPI Target Port (Mode 0, oversampled in 60 MHz domain, <= 15 MHz HSCK)
// and Full Command Decoder (0x1L CFG, 0x20 IMEM, 0x30 RING, 0x4m RUN, 0x5L STREAM, 0x6r SELRX,
// 0x7x STATUS, 0x80 ROUTE, 0x9c LISTEN, 0xA0 STATS, 0xB0 PEEK).
// Zero clock-domain crossings (HSCK, HCS_n, HMOSI go through 2-FF synchronizers).
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module host_spi #(
    parameter NLANES = 4
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Raw SPI target pins (ui_in[0]=HSCK, ui_in[1]=HCS_n, ui_in[2]=HMOSI; uo_out[0]=HMISO)
    input  wire                    hsck_in,
    input  wire                    hcs_n_in,
    input  wire                    hmosi_in,
    output reg                     hmiso_out,

    // 0x1L CFG -> cfg_regs
    output reg                     cfg_we,
    output reg  [3:0]              cfg_lane,
    output reg  [5:0]              cfg_addr,
    output reg  [7:0]              cfg_data,

    // 0x20 IMEM & 0xB0 PEEK (IMEM) -> fixed_fetch
    output reg                     imem_we,
    output reg                     imem_re,
    output reg  [7:0]              imem_addr,
    output reg  [15:0]             imem_wdata,
    input  wire [15:0]             imem_rdata,
    input  wire                    imem_rvalid,

    // 0x30 RING -> ring_sram
    output reg                     ring_cfg_we,
    output reg  [3:0]              ring_cfg_idx,
    output reg  [10:0]             ring_cfg_base,
    output reg  [10:0]             ring_cfg_size,
    output reg                     ring_reset_ptrs,

    // 0x4m RUN -> lanes & fixed_fetch
    output reg  [NLANES-1:0]       lane_start,
    output reg  [NLANES*8-1:0]     lane_start_pc,
    output reg                     lane_stop_all,

    // 0x5L STREAM & 0xB0 PEEK (RING) -> ring_sram
    output reg                     host_tx_req,
    output reg  [3:0]              host_tx_ring,
    output reg  [7:0]              host_tx_data,
    input  wire                    host_tx_ack,

    output reg                     host_rx_req,
    output reg  [3:0]              host_rx_ring,
    input  wire                    host_rx_valid,
    input  wire [7:0]              host_rx_data,

    output reg                     host_peek_req,
    output reg  [9:0]              host_peek_addr,
    input  wire                    host_peek_valid,
    input  wire [7:0]              host_peek_data,

    // 0x6r SELRX -> cfg_regs
    output reg                     selrx_we,
    output reg  [3:0]              selrx_val,
    input  wire [3:0]              selrx_q,

    // 0x7x STATUS -> cfg_regs & lanes
    output reg  [NLANES-1:0]       stat_pop,
    input  wire [NLANES*8-1:0]     lane_pcs,
    input  wire [NLANES*11-1:0]    lane_flags,
    input  wire [NLANES*2-1:0]     stat_count,
    input  wire [NLANES*16-1:0]    stat_head_word,
    input  wire [NLANES*10-1:0]    stat_head_pos,
    input  wire [NLANES*11-1:0]    rx_ring_level,
    input  wire [NLANES*11-1:0]    tx_ring_level,
    input  wire [10:0]             cap_ring_level,

    // 0x80 ROUTE -> route_table
    output reg                     owner_we,
    output reg  [4:0]              owner_pin,
    output reg  [2:0]              owner_val,

    // 0x9c LISTEN & 0xA0 STATS -> listener
    output reg                     listen_cfg_we,
    output reg                     listen_cfg_ch,
    output reg  [2:0]              listen_cfg_addr,
    output reg  [7:0]              listen_cfg_data,
    input  wire [15:0]             ch0_edge_cnt,
    input  wire [15:0]             ch0_min_high,
    input  wire [15:0]             ch0_min_low,
    input  wire [15:0]             ch0_max_ivl,
    input  wire [15:0]             ch1_edge_cnt,
    input  wire [15:0]             ch1_min_high,
    input  wire [15:0]             ch1_min_low,
    input  wire [15:0]             ch1_max_ivl,
    input  wire                    listen_ovf
);
    // 2-FF synchronizers + edge detect on SPI inputs
    reg [2:0] sck_s, cs_s, mosi_s;
    wire cs_low   = ~cs_s[1];
    wire cs_fall  = ~cs_s[1] & cs_s[2];
    wire sck_rise = sck_s[1] & ~sck_s[2];
    wire sck_fall = ~sck_s[1] & sck_s[2];
    wire mosi_bit = mosi_s[1];

    // SPI byte shift registers
    reg [2:0] bit_cnt;
    reg [7:0] rx_sh;
    reg [7:0] tx_sh;
    reg [7:0] tx_next;
    reg       byte_done;
    reg [7:0] rx_byte;

    // Command FSM state
    reg        have_cmd;
    reg [7:0]  cmd;
    reg [7:0]  sub_idx;
    reg [7:0]  tmp_lo;
    reg [10:0] ring_acc_base;
    reg [3:0]  run_mask_rem;
    reg [1:0]  run_cur_lane;
    reg        peek_sel_ring;

    // Effective RX ring index for STREAM (0..3 -> lane RX rings 4..7, 4 -> capture 8, 5 -> spare 9)
    wire [3:0] stream_rx_ring = (selrx_q < 4'd4) ? (4'd4 + selrx_q) :
                                (selrx_q == 4'd4) ? 4'd8 : 4'd9;

    // Combinational STATUS / STATS byte mux (indexed by next_sub_idx when have_cmd)
    reg [7:0] status_mux_byte;
    reg [7:0] stats_mux_byte;
    wire [1:0] st_lane = have_cmd ? cmd[1:0] : rx_byte[1:0];
    wire [7:0] rd_idx  = have_cmd ? (sub_idx + 8'd1) : 8'd0;

    always @* begin
        case (rd_idx[3:0])
            4'd0:  status_mux_byte = lane_pcs[st_lane*8 +: 8];
            4'd1:  status_mux_byte = lane_flags[st_lane*11 +: 8];
            4'd2:  status_mux_byte = {3'd0, stat_count[st_lane*2 +: 2], lane_flags[st_lane*11 + 8 +: 3]};
            4'd3:  status_mux_byte = stat_head_word[st_lane*16 +: 8];
            4'd4:  status_mux_byte = stat_head_word[st_lane*16 + 8 +: 8];
            4'd5:  status_mux_byte = stat_head_pos[st_lane*10 +: 8];
            4'd6:  status_mux_byte = {6'd0, stat_head_pos[st_lane*10 + 8 +: 2]};
            4'd7:  status_mux_byte = rx_ring_level[st_lane*11 +: 8];
            4'd8:  status_mux_byte = {5'd0, rx_ring_level[st_lane*11 + 8 +: 3]};
            4'd9:  status_mux_byte = tx_ring_level[st_lane*11 +: 8];
            4'd10: status_mux_byte = {5'd0, tx_ring_level[st_lane*11 + 8 +: 3]};
            4'd11: status_mux_byte = cap_ring_level[7:0];
            4'd12: status_mux_byte = {5'd0, cap_ring_level[10:8]};
            default: status_mux_byte = 8'd0;
        endcase

        case (rd_idx[4:0])
            5'd0:  stats_mux_byte = ch0_edge_cnt[7:0];
            5'd1:  stats_mux_byte = ch0_edge_cnt[15:8];
            5'd2:  stats_mux_byte = ch0_min_high[7:0];
            5'd3:  stats_mux_byte = ch0_min_high[15:8];
            5'd4:  stats_mux_byte = ch0_min_low[7:0];
            5'd5:  stats_mux_byte = ch0_min_low[15:8];
            5'd6:  stats_mux_byte = ch0_max_ivl[7:0];
            5'd7:  stats_mux_byte = ch0_max_ivl[15:8];
            5'd8:  stats_mux_byte = ch1_edge_cnt[7:0];
            5'd9:  stats_mux_byte = ch1_edge_cnt[15:8];
            5'd10: stats_mux_byte = ch1_min_high[7:0];
            5'd11: stats_mux_byte = ch1_min_high[15:8];
            5'd12: stats_mux_byte = ch1_min_low[7:0];
            5'd13: stats_mux_byte = ch1_min_low[15:8];
            5'd14: stats_mux_byte = ch1_max_ivl[7:0];
            5'd15: stats_mux_byte = ch1_max_ivl[15:8];
            5'd16: stats_mux_byte = {7'd0, listen_ovf};
            default: stats_mux_byte = 8'd0;
        endcase
    end

    integer k;
    reg [1:0] next_run_ln;
    reg       found_run;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_s           <= 3'd0;
            cs_s            <= 3'b111;
            mosi_s          <= 3'd0;
            hmiso_out       <= 1'b0;
            bit_cnt         <= 3'd0;
            rx_sh           <= 8'd0;
            tx_sh           <= 8'd0;
            tx_next         <= 8'd0;
            byte_done       <= 1'b0;
            rx_byte         <= 8'd0;
            have_cmd        <= 1'b0;
            cmd             <= 8'd0;
            sub_idx         <= 8'd0;
            tmp_lo          <= 8'd0;
            ring_acc_base   <= 11'd0;
            run_mask_rem    <= 4'd0;
            run_cur_lane    <= 2'd0;
            peek_sel_ring   <= 1'b0;
            cfg_we          <= 1'b0; cfg_lane <= 4'd0; cfg_addr <= 6'd0; cfg_data <= 8'd0;
            imem_we         <= 1'b0; imem_re <= 1'b0; imem_addr <= 8'd0; imem_wdata <= 16'd0;
            ring_cfg_we     <= 1'b0; ring_cfg_idx <= 4'd0; ring_cfg_base <= 11'd0; ring_cfg_size <= 11'd0;
            ring_reset_ptrs <= 1'b0;
            lane_start      <= {NLANES{1'b0}};
            lane_start_pc   <= {(NLANES*8){1'b0}};
            lane_stop_all   <= 1'b0;
            host_tx_req     <= 1'b0; host_tx_ring <= 4'd0; host_tx_data <= 8'd0;
            host_rx_req     <= 1'b0; host_rx_ring <= 4'd0;
            host_peek_req   <= 1'b0; host_peek_addr <= 10'd0;
            selrx_we        <= 1'b0; selrx_val <= 4'd0;
            stat_pop        <= {NLANES{1'b0}};
            owner_we        <= 1'b0; owner_pin <= 5'd0; owner_val <= `LOOM_OWNER_NONE;
            listen_cfg_we   <= 1'b0; listen_cfg_ch <= 1'b0; listen_cfg_addr <= 3'd0; listen_cfg_data <= 8'd0;
        end else begin
            // Default 1-cycle pulses low
            sck_s           <= {sck_s[1:0],  hsck_in};
            cs_s            <= {cs_s[1:0],   hcs_n_in};
            mosi_s          <= {mosi_s[1:0], hmosi_in};
            byte_done       <= 1'b0;
            cfg_we          <= 1'b0;
            imem_we         <= 1'b0;
            imem_re         <= 1'b0;
            ring_cfg_we     <= 1'b0;
            ring_reset_ptrs <= 1'b0;
            lane_start      <= {NLANES{1'b0}};
            lane_stop_all   <= 1'b0;
            selrx_we        <= 1'b0;
            stat_pop        <= {NLANES{1'b0}};
            owner_we        <= 1'b0;
            listen_cfg_we   <= 1'b0;

            if (host_tx_ack)     host_tx_req   <= 1'b0;
            if (host_rx_valid)   begin host_rx_req   <= 1'b0; tx_next <= host_rx_data; end
            if (host_peek_valid) begin host_peek_req <= 1'b0; tx_next <= host_peek_data; end
            if (imem_rvalid)     begin tx_next <= imem_rdata[7:0]; tmp_lo <= imem_rdata[15:8]; end

            // ---- SPI Shift Engine (Mode 0) ----
            if (!cs_low) begin
                bit_cnt   <= 3'd0;
                have_cmd  <= 1'b0;
                sub_idx   <= 8'd0;
                hmiso_out <= 1'b0;
            end else begin
                if (cs_fall) begin
                    bit_cnt   <= 3'd0;
                    have_cmd  <= 1'b0;
                    sub_idx   <= 8'd0;
                    tx_sh     <= 8'd0;
                    hmiso_out <= 1'b0;
                end
                if (sck_rise) begin
                    rx_sh <= {rx_sh[6:0], mosi_bit};
                    if (bit_cnt == 3'd7) begin
                        bit_cnt   <= 3'd0;
                        byte_done <= 1'b1;
                        rx_byte   <= {rx_sh[6:0], mosi_bit};
                    end else begin
                        bit_cnt <= bit_cnt + 3'd1;
                    end
                end
                if (sck_fall) begin
                    if (bit_cnt == 3'd0) begin
                        hmiso_out <= tx_next[7];
                        tx_sh     <= {tx_next[6:0], 1'b0};
                        // In STREAM mode, prefetch next RX byte right when current tx_next is loaded!
                        if (have_cmd && (cmd[7:4] == `CMD_STREAM_HI)) begin
                            host_rx_req  <= 1'b1;
                            host_rx_ring <= stream_rx_ring;
                        end
                    end else begin
                        hmiso_out <= tx_sh[7];
                        tx_sh     <= {tx_sh[6:0], 1'b0};
                    end
                end
            end

            // ---- Command Byte & Payload Decoder ----
            if (byte_done) begin
                if (!have_cmd) begin
                    have_cmd <= 1'b1;
                    cmd      <= rx_byte;
                    sub_idx  <= 8'd0;
                    ring_acc_base <= 11'd0;
                    // Immediate zero-payload commands
                    if (rx_byte[7:4] == `CMD_RUN_HI) begin
                        if (rx_byte[3:0] == 4'd0) begin
                            lane_stop_all <= 1'b1;
                        end else begin
                            run_mask_rem <= rx_byte[3:0];
                        end
                    end else if (rx_byte[7:4] == `CMD_SELRX_HI) begin
                        selrx_we  <= 1'b1;
                        selrx_val <= rx_byte[3:0];
                    end else if (rx_byte[7:4] == `CMD_STREAM_HI) begin
                        host_rx_req  <= 1'b1;
                        host_rx_ring <= stream_rx_ring;
                    end else if (rx_byte[7:4] == `CMD_STATUS_HI) begin
                        tx_next <= status_mux_byte;
                    end else if (rx_byte == `CMD_STATS) begin
                        tx_next <= stats_mux_byte;
                    end
                end else begin
                    sub_idx <= sub_idx + 8'd1;
                    // 0x1L CFG: byte0=start_addr, byte1+=data (auto-increment)
                    if (cmd[7:4] == `CMD_CFG_HI) begin
                        if (sub_idx == 8'd0) begin
                            cfg_lane <= cmd[3:0];
                            cfg_addr <= rx_byte[5:0];
                        end else begin
                            cfg_we   <= 1'b1;
                            cfg_data <= rx_byte;
                            if (sub_idx > 8'd1)
                                cfg_addr <= cfg_addr + 6'd1;
                        end
                    end
                    // 0x20 IMEM: byte0=start_addr, byte(1+2k)=lo, byte(2+2k)=hi
                    else if (cmd == `CMD_IMEM) begin
                        if (sub_idx == 8'd0) begin
                            imem_addr <= rx_byte;
                        end else if (sub_idx[0] == 1'b1) begin
                            tmp_lo <= rx_byte;
                        end else begin
                            imem_we    <= 1'b1;
                            imem_wdata <= {rx_byte, tmp_lo};
                            if (sub_idx > 8'd2)
                                imem_addr <= imem_addr + 8'd1;
                        end
                    end
                    // 0x30 RING: 10 x 16-bit LE sizes (20 bytes)
                    else if (cmd == `CMD_RING) begin
                        if (sub_idx[0] == 1'b0) begin
                            tmp_lo <= rx_byte;
                        end else begin
                            ring_cfg_we   <= 1'b1;
                            ring_cfg_idx  <= sub_idx[4:1];
                            ring_cfg_base <= ring_acc_base;
                            ring_cfg_size <= {rx_byte[2:0], tmp_lo};
                            ring_acc_base <= ring_acc_base + {rx_byte[2:0], tmp_lo};
                            if (sub_idx == 8'd19)
                                ring_reset_ptrs <= 1'b1;
                        end
                    end
                    // 0x4m RUN: one 8-bit PC per set bit in mask
                    else if (cmd[7:4] == `CMD_RUN_HI) begin
                        found_run   = 1'b0;
                        next_run_ln = 2'd0;
                        for (k = 0; k < NLANES; k = k + 1) begin
                            if (!found_run && run_mask_rem[k]) begin
                                found_run   = 1'b1;
                                next_run_ln = k[1:0];
                            end
                        end
                        if (found_run) begin
                            lane_start[next_run_ln]             <= 1'b1;
                            lane_start_pc[next_run_ln*8 +: 8]   <= rx_byte;
                            run_mask_rem[next_run_ln]           <= 1'b0;
                        end
                    end
                    // 0x5L STREAM: duplex MOSI -> TX ring L (next MISO byte prefetched on sck_fall bit 0)
                    else if (cmd[7:4] == `CMD_STREAM_HI) begin
                        host_tx_req  <= 1'b1;
                        host_tx_ring <= {2'b00, cmd[1:0]};
                        host_tx_data <= rx_byte;
                    end
                    // 0x7x STATUS: stream bytes out; pop status queue after reading byte 6
                    else if (cmd[7:4] == `CMD_STATUS_HI) begin
                        tx_next <= status_mux_byte;
                        if (sub_idx == 8'd6)
                            stat_pop[st_lane] <= 1'b1;
                    end
                    // 0x80 ROUTE: byte i = pin_owner[i] for i=0..19
                    else if (cmd == `CMD_ROUTE) begin
                        if (sub_idx < 8'd20) begin
                            owner_we  <= 1'b1;
                            owner_pin <= sub_idx[4:0];
                            owner_val <= rx_byte[2:0];
                        end
                    end
                    // 0x9c LISTEN: byte 0..2 -> listener cfg_addr 0..2 for channel cmd[0]
                    else if (cmd[7:4] == `CMD_LISTEN_HI) begin
                        listen_cfg_we   <= 1'b1;
                        listen_cfg_ch   <= cmd[0];
                        listen_cfg_addr <= sub_idx[2:0];
                        listen_cfg_data <= rx_byte;
                    end
                    // 0xA0 STATS: stream listener stats bytes
                    else if (cmd == `CMD_STATS) begin
                        tx_next <= stats_mux_byte;
                    end
                    // 0xB0 PEEK: byte0=sel(0=IMEM,1=RING), byte1=addr_lo, byte2=addr_hi, byte3+=readout
                    else if (cmd == `CMD_PEEK) begin
                        if (sub_idx == 8'd0) begin
                            peek_sel_ring <= rx_byte[0];
                        end else if (sub_idx == 8'd1) begin
                            tmp_lo <= rx_byte;
                        end else if (sub_idx == 8'd2) begin
                            if (peek_sel_ring) begin
                                host_peek_req  <= 1'b1;
                                host_peek_addr <= {rx_byte[1:0], tmp_lo};
                            end else begin
                                imem_re   <= 1'b1;
                                imem_addr <= tmp_lo;
                            end
                        end else if (sub_idx == 8'd3 && !peek_sel_ring) begin
                            tx_next <= tmp_lo; // IMEM word high byte
                        end
                    end
                end
            end
        end
    end
endmodule
