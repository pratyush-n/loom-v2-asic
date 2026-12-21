// Block 8: LOOM v2 Coding Chain (one per lane).
// TX path: bitstream unpacker -> [CRC] -> STUFF (OFF/ONES/ZEROS/ANY) -> XPAND LUT -> NRZI -> INV.
// RX path: sdelay shift register (0..7 cycles) -> INV -> NRZI^-1 -> DESTUFF -> [CRC] -> bitstream packer.
// NO XPAND collapse (cut in LOOM-lite v2). Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps

module lane_coding (
    input  wire        clk,
    input  wire        rst_n,

    // Configuration
    input  wire        msb_first,
    input  wire        nrzi_en,
    input  wire        nrzi_toggle,
    input  wire        tx_inv,
    input  wire        rx_inv,
    input  wire        idle_lvl,
    input  wire [1:0]  smode,           // 0=OFF, 1=ONES, 2=ZEROS, 3=ANY
    input  wire [3:0]  slen,            // 1..8
    input  wire        xen,
    input  wire        xorlev,
    input  wire [3:0]  xlen0,           // len-1 (0..15 => 1..16)
    input  wire [3:0]  xlen1,
    input  wire [15:0] xpat0,
    input  wire [15:0] xpat1,
    input  wire [3:0]  xsamp,
    input  wire [2:0]  sdelay,          // 0..7 cycles

    // TX bitstream / staging buffer interface
    input  wire        tx_stage_vld,
    input  wire [7:0]  tx_stage_data,
    output wire        tx_stage_pop,
    input  wire        tx_align_clr,    // TXALIGN / TXMARK / TXREWIND clears sub-byte buffer
    output wire [3:0]  tx_subbits_cnt,  // 0..8 bits left in current unpacked byte
    output wire        tx_next_fifo_bit,
    input  wire        tx_pop_fifo_bit, // consume 1 bit from TX bitstream

    // NRZI reset (CTL NRST or idle restart)
    input  wire        nrzi_rst,

    // Stuffing controls
    input  wire        stuff_rst,
    input  wire        stuff_feed_data,
    input  wire        stuff_feed_bit,
    input  wire        stuff_feed_stuffed,
    input  wire        stuff_stuffed_bit,
    output wire        stuff_due,
    output wire        stuff_val_out,

    // TX XPAND + NRZI launch
    input  wire        tx_launch_bit,   // start new bit (bit_in)
    input  wire        tx_launch_cont,  // continue next XPAND chip
    input  wire        tx_bit_in,
    input  wire        tx_was_idle,     // previous slot was not TX -> restart NRZI from idle
    output wire        sym_done_q,
    output wire [3:0]  chip_idx_q,
    output wire        tx_level_q,
    output wire        tx_coded_out,    // tx_level ^ (nrzi ? 0 : tx_inv)

    // RX sample delay pipe (7-stage shift register carrying {valid, slot_bit, slot_stuff, chip_idx})
    input  wire        samp_ev,
    input  wire        cur_slot_bit,
    input  wire        cur_slot_stuff,
    output wire        samp_fire,
    output wire        samp_slot_bit,
    output wire        samp_slot_stuff,
    output wire [3:0]  samp_chip_idx,
    output wire        samp_pend_any,

    // RX NRZI decode
    input  wire        rx_raw_in,
    input  wire        rx_nrzi_step,
    output wire        rx_decoded_bit,

    // RX bitstream packer (into rx_stage)
    input  wire        rx_push_bit_en,
    input  wire        rx_push_bit_val,
    input  wire        rx_flush_en,
    input  wire        rx_drop_en,
    output wire        rx_byte_we,
    output wire [7:0]  rx_byte_val,
    output reg  [15:0] rx_hist_q
);
    // ---------------- 1. TX bitstream unpacker ----------------
    reg [7:0] tx_buf;
    reg [3:0] tx_bcnt;

    wire need_new_byte = (tx_bcnt == 4'd0);
    wire [7:0] active_byte = need_new_byte ? tx_stage_data : tx_buf;
    wire [2:0] bit_pos     = need_new_byte ? 3'd0 : (3'd7 - tx_bcnt[2:0] + 3'd1);
    // Track index cleanly with 3-bit shift register: shift out MSB or LSB directly!
    assign tx_subbits_cnt   = tx_bcnt;
    assign tx_next_fifo_bit = need_new_byte ? (msb_first ? tx_stage_data[7] : tx_stage_data[0])
                                            : (msb_first ? tx_buf[7]        : tx_buf[0]);
    assign tx_stage_pop     = tx_pop_fifo_bit && need_new_byte && tx_stage_vld;

    // ---------------- 2. Stuffing run tracker ----------------
    reg       st_valid;
    reg       st_val;
    reg [3:0] st_run;

    assign stuff_due = (smode != 2'd0) && (st_run >= slen);
    assign stuff_val_out = (smode == 2'd1) ? 1'b0 :
                           (smode == 2'd2) ? 1'b1 :
                           (st_valid ? ~st_val : 1'b1);

    // ---------------- 3. TX XPAND LUT + NRZI ----------------
    reg        tx_level;
    reg [15:0] sym_pat;
    reg [3:0]  sym_len;  // stored as len-1
    reg [3:0]  chip_idx;
    reg        sym_done;

    wire       base_lvl  = (nrzi_en && tx_was_idle) ? idle_lvl : tx_level;
    wire       x_idx     = tx_bit_in ^ (xorlev ? base_lvl : 1'b0);
    wire [15:0] x_pat    = x_idx ? xpat1 : xpat0;
    wire [3:0]  x_len    = x_idx ? xlen1 : xlen0;
    wire [3:0]  next_ci  = chip_idx + 4'd1;
    wire        chip_bit = tx_launch_cont ? sym_pat[next_ci] : (xen ? x_pat[0] : tx_bit_in);
    wire        next_lvl = nrzi_en ? ((chip_bit == nrzi_toggle) ? ~base_lvl : base_lvl) : chip_bit;

    assign sym_done_q   = sym_done;
    assign chip_idx_q   = chip_idx;
    assign tx_level_q   = tx_level;
    assign tx_coded_out = tx_level ^ (nrzi_en ? 1'b0 : tx_inv);

    // ---------------- 4. RX sample delay shift register (0..7 cycles) ----------------
    reg [6:0]  sd_vld;
    reg [6:0]  sd_sbit;
    reg [6:0]  sd_sstuff;
    reg [3:0]  sd_cidx [0:6];

    assign samp_pend_any   = |sd_vld;
    assign samp_fire       = (sdelay == 3'd0) ? samp_ev        : sd_vld[sdelay - 3'd1];
    assign samp_slot_bit   = (sdelay == 3'd0) ? cur_slot_bit   : sd_sbit[sdelay - 3'd1];
    assign samp_slot_stuff = (sdelay == 3'd0) ? cur_slot_stuff : sd_sstuff[sdelay - 3'd1];
    assign samp_chip_idx   = (sdelay == 3'd0) ? chip_idx       : sd_cidx[sdelay - 3'd1];

    // ---------------- 5. RX NRZI inverse ----------------
    reg  nrzi_rx_prev;
    wire rx_in_inv = rx_raw_in ^ rx_inv;
    assign rx_decoded_bit = nrzi_en ? ((rx_in_inv == nrzi_rx_prev) ? ~nrzi_toggle : nrzi_toggle) : rx_in_inv;

    // ---------------- 6. RX bitstream packer ----------------
    reg [7:0] rx_acc;
    reg [3:0] rx_cnt;

    wire [7:0] rx_acc_next = msb_first ? {rx_acc[6:0], rx_push_bit_val}
                                       : (rx_acc | ({7'd0, rx_push_bit_val} << rx_cnt[2:0]));
    wire       rx_byte_full = rx_push_bit_en && (rx_cnt == 4'd7);
    wire       rx_do_flush  = rx_flush_en && (rx_cnt != 4'd0);
    wire [7:0] rx_flush_val = msb_first ? (rx_acc << (4'd8 - rx_cnt)) : rx_acc;

    assign rx_byte_we  = rx_byte_full | rx_do_flush;
    assign rx_byte_val = rx_byte_full ? rx_acc_next : rx_flush_val;

    integer s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_buf       <= 8'd0;
            tx_bcnt      <= 4'd0;
            st_valid     <= 1'b0;
            st_val       <= 1'b0;
            st_run       <= 4'd0;
            tx_level     <= 1'b1;
            sym_pat      <= 16'd0;
            sym_len      <= 4'd0;
            chip_idx     <= 4'd0;
            sym_done     <= 1'b1;
            sd_vld       <= 7'd0;
            sd_sbit      <= 7'd0;
            sd_sstuff    <= 7'd0;
            for (s = 0; s < 7; s = s + 1) sd_cidx[s] <= 4'd0;
            nrzi_rx_prev <= 1'b1;
            rx_acc       <= 8'd0;
            rx_cnt       <= 4'd0;
            rx_hist_q    <= 16'd0;
        end else begin
            // TX bitstream shift register
            if (tx_align_clr) begin
                tx_bcnt <= 4'd0;
            end else if (tx_pop_fifo_bit) begin
                if (need_new_byte) begin
                    if (tx_stage_vld) begin
                        tx_buf  <= msb_first ? {tx_stage_data[6:0], 1'b0} : {1'b0, tx_stage_data[7:1]};
                        tx_bcnt <= 4'd7;
                    end
                end else begin
                    tx_buf  <= msb_first ? {tx_buf[6:0], 1'b0} : {1'b0, tx_buf[7:1]};
                    tx_bcnt <= tx_bcnt - 4'd1;
                end
            end

            // Stuffing tracker
            if (stuff_rst) begin
                st_valid <= 1'b0;
                st_val   <= 1'b0;
                st_run   <= 4'd0;
            end else if (stuff_feed_stuffed) begin
                if (smode == 2'd3) begin
                    st_valid <= 1'b1;
                    st_val   <= stuff_stuffed_bit;
                    st_run   <= 4'd1;
                end else begin
                    st_run   <= 4'd0;
                end
            end else if (stuff_feed_data) begin
                if (smode == 2'd1) begin
                    st_run <= stuff_feed_bit ? (st_run + 4'd1) : 4'd0;
                end else if (smode == 2'd2) begin
                    st_run <= stuff_feed_bit ? 4'd0 : (st_run + 4'd1);
                end else if (smode == 2'd3) begin
                    if (st_valid && (stuff_feed_bit == st_val)) begin
                        st_run <= st_run + 4'd1;
                    end else begin
                        st_valid <= 1'b1;
                        st_val   <= stuff_feed_bit;
                        st_run   <= 4'd1;
                    end
                end
            end

            // TX XPAND + NRZI
            if (nrzi_rst) begin
                tx_level <= idle_lvl;
            end else if (tx_launch_cont) begin
                tx_level <= next_lvl;
                chip_idx <= next_ci;
                sym_done <= (next_ci >= sym_len);
            end else if (tx_launch_bit) begin
                tx_level <= next_lvl;
                if (xen) begin
                    sym_pat  <= x_pat;
                    sym_len  <= x_len;
                    chip_idx <= 4'd0;
                    sym_done <= (x_len == 4'd0);
                end else begin
                    chip_idx <= 4'd0;
                    sym_done <= 1'b1;
                end
            end

            // Sample delay shift register
            sd_vld[0]    <= (sdelay != 3'd0) ? samp_ev : 1'b0;
            sd_sbit[0]   <= cur_slot_bit;
            sd_sstuff[0] <= cur_slot_stuff;
            sd_cidx[0]   <= chip_idx;
            for (s = 1; s < 7; s = s + 1) begin
                sd_vld[s]    <= sd_vld[s - 1];
                sd_sbit[s]   <= sd_sbit[s - 1];
                sd_sstuff[s] <= sd_sstuff[s - 1];
                sd_cidx[s]   <= sd_cidx[s - 1];
            end

            // RX NRZI previous line level
            if (rx_nrzi_step) begin
                nrzi_rx_prev <= rx_in_inv;
            end

            // RX bitstream packer + rx_hist
            if (rx_drop_en) begin
                rx_acc <= 8'd0;
                rx_cnt <= 4'd0;
            end else if (rx_push_bit_en) begin
                rx_hist_q <= {rx_hist_q[14:0], rx_push_bit_val};
                if (rx_cnt == 4'd7) begin
                    rx_acc <= 8'd0;
                    rx_cnt <= 4'd0;
                end else begin
                    rx_acc <= rx_acc_next;
                    rx_cnt <= rx_cnt + 4'd1;
                end
            end else if (rx_flush_en) begin
                rx_acc <= 8'd0;
                rx_cnt <= 4'd0;
            end
        end
    end
endmodule
