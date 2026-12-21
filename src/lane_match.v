// Block 10: LOOM v2 Matcher and Echo Compare (one per lane).
// - 16-bit decoded line-bit history H compared against mpat/mmask (for WAIT MATCH).
// - Pin-state matcher over {SIDE0, CLK, AUX, RX} against pm_mask/pm_val (for WAIT PINMATCH & RXU PIN).
// - NO RXU MATCH 8-bit lookahead (cut in LOOM-lite v2).
// - Echo compare: compares sent slot_bit vs sampled bit d -> ARBLOST (A field) or BITERR.
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps

module lane_match (
    input  wire        clk,
    input  wire        rst_n,
    // Config
    input  wire [15:0] mpat,
    input  wire [15:0] mmask,
    input  wire [3:0]  pm_mask,
    input  wire [3:0]  pm_val,
    // Pin-state inputs
    input  wire [3:0]  pin_vec,       // {side0_in, clk_in, aux_in, rx_in}
    // History update
    input  wire        hist_clr,      // WAIT MATCH clr: preload H <= ~mpat
    input  wire        bit_valid,     // decoded line bit arrived (before destuff)
    input  wire        bit_in,
    // Echo compare inputs (valid when bit_valid & field_has_tx)
    input  wire        field_has_tx,
    input  wire        field_arb,
    input  wire        field_lost,
    input  wire        slot_bit,
    // Outputs
    output wire        pat_match,     // combinational match using next H when bit_valid
    output wire        pin_match,
    output wire        echo_arblost,
    output wire        echo_biterr,
    output wire [15:0] hist_q
);
    reg [15:0] hist;

    wire [15:0] hist_next = {hist[14:0], bit_in};
    assign hist_q    = hist;
    assign pat_match = bit_valid && ((hist_next & mmask) == (mpat & mmask));
    assign pin_match = ((pin_vec & pm_mask) == pm_val);

    // Echo compare: sent 1 & read 0 in A field -> ARBLOST; other mismatch while not lost -> BITERR
    wire mismatch_10 = field_has_tx && bit_valid && (slot_bit == 1'b1) && (bit_in == 1'b0);
    wire mismatch_01 = field_has_tx && bit_valid && (slot_bit == 1'b0) && (bit_in == 1'b1);

    assign echo_arblost = mismatch_10 && field_arb && !field_lost;
    assign echo_biterr  = (mismatch_10 && !field_arb && !field_lost) || (mismatch_01 && !field_lost);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hist <= 16'd0;
        end else if (hist_clr) begin
            hist <= ~mpat;
        end else if (bit_valid) begin
            hist <= hist_next;
        end
    end
endmodule
