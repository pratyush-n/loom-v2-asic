// Block 9: LOOM v2 CRC Pair (one per 2 lanes, NO cascade in LOOM-lite).
// Each lane has 2 independent CRC banks (A and B): width 1..16 (stored as w-1), poly, init, res, xorout.
// Serial MSB-first LFSR: fb = msb ^ bit; reg <<= 1; if (fb) reg ^= poly.
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps

module crc_unit (
    input  wire        clk,
    input  wire        rst_n,
    // Bank A config
    input  wire [3:0]  wa,
    input  wire [15:0] pa,
    input  wire [15:0] ia,
    input  wire [15:0] ra,
    input  wire        xa,
    // Bank B config
    input  wire [3:0]  wb,
    input  wire [15:0] pb,
    input  wire [15:0] ib,
    input  wire [15:0] rb,
    input  wire        xb,
    // Runtime controls
    input  wire        init_en,
    input  wire        init_bank,
    input  wire        feed_en,
    input  wire        feed_bit,
    input  wire        shout_en,
    // Outputs (combinational for zero-latency TX CRC & JMP CRCOK)
    output wire        bit_out,
    output wire        crc_ok,
    output wire [15:0] crc_reg_q
);
    reg        bank_sel;
    reg [15:0] crcreg;

    wire [3:0]  w    = bank_sel ? wb : wa;
    wire [15:0] poly = bank_sel ? pb : pa;
    wire [15:0] res  = bank_sel ? rb : ra;
    wire        xout = bank_sel ? xb : xa;

    wire        msb  = crcreg[w];
    wire [15:0] mask = ((16'hFFFE << w) ^ 16'hFFFE) | 16'h0001;
    wire        fb   = msb ^ feed_bit;
    wire [15:0] next_feed  = ((crcreg << 1) & mask) ^ (fb ? poly : 16'd0);
    wire [15:0] next_shout = (crcreg << 1) & mask;

    assign bit_out   = msb ^ xout;
    assign crc_ok    = ((crcreg & mask) == (res & mask));
    assign crc_reg_q = crcreg;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bank_sel <= 1'b0;
            crcreg   <= 16'hFFFF;
        end else begin
            if (init_en) begin
                bank_sel <= init_bank;
                crcreg   <= init_bank ? ib : ia;
            end else if (feed_en) begin
                crcreg   <= next_feed;
            end else if (shout_en) begin
                crcreg   <= next_shout;
            end
        end
    end
endmodule

module crc_pair (
    input  wire        clk,
    input  wire        rst_n,
    // Lane 0 config
    input  wire [3:0]  wa0, wb0,
    input  wire [15:0] pa0, ia0, ra0, pb0, ib0, rb0,
    input  wire        xa0, xb0,
    // Lane 1 config
    input  wire [3:0]  wa1, wb1,
    input  wire [15:0] pa1, ia1, ra1, pb1, ib1, rb1,
    input  wire        xa1, xb1,
    // Lane 0 runtime
    input  wire        init0, bank0, feed0, bit0, shout0,
    output wire        out0, ok0,
    output wire [15:0] reg0,
    // Lane 1 runtime
    input  wire        init1, bank1, feed1, bit1, shout1,
    output wire        out1, ok1,
    output wire [15:0] reg1
);
    crc_unit u_crc0 (
        .clk       (clk),
        .rst_n     (rst_n),
        .wa        (wa0), .pa(pa0), .ia(ia0), .ra(ra0), .xa(xa0),
        .wb        (wb0), .pb(pb0), .ib(ib0), .rb(rb0), .xb(xb0),
        .init_en   (init0), .init_bank(bank0), .feed_en(feed0), .feed_bit(bit0), .shout_en(shout0),
        .bit_out   (out0), .crc_ok(ok0), .crc_reg_q(reg0)
    );

    crc_unit u_crc1 (
        .clk       (clk),
        .rst_n     (rst_n),
        .wa        (wa1), .pa(pa1), .ia(ia1), .ra(ra1), .xa(xa1),
        .wb        (wb1), .pb(pb1), .ib(ib1), .rb(rb1), .xb(xb1),
        .init_en   (init1), .init_bank(bank1), .feed_en(feed1), .feed_bit(bit1), .shout_en(shout1),
        .bit_out   (out1), .crc_ok(ok1), .crc_reg_q(reg1)
    );
endmodule
