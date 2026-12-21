// Block 12: LOOM v2 Route Table ("synapses") and Pin Fabric.
// - 20 protocol pins: P0..P7 (uio[7:0]), P8..P14 (uo_out[7:1]), P15..P19 (ui_in[7:3]).
// - 2-FF input synchronizers on all 20 pins; 4 internal links V0..V3 (lane i TX after coding).
// - 24-to-1 input selectors sit AFTER synchronizers (0 cycles added latency).
// - 20 x 3-bit pin_owner table (host-writable ONLY while all lanes are halted; reset = OWNER_NONE = 7).
// - Single-owner enforcement guarantees at most one driver per pin and uio_oe=0 on unowned pins.
// - Registered outputs (1-cycle output latency). Optional P8 = HIRQ when hirq_en=1.
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module route_table_ref #(
    parameter NLANES = 4
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Raw pad inputs
    input  wire [7:0]              uio_in,       // P0..P7
    input  wire [4:0]              ui_proto_in,  // P15..P19 (ui_in[7:3])

    // Host owner table writes (0x80 ROUTE; gated by !any_running)
    input  wire                    any_running,
    input  wire                    owner_we,
    input  wire [4:0]              owner_pin,    // 0..19
    input  wire [2:0]              owner_val,    // 0..3 lane, 7=NONE

    // Global HIRQ config
    input  wire                    hirq_en,
    input  wire                    hirq_val,

    // Per-lane role selectors (5 bits each: 0..19=P0..P19, 20..23=V0..V3, 31=NONE)
    input  wire [NLANES*5-1:0]     lane_tx_pin,
    input  wire [NLANES*5-1:0]     lane_aux_pin,
    input  wire [NLANES*5-1:0]     lane_clk_pin,
    input  wire [NLANES*5-1:0]     lane_rx_pin,
    input  wire [NLANES*5-1:0]     lane_side_base,

    // Per-lane drive modes (0=PP, 1=OD, 2=TS) and idle/diff/clkout
    input  wire [NLANES*2-1:0]     lane_tx_mode,
    input  wire [NLANES*2-1:0]     lane_clk_mode,
    input  wire [NLANES*2-1:0]     lane_side_mode,
    input  wire [NLANES-1:0]       lane_idle,
    input  wire [NLANES-1:0]       lane_diff,
    input  wire [NLANES-1:0]       lane_clkout,
    input  wire [NLANES-1:0]       lane_cpol,
    input  wire [NLANES*2-1:0]     lane_width_sel, // 0=1b, 1=2b, 2=4b, 3=8b

    // Per-lane runtime drive signals
    input  wire [NLANES-1:0]       lane_tx_drv,    // driving (slot_tx or TX ovr)
    input  wire [NLANES-1:0]       lane_tx_lvl,    // coded TX level
    input  wire [NLANES-1:0]       lane_par_en,    // parallel TX active
    input  wire [NLANES*8-1:0]     lane_par_bits,  // parallel bits (bit i -> tx_pin + i)
    input  wire [NLANES-1:0]       lane_aux_ovr,
    input  wire [NLANES-1:0]       lane_aux_val,
    input  wire [NLANES-1:0]       lane_clk_ovr,
    input  wire [NLANES-1:0]       lane_clk_ovr_val,
    input  wire [NLANES-1:0]       lane_clk_level,
    input  wire [NLANES*4-1:0]     lane_side_en,
    input  wire [NLANES*4-1:0]     lane_side_val,

    // Owner check query for runtime ROUTE instruction (combinational per lane)
    output wire [20*3-1:0]         pin_owners_flat,

    // Synchronized 24-source bus (0..19=P0..P19, 20..23=V0..V3) for lanes & listener
    output wire [23:0]             src_now,
    output wire [23:0]             src_prev,

    // Registered pad outputs
    output reg  [7:0]              uio_out,      // P0..P7
    output reg  [7:0]              uio_oe,       // P0..P7 OE (0 after reset!)
    output reg  [6:0]              uo_proto_out  // P8..P14 (uo_out[7:1])
);
    // 20-pin owner table (reset to OWNER_NONE = 7)
    reg [2:0] pin_owner [0:19];

    // 2-FF synchronizers + prev state for P0..P19
    reg [19:0] sync_s1;
    reg [19:0] sync_s2;
    reg [19:0] sync_prev;

    // Registered internal links V0..V3
    reg [3:0]  virt_now;
    reg [3:0]  virt_prev;

    // Raw 20-pin input vector: P0..P7 from uio_in, P8..P14 loop back uo_proto_out, P15..P19 from ui_proto_in
    wire [19:0] raw_pins = {ui_proto_in, uo_proto_out, uio_in};

    assign src_now  = {virt_now, sync_s2};
    assign src_prev = {virt_prev, sync_prev};

    genvar gp;
    generate
        for (gp = 0; gp < 20; gp = gp + 1) begin : gen_owner_flat
            assign pin_owners_flat[gp*3 +: 3] = pin_owner[gp];
        end
    endgenerate

    // Compute per-lane internal link Vi (TX line after coding, before pad)
    reg [3:0] virt_next;
    integer li;
    always @* begin
        virt_next = 4'hF;
        for (li = 0; li < NLANES; li = li + 1) begin
            virt_next[li] = lane_tx_drv[li] ? lane_tx_lvl[li] : lane_idle[li];
        end
    end

    // Compute next pad output (oe, val) for each output-capable pin P0..P14
    // Guaranteed single driver by construction: pin p ONLY inspects lane = pin_owner[p].
    reg [14:0] next_oe;
    reg [14:0] next_val;

    integer p;
    reg [2:0] owner;
    reg [1:0] ln;
    reg [4:0] txp, auxp, clkp, sidep;
    reg [1:0] tmode, cmode, smode, wsel;
    reg [3:0] wcnt;
    reg       oe_p, val_p;
    reg       lvl_tx, drv_tx, lvl_clk;
    reg [4:0] diff_off;
    reg [7:0] pbits;

    always @* begin
        next_oe  = 15'd0;
        next_val = 15'd0;
        for (p = 0; p < 15; p = p + 1) begin
            oe_p  = 1'b0;
            val_p = 1'b1;
            owner = pin_owner[p];
            // Defaults so every temp is assigned on every path (Verilator LATCH lint)
            ln = 2'd0; txp = 5'd0; auxp = 5'd0; clkp = 5'd0; sidep = 5'd0;
            tmode = 2'd0; cmode = 2'd0; smode = 2'd0; wsel = 2'd0; wcnt = 4'd0;
            drv_tx = 1'b0; lvl_tx = 1'b0; lvl_clk = 1'b0; pbits = 8'd0; diff_off = 5'd0;
            if ((owner < NLANES[2:0]) && !owner[2]) begin
                ln    = owner[1:0];
                txp   = lane_tx_pin[ln*5 +: 5];
                auxp  = lane_aux_pin[ln*5 +: 5];
                clkp  = lane_clk_pin[ln*5 +: 5];
                sidep = lane_side_base[ln*5 +: 5];
                tmode = lane_tx_mode[ln*2 +: 2];
                cmode = lane_clk_mode[ln*2 +: 2];
                smode = lane_side_mode[ln*2 +: 2];
                wsel  = lane_width_sel[ln*2 +: 2];
                wcnt  = (wsel == 2'd0) ? 4'd1 : (wsel == 2'd1) ? 4'd2 : (wsel == 2'd2) ? 4'd4 : 4'd8;
                drv_tx = lane_tx_drv[ln];
                lvl_tx = lane_tx_lvl[ln];
                pbits  = lane_par_bits[ln*8 +: 8];

                // Priority: SIDE -> CLK -> AUX -> TX (matching Lane.drives order where later overrides)
                // 1. TX (single or parallel multi-bit)
                if (lane_par_en[ln]) begin
                    if ((p[4:0] >= txp) && (p[4:0] < (txp + {1'b0, wcnt}))) begin
                        diff_off = p[4:0] - txp;
                        if (tmode == 2'd0) begin
                            oe_p = 1'b1; val_p = drv_tx ? pbits[diff_off[2:0]] : lane_idle[ln];
                        end else if (tmode == 2'd1) begin
                            oe_p = drv_tx && !pbits[diff_off[2:0]]; val_p = 1'b0;
                        end else begin
                            oe_p = drv_tx; val_p = drv_tx ? pbits[diff_off[2:0]] : 1'b1;
                        end
                    end
                end else if (txp == p[4:0]) begin
                    if (tmode == 2'd0) begin
                        oe_p = 1'b1; val_p = drv_tx ? lvl_tx : lane_idle[ln];
                    end else if (tmode == 2'd1) begin
                        oe_p = drv_tx && !lvl_tx; val_p = 1'b0;
                    end else begin
                        oe_p = drv_tx; val_p = drv_tx ? lvl_tx : 1'b1;
                    end
                end

                // 2. AUX (diff or override)
                if ((auxp == p[4:0]) && (lane_diff[ln] || lane_aux_ovr[ln])) begin
                    if (lane_aux_ovr[ln]) begin
                        if (tmode == 2'd0) begin
                            oe_p = 1'b1; val_p = lane_aux_val[ln];
                        end else if (tmode == 2'd1) begin
                            oe_p = !lane_aux_val[ln]; val_p = 1'b0;
                        end else begin
                            oe_p = 1'b1; val_p = lane_aux_val[ln];
                        end
                    end else if (lane_diff[ln]) begin
                        if (tmode == 2'd0) begin
                            oe_p = 1'b1; val_p = drv_tx ? ~lvl_tx : lane_idle[ln];
                        end else if (tmode == 2'd1) begin
                            oe_p = drv_tx && lvl_tx; val_p = 1'b0;
                        end else begin
                            oe_p = drv_tx; val_p = drv_tx ? ~lvl_tx : 1'b1;
                        end
                    end
                end

                // 3. CLK
                if ((clkp == p[4:0]) && (lane_clkout[ln] || lane_clk_ovr[ln])) begin
                    lvl_clk = lane_clk_ovr[ln] ? lane_clk_ovr_val[ln] : (lane_clk_level[ln] ^ lane_cpol[ln]);
                    if (cmode == 2'd1) begin
                        oe_p = !lvl_clk; val_p = 1'b0;
                    end else begin
                        oe_p = 1'b1; val_p = lvl_clk;
                    end
                end

                // 4. SIDE0..3
                if ((sidep < 5'd20) && (p[4:0] >= sidep) && (p[4:0] < (sidep + 5'd4))) begin
                    diff_off = p[4:0] - sidep;
                    if (lane_side_en[ln*4 + diff_off[1:0]]) begin
                        if (smode == 2'd1) begin
                            oe_p  = !lane_side_val[ln*4 + diff_off[1:0]];
                            val_p = 1'b0;
                        end else begin
                            oe_p  = 1'b1;
                            val_p = lane_side_val[ln*4 + diff_off[1:0]];
                        end
                    end
                end
            end

            // Optional P8 = HIRQ override
            if ((p == 8) && hirq_en) begin
                oe_p  = 1'b1;
                val_p = hirq_val;
            end

            next_oe[p]  = oe_p;
            next_val[p] = oe_p ? val_p : 1'b0;
        end
    end

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync_s1      <= 20'hFFFFF;
            sync_s2      <= 20'hFFFFF;
            sync_prev    <= 20'hFFFFF;
            virt_now     <= 4'hF;
            virt_prev    <= 4'hF;
            uio_out      <= 8'd0;
            uio_oe       <= 8'd0;
            uo_proto_out <= 7'd0;
            for (i = 0; i < 20; i = i + 1) begin
                pin_owner[i] <= `LOOM_OWNER_NONE;
            end
        end else begin
            // Synchronizers & internal links
            sync_prev <= sync_s2;
            sync_s2   <= sync_s1;
            sync_s1   <= raw_pins;
            virt_prev <= virt_now;
            virt_now  <= virt_next;

            // Host pin_owner writes (ONLY while all lanes are halted!)
            if (!any_running && owner_we && (owner_pin < 5'd20)) begin
                pin_owner[owner_pin] <= owner_val;
            end

            // Registered pad outputs
            uio_oe       <= next_oe[7:0];
            uio_out      <= next_val[7:0];
            uo_proto_out <= next_val[14:8];
        end
    end
endmodule
