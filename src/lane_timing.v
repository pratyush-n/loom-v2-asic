// Block 7: LOOM v2 Lane Timing Unit (one per lane).
// Prescaler + 16-bit NCO (2 profiles A/B), phase points ps/pr/pf, W/S/R/F ordered crossings,
// sync modes OFF / HARD / SOFT(SJW) / EDGE (SAMPLE, INTERVAL, CAPTURE), W start-edge latch
// (edge_latch 0..15 cycles), I2C clock stretching, EXT clock mode.
// NO ddrclk (cut in LOOM-lite v2). Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps

module lane_timing (
    input  wire        clk,
    input  wire        rst_n,

    // Configuration
    input  wire [7:0]  div_a,
    input  wire [15:0] inc_a,
    input  wire [7:0]  div_b,
    input  wire [15:0] inc_b,
    input  wire [3:0]  ps,
    input  wire [3:0]  pr,
    input  wire [3:0]  pf,
    input  wire        pr_en,
    input  wire        pf_en,
    input  wire [3:0]  sph,
    input  wire [3:0]  hold,
    input  wire [3:0]  sjw,
    input  wire [3:0]  thr,
    input  wire [3:0]  edge_latch,
    input  wire [1:0]  run_mode,       // 0=OFF, 1=HARD, 2=SOFT, 3=EDGE
    input  wire [1:0]  emode,          // 0=SAMPLE, 1=INTERVAL, 2=CAPTURE
    input  wire [1:0]  sedge,          // [0]=rise, [1]=fall
    input  wire        xorlev,
    input  wire        stretch_en,
    input  wire        clksrc_ext,     // 0=INT, 1=EXT
    input  wire        ext_launch_rise,// 1=rise, 0=fall
    input  wire        ext_sample_rise,// 1=rise, 0=fall

    // Runtime inputs from sequencer / route table
    input  wire        prof_sel,
    input  wire        arm_wait_start, // W field armed this cycle
    input  wire        cancel_wait,    // timeout or fault cancels wait_start
    input  wire        field_retired,  // pulse when a field retires (for start-edge latch)
    input  wire        suppress_sync,  // lane is driving dominant bit
    input  wire        sync_now,
    input  wire        sync_prev,
    input  wire        clk_in_now,
    input  wire        clk_in_prev,
    input  wire        slot_active,
    input  wire        clk_free,

    // Event outputs
    output wire        ev_w,
    output wire        ev_s_pre,
    output wire        ev_s_post,
    output wire        ev_edge_to,
    output wire        ev_cap_push,
    output wire [15:0] cap_val,
    output wire        ev_ivl_valid,
    output wire        ev_ivl_bit,
    output wire        ev_edge_sample,
    output wire        ev_ext_launch,
    output wire        ev_ext_sample,
    output wire        started_now,    // W field started (via live edge or start-edge latch)
    output reg         wait_start_q,
    output reg         clk_level,
    output wire [15:0] phi_q
);
    reg [15:0] phi;
    reg [7:0]  presc;
    reg        hold_active;
    reg        edge_armed;
    reg [15:0] cap;

    // Start-edge latch: remembers qualified edge up to edge_latch cycles after last field retired
    reg        latch_valid;
    reg [3:0]  latch_age;

    wire [7:0]  div   = prof_sel ? div_b : div_a;
    wire [15:0] incr  = prof_sel ? inc_b : inc_a;
    wire [16:0] inc17 = (incr == 16'd0) ? 17'h10000 : {1'b0, incr};
    wire        tick  = (presc == 8'd0);

    // Sync edge detection
    wire rise = sync_now & ~sync_prev;
    wire fall = ~sync_now & sync_prev;
    wire q    = ((rise & sedge[0]) | (fall & sedge[1])) & ~suppress_sync;
    wire held = hold_active & (phi < {hold, 12'd0});

    // Start-edge latch hit when arming a W field
    wire latch_hit = arm_wait_start && latch_valid && (latch_age <= edge_latch);
    // latch_age <= 15, so floor(latch_age / (div+1)) is 0 whenever div >= 15 and
    // otherwise a 4-bit by 4-bit divide. Writing it narrow keeps synthesis from
    // building a 16-bit divider and 16x16 multiplier per lane (the old form set
    // the chip's critical path and cost a lot of area).
    wire        lat_div_big = (div[7:4] != 4'd0) || (div[3:0] == 4'hF);
    wire [3:0]  lat_den     = div[3:0] + 4'd1;
    wire [3:0]  lat_q       = lat_div_big ? 4'd0 : (latch_age / lat_den);
    wire [15:0] lat_mul     = (lat_q[0] ? incr        : 16'd0)
                            + (lat_q[1] ? {incr[14:0], 1'b0}  : 16'd0)
                            + (lat_q[2] ? {incr[13:0], 2'b0}  : 16'd0)
                            + (lat_q[3] ? {incr[12:0], 3'b0}  : 16'd0);
    wire [15:0] latch_phi   = {sph, 12'd0} + lat_mul;

    wire do_start = q & (wait_start_q | (arm_wait_start & ~latch_hit));
    wire edge_ok  = q & ~held & ~wait_start_q & ~arm_wait_start;
    wire do_hard  = edge_ok & (run_mode == 2'd1);
    wire do_soft  = edge_ok & (run_mode == 2'd2);
    wire do_edge  = edge_ok & (run_mode == 2'd3);
    wire late_half = phi[15];

    // Clock stretch stall (I2C)
    wire stall = stretch_en && clk_level && !clk_in_now;

    // Next phase & crossing window
    wire [15:0] sjw16   = {sjw, 12'd0};
    wire [15:0] to_wrap = 16'd0 - phi;
    wire [15:0] adv     = (to_wrap < sjw16 && phi != 16'd0) ? to_wrap : sjw16;
    wire [15:0] back    = (phi < sjw16) ? phi : sjw16;

    reg [16:0] new17;
    reg        evaluate;
    reg [15:0] phi_next;

    always @* begin
        evaluate = 1'b0;
        new17    = 17'd0;
        phi_next = phi;
        if (latch_hit) begin
            phi_next = latch_phi;
        end else if (do_start) begin
            phi_next = {sph, 12'd0};
        end else if (do_hard) begin
            if (late_half) begin
                evaluate = 1'b1;
                new17    = {1'b1, sph, 12'd0};
            end
            phi_next = {sph, 12'd0};
        end else if (do_soft) begin
            if (!late_half) begin
                phi_next = phi - back;
            end else begin
                evaluate = 1'b1;
                new17    = {1'b0, phi} + {1'b0, adv};
                phi_next = new17[15:0];
            end
        end else if (do_edge) begin
            phi_next = 16'd0;
        end else if (tick && !stall) begin
            evaluate = 1'b1;
            new17    = {1'b0, phi} + inc17;
            phi_next = new17[15:0];
        end
    end

    // Crossing helper: {pre_wrap, post_wrap}
    function [1:0] pt_cross;
        input [15:0] old_p;
        input [16:0] nw_p;
        input [3:0]  pt;
        input        en;
        reg   [15:0] pp;
        begin
            pp = {pt, 12'd0};
            if (!en)
                pt_cross = 2'b00;
            else if (!nw_p[16])
                pt_cross = {1'b0, (pp > old_p) && (pp <= nw_p[15:0])};
            else
                pt_cross = {(pp > old_p), (pp <= nw_p[15:0])};
        end
    endfunction

    wire [1:0] cs = pt_cross(phi, new17, ps, evaluate);
    wire [1:0] cr = pt_cross(phi, new17, pr, evaluate & pr_en);
    wire [1:0] cf = pt_cross(phi, new17, pf, evaluate & pf_en);

    // EXT clock edge detection
    wire clk_rise = clk_in_now & ~clk_in_prev;
    wire clk_fall = ~clk_in_now & clk_in_prev;

    assign phi_q          = phi;
    assign ev_w           = evaluate & new17[16];
    assign ev_s_pre       = cs[1];
    assign ev_s_post      = cs[0];
    assign ev_edge_to     = ev_w & (run_mode == 2'd3);
    assign ev_cap_push    = do_edge & (emode == 2'd2);
    assign cap_val        = cap;
    assign ev_ivl_valid   = do_edge & (emode == 2'd1);
    assign ev_ivl_bit     = (phi >= {thr, 12'd0}) ^ (xorlev & ~sync_now);
    assign ev_edge_sample = (do_edge & (emode == 2'd0) & (ps == 4'd0))
                          | (edge_armed & (cs[0] | cs[1]) & (emode == 2'd0));
    assign ev_ext_launch  = clksrc_ext & (ext_launch_rise ? clk_rise : clk_fall);
    assign ev_ext_sample  = clksrc_ext & (ext_sample_rise ? clk_rise : clk_fall);
    assign started_now    = latch_hit | do_start;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phi          <= 16'd0;
            presc        <= 8'd0;
            wait_start_q <= 1'b0;
            hold_active  <= 1'b0;
            edge_armed   <= 1'b0;
            cap          <= 16'd0;
            clk_level    <= 1'b0;
            latch_valid  <= 1'b0;
            latch_age    <= 4'd0;
        end else begin
            phi   <= phi_next;
            presc <= tick ? div : (presc - 8'd1);

            // Capture tick counter
            if (do_edge & (emode == 2'd2))
                cap <= 16'd0;
            else if (tick && cap != 16'hFFFF)
                cap <= cap + 16'd1;

            // Start-edge latch tracking
            if (field_retired) begin
                latch_valid <= 1'b0;
                latch_age   <= 4'd0;
            end else if (q) begin
                latch_valid <= 1'b1;
                latch_age   <= 4'd0;
            end else if (latch_valid) begin
                if (latch_age == 4'd15)
                    latch_valid <= 1'b0;
                else
                    latch_age <= latch_age + 4'd1;
            end

            // Wait-for-start-edge state
            if (cancel_wait || latch_hit || do_start)
                wait_start_q <= 1'b0;
            else if (arm_wait_start)
                wait_start_q <= 1'b1;

            // Holdoff tracking
            if (latch_hit || do_start || do_hard || do_soft || do_edge)
                hold_active <= (hold != 4'd0);
            else if (hold_active && ((phi_next >= {hold, 12'd0}) || ev_w))
                hold_active <= 1'b0;

            // EDGE SAMPLE arm
            if (do_edge && (emode == 2'd0) && (ps != 4'd0))
                edge_armed <= 1'b1;
            else if ((edge_armed && (cs[0] | cs[1])) || ev_w)
                edge_armed <= 1'b0;

            // Clock-out level (R sets when slot_active or clk_free; F clears; NO ddrclk in v2)
            if ((cr[0] | cr[1]) && (slot_active || clk_free))
                clk_level <= 1'b1;
            else if (cf[0] | cf[1])
                clk_level <= 1'b0;
        end
    end
endmodule
