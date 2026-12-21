// Random differential test: src/route_table.v (per-lane decode) vs tb/equiv/route_table_ref.v (original).
`timescale 1ns/1ps
`default_nettype none
module tb_route_equiv;
    parameter NLANES = 4;
    parameter CYCLES = 200000;
    parameter SEED   = 1;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg [7:0] uio_in; reg [4:0] ui_proto_in;
    reg any_running, owner_we; reg [4:0] owner_pin; reg [2:0] owner_val;
    reg hirq_en, hirq_val;
    reg [NLANES*5-1:0] tx_pin, aux_pin, clk_pin, rx_pin, side_base;
    reg [NLANES*2-1:0] tx_mode, clk_mode, side_mode, width_sel;
    reg [NLANES-1:0] idle, diff, clkout, cpol, tx_drv, tx_lvl, par_en, aux_ovr, aux_val, clk_ovr, clk_ovr_val, clk_level;
    reg [NLANES*8-1:0] par_bits;
    reg [NLANES*4-1:0] side_en, side_val;

    wire [59:0] d_own, r_own; wire [23:0] d_sn, r_sn, d_sp, r_sp;
    wire [7:0] d_uo, r_uo, d_oe, r_oe; wire [6:0] d_po, r_po;

    `define RT_CONN(p) \
        .clk(clk), .rst_n(rst_n), .uio_in(uio_in), .ui_proto_in(ui_proto_in), .any_running(any_running), \
        .owner_we(owner_we), .owner_pin(owner_pin), .owner_val(owner_val), .hirq_en(hirq_en), .hirq_val(hirq_val), \
        .lane_tx_pin(tx_pin), .lane_aux_pin(aux_pin), .lane_clk_pin(clk_pin), .lane_rx_pin(rx_pin), \
        .lane_side_base(side_base), .lane_tx_mode(tx_mode), .lane_clk_mode(clk_mode), .lane_side_mode(side_mode), \
        .lane_idle(idle), .lane_diff(diff), .lane_clkout(clkout), .lane_cpol(cpol), .lane_width_sel(width_sel), \
        .lane_tx_drv(tx_drv), .lane_tx_lvl(tx_lvl), .lane_par_en(par_en), .lane_par_bits(par_bits), \
        .lane_aux_ovr(aux_ovr), .lane_aux_val(aux_val), .lane_clk_ovr(clk_ovr), .lane_clk_ovr_val(clk_ovr_val), \
        .lane_clk_level(clk_level), .lane_side_en(side_en), .lane_side_val(side_val), \
        .pin_owners_flat(p``own), .src_now(p``sn), .src_prev(p``sp), .uio_out(p``uo), .uio_oe(p``oe), .uo_proto_out(p``po)
    route_table     #(.NLANES(NLANES)) dut  (`RT_CONN(d_));
    route_table_ref #(.NLANES(NLANES)) ref_ (`RT_CONN(r_));

    integer seed, cyc, errors, j;
    function [4:0] rpin; input integer s; begin rpin = (($random(seed) & 7) == 0) ? 5'd31 : $unsigned($random(seed)) % 24; end endfunction
    initial begin
        seed = SEED; errors = 0;
        {uio_in, ui_proto_in, any_running, owner_we, owner_pin, owner_val, hirq_en, hirq_val} = 0;
        repeat (3) @(posedge clk); rst_n = 1;
        for (cyc = 0; cyc < CYCLES; cyc = cyc + 1) begin
            @(negedge clk);
            if ({d_own, d_sn, d_sp, d_uo, d_oe, d_po} !== {r_own, r_sn, r_sp, r_uo, r_oe, r_po}) begin
                errors = errors + 1;
                if (errors <= 5) $display("MISMATCH cyc=%0d oe d=%h r=%h out d=%h r=%h po d=%h r=%h", cyc, d_oe, r_oe, d_uo, r_uo, d_po, r_po);
            end
            uio_in = $random(seed); ui_proto_in = $random(seed);
            any_running = ($random(seed) & 3) == 0;
            owner_we = ($random(seed) & 1); owner_pin = $unsigned($random(seed)) % 22;
            owner_val = (($random(seed) & 3) == 0) ? 3'd7 : $random(seed);
            hirq_en = ($random(seed) & 7) == 0; hirq_val = $random(seed);
            if (($random(seed) & 15) == 0)   // lane config changes occasionally
                for (j = 0; j < NLANES; j = j + 1) begin
                    tx_pin[j*5 +: 5] = rpin(0); aux_pin[j*5 +: 5] = rpin(0); clk_pin[j*5 +: 5] = rpin(0);
                    rx_pin[j*5 +: 5] = rpin(0); side_base[j*5 +: 5] = rpin(0);
                    tx_mode[j*2 +: 2] = $random(seed); clk_mode[j*2 +: 2] = $random(seed);
                    side_mode[j*2 +: 2] = $random(seed); width_sel[j*2 +: 2] = $random(seed);
                    idle[j] = $random(seed); diff[j] = $random(seed); clkout[j] = $random(seed); cpol[j] = $random(seed);
                    par_en[j] = ($random(seed) & 3) == 0;
                end
            tx_drv = $random(seed); tx_lvl = $random(seed); aux_ovr = $random(seed) & $random(seed);
            aux_val = $random(seed); clk_ovr = $random(seed) & $random(seed); clk_ovr_val = $random(seed);
            clk_level = $random(seed); par_bits = {$random(seed), $random(seed)};
            side_en = $random(seed); side_val = $random(seed);
        end
        $display("route_table equivalence NLANES=%0d seed=%0d cycles=%0d mismatches=%0d %s", NLANES, SEED, CYCLES, errors, errors == 0 ? "PASS" : "FAIL");
        $finish;
    end
endmodule
