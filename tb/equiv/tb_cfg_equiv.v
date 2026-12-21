// Random differential test: src/cfg_regs.v (latch-backed config) vs tb/equiv/cfg_regs_ref.v.
// Host config writes are spaced >= 8 cycles apart (real SPI bytes are >= 32 apart). Latch-backed
// fields become visible one cycle later than the original flops, so outputs are compared on every
// cycle except the 3 cycles after a host config write.
`timescale 1ns/1ps
`default_nettype none
module tb_cfg_equiv;
    parameter NLANES = 4;
    parameter CYCLES = 200000;
    parameter SEED   = 1;
    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    reg   cfg_we;
    reg  [3:0] cfg_lane;
    reg  [5:0] cfg_addr;
    reg  [7:0] cfg_data;
    reg   selrx_we;
    reg  [3:0] selrx_val;
    reg  [NLANES*4-1:0] lane_irq_mask;
    reg  [NLANES*4-1:0] lane_irq_val;
    reg  [NLANES-1:0] lane_route_we;
    reg  [NLANES*3-1:0] lane_route_role;
    reg  [NLANES*5-1:0] lane_route_src;
    reg   ab_done;
    reg  [1:0] ab_done_lane;
    reg   ab_done_prof;
    reg  [7:0] ab_res_div;
    reg  [15:0] ab_res_inc;
    reg  [NLANES-1:0] stat_push;
    reg  [NLANES*16-1:0] stat_push_word;
    reg  [NLANES*10-1:0] stat_push_pos;
    reg  [NLANES-1:0] stat_pop;
    wire [3:0] d_selrx_q, r_selrx_q;
    wire  d_hirq_en_q, r_hirq_en_q;
    wire [3:0] d_irq_q, r_irq_q;
    wire [NLANES-1:0] d_stat_push_ovf, r_stat_push_ovf;
    wire [NLANES*2-1:0] d_stat_count, r_stat_count;
    wire [NLANES*16-1:0] d_stat_head_word, r_stat_head_word;
    wire [NLANES*10-1:0] d_stat_head_pos, r_stat_head_pos;
    wire  d_any_stat_nonempty, r_any_stat_nonempty;
    wire [NLANES*5-1:0] d_tx_pin, r_tx_pin;
    wire [NLANES*5-1:0] d_aux_pin, r_aux_pin;
    wire [NLANES*5-1:0] d_clk_pin, r_clk_pin;
    wire [NLANES*5-1:0] d_rx_pin, r_rx_pin;
    wire [NLANES*5-1:0] d_side_base, r_side_base;
    wire [NLANES*2-1:0] d_tx_mode, r_tx_mode;
    wire [NLANES*2-1:0] d_clk_mode, r_clk_mode;
    wire [NLANES*2-1:0] d_side_mode, r_side_mode;
    wire [NLANES-1:0] d_idle_lvl, r_idle_lvl;
    wire [NLANES-1:0] d_diff_en, r_diff_en;
    wire [NLANES-1:0] d_tx_inv, r_tx_inv;
    wire [NLANES-1:0] d_rx_inv, r_rx_inv;
    wire [NLANES-1:0] d_cpol, r_cpol;
    wire [NLANES-1:0] d_clkout, r_clkout;
    wire [NLANES-1:0] d_nrzi_en, r_nrzi_en;
    wire [NLANES-1:0] d_nrzi_toggle, r_nrzi_toggle;
    wire [NLANES-1:0] d_xorlev, r_xorlev;
    wire [NLANES-1:0] d_msb_first, r_msb_first;
    wire [NLANES-1:0] d_stretch_en, r_stretch_en;
    wire [NLANES-1:0] d_clksrc_ext, r_clksrc_ext;
    wire [NLANES-1:0] d_ext_launch_rise, r_ext_launch_rise;
    wire [NLANES-1:0] d_ext_sample_rise, r_ext_sample_rise;
    wire [NLANES-1:0] d_ext_pre, r_ext_pre;
    wire [NLANES-1:0] d_chain_en, r_chain_en;
    wire [NLANES*4-1:0] d_tx_ring_src, r_tx_ring_src;
    wire [NLANES*8-1:0] d_div_a, r_div_a;
    wire [NLANES*16-1:0] d_inc_a, r_inc_a;
    wire [NLANES*8-1:0] d_div_b, r_div_b;
    wire [NLANES*16-1:0] d_inc_b, r_inc_b;
    wire [NLANES-1:0] d_xen_a, r_xen_a;
    wire [NLANES-1:0] d_xen_b, r_xen_b;
    wire [NLANES*2-1:0] d_width_a, r_width_a;
    wire [NLANES*2-1:0] d_width_b, r_width_b;
    wire [NLANES*4-1:0] d_ps, r_ps;
    wire [NLANES*4-1:0] d_pr, r_pr;
    wire [NLANES*4-1:0] d_pf, r_pf;
    wire [NLANES-1:0] d_pr_en, r_pr_en;
    wire [NLANES-1:0] d_pf_en, r_pf_en;
    wire [NLANES*4-1:0] d_sph, r_sph;
    wire [NLANES*4-1:0] d_hold, r_hold;
    wire [NLANES*4-1:0] d_sjw, r_sjw;
    wire [NLANES*4-1:0] d_thr, r_thr;
    wire [NLANES*4-1:0] d_edge_latch, r_edge_latch;
    wire [NLANES*2-1:0] d_run_mode, r_run_mode;
    wire [NLANES*2-1:0] d_emode, r_emode;
    wire [NLANES*2-1:0] d_sedge, r_sedge;
    wire [NLANES*3-1:0] d_sync_src, r_sync_src;
    wire [NLANES*3-1:0] d_sdelay, r_sdelay;
    wire [NLANES*2-1:0] d_smode, r_smode;
    wire [NLANES*4-1:0] d_slen, r_slen;
    wire [NLANES*4-1:0] d_xlen0, r_xlen0;
    wire [NLANES*4-1:0] d_xlen1, r_xlen1;
    wire [NLANES*16-1:0] d_xpat0, r_xpat0;
    wire [NLANES*16-1:0] d_xpat1, r_xpat1;
    wire [NLANES*4-1:0] d_xsamp, r_xsamp;
    wire [NLANES*16-1:0] d_mpat, r_mpat;
    wire [NLANES*16-1:0] d_mmask, r_mmask;
    wire [NLANES*4-1:0] d_pm_mask, r_pm_mask;
    wire [NLANES*4-1:0] d_pm_val, r_pm_val;
    wire [NLANES*8-1:0] d_fvec, r_fvec;
    wire [NLANES*6-1:0] d_fmask, r_fmask;
    wire [NLANES*4-1:0] d_crc_wa, r_crc_wa;
    wire [NLANES*16-1:0] d_crc_pa, r_crc_pa;
    wire [NLANES*16-1:0] d_crc_ia, r_crc_ia;
    wire [NLANES*16-1:0] d_crc_ra, r_crc_ra;
    wire [NLANES-1:0] d_crc_xa, r_crc_xa;
    wire [NLANES*4-1:0] d_crc_wb, r_crc_wb;
    wire [NLANES*16-1:0] d_crc_pb, r_crc_pb;
    wire [NLANES*16-1:0] d_crc_ib, r_crc_ib;
    wire [NLANES*16-1:0] d_crc_rb, r_crc_rb;
    wire [NLANES-1:0] d_crc_xb, r_crc_xb;
    cfg_regs     #(.NLANES(NLANES)) dut  (.clk(clk), .rst_n(rst_n), .cfg_we(cfg_we), .cfg_lane(cfg_lane), .cfg_addr(cfg_addr), .cfg_data(cfg_data), .selrx_we(selrx_we), .selrx_val(selrx_val), .lane_irq_mask(lane_irq_mask), .lane_irq_val(lane_irq_val), .lane_route_we(lane_route_we), .lane_route_role(lane_route_role), .lane_route_src(lane_route_src), .ab_done(ab_done), .ab_done_lane(ab_done_lane), .ab_done_prof(ab_done_prof), .ab_res_div(ab_res_div), .ab_res_inc(ab_res_inc), .stat_push(stat_push), .stat_push_word(stat_push_word), .stat_push_pos(stat_push_pos), .stat_pop(stat_pop), .selrx_q(d_selrx_q), .hirq_en_q(d_hirq_en_q), .irq_q(d_irq_q), .stat_push_ovf(d_stat_push_ovf), .stat_count(d_stat_count), .stat_head_word(d_stat_head_word), .stat_head_pos(d_stat_head_pos), .any_stat_nonempty(d_any_stat_nonempty), .tx_pin(d_tx_pin), .aux_pin(d_aux_pin), .clk_pin(d_clk_pin), .rx_pin(d_rx_pin), .side_base(d_side_base), .tx_mode(d_tx_mode), .clk_mode(d_clk_mode), .side_mode(d_side_mode), .idle_lvl(d_idle_lvl), .diff_en(d_diff_en), .tx_inv(d_tx_inv), .rx_inv(d_rx_inv), .cpol(d_cpol), .clkout(d_clkout), .nrzi_en(d_nrzi_en), .nrzi_toggle(d_nrzi_toggle), .xorlev(d_xorlev), .msb_first(d_msb_first), .stretch_en(d_stretch_en), .clksrc_ext(d_clksrc_ext), .ext_launch_rise(d_ext_launch_rise), .ext_sample_rise(d_ext_sample_rise), .ext_pre(d_ext_pre), .chain_en(d_chain_en), .tx_ring_src(d_tx_ring_src), .div_a(d_div_a), .inc_a(d_inc_a), .div_b(d_div_b), .inc_b(d_inc_b), .xen_a(d_xen_a), .xen_b(d_xen_b), .width_a(d_width_a), .width_b(d_width_b), .ps(d_ps), .pr(d_pr), .pf(d_pf), .pr_en(d_pr_en), .pf_en(d_pf_en), .sph(d_sph), .hold(d_hold), .sjw(d_sjw), .thr(d_thr), .edge_latch(d_edge_latch), .run_mode(d_run_mode), .emode(d_emode), .sedge(d_sedge), .sync_src(d_sync_src), .sdelay(d_sdelay), .smode(d_smode), .slen(d_slen), .xlen0(d_xlen0), .xlen1(d_xlen1), .xpat0(d_xpat0), .xpat1(d_xpat1), .xsamp(d_xsamp), .mpat(d_mpat), .mmask(d_mmask), .pm_mask(d_pm_mask), .pm_val(d_pm_val), .fvec(d_fvec), .fmask(d_fmask), .crc_wa(d_crc_wa), .crc_pa(d_crc_pa), .crc_ia(d_crc_ia), .crc_ra(d_crc_ra), .crc_xa(d_crc_xa), .crc_wb(d_crc_wb), .crc_pb(d_crc_pb), .crc_ib(d_crc_ib), .crc_rb(d_crc_rb), .crc_xb(d_crc_xb));
    cfg_regs_ref #(.NLANES(NLANES)) ref_ (.clk(clk), .rst_n(rst_n), .cfg_we(cfg_we), .cfg_lane(cfg_lane), .cfg_addr(cfg_addr), .cfg_data(cfg_data), .selrx_we(selrx_we), .selrx_val(selrx_val), .lane_irq_mask(lane_irq_mask), .lane_irq_val(lane_irq_val), .lane_route_we(lane_route_we), .lane_route_role(lane_route_role), .lane_route_src(lane_route_src), .ab_done(ab_done), .ab_done_lane(ab_done_lane), .ab_done_prof(ab_done_prof), .ab_res_div(ab_res_div), .ab_res_inc(ab_res_inc), .stat_push(stat_push), .stat_push_word(stat_push_word), .stat_push_pos(stat_push_pos), .stat_pop(stat_pop), .selrx_q(r_selrx_q), .hirq_en_q(r_hirq_en_q), .irq_q(r_irq_q), .stat_push_ovf(r_stat_push_ovf), .stat_count(r_stat_count), .stat_head_word(r_stat_head_word), .stat_head_pos(r_stat_head_pos), .any_stat_nonempty(r_any_stat_nonempty), .tx_pin(r_tx_pin), .aux_pin(r_aux_pin), .clk_pin(r_clk_pin), .rx_pin(r_rx_pin), .side_base(r_side_base), .tx_mode(r_tx_mode), .clk_mode(r_clk_mode), .side_mode(r_side_mode), .idle_lvl(r_idle_lvl), .diff_en(r_diff_en), .tx_inv(r_tx_inv), .rx_inv(r_rx_inv), .cpol(r_cpol), .clkout(r_clkout), .nrzi_en(r_nrzi_en), .nrzi_toggle(r_nrzi_toggle), .xorlev(r_xorlev), .msb_first(r_msb_first), .stretch_en(r_stretch_en), .clksrc_ext(r_clksrc_ext), .ext_launch_rise(r_ext_launch_rise), .ext_sample_rise(r_ext_sample_rise), .ext_pre(r_ext_pre), .chain_en(r_chain_en), .tx_ring_src(r_tx_ring_src), .div_a(r_div_a), .inc_a(r_inc_a), .div_b(r_div_b), .inc_b(r_inc_b), .xen_a(r_xen_a), .xen_b(r_xen_b), .width_a(r_width_a), .width_b(r_width_b), .ps(r_ps), .pr(r_pr), .pf(r_pf), .pr_en(r_pr_en), .pf_en(r_pf_en), .sph(r_sph), .hold(r_hold), .sjw(r_sjw), .thr(r_thr), .edge_latch(r_edge_latch), .run_mode(r_run_mode), .emode(r_emode), .sedge(r_sedge), .sync_src(r_sync_src), .sdelay(r_sdelay), .smode(r_smode), .slen(r_slen), .xlen0(r_xlen0), .xlen1(r_xlen1), .xpat0(r_xpat0), .xpat1(r_xpat1), .xsamp(r_xsamp), .mpat(r_mpat), .mmask(r_mmask), .pm_mask(r_pm_mask), .pm_val(r_pm_val), .fvec(r_fvec), .fmask(r_fmask), .crc_wa(r_crc_wa), .crc_pa(r_crc_pa), .crc_ia(r_crc_ia), .crc_ra(r_crc_ra), .crc_xa(r_crc_xa), .crc_wb(r_crc_wb), .crc_pb(r_crc_pb), .crc_ib(r_crc_ib), .crc_rb(r_crc_rb), .crc_xb(r_crc_xb));
    wire [4095:0] d_all = {d_selrx_q, d_hirq_en_q, d_irq_q, d_stat_push_ovf, d_stat_count, d_stat_head_word, d_stat_head_pos, d_any_stat_nonempty, d_tx_pin, d_aux_pin, d_clk_pin, d_rx_pin, d_side_base, d_tx_mode, d_clk_mode, d_side_mode, d_idle_lvl, d_diff_en, d_tx_inv, d_rx_inv, d_cpol, d_clkout, d_nrzi_en, d_nrzi_toggle, d_xorlev, d_msb_first, d_stretch_en, d_clksrc_ext, d_ext_launch_rise, d_ext_sample_rise, d_ext_pre, d_chain_en, d_tx_ring_src, d_div_a, d_inc_a, d_div_b, d_inc_b, d_xen_a, d_xen_b, d_width_a, d_width_b, d_ps, d_pr, d_pf, d_pr_en, d_pf_en, d_sph, d_hold, d_sjw, d_thr, d_edge_latch, d_run_mode, d_emode, d_sedge, d_sync_src, d_sdelay, d_smode, d_slen, d_xlen0, d_xlen1, d_xpat0, d_xpat1, d_xsamp, d_mpat, d_mmask, d_pm_mask, d_pm_val, d_fvec, d_fmask, d_crc_wa, d_crc_pa, d_crc_ia, d_crc_ra, d_crc_xa, d_crc_wb, d_crc_pb, d_crc_ib, d_crc_rb, d_crc_xb};
    wire [4095:0] r_all = {r_selrx_q, r_hirq_en_q, r_irq_q, r_stat_push_ovf, r_stat_count, r_stat_head_word, r_stat_head_pos, r_any_stat_nonempty, r_tx_pin, r_aux_pin, r_clk_pin, r_rx_pin, r_side_base, r_tx_mode, r_clk_mode, r_side_mode, r_idle_lvl, r_diff_en, r_tx_inv, r_rx_inv, r_cpol, r_clkout, r_nrzi_en, r_nrzi_toggle, r_xorlev, r_msb_first, r_stretch_en, r_clksrc_ext, r_ext_launch_rise, r_ext_sample_rise, r_ext_pre, r_chain_en, r_tx_ring_src, r_div_a, r_inc_a, r_div_b, r_inc_b, r_xen_a, r_xen_b, r_width_a, r_width_b, r_ps, r_pr, r_pf, r_pr_en, r_pf_en, r_sph, r_hold, r_sjw, r_thr, r_edge_latch, r_run_mode, r_emode, r_sedge, r_sync_src, r_sdelay, r_smode, r_slen, r_xlen0, r_xlen1, r_xpat0, r_xpat1, r_xsamp, r_mpat, r_mmask, r_pm_mask, r_pm_val, r_fvec, r_fmask, r_crc_wa, r_crc_pa, r_crc_ia, r_crc_ra, r_crc_xa, r_crc_wb, r_crc_pb, r_crc_ib, r_crc_rb, r_crc_xb};
    integer seed, cyc, errors, since_wr, compared;
    initial begin
        seed = SEED; errors = 0; since_wr = 100; compared = 0;
        cfg_we = 0;
        cfg_lane = 0;
        cfg_addr = 0;
        cfg_data = 0;
        selrx_we = 0;
        selrx_val = 0;
        lane_irq_mask = 0;
        lane_irq_val = 0;
        lane_route_we = 0;
        lane_route_role = 0;
        lane_route_src = 0;
        ab_done = 0;
        ab_done_lane = 0;
        ab_done_prof = 0;
        ab_res_div = 0;
        ab_res_inc = 0;
        stat_push = 0;
        stat_push_word = 0;
        stat_push_pos = 0;
        stat_pop = 0;
        repeat (3) @(posedge clk); rst_n = 1;
        for (cyc = 0; cyc < CYCLES; cyc = cyc + 1) begin
            @(negedge clk);
            if (since_wr > 3) begin
                compared = compared + 1;
                if (d_all !== r_all) begin
                    errors = errors + 1;
                    if (errors <= 5) $display("MISMATCH cyc=%0d diff=%h", cyc, d_all ^ r_all);
                end
            end
            since_wr = since_wr + 1;
            cfg_we = 0;
            if (since_wr >= 8 && ($random(seed) & 1)) begin
                cfg_we = 1; since_wr = 0;
                cfg_lane = (($random(seed) & 7) == 0) ? 4'hF : $unsigned($random(seed)) % 5;
                cfg_addr = $unsigned($random(seed)) % 52;
                cfg_data = $random(seed);
            end
            selrx_we = $random(seed) & $random(seed) & $random(seed);
            selrx_val = {$random(seed), $random(seed), $random(seed), $random(seed)};
            lane_irq_mask = {$random(seed), $random(seed), $random(seed), $random(seed)};
            lane_irq_val = {$random(seed), $random(seed), $random(seed), $random(seed)};
            lane_route_we = $random(seed) & $random(seed) & $random(seed);
            lane_route_role = {$random(seed), $random(seed), $random(seed), $random(seed)};
            lane_route_src = {$random(seed), $random(seed), $random(seed), $random(seed)};
            ab_done = $random(seed) & $random(seed) & $random(seed);
            ab_done_lane = {$random(seed), $random(seed), $random(seed), $random(seed)};
            ab_done_prof = {$random(seed), $random(seed), $random(seed), $random(seed)};
            ab_res_div = {$random(seed), $random(seed), $random(seed), $random(seed)};
            ab_res_inc = {$random(seed), $random(seed), $random(seed), $random(seed)};
            stat_push = $random(seed) & $random(seed) & $random(seed);
            stat_push_word = {$random(seed), $random(seed), $random(seed), $random(seed)};
            stat_push_pos = {$random(seed), $random(seed), $random(seed), $random(seed)};
            stat_pop = $random(seed) & $random(seed) & $random(seed);
        end
        $display("cfg_regs equivalence NLANES=%0d seed=%0d cycles=%0d compared=%0d mismatches=%0d %s",
                 NLANES, SEED, CYCLES, compared, errors, errors == 0 ? "PASS" : "FAIL");
        $finish;
    end
endmodule
