// Block 6: LOOM v2 Frame-Plane Sequencer (one per lane).
// Executes the full LOOM v2 16-bit ISA (TX, RX/RXU, TXI, WAIT, SET, JMP8, LD, DLY,
// CTL [22 sub-ops incl. AUTOBAUD & LISTEN], LDR, JRX [page-local], ROUTE [chip boundary]).
// Drives lane_timing, lane_coding, lane_match, crc_unit, ring_sram staging, cfg_regs, and listener.
// Supports general fault vector (fvec/fmask), sticky OVERRUN & ROUTEERR, and rx_bnd_seen.
// Every flop is reset (async assert, sync release). Zero latches.
`timescale 1ns/1ps
`include "loom_defs.vh"

module lane_seq #(
    parameter [1:0] LANE_ID = 2'd0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Host RUN / STOP control
    input  wire        host_start,
    input  wire [7:0]  host_start_pc,
    input  wire        host_stop,
    output reg         running,
    output wire [7:0]  pc_q,
    output wire [10:0] flags_q,

    // Prefetch interface (from fixed_fetch)
    input  wire        pf_valid,
    input  wire [15:0] pf_word,
    input  wire [7:0]  pf_pc,
    output wire        pf_pop,
    output wire        branch_pulse,
    output wire [7:0]  branch_pc,

    // Synchronized 24 sources & pin owners (from route_table)
    input  wire [23:0] src_now,
    input  wire [23:0] src_prev,
    input  wire [59:0] pin_owners_flat,

    // Shared IRQs (from/to cfg_regs)
    input  wire [3:0]  irq_in,
    output reg  [3:0]  irq_mask_out,
    output reg  [3:0]  irq_val_out,

    // Configuration inputs (from cfg_regs)
    input  wire [4:0]  tx_pin,
    input  wire [4:0]  aux_pin,
    input  wire [4:0]  clk_pin,
    input  wire [4:0]  rx_pin,
    input  wire [4:0]  side_base,
    input  wire        idle_lvl,
    input  wire        clkout,
    input  wire        msb_first,
    input  wire        nrzi_en,
    input  wire        clksrc_ext,
    input  wire        ext_pre,
    input  wire [1:0]  run_mode,
    input  wire [1:0]  emode,
    input  wire [3:0]  ps,
    input  wire        xen_a,
    input  wire        xen_b,
    input  wire [1:0]  width_a,
    input  wire [1:0]  width_b,
    input  wire [1:0]  smode,
    input  wire [3:0]  xsamp,
    input  wire [7:0]  fvec,
    input  wire [5:0]  fmask,

    // Runtime ROUTE writeback to cfg_regs
    output reg         route_we,
    output reg  [2:0]  route_role,
    output reg  [4:0]  route_src,

    // Status queue push (to cfg_regs)
    output reg         stat_push,
    output reg  [15:0] stat_push_word,
    output wire [9:0]  stat_push_pos,
    input  wire        stat_push_ovf,

    // Timing unit interface (lane_timing)
    output reg         prof_sel,
    output wire        arm_wait_start,
    output wire        cancel_wait,
    output wire        field_retired,
    output wire        suppress_sync,
    output wire        slot_active_out,
    output reg         clk_free,
    input  wire        ev_w,
    input  wire        ev_s_pre,
    input  wire        ev_s_post,
    input  wire        ev_edge_to,
    input  wire        ev_cap_push,
    input  wire [15:0] cap_val,
    input  wire        ev_ivl_valid,
    input  wire        ev_ivl_bit,
    input  wire        ev_edge_sample,
    input  wire        ev_ext_launch,
    input  wire        ev_ext_sample,
    input  wire        started_now,
    input  wire        wait_start_q,
    input  wire [15:0] phi_q,

    // Coding chain interface (lane_coding)
    input  wire [3:0]  tx_subbits_cnt,
    input  wire        tx_next_fifo_bit,
    output reg         tx_pop_fifo_bit,
    output reg         tx_align_clr,
    output reg         nrzi_rst,
    output reg         stuff_rst,
    output reg         stuff_feed_data,
    output reg         stuff_feed_bit,
    output reg         stuff_feed_stuffed,
    output reg         stuff_stuffed_bit,
    input  wire        stuff_due,
    input  wire        stuff_val_out,
    output reg         tx_launch_bit,
    output reg         tx_launch_cont,
    output reg         tx_bit_in,
    output reg         tx_was_idle,
    input  wire        sym_done_q,
    input  wire [3:0]  chip_idx_q,
    input  wire        tx_level_q,
    input  wire        tx_coded_out,
    output wire        samp_ev,
    output wire        cur_slot_bit,
    output wire        cur_slot_stuff,
    input  wire        samp_fire,
    input  wire        samp_slot_bit,
    input  wire        samp_slot_stuff,
    input  wire [3:0]  samp_chip_idx,
    input  wire        samp_pend_any,
    output wire        rx_nrzi_step,
    input  wire        rx_decoded_bit,
    output reg         rx_push_bit_en,
    output reg         rx_push_bit_val,
    output reg         rx_flush_en,
    output reg         rx_drop_en,
    input  wire        rx_byte_we,
    input  wire [7:0]  rx_byte_val,
    input  wire [15:0] rx_hist_q,

    // Matcher & echo compare interface (lane_match)
    output reg         hist_clr,
    output wire        match_bit_valid,
    output wire        match_bit_in,
    output wire        match_has_tx,
    output wire        match_arb,
    output wire        match_lost,
    output wire        match_slot_bit,
    input  wire        pat_match,
    input  wire        pin_match,
    input  wire        echo_arblost,
    input  wire        echo_biterr,

    // CRC interface (crc_pair)
    output reg         crc_init_en,
    output reg         crc_init_bank,
    output reg         crc_feed_en,
    output reg         crc_feed_bit,
    output reg         crc_shout_en,
    input  wire        crc_bit_out,
    input  wire        crc_ok,

    // Ring SRAM staging interface (ring_sram)
    input  wire        tx_stage_vld,
    input  wire [1:0]  tx_stage_cnt,
    input  wire [7:0]  tx_stage_data,
    input  wire [10:0] tx_avail_bytes,
    output reg         tx_mark_pulse,
    output reg         tx_rewind_pulse,
    output reg         tx_commit_pulse,
    output reg         rx_push_byte_en,
    output reg  [7:0]  rx_push_byte_val,
    input  wire        rx_overrun_pulse,
    input  wire [9:0]  rx_pos_in,

    // Listener interface (CTL AUTOBAUD & CTL LISTEN)
    output reg         ctl_listen_en,
    output reg         ctl_listen_ch,
    output reg         ctl_listen_run,
    output reg         ctl_listen_clr,
    output reg         ab_req,
    output reg         ab_ch,
    output reg         ab_prof,
    output reg         ab_mode,
    output reg  [3:0]  ab_m_ovr,
    input  wire        ab_busy,
    input  wire        ab_done,
    input  wire [1:0]  ab_done_lane,

    // Drive outputs to route_table
    output wire        drv_tx_en,
    output wire        drv_tx_lvl,
    output wire        drv_par_en,
    output wire [7:0]  drv_par_bits,
    output wire        drv_aux_ovr,
    output wire        drv_aux_val,
    output wire        drv_clk_ovr,
    output wire        drv_clk_ovr_val,
    output wire [3:0]  drv_side_en,
    output wire [3:0]  drv_side_val,
    output wire [1:0]  active_width_sel
);
    // ---------------- Thread state ----------------
    reg        ir_valid;
    reg [15:0] ir;
    reg [7:0]  ir_pc;
    reg [15:0] reg_x, reg_y, reg_t;
    reg        reg_t64;
    reg [5:0]  t64_cnt;
    reg [7:0]  lastbyte;

    // Sticky flags: {routeerr, edgeto, overrun, underrun, timeout, serr, biterr, arblost, last}
    reg f_last, f_arblost, f_biterr, f_serr, f_timeout, f_underrun, f_edgeto, f_overrun, f_routeerr;

    // Pin override & side-set state
    reg        ovr_tx_en, ovr_tx_val;
    reg        ovr_clk_en, ovr_clk_val;
    reg        ovr_aux_en, ovr_aux_val;
    reg [3:0]  side_en, side_val;
    reg        staged_vld;
    reg [1:0]  staged_grp;
    reg [3:0]  staged_mask, staged_val;

    // Multi-cycle operation state
    // Field state: 0=NONE, 1=AVAIL, 2=ARMED, 3=RUN
    reg [1:0]  fld_state;
    reg        fld_is_tx;
    reg        fld_has_tx, fld_has_rx;
    reg [5:0]  fld_n;         // 1..32
    reg [2:0]  fld_src;       // 0=FIFO, 1=CRC, 2=ZEROS, 3=ONES, 4=IMM
    reg [1:0]  fld_rxmode;    // 0=COUNT, 2=PIN, 3=EDGE
    reg        fld_C, fld_S, fld_R, fld_A, fld_L, fld_W, fld_D;
    reg [7:0]  fld_imm;
    reg [2:0]  fld_imm_i;
    reg [5:0]  fld_tx_rem, fld_rx_rem;
    reg        fld_tx_done, fld_rx_done;
    reg        fld_lost, fld_first, fld_tmo;

    // Active slot state
    reg        slot_active;
    reg        slot_tx;
    reg        slot_rx;
    reg        slot_bit;
    reg        slot_stuff;
    reg        rx_bnd_seen;
    reg        fault_rel_pend;
    reg        par_en;
    reg [7:0]  par_bits;

    // DLY / SET BND / ROUTE BND state
    reg        dly_active;
    reg [12:0] dly_cnt;
    reg        bnd_set_pend;
    reg [1:0]  bnd_set_grp;
    reg [3:0]  bnd_set_mask, bnd_set_val;
    reg        bnd_route_pend;
    reg [2:0]  bnd_route_role;
    reg [4:0]  bnd_route_src;

    // WAIT state
    reg        wait_active;
    reg [3:0]  wait_cond;
    reg [7:0]  wait_arg;
    reg        wait_has_to;
    reg        hunting;

    // LDR multi-bit serial read state (pulls 8 or 16 bits from tx_stage across cycles cleanly)
    reg        ldr_active;
    reg [1:0]  ldr_dst;
    reg [1:0]  ldr_xf;
    reg [4:0]  ldr_rem;
    reg [4:0]  ldr_idx;
    reg [15:0] ldr_acc;

    // AUTOBAUD wait state
    reg        ab_wait_active;
    reg        ab_wait_issued;
    reg        ab_wait_ch;
    reg        ab_wait_prof;
    reg        ab_wait_mode;
    reg [3:0]  ab_wait_m;

    // CAPTURE 2nd byte push state (16-bit capture pushes lo byte then hi byte)
    reg        cap_hi_pend;
    reg [7:0]  cap_hi_byte;

    // Branch / fault pulses
    reg        do_branch;
    reg [7:0]  do_branch_pc;
    reg        do_retire_fld;

    // Decode fields of current instruction
    wire [3:0]  d_op    = ir[15:12];
    wire [5:0]  d_n     = {1'b0, ir[11:7]} + 6'd1;
    wire [1:0]  d_sel   = ir[6:5];
    wire        d_C     = ir[4];
    wire        d_S     = ir[3];
    wire        d_f2    = ir[2];
    wire        d_f1    = ir[1];
    wire        d_L     = ir[0];
    wire [3:0]  d_txi_n = {1'b0, ir[11:9]} + 4'd1;
    wire [7:0]  d_txi_i = ir[8:1];
    wire        d_txi_s = ir[0];
    wire [3:0]  d_wcond = ir[11:8];
    wire [7:0]  d_warg  = ir[7:0];
    wire [3:0]  d_smask = ir[11:8];
    wire [3:0]  d_sval  = ir[7:4];
    wire [1:0]  d_smode = ir[3:2];
    wire [1:0]  d_sgrp  = ir[1:0];
    wire [7:0]  d_jaddr = ir[11:4];
    wire [3:0]  d_jcond = ir[3:0];
    wire [1:0]  d_lddst = ir[11:10];
    wire [9:0]  d_ldimm = ir[9:0];
    wire [12:0] d_dlyn  = (ir[11:0] == 12'd0) ? 13'd4096 : {1'b0, ir[11:0]};
    wire [4:0]  d_csub  = ir[11:7];
    wire [6:0]  d_carg  = ir[6:0];
    wire [1:0]  d_lsrc  = ir[9:8];
    wire [3:0]  d_lk    = {1'b0, ir[7:5]} + 4'd1;
    wire [1:0]  d_lxf   = ir[4:3];
    wire [5:0]  d_jrx_a = ir[11:6];
    wire        d_jrx_ne= ir[5];
    wire        d_jrx_hi= ir[4];
    wire [3:0]  d_jrx_im= ir[3:0];
    wire [2:0]  d_rrole = ir[11:9];
    wire [4:0]  d_rsrc  = ir[8:4];

    // Helpers
    wire        cur_xen   = prof_sel ? xen_b : xen_a;
    wire [1:0]  cur_wsel  = prof_sel ? width_b : width_a;
    wire [3:0]  cur_width = (cur_wsel == 2'd0) ? 4'd1 : (cur_wsel == 2'd1) ? 4'd2 : (cur_wsel == 2'd2) ? 4'd4 : 4'd8;
    wire [14:0] tx_avail_bits  = {tx_avail_bytes, 3'b000} + {11'd0, tx_subbits_cnt};
    wire [5:0]  tx_staged_bits = {1'b0, tx_stage_cnt, 3'b000} + {2'd0, tx_subbits_cnt};

    assign pc_q            = ir_pc;
    assign active_width_sel= cur_wsel;
    assign flags_q         = {f_routeerr, f_edgeto, f_overrun, 1'b1, f_underrun, f_timeout, f_serr, f_biterr, f_arblost, crc_ok, f_last};
    assign stat_push_pos   = rx_pos_in;
    assign slot_active_out = slot_active;
    assign suppress_sync   = (fld_state == 2'd3) && fld_has_tx && !fld_lost && slot_tx && (!fld_has_rx || !tx_level_q);
    assign cur_slot_bit    = slot_bit;
    assign cur_slot_stuff  = slot_stuff;
    assign field_retired   = (fld_state != 2'd0);
    assign branch_pulse    = do_branch;
    assign branch_pc       = do_branch_pc;

    // Pop from prefetch buffer when running, no active instruction, and prefetch has a word
    wire busy_multi = (fld_state != 2'd0) || dly_active || wait_active || ldr_active || ab_wait_active;
    assign pf_pop   = running && !ir_valid && !busy_multi && pf_valid && !do_branch;

    // Drive outputs to route_table
    assign drv_tx_en       = ovr_tx_en ? 1'b1 : slot_tx;
    assign drv_tx_lvl      = ovr_tx_en ? ovr_tx_val : tx_coded_out;
    assign drv_par_en      = par_en && !ovr_tx_en;
    assign drv_par_bits    = par_bits;
    assign drv_aux_ovr     = ovr_aux_en;
    assign drv_aux_val     = ovr_aux_val;
    assign drv_clk_ovr     = ovr_clk_en;
    assign drv_clk_ovr_val = ovr_clk_val;
    assign drv_side_en     = side_en;
    assign drv_side_val    = side_val;

    // Sample event trigger (INT or EDGE or EXT)
    wire int_s_ev = (!clksrc_ext) && (ev_s_pre | ev_s_post)
                  && ((run_mode != 2'd3) || hunting)
                  && (hunting || slot_rx);
    wire edge_s_ev = (!clksrc_ext) && (run_mode == 2'd3) && (emode == 2'd0) && ev_edge_sample;
    wire ext_s_ev  = clksrc_ext && ev_ext_sample && (hunting || slot_rx || (fld_state == 2'd3 && fld_has_rx));
    assign samp_ev = int_s_ev | edge_s_ev | ext_s_ev;

    wire samp_now_valid = samp_fire | ev_ivl_valid;
    wire samp_bit_d     = ev_ivl_valid ? ev_ivl_bit : rx_decoded_bit;
    wire rx_active_now  = (fld_state == 2'd3) && fld_has_rx && !fld_rx_done;
    wire samp_xpand_skip= rx_active_now && fld_has_tx && cur_xen && (samp_chip_idx != xsamp);
    wire samp_consume   = samp_now_valid && (rx_active_now || hunting) && !samp_xpand_skip;

    assign rx_nrzi_step    = samp_fire && (rx_active_now || hunting) && !samp_xpand_skip && !(rx_active_now && fld_rxmode == 2'd2 && pin_match);
    assign match_bit_valid = samp_consume && !(rx_active_now && fld_rxmode == 2'd2 && pin_match);
    assign match_bit_in    = samp_bit_d;
    assign match_has_tx    = rx_active_now && fld_has_tx;
    assign match_arb       = fld_A;
    assign match_lost      = fld_lost;
    assign match_slot_bit  = samp_slot_bit;

    // Timing W-start arming & cancellation
    wire can_arm_tx = (!fld_has_tx) || (fld_src != 3'd0)
                    || ((tx_avail_bits >= {9'd0, fld_n}) && (tx_staged_bits >= ((fld_n < 6'd8) ? fld_n : 6'd8)));
    wire arming_now = (fld_state == 2'd1) && can_arm_tx;
    assign arm_wait_start = arming_now && fld_W;
    assign cancel_wait    = host_stop || (do_branch && fld_state != 2'd0);

    // Helper: JMP condition evaluation
    reg jmp_taken;
    always @* begin
        case (d_jcond)
            4'd0:  jmp_taken = 1'b1;
            4'd1:  jmp_taken = (reg_x == 16'd0);
            4'd2:  jmp_taken = ((reg_x - 16'd1) != 16'd0);
            4'd3:  jmp_taken = ((reg_y - 16'd1) != 16'd0);
            4'd4:  jmp_taken = (f_last == 1'b0);
            4'd5:  jmp_taken = (f_last == 1'b1);
            4'd6:  jmp_taken = crc_ok;
            4'd7:  jmp_taken = ~crc_ok;
            4'd8:  jmp_taken = f_arblost;
            4'd9:  jmp_taken = f_timeout;
            4'd10: jmp_taken = f_biterr;
            4'd11: jmp_taken = f_serr;
            4'd12: jmp_taken = (tx_avail_bits == 15'd0);
            4'd13: jmp_taken = (tx_avail_bits != 15'd0);
            4'd14: jmp_taken = irq_in[0];
            4'd15: jmp_taken = (reg_x != 16'd0);
        endcase
    end

    // Helper: WAIT condition evaluation
    reg wait_ok;
    always @* begin
        wait_ok = 1'b0;
        case (wait_cond)
            4'd0: wait_ok = (wait_arg < 8'd24) && (src_now[wait_arg[4:0]] == 1'b1);
            4'd1: wait_ok = (wait_arg < 8'd24) && (src_now[wait_arg[4:0]] == 1'b0);
            4'd2: wait_ok = (wait_arg < 8'd24) && (src_now[wait_arg[4:0]] == 1'b1) && (src_prev[wait_arg[4:0]] == 1'b0);
            4'd3: wait_ok = (wait_arg < 8'd24) && (src_now[wait_arg[4:0]] == 1'b0) && (src_prev[wait_arg[4:0]] == 1'b1);
            4'd4: wait_ok = pat_match;
            4'd5: wait_ok = (reg_t == 16'd0);
            4'd6: wait_ok = (tx_avail_bits >= ({7'd0, (wait_arg == 8'd0 ? 8'd1 : wait_arg)} << 3));
            4'd7: wait_ok = (irq_in[wait_arg[1:0]] == 1'b1);
            4'd8: wait_ok = pin_match;
            4'd9: wait_ok = (irq_in[wait_arg[1:0]] == 1'b0);
            default: wait_ok = 1'b0;
        endcase
    end

    // Helper: LDR transform
    function [15:0] ldr_xform;
        input [15:0] v;
        input [1:0]  xf;
        begin
            case (xf)
                2'd1: ldr_xform = (v > 16'd8) ? 16'd8 : v;
                2'd2: begin
                    case (v[3:0])
                        4'd0:  ldr_xform = 16'd0;  4'd1:  ldr_xform = 16'd1;
                        4'd2:  ldr_xform = 16'd2;  4'd3:  ldr_xform = 16'd3;
                        4'd4:  ldr_xform = 16'd4;  4'd5:  ldr_xform = 16'd5;
                        4'd6:  ldr_xform = 16'd6;  4'd7:  ldr_xform = 16'd7;
                        4'd8:  ldr_xform = 16'd8;  4'd9:  ldr_xform = 16'd12;
                        4'd10: ldr_xform = 16'd16; 4'd11: ldr_xform = 16'd20;
                        4'd12: ldr_xform = 16'd24; 4'd13: ldr_xform = 16'd32;
                        4'd14: ldr_xform = 16'd48; default: ldr_xform = 16'd64;
                    endcase
                end
                2'd3: ldr_xform = (v > 16'd0) ? (v - 16'd1) : 16'd0;
                default: ldr_xform = v;
            endcase
        end
    endfunction

    // Check pin ownership for ROUTE
    wire [2:0] bnd_route_owner = (bnd_route_src < 5'd20)
                               ? pin_owners_flat[bnd_route_src*3 +: 3]
                               : `LOOM_OWNER_NONE;
    wire       bnd_route_is_out = (bnd_route_role != `ROLE_RX) && (bnd_route_role <= `ROLE_SIDE);
    wire       bnd_route_illegal = bnd_route_is_out && (bnd_route_src < 5'd20)
                                 && ((bnd_route_owner != {1'b0, LANE_ID}) || (bnd_route_src >= 5'd15));

    // Combinational outputs for single-cycle pulses (defaults 0 -> zero latches!)
    reg        bnd_fire;
    reg        tx_need_bit;
    reg        tx_bit_sel;
    reg        tx_is_stuff;
    reg        bus_view;
    reg        rx_is_stuff;
    reg        rx_stuff_err;
    reg        fault_hit;

    always @* begin
        // Default all combinational control outputs to 0
        irq_mask_out       = 4'd0;
        irq_val_out        = 4'd0;
        route_we           = 1'b0;
        route_role         = 3'd0;
        route_src          = `LOOM_ROUTE_NONE;
        stat_push          = 1'b0;
        stat_push_word     = 16'd0;
        tx_pop_fifo_bit    = 1'b0;
        tx_align_clr       = 1'b0;
        nrzi_rst           = 1'b0;
        stuff_rst          = 1'b0;
        stuff_feed_data    = 1'b0;
        stuff_feed_bit     = 1'b0;
        stuff_feed_stuffed = 1'b0;
        stuff_stuffed_bit  = 1'b0;
        tx_launch_bit      = 1'b0;
        tx_launch_cont     = 1'b0;
        tx_bit_in          = 1'b1;
        tx_was_idle        = 1'b0;
        rx_push_bit_en     = 1'b0;
        rx_push_bit_val    = 1'b0;
        rx_flush_en        = 1'b0;
        rx_drop_en         = 1'b0;
        hist_clr           = 1'b0;
        crc_init_en        = 1'b0;
        crc_init_bank      = 1'b0;
        crc_feed_en        = 1'b0;
        crc_feed_bit       = 1'b0;
        crc_shout_en       = 1'b0;
        tx_mark_pulse      = 1'b0;
        tx_rewind_pulse    = 1'b0;
        tx_commit_pulse    = 1'b0;
        rx_push_byte_en    = 1'b0;
        rx_push_byte_val   = 8'd0;
        ctl_listen_en      = 1'b0;
        ctl_listen_ch      = 1'b0;
        ctl_listen_run     = 1'b0;
        ctl_listen_clr     = 1'b0;
        ab_req             = 1'b0;
        ab_ch              = 1'b0;
        ab_prof            = 1'b0;
        ab_mode            = 1'b0;
        ab_m_ovr           = 4'd0;
        do_branch          = 1'b0;
        do_branch_pc       = 8'd0;
        do_retire_fld      = 1'b0;

        bnd_fire           = (!clksrc_ext && ev_w) || (clksrc_ext && ev_ext_launch && (fld_state == 2'd3))
                           || (clksrc_ext && (fld_state == 2'd2) && fld_has_tx && ext_pre);
        tx_need_bit        = 1'b0;
        tx_bit_sel         = 1'b1;
        tx_is_stuff        = 1'b0;
        bus_view           = (!fld_has_tx) || fld_A || fld_lost;
        rx_is_stuff        = 1'b0;
        rx_stuff_err       = 1'b0;
        fault_hit          = 1'b0;

        // Pass packed RX byte from lane_coding into ring_sram staging
        if (rx_byte_we) begin
            rx_push_byte_en  = 1'b1;
            rx_push_byte_val = rx_byte_val;
        end

        // EDGE CAPTURE 16-bit push (lo byte immediately, hi byte next cycle)
        if (cap_hi_pend) begin
            rx_push_byte_en  = 1'b1;
            rx_push_byte_val = cap_hi_byte;
        end else if (ev_cap_push && rx_active_now) begin
            rx_push_byte_en  = 1'b1;
            rx_push_byte_val = cap_val[7:0];
        end

        // 1. Instruction decode & single-cycle actions when ir_valid && !busy_multi
        if (running && ir_valid && !busy_multi) begin
            case (d_op)
                `OP_TX, `OP_TXI: begin
                    if ((d_op == `OP_TX && !d_S) || (d_op == `OP_TXI && !d_txi_s))
                        stuff_rst = 1'b1;
                end
                `OP_RX: begin
                    if (!d_S) stuff_rst = 1'b1;
                end
                `OP_WAIT: begin
                    if ((d_wcond == 4'd4) && d_warg[0])
                        hist_clr = 1'b1;
                end
                `OP_SET: begin
                    if (d_sgrp == 2'd2 && d_smode == 2'd0) begin
                        irq_mask_out = d_smask;
                        irq_val_out  = d_sval;
                    end
                end
                `OP_JMP: begin
                    if (jmp_taken) begin
                        do_branch    = 1'b1;
                        do_branch_pc = d_jaddr;
                    end
                end
                `OP_JRX: begin
                    if ((((d_jrx_hi ? lastbyte[7:4] : lastbyte[3:0]) == d_jrx_im) ^ d_jrx_ne)) begin
                        do_branch    = 1'b1;
                        do_branch_pc = {ir_pc[7:6], d_jrx_a};
                    end
                end
                `OP_CTL: begin
                    case (d_csub)
                        `CTL_CRCA:     begin crc_init_en = 1'b1; crc_init_bank = 1'b0; end
                        `CTL_CRCB:     begin crc_init_en = 1'b1; crc_init_bank = 1'b1; end
                        `CTL_FLUSH:    rx_flush_en = 1'b1;
                        `CTL_STAT: begin
                            stat_push      = 1'b1;
                            stat_push_word = {5'd0, f_routeerr, f_edgeto, f_overrun, 1'b1,
                                              f_underrun, f_timeout, f_serr, f_biterr, f_arblost, crc_ok, f_last};
                        end
                        `CTL_PUSHX: begin
                            rx_push_byte_en  = 1'b1;
                            rx_push_byte_val = reg_x[7:0];
                        end
                        `CTL_NRST:     nrzi_rst = 1'b1;
                        `CTL_TXMARK:   begin tx_mark_pulse = 1'b1; tx_align_clr = 1'b1; end
                        `CTL_TXREWIND: begin tx_rewind_pulse = 1'b1; tx_align_clr = 1'b1; end
                        `CTL_TXCOMMIT: tx_commit_pulse = 1'b1;
                        `CTL_TXALIGN:  tx_align_clr = 1'b1;
                        `CTL_RXDROP:   rx_drop_en = 1'b1;
                        `CTL_AUTOBAUD: begin
                            if (!ab_busy) begin
                                ab_req   = 1'b1;
                                ab_ch    = d_carg[0];
                                ab_prof  = d_carg[1];
                                ab_mode  = d_carg[2];
                                ab_m_ovr = d_carg[6:3];
                            end
                        end
                        `CTL_LISTEN: begin
                            ctl_listen_en  = 1'b1;
                            ctl_listen_ch  = d_carg[0];
                            ctl_listen_run = d_carg[1];
                            ctl_listen_clr = d_carg[2];
                        end
                        default: ;
                    endcase
                end
                default: ;
            endcase
        end

        // Retry issuing AUTOBAUD if divider was busy
        if (running && ab_wait_active && !ab_wait_issued && !ab_busy) begin
            ab_req   = 1'b1;
            ab_ch    = ab_wait_ch;
            ab_prof  = ab_wait_prof;
            ab_mode  = ab_wait_mode;
            ab_m_ovr = ab_wait_m;
        end

        // LDR pulling serial bits from TX staging
        if (running && ldr_active && (tx_staged_bits != 6'd0)) begin
            tx_pop_fifo_bit = 1'b1;
        end

        // 2. Boundary events: ROUTE BND, W-timeout, TX launch
        if (running && dly_active && (ev_w) && (dly_cnt == 13'd1)) begin
            if (bnd_route_pend) begin
                route_we   = 1'b1;
                route_role = bnd_route_role;
                route_src  = bnd_route_illegal ? `LOOM_ROUTE_NONE : bnd_route_src;
            end
        end

        if (running && started_now) begin
            stuff_rst = 1'b1;
        end

        if (running && bnd_fire && (fld_state == 2'd2 || fld_state == 2'd3)) begin
            if (fld_state == 2'd2 && fld_W && wait_start_q && fld_tmo && (reg_t == 16'd0)) begin
                if (fmask[`FMASK_TIMEOUT]) begin
                    fault_hit    = 1'b1;
                    do_branch    = 1'b1;
                    do_branch_pc = fvec;
                end else begin
                    do_retire_fld = 1'b1;
                end
            end else if (!(fld_state == 2'd2 && fld_W && wait_start_q)) begin
                if (fld_has_tx) begin
                    if (cur_xen && !sym_done_q) begin
                        tx_launch_cont = 1'b1;
                    end else begin
                        tx_is_stuff = fld_S && stuff_due;
                        if (tx_is_stuff || (fld_tx_rem != 6'd0)) begin
                            tx_launch_bit = 1'b1;
                            tx_was_idle   = !slot_tx;
                            if (tx_is_stuff) begin
                                tx_bit_sel = stuff_val_out;
                                if (!fld_A) begin
                                    stuff_feed_stuffed = 1'b1;
                                    stuff_stuffed_bit  = stuff_val_out;
                                end
                            end else begin
                                case (fld_src)
                                    3'd0: begin
                                        tx_bit_sel      = fld_lost ? 1'b1 : tx_next_fifo_bit;
                                        tx_pop_fifo_bit = !fld_lost;
                                    end
                                    3'd1: begin
                                        tx_bit_sel   = fld_lost ? 1'b1 : crc_bit_out;
                                        crc_shout_en = !fld_lost;
                                    end
                                    3'd2: tx_bit_sel = fld_lost ? 1'b1 : 1'b0;
                                    3'd3: tx_bit_sel = 1'b1;
                                    default: tx_bit_sel = fld_lost ? 1'b1 : fld_imm[fld_imm_i];
                                endcase
                                if (!fld_A) begin
                                    if (fld_C && (fld_src != 3'd1)) begin
                                        crc_feed_en  = 1'b1;
                                        crc_feed_bit = tx_bit_sel;
                                    end
                                    if (fld_S) begin
                                        stuff_feed_data = 1'b1;
                                        stuff_feed_bit  = tx_bit_sel;
                                    end
                                end
                            end
                            tx_bit_in = tx_bit_sel;
                        end
                    end
                end
            end
        end

        // 3. Sample event processing (RX / echo compare / destuff / CRC / fault vector)
        if (running && samp_consume && rx_active_now) begin
            if (!(fld_rxmode == 2'd2 && pin_match)) begin
                // Check echo compare fault
                if (echo_arblost && fmask[`FMASK_ARBLOST]) begin
                    fault_hit    = 1'b1;
                    do_branch    = 1'b1;
                    do_branch_pc = fvec;
                end else if (echo_biterr && fmask[`FMASK_BITERR]) begin
                    fault_hit    = 1'b1;
                    do_branch    = 1'b1;
                    do_branch_pc = fvec;
                end else begin
                    // Stuffing check
                    if (fld_S && (smode != 2'd0)) begin
                        rx_is_stuff = (fld_has_tx && !bus_view) ? samp_slot_stuff : stuff_due;
                        if (rx_is_stuff) begin
                            if (bus_view) begin
                                rx_stuff_err = (samp_bit_d != stuff_val_out);
                                if (rx_stuff_err && fmask[`FMASK_SERR]) begin
                                    fault_hit    = 1'b1;
                                    do_branch    = 1'b1;
                                    do_branch_pc = fvec;
                                end else begin
                                    stuff_feed_stuffed = 1'b1;
                                    stuff_stuffed_bit  = samp_bit_d;
                                end
                            end
                        end else begin
                            if (bus_view) begin
                                stuff_feed_data = 1'b1;
                                stuff_feed_bit  = samp_bit_d;
                            end
                            if (fld_C && bus_view && !(fld_has_tx && fld_src == 3'd1 && !fld_lost)) begin
                                crc_feed_en  = 1'b1;
                                crc_feed_bit = samp_bit_d;
                            end
                            if (!fld_D && (!fld_is_tx || fld_R)) begin
                                rx_push_bit_en  = 1'b1;
                                rx_push_bit_val = samp_bit_d;
                            end
                        end
                    end else begin
                        if (fld_C && bus_view && !(fld_has_tx && fld_src == 3'd1 && !fld_lost)) begin
                            crc_feed_en  = 1'b1;
                            crc_feed_bit = samp_bit_d;
                        end
                        if (!fld_D && (!fld_is_tx || fld_R)) begin
                            rx_push_bit_en  = 1'b1;
                            rx_push_bit_val = samp_bit_d;
                        end
                    end
                end
            end
        end

        // EDGE timeout fault
        if (running && ev_edge_to && (fld_state != 2'd0) && fmask[`FMASK_EDGETO]) begin
            fault_hit    = 1'b1;
            do_branch    = 1'b1;
            do_branch_pc = fvec;
        end
    end

    // ---------------- Sequential state updates ----------------
    integer b;
    reg [15:0] ldr_res;
    reg        nxt_tx_done, nxt_rx_done;
    reg [5:0]  nxt_tx_rem, nxt_rx_rem;
    reg        tx_launched_now;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            running        <= 1'b0;
            ir_valid       <= 1'b0;
            ir             <= 16'd0;
            ir_pc          <= 8'd0;
            reg_x          <= 16'd0;
            reg_y          <= 16'd0;
            reg_t          <= 16'd0;
            reg_t64        <= 1'b0;
            t64_cnt        <= 6'd0;
            lastbyte       <= 8'd0;
            f_last         <= 1'b0;
            f_arblost      <= 1'b0;
            f_biterr       <= 1'b0;
            f_serr         <= 1'b0;
            f_timeout      <= 1'b0;
            f_underrun     <= 1'b0;
            f_edgeto       <= 1'b0;
            f_overrun      <= 1'b0;
            f_routeerr     <= 1'b0;
            ovr_tx_en      <= 1'b0; ovr_tx_val  <= 1'b1;
            ovr_clk_en     <= 1'b0; ovr_clk_val <= 1'b0;
            ovr_aux_en     <= 1'b0; ovr_aux_val <= 1'b1;
            side_en        <= 4'd0; side_val    <= 4'd0;
            staged_vld     <= 1'b0; staged_grp  <= 2'd0;
            staged_mask    <= 4'd0; staged_val  <= 4'd0;
            fld_state      <= 2'd0;
            fld_is_tx      <= 1'b0; fld_has_tx  <= 1'b0; fld_has_rx <= 1'b0;
            fld_n          <= 6'd1; fld_src     <= 3'd0; fld_rxmode <= 2'd0;
            fld_C          <= 1'b0; fld_S       <= 1'b0; fld_R      <= 1'b0;
            fld_A          <= 1'b0; fld_L       <= 1'b0; fld_W      <= 1'b0; fld_D <= 1'b0;
            fld_imm        <= 8'd0; fld_imm_i   <= 3'd0;
            fld_tx_rem     <= 6'd0; fld_rx_rem  <= 6'd0;
            fld_tx_done    <= 1'b1; fld_rx_done <= 1'b1;
            fld_lost       <= 1'b0; fld_first   <= 1'b0; fld_tmo    <= 1'b0;
            slot_active    <= 1'b0; slot_tx     <= 1'b0; slot_rx    <= 1'b0;
            slot_bit       <= 1'b1; slot_stuff  <= 1'b0;
            rx_bnd_seen    <= 1'b0; fault_rel_pend <= 1'b0;
            par_en         <= 1'b0; par_bits    <= 8'd0;
            dly_active     <= 1'b0; dly_cnt     <= 13'd0;
            bnd_set_pend   <= 1'b0; bnd_set_grp <= 2'd0; bnd_set_mask <= 4'd0; bnd_set_val <= 4'd0;
            bnd_route_pend <= 1'b0; bnd_route_role <= 3'd0; bnd_route_src <= `LOOM_ROUTE_NONE;
            wait_active    <= 1'b0; wait_cond   <= 4'd0; wait_arg <= 8'd0; wait_has_to <= 1'b0;
            hunting        <= 1'b0;
            ldr_active     <= 1'b0; ldr_dst     <= 2'd0; ldr_xf <= 2'd0;
            ldr_rem        <= 5'd0; ldr_idx     <= 5'd0; ldr_acc <= 16'd0;
            ab_wait_active <= 1'b0; ab_wait_issued <= 1'b0;
            ab_wait_ch     <= 1'b0; ab_wait_prof <= 1'b0; ab_wait_mode <= 1'b0; ab_wait_m <= 4'd0;
            cap_hi_pend    <= 1'b0; cap_hi_byte <= 8'd0;
            prof_sel       <= 1'b0;
            clk_free       <= 1'b0;
        end else begin
            // Sticky overrun from ring_sram or status queue
            if (rx_overrun_pulse || stat_push_ovf)
                f_overrun <= 1'b1;

            if (rx_byte_we)
                lastbyte <= rx_byte_val;

            if (cap_hi_pend)
                cap_hi_pend <= 1'b0;

            if (host_stop) begin
                running        <= 1'b0;
                ir_valid       <= 1'b0;
                fld_state      <= 2'd0;
                dly_active     <= 1'b0;
                wait_active    <= 1'b0;
                hunting        <= 1'b0;
                ldr_active     <= 1'b0;
                ab_wait_active <= 1'b0;
                slot_active    <= 1'b0;
                slot_tx        <= 1'b0;
                slot_rx        <= 1'b0;
            end else if (host_start) begin
                running        <= 1'b1;
                ir_valid       <= 1'b0;
                ir_pc          <= host_start_pc;
                fld_state      <= 2'd0;
                dly_active     <= 1'b0;
                wait_active    <= 1'b0;
                hunting        <= 1'b0;
                ldr_active     <= 1'b0;
                ab_wait_active <= 1'b0;
                slot_active    <= 1'b0;
                slot_tx        <= 1'b0;
                slot_rx        <= 1'b0;
            end else if (running) begin
                // ---- Fetch pop into IR ----
                if (pf_pop) begin
                    ir_valid <= 1'b1;
                    ir       <= pf_word;
                    ir_pc    <= pf_pc;
                end

                // ---- Fault abort takes top priority ----
                if (fault_hit) begin
                    if (echo_arblost) f_arblost <= 1'b1;
                    if (echo_biterr)  f_biterr  <= 1'b1;
                    if (rx_stuff_err) f_serr    <= 1'b1;
                    if (ev_edge_to)   f_edgeto  <= 1'b1;
                    if (fld_state == 2'd2 && fld_W && wait_start_q && fld_tmo && reg_t == 16'd0)
                        f_timeout <= 1'b1;
                    fld_state      <= 2'd0;
                    wait_active    <= 1'b0;
                    hunting        <= 1'b0;
                    dly_active     <= 1'b0;
                    ir_valid       <= 1'b0;
                    fault_rel_pend <= 1'b1;
                end else begin
                    // ---- 1. Single-cycle / instruction launch when ir_valid && !busy_multi ----
                    if (ir_valid && !busy_multi) begin
                        case (d_op)
                            `OP_TX, `OP_TXI: begin
                                fld_state   <= 2'd1; // AVAIL
                                fld_is_tx   <= 1'b1;
                                fld_has_tx  <= 1'b1;
                                fld_has_rx  <= (d_op == `OP_TX) && (d_f2 || d_f1);
                                fld_n       <= (d_op == `OP_TX) ? d_n : {2'd0, d_txi_n};
                                fld_src     <= (d_op == `OP_TX) ? {1'b0, d_sel} : 3'd4;
                                fld_rxmode  <= 2'd0;
                                fld_C       <= (d_op == `OP_TX) ? d_C : 1'b0;
                                fld_S       <= (d_op == `OP_TX) ? d_S : d_txi_s;
                                fld_R       <= (d_op == `OP_TX) ? d_f2 : 1'b0;
                                fld_A       <= (d_op == `OP_TX) ? d_f1 : 1'b0;
                                fld_L       <= (d_op == `OP_TX) ? d_L : 1'b0;
                                fld_W       <= 1'b0;
                                fld_D       <= 1'b0;
                                fld_imm     <= d_txi_i;
                                fld_imm_i   <= 3'd0;
                                fld_tx_rem  <= (d_op == `OP_TX) ? d_n : {2'd0, d_txi_n};
                                fld_rx_rem  <= ((d_op == `OP_TX) && (d_f2 || d_f1)) ? d_n : 6'd0;
                                fld_tx_done <= 1'b0;
                                fld_rx_done <= !((d_op == `OP_TX) && (d_f2 || d_f1));
                                fld_lost    <= 1'b0;
                                fld_first   <= 1'b1;
                            end
                            `OP_RX: begin
                                fld_state   <= 2'd1; // AVAIL
                                fld_is_tx   <= 1'b0;
                                fld_has_tx  <= 1'b0;
                                fld_has_rx  <= 1'b1;
                                fld_n       <= d_n;
                                fld_src     <= 3'd0;
                                fld_rxmode  <= d_sel;
                                fld_C       <= d_C;
                                fld_S       <= d_S;
                                fld_R       <= 1'b0;
                                fld_A       <= 1'b0;
                                fld_L       <= d_L;
                                fld_W       <= d_f2;
                                fld_D       <= d_f1;
                                fld_tx_rem  <= 6'd0;
                                fld_rx_rem  <= d_n;
                                fld_tx_done <= 1'b1;
                                fld_rx_done <= 1'b0;
                                fld_lost    <= 1'b0;
                                fld_first   <= 1'b1;
                            end
                            `OP_WAIT: begin
                                wait_active <= 1'b1;
                                wait_cond   <= d_wcond;
                                wait_arg    <= d_warg;
                                wait_has_to <= (reg_t != 16'd0);
                                f_timeout   <= 1'b0;
                                if (d_wcond == 4'd4) hunting <= 1'b1;
                            end
                            `OP_SET: begin
                                if (d_smode == 2'd3) begin
                                    dly_active   <= 1'b1;
                                    dly_cnt      <= 13'd1;
                                    bnd_set_pend <= 1'b1;
                                    bnd_set_grp  <= d_sgrp;
                                    bnd_set_mask <= d_smask;
                                    bnd_set_val  <= d_sval;
                                end else begin
                                    if (d_smode == 2'd2) begin
                                        staged_vld  <= 1'b1;
                                        staged_grp  <= d_sgrp;
                                        staged_mask <= d_smask;
                                        staged_val  <= d_sval;
                                    end else if (d_sgrp == 2'd0) begin
                                        for (b = 0; b < 4; b = b + 1) begin
                                            if (d_smask[b]) begin
                                                side_en[b]  <= (d_smode == 2'd0);
                                                side_val[b] <= d_sval[b];
                                            end
                                        end
                                    end else if (d_sgrp == 2'd1) begin
                                        if (d_smask[0]) begin ovr_tx_en  <= (d_smode == 2'd0); ovr_tx_val  <= d_sval[0]; end
                                        if (d_smask[1]) begin ovr_clk_en <= (d_smode == 2'd0); ovr_clk_val <= d_sval[1]; end
                                        if (d_smask[2]) begin ovr_aux_en <= (d_smode == 2'd0); ovr_aux_val <= d_sval[2]; end
                                    end
                                    ir_valid <= 1'b0;
                                end
                            end
                            `OP_JMP: begin
                                if (d_jcond == 4'd2) reg_x <= reg_x - 16'd1;
                                if (d_jcond == 4'd3) reg_y <= reg_y - 16'd1;
                                ir_valid <= 1'b0;
                            end
                            `OP_LD: begin
                                case (d_lddst)
                                    2'd0: reg_x <= {6'd0, d_ldimm};
                                    2'd1: reg_y <= {6'd0, d_ldimm};
                                    default: begin
                                        reg_t   <= {6'd0, d_ldimm};
                                        reg_t64 <= (d_lddst == 2'd3);
                                        t64_cnt <= 6'd0;
                                    end
                                endcase
                                ir_valid <= 1'b0;
                            end
                            `OP_DLY: begin
                                dly_active <= 1'b1;
                                dly_cnt    <= d_dlyn;
                            end
                            `OP_CTL: begin
                                case (d_csub)
                                    `CTL_CRCA, `CTL_CRCB: begin
                                        f_arblost <= 1'b0; f_biterr <= 1'b0; f_serr <= 1'b0;
                                        f_timeout <= 1'b0; f_underrun <= 1'b0; f_edgeto <= 1'b0;
                                        ir_valid <= 1'b0;
                                    end
                                    `CTL_PROFA:  begin prof_sel <= 1'b0; ir_valid <= 1'b0; end
                                    `CTL_PROFB:  begin prof_sel <= 1'b1; ir_valid <= 1'b0; end
                                    `CTL_CLKON:  begin clk_free <= 1'b1; ir_valid <= 1'b0; end
                                    `CTL_CLKOFF: begin clk_free <= 1'b0; ir_valid <= 1'b0; end
                                    `CTL_INCX:   begin reg_x <= reg_x + 16'd1; ir_valid <= 1'b0; end
                                    `CTL_DECX:   begin reg_x <= reg_x - 16'd1; ir_valid <= 1'b0; end
                                    `CTL_CLRF: begin
                                        f_last <= 1'b0; f_arblost <= 1'b0; f_biterr <= 1'b0;
                                        f_serr <= 1'b0; f_timeout <= 1'b0; f_underrun <= 1'b0;
                                        f_edgeto <= 1'b0; f_overrun <= 1'b0; f_routeerr <= 1'b0;
                                        ir_valid <= 1'b0;
                                    end
                                    `CTL_HALT: begin
                                        running  <= 1'b0;
                                        ir_valid <= 1'b0;
                                    end
                                    `CTL_MOVXY: begin reg_x <= reg_y; ir_valid <= 1'b0; end
                                    `CTL_AUTOBAUD: begin
                                        ab_wait_active <= 1'b1;
                                        ab_wait_issued <= !ab_busy;
                                        ab_wait_ch     <= d_carg[0];
                                        ab_wait_prof   <= d_carg[1];
                                        ab_wait_mode   <= d_carg[2];
                                        ab_wait_m      <= d_carg[6:3];
                                    end
                                    default: ir_valid <= 1'b0;
                                endcase
                            end
                            `OP_LDR: begin
                                if (d_lsrc == 2'd0) begin
                                    // From last k RX bits immediately
                                    ldr_res = ldr_xform(rx_hist_q & ((16'd1 << d_lk) - 16'd1), d_lxf);
                                    case (d_lddst)
                                        2'd0: reg_x <= ldr_res;
                                        2'd1: reg_y <= ldr_res;
                                        default: begin reg_t <= ldr_res; reg_t64 <= (d_lddst == 2'd3); t64_cnt <= 6'd0; end
                                    endcase
                                    ir_valid <= 1'b0;
                                end else begin
                                    // Pull 8 or 16 bits serially from TX staging
                                    ldr_active <= 1'b1;
                                    ldr_dst    <= d_lddst;
                                    ldr_xf     <= d_lxf;
                                    ldr_rem    <= (d_lsrc == 2'd1) ? 5'd8 : 5'd16;
                                    ldr_idx    <= 5'd0;
                                    ldr_acc    <= 16'd0;
                                end
                            end
                            `OP_JRX: begin
                                ir_valid <= 1'b0;
                            end
                            `OP_ROUTE: begin
                                dly_active     <= 1'b1;
                                dly_cnt        <= 13'd1;
                                bnd_route_pend <= 1'b1;
                                bnd_route_role <= d_rrole;
                                bnd_route_src  <= d_rsrc;
                            end
                            default: ir_valid <= 1'b0;
                        endcase
                    end

                    // ---- 2. Ongoing LDR serial pull ----
                    if (ldr_active && (tx_staged_bits != 6'd0)) begin
                        if (msb_first)
                            ldr_res = {ldr_acc[14:0], tx_next_fifo_bit};
                        else
                            ldr_res = ldr_acc | ({15'd0, tx_next_fifo_bit} << ldr_idx[3:0]);
                        ldr_acc <= ldr_res;
                        ldr_idx <= ldr_idx + 5'd1;
                        if (ldr_rem == 5'd1) begin
                            ldr_active <= 1'b0;
                            ir_valid   <= 1'b0;
                            ldr_res = ldr_xform(ldr_res, ldr_xf);
                            case (ldr_dst)
                                2'd0: reg_x <= ldr_res;
                                2'd1: reg_y <= ldr_res;
                                default: begin reg_t <= ldr_res; reg_t64 <= (ldr_dst == 2'd3); t64_cnt <= 6'd0; end
                            endcase
                        end else begin
                            ldr_rem <= ldr_rem - 5'd1;
                        end
                    end

                    // ---- 3. Ongoing AUTOBAUD ----
                    if (ab_wait_active) begin
                        if (!ab_wait_issued && !ab_busy)
                            ab_wait_issued <= 1'b1;
                        else if (ab_wait_issued && ab_done && (ab_done_lane == LANE_ID)) begin
                            ab_wait_active <= 1'b0;
                            ab_wait_issued <= 1'b0;
                            ir_valid       <= 1'b0;
                        end
                    end

                    // ---- 4. Ongoing WAIT ----
                    if (wait_active) begin
                        if (wait_ok) begin
                            wait_active <= 1'b0;
                            hunting     <= 1'b0;
                            ir_valid    <= 1'b0;
                        end else if (wait_has_to && (reg_t == 16'd0) && (wait_cond != 4'd5)) begin
                            f_timeout   <= 1'b1;
                            wait_active <= 1'b0;
                            hunting     <= 1'b0;
                            ir_valid    <= 1'b0;
                        end
                    end

                    // ---- 5. Field arming (AVAIL -> ARMED/RUN) ----
                    if (arming_now) begin
                        if (fld_W) begin
                            if (started_now) begin
                                fld_state   <= 2'd3;
                                slot_active <= 1'b1;
                                slot_tx     <= 1'b0;
                                slot_rx     <= 1'b1;
                            end else begin
                                fld_state <= 2'd2;
                                fld_tmo   <= (reg_t != 16'd0);
                            end
                        end else if (!fld_is_tx && ((run_mode == 2'd3) || clksrc_ext)) begin
                            fld_state <= 2'd3;
                        end else if (!fld_is_tx && !clkout && rx_bnd_seen && !slot_tx && (phi_q < {ps, 12'd0})) begin
                            fld_state   <= 2'd3;
                            slot_rx     <= 1'b1;
                            slot_active <= 1'b1;
                            rx_bnd_seen <= 1'b0;
                        end else begin
                            fld_state <= 2'd2;
                        end
                    end else if (started_now && (fld_state == 2'd2)) begin
                        fld_state   <= 2'd3;
                        slot_active <= 1'b1;
                        slot_tx     <= 1'b0;
                        slot_rx     <= 1'b1;
                    end

                    // ---- 6. Chip boundary & timer updates ----
                    if (ev_w) begin
                        // Decrement timer T
                        if (reg_t != 16'd0) begin
                            if (reg_t64) begin
                                if (t64_cnt == 6'd63) begin
                                    t64_cnt <= 6'd0;
                                    reg_t   <= reg_t - 16'd1;
                                end else begin
                                    t64_cnt <= t64_cnt + 6'd1;
                                end
                            end else begin
                                reg_t <= reg_t - 16'd1;
                            end
                        end

                        if (ev_edge_to) begin
                            f_edgeto <= 1'b1;
                            if (rx_active_now && (fld_rxmode == 2'd3)) begin
                                fld_state <= 2'd0;
                                ir_valid  <= 1'b0;
                            end
                        end

                        // DLY / SET BND / ROUTE BND countdown
                        if (dly_active) begin
                            if (dly_cnt <= 13'd1) begin
                                dly_active <= 1'b0;
                                ir_valid   <= 1'b0;
                                if (bnd_set_pend) begin
                                    bnd_set_pend <= 1'b0;
                                    if (bnd_set_grp == 2'd0) begin
                                        for (b = 0; b < 4; b = b + 1) begin
                                            if (bnd_set_mask[b]) begin
                                                side_en[b]  <= 1'b1;
                                                side_val[b] <= bnd_set_val[b];
                                            end
                                        end
                                    end else if (bnd_set_grp == 2'd1) begin
                                        if (bnd_set_mask[0]) begin ovr_tx_en  <= 1'b1; ovr_tx_val  <= bnd_set_val[0]; end
                                        if (bnd_set_mask[1]) begin ovr_clk_en <= 1'b1; ovr_clk_val <= bnd_set_val[1]; end
                                        if (bnd_set_mask[2]) begin ovr_aux_en <= 1'b1; ovr_aux_val <= bnd_set_val[2]; end
                                    end
                                end
                                if (bnd_route_pend) begin
                                    bnd_route_pend <= 1'b0;
                                    if (bnd_route_illegal) f_routeerr <= 1'b1;
                                end
                            end else begin
                                dly_cnt <= dly_cnt - 13'd1;
                            end
                        end
                    end

                    // Symbol-plane boundary execution
                    if (bnd_fire) begin
                        slot_active <= 1'b0;
                        slot_rx     <= 1'b0;
                        if (fault_rel_pend) begin
                            slot_tx        <= 1'b0;
                            fault_rel_pend <= 1'b0;
                        end

                        if (fld_state != 2'd2 && fld_state != 2'd3) begin
                            slot_tx     <= 1'b0;
                            rx_bnd_seen <= (!slot_tx && !clkout);
                        end else if (fld_state == 2'd2 && fld_W && wait_start_q) begin
                            if (fld_tmo && (reg_t == 16'd0)) begin
                                f_timeout <= 1'b1;
                                fld_state <= 2'd0;
                                ir_valid  <= 1'b0;
                            end
                            slot_tx <= 1'b0;
                        end else begin
                            rx_bnd_seen <= 1'b0;
                            fld_state   <= 2'd3;
                            tx_launched_now = tx_launch_bit | tx_launch_cont;
                            nxt_tx_rem  = fld_tx_rem;
                            nxt_tx_done = fld_tx_done;

                            if (fld_has_tx) begin
                                if (tx_launch_bit) begin
                                    if (fld_first && staged_vld) begin
                                        staged_vld <= 1'b0;
                                        if (staged_grp == 2'd0) begin
                                            for (b = 0; b < 4; b = b + 1) begin
                                                if (staged_mask[b]) begin
                                                    side_en[b]  <= 1'b1;
                                                    side_val[b] <= staged_val[b];
                                                end
                                            end
                                        end else if (staged_grp == 2'd1) begin
                                            if (staged_mask[0]) begin ovr_tx_en  <= 1'b1; ovr_tx_val  <= staged_val[0]; end
                                            if (staged_mask[1]) begin ovr_clk_en <= 1'b1; ovr_clk_val <= staged_val[1]; end
                                            if (staged_mask[2]) begin ovr_aux_en <= 1'b1; ovr_aux_val <= staged_val[2]; end
                                        end
                                    end
                                    fld_first  <= 1'b0;
                                    slot_bit   <= tx_bit_sel;
                                    slot_stuff <= tx_is_stuff;
                                    par_en     <= 1'b0;
                                    if (!tx_is_stuff) begin
                                        if (fld_src == 3'd0 && !fld_lost && tx_staged_bits == 6'd0)
                                            f_underrun <= 1'b1;
                                        nxt_tx_rem = fld_tx_rem - 6'd1;
                                        fld_tx_rem <= nxt_tx_rem;
                                        if (fld_src == 3'd4)
                                            fld_imm_i <= fld_imm_i + 3'd1;
                                    end
                                end
                                slot_tx     <= tx_launched_now && !fld_lost;
                                slot_active <= tx_launched_now;

                                // Check TX-only field completion
                                if (!fld_has_rx) begin
                                    if ((nxt_tx_rem == 6'd0) && (!cur_xen || sym_done_q) && !(fld_S && stuff_due))
                                        nxt_tx_done = 1'b1;
                                end else if (fld_rx_done && (nxt_tx_rem == 6'd0) && (!cur_xen || sym_done_q)) begin
                                    nxt_tx_done = 1'b1;
                                end
                                fld_tx_done <= nxt_tx_done;
                            end else begin
                                slot_tx <= 1'b0;
                            end

                            // RX slot enable
                            if (fld_has_rx && !fld_rx_done) begin
                                if (fld_has_tx) begin
                                    slot_rx     <= tx_launched_now;
                                    slot_active <= tx_launched_now;
                                end else begin
                                    slot_rx     <= (fld_rxmode != 2'd0) || (fld_rx_rem != 6'd0)
                                                 || (!samp_pend_any && fld_S && stuff_due);
                                    slot_stuff  <= 1'b0;
                                    slot_active <= (fld_rxmode != 2'd0) || (fld_rx_rem != 6'd0)
                                                 || (!samp_pend_any && fld_S && stuff_due);
                                end
                            end

                            // Retire or loop if both sides done
                            if (nxt_tx_done && fld_rx_done) begin
                                if (fld_L && (reg_x != 16'd0)) begin
                                    reg_x       <= reg_x - 16'd1;
                                    fld_tx_rem  <= fld_has_tx ? fld_n : 6'd0;
                                    fld_rx_rem  <= fld_has_rx ? fld_n : 6'd0;
                                    fld_tx_done <= !fld_has_tx;
                                    fld_rx_done <= !fld_has_rx;
                                    fld_imm_i   <= 3'd0;
                                    fld_state   <= (fld_has_tx && fld_src == 3'd0 && tx_avail_bits < {9'd0, fld_n}) ? 2'd1 : 2'd3;
                                end else begin
                                    fld_state <= 2'd0;
                                    ir_valid  <= 1'b0;
                                end
                            end
                        end
                    end

                    // ---- 7. Sample event state updates ----
                    if (ev_cap_push && rx_active_now) begin
                        cap_hi_pend <= 1'b1;
                        cap_hi_byte <= cap_val[15:8];
                        if (fld_rx_rem <= 6'd1) begin
                            fld_rx_rem  <= 6'd0;
                            fld_rx_done <= 1'b1;
                            fld_state   <= 2'd0;
                            ir_valid    <= 1'b0;
                        end else begin
                            fld_rx_rem <= fld_rx_rem - 6'd1;
                        end
                    end else if (samp_consume && rx_active_now) begin
                        rx_bnd_seen <= 1'b0;
                        if (fld_rxmode == 2'd2 && pin_match) begin
                            fld_state <= 2'd0;
                            ir_valid  <= 1'b0;
                        end else begin
                            if (echo_arblost) begin
                                fld_lost  <= 1'b1;
                                f_arblost <= 1'b1;
                                slot_tx   <= 1'b0;
                            end
                            if (echo_biterr) f_biterr <= 1'b1;
                            if (rx_stuff_err) f_serr  <= 1'b1;

                            nxt_rx_rem  = fld_rx_rem;
                            nxt_rx_done = fld_rx_done;
                            if (!rx_is_stuff) begin
                                f_last <= samp_bit_d;
                                if (fld_rxmode == 2'd0 && fld_rx_rem > 6'd0) begin
                                    nxt_rx_rem = fld_rx_rem - 6'd1;
                                    fld_rx_rem <= nxt_rx_rem;
                                end
                            end
                            if ((fld_rxmode == 2'd0) && (nxt_rx_rem == 6'd0) && !(fld_S && stuff_due)) begin
                                nxt_rx_done = 1'b1;
                                fld_rx_done <= 1'b1;
                                if (!fld_has_tx || ((fld_tx_rem == 6'd0) && (!cur_xen || sym_done_q))) begin
                                    if (fld_L && (reg_x != 16'd0)) begin
                                        reg_x       <= reg_x - 16'd1;
                                        fld_tx_rem  <= fld_has_tx ? fld_n : 6'd0;
                                        fld_rx_rem  <= fld_has_rx ? fld_n : 6'd0;
                                        fld_tx_done <= !fld_has_tx;
                                        fld_rx_done <= !fld_has_rx;
                                        fld_imm_i   <= 3'd0;
                                        fld_state   <= (fld_has_tx && fld_src == 3'd0 && tx_avail_bits < {9'd0, fld_n}) ? 2'd1 : 2'd3;
                                    end else begin
                                        fld_state <= 2'd0;
                                        ir_valid  <= 1'b0;
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end
    end
endmodule
