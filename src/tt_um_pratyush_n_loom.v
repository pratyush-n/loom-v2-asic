// Block 1: LOOM v2 Top-Level Module (`tt_um_loom`), Async-Assert/Sync-Release Reset Synchroniser,
// and Full Integration of all 13 RTL Blocks.
// Tiny Tapeout 8x4 tiles, 60 MHz single clock domain, zero CDC, zero latches, every flop reset.
`timescale 1ns/1ps
`include "loom_defs.vh"

module tt_um_pratyush_n_loom #(
    parameter NLANES            = 3,
    parameter ENABLE_LISTENER   = 1,
    parameter ENABLE_RING_CHAIN = 1
) (
    input  wire [7:0] ui_in,    // [0]=HSCK, [1]=HCS_n, [2]=HMOSI, [7:3]=P15..P19
    output wire [7:0] uo_out,   // [0]=HMISO, [7:1]=P8..P14 (P8 optional HIRQ)
    input  wire [7:0] uio_in,   // P0..P7 input
    output wire [7:0] uio_out,  // P0..P7 output
    output wire [7:0] uio_oe,   // P0..P7 output enable (0 within 3 cycles of reset)
    input  wire       ena,      // ignored per Tiny Tapeout specification
    input  wire       clk,      // 60 MHz single clock domain
    input  wire       rst_n     // active-low reset (async assert, 2-FF sync release)
);
    wire _unused_ena = ena;

    // ---- 2-FF Reset Synchroniser (async assert, sync release) ----
    reg [1:0] rst_sync;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rst_sync <= 2'b00;
        else
            rst_sync <= {rst_sync[0], 1'b1};
    end
    wire rst_sync_n = rst_sync[1];

    // ---- Inter-block wires ----
    wire                    hmiso;
    wire [6:0]              uo_proto_out;
    assign uo_out = {uo_proto_out, hmiso};

    // Host SPI <-> cfg_regs / fixed_fetch / ring_sram / route_table / listener / lanes
    wire                    cfg_we;
    wire [3:0]              cfg_lane;
    wire [5:0]              cfg_addr;
    wire [7:0]              cfg_data;

    wire                    imem_we, imem_re, imem_rvalid;
    wire [7:0]              imem_addr;
    wire [15:0]             imem_wdata, imem_rdata;

    wire                    ring_cfg_we, ring_reset_ptrs;
    wire [3:0]              ring_cfg_idx;
    wire [10:0]             ring_cfg_base, ring_cfg_size;

    wire [NLANES-1:0]       lane_start;
    wire [NLANES*8-1:0]     lane_start_pc;
    wire                    lane_stop_all;

    wire                    host_tx_req, host_tx_ack;
    wire [3:0]              host_tx_ring;
    wire [7:0]              host_tx_data;
    wire                    host_rx_req, host_rx_valid;
    wire [3:0]              host_rx_ring;
    wire [7:0]              host_rx_data;
    wire                    host_peek_req, host_peek_valid;
    wire [9:0]              host_peek_addr;
    wire [7:0]              host_peek_data;

    wire                    selrx_we;
    wire [3:0]              selrx_val, selrx_q;
    wire                    hirq_en;

    wire [NLANES-1:0]       stat_pop;
    wire [NLANES-1:0]       stat_push, stat_push_ovf;
    wire [NLANES*16-1:0]    stat_push_word, stat_head_word;
    wire [NLANES*10-1:0]    stat_push_pos, stat_head_pos;
    wire [NLANES*2-1:0]     stat_count;
    wire                    any_stat_nonempty;

    wire                    owner_we;
    wire [4:0]              owner_pin;
    wire [2:0]              owner_val;
    wire [59:0]             pin_owners_flat;

    wire                    listen_cfg_we, listen_cfg_ch, listen_ovf;
    wire [2:0]              listen_cfg_addr;
    wire [7:0]              listen_cfg_data;
    wire [15:0]             ch0_edge_cnt, ch0_min_high, ch0_min_low, ch0_max_ivl;
    wire [15:0]             ch1_edge_cnt, ch1_min_high, ch1_min_low, ch1_max_ivl;

    // Lane <-> Fetch
    wire [NLANES-1:0]       lane_running;
    wire                    any_running = |lane_running;
    wire [NLANES-1:0]       lane_branch, lane_pop, pf_valid;
    wire [NLANES*8-1:0]     lane_branch_pc, pf_pc, dbg_fetch_pc, lane_pcs;
    wire [NLANES*16-1:0]    pf_word;
    wire [NLANES*11-1:0]    lane_flags;

    // Lane <-> Config
    wire [NLANES*4-1:0]     lane_irq_mask, lane_irq_val;
    wire [3:0]              irq_q;
    wire [NLANES-1:0]       lane_route_we;
    wire [NLANES*3-1:0]     lane_route_role;
    wire [NLANES*5-1:0]     lane_route_src;

    wire [NLANES*5-1:0]     tx_pin, aux_pin, clk_pin, rx_pin, side_base;
    wire [NLANES*2-1:0]     tx_mode, clk_mode, side_mode;
    wire [NLANES-1:0]       idle_lvl, diff_en, tx_inv, rx_inv, cpol, clkout;
    wire [NLANES-1:0]       nrzi_en, nrzi_toggle, xorlev, msb_first;
    wire [NLANES-1:0]       stretch_en, clksrc_ext, ext_launch_rise, ext_sample_rise, ext_pre;
    wire [NLANES-1:0]       chain_en;
    wire [NLANES*4-1:0]     tx_ring_src;
    wire [NLANES*8-1:0]     div_a, div_b;
    wire [NLANES*16-1:0]    inc_a, inc_b;
    wire [NLANES-1:0]       xen_a, xen_b;
    wire [NLANES*2-1:0]     width_a, width_b;
    wire [NLANES*4-1:0]     ps, pr, pf, sph, hold, sjw, thr, edge_latch;
    wire [NLANES-1:0]       pr_en, pf_en;
    wire [NLANES*2-1:0]     run_mode, emode, sedge;
    wire [NLANES*3-1:0]     sync_src, sdelay;
    wire [NLANES*2-1:0]     smode;
    wire [NLANES*4-1:0]     slen, xlen0, xlen1, xsamp;
    wire [NLANES*16-1:0]    xpat0, xpat1, mpat, mmask;
    wire [NLANES*4-1:0]     pm_mask, pm_val;
    wire [NLANES*8-1:0]     fvec;
    wire [NLANES*6-1:0]     fmask;
    wire [NLANES*4-1:0]     crc_wa, crc_wb;
    wire [NLANES*16-1:0]    crc_pa, crc_ia, crc_ra, crc_pb, crc_ib, crc_rb;
    wire [NLANES-1:0]       crc_xa, crc_xb;

    // Lane <-> Route Table
    wire [23:0]             src_now, src_prev;
    wire [NLANES-1:0]       drv_tx_en, drv_tx_lvl, drv_par_en;
    wire [NLANES*8-1:0]     drv_par_bits;
    wire [NLANES-1:0]       drv_aux_ovr, drv_aux_val, drv_clk_ovr, drv_clk_ovr_val, lane_clk_level;
    wire [NLANES*4-1:0]     drv_side_en, drv_side_val;
    wire [NLANES*2-1:0]     active_width_sel;

    // Lane <-> Ring SRAM
    wire [NLANES-1:0]       lane_tx_pop, lane_tx_mark, lane_tx_rewind, lane_tx_commit;
    wire [NLANES-1:0]       lane_tx_stage_vld;
    wire [NLANES*2-1:0]     lane_tx_stage_cnt;
    wire [NLANES*8-1:0]     lane_tx_stage_data;
    wire [NLANES*11-1:0]    lane_tx_avail_bytes;
    wire [NLANES-1:0]       lane_rx_push, lane_rx_overrun;
    wire [NLANES*8-1:0]     lane_rx_data;
    wire [NLANES*10-1:0]    lane_rx_pos;
    wire [10:0]             cap_ring_level;
    wire [NLANES*11-1:0]    rx_ring_level, tx_ring_level;

    // Listener <-> Ring SRAM & Lanes
    wire                    cap_push_req, cap_push_grant, cap_overrun;
    wire [7:0]              cap_push_data;
    wire [NLANES-1:0]       lane_ctl_listen_en, lane_ctl_listen_ch, lane_ctl_listen_run, lane_ctl_listen_clr;
    wire [NLANES-1:0]       lane_ab_req, lane_ab_ch, lane_ab_prof, lane_ab_mode;
    wire [NLANES*4-1:0]     lane_ab_m_ovr;
    wire                    ab_busy, ab_done, ab_done_prof;
    wire [1:0]              ab_done_lane;
    wire [7:0]              ab_res_div;
    wire [15:0]             ab_res_inc;

    // Arbitrate lane CTL LISTEN & CTL AUTOBAUD requests (simple priority among lanes)
    reg       ctl_listen_en_m, ctl_listen_ch_m, ctl_listen_run_m, ctl_listen_clr_m;
    reg       ab_req_m, ab_ch_m, ab_prof_m, ab_mode_m;
    reg [1:0] ab_lane_m;
    reg [3:0] ab_m_ovr_m;
    integer li;
    always @* begin
        ctl_listen_en_m = 1'b0; ctl_listen_ch_m = 1'b0; ctl_listen_run_m = 1'b0; ctl_listen_clr_m = 1'b0;
        ab_req_m = 1'b0; ab_lane_m = 2'd0; ab_ch_m = 1'b0; ab_prof_m = 1'b0; ab_mode_m = 1'b0; ab_m_ovr_m = 4'd0;
        for (li = NLANES - 1; li >= 0; li = li - 1) begin
            if (lane_ctl_listen_en[li]) begin
                ctl_listen_en_m  = 1'b1;
                ctl_listen_ch_m  = lane_ctl_listen_ch[li];
                ctl_listen_run_m = lane_ctl_listen_run[li];
                ctl_listen_clr_m = lane_ctl_listen_clr[li];
            end
            if (lane_ab_req[li]) begin
                ab_req_m   = 1'b1;
                ab_lane_m  = li[1:0];
                ab_ch_m    = lane_ab_ch[li];
                ab_prof_m  = lane_ab_prof[li];
                ab_mode_m  = lane_ab_mode[li];
                ab_m_ovr_m = lane_ab_m_ovr[li*4 +: 4];
            end
        end
    end

    wire hirq_val = any_stat_nonempty | (cap_ring_level != 11'd0) | irq_q[0];

    // ---- Block 2: Host SPI Port ----
    host_spi #(.NLANES(NLANES)) u_host_spi (
        .clk             (clk),
        .rst_n           (rst_sync_n),
        .hsck_in         (ui_in[0]),
        .hcs_n_in        (ui_in[1]),
        .hmosi_in        (ui_in[2]),
        .hmiso_out       (hmiso),
        .cfg_we          (cfg_we),
        .cfg_lane        (cfg_lane),
        .cfg_addr        (cfg_addr),
        .cfg_data        (cfg_data),
        .imem_we         (imem_we),
        .imem_re         (imem_re),
        .imem_addr       (imem_addr),
        .imem_wdata      (imem_wdata),
        .imem_rdata      (imem_rdata),
        .imem_rvalid     (imem_rvalid),
        .ring_cfg_we     (ring_cfg_we),
        .ring_cfg_idx    (ring_cfg_idx),
        .ring_cfg_base   (ring_cfg_base),
        .ring_cfg_size   (ring_cfg_size),
        .ring_reset_ptrs (ring_reset_ptrs),
        .lane_start      (lane_start),
        .lane_start_pc   (lane_start_pc),
        .lane_stop_all   (lane_stop_all),
        .host_tx_req     (host_tx_req),
        .host_tx_ring    (host_tx_ring),
        .host_tx_data    (host_tx_data),
        .host_tx_ack     (host_tx_ack),
        .host_rx_req     (host_rx_req),
        .host_rx_ring    (host_rx_ring),
        .host_rx_valid   (host_rx_valid),
        .host_rx_data    (host_rx_data),
        .host_peek_req   (host_peek_req),
        .host_peek_addr  (host_peek_addr),
        .host_peek_valid (host_peek_valid),
        .host_peek_data  (host_peek_data),
        .selrx_we        (selrx_we),
        .selrx_val       (selrx_val),
        .selrx_q         (selrx_q),
        .stat_pop        (stat_pop),
        .lane_pcs        (lane_pcs),
        .lane_flags      (lane_flags),
        .stat_count      (stat_count),
        .stat_head_word  (stat_head_word),
        .stat_head_pos   (stat_head_pos),
        .rx_ring_level   (rx_ring_level),
        .tx_ring_level   (tx_ring_level),
        .cap_ring_level  (cap_ring_level),
        .owner_we        (owner_we),
        .owner_pin       (owner_pin),
        .owner_val       (owner_val),
        .listen_cfg_we   (listen_cfg_we),
        .listen_cfg_ch   (listen_cfg_ch),
        .listen_cfg_addr (listen_cfg_addr),
        .listen_cfg_data (listen_cfg_data),
        .ch0_edge_cnt    (ch0_edge_cnt),
        .ch0_min_high    (ch0_min_high),
        .ch0_min_low     (ch0_min_low),
        .ch0_max_ivl     (ch0_max_ivl),
        .ch1_edge_cnt    (ch1_edge_cnt),
        .ch1_min_high    (ch1_min_high),
        .ch1_min_low     (ch1_min_low),
        .ch1_max_ivl     (ch1_max_ivl),
        .listen_ovf      (listen_ovf)
    );

    // ---- Block 3: Config & Status Registers ----
    cfg_regs #(.NLANES(NLANES)) u_cfg_regs (
        .clk               (clk),
        .rst_n             (rst_sync_n),
        .cfg_we            (cfg_we),
        .cfg_lane          (cfg_lane),
        .cfg_addr          (cfg_addr),
        .cfg_data          (cfg_data),
        .selrx_we          (selrx_we),
        .selrx_val         (selrx_val),
        .selrx_q           (selrx_q),
        .hirq_en_q         (hirq_en),
        .lane_irq_mask     (lane_irq_mask),
        .lane_irq_val      (lane_irq_val),
        .irq_q             (irq_q),
        .lane_route_we     (lane_route_we),
        .lane_route_role   (lane_route_role),
        .lane_route_src    (lane_route_src),
        .ab_done           (ab_done),
        .ab_done_lane      (ab_done_lane),
        .ab_done_prof      (ab_done_prof),
        .ab_res_div        (ab_res_div),
        .ab_res_inc        (ab_res_inc),
        .stat_push         (stat_push),
        .stat_push_word    (stat_push_word),
        .stat_push_pos     (stat_push_pos),
        .stat_push_ovf     (stat_push_ovf),
        .stat_pop          (stat_pop),
        .stat_count        (stat_count),
        .stat_head_word    (stat_head_word),
        .stat_head_pos     (stat_head_pos),
        .any_stat_nonempty (any_stat_nonempty),
        .tx_pin            (tx_pin),
        .aux_pin           (aux_pin),
        .clk_pin           (clk_pin),
        .rx_pin            (rx_pin),
        .side_base         (side_base),
        .tx_mode           (tx_mode),
        .clk_mode          (clk_mode),
        .side_mode         (side_mode),
        .idle_lvl          (idle_lvl),
        .diff_en           (diff_en),
        .tx_inv            (tx_inv),
        .rx_inv            (rx_inv),
        .cpol              (cpol),
        .clkout            (clkout),
        .nrzi_en           (nrzi_en),
        .nrzi_toggle       (nrzi_toggle),
        .xorlev            (xorlev),
        .msb_first         (msb_first),
        .stretch_en        (stretch_en),
        .clksrc_ext        (clksrc_ext),
        .ext_launch_rise   (ext_launch_rise),
        .ext_sample_rise   (ext_sample_rise),
        .ext_pre           (ext_pre),
        .chain_en          (chain_en),
        .tx_ring_src       (tx_ring_src),
        .div_a             (div_a),
        .inc_a             (inc_a),
        .div_b             (div_b),
        .inc_b             (inc_b),
        .xen_a             (xen_a),
        .xen_b             (xen_b),
        .width_a           (width_a),
        .width_b           (width_b),
        .ps                (ps),
        .pr                (pr),
        .pf                (pf),
        .pr_en             (pr_en),
        .pf_en             (pf_en),
        .sph               (sph),
        .hold              (hold),
        .sjw               (sjw),
        .thr               (thr),
        .edge_latch        (edge_latch),
        .run_mode          (run_mode),
        .emode             (emode),
        .sedge             (sedge),
        .sync_src          (sync_src),
        .sdelay            (sdelay),
        .smode             (smode),
        .slen              (slen),
        .xlen0             (xlen0),
        .xlen1             (xlen1),
        .xpat0             (xpat0),
        .xpat1             (xpat1),
        .xsamp             (xsamp),
        .mpat              (mpat),
        .mmask             (mmask),
        .pm_mask           (pm_mask),
        .pm_val            (pm_val),
        .fvec              (fvec),
        .fmask             (fmask),
        .crc_wa            (crc_wa),
        .crc_pa            (crc_pa),
        .crc_ia            (crc_ia),
        .crc_ra            (crc_ra),
        .crc_xa            (crc_xa),
        .crc_wb            (crc_wb),
        .crc_pb            (crc_pb),
        .crc_ib            (crc_ib),
        .crc_rb            (crc_rb),
        .crc_xb            (crc_xb)
    );

    // ---- Blocks 4 & 5: Instruction SRAM (256x16) & Fixed-Slot Fetch ----
    fixed_fetch #(.NLANES(NLANES)) u_fetch (
        .clk              (clk),
        .rst_n            (rst_sync_n),
        .host_imem_we     (imem_we),
        .host_imem_re     (imem_re),
        .host_imem_addr   (imem_addr),
        .host_imem_wdata  (imem_wdata),
        .host_imem_rdata  (imem_rdata),
        .host_imem_rvalid (imem_rvalid),
        .lane_running     (lane_running),
        .lane_start       (lane_start),
        .lane_start_pc    (lane_start_pc),
        .lane_branch      (lane_branch),
        .lane_branch_pc   (lane_branch_pc),
        .lane_pop         (lane_pop),
        .pf_valid         (pf_valid),
        .pf_word          (pf_word),
        .pf_pc            (pf_pc),
        .dbg_fetch_pc     (dbg_fetch_pc)
    );

    // ---- Block 11: Ring memory (128x8 flops), Arbiter & Staging Buffers ----
    ring_sram #(
        .NLANES            (NLANES),
        .ENABLE_RING_CHAIN (ENABLE_RING_CHAIN)
    ) u_ring_sram (
        .clk                 (clk),
        .rst_n               (rst_sync_n),
        .ring_cfg_we         (ring_cfg_we),
        .ring_cfg_idx        (ring_cfg_idx),
        .ring_cfg_base       (ring_cfg_base),
        .ring_cfg_size       (ring_cfg_size),
        .ring_reset_ptrs     (ring_reset_ptrs),
        .lane_chain_en       (chain_en),
        .lane_tx_ring_src    (tx_ring_src),
        .lane_tx_pop         (lane_tx_pop),
        .lane_tx_mark        (lane_tx_mark),
        .lane_tx_rewind      (lane_tx_rewind),
        .lane_tx_commit      (lane_tx_commit),
        .lane_tx_stage_vld   (lane_tx_stage_vld),
        .lane_tx_stage_cnt   (lane_tx_stage_cnt),
        .lane_tx_stage_data  (lane_tx_stage_data),
        .lane_tx_avail_bytes (lane_tx_avail_bytes),
        .lane_rx_push        (lane_rx_push),
        .lane_rx_data        (lane_rx_data),
        .lane_rx_overrun     (lane_rx_overrun),
        .lane_rx_pos         (lane_rx_pos),
        .cap_push_req        (cap_push_req),
        .cap_push_data       (cap_push_data),
        .cap_push_grant      (cap_push_grant),
        .cap_overrun         (cap_overrun),
        .host_tx_req         (host_tx_req),
        .host_tx_ring        (host_tx_ring),
        .host_tx_data        (host_tx_data),
        .host_tx_ack         (host_tx_ack),
        .host_rx_req         (host_rx_req),
        .host_rx_ring        (host_rx_ring),
        .host_rx_valid       (host_rx_valid),
        .host_rx_data        (host_rx_data),
        .host_peek_req       (host_peek_req),
        .host_peek_addr      (host_peek_addr),
        .host_peek_valid     (host_peek_valid),
        .host_peek_data      (host_peek_data),
        .cap_ring_level      (cap_ring_level),
        .rx_ring_level       (rx_ring_level),
        .tx_ring_level       (tx_ring_level)
    );

    // ---- Block 12: Route Table ("synapses") and Pin Fabric ----
    route_table #(.NLANES(NLANES)) u_route_table (
        .clk              (clk),
        .rst_n            (rst_sync_n),
        .uio_in           (uio_in),
        .ui_proto_in      (ui_in[7:3]),
        .any_running      (any_running),
        .owner_we         (owner_we),
        .owner_pin        (owner_pin),
        .owner_val        (owner_val),
        .hirq_en          (hirq_en),
        .hirq_val         (hirq_val),
        .lane_tx_pin      (tx_pin),
        .lane_aux_pin     (aux_pin),
        .lane_clk_pin     (clk_pin),
        .lane_rx_pin      (rx_pin),
        .lane_side_base   (side_base),
        .lane_tx_mode     (tx_mode),
        .lane_clk_mode    (clk_mode),
        .lane_side_mode   (side_mode),
        .lane_idle        (idle_lvl),
        .lane_diff        (diff_en),
        .lane_clkout      (clkout),
        .lane_cpol        (cpol),
        .lane_width_sel   (active_width_sel),
        .lane_tx_drv      (drv_tx_en),
        .lane_tx_lvl      (drv_tx_lvl),
        .lane_par_en      (drv_par_en),
        .lane_par_bits    (drv_par_bits),
        .lane_aux_ovr     (drv_aux_ovr),
        .lane_aux_val     (drv_aux_val),
        .lane_clk_ovr     (drv_clk_ovr),
        .lane_clk_ovr_val (drv_clk_ovr_val),
        .lane_clk_level   (lane_clk_level),
        .lane_side_en     (drv_side_en),
        .lane_side_val    (drv_side_val),
        .pin_owners_flat  (pin_owners_flat),
        .src_now          (src_now),
        .src_prev         (src_prev),
        .uio_out          (uio_out),
        .uio_oe           (uio_oe),
        .uo_proto_out     (uo_proto_out)
    );

    // ---- Block 13: Listener ("ear") ----
    generate
        if (ENABLE_LISTENER) begin : gen_listener
            listener u_listener (
                .clk            (clk),
                .rst_n          (rst_sync_n),
                .src_now        (src_now),
                .cfg_we         (listen_cfg_we),
                .cfg_ch         (listen_cfg_ch),
                .cfg_addr       (listen_cfg_addr),
                .cfg_data       (listen_cfg_data),
                .ctl_listen_en  (ctl_listen_en_m),
                .ctl_listen_ch  (ctl_listen_ch_m),
                .ctl_listen_run (ctl_listen_run_m),
                .ctl_listen_clr (ctl_listen_clr_m),
                .ab_req         (ab_req_m),
                .ab_lane        (ab_lane_m),
                .ab_ch          (ab_ch_m),
                .ab_prof        (ab_prof_m),
                .ab_mode        (ab_mode_m),
                .ab_m_ovr       (ab_m_ovr_m),
                .ab_busy        (ab_busy),
                .ab_done        (ab_done),
                .ab_done_lane   (ab_done_lane),
                .ab_done_prof   (ab_done_prof),
                .ab_res_div     (ab_res_div),
                .ab_res_inc     (ab_res_inc),
                .cap_push_req   (cap_push_req),
                .cap_push_data  (cap_push_data),
                .cap_push_grant (cap_push_grant),
                .ch0_edge_cnt   (ch0_edge_cnt),
                .ch0_min_high   (ch0_min_high),
                .ch0_min_low    (ch0_min_low),
                .ch0_max_ivl    (ch0_max_ivl),
                .ch1_edge_cnt   (ch1_edge_cnt),
                .ch1_min_high   (ch1_min_high),
                .ch1_min_low    (ch1_min_low),
                .ch1_max_ivl    (ch1_max_ivl),
                .queue_ovf      (listen_ovf)
            );
        end else begin : gen_no_listener
            assign ab_busy       = 1'b0;
            assign ab_done       = 1'b0;
            assign ab_done_lane  = 2'd0;
            assign ab_done_prof  = 1'b0;
            assign ab_res_div    = 8'd0;
            assign ab_res_inc    = 16'd4096;
            assign cap_push_req  = 1'b0;
            assign cap_push_data = 8'd0;
            assign ch0_edge_cnt  = 16'd0;
            assign ch0_min_high  = 16'hFFFF;
            assign ch0_min_low   = 16'hFFFF;
            assign ch0_max_ivl   = 16'd0;
            assign ch1_edge_cnt  = 16'd0;
            assign ch1_min_high  = 16'hFFFF;
            assign ch1_min_low   = 16'hFFFF;
            assign ch1_max_ivl   = 16'd0;
            assign listen_ovf    = 1'b0;
        end
    endgenerate

    // ---- Blocks 6, 7, 8, 9, 10: Per-Lane Sequencer, Timing, Coding, Match & Paired CRC ----
    wire [NLANES-1:0]    crc_init_en, crc_init_bank, crc_feed_en, crc_feed_bit, crc_shout_en;
    wire [NLANES-1:0]    crc_bit_out, crc_ok;
    wire [NLANES*16-1:0] crc_reg_q;

    genvar gp;
    generate
        for (gp = 0; gp < NLANES; gp = gp + 2) begin : gen_crc_pairs
            if (gp + 1 < NLANES) begin : gen_pair
                crc_pair u_crc_pair (
                    .clk   (clk),
                    .rst_n (rst_sync_n),
                    .wa0   (crc_wa[gp*4 +: 4]),         .wb0  (crc_wb[gp*4 +: 4]),
                    .pa0   (crc_pa[gp*16 +: 16]),       .ia0  (crc_ia[gp*16 +: 16]), .ra0 (crc_ra[gp*16 +: 16]),
                    .pb0   (crc_pb[gp*16 +: 16]),       .ib0  (crc_ib[gp*16 +: 16]), .rb0 (crc_rb[gp*16 +: 16]),
                    .xa0   (crc_xa[gp]),                .xb0  (crc_xb[gp]),
                    .wa1   (crc_wa[(gp+1)*4 +: 4]),     .wb1  (crc_wb[(gp+1)*4 +: 4]),
                    .pa1   (crc_pa[(gp+1)*16 +: 16]),   .ia1  (crc_ia[(gp+1)*16 +: 16]), .ra1 (crc_ra[(gp+1)*16 +: 16]),
                    .pb1   (crc_pb[(gp+1)*16 +: 16]),   .ib1  (crc_ib[(gp+1)*16 +: 16]), .rb1 (crc_rb[(gp+1)*16 +: 16]),
                    .xa1   (crc_xa[gp+1]),              .xb1  (crc_xb[gp+1]),
                    .init0 (crc_init_en[gp]),           .bank0(crc_init_bank[gp]),
                    .feed0 (crc_feed_en[gp]),           .bit0 (crc_feed_bit[gp]),
                    .shout0(crc_shout_en[gp]),          .out0 (crc_bit_out[gp]),
                    .ok0   (crc_ok[gp]),                .reg0 (crc_reg_q[gp*16 +: 16]),
                    .init1 (crc_init_en[gp+1]),         .bank1(crc_init_bank[gp+1]),
                    .feed1 (crc_feed_en[gp+1]),         .bit1 (crc_feed_bit[gp+1]),
                    .shout1(crc_shout_en[gp+1]),        .out1 (crc_bit_out[gp+1]),
                    .ok1   (crc_ok[gp+1]),              .reg1 (crc_reg_q[(gp+1)*16 +: 16])
                );
            end else begin : gen_odd_single
                crc_unit u_crc_odd (
                    .clk      (clk),
                    .rst_n    (rst_sync_n),
                    .wa       (crc_wa[gp*4 +: 4]),      .pa(crc_pa[gp*16 +: 16]),
                    .ia       (crc_ia[gp*16 +: 16]),    .ra(crc_ra[gp*16 +: 16]), .xa(crc_xa[gp]),
                    .wb       (crc_wb[gp*4 +: 4]),      .pb(crc_pb[gp*16 +: 16]),
                    .ib       (crc_ib[gp*16 +: 16]),    .rb(crc_rb[gp*16 +: 16]), .xb(crc_xb[gp]),
                    .init_en  (crc_init_en[gp]),        .init_bank(crc_init_bank[gp]),
                    .feed_en  (crc_feed_en[gp]),        .feed_bit(crc_feed_bit[gp]),
                    .shout_en (crc_shout_en[gp]),       .bit_out(crc_bit_out[gp]),
                    .crc_ok   (crc_ok[gp]),             .crc_reg_q(crc_reg_q[gp*16 +: 16])
                );
            end
        end
    endgenerate

    genvar g;
    generate
        for (g = 0; g < NLANES; g = g + 1) begin : gen_lanes
            // 24-to-1 input source selectors (sit AFTER 2-FF synchronizers -> 0 added latency)
            wire [4:0] l_rxp   = rx_pin[g*5 +: 5];
            wire [4:0] l_clkp  = clk_pin[g*5 +: 5];
            wire [4:0] l_auxp  = aux_pin[g*5 +: 5];
            wire [4:0] l_sidep = side_base[g*5 +: 5];

            wire rx_in_now    = (l_rxp   < 5'd24) ? src_now[l_rxp]   : 1'b1;
            wire rx_in_prev   = (l_rxp   < 5'd24) ? src_prev[l_rxp]  : 1'b1;
            wire clk_in_now   = (l_clkp  < 5'd24) ? src_now[l_clkp]  : 1'b1;
            wire clk_in_prev  = (l_clkp  < 5'd24) ? src_prev[l_clkp] : 1'b1;
            wire aux_in_now   = (l_auxp  < 5'd24) ? src_now[l_auxp]  : 1'b1;
            wire aux_in_prev  = (l_auxp  < 5'd24) ? src_prev[l_auxp] : 1'b1;
            wire side0_in_now = (l_sidep < 5'd24) ? src_now[l_sidep] : 1'b1;

            wire [2:0] l_ssrc = sync_src[g*3 +: 3];
            wire sync_now  = (l_ssrc == 3'd0) ? (rx_in_now ^ rx_inv[g]) :
                             (l_ssrc == 3'd1) ? clk_in_now :
                             (l_ssrc == 3'd2) ? aux_in_now :
                             (l_ssrc == 3'd3) ? (rx_in_now & aux_in_now) : (rx_in_now | aux_in_now);
            wire sync_prev = (l_ssrc == 3'd0) ? (rx_in_prev ^ rx_inv[g]) :
                             (l_ssrc == 3'd1) ? clk_in_prev :
                             (l_ssrc == 3'd2) ? aux_in_prev :
                             (l_ssrc == 3'd3) ? (rx_in_prev & aux_in_prev) : (rx_in_prev | aux_in_prev);

            // Internal lane wires
            wire        l_prof_sel, l_arm_ws, l_cancel_ws, l_fld_ret, l_sup_sync, l_slot_act, l_clk_free;
            wire        l_ev_w, l_ev_sp, l_ev_spo, l_ev_eto, l_ev_cap, l_ev_ivl, l_ev_ibit, l_ev_esamp;
            wire        l_ev_exl, l_ev_exs, l_started, l_ws_q;
            wire [15:0] l_cap_val, l_phi_q;

            wire [3:0]  l_tx_subcnt;
            wire        l_tx_nbit, l_tx_popbit, l_tx_aclr, l_nrzi_rst;
            wire        l_st_rst, l_st_fd, l_st_fb, l_st_fs, l_st_fsb, l_st_due, l_st_val;
            wire        l_tx_lb, l_tx_lc, l_tx_bin, l_tx_widle, l_sym_done, l_tx_lvlq, l_tx_cout;
            wire [3:0]  l_cidx;
            wire        l_samp_ev, l_csbit, l_csstuff, l_sfire, l_ssbit, l_ssstuff, l_spend;
            wire [3:0]  l_scidx;
            wire        l_rnstep, l_rdec, l_rpb_en, l_rpb_val, l_rflush, l_rdrop, l_rbyte_we;
            wire [7:0]  l_rbyte_val;
            wire [15:0] l_rhist;

            wire        l_hclr, l_mbv, l_mbi, l_mhtx, l_marb, l_mlost, l_msbit;
            wire        l_pmatch, l_pinm, l_earb, l_eberr;
            wire [15:0] l_histq;

            // Block 7: Lane Timing
            lane_timing u_timing (
                .clk            (clk),
                .rst_n          (rst_sync_n),
                .div_a          (div_a[g*8 +: 8]),
                .inc_a          (inc_a[g*16 +: 16]),
                .div_b          (div_b[g*8 +: 8]),
                .inc_b          (inc_b[g*16 +: 16]),
                .ps             (ps[g*4 +: 4]),
                .pr             (pr[g*4 +: 4]),
                .pf             (pf[g*4 +: 4]),
                .pr_en          (pr_en[g]),
                .pf_en          (pf_en[g]),
                .sph            (sph[g*4 +: 4]),
                .hold           (hold[g*4 +: 4]),
                .sjw            (sjw[g*4 +: 4]),
                .thr            (thr[g*4 +: 4]),
                .edge_latch     (edge_latch[g*4 +: 4]),
                .run_mode       (run_mode[g*2 +: 2]),
                .emode          (emode[g*2 +: 2]),
                .sedge          (sedge[g*2 +: 2]),
                .xorlev         (xorlev[g]),
                .stretch_en     (stretch_en[g]),
                .clksrc_ext     (clksrc_ext[g]),
                .ext_launch_rise(ext_launch_rise[g]),
                .ext_sample_rise(ext_sample_rise[g]),
                .prof_sel       (l_prof_sel),
                .arm_wait_start (l_arm_ws),
                .cancel_wait    (l_cancel_ws),
                .field_retired  (l_fld_ret),
                .suppress_sync  (l_sup_sync),
                .sync_now       (sync_now),
                .sync_prev      (sync_prev),
                .clk_in_now     (clk_in_now),
                .clk_in_prev    (clk_in_prev),
                .slot_active    (l_slot_act),
                .clk_free       (l_clk_free),
                .ev_w           (l_ev_w),
                .ev_s_pre       (l_ev_sp),
                .ev_s_post      (l_ev_spo),
                .ev_edge_to     (l_ev_eto),
                .ev_cap_push    (l_ev_cap),
                .cap_val        (l_cap_val),
                .ev_ivl_valid   (l_ev_ivl),
                .ev_ivl_bit     (l_ev_ibit),
                .ev_edge_sample (l_ev_esamp),
                .ev_ext_launch  (l_ev_exl),
                .ev_ext_sample  (l_ev_exs),
                .started_now    (l_started),
                .wait_start_q   (l_ws_q),
                .clk_level      (lane_clk_level[g]),
                .phi_q          (l_phi_q)
            );

            // Block 8: Lane Coding Chain
            lane_coding u_coding (
                .clk               (clk),
                .rst_n             (rst_sync_n),
                .msb_first         (msb_first[g]),
                .nrzi_en           (nrzi_en[g]),
                .nrzi_toggle       (nrzi_toggle[g]),
                .tx_inv            (tx_inv[g]),
                .rx_inv            (rx_inv[g]),
                .idle_lvl          (idle_lvl[g]),
                .smode             (smode[g*2 +: 2]),
                .slen              (slen[g*4 +: 4]),
                .xen               (l_prof_sel ? xen_b[g] : xen_a[g]),
                .xorlev            (xorlev[g]),
                .xlen0             (xlen0[g*4 +: 4]),
                .xlen1             (xlen1[g*4 +: 4]),
                .xpat0             (xpat0[g*16 +: 16]),
                .xpat1             (xpat1[g*16 +: 16]),
                .xsamp             (xsamp[g*4 +: 4]),
                .sdelay            (sdelay[g*3 +: 3]),
                .tx_stage_vld      (lane_tx_stage_vld[g]),
                .tx_stage_data     (lane_tx_stage_data[g*8 +: 8]),
                .tx_stage_pop      (lane_tx_pop[g]),
                .tx_align_clr      (l_tx_aclr),
                .tx_subbits_cnt    (l_tx_subcnt),
                .tx_next_fifo_bit  (l_tx_nbit),
                .tx_pop_fifo_bit   (l_tx_popbit),
                .nrzi_rst          (l_nrzi_rst),
                .stuff_rst         (l_st_rst),
                .stuff_feed_data   (l_st_fd),
                .stuff_feed_bit    (l_st_fb),
                .stuff_feed_stuffed(l_st_fs),
                .stuff_stuffed_bit (l_st_fsb),
                .stuff_due         (l_st_due),
                .stuff_val_out     (l_st_val),
                .tx_launch_bit     (l_tx_lb),
                .tx_launch_cont    (l_tx_lc),
                .tx_bit_in         (l_tx_bin),
                .tx_was_idle       (l_tx_widle),
                .sym_done_q        (l_sym_done),
                .chip_idx_q        (l_cidx),
                .tx_level_q        (l_tx_lvlq),
                .tx_coded_out      (l_tx_cout),
                .samp_ev           (l_samp_ev),
                .cur_slot_bit      (l_csbit),
                .cur_slot_stuff    (l_csstuff),
                .samp_fire         (l_sfire),
                .samp_slot_bit     (l_ssbit),
                .samp_slot_stuff   (l_ssstuff),
                .samp_chip_idx     (l_scidx),
                .samp_pend_any     (l_spend),
                .rx_raw_in         (rx_in_now),
                .rx_nrzi_step      (l_rnstep),
                .rx_decoded_bit    (l_rdec),
                .rx_push_bit_en    (l_rpb_en),
                .rx_push_bit_val   (l_rpb_val),
                .rx_flush_en       (l_rflush),
                .rx_drop_en        (l_rdrop),
                .rx_byte_we        (l_rbyte_we),
                .rx_byte_val       (l_rbyte_val),
                .rx_hist_q         (l_rhist)
            );

            // Block 10: Lane Match & Echo Compare
            lane_match u_match (
                .clk          (clk),
                .rst_n        (rst_sync_n),
                .mpat         (mpat[g*16 +: 16]),
                .mmask        (mmask[g*16 +: 16]),
                .pm_mask      (pm_mask[g*4 +: 4]),
                .pm_val       (pm_val[g*4 +: 4]),
                .pin_vec      ({side0_in_now, clk_in_now, aux_in_now, rx_in_now}),
                .hist_clr     (l_hclr),
                .bit_valid    (l_mbv),
                .bit_in       (l_mbi),
                .field_has_tx (l_mhtx),
                .field_arb    (l_marb),
                .field_lost   (l_mlost),
                .slot_bit     (l_msbit),
                .pat_match    (l_pmatch),
                .pin_match    (l_pinm),
                .echo_arblost (l_earb),
                .echo_biterr  (l_eberr),
                .hist_q       (l_histq)
            );

            // Block 6: Frame-Plane Sequencer
            lane_seq #(.LANE_ID(g[1:0])) u_seq (
                .clk              (clk),
                .rst_n            (rst_sync_n),
                .host_start       (lane_start[g]),
                .host_start_pc    (lane_start_pc[g*8 +: 8]),
                .host_stop        (lane_stop_all),
                .running          (lane_running[g]),
                .pc_q             (lane_pcs[g*8 +: 8]),
                .flags_q          (lane_flags[g*11 +: 11]),
                .pf_valid         (pf_valid[g]),
                .pf_word          (pf_word[g*16 +: 16]),
                .pf_pc            (pf_pc[g*8 +: 8]),
                .pf_pop           (lane_pop[g]),
                .branch_pulse     (lane_branch[g]),
                .branch_pc        (lane_branch_pc[g*8 +: 8]),
                .src_now          (src_now),
                .src_prev         (src_prev),
                .pin_owners_flat  (pin_owners_flat),
                .irq_in           (irq_q),
                .irq_mask_out     (lane_irq_mask[g*4 +: 4]),
                .irq_val_out      (lane_irq_val[g*4 +: 4]),
                .tx_pin           (tx_pin[g*5 +: 5]),
                .aux_pin          (l_auxp),
                .clk_pin          (l_clkp),
                .rx_pin           (l_rxp),
                .side_base        (l_sidep),
                .idle_lvl         (idle_lvl[g]),
                .clkout           (clkout[g]),
                .msb_first        (msb_first[g]),
                .nrzi_en          (nrzi_en[g]),
                .clksrc_ext       (clksrc_ext[g]),
                .ext_pre          (ext_pre[g]),
                .run_mode         (run_mode[g*2 +: 2]),
                .emode            (emode[g*2 +: 2]),
                .ps               (ps[g*4 +: 4]),
                .xen_a            (xen_a[g]),
                .xen_b            (xen_b[g]),
                .width_a          (width_a[g*2 +: 2]),
                .width_b          (width_b[g*2 +: 2]),
                .smode            (smode[g*2 +: 2]),
                .xsamp            (xsamp[g*4 +: 4]),
                .fvec             (fvec[g*8 +: 8]),
                .fmask            (fmask[g*6 +: 6]),
                .route_we         (lane_route_we[g]),
                .route_role       (lane_route_role[g*3 +: 3]),
                .route_src        (lane_route_src[g*5 +: 5]),
                .stat_push        (stat_push[g]),
                .stat_push_word   (stat_push_word[g*16 +: 16]),
                .stat_push_pos    (stat_push_pos[g*10 +: 10]),
                .stat_push_ovf    (stat_push_ovf[g]),
                .prof_sel         (l_prof_sel),
                .arm_wait_start   (l_arm_ws),
                .cancel_wait      (l_cancel_ws),
                .field_retired    (l_fld_ret),
                .suppress_sync    (l_sup_sync),
                .slot_active_out  (l_slot_act),
                .clk_free         (l_clk_free),
                .ev_w             (l_ev_w),
                .ev_s_pre         (l_ev_sp),
                .ev_s_post        (l_ev_spo),
                .ev_edge_to       (l_ev_eto),
                .ev_cap_push      (l_ev_cap),
                .cap_val          (l_cap_val),
                .ev_ivl_valid     (l_ev_ivl),
                .ev_ivl_bit       (l_ev_ibit),
                .ev_edge_sample   (l_ev_esamp),
                .ev_ext_launch    (l_ev_exl),
                .ev_ext_sample    (l_ev_exs),
                .started_now      (l_started),
                .wait_start_q     (l_ws_q),
                .phi_q            (l_phi_q),
                .tx_subbits_cnt   (l_tx_subcnt),
                .tx_next_fifo_bit (l_tx_nbit),
                .tx_pop_fifo_bit  (l_tx_popbit),
                .tx_align_clr     (l_tx_aclr),
                .nrzi_rst         (l_nrzi_rst),
                .stuff_rst        (l_st_rst),
                .stuff_feed_data  (l_st_fd),
                .stuff_feed_bit   (l_st_fb),
                .stuff_feed_stuffed(l_st_fs),
                .stuff_stuffed_bit(l_st_fsb),
                .stuff_due        (l_st_due),
                .stuff_val_out    (l_st_val),
                .tx_launch_bit    (l_tx_lb),
                .tx_launch_cont   (l_tx_lc),
                .tx_bit_in        (l_tx_bin),
                .tx_was_idle      (l_tx_widle),
                .sym_done_q       (l_sym_done),
                .chip_idx_q       (l_cidx),
                .tx_level_q       (l_tx_lvlq),
                .tx_coded_out     (l_tx_cout),
                .samp_ev          (l_samp_ev),
                .cur_slot_bit     (l_csbit),
                .cur_slot_stuff   (l_csstuff),
                .samp_fire        (l_sfire),
                .samp_slot_bit    (l_ssbit),
                .samp_slot_stuff  (l_ssstuff),
                .samp_chip_idx    (l_scidx),
                .samp_pend_any    (l_spend),
                .rx_nrzi_step     (l_rnstep),
                .rx_decoded_bit   (l_rdec),
                .rx_push_bit_en   (l_rpb_en),
                .rx_push_bit_val  (l_rpb_val),
                .rx_flush_en      (l_rflush),
                .rx_drop_en       (l_rdrop),
                .rx_byte_we       (l_rbyte_we),
                .rx_byte_val      (l_rbyte_val),
                .rx_hist_q        (l_rhist),
                .hist_clr         (l_hclr),
                .match_bit_valid  (l_mbv),
                .match_bit_in     (l_mbi),
                .match_has_tx     (l_mhtx),
                .match_arb        (l_marb),
                .match_lost       (l_mlost),
                .match_slot_bit   (l_msbit),
                .pat_match        (l_pmatch),
                .pin_match        (l_pinm),
                .echo_arblost     (l_earb),
                .echo_biterr      (l_eberr),
                .crc_init_en      (crc_init_en[g]),
                .crc_init_bank    (crc_init_bank[g]),
                .crc_feed_en      (crc_feed_en[g]),
                .crc_feed_bit     (crc_feed_bit[g]),
                .crc_shout_en     (crc_shout_en[g]),
                .crc_bit_out      (crc_bit_out[g]),
                .crc_ok           (crc_ok[g]),
                .tx_stage_vld     (lane_tx_stage_vld[g]),
                .tx_stage_cnt     (lane_tx_stage_cnt[g*2 +: 2]),
                .tx_stage_data    (lane_tx_stage_data[g*8 +: 8]),
                .tx_avail_bytes   (lane_tx_avail_bytes[g*11 +: 11]),
                .tx_mark_pulse    (lane_tx_mark[g]),
                .tx_rewind_pulse  (lane_tx_rewind[g]),
                .tx_commit_pulse  (lane_tx_commit[g]),
                .rx_push_byte_en  (lane_rx_push[g]),
                .rx_push_byte_val (lane_rx_data[g*8 +: 8]),
                .rx_overrun_pulse (lane_rx_overrun[g]),
                .rx_pos_in        (lane_rx_pos[g*10 +: 10]),
                .ctl_listen_en    (lane_ctl_listen_en[g]),
                .ctl_listen_ch    (lane_ctl_listen_ch[g]),
                .ctl_listen_run   (lane_ctl_listen_run[g]),
                .ctl_listen_clr   (lane_ctl_listen_clr[g]),
                .ab_req           (lane_ab_req[g]),
                .ab_ch            (lane_ab_ch[g]),
                .ab_prof          (lane_ab_prof[g]),
                .ab_mode          (lane_ab_mode[g]),
                .ab_m_ovr         (lane_ab_m_ovr[g*4 +: 4]),
                .ab_busy          (ab_busy),
                .ab_done          (ab_done),
                .ab_done_lane     (ab_done_lane),
                .drv_tx_en        (drv_tx_en[g]),
                .drv_tx_lvl       (drv_tx_lvl[g]),
                .drv_par_en       (drv_par_en[g]),
                .drv_par_bits     (drv_par_bits[g*8 +: 8]),
                .drv_aux_ovr      (drv_aux_ovr[g]),
                .drv_aux_val      (drv_aux_val[g]),
                .drv_clk_ovr      (drv_clk_ovr[g]),
                .drv_clk_ovr_val  (drv_clk_ovr_val[g]),
                .drv_side_en      (drv_side_en[g*4 +: 4]),
                .drv_side_val     (drv_side_val[g*4 +: 4]),
                .active_width_sel (active_width_sel[g*2 +: 2])
            );
        end
    endgenerate
endmodule
