// Random differential test: src/ring_sram.v (area-reduced) vs tb/equiv/ring_sram_ref.v (original).
// Drives identical random stimulus into both and compares every output on every cycle.
// Constraint: no two lanes consume the same TX ring, and chaining changes only together with a
// ring pointer reset (the reworked module keeps consumer state per lane; see its header).
// Run: tb/equiv/run.sh  (iverilog)
`timescale 1ns/1ps
`default_nettype none
module tb_ring_equiv;
    parameter NLANES = 4;
    parameter CYCLES = 200000;
    parameter SEED   = 1;

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg                 ring_cfg_we;
    reg  [3:0]          ring_cfg_idx;
    reg  [10:0]         ring_cfg_base, ring_cfg_size;
    reg                 ring_reset_ptrs;
    reg  [NLANES-1:0]   lane_chain_en;
    reg  [NLANES*4-1:0] lane_tx_ring_src;
    reg  [NLANES-1:0]   lane_tx_pop, lane_tx_mark, lane_tx_rewind, lane_tx_commit;
    reg  [NLANES-1:0]   lane_rx_push;
    reg  [NLANES*8-1:0] lane_rx_data;
    reg                 cap_push_req;
    reg  [7:0]          cap_push_data;
    reg                 host_tx_req, host_rx_req, host_peek_req;
    reg  [3:0]          host_tx_ring, host_rx_ring;
    reg  [7:0]          host_tx_data;
    reg  [9:0]          host_peek_addr;

    `define OUTS(p) \
    wire [NLANES-1:0]    p``tx_vld; wire [NLANES*2-1:0] p``tx_cnt; wire [NLANES*8-1:0] p``tx_data; \
    wire [NLANES*11-1:0] p``tx_avail; wire [NLANES-1:0] p``rx_ovr; wire [NLANES*10-1:0] p``rx_pos; \
    wire p``cap_grant, p``cap_ovr, p``htx_ack, p``hrx_vld, p``hpk_vld; wire [7:0] p``hrx_data, p``hpk_data; \
    wire [10:0] p``cap_lvl; wire [NLANES*11-1:0] p``rx_lvl, p``tx_lvl;
    `OUTS(d_)
    `OUTS(r_)

    `define CONN(p) \
        .clk(clk), .rst_n(rst_n), .ring_cfg_we(ring_cfg_we), .ring_cfg_idx(ring_cfg_idx), \
        .ring_cfg_base(ring_cfg_base), .ring_cfg_size(ring_cfg_size), .ring_reset_ptrs(ring_reset_ptrs), \
        .lane_chain_en(lane_chain_en), .lane_tx_ring_src(lane_tx_ring_src), \
        .lane_tx_pop(lane_tx_pop), .lane_tx_mark(lane_tx_mark), .lane_tx_rewind(lane_tx_rewind), \
        .lane_tx_commit(lane_tx_commit), .lane_tx_stage_vld(p``tx_vld), .lane_tx_stage_cnt(p``tx_cnt), \
        .lane_tx_stage_data(p``tx_data), .lane_tx_avail_bytes(p``tx_avail), \
        .lane_rx_push(lane_rx_push), .lane_rx_data(lane_rx_data), .lane_rx_overrun(p``rx_ovr), \
        .lane_rx_pos(p``rx_pos), .cap_push_req(cap_push_req), .cap_push_data(cap_push_data), \
        .cap_push_grant(p``cap_grant), .cap_overrun(p``cap_ovr), \
        .host_tx_req(host_tx_req), .host_tx_ring(host_tx_ring), .host_tx_data(host_tx_data), .host_tx_ack(p``htx_ack), \
        .host_rx_req(host_rx_req), .host_rx_ring(host_rx_ring), .host_rx_valid(p``hrx_vld), .host_rx_data(p``hrx_data), \
        .host_peek_req(host_peek_req), .host_peek_addr(host_peek_addr), .host_peek_valid(p``hpk_vld), \
        .host_peek_data(p``hpk_data), .cap_ring_level(p``cap_lvl), .rx_ring_level(p``rx_lvl), .tx_ring_level(p``tx_lvl)

    ring_sram     #(.NLANES(NLANES), .ENABLE_RING_CHAIN(1)) dut (`CONN(d_));
    ring_sram_ref #(.NLANES(NLANES), .ENABLE_RING_CHAIN(1)) ref_ (`CONN(r_));

    wire [511:0] d_all = {d_tx_vld, d_tx_cnt, d_tx_data, d_tx_avail, d_rx_ovr, d_rx_pos, d_cap_grant, d_cap_ovr,
                          d_htx_ack, d_hrx_vld, d_hpk_vld, d_hrx_data, d_hpk_data, d_cap_lvl, d_rx_lvl, d_tx_lvl};
    wire [511:0] r_all = {r_tx_vld, r_tx_cnt, r_tx_data, r_tx_avail, r_rx_ovr, r_rx_pos, r_cap_grant, r_cap_ovr,
                          r_htx_ack, r_hrx_vld, r_hpk_vld, r_hrx_data, r_hpk_data, r_cap_lvl, r_rx_lvl, r_tx_lvl};

    integer seed, cyc, errors, j;
    reg [3:0] pick;
    reg [9:0] taken;

    // Random distinct consumer ring per lane, sometimes chained
    task new_chain;
        begin
            taken = 10'd0;
            for (j = 0; j < NLANES; j = j + 1) begin
                lane_chain_en[j] = ($random(seed) & 3) == 0;
                if (!lane_chain_en[j]) taken[j] = 1'b1;
            end
            for (j = 0; j < NLANES; j = j + 1) begin
                if (lane_chain_en[j]) begin
                    pick = $unsigned($random(seed)) % 10;
                    while (taken[pick]) pick = (pick == 9) ? 0 : pick + 1;
                    taken[pick] = 1'b1;
                    lane_tx_ring_src[j*4 +: 4] = pick;
                end else begin
                    lane_tx_ring_src[j*4 +: 4] = $random(seed);
                end
            end
        end
    endtask

    initial begin
        seed = SEED; errors = 0;
        for (j = 0; j < 1024; j = j + 1) begin
            dut.u_ring_sram.mem[j]  = j[7:0] ^ 8'h5A;
            ref_.u_ring_sram.mem[j] = j[7:0] ^ 8'h5A;
        end
        {ring_cfg_we, ring_cfg_idx, ring_cfg_base, ring_cfg_size, ring_reset_ptrs} = 0;
        lane_chain_en = 0; lane_tx_ring_src = 0;
        {lane_tx_pop, lane_tx_mark, lane_tx_rewind, lane_tx_commit, lane_rx_push} = 0;
        lane_rx_data = 0; cap_push_req = 0; cap_push_data = 0;
        {host_tx_req, host_rx_req, host_peek_req} = 0;
        host_tx_ring = 0; host_rx_ring = 0; host_tx_data = 0; host_peek_addr = 0;
        repeat (3) @(posedge clk);
        rst_n = 1;
        for (cyc = 0; cyc < CYCLES; cyc = cyc + 1) begin
            @(negedge clk);
            if (d_all !== r_all) begin
                errors = errors + 1;
                if (errors <= 10) $display("MISMATCH cyc=%0d\n  dut=%h\n  ref=%h", cyc, d_all, r_all);
            end
            // ---- next stimulus ----
            ring_cfg_we = 0; ring_reset_ptrs = 0;
            if (($unsigned($random(seed)) % 3000) == 0) begin
                // Pointer reset with a new (distinct-consumer) chaining map
                ring_reset_ptrs = 1;
                new_chain;
            end
            if (($unsigned($random(seed)) % 500) == 0 && !ring_reset_ptrs) begin
                ring_cfg_we   = 1;
                ring_cfg_idx  = $unsigned($random(seed)) % 11;   // includes invalid index 10
                ring_cfg_size = $unsigned($random(seed)) % 101;
                ring_cfg_base = ring_cfg_idx * 100;
            end
            for (j = 0; j < NLANES; j = j + 1) begin
                lane_tx_pop[j]    = ($random(seed) & 3) == 0;
                lane_rx_push[j]   = ($random(seed) & 7) == 0;
                lane_tx_mark[j]   = ($unsigned($random(seed)) % 97) == 0;
                lane_tx_commit[j] = ($unsigned($random(seed)) % 89) == 0;
                lane_tx_rewind[j] = ($unsigned($random(seed)) % 83) == 0;
            end
            lane_rx_data  = {$random(seed), $random(seed)};
            cap_push_req  = ($random(seed) & 7) == 0;
            cap_push_data = $random(seed);
            if (($random(seed) & 1) == 0) begin
                host_tx_req   = ($random(seed) & 3) == 0;
                host_rx_req   = ($random(seed) & 3) == 0;
                host_peek_req = ($random(seed) & 15) == 0;
                host_tx_ring  = $unsigned($random(seed)) % 10;
                host_rx_ring  = $unsigned($random(seed)) % 10;
                host_tx_data  = $random(seed);
                host_peek_addr = $random(seed);
            end
        end
        $display("ring_sram equivalence NLANES=%0d seed=%0d cycles=%0d mismatches=%0d %s",
                 NLANES, SEED, CYCLES, errors, errors == 0 ? "PASS" : "FAIL");
        $finish;
    end
endmodule
