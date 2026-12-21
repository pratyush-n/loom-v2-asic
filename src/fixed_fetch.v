// Block 5: LOOM v2 Fixed-Slot Instruction Fetch and Per-Lane 2-Entry Prefetch Buffer.
// Hard determinism rule: lane i owns IMEM read cycle (cycle_cnt[1:0] == i).
// An idle lane's slot is wasted, never lent out.
// Registered 1-cycle SRAM read lands on cycle (i + 1) mod 4 into lane i's 2-entry prefetch queue.
// Host owns IMEM writes/peeks only while every lane is halted.
`timescale 1ns/1ps

module fixed_fetch #(
    parameter NLANES = 4
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Host IMEM access (active when all lanes halted)
    input  wire                    host_imem_we,
    input  wire                    host_imem_re,
    input  wire [7:0]              host_imem_addr,
    input  wire [15:0]             host_imem_wdata,
    output reg  [15:0]             host_imem_rdata,
    output reg                     host_imem_rvalid,

    // Per-lane control (flattened vectors for Verilog-2001 compatibility)
    input  wire [NLANES-1:0]       lane_running,
    input  wire [NLANES-1:0]       lane_start,        // 1-cycle pulse from RUN
    input  wire [NLANES*8-1:0]     lane_start_pc,
    input  wire [NLANES-1:0]       lane_branch,       // 1-cycle pulse on taken JMP/JRX/fault
    input  wire [NLANES*8-1:0]     lane_branch_pc,
    input  wire [NLANES-1:0]       lane_pop,          // lane pops head of prefetch buffer

    // Per-lane prefetch head output
    output wire [NLANES-1:0]       pf_valid,
    output wire [NLANES*16-1:0]    pf_word,
    output wire [NLANES*8-1:0]     pf_pc,
    output wire [NLANES*8-1:0]     dbg_fetch_pc
);
    wire any_running = |lane_running;

    // Free-running 2-bit slot counter (strictly cycle mod 4)
    reg [1:0] slot;

    // Per-lane fetch PC and 2-entry prefetch FIFO
    reg [7:0]  fetch_pc [0:NLANES-1];
    reg [15:0] pf_w0    [0:NLANES-1];
    reg [7:0]  pf_p0    [0:NLANES-1];
    reg [15:0] pf_w1    [0:NLANES-1];
    reg [7:0]  pf_p1    [0:NLANES-1];
    reg [1:0]  pf_cnt   [0:NLANES-1]; // 0, 1, or 2

    // Pending 1-cycle SRAM read tracking
    reg        pend_valid;
    reg        pend_host;
    reg [1:0]  pend_lane;
    reg [7:0]  pend_pc;

    // Determine if current slot lane wants to read SRAM
    reg        lane_rd_en;
    reg [7:0]  lane_rd_addr;
    always @* begin
        lane_rd_en   = 1'b0;
        lane_rd_addr = 8'd0;
        if (slot < NLANES) begin
            if (lane_running[slot] && !lane_branch[slot] && !lane_start[slot] && (pf_cnt[slot] < 2'd2)) begin
                lane_rd_en   = 1'b1;
                lane_rd_addr = fetch_pc[slot];
            end
        end
    end

    // SRAM port mux: host only when all lanes are halted
    wire        sram_we   = (!any_running) & host_imem_we;
    wire        sram_hre  = (!any_running) & (~host_imem_we) & host_imem_re;
    wire        sram_ce   = any_running ? lane_rd_en : (sram_we | sram_hre);
    wire [7:0]  sram_addr = any_running ? lane_rd_addr : host_imem_addr;
    wire [15:0] sram_rdata;

    imem_sram u_imem (
        .clk   (clk),
        .ce    (sram_ce),
        .we    (sram_we),
        .addr  (sram_addr),
        .wdata (host_imem_wdata),
        .rdata (sram_rdata)
    );

    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            slot             <= 2'd0;
            pend_valid       <= 1'b0;
            pend_host        <= 1'b0;
            pend_lane        <= 2'd0;
            pend_pc          <= 8'd0;
            host_imem_rdata  <= 16'd0;
            host_imem_rvalid <= 1'b0;
            for (i = 0; i < NLANES; i = i + 1) begin
                fetch_pc[i] <= 8'd0;
                pf_w0[i]    <= 16'd0;
                pf_p0[i]    <= 8'd0;
                pf_w1[i]    <= 16'd0;
                pf_p1[i]    <= 8'd0;
                pf_cnt[i]   <= 2'd0;
            end
        end else begin
            slot             <= slot + 2'd1;
            host_imem_rvalid <= 1'b0;

            // Track next cycle's SRAM read delivery
            pend_valid <= any_running ? lane_rd_en : sram_hre;
            pend_host  <= (~any_running) & sram_hre;
            pend_lane  <= slot;
            pend_pc    <= lane_rd_addr;

            // Host PEEK delivery
            if (pend_valid && pend_host) begin
                host_imem_rdata  <= sram_rdata;
                host_imem_rvalid <= 1'b1;
            end

            // Per-lane prefetch queue and fetch_pc update
            for (i = 0; i < NLANES; i = i + 1) begin
                if (lane_start[i]) begin
                    fetch_pc[i] <= lane_start_pc[i*8 +: 8];
                    pf_cnt[i]   <= 2'd0;
                end else if (!lane_running[i]) begin
                    pf_cnt[i]   <= 2'd0;
                end else if (lane_branch[i]) begin
                    fetch_pc[i] <= lane_branch_pc[i*8 +: 8];
                    pf_cnt[i]   <= 2'd0;
                end else begin
                    // Advance fetch_pc if this lane issued a read this cycle
                    if (any_running && lane_rd_en && (slot == i[1:0])) begin
                        fetch_pc[i] <= fetch_pc[i] + 8'd1;
                    end

                    // Simultaneous push (from registered SRAM) and pop (by sequencer)
                    if (pend_valid && !pend_host && (pend_lane == i[1:0]) && lane_pop[i]) begin
                        // Pop head AND push new word
                        if (pf_cnt[i] == 2'd1) begin
                            pf_w0[i]  <= sram_rdata;
                            pf_p0[i]  <= pend_pc;
                            pf_cnt[i] <= 2'd1;
                        end else if (pf_cnt[i] == 2'd2) begin
                            pf_w0[i]  <= pf_w1[i];
                            pf_p0[i]  <= pf_p1[i];
                            pf_w1[i]  <= sram_rdata;
                            pf_p1[i]  <= pend_pc;
                            pf_cnt[i] <= 2'd2;
                        end else begin
                            // pf_cnt == 0 (bypass not popped in same cycle normally)
                            pf_w0[i]  <= sram_rdata;
                            pf_p0[i]  <= pend_pc;
                            pf_cnt[i] <= 2'd1;
                        end
                    end else if (pend_valid && !pend_host && (pend_lane == i[1:0])) begin
                        // Push only
                        if (pf_cnt[i] == 2'd0) begin
                            pf_w0[i]  <= sram_rdata;
                            pf_p0[i]  <= pend_pc;
                            pf_cnt[i] <= 2'd1;
                        end else if (pf_cnt[i] == 2'd1) begin
                            pf_w1[i]  <= sram_rdata;
                            pf_p1[i]  <= pend_pc;
                            pf_cnt[i] <= 2'd2;
                        end
                    end else if (lane_pop[i]) begin
                        // Pop only
                        if (pf_cnt[i] == 2'd2) begin
                            pf_w0[i]  <= pf_w1[i];
                            pf_p0[i]  <= pf_p1[i];
                            pf_cnt[i] <= 2'd1;
                        end else if (pf_cnt[i] == 2'd1) begin
                            pf_cnt[i] <= 2'd0;
                        end
                    end
                end
            end
        end
    end

    genvar g;
    generate
        for (g = 0; g < NLANES; g = g + 1) begin : gen_pf_out
            assign pf_valid[g]              = (pf_cnt[g] != 2'd0);
            assign pf_word[g*16 +: 16]      = pf_w0[g];
            assign pf_pc[g*8 +: 8]          = pf_p0[g];
            assign dbg_fetch_pc[g*8 +: 8]   = fetch_pc[g];
        end
    endgenerate
endmodule
