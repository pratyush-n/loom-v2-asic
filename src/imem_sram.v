// Block 4: LOOM v2 Instruction SRAM Wrapper (256 x 16, single port, registered 1-cycle read).
// SRAM contents are intentionally NOT reset (lanes are halted after reset until host issues RUN).
// The IHP macro is instantiated by default (synthesis/GDS and cocotb with the IHP model).
// Define LOOM_BEHAV_SRAM to use a plain flop-array model instead (CXXRTL bench only).
`timescale 1ns/1ps

module imem_sram (
    input  wire        clk,
    input  wire        ce,
    input  wire        we,
    input  wire [7:0]  addr,
    input  wire [15:0] wdata,
    output reg  [15:0] rdata
);
`ifdef LOOM_BEHAV_SRAM
    reg [15:0] mem [0:255];

    always @(posedge clk) begin
        if (ce) begin
            if (we) begin
                mem[addr] <= wdata;
            end else begin
                rdata <= mem[addr];
            end
        end
    end
`else
    wire [15:0] macro_dout;
    RM_IHPSG13_1P_256x16_c2_bm_bist u_sram_256x16 (
        .A_CLK      (clk),
        .A_MEN      (ce),
        .A_WEN      (we),
        .A_REN      (ce & ~we),
        .A_ADDR     (addr),
        .A_DIN      (wdata),
        .A_DLY      (1'b1),
        .A_DOUT     (macro_dout),
        .A_BM       (16'hFFFF),
        .A_BIST_CLK (1'b0),
        .A_BIST_EN  (1'b0),
        .A_BIST_MEN (1'b0),
        .A_BIST_WEN (1'b0),
        .A_BIST_REN (1'b0),
        .A_BIST_ADDR(8'd0),
        .A_BIST_DIN (16'd0),
        .A_BIST_BM  (16'd0)
    );
    always @* rdata = macro_dout;
`endif
endmodule
