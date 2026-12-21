// LOOM v2 configuration latch byte (area). W reset latches, gated by a glitch-free one-cycle
// gate from cfg_regs. IHP cells only provide reset-to-0 latches, so bits whose reset value is 1
// are stored inverted. Bits not in USED are constants (their reset value) and cost nothing.
// Synthesis/GDS: sg13cmos5l_dlhrq_1 instances. Simulation (SIM, or LOOM_BEHAV_SRAM for the
// CXXRTL bench): behavioural latch with the same function (Q follows D while GATE, clear on !RESET_B).
`timescale 1ns/1ps
`default_nettype none
module loom_cfg_latch #(
    parameter W = 8,
    parameter [W-1:0] RST  = {W{1'b0}},
    parameter [W-1:0] USED = {W{1'b1}}
) (
    input  wire         rst_n,
    input  wire         gate,
    input  wire [W-1:0] d,
    output wire [W-1:0] q
);
    genvar b;
    generate
        for (b = 0; b < W; b = b + 1) begin : gen_bit
            if (USED[b]) begin : used
                wire din = RST[b] ? ~d[b] : d[b];
                wire qi;
`ifdef SIM
  `define LOOM_BEHAV_LATCH
`endif
`ifdef LOOM_BEHAV_SRAM
  `define LOOM_BEHAV_LATCH
`endif
`ifdef LOOM_BEHAV_LATCH
                reg ql;
                /* verilator lint_off LATCH */
                always @* begin
                    if (!rst_n)
                        ql = 1'b0;
                    else if (gate)
                        ql = din;
                end
                /* verilator lint_on LATCH */
                assign qi = ql;
`else
                sg13cmos5l_dlhrq_1 u_lat (.D(din), .GATE(gate), .RESET_B(rst_n), .Q(qi));
`endif
                assign q[b] = RST[b] ? ~qi : qi;
            end else begin : unused
                assign q[b] = RST[b];
                wire _unused_d = d[b];
            end
        end
    endgenerate
endmodule
