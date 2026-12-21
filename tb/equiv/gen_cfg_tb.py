import re
src = open('' + __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '../../') + 'src/cfg_regs.v').read()
hdr = src[src.index('module cfg_regs'):src.index(');', src.index('module cfg_regs'))]
ports = re.findall(r"(input|output)\s+(?:wire|reg)\s*(\[[^\]]+\])?\s*(\w+)", hdr)
ins  = [(w or '', n) for d,w,n in ports if d=='input' and n not in ('clk','rst_n')]
outs = [(w or '', n) for d,w,n in ports if d=='output']
L = []
L.append("""// Random differential test: src/cfg_regs.v (latch-backed config) vs tb/equiv/cfg_regs_ref.v.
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
    always #5 clk = ~clk;""")
for w,n in ins:  L.append(f"    reg  {w} {n};")
for w,n in outs: L.append(f"    wire {w} d_{n}, r_{n};")
conn = lambda p: ", ".join([".clk(clk)", ".rst_n(rst_n)"] + [f".{n}({n})" for _,n in ins] + [f".{n}({p}{n})" for _,n in outs])
L.append(f"    cfg_regs     #(.NLANES(NLANES)) dut  ({conn('d_')});")
L.append(f"    cfg_regs_ref #(.NLANES(NLANES)) ref_ ({conn('r_')});")
L.append("    wire [4095:0] d_all = {" + ", ".join(f"d_{n}" for _,n in outs) + "};")
L.append("    wire [4095:0] r_all = {" + ", ".join(f"r_{n}" for _,n in outs) + "};")
rand_ins = [n for _,n in ins if n not in ('cfg_we','cfg_lane','cfg_addr','cfg_data')]
L.append("""    integer seed, cyc, errors, since_wr, compared;
    initial begin
        seed = SEED; errors = 0; since_wr = 100; compared = 0;""")
for _,n in ins: L.append(f"        {n} = 0;")
L.append("""        repeat (3) @(posedge clk); rst_n = 1;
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
            end""")
for n in rand_ins:
    if n in ('stat_push','stat_pop','lane_route_we','ab_done','selrx_we'):
        L.append(f"            {n} = $random(seed) & $random(seed) & $random(seed);")
    else:
        L.append(f"            {n} = {{$random(seed), $random(seed), $random(seed), $random(seed)}};")
L.append("""        end
        $display("cfg_regs equivalence NLANES=%0d seed=%0d cycles=%0d compared=%0d mismatches=%0d %s",
                 NLANES, SEED, CYCLES, compared, errors, errors == 0 ? "PASS" : "FAIL");
        $finish;
    end
endmodule""")
open('' + __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '../../') + 'tb/equiv/tb_cfg_equiv.v','w').write("\n".join(L)+"\n")
print(len(ins), len(outs), rand_ins)
