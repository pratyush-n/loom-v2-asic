#!/usr/bin/env bash
# Differential check of the area-reduced ring_sram against the original (tb/equiv/ring_sram_ref.v).
set -euo pipefail
cd "$(dirname "$0")"
SRC=../../src
mkdir -p build
for nl in 4 3 2; do
  for seed in 1 2 3; do
    iverilog -g2012 -DLOOM_BEHAV_SRAM -I$SRC -P tb_ring_equiv.NLANES=$nl -P tb_ring_equiv.SEED=$seed \
      -o build/ring_equiv.vvp tb_ring_equiv.v ring_sram_ref.v $SRC/ring_sram.v
    vvp -n build/ring_equiv.vvp | grep -E "MISMATCH|equivalence" | tail -3
  done
done
for nl in 4 3 2; do
  iverilog -g2012 -I$SRC -P tb_route_equiv.NLANES=$nl -P tb_route_equiv.SEED=$nl \
    -o build/route_equiv.vvp tb_route_equiv.v route_table_ref.v $SRC/route_table.v
  vvp -n build/route_equiv.vvp | grep -E "MISMATCH|equivalence" | tail -3
done
for nl in 4 3 2; do
  iverilog -g2012 -DSIM -I$SRC -P tb_cfg_equiv.NLANES=$nl -P tb_cfg_equiv.SEED=$nl \
    -o build/cfg_equiv.vvp tb_cfg_equiv.v cfg_regs_ref.v $SRC/cfg_regs.v $SRC/cfg_latch.v
  vvp -n build/cfg_equiv.vvp | grep -E "MISMATCH|equivalence" | tail -3
done
