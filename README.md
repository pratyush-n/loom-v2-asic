# LOOM v2 — Programmable Protocol Engine (Python Reference Model + 13-Block RTL)

Implementation of the **LOOM v2 architecture draft** (Tiny Tapeout 8×4 tiles, 50 MHz single clock domain, 3 programmable protocol lanes).

## Directory Structure

| Path | Description |
| --- | --- |
| `sim/isa.py` | LOOM v2 16-bit ISA, 8-bit PC, widened `JMP`, page-checked `JRX`, `ROUTE` (`0xB`), `CTL AUTOBAUD` & `CTL LISTEN`, `RXU MATCH` removed |
| `sim/loom.py` | Cycle-accurate Python reference model (256×16 IMEM, fixed-slot fetch + 2-entry prefetch, 128-byte ring memory + 10-req bounded RR arbiter + 2-byte staging + sticky `OVERRUN`, 2-entry status queues, general fault vector, route table with `V0..V3` & pin-owner checks, 1-channel listener with glitch filter & 16-cycle auto-baud divider) |
| `sim/test_v2.py` | 27-test Python verification suite covering all protocols (UART up to 3 Mbaud, SPI 15 MHz, I²C with stretching & NACK, CAN 2.0A arb/retry/fault vector, USB LS, WS2812B, QSPI 15 MHz, SENT, DMX512, PS/2, SWD worked program, JTAG pin finder, on-chip loopback `V1`, ring chaining bridge, listener/auto-baud, fault vector, `ROUTEERR`, `OVERRUN`, and 50-trial non-interference determinism) |
| `programs/` | Protocol assembly programs including `swd.loom`, `jtag_finder.loom`, and updated `can.loom` |
| `src/` | All 13 synthesizable Verilog-2001 RTL blocks + `loom_defs.vh` (every flop async-assert/sync-release reset, zero latches, parameterized `NLANES = 2/3/4`, `ENABLE_LISTENER`, `ENABLE_RING_CHAIN`) |
| `tb/verify_rtl.py` | Yosys `check -assert` + zero-latch verification + CXXRTL native full-chip RTL testbench driven over real Mode-0 Host SPI pins |
| `test/` | Tiny Tapeout cocotb bench (Icarus + IHP SRAM behavioural models in `test/sram_model`), also run at gate level by the `gl_test` workflow |
| `src/config.json`, `src/pdn_cfg.tcl`, `librelane_plugin_sram_pdn.py`, `odb_stripes.py` | LibreLane config placing and powering the 256x16 SRAM macro on the SG13CMOS5L tile (from TinyTapeout/ttihp-cmos5l-sram-example) |
| `info.yaml` | Tiny Tapeout 8×4 tile project descriptor (`top_module: tt_um_pratyush_n_loom`; `tt_um_loom` is already used by another team's project) |
| `loom/` | Original LOOM v1 baseline extracted from `LOOM-code.zip` for reference |

## The 13 RTL Blocks (`src/`)

1. `tt_um_pratyush_n_loom.v` — Top level, 2-FF async-assert/sync-release reset synchronizer, pad integration
2. `host_spi.v` — Oversampled Mode-0 SPI target (`HSCK, HCS_n, HMOSI -> HMISO`) and command decoder (`0x1L..0xB0`)
3. `cfg_regs.v` — Per-lane configuration bank, global config (`HIRQ`, `SELRX`, `IRQ`), and 2-entry status queues in flops
4. `imem_sram.v` — 256×16 single-port instruction SRAM wrapper (behavioural + `SYNTH_IHP_MACRO` hook)
5. `fixed_fetch.v` — Fixed-slot fetch (`cycle mod 4 == lane_i`) and per-lane 2-entry prefetch buffer
6. `lane_seq.v` — Frame-plane sequencer (one per lane)
7. `lane_timing.v` — Prescaler, 16-bit NCO (2 profiles), `W/S/R/F` crossings, sync modes (`HARD/SOFT/EDGE`), start-edge latch, `EXT` clock
8. `lane_coding.v` — Bitstream shifters, stuffing, XPAND LUT, NRZI, `sdelay` sample pipe
9. `crc_pair.v` — Independent 2-lane CRC pair (1..16-bit, 2 banks per lane, no cascade)
10. `lane_match.v` — 16-bit history matcher (`WAIT MATCH`), `PINMATCH`, echo compare (`ARBLOST`, `BITERR`)
11. `ring_sram.v` — 128×8 single-port ring memory (flops), 10 ring controllers, 10-req bounded round-robin arbiter, 2-byte staging buffers, optional ring chaining
12. `route_table.v` — Route table ("synapses"), 20×3-bit pin owners, 2-FF input synchronizers, internal links `V0..V3`, registered pads & optional P8 `HIRQ`
13. `listener.v` — 1-channel listener ("ear"), glitch filter (`G=0..15`), prescaler, min-pulse and sync-span statistics, 16-cycle auto-baud divider

## Running Everything

```bash
bash tb/run_all.sh          # Python model suite + Yosys lint + CXXRTL full-chip tests
cd test && make            # cocotb smoke tests with the IHP SRAM models (needs iverilog, cocotb)
```

## SRAM macros

The instruction memory is the IHP macro `RM_IHPSG13_1P_256x16_c2_bm_bist`. Synthesis and the GDS
flow instantiate it (black box in `src/sram_bb.v`). The rings live in 128 bytes of flip-flops
(`ring_mem` in `src/ring_sram.v`): a second macro, the 1024x8, was dropped on 31 Dec 2026 because the
two macros together left routing shorts that four GDS runs could not clear. `tb/verify_rtl.py` defines `LOOM_BEHAV_SRAM` to swap in flop models for CXXRTL.
