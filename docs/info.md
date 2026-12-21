<!---
This file is used to generate the Tiny Tapeout datasheet.
-->

## How it works

LOOM v2 is a programmable protocol engine: four deterministic lanes, each a small frame sequencer
(16-bit ISA, shared 256x16 instruction SRAM) driving a symbol plane (NCO bit timing, CRC, bit
stuffing, NRZI, history matcher). A runtime route table maps lane roles onto pins P0..P19, a
1024x8 SRAM holds the TX/RX rings and listener capture, and a 2-channel listener measures edges and
learns baud rates. A host (RP2350) loads programs and streams data over a mode-0 SPI port
(HSCK, HCS_n, HMOSI, HMISO). New protocols are firmware, not new hardware.

See the repository README and the ISA document for the full description.

## How to test

1. Hold `rst_n` low, release it. No bidirectional pin is driven after reset.
2. Over the host SPI port, load a program with command `0x20`, configure a lane with `0x1L`,
   assign pins with `0x80`, start the lane with `0x4m`, and stream data with `0x5L`.
3. `programs/uart.loom` with the configuration in `tb/verify_rtl.py` gives a UART on-chip loopback
   that needs no external pins.

## External hardware

An RP2350 (or any SPI host) on HSCK/HCS_n/HMOSI/HMISO. Protocol targets on P0..P19, with external
pull-ups for open-drain buses such as I2C.
