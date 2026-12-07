## How it works

**WireForge** is a dual-core programmable protocol emulator ASIC designed for Tiny Tapeout's 8×4 IHP `SG13CMOS5L` shuttle (targeting 60 MHz). Rather than hardcoding fixed protocol state machines, it combines:

1. **Two symmetric Protocol Execution Cores (`PEC0`, `PEC1`)** — 48-instruction × 20-bit single-cycle timing engines featuring inline side-set pin control, loop/delay primitives, open-drain pin output-enable control, a **16-entry programmable Direct Reflex Table** (for 1-cycle Manchester, NRZI, and quadrature symbol decoding), an edge-realigned bit timer (CDR), and a runtime-configurable CRC (5/8/15/16/32-bit) + bit-stuffer sidecar.
2. **A unified 128-byte 4-bank ownership-transfer ring (`wf_ring_fabric`)** — supports unified 128B streaming, split 64B+64B dual-lane operation, and zero-copy core-to-core protocol bridging (`PEC0 → PEC1` or bidirectional) without host CPU intervention.
3. **Fast 4-bit nibble configuration port (`wf_cfg_port`)** — reloads complete firmware images quickly after Tiny Tapeout tile power-down (`ena = 0`), plus an immediate asynchronous hard-stop safety inhibit (`ui_in[7]`) that forces all `uio_oe` pins high-Z within 0 clocks.

## How to test

1. Apply `clk` (60 MHz), hold `rst_n = 0` for ≥4 clocks, then release `rst_n = 1` with `ena = 1` and `ui_in[7] = 0`.
2. Assert `ui_in[6] = 1` (config mode) and stream 32-bit configuration commands 4 bits at a time on `ui_in[3:0]` with `ui_in[4]` (strobe) and `ui_in[5]` (commit) to load firmware assembled by `firmware/wf_asm.py`.
3. Drop `ui_in[6] = 0` to enter streaming host mode: push TX bytes as 4-bit nibbles via `ui_in[3:0]` + `ui_in[4]` (`tx_valid`) gated by `uo_out[4]` (`tx_ready`), and drain RX bytes from `uo_out[3:0]` gated by `uo_out[5]` (`rx_valid`) + `ui_in[5]` (`rx_ready`).
4. Run `cd test && make` for the Tiny Tapeout `cocotb` RTL/gate-level test suite, or `python3 test/run_verification.py` and `python3 demos/run_demos.py` for the full multi-protocol verification and autonomous demo suites.

## External hardware

- Core logic and `ui`/`uo`/`uio` pins operate at **1.2 V digital CMOS** (no on-chip analog pads).
- Standard digital logic interfaces (SPI, QSPI, UART, I²C with external pull-ups, 1-Wire with pull-up, WS2812B level-shifted, Joybus with pull-up) connect directly via appropriate level shifting.
- Physical **USB** (3.3 V differential + 1.5 kΩ pull-up) and **10BASE-T Ethernet** (differential driver + isolation magnetics) require external transceiver/PHY components; WireForge implements the digital line-coding, bit-stuffing, framing, and CRC layers.
