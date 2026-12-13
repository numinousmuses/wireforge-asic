## How it works

**WireForge** is a dual-core programmable protocol emulator ASIC signed off on Tiny Tapeout's 8×4 IHP `SG13CMOS5L` shuttle (`rtl-freeze-v1`, commit `03ac08c`: 60 MHz multi-corner GDS, 10/10 foundry precheck, and 3/3 gate-level `cocotb` simulation PASS; `62.9 MHz` slow / `85.5 MHz` typ full-chip, `110.0 MHz` typ reg-to-reg, `50.24%` active util, `21.46 mW`). Rather than hardcoding fixed protocol state machines, it combines:

1. **Two symmetric Protocol Execution Cores (`PEC0`, `PEC1`)** — 48-instruction × 20-bit single-cycle timing engines with parallel sequential/jump zero-latency instruction prefetch, inline side-set pin control, loop/delay primitives, open-drain pin output-enable control, a **16-entry programmable Direct Reflex Table** (for 1-cycle Manchester, NRZI, and quadrature symbol decoding), an edge-realigned bit timer (CDR), a runtime-configurable CRC (5/8/15/16/32-bit) + bit-stuffer sidecar, optional `+1`-cycle pipelined `DUPLEX` MISO capture (`cfg_dup_delay`) for high-latency boards, and sticky hardware error telemetry (`overrun`, `underrun`, `stuff_err`, `reflex_err`).
2. **A unified 128-byte 4-bank FWFT ownership-transfer ring (`wf_ring_fabric`)** — First-Word Fall-Through registered head prefetches, cycle-exact registered `tx_avail` flags, and `almost_full` 1-byte/clock lookahead decouple storage arrays from both PEC execution paths and chip outputs while supporting unified 128B streaming, split 64B+64B dual-lane operation, and zero-copy core-to-core protocol bridging (`PEC0 → PEC1` or bidirectional) without host CPU intervention. Formally verified by unbounded $k$-induction (pointer safety + `anyconst` universal byte integrity across all 12 modes).
3. **Dual-mode 4-bit nibble configuration & host port (`wf_cfg_port`)** — supports both 1-cycle pipelined 9-clock/command synchronous streaming AND 2-FF phase-aligned `slow_host_mode` for live RP2350 MicroPython/PIO control (`host/rp2350_driver.py`) while WireForge runs at 60 MHz, plus an immediate asynchronous hard-stop safety inhibit (`ui_in[7]`) that forces all `uio_oe` pins high-Z within 0 clocks.

## How to test

1. Apply `clk` (60 MHz), hold `rst_n = 0` for ≥4 clocks, then release `rst_n = 1` with `ena = 1` and `ui_in[7] = 0`.
2. Assert `ui_in[6] = 1` (config mode) and stream 32-bit configuration commands 4 bits at a time on `ui_in[3:0]` with `ui_in[4]` (strobe) and `ui_in[5]` (commit) to load firmware assembled by `firmware/wf_asm.py`.
3. Drop `ui_in[6] = 0` to enter streaming host mode: push TX bytes as 4-bit nibbles via `ui_in[3:0]` + `ui_in[4]` (`tx_valid`) gated by `uo_out[4]` (`tx_ready`), and drain RX bytes from `uo_out[3:0]` gated by `uo_out[5]` (`rx_valid`) + `ui_in[5]` (`rx_ready`).
4. Run `cd test && make` for the Tiny Tapeout `cocotb` RTL/gate-level test suite, or `python3 test/run_verification.py` and `python3 demos/run_demos.py` for the full multi-protocol verification and autonomous demo suites.

## External hardware

- Core logic and `ui`/`uo`/`uio` pins operate at **1.2 V digital CMOS** (no on-chip analog pads).
- Standard digital logic interfaces (SPI, QSPI, UART, I²C with external pull-ups, 1-Wire with pull-up, WS2812B level-shifted, Joybus with pull-up) connect directly via appropriate level shifting.
- Physical **USB** (3.3 V differential + 1.5 kΩ pull-up) and **10BASE-T Ethernet** (differential driver + isolation magnetics) require external transceiver/PHY components; WireForge implements the digital line-coding, bit-stuffing, framing, and CRC layers.
