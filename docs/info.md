## How it works

WireForge is a dual-core programmable protocol emulator ASIC built for Tiny Tapeout's 8x4 IHP `SG13CMOS5L` shuttle (`rtl-freeze-v1`, commit `03ac08c`, signed off at 60 MHz across slow, typical, and fast corners with 50.24% active utilization and 21.46 mW total power). Every protocol runs as loaded firmware across three blocks.

1. Two symmetric Protocol Execution Cores (`PEC0` and `PEC1`) execute a 48-instruction, 20-bit single-cycle ISA with parallel sequential and jump prefetch, inline side-set pin control, loop and delay primitives, and open-drain output-enable control. Each core includes a 16-entry Direct Reflex Table for 1-cycle Manchester, NRZI, and quadrature decoding, an edge-realigned digital bit timer (CDR), a runtime-configurable 5/8/15/16/32-bit CRC and `K`-bit stuffer sidecar, optional `+1`-cycle pipelined `DUPLEX` MISO sampling (`cfg_dup_delay`) for high-latency boards, and sticky error telemetry (`rx_overrun`, `tx_underrun`, `stuff_err`, `reflex_err`).
2. A shared 128-byte 4-bank ownership-transfer ring (`wf_ring_fabric`) uses registered First-Word Fall-Through head prefetches, cycle-exact registered `tx_avail` flags, and `almost_full` lookahead to decouple storage arrays from execution and output timing. It supports unified 128-byte streaming, split 64+64-byte dual-lane mode, and zero-copy core-to-core bridging without host CPU intervention, and is formally verified by unbounded k-induction across all 12 operating modes.
3. A 4-bit nibble configuration and host port (`wf_cfg_port`) supports both 9-clock-per-command synchronous streaming (with a 1-cycle registered commit stage) and a 2-FF phase-aligned `slow_host_mode` for live RP2350 MicroPython or PIO control (`host/rp2350_driver.py`) while the chip runs at 60 MHz. Asserting `ui_in[7]` immediately forces all `uio_oe` outputs high-Z in zero clocks.

## How to test

1. Apply a 60 MHz clock on `clk`, hold `rst_n = 0` for at least 4 clocks, then release `rst_n = 1` with `ena = 1` and `ui_in[7] = 0`.
2. Assert `ui_in[6] = 1` to enter config mode and stream 32-bit commands 4 bits at a time on `ui_in[3:0]` using `ui_in[4]` (strobe) and `ui_in[5]` (commit) to load firmware assembled by `firmware/wf_asm.py`.
3. Drop `ui_in[6] = 0` to enter host streaming mode. Push TX bytes as 4-bit nibbles via `ui_in[3:0]` and `ui_in[4]` (`tx_valid`) gated by `uo_out[4]` (`tx_ready`), and read RX nibbles from `uo_out[3:0]` gated by `uo_out[5]` (`rx_valid`) and `ui_in[5]` (`rx_ready`).
4. Run `cd test && make` for the Tiny Tapeout `cocotb` RTL and gate-level suite, or run `make verify`, `make demos`, `make postfreeze`, and `make formal` from the repository root.

## External hardware

- Core logic and `ui`, `uo`, and `uio` pins operate at 1.2 V digital CMOS with no on-chip analog pads.
- Digital interfaces (SPI, QSPI, UART, I2C with pull-ups, 1-Wire with pull-up, WS2812B, Joybus with pull-up, SWD) connect through appropriate level shifting.
- Physical USB (3.3 V differential signaling and 1.5 kΩ pull-up) and 10BASE-T Ethernet (differential driver and isolation magnetics) require external transceiver or PHY hardware; WireForge implements the digital line-coding, bit-stuffing, framing, and CRC layers.
