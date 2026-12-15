# WireForge

WireForge is a programmable protocol emulator ASIC built for the [Jane Street Programmable Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) on Tiny Tapeout's 8x4 tile grid in IHP 130 nm CMOS (`SG13CMOS5L`, top module `tt_um_joshua_wireforge`).

The chip is taped out and signed off at 60 MHz (`16.6 ns`) across slow, typical, and fast corners at tag [`rtl-freeze-v1`](https://github.com/numinousmuses/wireforge-asic/releases/tag/rtl-freeze-v1) (commit `03ac08c`, CI run `49068715388`). After freezing the RTL, I wrote three bidirectional turnaround protocols purely in firmware without modifying a single byte in `src/`.

![WireForge IHP SG13CMOS5L 8x4 routed GDS layout](docs/gds_layout.png)

## The hardware problem

Suppose you want a single 1.2 mm² ASIC with 8 bidirectional pins to speak SPI, UART, I2C, CAN, 10BASE-T Ethernet, USB, Nintendo Joybus, and protocols you have not invented yet.

A small RISC-V core bit-banging GPIO pins cannot keep up. At 60 MHz, a software loop takes 8 to 20 cycles per bit, which tops out around 3 to 5 MHz and introduces branch jitter. Hardcoding separate SPI, UART, I2C, and USB controllers works for those four protocols, then leaves you stuck after fabrication when a new protocol shows up.

A programmable state machine like the RP2040 PIO solves deterministic pin timing, but it runs into two walls on wire-speed framing protocols. First, it has no hardware support for stateful line codes like NRZI or Manchester, bit-stuffing, or CRC, so those steps either spill onto a host CPU or run out of instruction memory. Second, each state machine only gets a 16-byte FIFO, which stalls quickly when there is no 32-bit DMA controller feeding it.

WireForge is designed around those exact bottlenecks. It pairs two programmable single-cycle timing cores with generic line-coding and framing hardware, connected through a shared 128-byte banked ring buffer.

## How the chip works

Every protocol on WireForge runs as loaded firmware. There are no hardcoded SPI, UART, I2C, USB, CAN, or Ethernet state machines in the RTL.

### Two symmetric Protocol Execution Cores (`PEC0` and `PEC1`)

Each core has a 48-instruction, 20-bit instruction memory (`imem`) and executes one instruction per clock cycle. Every instruction word carries an inline `side_set` bit (for toggling a clock or strobe pin in the same cycle as data) and a 3-bit inline delay field, along with loop counters (`X`, `Y`), output and input shift registers (`OSR`, `ISR`), and explicit pin direction (`oe`) control for open-drain and bidirectional buses.

To keep 60 MHz timing closed in 130 nm standard cells, each core pre-fetches sequential and branch target instructions in parallel so external pins and branch conditions only drive a single 2:1 mux at the instruction register.

Three hardware blocks handle the parts of wire protocols that are slow or brittle in plain bit-banging.

#### Zero-bubble `DUPLEX` shifting

A 2-instruction `DUPLEX` opcode shifts 1, 2, or 4 bits out while sampling 1, 2, or 4 bits in, toggles the side-set clock, and wraps back without a jump bubble. At 60 MHz, that reaches exact `f_clk / 2` (30 MHz SPI and 15 MB/s 4-bit QSPI) in two instructions across all four SPI modes.

When an external board, level shifter, or pad adds more than half a clock of round-trip delay, enabling `cfg_dup_delay` pipelines MISO capture by one extra clock with automatic ISR and CRC hazard interlocks. That passes 16/16 bit-exact at 30 MHz SCLK with 20 ns of external round-trip delay.

#### Single-cycle Direct Reflex Table (`REFLEX`)

A 16-entry by 12-bit lookup table sits beside the instruction decoder. On each symbol, the core indexes the table with `{rstate[1:0], pins[base +: 2]}` and gets back the next 2-bit state, whether to emit a bit, the decoded bit value, an error flag, and an exit flag in a single clock cycle.

For example, to decode USB NRZI, you load the table so `(prev=J, pins=J)` emits `1` and stays in `J`, `(prev=J, pins=K)` emits `0` and moves to `K`, and `pins=SE0` sets the exit flag. Loading a different 16-entry table turns the exact same hardware into a 10BASE-T Manchester decoder with coding-violation detection, or a 1-pair-per-clock quadrature Gray decoder.

#### Generic CRC, bit-stuffer, and CDR sidecar

Each core includes a configurable 5/8/15/16/32-bit CRC engine (programmable polynomial, seed, residue check, and LSB or MSB order), a `K`-bit stuffer and unstuffer (`K=6` ones-stuffing for USB, `K=5` opposite-polarity stuffing for CAN), and an edge-realigned digital bit timer (CDR). Sticky error flags (`stuff_err`, `reflex_err`, `rx_overrun`, `tx_underrun`) persist across core stops until cleared by the host.

### A 128-byte 4-bank ownership ring (`wf_ring_fabric`)

Instead of isolated 16-byte FIFOs, both cores share a 128-byte ring physically split into four 32-byte banks (`bank = {slot[6], slot[0]}`). Each read mux is 32:1 rather than 128:1, and registered First-Word Fall-Through head prefetches (`a_issue_q`, `b_issue_q`, `a_reclaim_q`, `b_reclaim_q`) plus registered `tx_avail` flags keep the storage banks off the core critical paths and output pins.

Each slot moves through four ownership pointers (`alloc`, `issue`, `complete`, `reclaim`). A 1-byte write skid buffer with read forwarding absorbs bank collisions between host writes and wire writes, and an `almost_full` lookahead allows registered `ring_rx_push` outputs to stream at 1 byte per clock without drops.

The ring runs in four topologies.

- Unified 128-byte ring owned by `PEC0` (full-duplex in-place slot reuse, TX-only, or RX-only).
- Split 64-byte plus 64-byte rings where `PEC0` uses banks 0 and 1 and `PEC1` uses banks 2 and 3 with no cross-core bank contention.
- Unidirectional 128-byte zero-copy bridge from `PEC0` to `PEC1`.
- Bidirectional 64-byte plus 64-byte zero-copy bridge between `PEC0` and `PEC1`.

In bridge modes, one core receives and strips one physical protocol while the other transmits a completely different protocol out the other pins, with zero bytes crossing the host interface.

### Host port, RP2350 bring-up, and pin safety

Tiny Tapeout tiles power down and lose state when deselected (`ena = 0`), so fast reconfiguration matters. `wf_cfg_port` loads a 32-bit configuration command in 9 clock cycles over a 4-bit nibble port (8 nibbles plus a commit pulse, pipelined by one register stage to isolate external `ui_in[6]` timing). A complete SPI controller loads in about 50 clocks.

A MicroPython or PIO host on the Tiny Tapeout RP2350 demo board cannot toggle GPIOs synchronously at 60 MHz, so the chip also includes `slow_host_mode`. When enabled, `ui_in[6:0]` passes through a phase-aligned 2-FF synchronizer bank with rising-edge strobe and commit detection. A matching host driver is in [host/rp2350_driver.py](host/rp2350_driver.py).

For bench safety, `ui_in[7]` acts as an asynchronous hard-stop. Asserting it (or dropping `rst_n` or `ena`) forces all eight `uio_oe` outputs to high-Z immediately in zero clocks, while a 2-FF synchronizer releases clocked state cleanly. An independent hardware trigger block (`wf_trigger`) on `uio[3]` to `uio[4]` supports 2-FF async, dual-edge async, and 1-cycle synchronous modes.

## Silicon signoff (`rtl-freeze-v1`, commit `03ac08c`)

The full Tiny Tapeout IHP `SG13CMOS5L` flow (`gds`, `precheck`, and `gl_test`) passed at `16.6 ns` (60.24 MHz target) on CI run `49068715388`. The full metrics file is in [synth/signoff_metrics_rtl_freeze_v1.json](synth/signoff_metrics_rtl_freeze_v1.json).

| Check or metric | Post-PnR result (`03ac08c`) |
| --- | --- |
| Die area and utilization | 1,225,260 µm² (8x4 tile), 50.24% active stdcell utilization (37,723 cells, 4,206 FFs) |
| Routed wirelength | 1.90 m |
| Slow corner setup (`1.08 V, 125 °C`) | +0.710 ns full-chip (62.9 MHz), +0.930 ns reg-to-reg (63.8 MHz), 0 violations |
| Typical corner setup (`1.20 V, 25 °C`) | +4.905 ns full-chip (85.5 MHz), +7.512 ns reg-to-reg (110.0 MHz), 0 violations |
| Fast corner hold and setup (`1.32 V, -40 °C`) | +0.098 ns hold (0 violations), +7.675 ns reg-to-reg setup (112.0 MHz) |
| DRC, LVS, cap, slew, power | 0 routing DRC, 0 Magic DRC, 0 LVS errors, 0 max cap, 0 PDK max slew (1.679 ns worst vs 2.507 ns limit), 0.343 mV worst IR drop, 21.46 mW at 60 MHz (41.4 µW leakage) |
| Tiny Tapeout precheck | 10/10 passed (KLayout `SG13CMOS5L` DRC, pin labels, zero area, pins, boundary, layers, cell name, analog pin, Verilog syntax) |
| Gate-level simulation (`gl_test`) | 3/3 `cocotb` tests passed on the routed `SG13CMOS5L` netlist |
| Verilator `-Wall` | 0 warnings |

The optional GitHub Pages `viewer` job did not deploy while the repository was private; the rendered GDS layout is checked into [docs/gds_layout.png](docs/gds_layout.png).

## Autonomous ASIC-only demos

All four demos below run strictly on the WireForge RTL through external pins with zero host CPU bytes transferred during live execution (`make demos`, [demos/run_demos.py](demos/run_demos.py), [demos/demo_results.json](demos/demo_results.json)).

### 1. 10BASE-T Ethernet to WS2812B LED strip (protocol translator in a box)

`PEC1` (17 instructions) receives 10BASE-T Manchester Ethernet frames, strips the 14-byte Ethernet header, validates the IEEE 802.3 CRC-32 (`0xDEBB20E3`), and writes the RGB payload straight into the shared ring. `PEC0` (9 instructions) drains the ring and drives a WS2812B 800 kHz LED strip with exact 400 ns `T0H` and 800 ns `T1H` pulses. Three RGB LEDs decode bit-exact from live Ethernet frames with 0 host bytes in the loop.

### 2. Nintendo GameCube / N64 Joybus to UART bridge

Nintendo N64 and GameCube controllers use a single-wire open-drain 250 kbps asymmetric pulse protocol (1 µs low / 3 µs high for `1`, 3 µs low / 1 µs high for `0`) that no standard microcontroller hardcodes in silicon. `PEC0` (18 instructions) sends the `0x01` poll command over open-drain `uio[0]`, captures the 4-byte controller response `[90 30 40 E0]`, and bridges it across the ring to `PEC1` (10 instructions) transmitting 10 Mbaud UART with 0 host bytes.

### 3. Wire-speed ASIC-to-ASIC protocol fuzzer and fault injector

`PEC1` (43 instructions) acts as a programmable Manchester transmitter and fault injector wired directly into `PEC0` (12 instructions), which runs a continuous Manchester receiver with CRC-32 and coding-violation detection. Across four live frames, `PEC1` sends a clean frame, a 1-bit CRC fault, a raw Manchester coding glitch, and a clean recovery frame. `PEC0` classifies all four accurately (`0x90 -> 0x10 -> 0x50 -> 0x90`) and recovers cleanly on the fourth frame.

### 4. Hitless live role morphing (passive sniffer to active responder)

`PEC0` (12 instructions) starts in high-Z (`oe = 0`) passively sniffing a live UART bus for the trigger byte `0xA5`, while `PEC1` (20 instructions) is pre-loaded as an active responder. The moment `PEC0` captures `[11 22 A5]`, it raises `EVENT[3]`. Hardware `hitless_arm` atomically stops `PEC0` and starts `PEC1` on the exact next clock edge (1-cycle handoff, zero pin contention), and `PEC1` immediately transmits the active reply `[CA FE]`.

## Post-freeze programmability proof

To verify that the chip supports genuinely new bidirectional protocols after tape-out, I tagged the signed-off RTL as `rtl-freeze-v1` (`03ac08c`) and wrote three turnaround protocols purely in firmware ([firmware/post_freeze_protocols.py](firmware/post_freeze_protocols.py)). Running `make postfreeze` checks that `git diff rtl-freeze-v1 -- src/` is empty (0 bytes changed in RTL) and runs all three against independent peers ([test/test_post_freeze.py](test/test_post_freeze.py), [test/post_freeze_results.json](test/post_freeze_results.json)).

### 1. Open-drain I2C target responder (29 instructions)

Detects `START`, hardware-matches 7-bit address `0x52`, pulls `SCL` low to actively clock-stretch the host for 32+ clocks, drives `ACK = 0`, receives data byte `0x6D` into the ring, and ACKs it. Against wrong address `0x33`, it leaves `SDA` released (`NACK = 1`) and halts.

### 2. ARM CoreSight SWD bidirectional host (27 instructions)

Shifts an 8-bit LSB-first request (`0xA5`) on `SWDIO`, executes `CFG_DYN` mid-transaction to switch the ring from `TX_ONLY` to `RX_ONLY`, releases `SWDIO` for the 1-cycle turnaround (`TRN`), reads back the 3-bit target `ACK = OK (3'b001)` and 32-bit Cortex-M4 `IDCODE (0x2BA01477)` plus parity, and reclaims `SWDIO`.

### 3. USB 2.0 Low-Speed bidirectional `DATA0` to `ACK` responder (31 instructions)

Listens in high-Z, decodes NRZI with `K=6` bit-unstuffing and hardware CRC-16 (`0xB001`), waits the USB inter-packet turnaround delay, takes the differential bus, and transmits an exact 19-symbol NRZI `SYNC(0x80) + ACK(0xD2) + SE0 + J` reply when CRC-16 passes. When a single bit in the `DATA0` payload is flipped, `crc_ok` stays low and the chip drives 0 clocks on the bus.

## Streaming benchmarks against PIO

[benchmarks/run_benchmarks.py](benchmarks/run_benchmarks.py) streams 4,096 fresh TX bytes and 4,096 fresh RX bytes per run while simultaneously firing over 1,200 independent hardware trigger pulses (`wf_trigger` on `uio[3]` to `uio[4]`), and compares throughput against an instruction-level `rp2040js-1.4.3` PIO state-machine model at 60 MHz (`benchmarks/wireforge_benchmarks.json`).

| Scenario | Core clk | Buffer | Cycles | Per-dir MB/s | vs 60 MHz 16B PIO | Max trig latency | Errors |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PIO model, continuous host | 60 MHz | 16 B | 65,536 | 3.750 | 1.00x | - | 0 |
| PIO model, simultaneous 12.8 µs pause | 60 MHz | 16 B | 153,218 | 1.604 | 1.00x | - | 0 |
| PIO model, staggered 12.8 µs pause | 60 MHz | 16 B | 152,772 | 1.609 | 1.00x | - | 0 |
| WireForge SPI, continuous host | 60 MHz | 128 B | 65,542 | 3.750 | 1.00x | 33.3 ns (1,237 pulses) | 0 |
| WireForge SPI, simultaneous 12.8 µs pause | 60 MHz | 128 B | 66,306 | 3.706 | 2.31x | 33.3 ns (1,251 pulses) | 0 |
| WireForge SPI, staggered 12.8 µs pause | 60 MHz | 128 B | 65,914 | 3.728 | 2.32x | 33.3 ns (1,244 pulses) | 0 |
| WireForge SPI, extreme 25.6 µs pause | 60 MHz | 128 B | 106,612 | 2.305 | 1.44x | 33.3 ns (2,012 pulses) | 0 |
| WireForge SPI, continuous host (typ/sim) | 100 MHz | 128 B | 65,542 | 6.249 | 1.67x | 20.0 ns (1,237 pulses) | 0 |
| WireForge SPI, simultaneous 12.8 µs pause (typ/sim) | 100 MHz | 128 B | 90,228 | 4.540 | 2.83x | 20.0 ns (1,703 pulses) | 0 |
| WireForge SPI, staggered 12.8 µs pause (typ/sim) | 100 MHz | 128 B | 90,844 | 4.509 | 2.80x | 20.0 ns (1,714 pulses) | 0 |
| WireForge 4-bit QSPI, continuous (typ/sim) | 100 MHz | 128 B | 16,390 | 24.991 | 6.66x | 20.0 ns (309 pulses) | 0 |

At the signed-off 60 MHz clock (30 MHz SPI SCLK), both WireForge and PIO hit full wire speed (3.750 MB/s per direction) when the host never pauses. Under 12.8 µs host pauses, the 16-byte PIO FIFO starves and drops to 1.604 MB/s, while WireForge's 128-byte ring rides out the outage at 3.706 to 3.728 MB/s (**2.31x to 2.32x** faster) with 0 errors and deterministic 33.3 ns hardware trigger acks running in parallel.

An equal-depth 128-byte PIO parity model reaches 3.731 MB/s under the same staggered 12.8 µs pause, confirming the jitter advantage comes directly from on-chip buffer depth rather than an artificial clock advantage. On a real RP2040 MCU, system DMA feeds the 16-byte PIO FIFO; on a standalone Tiny Tapeout ASIC with no DMA controller, on-chip ring capacity sets real jitter resilience. The 100 MHz rows are included as typical-corner and simulation reference points (post-RCX typical reg-to-reg reaches 110 MHz, though Tiny Tapeout's external pad ceiling is around 60 to 66 MHz).

## Verification and formal proofs

The RTL verification suite (`make verify`, 15/15 passing in [test/verification_results.json](test/verification_results.json)) and the Tiny Tapeout pin-only `cocotb` suite (`make cocotb`, 3/3 passing on both RTL and the routed gate-level netlist) test protocols against independent peers.

| Protocol or subsystem | Instrs (/48) | Reflex (/16) | Verified scope |
| --- | ---: | ---: | --- |
| USB Full-Speed packet RX (digital layer) | 11 | 16 | 33/33 unlocked 12.000 Mbps peer cases at 60 MHz across +-2500 ppm drift with 2-FF syncs enabled (`K=6` unstuffing and CRC-16 `0xB001`) |
| 10BASE-T Manchester RX (digital layer) | 14 | 16 | SFD `0xD5`, payload, IEEE 802.3 CRC-32 (`0xDEBB20E3`), and 1-bit fault rejection running concurrently with USB FS |
| ISO 11898 CAN 2.0A TX | 21 | 0 | Bit-exact `K=5` opposite-polarity bit-stuffing (max run 5) and 15-bit MSB-first CRC-15 across 3 adversarial payloads |
| SPI Modes 0-3 and `dup_delay` | 2 | 0 | Full-duplex `f_clk / 2` across all 4 modes; `cfg_dup_delay=1` passes 16/16 at 30 MHz SCLK with 20 ns external RT (negative control fails 16/16 with `dup_delay=0`) |
| 4-bit Quad-SPI controller | 3 | 0 | 4-bit `f_clk / 2` TX stream (15.0 MB/s at 60 MHz, 25.0 MB/s at 100 MHz sim-only), 32 B and 4,096 B |
| Concurrent UART TX + RX | 10 / 8 | 0 | Simultaneous `PEC0` TX to `PEC1` RX at 10 Mbaud |
| I2C open-drain controller | 27 | 0 | Open-drain START, 120-clock target clock stretching, ACK sample, STOP |
| Zero-copy UART to SPI bridge | 8 + 2 | 0 | `PEC0` UART RX through Ring A to `PEC1` SPI TX with 0 host bytes |
| Stateful quadrature decoder | 1 | 16 | 1 pair per clock synchronous, filters idle and illegal double-edges |
| RP2350 `slow_host_mode` and telemetry | - | - | Multi-cycle async strobes and sticky `tx_underrun`, `rx_overrun`, and `err_clear` verified on RTL and gate-level netlist |
| 12-mode constrained-random ring stress | - | - | 2,212 bytes bit-exact across all 12 ring and slot modes (11 skid collisions absorbed) |
| Trigger and hard-stop safety | - | - | `ui_in[7]` forces `uio_oe = 0` in 0 clocks; `wf_trigger` sync and dual-edge modes |
| SAE J2716 SENT TX | 17 | 0 | 56-tick sync pulse and 6 variable-width data nibbles |

Formal verification (`make formal`, SymbiYosys + Bitwuzla, [formal/formal_results.json](formal/formal_results.json)) runs three checks.

1. Unbounded k-induction on `wf_ring_fabric` across all 12 legal `(ring_mode, lane0_slot_mode, lane1_slot_mode)` configurations proves pointer and occupancy bounds, no writes to full rings, no skid-buffer overwrites, universal `anyconst` byte preservation across bank arbitration, skid buffering, and all four FWFT head prefetches, cycle-exact equivalence of `a_tx_avail_q` and `b_tx_avail_q`, and the `almost_full` two-slot lookahead invariant.
2. Unbounded k-induction on `tt_um_joshua_wireforge` against unconstrained symbolic (`anyseq`) submodules proves that `!rst_n`, `!ena`, `ui_in[7]`, or `stop_sync[1]` forces `uio_oe`, `uio_out`, and `uo_out` to zero, and that active trigger mode never drives `uio[3]`.
3. A negative mutation control removes the hard-stop tri-state guard and confirms the solver immediately finds a counterexample.

## How WireForge compares to other approaches

| Architecture | Post-silicon flexibility | Wire-speed framing (NRZI, Manchester, stuffing, CRC) | On-chip buffering and bridging | Area and reconfiguration in 1.2 mm² 130 nm |
| --- | --- | --- | --- | --- |
| WireForge (`rtl-freeze-v1`) | High (0 hardcoded protocol FSMs; 3 bidirectional protocols added after freeze) | Single-cycle `REFLEX` table, generic 5-32b CRC, `K`-bit stuffer, edge-lock CDR | Shared 128 B 4-bank FWFT ring, zero-copy `PEC0 <-> PEC1` bridging | 50.2% util, 62.9 MHz slow / 110 MHz typ, ~1-5 µs nibble reload |
| RP2040 / RP2350 PIO | High (32 instructions shared across 4 SMs) | No reflex LUT, CRC, or bit-stuffer; USB CRC/unstuffing and Ethernet CRC spill to CPU or exceed 32 instrs | Isolated 16 B FIFO per SM (relies on external 32-bit MCU DMA) | Fast over MCU bus, depends on MCU + DMA ecosystem |
| Hardcoded multi-protocol ASIC | Low (fixed to protocols chosen before tape-out) | Optimal only for baked-in protocols | Fixed per-block FIFOs | Smallest for fixed set, cannot run Joybus, SWD, SENT, or custom fuzzers |
| Soft-core CPU (RV32I) + GPIO | Full software flexibility | 8-20 cycles/bit bit-banging caps out around 3-5 MHz with branch jitter | Small FF RAM (~256-512 B) without external SPI RAM | High area per lane, non-deterministic edge timing |
| 130 nm embedded FPGA | Arbitrary logic | Fits only a few hundred LUTs in 1.2 mm² of 130 nm CMOS | Little room left for buffering after LUT routing | Lower clock speed, tens of thousands of bitstream cycles to reload |

## Limits and design boundaries

Every Tiny Tapeout and PIO-class protocol emulator works inside three physical and architectural constraints.

### 1. Wire layer vs. control plane (48 instructions per core)

Upper-layer stacks like full USB enumeration or TCP/IP belong on a host MCU (such as the Tiny Tapeout RP2350 board), not inside a 1.2 mm² 130 nm ASIC with no flash or SRAM. RP2040 PIO (`Pico-PIO-USB`), commercial USB SIEs, Ethernet MACs, and FPGA SmartNICs all make the same split.

Compared to PIO's 32 instructions shared across 4 state machines, WireForge provides **48 dedicated instructions per core (96 total)** with inline `REFLEX`, `DUPLEX`, CRC, and bit-stuffing. Complex bidirectional wire layers like I2C target with clock stretching (29 instructions), ARM SWD host (27 instructions), and USB LS `DATA0` to `ACK` responder (31 instructions) fit with room to spare. Multi-phase protocols can also use 1-clock hitless role morphing between `PEC0` and `PEC1`, or reload an idle core in a few microseconds.

### 2. Digital 1.2 V CMOS pins (no on-chip analog PHY)

Tiny Tapeout tiles only expose 1.2 V digital CMOS I/O pads, with no 3.3 V USB pull-ups, differential analog drivers, or Ethernet magnetics. WireForge handles the digital line-coding, bit-stuffing, CDR, framing, CRC, and turnaround layers. Connecting to physical USB or 10BASE-T cabling requires an external transceiver or magnetics, and level shifting where needed.

For board and pad delay on high-speed synchronous buses, `cfg_dup_delay` lets 30 MHz full-duplex SPI tolerate 20 ns of external round-trip delay.

### 3. 4-bit host interface bandwidth

Tiny Tapeout allocates 8 dedicated input pins and 8 dedicated output pins per project, which limits host streaming bandwidth compared to an internal 32-bit SoC bus.

Zero-copy core-to-core bridging avoids the host port entirely for protocol translation, the 128-byte ring absorbs microsecond-scale host stalls, and `slow_host_mode` lets a standard RP2350 demo board configure and stream into the chip at 60 MHz.

## Tooling and AI disclosure

I used AI coding and review assistants (Antigravity and Claude Code) during RTL iteration, adversarial verification, timing closure analysis, and documentation editing. All RTL simulations, formal proofs, post-freeze tests, synthesis runs, and Tiny Tapeout IHP `SG13CMOS5L` GDS, precheck, and gate-level runs were executed directly with open-source EDA tools (`iverilog`, `verilator`, `cocotb`, `yosys`, `sby`, `bitwuzla`, OpenROAD, OpenSTA, Magic, KLayout, and Netgen).

## Reproducing the results

```sh
make stats       # Assemble protocol catalog images and print IMEM/reload stats
make cocotb      # Run Tiny Tapeout pin-only cocotb suite (RTL and CI gate-level netlist)
make verify      # Run all 15 protocol, CDC, RP2350, telemetry, and ring tests
make demos       # Run all 4 autonomous ASIC-only demos (0 host CPU bytes)
make postfreeze  # Assert git diff rtl-freeze-v1 -- src/ is empty and run 3 post-freeze protocols
make bench       # Run 4,096-byte streaming benchmarks
make formal      # Run SymbiYosys 12-mode unbounded k-induction proofs and mutation control
make synth       # Synthesize locally to IHP SG13CMOS5L slow and typical Liberty
```

For full microarchitecture diagrams and the 20-bit ISA reference, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).
