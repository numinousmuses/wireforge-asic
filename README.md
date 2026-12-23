# WireForge

WireForge is a programmable protocol emulator ASIC built for the [Jane Street Programmable Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) on Tiny Tapeout's 8x4 tile grid in IHP 130 nm CMOS (`SG13CMOS5L`, top module `tt_um_joshua_wireforge`).

The design is hardened through the Tiny Tapeout IHP flow and closes timing at 60 MHz (`16.6 ns`) across slow, typical, and fast corners at tag [`rtl-freeze-v1`](https://github.com/numinousmuses/wireforge-asic/releases/tag/rtl-freeze-v1) (commit `03ac08c`, CI run `49068715388`). After freezing the RTL, I wrote three bidirectional turnaround protocols purely in firmware without modifying a single byte in `src/`.

Every simulation result in this README runs the core at the 60 MHz signoff clock, with external peers timed in real nanoseconds from the protocol specs.

![WireForge IHP SG13CMOS5L 8x4 routed GDS layout](docs/gds_layout.png)

## The hardware problem

Say you want one small chip with 8 bidirectional pins that can speak SPI, UART, I2C, CAN, 10BASE-T Ethernet, USB, Nintendo Joybus, and protocols nobody has written yet. And say you have to commit to the silicon before you know what that last group will be.

There are three usual ways to build this, and each one breaks somewhere.

### Option 1: a small CPU bit-banging the pins

The flexible answer is a small RISC-V core toggling GPIO pins in software. Any protocol is just a new program. The problem is speed and timing. Sending one bit takes a load, a shift, a pin write, a counter update and a branch, so a tight loop costs roughly 12 to 20 cycles per bit. At 60 MHz that tops out around 3 to 5 Mb/s. On top of that, branches and interrupts make the time between edges vary, and many protocols care about edge timing more than raw speed. A USB Full-Speed receiver has to land in the right part of an 83 ns bit every time, not on average.

### Option 2: one fixed controller per protocol

The fast answer is to put a hardwired SPI block, a UART, an I2C controller and a USB PHY interface on the die. Each one runs at full speed with exact timing. But the chip only ever speaks the protocols you chose before tapeout. When a board needs SENT, SWD or some vendor's custom bus, the silicon can't help, and every block you add costs area whether a given board uses it or not.

### Option 3: a programmable pin state machine like the RP2040 PIO

The RP2040's PIO sits between those two. Small state machines run one instruction per clock, so pin timing is exact and repeatable, and you can still load new programs after fabrication. For clocked protocols like SPI or simple UART, this works well.

It runs into two walls on protocols that frame data on the wire:

1. **No line-coding or framing hardware.** USB uses NRZI encoding with bit stuffing and a CRC. Ethernet uses Manchester encoding and a CRC-32. CAN stuffs bits and checks a CRC-15. PIO has no dedicated hardware for any of these, so the work either moves back onto the host CPU or eats PIO's 32-instruction program memory, which a full USB or CAN framer doesn't fit in.
2. **Small FIFOs.** Each state machine gets a 16-byte FIFO between it and the rest of the chip. If the host pauses for a few microseconds, the FIFO runs dry and the wire stalls. In this repo's benchmark, a PIO model streams 3.75 MB/s when the host never pauses, but drops to about 1.6 MB/s when the host pauses for 12.8 µs at a time.

## What WireForge does differently

WireForge keeps the PIO idea of deterministic, single-cycle pin programs, and adds hardware for exactly the two places PIO runs out.

1. **Two programmable timing cores.** Each core runs one 20-bit instruction per clock from a 48-entry program memory. A `DUPLEX` instruction drives one pin and samples another in the same cycle, and a reflex table lets a core react to a pin change without spending a branch.
2. **Line-coding and framing hardware shared by both cores.** A CRC engine, a bit stuffer and clock-data recovery run in hardware, so a USB or Ethernet framer is a few dozen instructions instead of a program that doesn't fit. The USB Low-Speed responder is 33 instructions, and the 10BASE-T receiver in the protocol suite is 15.
3. **A 128-byte shared ring buffer.** In place of a small FIFO per core, both cores and the host share a 128-byte buffer split into 4 banks, so a reader and a writer don't block each other. Under the same 12.8 µs host pauses, it holds 3.71 to 3.73 MB/s. One core can receive on one protocol while the other sends the same bytes out on another, with no host involved. Bridging Ethernet to an LED strip or Joybus to UART works this way.

## What it measures at the 60 MHz signoff clock

| Protocol | Verified rate |
|---|---|
| SPI | 30 MHz clock, modes 0 to 3 |
| Quad SPI | 15 MB/s |
| UART | 10 Mbaud, sender clock off by up to ±2% |
| I2C | 400 kHz and 1 MHz, with clock stretching |
| USB Full-Speed | 12 Mb/s |
| 10BASE-T Ethernet | 10 Mb/s |
| CAN 2.0A | 1 Mb/s |
| SENT, SWD, USB Low-Speed, I2C target | Written after the RTL was frozen, running on the frozen design |

The last row is the strongest part of the argument. Those four protocols were written after the RTL was frozen, and they run on the unchanged design.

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
| DRC, LVS, cap, power | 0 routing DRC, 0 Magic DRC, 0 LVS errors, 0 max cap, 0.343 mV worst IR drop, 21.46 mW at 60 MHz (41.4 µW leakage) |
| Slew | 0 pins over the PDK liberty limit (2.507 ns). 103 pins exceed the project's own 1.5 ns `MAX_TRANSITION_CONSTRAINT` at the slow corner (worst 1.679 ns) |
| Antenna and fanout | 1 net still violates antenna rules after repair (`net11822`, Metal3 cumulative ratio 218.6 vs 200), 1 max-fanout violation |
| Tiny Tapeout precheck | 10/10 passed (KLayout `SG13CMOS5L` DRC, pin labels, zero area, pins, boundary, layers, cell name, analog pin, Verilog syntax) |
| Gate-level simulation (`gl_test`) | 3/3 `cocotb` tests passed on the routed `SG13CMOS5L` netlist |
| Verilator `-Wall` | 0 warnings |

The optional GitHub Pages `viewer` job did not deploy while the repository was private; the rendered GDS layout is checked into [docs/gds_layout.png](docs/gds_layout.png).

## Autonomous ASIC-only demos

All four demos run on the WireForge RTL through external pins at 60 MHz (`make demos`, [demos/run_demos.py](demos/run_demos.py), [demos/demo_results.json](demos/demo_results.json)). A monitor counts every `ui_in` edge, host ring transfer, and config command during the live window, and each demo requires all of them to be 0. Two negative controls confirm the checks can fail: a frame with one flipped header bit fails the CRC-32 check, and a single host byte strobed mid-run fails the 0-host-bytes check.

### 1. 10BASE-T Ethernet to WS2812B LED strip

`PEC1` (20 instructions) receives 10 Mb/s Manchester frames (50 ns half-bits, 3 core clocks), strips the 14-byte Ethernet header, validates the IEEE 802.3 CRC-32, and writes the RGB payload into the shared ring. `PEC0` (9 instructions) drains the ring and drives a WS2812B strip. Measured: T0H 400.0 ns, T1H 800.0 ns, T0L 850.0 to 866.6 ns, T1L 450.0 to 466.6 ns, latch low at least 50 µs. These meet the classic WS2812B windows (±150 ns), not the tighter WS2812B-V5 windows.

The receiver passes 24/24 cases across 4 start phases, ±100 ppm, and ±8 ns of jitter per edge, and fails half the cases at ±12 ns. At 3 clocks per half-bit there is about 16.7 ns of sampling margin on each side, which is likely less than a full IEEE 802.3 receiver jitter budget. A real twisted-pair link should use a PHY that recovers the clock.

### 2. Nintendo GameCube / N64 Joybus to UART bridge

`PEC0` (18 instructions) sends the `0x01` poll over open-drain `uio[0]` (1 µs and 3 µs low phases, 4 µs bits, each within 1 ns), captures the 4-byte response `[90 30 40 E0]`, and bridges it across the ring to `PEC1` (10 instructions), which transmits it as 10 Mbaud 8N1 UART.

### 3. ASIC-to-ASIC Manchester fault injector

`PEC1` (38 instructions) transmits 10 Mb/s Manchester frames into `PEC0` (13 instructions), which runs a receiver with CRC-32 and coding-violation detection. Across four frames, `PEC1` sends a clean frame, a frame with exactly one flipped FCS bit, a frame with a Manchester coding violation at bit 96, and a clean recovery frame. `PEC0` reports `0x90 -> 0x10 -> 0x50 -> 0x90`. An independent decoder on the pads checks every edge sits on the 50 ns grid and that the FCS matches a Python CRC-32. This receiver relies on `PEC0` and `PEC1` sharing a clock; demo 1 is the asynchronous receiver.

### 4. Hitless live role morphing (passive sniffer to active responder)

`PEC0` (12 instructions) starts in high-Z, passively sniffing a 10 Mbaud UART bus for the trigger byte `0xA5`, while `PEC1` (20 instructions) is pre-loaded as a responder. When `PEC0` captures `[11 22 A5]` (sent back-to-back), it raises `EVENT[3]`. `hitless_arm` stops `PEC0` and starts `PEC1` on the next clock edge (16.7 ns), and `PEC1` transmits `[CA FE]` 324.5 ns after the `0xA5` stop bit begins. The test checks that the two cores never run at once and that no pin is driven by both the chip and the bus.

## Post-freeze programmability proof

To verify that the chip supports genuinely new bidirectional protocols after tape-out, I tagged the signed-off RTL as `rtl-freeze-v1` (`03ac08c`) and wrote three turnaround protocols purely in firmware ([firmware/post_freeze_protocols.py](firmware/post_freeze_protocols.py)). Running `make postfreeze` checks that `git diff rtl-freeze-v1 -- src/` is empty (0 bytes changed in RTL) and runs all three against independent peers ([test/test_post_freeze.py](test/test_post_freeze.py), [test/post_freeze_results.json](test/post_freeze_results.json)).

### 1. Open-drain I2C target responder (29 instructions)

Detects `START`, matches address `0x52` including the R/W bit, stretches `SCL` for 2 µs, ACKs, receives data bytes into the ring, and ACKs each one. It NACKs other addresses and read requests, then keeps listening. Verified at 100 kHz, 400 kHz, and 1 MHz against UM10204 timing (tSU;DAT, tVD;ACK, no SDA change while SCL is high), with the ring holding exactly the written bytes.

### 2. ARM SWD host (28 instructions)

Runs SWCLK at 10 MHz with 50 ns high and low phases, shifts the 8-bit request `0xA5`, executes `CFG_DYN` mid-transaction to switch the ring from `TX_ONLY` to `RX_ONLY`, releases `SWDIO` for the turnaround, and reads back `ACK = OK`, the 32-bit `IDCODE` `0x2BA01477`, and the parity bit, then reclaims `SWDIO`. The target model follows the ADIv5 edge convention and checks setup and hold on the request bits. A second run with a corrupted parity bit confirms the error is caught.

### 3. USB 2.0 Low-Speed `DATA0` to `ACK` responder (33 instructions)

Listens in high-Z at 1.5 Mb/s, decodes NRZI with `K=6` unstuffing and hardware CRC-16, waits 3 bit times (1.98 to 2.00 µs measured, spec window 2 to 6.5 bit times), takes the bus, and sends `SYNC + ACK(0xD2) + EOP`. Reply bit time is 666.6 ns (0.004% error), SE0 is 1333 ns. Passes with the host at nominal, ±0.05%, and ±1.5%. A `DATA0` with one flipped bit leaves `crc_ok = 0` and the chip drives the bus for 0 clocks.

## Streaming benchmarks against PIO

[benchmarks/run_benchmarks.py](benchmarks/run_benchmarks.py) streams 4,096 TX bytes and 4,096 RX bytes per run while firing over 1,200 hardware trigger pulses (`wf_trigger`, `uio[3]` to `uio[4]`), and checks every byte on the wire, every byte at the host, and every trigger acknowledgement. The RP2040 PIO baseline is computed live by [benchmarks/pio_matched.cjs](benchmarks/pio_matched.cjs) on the vendored `rp2040js-1.4.3` emulator with the same host schedule (`benchmarks/wireforge_benchmarks.json`).

| Scenario | Core clk | Buffer | Cycles | Per-dir MB/s | vs 16 B PIO | Max trig latency | Errors |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PIO model, continuous host | 60 MHz | 16 B | 65,536 | 3.750 | 1.00x | - | 0 |
| PIO model, simultaneous 12.8 µs pause | 60 MHz | 16 B | 153,218 | 1.604 | 1.00x | - | 0 |
| PIO model, staggered 12.8 µs pause | 60 MHz | 16 B | 152,772 | 1.609 | 1.00x | - | 0 |
| WireForge SPI, continuous host | 60 MHz | 128 B | 65,542 | 3.750 | 1.00x | 33.3 ns | 0 |
| WireForge SPI, simultaneous 12.8 µs pause | 60 MHz | 128 B | 66,306 | 3.706 | 2.31x | 33.3 ns | 0 |
| WireForge SPI, staggered 12.8 µs pause | 60 MHz | 128 B | 65,914 | 3.728 | 2.32x | 33.3 ns | 0 |
| WireForge SPI, extreme 25.6 µs pause | 60 MHz | 128 B | 106,612 | 2.305 | - | 33.3 ns | 0 |
| WireForge 4-bit QSPI, continuous | 60 MHz | 128 B | 16,390 | 14.995 | - | 33.3 ns | 0 |

At 60 MHz (30 MHz SCLK), both WireForge and PIO run at full wire speed (3.750 MB/s per direction) when the host never pauses. Under 12.8 µs host pauses, the 16-byte PIO FIFO starves and drops to about 1.6 MB/s, while the 128-byte ring holds 3.706 to 3.728 MB/s.

The advantage comes from buffer depth, not the core. A hypothetical 128-byte-per-direction PIO model on the same schedule reaches 3.750 MB/s (simultaneous) and 3.731 MB/s (staggered), matching or beating WireForge. On a real RP2040, system DMA feeds the 16-byte PIO FIFO; a standalone Tiny Tapeout chip has no DMA controller, so on-chip buffer depth sets how long a host stall it can ride out.

The script also runs the same workloads at 100 MHz for reference (6.25 MB/s SPI, 25.0 MB/s QSPI). 100 MHz is above the slow-corner reg-to-reg limit (63.8 MHz) and the Tiny Tapeout pad ceiling, so those rows are simulation-only and get no PIO ratio.

## Verification and formal proofs

The RTL verification suite (`make verify`, 15/15 passing in [test/verification_results.json](test/verification_results.json)) and the Tiny Tapeout pin-only `cocotb` suite (`cd test && make`, 4/4 passing; the CI gate-level run covers the same file) test protocols against independent peers timed in real nanoseconds at the 60 MHz signoff clock. Every simulation has a watchdog, and every check fails if it observed nothing.

| Protocol or subsystem | Instrs (/48) | Reflex (/16) | Verified scope at 60 MHz |
| --- | ---: | ---: | --- |
| SPI modes 0-3 and `dup_delay` | 2 | 0 | 30 MHz SCLK (`f_clk / 2`), no bubbles, all 4 modes; `cfg_dup_delay=1` passes 16/16 with 20 ns external round trip, `dup_delay=0` fails 16/16 |
| 4-bit Quad-SPI controller | 3 | 0 | 30 MHz SCLK, 15.0 MB/s measured |
| UART TX + RX | 10 / 9 | 0 | 10 Mbaud; TX edges on the 100 ns grid, RX from an asynchronous sender at nominal and ±2% (tolerance measured at 96 to 104 ns bit times) |
| I2C open-drain controller | 27 | 0 | 400 kHz and 1 MHz against UM10204 minimums, target clock stretching, ACK and NACK |
| USB Full-Speed packet RX (digital layer) | 10 | 16 | 12 Mb/s, 33/33 cases across ±2500 ppm and 11 start phases with 2-FF syncs on, `K=6` unstuffing and CRC-16 |
| 10BASE-T Manchester RX (digital layer) | 15 | 16 | 10 Mb/s concurrent with USB FS; 512 B frames at ±100 ppm with ±8 ns jitter; 1-bit FCS fault rejected |
| ISO 11898 CAN 2.0A TX | 21 | 0 | 1 Mb/s, `K=5` stuffing (max run 5), CRC-15, every edge on the bit grid, 3 adversarial payloads |
| Zero-copy UART to SPI bridge | 9 + 2 | 0 | 10 Mbaud UART in, 30 MHz SPI out, 0 host bytes |
| Stateful quadrature decoder | 1 | 16 | 1 pair per clock (60 M pairs/s), idle and illegal steps filtered |
| Trigger and hard-stop | - | - | Latency at 16 arrival phases: sync ≤ 1 clock, dual-edge ≤ 1.5 clocks, 2-FF ≤ 2 clocks; `ui_in[7]` forces `uio_oe = 0` in 0 clocks |
| RP2350 `slow_host_mode` and telemetry | - | - | Asynchronous 150 ns host strobes; sticky `tx_underrun`, `rx_overrun`, `err_clear`; `host/rp2350_driver.py` run unmodified in cocotb against the RTL |
| 12-mode constrained-random ring stress | - | - | Bit-exact across all 12 ring and slot modes, every mode required to move data and hit the skid buffer |
| SAE J2716 SENT TX | 22 | 0 | 3 µs tick; sync exactly 56 ticks, each nibble exactly 12+n ticks, low pulses exactly 5 ticks |

Formal verification (`make formal`, SymbiYosys + Bitwuzla, [formal/formal_results.json](formal/formal_results.json)) runs three checks.

1. Unbounded k-induction on `wf_ring_fabric` across all 12 legal `(ring_mode, lane0_slot_mode, lane1_slot_mode)` configurations proves pointer and occupancy bounds, no writes to full rings, no skid-buffer overwrites, universal `anyconst` byte preservation across bank arbitration, skid buffering, and all four FWFT head prefetches, cycle-exact equivalence of `a_tx_avail_q` and `b_tx_avail_q`, and the `almost_full` two-slot lookahead invariant.
2. Unbounded k-induction on `tt_um_joshua_wireforge` against unconstrained symbolic (`anyseq`) submodules proves that `!rst_n`, `!ena`, `ui_in[7]`, or `stop_sync[1]` forces `uio_oe`, `uio_out`, and `uo_out` to zero, and that active trigger mode never drives `uio[3]`.
3. A negative mutation control removes the hard-stop tri-state guard and confirms the solver immediately finds a counterexample.

The ring proof assumes the host never issues a `CMD_PUSH` and a host TX nibble on the same clock. See the erratum below.

## Known errata (`rtl-freeze-v1`)

- **Host byte lost when a `CMD_PUSH` lands on a half-written host byte.** If the host has sent the first nibble of a TX byte, issues a `CMD_PUSH` (op 5), and sends the second nibble on the clock right after the commit, the ring stores only the `CMD_PUSH` byte. The host byte is dropped while `host_tx_ready` stays high. Host rule: never issue `CMD_PUSH` with a half byte pending, and wait at least 2 clocks after a commit before streaming. `host/rp2350_driver.py` already follows this rule.
- **`slow_host_mode` strobes are single-cycle edges.** If `host_tx_ready` is low on the exact clock where a TX strobe edge arrives, that nibble is dropped. A host should poll `uo_out[4]` before each nibble, as `host/rp2350_driver.py` does, and avoid sending while the ring is nearly full.
- **10BASE-T receive margin.** At 60 MHz each 50 ns half-bit is 3 clocks, leaving about 16.7 ns of sampling margin per side. The receiver tolerates ±8 ns of edge jitter in simulation, not ±12 ns.

## How WireForge compares to other approaches

| Architecture | Post-silicon flexibility | Wire-speed framing (NRZI, Manchester, stuffing, CRC) | On-chip buffering and bridging | Area and reconfiguration in 1.2 mm² 130 nm |
| --- | --- | --- | --- | --- |
| WireForge (`rtl-freeze-v1`) | High (0 hardcoded protocol FSMs; 3 bidirectional protocols added after freeze) | Single-cycle `REFLEX` table, generic 5-32b CRC, `K`-bit stuffer, edge-lock CDR | Shared 128 B 4-bank FWFT ring, zero-copy `PEC0 <-> PEC1` bridging | 50.2% util, 60 MHz signoff (62.9 MHz slow-corner limit), ~1-5 µs nibble reload |
| RP2040 / RP2350 PIO | High (32 instructions shared across 4 SMs) | No reflex LUT, CRC, or bit-stuffer; USB CRC/unstuffing and Ethernet CRC spill to CPU or exceed 32 instrs | Isolated 16 B FIFO per SM (relies on external 32-bit MCU DMA) | Fast over MCU bus, depends on MCU + DMA ecosystem |
| Hardcoded multi-protocol ASIC | Low (fixed to protocols chosen before tape-out) | Optimal only for baked-in protocols | Fixed per-block FIFOs | Smallest for fixed set, cannot run Joybus, SWD, SENT, or custom fuzzers |
| Soft-core CPU (RV32I) + GPIO | Full software flexibility | 8-20 cycles/bit bit-banging caps out around 3-5 MHz with branch jitter | Small FF RAM (~256-512 B) without external SPI RAM | High area per lane, non-deterministic edge timing |
| 130 nm embedded FPGA | Arbitrary logic | Fits only a few hundred LUTs in 1.2 mm² of 130 nm CMOS | Little room left for buffering after LUT routing | Lower clock speed, tens of thousands of bitstream cycles to reload |

## Limits and design boundaries

Every Tiny Tapeout and PIO-class protocol emulator works inside three physical and architectural constraints.

### 1. Wire layer vs. control plane (48 instructions per core)

Upper-layer stacks like full USB enumeration or TCP/IP belong on a host MCU (such as the Tiny Tapeout RP2350 board), not inside a 1.2 mm² 130 nm ASIC with no flash or SRAM. RP2040 PIO (`Pico-PIO-USB`), commercial USB SIEs, Ethernet MACs, and FPGA SmartNICs all make the same split.

Compared to PIO's 32 instructions shared across 4 state machines, WireForge provides **48 dedicated instructions per core (96 total)** with inline `REFLEX`, `DUPLEX`, CRC, and bit-stuffing. Complex bidirectional wire layers like I2C target with clock stretching (29 instructions), ARM SWD host (28 instructions), and USB LS `DATA0` to `ACK` responder (33 instructions) fit with room to spare. Multi-phase protocols can also use 1-clock hitless role morphing between `PEC0` and `PEC1`, or reload an idle core in a few microseconds.

### 2. Digital 1.2 V CMOS pins (no on-chip analog PHY)

Tiny Tapeout tiles only expose 1.2 V digital CMOS I/O pads, with no 3.3 V USB pull-ups, differential analog drivers, or Ethernet magnetics. WireForge handles the digital line-coding, bit-stuffing, CDR, framing, CRC, and turnaround layers. Connecting to physical USB or 10BASE-T cabling requires an external transceiver or magnetics, and level shifting where needed.

For board and pad delay on high-speed synchronous buses, `cfg_dup_delay` lets 30 MHz full-duplex SPI tolerate 20 ns of external round-trip delay.

### 3. 4-bit host interface bandwidth

Tiny Tapeout allocates 8 dedicated input pins and 8 dedicated output pins per project, which limits host streaming bandwidth compared to an internal 32-bit SoC bus.

Zero-copy core-to-core bridging avoids the host port entirely for protocol translation, the 128-byte ring absorbs microsecond-scale host stalls, and `slow_host_mode` lets a standard RP2350 demo board configure and stream into the chip while the core runs at 60 MHz.

## Tooling and AI disclosure

I used AI coding and review assistants (Antigravity and Claude Code) during RTL iteration, adversarial verification, timing closure analysis, and documentation editing. All RTL simulations, formal proofs, post-freeze tests, synthesis runs, and Tiny Tapeout IHP `SG13CMOS5L` GDS, precheck, and gate-level runs were executed directly with open-source EDA tools (`iverilog`, `verilator`, `cocotb`, `yosys`, `sby`, `bitwuzla`, OpenROAD, OpenSTA, Magic, KLayout, and Netgen).

## Reproducing the results

```sh
make stats       # Assemble protocol catalog images and print IMEM/reload stats
make cocotb      # Run Tiny Tapeout pin-only cocotb suite (RTL and CI gate-level netlist)
make verify      # Run all 15 protocol, CDC, RP2350, telemetry, and ring tests
make demos       # Run all 4 autonomous ASIC-only demos (0 host CPU bytes)
make postfreeze  # Assert git diff rtl-freeze-v1 -- src/ is empty and run 3 post-freeze protocols
make bench       # Run 4,096-byte streaming benchmarks (live RP2040 PIO baseline needs node)
make formal      # Run SymbiYosys 12-mode unbounded k-induction proofs and mutation control
make synth       # Synthesize locally to IHP SG13CMOS5L slow and typical Liberty (needs PDK_ROOT)
```

Tools come from `PATH`, or from `OSS_CAD_BIN` if set. The cocotb makefiles cannot handle a checkout path that contains spaces.

For full microarchitecture diagrams and the 20-bit ISA reference, see [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).
