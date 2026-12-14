# WireForge — Unified Dual-Core Programmable Protocol Emulator ASIC

**Author:** Joshua Okolo  
**Target Silicon:** Tiny Tapeout `8×4` tiles (`1724.16 × 710.64 µm` = `1.225 mm²`), IHP 130 nm `SG13CMOS5L` (`tt_um_joshua_wireforge`)  
**RTL Freeze Tag:** [`rtl-freeze-v1`](https://github.com/numinousmuses/wireforge-asic/releases/tag/rtl-freeze-v1) (`03ac08c`) — **60 MHz (`16.6 ns`) Multi-Corner Signoff PASS (`gds` ✅ | `precheck` ✅ | `gl_test` ✅ | `test` ✅ | `docs` ✅)**  
**Competition:** [Jane Street Programmable Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) (Jan 18, 2027)  
**License:** Apache-2.0 ([LICENSE](LICENSE))

![WireForge IHP SG13CMOS5L 8x4 Routed GDS Layout](docs/gds_layout.png)

---

## Tape-Out Signoff Summary (`rtl-freeze-v1`, Commit `03ac08c`, CI Run `49068715388`)

| Metric | Signed-Off Silicon Result (Post-RCX OpenSTA / KLayout / Magic / Netgen) |
|---|---|
| **IHP `SG13CMOS5L` Full GDS Build (`gds`)** | **PASS** — `1,225,260 µm²` die (`50.24%` active stdcell util, `37,723` cells, `4,206` FFs, `1.90 m` wirelength) |
| **Tiny Tapeout Foundry Precheck (`precheck`)** | **10/10 PASS** — KLayout `SG13CMOS5L` DRC, pin label, zero area, pin, boundary, layer, cell name, analog pin, Verilog syntax |
| **Post-PnR Gate-Level Simulation (`gl_test`)** | **3/3 PASS** — pins-only `cocotb` on routed `SG13CMOS5L` netlist (SPI Mode 0, RP2350 slow-host mode, sticky telemetry, async hard-stop, 0 X-leakage) |
| **Slow Corner (`1.08 V, 125 °C`) Setup** | **`+0.710 ns`** full-chip (**`62.9 MHz`**), **`+0.930 ns`** reg-to-reg (**`63.8 MHz`**), **0 violations** |
| **Typical Corner (`1.20 V, 25 °C`) Setup** | **`+4.905 ns`** full-chip (**`85.5 MHz`**), **`+7.512 ns`** reg-to-reg (**`110.0 MHz`**), **0 violations** |
| **Fast Corner (`1.32 V, -40 °C`) Hold / Setup** | Hold **`+0.098 ns`** (**0 hold violations**); Setup **`+7.675 ns`** reg-to-reg (**`112.0 MHz`**) |
| **DRC / LVS / Cap / Slew / IR / Power** | **0** Routing DRC, **0** Magic DRC, **0** LVS errors, **0** Max Cap, **0** PDK Max Slew (`1.679 ns` worst vs `2.507 ns` limit), **0** PDN violations (`0.343 mV` worst IR drop), **`21.46 mW`** @ 60 MHz (`41.4 µW` leakage) |
| **Verilator `-Wall` Lint** | **0 warnings** |

*(Full machine-readable signoff snapshot: [synth/signoff_metrics_rtl_freeze_v1.json](synth/signoff_metrics_rtl_freeze_v1.json). Note: the optional `viewer` Pages deploy job returns 404 solely because GitHub Pages is disabled on private repos.)*

---

## Why WireForge?

Most programmable protocol ASICs fall into one of two traps:
1. **Pure software-style bit-banging** (too slow for wire-speed SPI, 10BASE-T Manchester, or 12 Mbps USB NRZI + bit-unstuffing, and stalls under host jitter), or
2. **Hardcoded protocol islands** (bolting fixed USB/Ethernet/SPI FSMs next to a small GPIO lane — limiting post-fabrication flexibility).

**WireForge combines two programmable timing engines with protocol-aware generic datapath sidecars and a unified 128-byte FWFT 4-bank ring (`50.24%` post-route active util on 8×4 IHP `SG13CMOS5L`):**

- **Two Symmetric Protocol Execution Cores (`PEC0`, `PEC1`)** — 48×20-bit single-cycle ISA with parallel sequential/jump zero-latency instruction prefetch, inline `side_set`, inline `delay`, hardware loop counters (`X`, `Y`), `OSR`/`ISR` auto-shift, open-drain `oe` control, a 2-instruction **`DUPLEX`** opcode (`1/2/4`-bit simultaneous launch+sample with optional `+1`-cycle pipelined MISO capture `cfg_dup_delay` and automatic ISR/CRC hazard interlock for >20 ns board round-trips), and sticky hardware telemetry (`stuff_err`, `reflex_err`, `rx_overrun`, `tx_underrun`).
- **16×12-bit Direct Reflex Table per core (`REFLEX`)** — 1-cycle stateful symbol decoder evaluated in parallel with instruction decode (decodes NRZI + SE0/EOP, Manchester + coding violations, quadrature Gray transitions, or custom 4-state line codes purely in firmware).
- **Generic Protocol-Aware Sidecar per core** — runtime-configurable CRC (`5/8/15/16/32`-bit, LSB/MSB), configurable bit-stuffer/unstuffer (`K=6` USB ones-stuffing and `K=5` ISO 11898 CAN opposite-polarity stuffing), and an edge-realigned digital bit timer (CDR).
- **Unified 128-Byte 4-Bank FWFT Ownership-Transfer Ring (`wf_ring_fabric`)** — physically mapped as `bank = {slot[6], slot[0]}` (4 banks × 32B) with First-Word Fall-Through (FWFT) registered head prefetches, cycle-exact registered `tx_avail` flags, `almost_full` 1-byte/clock back-to-back streaming lookahead, and a 1-byte write skid buffer + read forwarding. Supports **Unified 128B**, **Split 64B+64B**, and **Zero-Copy Hardware Bridging (`PEC0 ↔ PEC1`)** with zero host CPU in the loop.
- **Dual-Mode 4-Bit Nibble Host & Command Port (`wf_cfg_port` + `host/rp2350_driver.py`)** — 1-cycle pipelined 9-clock/command synchronous loader **plus** a unified 2-FF phase-aligned `slow_host_mode` so a Tiny Tapeout RP2350 demo board (MicroPython/PIO) can configure and stream live while WireForge runs at 60 MHz.
- **Immediate Async Pin Safety (`ui_in[7]`)** — combinational `uio_oe` kill-switch forces all bidirectional pins high-Z in 0 clocks while a 2-FF synchronized release gates clocked state cleanly.

---

## Post-Silicon-Freeze Proof (`make postfreeze`, 0 Bytes Changed in `src/`)

To prove genuine post-fabrication programmability rather than hardcoded protocol islands, commit `03ac08c` was immutably tagged as **`rtl-freeze-v1`** after full GDS + Precheck + GL-Test signoff. **All three bidirectional turnaround protocols below were authored strictly in firmware AFTER `rtl-freeze-v1` with `git diff rtl-freeze-v1 -- src/` verified at 0 bytes** ([firmware/post_freeze_protocols.py](firmware/post_freeze_protocols.py), [test/test_post_freeze.py](test/test_post_freeze.py), [test/post_freeze_results.json](test/post_freeze_results.json)):

| Post-Freeze Protocol (0 RTL Changes) | Instrs (/48) | Verified Bidirectional Turnaround Behavior |
|---|---:|---|
| **Open-Drain I²C Target Responder** | 29 | Detects `START`, hardware-matches 7-bit addr `0x52`, **actively clock-stretches SCL low** (32+ clocks), drives `ACK=0`, captures data `0x6D`, and **NACKs (`1`)** wrong address `0x33` |
| **ARM CoreSight SWD Bidirectional Host** | 27 | Shifts 8-bit LSB-first request `0xA5`, executes live **`CFG_DYN` `TX_ONLY → RX_ONLY`** ring switch + single-wire `SWDIO` turnaround (`TRN`), reads 3-bit `ACK=OK (3'b001)` + 32-bit Cortex-M4 `IDCODE = 0x2BA01477` + parity |
| **USB 2.0 Low-Speed Bidirectional `DATA0 → ACK` Responder** | 31 | Listens Hi-Z, decodes NRZI + `K=6` unstuff + hardware CRC-16 (`0xB001`), waits turnaround, and transmits bit-exact 19-symbol NRZI `SYNC(0x80) + ACK(0xD2) + SE0 + J` iff CRC passes — stays **100% silent (0 clocks driven)** on 1-bit corruption |

---

## Verified Protocols & Honest Electrical Boundaries

> **Physical-Layer (PHY) Scope:** Tiny Tapeout tiles expose **1.2 V digital CMOS pads** with no analog pads, no 3.3 V USB pull-ups, and no Ethernet magnetics. WireForge implements the **digital MAC / line-coding / bit-stuffing / framing / CRC layers** on logic pins; physical USB (3.3 V differential + 1.5 kΩ pull-up) and 10BASE-T Ethernet (differential driver + magnetics) require external transceiver/PHY hardware.
>
> **High-Latency Board I/O (`cfg_dup_delay`):** At **60 MHz** (`30 MHz` SPI SCLK), standard `DUPLEX` passes up to 16 ns external round-trip delay; enabling `cfg_dup_delay = 1` pipelines MISO capture by +1 clock with automatic ISR/CRC hazard interlocks, verified **16/16 bit-exact across 20 ns round-trip board/pad delay** (with negative control proving `dup_delay = 0` fails 16/16 at 20 ns).

### Full Verification Suite (`make verify` — 15/15 PASS, `make cocotb` — 3/3 PASS)

| Protocol / Capability | Instrs (/48) | Reflex (/16) | Verified Scope & Measured Evidence |
|---|---:|---:|---|
| **USB Full-Speed Packet RX (Digital Layer)** | 11 | 16 | **33/33 unlocked-peer cases PASS** at **60 MHz (`±2500 ppm` drift, 2-FF syncs ON)** with true `12.000 Mbps` peer (`0xFF` K=6 bit-unstuffing + CRC-16 `0xB001`) |
| **10BASE-T Manchester Frame RX (Digital Layer)** | 14 | 16 | Decodes SFD `0xD5` + payload + IEEE 802.3 CRC-32 (`0xDEBB20E3`) + rejects 1-bit CRC faults concurrently alongside USB FS |
| **ISO 11898 CAN 2.0A Bit-Stuffed + CRC-15 TX** | 21 | 0 | Verified bit-for-bit (`0` mismatches, max run ≤ 5) on 3 adversarial payloads with full 15-bit MSB-first CRC-15 |
| **SPI Modes 0–3 + `dup_delay` (30 MHz + 20 ns RT)** | 2 | 0 | Full-duplex `f_clk/2` across all 4 modes; `cfg_dup_delay=1` passes 16/16 at 30 MHz + 20 ns RT; verified on post-PnR gate-level netlist (`gl_test`) |
| **4-Bit Quad-SPI (QSPI) Controller** | 3 | 0 | 4-bit `f_clk/2` TX stream (`15.0 MB/s` @ 60 MHz, `25.0 MB/s` @ 100 MHz sim-only), 32B & 4,096B exact |
| **Concurrent UART TX + RX** | 10 / 8 | 0 | Simultaneous PEC0 TX → PEC1 RX (`10 Mbaud`) bit-exact |
| **I²C Open-Drain Controller + Target Stretching** | 27 | 0 | Open-drain START, 120-clk target SCL clock stretching, ACK=0, STOP exact |
| **Zero-Copy UART → SPI Hardware Bridge** | 8 + 2 | 0 | PEC0 UART RX → Ring A → PEC1 SPI TX, **0 host bytes** |
| **Stateful Quadrature Decoder** | 1 | 16 | 1 pair/clock synchronous, filters idle & illegal double-edges |
| **RP2350 Slow-Host Mode + Sticky Telemetry** | — | — | Multi-cycle async strobes (`slow_host_mode=1`, `host/rp2350_driver.py`) + sticky `tx_underrun`/`rx_overrun`/`err_clear` verified on RTL & gate-level netlist |
| **12-Mode Constrained-Random FWFT Ring + Skid** | — | — | **2,212 bytes bit-exact** across all 12 ring/slot modes (`11` skid collisions absorbed) |
| **Multi-Mode Trigger + Hard-Stop Safety** | — | — | `ui_in[7]` forces `uio_oe = 0` in 0 clocks; `wf_trigger` sync & dual-edge modes verified |
| **SAE J2716 SENT TX** | 17 | 0 | Variable pulse-width sync (56 ticks) + 6 data nibbles exact |

---

## Autonomous ASIC-Only Showcase Demos (`make demos` — 4/4 PASS)

All four demos run **100% on WireForge RTL via external pins only (0 host CPU bytes during the live phase)** ([demos/run_demos.py](demos/run_demos.py), [demos/demo_results.json](demos/demo_results.json)):

| Demo | Core 0 (`PEC0`) | Core 1 (`PEC1`) | Verified Outcome |
|---|---|---|---|
| **1. Protocol Translator in a Box** | WS2812B 800 kHz RGB LED driver (`9` instrs) | 10BASE-T Manchester RX + 14B header strip + CRC-32 (`17` instrs) | **PASS** — 14B header stripped, `CRC32=OK`, 3 RGB LEDs exact, `T0H=400 ns` / `T1H=800 ns`, **0 host bytes** |
| **2. Nintendo GameCube/N64 Joybus Bridge** | Open-drain 250 kbps asymmetric Joybus poll `0x01` + 4B RX (`18` instrs) | UART TX (`10` instrs) | **PASS** — Joybus `1 µs / 3 µs` pulses decoded `[90 30 40 E0]` and zero-copy bridged to UART, **0 host bytes** |
| **3. ASIC-to-ASIC Wire-Speed Fuzzer** | Continuous Manchester RX + CRC-32 + Violation Detector (`12` instrs) | Programmable Manchester TX + Fault/Glitch Injector (`43` instrs) | **PASS (4/4)** — `Clean(0x90)` → `CRC_Fault(0x10)` → `Manch_Glitch(0x50)` → `Recovery(0x90)` |
| **4. Hitless Live Role Morphing** | Passive UART sniffer (`oe=0`) watching for `0xA5` (`12` instrs) | Pre-loaded active UART responder `[CA FE]` (`20` instrs) | **PASS** — Sniffed `[11 22 A5]`, triggered `EVENT[3]`, atomic 1-clock handoff, 0 contention, active reply `[CA FE]` |

---

## 4,096-Byte Streaming Benchmarks (`make bench` — 8/8 PASS, 0 Errors)

Comparing WireForge's 128-byte unified ownership ring against an instruction-level `rp2040js-1.4.3` PIO state-machine model at **60 MHz core / 30 MHz SPI Mode 0** (4,096 fresh TX + 4,096 fresh RX bytes, 0 errors):

| Scenario (60 MHz Core / 30 MHz SPI) | Buffer Depth | Cycles | Per-Dir MB/s | Errors | Takeaway |
|---|---:|---:|---:|---:|---|
| PIO Model — Continuous host | 16 B | 65,536 | 3.750 | 0 | Baseline wire speed |
| **WireForge — Continuous host** | **128 B** | **65,542** | **3.750** | **0** | Full wire-rate tie |
| PIO Model — Simul 12.8 µs host pause | 16 B | 153,218 | 1.604 | 0 | 16B FIFO starves during 12.8 µs pause |
| **WireForge — Simul 12.8 µs host pause** | **128 B** | **66,306** | **3.706** | **0** | **128B on-chip ring rides out 12.8 µs outage (2.31× vs 16B FIFO)** |
| **WireForge — Staggered 12.8 µs host pause** | **128 B** | **65,914** | **3.728** | **0** | **2.32× vs 16B PIO FIFO** (equal-depth 128B PIO parity: `3.731 MB/s`) |

---

## Formal Verification (`make formal` — 3/3 PASS, SymbiYosys + Bitwuzla)

1. **Unbounded $k$-Induction on `wf_ring_fabric` (ALL 12 Mode Combinations + Universal `anyconst` Byte Integrity):** PASS (15s) — mathematically proves across **all 12 legal `(ring_mode, lane0_slot_mode, lane1_slot_mode)` modes** that:
   - Pointer/occupancy invariants (`0 <= occ <= cap`, `tx_wait + inflight + rx_wait == total`, exact `full`, no writes to full rings, no skid overwrites),
   - **Universal `anyconst` data-path byte integrity & FWFT equivalence** (an arbitrary byte written to any symbolic slot `f_track_addr` is preserved bit-for-bit across bank arbitration, skid buffering, and all 4 FWFT head prefetches `a_issue_q`, `a_reclaim_q`, `b_issue_q`, `b_reclaim_q`),
   - **Cycle-exact equivalence of registered `a_tx_avail_q`/`b_tx_avail_q`** with combinational pointer inequality, and
   - **`almost_full` lookahead invariant** ($\ge 2$ RX slots guaranteed whenever `ready && !almost_full`, proving registered `ring_rx_push` streams 1 byte/clock without drops).
2. **Unbounded $k$-Induction on `tt_um_joshua_wireforge` Pin Safety:** PASS — proves against unconstrained symbolic (`anyseq`) submodules that `!safe` (`!rst_n || !ena || ui_in[7] || stop_sync[1]`) forces `uio_oe == 0`, `uio_out == 0`, `uo_out == 0`, and that active trigger mode never drives `uio[3]` while driving `uio[4]`.
3. **Negative Mutation Control:** PASS — removing the `!safe` tri-state guard triggers an immediate BMC counterexample.

---

## Architectural Comparison vs. Existing Alternatives

Within a Tiny Tapeout `8×4` envelope (`1.225 mm²` in 130 nm `SG13CMOS5L`, 8 bidirectional pins, no on-chip DMA controller), WireForge targets the intersection of cycle-exact timing, wire-speed line-coding/framing, and post-silicon flexibility:

| Architecture | Post-Silicon Flexibility | Wire-Speed Line Coding & Framing (NRZI, Manchester, Stuffing, CRC) | On-Chip Buffering & Autonomous Bridging | Reconfig Time / Area Efficiency |
|---|---|---|---|---|
| **WireForge (`rtl-freeze-v1`)** | **High** — 0 hardcoded protocol FSMs; 3 new bidirectional protocols added after tape-out freeze | **Single-cycle in hardware** — `REFLEX` 16×12 table + generic CRC (5–32b) + `K`-bit stuffer + edge-lock CDR | **128 B 4-bank FWFT ring** — zero-copy `PEC0 ↔ PEC1` bridging (0 host CPU) + 2.31× jitter resilience vs 16 B FIFO | **~1–5 µs** (4-bit nibble loader); **50.2% util** @ 62.9 MHz slow / 110 MHz typ |
| **RP2040 / RP2350 PIO** | High (32 shared instructions across 4 SMs) | **No REFLEX, CRC, or bit-stuffer** — USB unstuffing/CRC-16, CAN CRC-15, and 10BASE-T CRC-32 spill onto host CPU or exceed 32 instrs | Isolated **16 B** FIFO per SM (depends on external 32-bit DMA on MCU; no zero-copy SM-to-SM ring) | Fast (MCU bus), but relies on host CPU + DMA ecosystem |
| **Hardcoded Multi-Protocol ASIC** | **Low** — locked to protocols baked in pre-tapeout | Optimal only for pre-chosen protocols | Fixed per-block FIFOs | Smallest for fixed set, but cannot emulate unseen protocols (Joybus, SWD, SENT, custom fuzzers) |
| **Soft-Core CPU (RV32I) + GPIO** | Full C/asm flexibility | **Too slow / jittery** — 8–20 clks/bit bit-banging caps out at ~3–5 MHz; cannot meet 12 Mbps USB FS or 30 MHz SPI | Limited by FF RAM (~256–512 B) unless external SPI RAM attached | High area per lane; non-deterministic branch timing |
| **130 nm Embedded FPGA (eFPGA)** | Arbitrary digital logic | Fits only a few hundred LUTs in `1.2 mm²` 130 nm CMOS — cannot fit dual protocol engines + 128 B ring + CRC/CDR | Minimal after LUT/routing overhead | Slow clock & tens of thousands of bitstream clocks to reconfigure |

---

## Design Boundaries & How WireForge Handles Them

Every Tiny Tapeout and PIO-class protocol emulator shares a set of physical and architectural boundaries. WireForge is explicit about these limits—and specifically engineered to push past the bottlenecks that restrict comparable approaches:

1. **Wire-Layer vs. Control-Plane Split (`48` Instructions per Core):**
   - *The shared boundary:* Deep upper-layer control planes (full USB enumeration/descriptor stacks, full TCP/IP) belong on a host MCU (e.g., the Tiny Tapeout RP2350 board), not inside a `1.2 mm²` 130 nm ASIC with no flash/SRAM. RP2040/RP2350 PIO (`Pico-PIO-USB`), commercial USB SIEs, Ethernet MACs, and production FPGA SmartNICs all use this exact split.
   - *Why WireForge goes further:* PIO provides **32 instructions shared across 4 state machines** with no CRC, stuffer, or stateful symbol LUT. WireForge gives **48 dedicated instructions per core (`96` total)** with far higher semantic density (`REFLEX`, `DUPLEX`, CRC, stuffing, and CDR execute inline), so complex bidirectional protocols fit comfortably (**I²C Target w/ stretch: 29 instrs**, **ARM SWD Host: 27 instrs**, **USB LS `DATA0 → ACK` Responder: 31 instrs**). For multi-phase protocols, **1-clock hitless role morphing (`hitless_arm` + `EVENT[3]`)** swaps `PEC0`/`PEC1` atomically on a frame boundary, and the 4-bit nibble loader reprograms an idle core in ~1–5 µs.
2. **Digital CMOS PHY Boundary (Tiny Tapeout Platform Constraint):**
   - *The shared boundary:* Every digital Tiny Tapeout tile exposes 1.2 V CMOS I/O pads with no analog transceivers, 3.3 V USB pull-ups, or Ethernet isolation magnetics.
   - *How WireForge mitigates board-level I/O delay:* WireForge implements the complete digital line-coding, bit-stuffing, CDR, framing, CRC, and turnaround layers, and adds **`cfg_dup_delay`** (+1-cycle pipelined MISO capture with automatic ISR/CRC hazard interlocks) to close 30 MHz full-duplex SPI across **20 ns** of external pad/level-shifter/board round-trip delay.
3. **4-Bit Host Interface Bandwidth (Tiny Tapeout Pin Budget):**
   - *The shared boundary:* With 8 dedicated `ui_in` and 8 `uo_out` pins on Tiny Tapeout, host-to-ASIC streaming is naturally pin-limited compared to an internal 32-bit SoC bus.
   - *How WireForge bypasses it:* Both **zero-copy core-to-core hardware bridging** (`PEC0 ↔ PEC1` through the 128 B ring with **0 host bytes**, demonstrated on 10BASE-T → WS2812B, Joybus → UART, and UART → SPI) and the **128 B on-chip ownership ring** (absorbing `12.8 µs` host pauses without stalling the wire) decouple wire-rate operation from host-port bottlenecks, while **`slow_host_mode`** lets a real RP2350 MicroPython/PIO controller drive the chip cleanly at 60 MHz.

---

## AI-Tool Usage Disclosure
AI coding and adversarial-auditing assistants (Antigravity + Claude Code) were used during RTL iteration, multi-round adversarial verification & formal auditing, timing closure analysis, and documentation review. Every simulation, formal proof, post-freeze test, and Tiny Tapeout IHP `SG13CMOS5L` GDS/precheck/gate-level signoff run was executed and verified directly with open-source EDA tools (`iverilog`, `verilator`, `cocotb`, `yosys`, `sby`/`bitwuzla`, OpenROAD, OpenSTA, Magic, KLayout, Netgen).

---

## Quick Reproduction

```sh
make stats       # Assemble protocol catalog images and print IMEM/reload stats
make cocotb      # Run Tiny Tapeout pin-only cocotb suite (RTL & CI gate-level netlist)
make verify      # Run all 15 end-to-end protocol, CDC, RP2350, telemetry & ring tests
make demos       # Run all 4 autonomous ASIC-only showcase demos (0 host CPU)
make postfreeze  # Assert git diff rtl-freeze-v1 -- src/ == 0 and run 3 post-freeze bidirectional protocols
make bench       # Run 4,096-byte benchmarks
make formal      # Run SymbiYosys ALL-12-MODE unbounded k-induction proofs + mutation control
make synth       # Synthesize locally to IHP SG13CMOS5L slow & typical Liberty
```
