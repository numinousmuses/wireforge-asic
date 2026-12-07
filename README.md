# WireForge — Unified Dual-Core Programmable Protocol Emulator ASIC

**Author:** Joshua Okolo  
**Target:** Tiny Tapeout `8×4` tiles (`1724.16 × 710.64 µm` = `1,225,257 µm²`), IHP 130 nm `SG13CMOS5L` (`tt_um_joshua_wireforge`, **60 MHz** target)  
**Competition:** [Jane Street Programmable Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/) (Jan 18, 2027)  
**License:** Apache-2.0 ([LICENSE](LICENSE))

---

## Why WireForge?

Most programmable protocol ASICs fall into one of two traps:
1. **Pure software-style bit-banging** (too slow for wire-speed SPI, 10BASE-T Manchester, or 12 Mbps USB NRZI + bit-unstuffing, and stalls under host jitter), or
2. **Hardcoded protocol islands** (bolting fixed USB/Ethernet/SPI FSMs next to a small GPIO lane — limiting post-fabrication flexibility).

**WireForge combines two programmable timing engines with protocol-aware generic datapath sidecars and a unified 128-byte banked ring in 4,061 flip-flops (~39.1% pre-route cell area of 8×4 CMOS5L tiles):**

- **Two Symmetric Protocol Execution Cores (`PEC0`, `PEC1`)** — 48×20-bit single-cycle ISA with inline `side_set`, inline `delay`, hardware loop counters (`X`, `Y`), `OSR`/`ISR` auto-shift, open-drain `oe` control, and a 2-instruction **`DUPLEX`** opcode (`1/2/4`-bit simultaneous launch+sample).
- **16×12-bit Direct Reflex Table per core (`REFLEX`)** — 1-cycle stateful symbol decoder evaluated in parallel with instruction decode (decodes NRZI + SE0/EOP, Manchester + coding violations, quadrature Gray transitions, or custom 4-state line codes purely in firmware).
- **Generic Protocol-Aware Sidecar per core** — runtime-configurable CRC (`5/8/15/16/32`-bit, LSB/MSB), configurable bit-stuffer/unstuffer (`K=6` USB ones-stuffing and `K=5` ISO 11898 CAN opposite-polarity stuffing), and an edge-realigned digital bit timer (CDR).
- **Unified 128-Byte 4-Bank Ownership-Transfer Ring (`wf_ring_fabric`)** — physically mapped as `bank = {slot[6], slot[0]}` (4 banks × 32B) with a 1-byte write skid buffer + read forwarding so Host TX and Wire RX avoid write-port stalls, and PEC0/PEC1 never collide in split/bridge modes. Supports **Unified 128B**, **Split 64B+64B**, and **Zero-Copy Hardware Bridging (`PEC0 ↔ PEC1`)** with zero host CPU in the loop.
- **4-Bit Nibble Command Loader (`wf_cfg_port`)** — 9–10 clocks per 32-bit command (critical on Tiny Tapeout because a deselected tile `ena=0` powers down and loses state; loads a complete SPI controller in ~50 clocks).
- **Immediate Async Pin Safety (`ui_in[7]`)** — combinational `uio_oe` kill-switch forces all bidirectional pins high-Z in 0 clocks while a 2-FF synchronized release gates clocked state cleanly.

---

## Verified Protocols & Honest Electrical Boundaries

> **Important Physical-Layer (PHY) Scope:** Tiny Tapeout tiles expose **1.2 V digital CMOS pads** with no analog pads, no 3.3 V USB pull-ups, and no Ethernet magnetics. WireForge implements the **digital MAC / line-coding / bit-stuffing / framing / CRC layers** on logic pins; physical USB (3.3 V differential + 1.5 kΩ pull-up) and 10BASE-T Ethernet (differential driver + magnetics) require external transceiver/PHY hardware.
>
> **I/O Timing Budget (60 MHz Platform Reality):** Tiny Tapeout confirms **60 MHz** (`16.67 ns` period, ~66 MHz max output estimate, ~10 ns pad round-trip estimate). At **60 MHz**, full-duplex `f_clk/2` SPI (`30 MHz` SCLK) passes bit-exact up to **16 ns** external round-trip delay (4 ns peer `t_co` + 12 ns pad/board) and fails at 18 ns; inserting 1 firmware delay cycle (`15 MHz` SCLK) adds a full extra 16.67 ns of I/O margin.

### Verified in Simulation Against Independent Peers (`make verify`, `make cocotb`)

| Protocol / Capability | Instrs (/48) | Reflex (/16) | Verified Scope & Measured Evidence |
|---|---:|---:|---|
| **USB Full-Speed Packet RX (Digital Layer)** | 11 | 16 | **66/66 unlocked-peer cases PASS** at **100, 60, and 50 MHz** with **2-FF pin synchronizers ON**, true `12.000 Mbps` peer (`±2500 ppm` drift, 6 phases, 12B & 60B packets with `0xFF` K=6 bit-unstuffing + CRC-16 `0xB001` check)! *(Receive-only; no TX/handshake/enumeration)* |
| **10BASE-T Manchester Frame RX (Digital Layer)** | 14 | 16 | Decodes SFD `0xD5` + payload + IEEE 802.3 CRC-32 (`0xDEBB20E3`) + rejects 1-bit CRC faults. Passes `18/18` at 100 MHz (`±100 ppm`, syncs ON) and `12/12` at 60 MHz (`0/+100 ppm`, syncs ON; `4/6` at `-100 ppm` at 3 samples/half-bit). *(Uses external carrier-valid pin)* |
| **ISO 11898 CAN Bit-Stuffed + CRC-15 TX** | 21 | 0 | Verified bit-for-bit (`0` mismatches, max run = `5`) against an ISO 11898 reference across `07 C0 55 AA` (50b), `00 00 00 00` (56b), and `A5 5A 3C C3` (48b) with full 15-bit MSB-first CRC-15! *(Data+CRC TX layer; no arbitration/ACK)* |
| **SPI Modes 0, 1, 2, 3 Controller** | 2 | 0 | Full-duplex `f_clk/2` (`30 MHz` @ 60 MHz core), 16B & 4,096B bit-exact; passes with up to 16 ns pad round-trip at 60 MHz; also verified via Tiny Tapeout `cocotb` pin-only harness (`test/test.py`) |
| **4-Bit Quad-SPI (QSPI) Controller** | 3 | 0 | 4-bit `f_clk/2` TX stream (`15.0 MB/s` @ 60 MHz, `25.0 MB/s` @ 100 MHz sim-only), 32B & 4,096B exact |
| **Concurrent UART TX + RX** | 10 / 8 | 0 | Simultaneous PEC0 TX → PEC1 RX (8B & 300B TX-only stress with `host_rx_ready` held high: `300/300` exact, `0` spurious RX-valid cycles) |
| **I²C Open-Drain Controller + Stretching** | 27 | 0 | Open-drain START, 1 address byte, 120-clk target SCL clock stretching, ACK sample, STOP *(single-byte address txn; no multi-byte data/read phase)* |
| **Zero-Copy UART → SPI Bridge** | 8 + 2 | 0 | PEC0 UART RX → Ring A → PEC1 SPI TX, **0 host bytes** |
| **Stateful Quadrature Decoder** | 1 | 16 | 1 pair/clock synchronous (`18` Gray symbols, filters idle & illegal double-edges) |
| **Multi-Mode Trigger + Hard-Stop** | — | — | `ui_in[7]` forces `uio_oe = 0` in 0 clocks; `wf_trigger` sync & dual-edge modes verified |
| **SAE J2716 SENT TX** | 17 | 0 | Variable pulse-width sync (56 ticks) + 6 data nibbles exact *(TX only; no status/CRC nibble)* |

*(Additional assembled catalog firmware in `firmware/wf_protocols.py` not yet covered by standalone peer suites: SPI Target modes 0–3, 1-Wire DS18B20 presence/TX, USB Low-Speed config variant.)*

---

## Autonomous ASIC-Only Showcase Demos (`make demos`)

All four demos run **100% on WireForge RTL via external pins only (0 host CPU bytes during the live phase)** ([demos/run_demos.py](demos/run_demos.py), [demos/demo_results.json](demos/demo_results.json)):

| Demo | Core 0 (`PEC0`) | Core 1 (`PEC1`) | Verified Outcome |
|---|---|---|---|
| **1. Protocol Translator in a Box** | WS2812B 800 kHz RGB LED driver (`9` instrs) | 10BASE-T Manchester RX + 14B header strip + CRC-32 (`17` instrs) | **PASS** — 14B header stripped, `CRC32=OK`, 3 RGB LEDs exact, `T0H=400 ns` / `T1H=800 ns`, **0 host bytes** |
| **2. Nintendo GameCube/N64 Joybus Bridge** | Open-drain 250 kbps asymmetric Joybus poll `0x01` + 4B RX (`18` instrs) | UART TX (`10` instrs) | **PASS** — Joybus `1 µs / 3 µs` pulses decoded `[90 30 40 E0]` and zero-copy bridged to UART, **0 host bytes** |
| **3. ASIC-to-ASIC Wire-Speed Fuzzer** | Continuous Manchester RX + CRC-32 + Violation Detector (`12` instrs) | Programmable Manchester TX + Fault/Glitch Injector (`43` instrs) | **PASS (4/4)** — `Clean(0x90)` → `CRC_Fault(0x10)` → `Manch_Glitch(0x50)` → `Recovery(0x90)` with live PEC1 reload |
| **4. Hitless Live Role Morphing** | Passive UART sniffer (`oe=0`) watching for `0xA5` (`12` instrs) | Pre-loaded active UART responder `[CA FE]` (`20` instrs) | **PASS** — Sniffed `[11 22 A5]`, triggered `EVENT[3]`, atomic 1-clock handoff, 0 contention, active reply `[CA FE]` |

---

## 4,096-Byte Streaming Benchmarks: On-Chip 128B Ownership Ring vs. 16B & 128B PIO FIFOs (`60 MHz`)

To evaluate on-chip host-jitter tolerance (on a 1 mm² Tiny Tapeout ASIC without external DMA), we compare WireForge's 128-byte unified ownership ring (`1,024` flops) against an instruction-level `rp2040js-1.4.3` PIO state-machine model at the **exact same 60 MHz core clock** (`30 MHz` SPI Mode 0, 4,096 fresh TX + 4,096 fresh RX bytes, 0 errors). Both the stock **16-byte PIO FIFO** (4×32-bit words, no DMA) AND the **equal-depth 128-byte PIO FIFO** parity row are shown transparently:

| Scenario (All at 60 MHz Core / 30 MHz SPI) | Buffer Depth | Cycles | Per-Dir MB/s | Errors | Takeaway |
|---|---:|---:|---:|---:|---|
| PIO Model — Continuous host | 16 B | 65,536 | 3.750 | 0 | Baseline wire speed |
| **WireForge — Continuous host** | **128 B** | **65,542** | **3.750** | **0** | Full wire-rate tie |
| PIO Model — Simul 12.8 µs host pause | 16 B | 153,218 | 1.604 | 0 | 16B FIFO starves during 12.8 µs pause |
| **WireForge — Simul 12.8 µs host pause** | **128 B** | **66,306** | **3.706** | **0** | **128B on-chip ring rides out 12.8 µs outage (2.31× vs 16B FIFO)** |
| PIO Model — Equal-depth parity check (Simul 12.8 µs) | 128 B | 65,536 | 3.750 | 0 | Confirms gain is on-chip buffer depth (real RP2040 uses DMA) |
| **WireForge — Staggered 12.8 µs host pause** | **128 B** | **65,914** | **3.728** | **0** | Equal-depth 128B PIO parity: `3.731 MB/s` |

*(Simulation-only 100 MHz rows in `benchmarks/run_benchmarks.py` exceed Tiny Tapeout's ~66 MHz pad estimate and are not claimed as on-silicon platform rates.)*

---

## Formal Verification & IHP 130 nm CMOS5L Synthesis

### Formal Proofs (`make formal`, SymbiYosys + Bitwuzla)
1. **Unbounded $k$-Induction on `wf_ring_fabric` (ALL 12 Mode Combinations!):** PASS — proves for **BOTH Ring A (`128B` unified / `64B` split) and Ring B (`64B`)** across **all 12 legal `(ring_mode, lane0_slot_mode, lane1_slot_mode)` configurations** that `0 <= occ <= cap`, `tx_wait + inflight + rx_wait == total`, exact `full` wraparound, zero stray TX/RX pointers in `TX_ONLY`/`RX_ONLY`, no writes to full rings, and zero skid-buffer overwrites! *(Scope note: proves pointer/occupancy/skid safety; byte-level data-path integrity is verified via simulation.)*
2. **Unbounded $k$-Induction on `tt_um_joshua_wireforge` Pin Safety:** PASS — proves against unconstrained symbolic (`anyseq`) submodules that `!safe` (`!rst_n || !ena || ui_in[7] || stop_sync[1]`) forces `uio_oe == 0`, `uio_out == 0`, `uo_out == 0`, and that active trigger mode never drives `uio[3]` while driving `uio[4]`.
3. **Negative Mutation Control:** PASS — deliberately removing the `!safe` tri-state guard triggers an immediate BMC counterexample.

### Pre-Route IHP `SG13CMOS5L` Synthesis (`make synth`, Yosys + ABC) & CI Hardening
* **Flip-flops:** `4,061` `sg13cmos5l_dfrbpq_1` (`27,390` mapped cells).
* **Slow corner (`1.08V, 125°C`, fanout-8 buffered):** `478,547 µm²` (**39.1% pre-route cell area** of Tiny Tapeout `8×4` `1,225,257 µm²` tile block), **`6.065 ns` ABC logic-only delay** *(excludes flop $t_{cq}/t_{su}$, routing wireload, CTS skew, and pad delay — real post-PnR OpenSTA slack at **60 MHz / 16.6 ns** is checked by CI!)*.
* **Typical corner (`1.20V, 25°C`, fanout-8 buffered):** `478,525 µm²` (**39.1%**), **`3.837 ns`** ABC logic-only delay.
* **Tiny Tapeout CI Hardening & Gate-Level Test:** Official 4-job `.github/workflows/gds.yaml` (`TinyTapeout/tt-gds-action@ttihp27a`, `pdk: ihp-sg13cmos5l` — `gds`, `precheck`, `gl_test`, `viewer`), `.github/workflows/test.yaml`, and `.github/workflows/docs.yaml` with pin-only `cocotb` tests in `test/test.py`.

---

## Known Limitations & Roadmap Before Final Tapeout
- **Host Port Bring-Up:** Current fast streaming mode expects cycle-synchronous nibble strobes; adding an optional edge-detected slow-host mode (~12 FFs) + RP2350 demo-board PIO driver is next for physical board bring-up.
- **Sticky Error Visibility:** Adding sticky RX overrun/underrun and `stuff_err`/`reflex_err` status flags readable via `status_sel`.
- **Post-PnR Verification:** Verify CI `gds` / `precheck` / `gl_test` pass cleanly on `TinyTapeout/tt-gds-action@ttihp27a` at `60 MHz` (`16.6 ns`), and inspect post-route OpenSTA slack and routing congestion before deciding whether to keep the 4-bank FF ring or adopt an IHP SRAM macro.

## AI-Tool Usage Disclosure
AI coding and adversarial-auditing assistants (Antigravity + Claude Code / Fable 5.2) were used during RTL iteration, verification testbench construction, mutation auditing (which uncovered and fixed TX-only ring corruption, ISO 11898 CAN stuffing/CRC-15 bugs, 60 MHz Manchester alignment, and template CI issues), and documentation review. Every simulation, formal proof, and synthesis figure was executed and verified directly with open-source EDA tools (`iverilog`, `cocotb`, `yosys`, `sby`/`bitwuzla`).

---

## Quick Reproduction

```sh
make stats     # Assemble protocol catalog images and print IMEM/reload stats
make cocotb    # Run Tiny Tapeout pin-only cocotb suite (RTL & CI gate-level netlist)
make verify    # Run all 9 end-to-end Verilog protocol & concurrency suites
make demos     # Run all 4 autonomous ASIC-only showcase demos (0 host CPU)
make bench     # Run 4,096-byte benchmarks
make formal    # Run SymbiYosys ALL-12-MODE unbounded k-induction proofs + mutation control
make synth     # Synthesize to official IHP SG13CMOS5L slow & typical Liberty
```
