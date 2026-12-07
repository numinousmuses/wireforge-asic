# WireForge — Unified Dual-Core Programmable Protocol Emulator ASIC

**Author:** Joshua Okolo  
**Target:** Tiny Tapeout 8×4 tiles, IHP 130 nm `SG13CMOS5L` (`tt_um_joshua_wireforge`)  
**Competition:** Jane Street Programmable Protocol Emulator ASIC Competition (Jan 18, 2027)

---

## Why WireForge?

Most programmable protocol ASICs fall into one of two traps:
1. **Pure software-style bit-banging** (too slow for 30–50 MHz SPI, 10BASE-T Ethernet, or 12 Mbps USB, and collapses when the host pauses service), or
2. **Hardcoded protocol islands** (bolting fixed USB/Ethernet/SPI state machines next to a small GPIO lane—which undermines post-fabrication flexibility).

**WireForge solves both cleanly in 4,061 flip-flops (~36% pre-route utilization of 8×4 CMOS5L tiles) with ZERO hardcoded protocol state machines:**

- **Two Symmetric Protocol Execution Cores (`PEC0`, `PEC1`)** with a deterministic 1-cycle 20-bit ISA featuring inline `side_set`, inline `delay`, hardware loop counters (`X`, `Y`), `OSR`/`ISR` auto-shift, and a zero-bubble **`DUPLEX`** opcode (`1/2/4`-bit simultaneous launch+sample at `f_clk / 2` in **2 instructions**).
- **16×12-bit Direct Reflex Table per core (`REFLEX`)** evaluated in parallel with instruction decode for **1-cycle stateful symbol decoding** (100M pairs/s quadrature, NRZI differential decode + SE0/EOP, Manchester decode + violation detection, or arbitrary custom line codes).
- **Generic Protocol Sidecar per core:** programmable 32-bit CRC/LFSR (`CRC-5`, `8`, `15`, `16`, `32`, LSB/MSB), programmable `K`-bit stuffer/unstuffer (`K=5` CAN, `K=6` USB), and edge-realigned digital CDR.
- **Unified 128-Byte 4-Bank Zero-Copy Ownership-Transfer Ring (`wf_ring_fabric`):**
  - Physically mapped as `bank = {slot[6], slot[0]}` (4 banks × 32B) so read muxes stay 32:1, PEC0 and PEC1 never collide in split/bridge modes, and a 1-byte write skid buffer eliminates host-TX vs wire-RX stalls.
  - Supports **Unified 128B**, **Split 64B+64B**, and **Zero-Copy Hardware Bridging (`PEC0 ↔ PEC1`)** where bytes received on one protocol transfer atomically to the other core with **zero host CPU intervention**.
- **4-Bit Nibble Command Port (`wf_cfg_port`):** 9 clocks per 32-bit command (**11.4× faster** than 1-bit serial loading; loads a full SPI controller in **45 clocks**).
- **Independent Multi-Mode Hardware Trigger (`wf_trigger`):** 2-FF async safe, **dual-edge posedge+negedge async fast**, or 1-cycle synchronous bypass (`uio[3] → uio[4]`).

---

## Verified Protocols (100% Firmware, Zero Hardcoded Protocol FSMs)

All 9 verification suites (`make verify`) pass bit-exact in Icarus Verilog against independent digital peers:

| Protocol / Capability | Instrs (/48) | Reflex (/16) | Load Clks | Verified Result |
|---|---:|---:|---:|---|
| **SPI Modes 0, 1, 2, 3 Controller** | 2 | 0 | 45 | 50 MHz SCLK (`f_clk/2`), 16B & 4,096B full-duplex, 0 errors |
| **4-Bit Quad-SPI (QSPI) Controller** | 3 | 0 | 54 | **25.0 MB/s** @ 100 MHz (`f_clk/2` × 4 bits), 4,096B, 0 errors |
| **Concurrent UART TX + RX** | 10 / 8 | 0 | 198 | Simultaneous 10 Mbaud PEC0 TX → PEC1 RX, 0 errors |
| **I²C Controller + Clock Stretching** | 27 | 0 | 261 | Open-drain SCL/SDA, 120-clk target stretch, ACK=0, START/STOP |
| **USB Full-Speed RX (NRZI+K6+CRC16)** | 11 | 16 | 333 | Concurrent with Ethernet! Real `0xFF` bit-unstuffing + `CRC_OK=1` |
| **10BASE-T Ethernet RX (Manch+CRC32)** | 10 | 16 | 324 | Concurrent with USB! SFD `0xD5` + `CRC_OK=1` + 1-bit error rejected |
| **Zero-Copy UART → SPI Bridge** | 8 + 2 | 0 | 135 | PEC0 UART RX → Ownership Ring → PEC1 SPI TX, **0 host bytes!** |
| **Stateful Quadrature Decoder** | 1 | 16 | 171 | **100M pairs/s** (1 pair/clk), filters idle & illegal double-edges |
| **Multi-Mode Trigger + Hard-Stop** | — | — | — | Sync=5–10 ns, Dual-edge async ≤15 ns, immediate `ui_in[7]` tri-state |
| **Post-Freeze Unseen: SAE J2716 SENT** | 17 | 0 | 171 | Variable pulse-width sync (56 ticks) + 6 nibbles exact, **0 RTL edits** |

*(Additional assembled catalog firmware in `firmware/wf_protocols.py`: SPI Target modes 0–3, CAN 2.0A bit-stuffed + CRC-15 TX, 1-Wire DS18B20 reset/presence/TX, WS2812B 10 ns-resolution LED streamer.)*

---

## Autonomous ASIC-Only Showcase Demos (`make demos`)

All four demos below run **100% on the frozen WireForge RTL (zero hardware edits, zero host CPU in the data loop)** and are verified bit-exact against independent digital peers ([demos/run_demos.py](demos/run_demos.py), [demos/demo_results.json](demos/demo_results.json)):

| Demo | Core 0 (`PEC0`) | Core 1 (`PEC1`) | Verified Outcome |
|---|---|---|---|
| **1. Protocol Translator in a Box** | WS2812B 800 kHz RGB LED driver (`9` instrs) | 10BASE-T Ethernet Manchester RX + 14B header strip + CRC-32 (`17` instrs) | **PASS** — 14B header stripped, `CRC32=OK`, 3 RGB LEDs exact, **`T0H=400–400 ns` / `T1H=800–800 ns`** (0 jitter), **0 host bytes** |
| **2. Nintendo GameCube/N64 Joybus Bridge** | Open-drain 250 kbps asymmetric Joybus poll `0x01` + 4B RX (`18` instrs) | 10 Mbaud UART TX (`10` instrs) | **PASS** — Joybus 1 µs/3 µs pulses decoded `[90 30 40 E0]` and zero-copy bridged to UART, **0 host bytes** |
| **3. ASIC-to-ASIC Wire-Speed Fuzzer** | Continuous 10BASE-T RX + CRC-32 + Violation Detector (`12` instrs) | Programmable Manchester TX + Fault/Glitch Injector (`43` instrs) | **PASS (4/4)** — `Clean(0x90)` → `CRC_Fault(0x10)` → `Manch_Glitch(0x50)` → `Recovery(0x90)` with live PEC1 reload while PEC0 stays running |
| **4. Hitless Live Role Morphing** | Passive UART bus sniffer (`oe=0`) watching for magic `0xA5` (`12` instrs) | Pre-loaded active UART responder `[CA FE]` (`20` instrs) | **PASS** — Sniffed `[11 22 A5]`, triggered `EVENT[3]`, **atomic 1-clock (10 ns) hardware swap**, **0 contention cycles**, active reply `[CA FE]` |

---

## Head-to-Head 4,096-Byte Benchmarks vs Real RP2040 PIO (`rp2040js-1.4.3`)

Every run verifies **4,096 independent TX bytes on the wire** AND **4,096 independent RX bytes at the host** (`0` errors across all 65,536 bytes) while firing independent trigger probes every 53 cycles. RP2040 PIO numbers are live-replayed on the exact same 4,096-byte corpus (`benchmarks/pio_live_replay.json`):

| Scenario | Core Clk | Cycles | Per-Dir MB/s | vs 60 MHz RP2040 PIO | Max Trigger→ACK | Errors |
|---|---:|---:|---:|---:|---:|---:|
| RP2040 PIO 60 MHz (Continuous) | 60 MHz | 65,536 | 3.750 | 1.00× | 50.00 ns (3 edges) | 0 |
| RP2040 PIO 60 MHz (Simul 12.8 µs gap) | 60 MHz | 153,218 | 1.604 | 1.00× | 50.00 ns (3 edges) | 0 |
| RP2040 PIO 60 MHz (Stagger 12.8 µs gap) | 60 MHz | 152,772 | 1.609 | 1.00× | 50.00 ns (3 edges) | 0 |
| **WireForge 60 MHz SPI (Continuous)** | 60 MHz | 65,542 | **3.750** | **1.00×** | **33.33 ns** | **0** |
| **WireForge 60 MHz SPI (Simul 12.8 µs gap)** | 60 MHz | 66,306 | **3.706** | **2.31×** | **33.33 ns** | **0** |
| **WireForge 60 MHz SPI (Stagger 12.8 µs gap)** | 60 MHz | 65,914 | **3.728** | **2.32×** | **33.33 ns** | **0** |
| **WireForge 60 MHz SPI (Extreme 25.6 µs gap)** | 60 MHz | 106,612 | **2.305** | **1.44×** *(vs 12.8µs PIO)* | **33.33 ns** | **0** |
| **WireForge 100 MHz SPI (Continuous)** | 100 MHz | 65,542 | **6.249** | **1.67×** | **20.00 ns** | **0** |
| **WireForge 100 MHz SPI (Simul 12.8 µs gap)** | 100 MHz | 90,228 | **4.540** | **2.83×** | **20.00 ns** | **0** |
| **WireForge 100 MHz SPI (Stagger 12.8 µs gap)** | 100 MHz | 90,844 | **4.509** | **2.80×** | **20.00 ns** | **0** |
| **WireForge 100 MHz 4-bit QSPI (Continuous)** | 100 MHz | 16,390 | **24.991** | **6.66×** | **20.00 ns** | **0** |

---

## Formal Verification & IHP 130 nm CMOS5L Synthesis

### Formal Proofs (`make formal`, SymbiYosys + Bitwuzla)
1. **Unbounded $k$-Induction on `wf_ring_fabric`:** PASS — proves `0 <= occ <= 128`, exact 4-pointer ownership partition (`tx_wait + inflight + rx_wait == total`), exact `a_full` wraparound, and zero dropped host writes for all time.
2. **Unbounded $k$-Induction on `tt_um_joshua_wireforge` Safety:** PASS — proves against unconstrained symbolic (`anyseq`) submodules that `!safe` (`!rst_n || !ena || ui_in[7] || stop_sync[1]`) forces `uio_oe == 0`, `uio_out == 0`, `uo_out == 0`, and that active trigger mode never drives `uio[3]` while exclusively driving `uio[4]`.
3. **Negative Mutation Control:** PASS — deliberately removing the `!safe` tri-state guard triggers an immediate BMC counterexample.

### IHP SG13CMOS5L Synthesis (`make synth`, fanout-8 buffered via Yosys + ABC)
* **Flip-flops:** `4,061` `sg13cmos5l_dfrbpq_1` (`25,145` total cells — 327 fewer FFs than a single-lane + hardcoded-endpoints baseline).
* **Slow corner (`1.08V, 125°C`, fanout-8 buffered):** `466,576 µm²` (**38.6% of Tiny Tapeout 8×4 `1,208,170 µm²` core area**), **7.216 ns** combinational critical path (**138.6 MHz** pre-route $f_{\max}$, leaving **+2.78 ns** headroom for 100 MHz PnR).
* **Typical corner (`1.20V, 25°C`, fanout-8 buffered):** `466,547 µm²` (**38.6% utilization**), **4.608 ns** combinational critical path (**217.0 MHz** pre-route $f_{\max}$).
* **Full GDS/STA/DRC/LVS:** Ready for automated Tiny Tapeout `ttihp27a` hardening via `.github/workflows/gds.yaml` (`src/config.json`, `info.yaml`).

---

## Quick Reproduction

```sh
make stats     # Assemble all 17 protocol images and print IMEM/reload stats
make verify    # Run all 9 end-to-end Verilog protocol & concurrency suites
make demos     # Run all 4 autonomous ASIC-only showcase demos (0 host CPU)
make bench     # Run 4,096-byte head-to-head benchmarks vs RP2040 PIO
make formal    # Run SymbiYosys unbounded k-induction proofs + negative mutation control
make synth     # Synthesize to official IHP SG13CMOS5L slow & typical Liberty
```
