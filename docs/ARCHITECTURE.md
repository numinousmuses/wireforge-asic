# WireForge Architecture & ISA Reference

**Top module:** `tt_um_joshua_wireforge`  
**Target technology:** Tiny Tapeout 8×4 tiles, IHP 130 nm `SG13CMOS5L` (`1,724.16 × 710.64 µm`, `1,208,170 µm²` core, `50.24%` active post-route utilization, signed off at 60 MHz multi-corner on `rtl-freeze-v1` / `03ac08c`)  
**Author:** Joshua Okolo  

---

## 1. Design Philosophy: Zero Hardcoded Protocol FSMs

A common trap in programmable protocol emulators is bolting hardcoded USB, Ethernet, or streaming-SPI state machines alongside a tiny general-purpose GPIO sequencer. WireForge eliminates that split completely. **Every single protocol**—UART, SPI (modes 0–3, controller and target), 4-bit Quad-SPI, open-drain I²C with clock stretching, USB LS/FS (NRZI + `K=6` bit-stuffing + CRC-16), 10BASE-T Ethernet (Manchester + SFD + CRC-32), CAN 2.0A (bit-stuffing + CRC-15), 1-Wire, WS2812B, 100M pairs/s quadrature decoding, zero-copy UART↔SPI hardware bridging, and unseen post-freeze protocols such as automotive SAE J2716 SENT—executes as **loaded firmware** on two symmetric **Protocol Execution Cores (`PEC0`, `PEC1`)** connected to one unified **128-byte 4-bank Zero-Copy Ownership-Transfer Ring Fabric**.

---

## 2. Microarchitecture Overview

```
                     ui_in[3:0] (4b TX / Cfg)  ui_in[4] (valid/strobe)
                     ui_in[5]   (rx_rdy/commit) ui_in[6] (cfg_mode)
                     ui_in[7]   (async hard_stop -> immediate tri-state)
                                       │
                    ┌──────────────────┴──────────────────┐
                    │       wf_cfg_port (9 clks/cmd)      │
                    └──────────────────┬──────────────────┘
                                       │ 32-bit config bus (write-protected when run=1)
        ┌──────────────────────────────┼──────────────────────────────┐
        ▼                              ▼                              ▼
┌───────────────────┐     ┌─────────────────────────┐     ┌───────────────────┐
│   PEC0 (8-pin)    │     │   wf_ring_fabric (128B) │     │   PEC1 (4-pin)    │
│ • 48×20b IMEM     │◄───►│ • 4 banks × 32B (32:1)  │◄───►│ • 48×20b IMEM     │
│ • 16×12b Reflex   │     │ • Bank = {slot[6], [0]} │     │ • 16×12b Reflex   │
│ • 32b CRC/LFSR    │     │   (PEC0/1 disjoint!)    │     │ • 32b CRC/LFSR    │
│ • K-bit Stuffer   │     │ • 1B write-conflict skid│     │ • K-bit Stuffer   │
│ • Edge-lock CDR   │     │ • Unified 128B / Split  │     │ • Edge-lock CDR   │
│ • OSR/ISR + X,Y   │     │   64+64 / Zero-Copy     │     │ • OSR/ISR + X,Y   │
└─────────┬─────────┘     │   Hardware Bridge!      │     └─────────┬─────────┘
          │               └────────────┬────────────┘               │
          │ 4-bit peer_evt crossbar ◄──┴──► uo_out[3:0] + ready/val │
          ▼                                                         ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│        Safe Pin Ownership Crossbar + Independent wf_trigger (uio[3]->[4])   │
│                     uio[7:0] (8 bidirectional protocol pins)                │
└─────────────────────────────────────────────────────────────────────────────┘
```

### Key Architectural Mechanisms

1. **4-Bank Zero-Copy Ownership-Transfer Ring (`src/wf_ring_fabric.v`):**
   - 128 bytes organized physically as **4 banks × 32 bytes** with address mapping `bank = {slot[6], slot[0]}`, `row = slot[5:1]`.
   - **Timing win:** Every read mux is only **32:1** instead of 128:1, and First-Word Fall-Through (FWFT) registered head prefetches (`a_issue_q`, `b_issue_q`, `a_reclaim_q`, `b_reclaim_q`) plus cycle-exact registered `a_tx_avail_q`/`b_tx_avail_q` flags and `almost_full` lookahead completely decouple storage arrays and pointer comparators from PEC and output-pin timing paths (`62.9 MHz` slow / `110.0 MHz` typ reg-to-reg post-RCX).
   - **Zero contention:** In Split (`64B + 64B`) and Bidirectional Bridge modes, PEC0 (`slots 0..63`) only accesses Banks 0–1 while PEC1 (`slots 64..127`) only accesses Banks 2–3—eliminating cross-lane write conflicts by construction. Within a lane, consecutive slots alternate even/odd banks, and a **1-byte write skid buffer with transparent read forwarding** eliminates host-TX vs wire-RX write-port stalls.
   - **Four ring topologies:** Unified 128B (`ring_mode=00`), Split 64B+64B (`01`), Zero-Copy Bridge PEC0→PEC1 (`10`), and Bidirectional Zero-Copy Bridge (`11`).
   - **Proven by unbounded $k$-induction:** The 4-pointer ownership lifecycle (`reclaim ≤ complete ≤ issue ≤ alloc`, `occ ≤ 128`), **universal `anyconst` byte preservation across bank arbitration, skid, and FWFT prefetches**, cycle-exact `a_tx_avail_q`/`b_tx_avail_q` flags, and `almost_full` $\ge 2$-slot lookahead are all mathematically proven across all 12 legal modes with SymbiYosys + Bitwuzla.

2. **Symmetric Protocol Execution Cores (`src/wf_pec.v`):**
   - **20-bit single-cycle ISA:** `[19:16]=op`, `[15:14]={side_en, side_val}`, `[13:11]=inline_delay(0..7)`, `[10:0]=payload`, with parallel sequential/jump zero-latency instruction prefetch (`imem_seq` / `imem_jmp`) and registered `ring_rx_push`/`ring_rx_data` output stage.
   - **`DUPLEX` opcode:** Simultaneously launches 1, 2, or 4 TX bits from OSR (auto-pulling from the ring) and samples 1, 2, or 4 RX bits into ISR (auto-pushing back into the exact same ownership slot) with inline `side_set` SCLK toggling, `wrap_back` (no `JMP` bubble), optional `+1`-cycle pipelined MISO capture (`cfg_dup_delay`) with automatic ISR/CRC hazard interlock for >20 ns board round-trip latency, and optional external SCLK target wait. Achieves exact **`f_clk / 2`** wire clock in **2 instructions** for ALL four SPI modes (`30 MHz` @ 60 MHz core) and 4-bit Quad-SPI (`15.0 MB/s` @ 60 MHz).
   - **Direct Reflex Table (`REFLEX` opcode, 16×12-bit):** Indexed in parallel with instruction decode by `{rstate[1:0], pins[base +: 2]}` for **1-cycle stateful symbol decoding** (quadrature, NRZI differential decode + SE0/EOP detect, Manchester decode + violation detect, or custom line codes).
   - **Generic Protocol Sidecar & Sticky Telemetry:** Configurable 32-bit CRC/LFSR (`CRC-5`, `CRC-8`, `CRC-15`, `CRC-16`, `CRC-32`, LSB- or MSB-first, programmable seed/poly/magic), programmable `K`-bit stuffer/unstuffer (`K=5` CAN, `K=6` USB), edge-realigned digital CDR bit timer, and sticky error telemetry (`stuff_err`, `reflex_err`, `rx_overrun`, `tx_underrun`, preserved across `!run`, atomically cleared by `err_clear`).

3. **Dual-Mode 4-Bit Nibble Command Loader (`src/wf_cfg_port.v`):**
   - Loads a 32-bit command in **9 clock cycles** (8 nibbles MSB-first + 1 commit) with a 1-cycle registered `cmd_valid_q`/`cmd_word_q` output stage (back-to-back safe, completely isolates external `ui_in[6]` from chip-wide write enables), **plus** unified 2-FF phase-aligned `slow_host_mode` for live RP2350 MicroPython/PIO board control (`host/rp2350_driver.py`).

4. **Multi-Mode Independent Hardware Trigger (`src/wf_trigger.v`):**
   - Operates independently of both PECs on `uio[3] → uio[4]`. Supports 2-FF async safe (`01`), **dual-edge posedge+negedge async fast (`10`)**, and 1-cycle synchronous bypass (`11`).

5. **Async Safety Inhibit (`src/tt_um_joshua_wireforge.v`):**
   - `ui_in[7]` (`hard_stop`), `!rst_n`, or `!ena` asynchronously sets `stop_sync = 2'b11` and immediately tri-states all `uio_oe` to `8'h00`. Proven by unbounded $k$-induction against unconstrained symbolic submodules (`formal/sub_stubs.v`), with a verified negative mutation control.

---

## 3. Instruction Set Summary (20-Bit Word)

| Opcode | Mnemonic | Description |
|---:|---|---|
| `0` | `JMP cond, addr6` | Branch on `ALWAYS`, `!X`, `X--`, `!Y`, `Y--`, `PIN[0..3]`, `OSR_EMPTY`, `ISR_FULL`, `TX_AVAIL`, `CRC_OK`, `STUFF_HIT`, `MATCH_HIT`, `ERR_FLAG`, `PEER_EVT` |
| `1` | `WAIT src, pol, idx` | Stall on `PIN_LVL`, `PIN_EDGE`, `CDR_MID`, `CDR_END`, `TX_RDY`, `RX_SPC`, `PEER_SIG`, or 4-bit `PIN_MASK` |
| `2` | `OUT dst, w, pin, flags` | Shift 1/2/4/8 bits from OSR to push-pull pins, open-drain (`PINS_OD`), `PINDIRS`, `X`, `Y`, `NRZI_DIFF`, or `MANCH`, with optional `auto_pull`, `crc_feed`, `stuff_en` |
| `3` | `IN src, w, pin, flags` | Shift 1/2/4/8 bits into ISR from pins/regs/CRC/status, with optional `auto_push`, `crc_feed`, `stuff_en` |
| `4` | `DUPLEX phase, w, flags` | Zero-bubble 1/2/4-bit simultaneous launch/sample + ring auto-ownership swap + `wrap_back` + optional external SCLK target edge wait |
| `5` | `RING sub` | Explicit `PULL`, `PUSH`, `CLR_OSR`, `CLR_ISR`, `LOAD_OSR_IMM` |
| `6` | `SET dst, imm` | Masked set of `pin_val[3:0/7:4]`, `pin_oe[3:0/7:4]`, `X`, `Y`, `rstate`, `cdr_cnt` |
| `7` | `MOV dst, src, mod` | Move between `OSR`/`ISR`/`X`/`Y`/`PINS`/`CRC` with optional bitwise invert or bit-reverse |
| `8` | `REFLEX flags, pin_base` | Single-cycle Direct Reflex Table lookup (`reflex[{rstate, sym}]`) with optional CDR gating, `auto_push`, `crc_feed`, `stuff_en`, `exit_on_byte`, `exit_on_match` |
| `9` | `SLEEP imm11` | Exact 1..2048-cycle delay (combine with `Y` loop for multi-millisecond protocols like 1-Wire) |
| `10` | `EVENT op, val` | Drive 4-bit inter-PEC hardware event bus (supports hitless role swap boundary) |
| `11` | `CRC_OP sub` | `RESET` seed, `POP_OSR` (append TX FCS bytes), `CHECK` magic residue, or manual 1-bit feed |
| `12` | `CFG_DYN field, val` | Runtime firmware update of shift direction, CDR period, CDR edge-enable, stuff `K`, side pin, or slot mode |
| `13` | `MATCH imm8` | Pattern match ISR against `imm8` (with optional mask) |
| `14` | `NOP` | Advance PC (executes inline `side_set` and `delay`) |
| `15` | `HALT rel_oe` | Assert lane `done` and optionally release `pin_oe` |
