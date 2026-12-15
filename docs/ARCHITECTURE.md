# WireForge Architecture and ISA Reference

Top module `tt_um_joshua_wireforge`, targeting Tiny Tapeout 8x4 tiles in IHP 130 nm `SG13CMOS5L` (1,724.16 x 710.64 µm die, 1,208,170 µm² core, 50.24% active post-route utilization, signed off at 60 MHz multi-corner on `rtl-freeze-v1` / `03ac08c`).

## 1. Design approach

Every protocol on WireForge runs as loaded firmware on two symmetric Protocol Execution Cores (`PEC0` and `PEC1`) connected to a shared 128-byte 4-bank ownership-transfer ring fabric. There are no hardcoded protocol state machines in the RTL.

The verified firmware set covers UART, SPI (modes 0-3), 4-bit Quad-SPI, open-drain I2C controller and target (with clock stretching), ARM CoreSight SWD host, USB LS and FS (NRZI, `K=6` bit-stuffing, CRC-16, and conditional LS ACK reply), 10BASE-T Ethernet (Manchester, SFD, CRC-32), CAN 2.0A (`K=5` stuffing and CRC-15), WS2812B, Nintendo Joybus, SAE J2716 SENT, 1-pair-per-clock quadrature decoding, and zero-copy core-to-core bridging.

## 2. Microarchitecture overview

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
│ • 32b CRC/LFSR    │     │   (PEC0/1 disjoint)     │     │ • 32b CRC/LFSR    │
│ • K-bit Stuffer   │     │ • 1B write-conflict skid│     │ • K-bit Stuffer   │
│ • Edge-lock CDR   │     │ • Unified 128B / Split  │     │ • Edge-lock CDR   │
│ • OSR/ISR + X,Y   │     │   64+64 / Zero-Copy     │     │ • OSR/ISR + X,Y   │
└─────────┬─────────┘     │   Hardware Bridge       │     └─────────┬─────────┘
          │               └────────────┬────────────┘               │
          │ 4-bit peer_evt crossbar ◄──┴──► uo_out[3:0] + ready/val │
          ▼                                                         ▼
┌─────────────────────────────────────────────────────────────────────────────┐
│        Safe Pin Ownership Crossbar + Independent wf_trigger (uio[3]->[4])   │
│                     uio[7:0] (8 bidirectional protocol pins)                │
└─────────────────────────────────────────────────────────────────────────────┘
```

### 4-bank ownership-transfer ring (`src/wf_ring_fabric.v`)

The 128-byte buffer is split physically into four 32-byte banks with `bank = {slot[6], slot[0]}` and `row = slot[5:1]`.

- Every bank read mux is 32:1 instead of 128:1. First-Word Fall-Through registered head prefetches (`a_issue_q`, `b_issue_q`, `a_reclaim_q`, `b_reclaim_q`), cycle-exact registered `a_tx_avail_q` and `b_tx_avail_q` flags, and `almost_full` lookahead keep storage arrays and pointer comparators off PEC and chip output paths (62.9 MHz slow / 110.0 MHz typ reg-to-reg post-RCX).
- In Split (64B + 64B) and Bidirectional Bridge modes, `PEC0` (slots 0..63) only accesses banks 0 and 1 while `PEC1` (slots 64..127) only accesses banks 2 and 3, eliminating cross-lane write conflicts. Within a lane, consecutive slots alternate even and odd banks, and a 1-byte write skid buffer with read forwarding absorbs host-TX vs wire-RX write collisions.
- Four topologies are supported via `ring_mode`: Unified 128B (`00`), Split 64B + 64B (`01`), Zero-Copy Bridge `PEC0 -> PEC1` (`10`), and Bidirectional Zero-Copy Bridge (`11`).
- Unbounded k-induction in SymbiYosys + Bitwuzla proves the 4-pointer ownership lifecycle (`reclaim <= complete <= issue <= alloc`, `occ <= cap`), universal `anyconst` byte preservation across bank arbitration, skid buffering, and FWFT prefetches, cycle-exact `a_tx_avail_q` / `b_tx_avail_q` equivalence, and the `almost_full` lookahead invariant across all 12 legal modes.

### Symmetric Protocol Execution Cores (`src/wf_pec.v`)

- Each 20-bit instruction packs `[19:16] = op`, `[15:14] = {side_en, side_val}`, `[13:11] = inline_delay (0..7)`, and `[10:0] = payload`. Parallel sequential and jump instruction prefetch (`imem_seq`, `imem_jmp`) and registered `ring_rx_push` / `ring_rx_data` outputs keep external pins and cross-module paths off the critical path.
- The `DUPLEX` opcode launches 1, 2, or 4 TX bits from OSR and samples 1, 2, or 4 RX bits into ISR while toggling the side-set clock and wrapping back with no jump bubble. Optional `cfg_dup_delay` pipelines MISO capture by `+1` cycle with automatic ISR and CRC hazard interlocks for 20 ns external round-trip delay. This reaches exact `f_clk / 2` in 2 instructions across all four SPI modes (30 MHz at 60 MHz core) and 4-bit Quad-SPI (15.0 MB/s at 60 MHz).
- The 16x12-bit Direct Reflex Table (`REFLEX` opcode) indexes `reflex[{rstate[1:0], pins[base +: 2]}]` in parallel with instruction decode for 1-cycle stateful symbol decoding (quadrature, NRZI with SE0/EOP detect, Manchester with violation detect, or custom 4-state line codes).
- The protocol sidecar provides a configurable 32-bit CRC/LFSR (`CRC-5`, `CRC-8`, `CRC-15`, `CRC-16`, `CRC-32`, LSB or MSB first, programmable seed, poly, and residue check), programmable `K`-bit bit-stuffing and unstuffing (`K=5` CAN, `K=6` USB), an edge-realigned digital CDR timer, and sticky error telemetry (`stuff_err`, `reflex_err`, `rx_overrun`, `tx_underrun`) that persists across stops and clears atomically on `err_clear`.

### Dual-mode 4-bit nibble loader (`src/wf_cfg_port.v`)

The loader accepts a 32-bit command in 9 clock cycles (8 nibbles MSB-first plus 1 commit) with a 1-cycle registered `cmd_valid_q` / `cmd_word_q` output stage that is back-to-back safe and isolates external `ui_in[6]` from chip-wide write enables. Enabling `slow_host_mode` routes `ui_in[6:0]` through a unified 2-FF phase-aligned synchronizer bank so an RP2350 MicroPython or PIO host (`host/rp2350_driver.py`) can configure and stream live at 60 MHz.

### Independent hardware trigger (`src/wf_trigger.v`) and async safety (`src/tt_um_joshua_wireforge.v`)

`wf_trigger` operates independently of both PECs from `uio[3]` to `uio[4]` with 2-FF async (`01`), dual-edge posedge+negedge async (`10`), and 1-cycle synchronous (`11`) modes.

Asserting `ui_in[7]` (`hard_stop`), dropping `rst_n`, or dropping `ena` asynchronously sets `stop_sync = 2'b11` and immediately tri-states all `uio_oe` outputs to `8'h00`. This property is proven by unbounded k-induction against unconstrained symbolic submodules (`formal/sub_stubs.v`), verified with a negative mutation control.

## 3. Instruction set summary (20-bit word)

| Opcode | Mnemonic | Description |
| ---: | --- | --- |
| `0` | `JMP cond, addr6` | Branch on `ALWAYS`, `!X`, `X--`, `!Y`, `Y--`, `PIN[0..3]`, `OSR_EMPTY`, `ISR_FULL`, `TX_AVAIL`, `CRC_OK`, `STUFF_HIT`, `MATCH_HIT`, `ERR_FLAG`, `PEER_EVT` |
| `1` | `WAIT src, pol, idx` | Stall on `PIN_LVL`, `PIN_EDGE`, `CDR_MID`, `CDR_END`, `TX_RDY`, `RX_SPC`, `PEER_SIG`, or 4-bit `PIN_MASK` |
| `2` | `OUT dst, w, pin, flags` | Shift 1/2/4/8 bits from OSR to push-pull pins, open-drain (`PINS_OD`), `PINDIRS`, `X`, `Y`, `NRZI_DIFF`, or `MANCH`, with optional `auto_pull`, `crc_feed`, `stuff_en` |
| `3` | `IN src, w, pin, flags` | Shift 1/2/4/8 bits into ISR from pins, regs, CRC, or status, with optional `auto_push`, `crc_feed`, `stuff_en` |
| `4` | `DUPLEX phase, w, flags` | Zero-bubble 1/2/4-bit simultaneous launch/sample, ring auto-ownership swap, `wrap_back`, and optional external SCLK target edge wait |
| `5` | `RING sub` | Explicit `PULL`, `PUSH`, `CLR_OSR`, `CLR_ISR`, `LOAD_OSR_IMM` |
| `6` | `SET dst, imm` | Masked set of `pin_val[3:0/7:4]`, `pin_oe[3:0/7:4]`, `X`, `Y`, `rstate`, `cdr_cnt` |
| `7` | `MOV dst, src, mod` | Move between `OSR`, `ISR`, `X`, `Y`, `PINS`, and `CRC` with optional bitwise invert or bit-reverse |
| `8` | `REFLEX flags, pin_base` | Single-cycle Direct Reflex Table lookup (`reflex[{rstate, sym}]`) with optional CDR gating, `auto_push`, `crc_feed`, `stuff_en`, `exit_on_byte`, `exit_on_match` |
| `9` | `SLEEP imm11` | Exact 1..2048-cycle delay (combine with `Y` loop for multi-millisecond protocols like 1-Wire) |
| `10` | `EVENT op, val` | Drive 4-bit inter-PEC hardware event bus (supports hitless role swap boundary) |
| `11` | `CRC_OP sub` | `RESET` seed, `POP_OSR` (append TX FCS bytes), `CHECK` magic residue, or manual 1-bit feed |
| `12` | `CFG_DYN field, val` | Runtime firmware update of shift direction, CDR period, CDR edge-enable, stuff `K`, side pin, or slot mode |
| `13` | `MATCH imm8` | Pattern match ISR against `imm8` (with optional mask) |
| `14` | `NOP` | Advance PC (executes inline `side_set` and `delay`) |
| `15` | `HALT rel_oe` | Assert lane `done` and optionally release `pin_oe` |
