#!/usr/bin/env python3
"""WireForge autonomous ASIC-only demo firmware.

All four demos run on the frozen WireForge RTL (tt_um_joshua_wireforge, tag
rtl-freeze-v1) with no RTL changes and no host bytes in the live data path:

  1. 10BASE-T Ethernet RX (PEC1, 10 Mbps, 50 ns half-bits) -> header strip ->
     zero-copy ring -> WS2812B LED driver (PEC0, 800 kHz, 400/800 ns pulses)
  2. Nintendo Joybus interrogator (PEC0, 1 us / 3 us pulses, 4 us bits) ->
     zero-copy ring -> 10 Mbaud 8N1 UART TX (PEC1)
  3. ASIC-to-ASIC Manchester fault injector (PEC1, 10 Mbps TX) -> Manchester RX
     with CRC-32 and coding-violation detection (PEC0)
  4. Hitless role swap: passive 10 Mbaud UART sniffer (PEC0) raises EVENT[3] on
     0xA5 -> hardware hitless_arm starts the pre-loaded responder (PEC1)

Every timing constant is derived from the core clock (`clk_mhz`). The default
is the signoff clock read from info.yaml (`clock_hz: 60000000`, i.e. 60 MHz,
16.67 ns per instruction cycle). Builders raise ValueError if a requested
protocol timing cannot be produced exactly at the given clock.

Cycle accounting used throughout (see src/wf_pec.v): an instruction executing
in cycle k changes a pin from cycle k+1; `delay=d` adds d stall cycles after
the instruction; `sleep(n)` occupies exactly n cycles.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path
from typing import Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
import wf_asm as a  # noqa: E402


def _signoff_clk_mhz() -> float:
    m = re.search(r"^\s*clock_hz:\s*(\d+)", (ROOT / "info.yaml").read_text(), re.M)
    if not m:
        raise RuntimeError("info.yaml has no clock_hz entry")
    return int(m.group(1)) / 1e6


F_CLK_MHZ = _signoff_clk_mhz()   # 60.0 for the shipped info.yaml


def clk_ns(clk_mhz: float = F_CLK_MHZ) -> float:
    return 1000.0 / clk_mhz


def cycles(ns: float, clk_mhz: float = F_CLK_MHZ, exact: bool = True, what: str = "") -> int:
    """Convert a duration in ns to core clocks. With exact=True the duration must be
    a whole number of clocks (within 0.1 %), otherwise ValueError."""
    raw = ns * clk_mhz / 1000.0
    n = int(round(raw))
    if n < 1:
        raise ValueError(f"{what or ns} ns is shorter than one {clk_mhz} MHz clock")
    if exact and abs(raw - n) > 1e-3 * max(raw, 1.0):
        raise ValueError(f"{what or ns} ns = {raw:.3f} clocks at {clk_mhz} MHz (not a whole number)")
    return n


def _need(cond: bool, msg: str) -> None:
    if not cond:
        raise ValueError(msg)


# Protocol constants (ns) taken from the specs the demos claim.
ETH_HALF_BIT_NS = 50.0       # IEEE 802.3 clause 14: 10 Mb/s Manchester, 100 ns bit
WS_T0H_NS = 400.0            # WS2812B (Worldsemi, classic): T0H 0.40 us +-150 ns
WS_T1H_NS = 800.0            #                               T1H 0.80 us +-150 ns
WS_T0L_NS = 850.0            #                               T0L 0.85 us +-150 ns
WS_T1L_NS = 450.0            #                               T1L 0.45 us +-150 ns
WS_RESET_NS = 50_000.0       #                               RES > 50 us low
JOY_SHORT_NS = 1000.0        # Joybus: '1' = 1 us low + 3 us high
JOY_LONG_NS = 3000.0         #         '0' = 3 us low + 1 us high
JOY_BIT_NS = 4000.0          #         4 us per bit (250 kbit/s)
UART_BAUD = 10_000_000       # demos 2 and 4: 10 Mbaud 8N1 (100 ns per bit)


# ---------------------------------------------------------------------------
# Shared table: 10BASE-T Manchester decoder sampled once per CDR half-bit
# (used by demo 3, which needs coding-violation detection).
# sym = {carrier, manch}. 10BASE-T: data 1 = (0,1), data 0 = (1,0).
# ---------------------------------------------------------------------------
def _load_cdr_manchester_table(p: a.LaneProgram) -> None:
    for st in range(4):
        for sym in range(4):
            lvl = sym & 1
            carrier = (sym >> 1) & 1
            if carrier == 0:
                p.set_reflex_entry(st, sym, a.pack_reflex(0, exit_loop=True))
            elif st in (0, 3):
                p.set_reflex_entry(st, sym, a.pack_reflex(1 if lvl == 0 else 2))
            elif st == 1:
                p.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=1) if lvl == 1
                                   else a.pack_reflex(0, err=True, exit_loop=True))
            else:
                p.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=0) if lvl == 0
                                   else a.pack_reflex(0, err=True, exit_loop=True))


# ---------------------------------------------------------------------------
# Demo 1: 10BASE-T Ethernet -> WS2812B LEDs
# ---------------------------------------------------------------------------
def demo1_eth_to_ws2812b(hdr_bytes: int = 14, rgb_bytes: int = 9,
                         clk_mhz: float = F_CLK_MHZ) -> Tuple[a.LaneProgram, a.LaneProgram]:
    """PEC1 receives a 10 Mb/s Manchester frame, strips the Ethernet header, streams
    the RGB payload into Ring B and checks the IEEE CRC-32 over header+payload+FCS.
    PEC0 pops those slots and drives WS2812B 800 kHz waveforms.

    PEC1 decoder (why it is edge-timed, not CDR-timed): at 60 MHz a half-bit is only
    3 clocks. The CDR mid-tick (cnt == period/2) then samples 2-3 clocks after an edge,
    i.e. 33-50 ns into a 50 ns half-bit, with zero margin against jitter. Instead PEC1
    runs the REFLEX table every clock and detects the mid-bit transition itself:
      state 0      capture current level -> armed(level)
      armed(L)     same level: stay; level changed: emit bit (rising = 1), exit
    After each emitted bit the program spends exactly 3 clocks (the loop bookkeeping)
    before re-capturing, so the capture lands 4-5 clocks after the mid-bit edge: after
    the optional bit-boundary edge (3 clocks) and before the next mid-bit edge (6).
    That leaves >= 1 clock (16.7 ns) of margin on both sides at 60 MHz.
    """
    # ---- PEC0: WS2812B driver -------------------------------------------------
    t0h = cycles(WS_T0H_NS, clk_mhz, what="WS2812B T0H")
    t1h = cycles(WS_T1H_NS, clk_mhz, what="WS2812B T1H")
    t1l = cycles(WS_T1L_NS, clk_mhz, what="WS2812B T1L")
    _need(cycles(WS_T0L_NS, clk_mhz, what="WS2812B T0L") == t1h + t1l - t0h,
          "WS2812B: T0H+T0L must equal T1H+T1L")
    s_hi0 = t0h - 1              # set_pins(1) + sleep + OUT          = T0H
    s_hi1 = t1h - t0h - 1        # + sleep + set_pins(0)              = T1H
    s_lo = t1l - 3               # + sleep + JMP + JMP + set_pins(1)  = T1L
    _need(min(s_hi0, s_hi1, s_lo) >= 1, f"WS2812B timing needs a faster clock than {clk_mhz} MHz")

    p0 = a.LaneProgram(lane=0)
    p0.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False)   # WS2812B is MSB-first
    p0.cfg_init(pc=0, val=0, oe=1)                           # uio[0] push-pull, idle LOW
    p0.label("next_bit")
    p0.jmp(a.JMP_OSR_NOT_EMPTY, "emit_bit")
    p0.ring_op(a.RING_PULL)          # blocks with the line LOW until PEC1 delivers a byte (+1 clk)
    p0.label("emit_bit")
    p0.set_pins(mask=1, val=1)       # rising edge
    p0.sleep(s_hi0)
    p0.out(a.OUT_PINS_VAL, width=1, pin=0)   # bit 0: falls here (T0H); bit 1: stays HIGH
    p0.sleep(s_hi1)
    p0.set_pins(mask=1, val=0)       # bit 1 falls here (T1H)
    p0.sleep(s_lo)
    p0.jmp(a.JMP_ALWAYS, "next_bit")

    # ---- PEC1: 10BASE-T Manchester RX ------------------------------------------
    half = cycles(ETH_HALF_BIT_NS, clk_mhz, what="10BASE-T half-bit")
    _need(half == 3, f"demo 1 PEC1 loop is scheduled for 3-clock half-bits; got {half} at {clk_mhz} MHz")
    hdr_bits = hdr_bytes * 8
    rgb_bits = rgb_bytes * 8
    _need(1 <= hdr_bits <= 256 and 1 <= rgb_bits <= 256, "header/payload must be 1..32 bytes")

    p1 = a.LaneProgram(lane=1)
    # sync_bypass=False: the PHY is asynchronous to the chip clock, keep the 2-FF synchronizer.
    p1.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=False)
    p1.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True, magic=0xDEBB20E3)
    p1.cfg_match(val=0xD5, mask=0xFF)
    p1.cfg_init(pc=0, val=0, oe=0)
    # pins: 0 = Manchester data, 1 = carrier sense
    for st in range(4):
        for sym in range(4):
            lvl, carrier = sym & 1, (sym >> 1) & 1
            if carrier == 0:
                w = a.pack_reflex(0, exit_loop=True)
            elif st in (0, 1):
                w = a.pack_reflex(2 | lvl)                          # capture -> armed(lvl)
            elif lvl == (st & 1):
                w = a.pack_reflex(st)                               # no transition yet
            else:
                w = a.pack_reflex(0, emit=True, bit=lvl, exit_loop=True)  # mid-bit edge
            p1.set_reflex_entry(st, sym, w)

    # Comments give the cycle of each instruction relative to the emit cycle t.
    p1.label("idle")
    p1.wait_pin(1, 1)                                   # carrier sense
    p1.set_rstate(0)
    p1.ring_op(a.RING_CLR_ISR)
    p1.set_y(rgb_bits - 1)
    p1.label("hunt")                                    # preamble + SFD hunt
    p1.reflex_step(pin_base=0, exit_on_match=True, clr_on_match=True)   # t
    p1.jmp(a.JMP_MATCH_HIT, "found")                    # t+1
    p1.jmp(a.JMP_PIN1_LO, "idle")                       # t+2 carrier lost
    p1.jmp(a.JMP_ALWAYS, "hunt")                        # t+3 -> capture at t+4
    p1.label("found")
    p1.crc_op(a.CRC_RESET)                              # t+2
    p1.set_x(hdr_bits - 1)                              # t+3
    p1.label("strip")                                   # header: CRC only, not forwarded
    p1.reflex_step(pin_base=0, crc=True)                # t (capture at t+4 of previous bit)
    p1.ring_op(a.RING_CLR_ISR, delay=1)                 # t+1, t+2
    p1.jmp(a.JMP_X_DEC, "strip")                        # t+3
    p1.label("bridge")                                  # RGB payload -> Ring B (auto-push per byte)
    p1.reflex_step(pin_base=0, crc=True, auto_push=True)
    p1.jmp(a.JMP_Y_DEC, "bridge", delay=2)              # t+1..t+3
    p1.label("fcs")                                     # FCS (and anything else) until carrier drops
    p1.reflex_step(pin_base=0, crc=True)
    p1.jmp(a.JMP_PIN1_LO, "done")                       # t+1
    p1.jmp(a.JMP_ALWAYS, "fcs", delay=1)                # t+2, t+3
    p1.label("done")
    p1.crc_op(a.CRC_CHECK)
    p1.halt()
    return p0, p1


# ---------------------------------------------------------------------------
# Demo 2: Nintendo Joybus -> UART
# ---------------------------------------------------------------------------
def uart_bit_clks(baud: int = UART_BAUD, clk_mhz: float = F_CLK_MHZ) -> int:
    return cycles(1e9 / baud, clk_mhz, what=f"UART bit at {baud} baud")


def demo2_joybus_to_uart(poll_cmd: int = 0x01, reply_bytes: int = 4, clk_mhz: float = F_CLK_MHZ,
                         uart_baud: int = UART_BAUD) -> Tuple[a.LaneProgram, a.LaneProgram]:
    """PEC0 speaks Nintendo's open-drain Joybus (1 us / 3 us low pulses, 4 us bits):
    sends the 8-bit poll command plus the 1 us console stop bit, then releases the
    wire and decodes the controller reply, auto-pushing each byte into Ring A.
    PEC1 streams the same slots out as 8N1 UART at `uart_baud`."""
    us = cycles(JOY_SHORT_NS, clk_mhz, what="Joybus 1 us")
    _need(cycles(JOY_LONG_NS, clk_mhz) == 3 * us and cycles(JOY_BIT_NS, clk_mhz) == 4 * us,
          "Joybus timing must be 1:3:4")
    p0 = a.LaneProgram(lane=0)
    # The controller is asynchronous: keep the 2-FF input synchronizer.
    p0.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=False, sync_bypass=False)
    p0.cfg_init(pc=0, val=0, oe=0)                         # open-drain idle: released HIGH

    p0.ring_op(a.RING_LOAD_IMM, poll_cmd)                 # command from an immediate (no host push)
    p0.set_x(7)
    p0.label("tx_bit")
    p0.set_oe(mask=1, oe=1)                                # pull LOW: start of bit
    p0.sleep(us - 1)                                       # 1 us LOW
    p0.out(a.OUT_PINS_OD, width=1, pin=0)                  # bit 1 releases now; bit 0 stays LOW
    p0.sleep(2 * us - 1)                                   # 3 us LOW total for a 0
    p0.set_oe(mask=1, oe=0)                                # release
    p0.sleep(us - 2)                                       # + JMP = 4 us bit period
    p0.jmp(a.JMP_X_DEC, "tx_bit")

    p0.set_oe(mask=1, oe=1)                                # console stop bit: 1 us LOW
    p0.sleep(us - 1)
    p0.set_oe(mask=1, oe=0)

    p0.set_x(reply_bytes * 8 - 1)
    p0.label("rx_bit")
    p0.wait_edge(0, rising=False)                          # every bit starts with a falling edge
    p0.sleep(2 * us - 5)                                   # sample ~2 us after it (0 = LOW, 1 = HIGH)
    p0.inp(a.IN_PINS, width=1, pin=0, auto_push=True)
    p0.jmp(a.JMP_X_DEC, "rx_bit")
    p0.halt(release_oe=True)

    bit = uart_bit_clks(uart_baud, clk_mhz)
    _need(bit >= 4, f"UART TX loop needs >= 4 clocks per bit, got {bit}")
    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True)
    p1.cfg_init(pc=0, val=1, oe=1)                         # uio[4] UART TX idle HIGH
    p1.label("next_byte")
    p1.ring_op(a.RING_PULL)
    p1.set_pins(mask=1, val=0)                             # START (set_pins + sleep + set_x = 1 bit)
    p1.sleep(bit - 2)
    p1.set_x(7)
    p1.label("u_bit")
    p1.out(a.OUT_PINS_VAL, width=1, pin=0)                 # OUT + sleep + JMP = 1 bit
    p1.sleep(bit - 2)
    p1.jmp(a.JMP_X_DEC, "u_bit")
    p1.set_pins(mask=1, val=1)                             # STOP (+ sleep + JMP + PULL = 1 bit)
    p1.sleep(bit - 3)
    p1.jmp(a.JMP_ALWAYS, "next_byte")
    return p0, p1


# ---------------------------------------------------------------------------
# Demo 3: ASIC-to-ASIC Manchester fault injector
# ---------------------------------------------------------------------------
DEMO3_PREAMBLE_BYTES = 7
DEMO3_PAYLOAD = 0xA3
DEMO3_PAYLOAD_BYTES = 4


def demo3_eth_fuzzer_rx(clk_mhz: float = F_CLK_MHZ) -> a.LaneProgram:
    """PEC0: continuous 10 Mb/s Manchester RX + CRC-32 + coding-violation monitor.
    Logs one status byte per frame into Ring A, {crc_ok, reflex_err, stuff_err,
    match(SFD seen), rstate[1:0], rx_overrun, tx_underrun}, then re-arms.
    Uses the per-half-bit CDR decoder because it must flag Manchester violations.
    Inputs come from PEC1 on the same clock, so the CDR's late sampling point is
    deterministic here (it would not be for an asynchronous PHY; see demo 1)."""
    half = cycles(ETH_HALF_BIT_NS, clk_mhz, what="10BASE-T half-bit")
    _need(half >= 3, "Manchester RX needs >= 3 clocks per half-bit")
    p0 = a.LaneProgram(lane=0)
    p0.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=False)
    p0.cfg_cdr(period=half, pin=0, edge_en=True)
    p0.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True, magic=0xDEBB20E3)
    p0.cfg_match(val=0xD5, mask=0xFF)
    p0.cfg_init(pc=0, val=0, oe=0)
    _load_cdr_manchester_table(p0)

    p0.label("wait_frame")
    p0.wait_pin(1, 1)                                      # carrier sense
    p0.set_rstate(0)                                       # clears rstate + reflex_err
    p0.ring_op(a.RING_CLR_ISR)
    p0.match(0xD5)                                         # ISR is 0 -> clears the SFD flag per frame
    # SFD hunt. A preamble phase error exits with err; re-entering costs 5 clocks, which
    # skips one half-bit and flips the half-bit pairing (re-lock).
    p0.reflex_step(pin_base=0, use_cdr=True, stay_loop=True, exit_on_match=True, clr_on_match=True)
    p0.jmp(a.JMP_ERR_FLAG, "wait_frame")
    p0.crc_op(a.CRC_RESET)                                 # next CDR mid-tick is 3 clocks after SFD
    # Decode until carrier drop (exit) or a coding violation (err + exit).
    p0.reflex_step(pin_base=0, use_cdr=True, crc=True, stay_loop=True)
    p0.crc_op(a.CRC_CHECK)
    p0.inp(a.IN_STATUS, width=8, auto_push=False)
    p0.ring_op(a.RING_PUSH)
    p0.wait_pin(1, 0)                                      # wait for carrier idle
    p0.jmp(a.JMP_ALWAYS, "wait_frame")
    return p0


def demo3_eth_fuzzer_tx(fault_mode: str = "clean", clk_mhz: float = F_CLK_MHZ) -> a.LaneProgram:
    """PEC1: firmware Manchester transmitter + fault injector, exact half-bit timing.

    Frame: 7 x 0x55 preamble, SFD 0xD5, 4 x 0xA3 payload, 4-byte FCS from the
    hardware CRC-32 engine (fed with the transmitted payload bits).
      'clean'      valid frame
      'crc_flip'   the final FCS bit is inverted on the wire (OSR is inverted
                   before its last bit), i.e. a genuine 1-bit FCS error
      'manch_viol' after the payload the line is held HIGH for 3 half-bits
                   (illegal 1,1 Manchester symbol), no FCS

    Byte boundaries cost no extra time: each byte segment is
        SRC (LOAD_IMM / CRC_POP_OSR); L: OUT first-half; [counter slots]; M: OUT second-half;
        JMP OSR_EMPTY next_SRC; JMP L
    so both the in-byte path and the byte-boundary path spend exactly 2 instructions
    between the second half of one bit and the first half of the next.
    """
    _need(fault_mode in ("clean", "crc_flip", "manch_viol"), f"unknown fault_mode {fault_mode}")
    h = cycles(ETH_HALF_BIT_NS, clk_mhz, what="10BASE-T half-bit")
    _need(3 <= h <= 8, f"TX schedule supports 3..8 clocks per half-bit, got {h}")
    d = h - 3                                              # spare cycles per half-bit beyond 3
    pre_iters = DEMO3_PREAMBLE_BYTES * 4                   # preamble loop emits 2 bits per pass
    pay_bits = DEMO3_PAYLOAD_BYTES * 8

    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True)
    p1.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True)
    p1.cfg_init(pc=0, val=0, oe=0b0011)                    # pin0 = Manchester, pin1 = carrier

    def first_half(**kw):                                  # OUT_MANCH imm[5]=0: drive !bit, keep OSR
        p1.out(a.OUT_MANCH, width=1, pin=0, crc=False, **kw)

    def second_half(crc: bool, **kw):                      # OUT_MANCH imm[5]=1: drive bit, shift OSR
        p1.out(a.OUT_MANCH, width=1, pin=4, crc=crc, **kw)

    p1.crc_op(a.CRC_RESET)
    p1.ring_op(a.RING_LOAD_IMM, 0xD5)                      # SFD waits in OSR during the preamble
    p1.set_y(pay_bits - 1)                                 # payload bit counter
    p1.set_x(pre_iters - 1)                                # preamble pass counter
    p1.set_pins(mask=0b11, val=0b10, delay=h - 1)          # carrier up, first half of bit 0 (=0)
    # Preamble 0x55 x7 LSB-first = 1,0,1,0...: a square wave toggling at each mid-bit.
    p1.label("pre")
    p1.set_pins(mask=0b01, val=0b01)                       # mid of a '1'
    p1.sleep(2 * h - 1)
    p1.set_pins(mask=0b01, val=0b00)                       # mid of a '0'
    p1.sleep(2 * h - 2)
    p1.jmp(a.JMP_X_DEC, "pre")                             # falls into the SFD's first second-half
    # SFD segment (entered mid-bit; its first half equals the preamble's last level).
    p1.label("sfd_m")
    second_half(crc=False)                                 # c
    p1.jmp(a.JMP_OSR_EMPTY, "pay_src")                     # c+1
    p1.nop(delay=d)                                        # c+2
    first_half(delay=h - 2)                                # c+h
    p1.jmp(a.JMP_ALWAYS, "sfd_m")                          # c+2h-1
    # Payload: 4 identical bytes, Y counts bits so the last bit leaves without overhead.
    p1.label("pay_src")
    p1.ring_op(a.RING_LOAD_IMM, DEMO3_PAYLOAD, delay=d)    # c+2
    p1.label("pay_l")
    first_half(delay=d)                                    # a
    p1.jmp(a.JMP_Y_DEC, "pay_a")                           # a+h-2
    p1.jmp(a.JMP_ALWAYS, "pay_last")                       # a+h-1 (last payload bit)
    p1.label("pay_a")
    p1.set_x(32 - 2)                                       # a+h-1 (arms the FCS bit counter)
    second_half(crc=True)                                  # c = a+h
    p1.jmp(a.JMP_OSR_EMPTY, "pay_src")                     # c+1
    p1.jmp(a.JMP_ALWAYS, "pay_l", delay=d)                 # c+2
    p1.label("pay_last")
    if fault_mode == "manch_viol":
        second_half(crc=True, delay=h - 1)                 # c .. c+h-1
        p1.set_pins(mask=0b01, val=0b01)                   # c+h: hold HIGH for 3 half-bits
        p1.sleep(3 * h - 1)
        p1.set_pins(mask=0b11, val=0b00)                   # drop carrier
        p1.halt()
        return p1
    second_half(crc=True, delay=1)                         # c, c+1 -> FCS source at c+2
    # FCS: 4 x CRC_POP_OSR (inverted), X stops the loop before the final bit.
    p1.label("fcs_src")
    p1.crc_op(a.CRC_POP_OSR, invert=True, delay=d)
    p1.label("fcs_l")
    first_half(delay=d)
    p1.jmp(a.JMP_X_DEC, "fcs_a")
    p1.jmp(a.JMP_ALWAYS, "fcs_last")
    p1.label("fcs_a")
    p1.nop()
    second_half(crc=False)
    p1.jmp(a.JMP_OSR_EMPTY, "fcs_src")
    p1.jmp(a.JMP_ALWAYS, "fcs_l", delay=d)
    p1.label("fcs_last")
    second_half(crc=False, delay=h - 2)                    # FCS bit 30; OSR[0] now holds bit 31
    if fault_mode == "crc_flip":
        p1.mov(0, 0, mod=1)                                # OSR <- ~OSR: inverts FCS bit 31
    else:
        p1.nop()
    first_half(delay=h - 1)                                # FCS bit 31
    second_half(crc=False, delay=h - 1)
    p1.set_pins(mask=0b11, val=0b00)                       # end of frame: carrier + line LOW
    p1.halt()
    return p1


# ---------------------------------------------------------------------------
# Demo 4: hitless role swap (passive sniffer -> active responder)
# ---------------------------------------------------------------------------
def _uart_tx_imm(p: a.LaneProgram, byte: int, bit: int, tag: str) -> None:
    p.ring_op(a.RING_LOAD_IMM, byte)
    p.set_pins(mask=1, val=0)                              # START
    p.sleep(bit - 2)
    p.set_x(7)
    p.label(tag)
    p.out(a.OUT_PINS_VAL, width=1, pin=0)
    p.sleep(bit - 2)
    p.jmp(a.JMP_X_DEC, tag)
    p.set_pins(mask=1, val=1)                              # STOP (+ sleep + next LOAD = 1 bit)
    p.sleep(bit - 2)


def demo4_hitless_sniffer_to_responder(magic_byte: int = 0xA5, clk_mhz: float = F_CLK_MHZ,
                                       baud: int = UART_BAUD) -> Tuple[a.LaneProgram, a.LaneProgram]:
    """PEC0 starts as a passive (oe=0) 8N1 UART sniffer on uio[1], logging every byte to
    Ring A. When it decodes magic_byte it raises EVENT[3]; hardware hitless_arm stops
    PEC0 and starts PEC1 on the next clock (one core clock, 16.67 ns at 60 MHz). PEC1
    then drives the 2-byte reply 0xCA 0xFE on uio[4] with no host involvement."""
    bit = uart_bit_clks(baud, clk_mhz)
    _need(bit >= 4, f"UART sniffer needs >= 4 clocks per bit, got {bit}")
    mid = int(round(1.5 * bit))
    p0 = a.LaneProgram(lane=0)
    # The bus is asynchronous: keep the 2-FF synchronizer (adds the same 2 clocks to
    # start detection and sampling, so the 1.5-bit sample point is unchanged).
    p0.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=False)
    p0.cfg_init(pc=0, val=0, oe=0)                         # listen-only
    p0.label("sniff_next")
    p0.wait_pin(1, 0)                                      # START bit
    p0.sleep(mid - 2)                                      # + set_x + IN -> sample at 1.5 bits
    p0.set_x(7)
    p0.label("rx_loop")
    p0.inp(a.IN_PINS, width=1, pin=1, auto_push=True)      # log byte to Ring A
    p0.sleep(bit - 2)
    p0.jmp(a.JMP_X_DEC, "rx_loop")
    p0.wait_pin(1, 1)                                      # STOP bit
    p0.match(magic_byte)
    p0.jmp(a.JMP_MATCH_HIT, "trigger_swap")
    p0.jmp(a.JMP_ALWAYS, "sniff_next")
    p0.label("trigger_swap")
    p0.event(0x8)                                          # EVENT[3] -> hitless swap
    p0.halt(release_oe=True)

    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True)
    p1.cfg_init(pc=0, val=1, oe=1)                         # uio[4] active, idle HIGH
    p1.sleep(bit)                                          # one bit of idle before START
    _uart_tx_imm(p1, 0xCA, bit, "r0")
    _uart_tx_imm(p1, 0xFE, bit, "r1")
    p1.halt()
    return p0, p1


if __name__ == "__main__":
    print(f"Core clock {F_CLK_MHZ} MHz ({clk_ns():.3f} ns/cycle)")
    progs = [
        ("Demo1 PEC0 (WS2812B)", demo1_eth_to_ws2812b()[0]),
        ("Demo1 PEC1 (ETH strip+CRC32)", demo1_eth_to_ws2812b()[1]),
        ("Demo2 PEC0 (Joybus TX+RX)", demo2_joybus_to_uart()[0]),
        ("Demo2 PEC1 (UART TX)", demo2_joybus_to_uart()[1]),
        ("Demo3 PEC0 (Manchester RX)", demo3_eth_fuzzer_rx()),
        ("Demo3 PEC1 (TX clean)", demo3_eth_fuzzer_tx("clean")),
        ("Demo3 PEC1 (TX crc_flip)", demo3_eth_fuzzer_tx("crc_flip")),
        ("Demo3 PEC1 (TX manch_viol)", demo3_eth_fuzzer_tx("manch_viol")),
        ("Demo4 PEC0 (passive sniffer)", demo4_hitless_sniffer_to_responder()[0]),
        ("Demo4 PEC1 (active responder)", demo4_hitless_sniffer_to_responder()[1]),
    ]
    for name, pr in progs:
        s = pr.stats()
        print(f"{name:<32} {s['instructions']:>2}/48 instrs ({s['imem_util_pct']:>4.1f}%) | "
              f"rfx={s['reflex_entries']:>2} | load={s['loader_clocks_4bit']:>3} clks")
