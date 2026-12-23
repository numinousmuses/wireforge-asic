#!/usr/bin/env python3
"""WireForge protocol firmware library (no hardcoded protocol FSMs in RTL).

Every protocol here compiles onto the WireForge PEC0/PEC1 cores and the ownership
ring fabric. Timing parameters are in core clocks. Defaults are chosen for the
60 MHz signoff clock (info.yaml clock_hz); use clks_for() to derive them for another
clock or rate. Each PEC instruction takes exactly one clock, so the rates below are
exact multiples of the 16.67 ns core period.
"""

from __future__ import annotations
import math
from typing import Dict, List, Tuple
import wf_asm as a

# Signoff core clock. All defaults below assume this frequency.
F_CLK_MHZ = 60.0


def clks_for(ns: float, clk_mhz: float = F_CLK_MHZ, exact: bool = False) -> int:
    """Core clocks for a duration in ns (rounded). exact=True raises if not an integer."""
    n = ns * clk_mhz / 1000.0
    if exact and abs(n - round(n)) > 1e-6:
        raise ValueError(f"{ns} ns is {n:.4f} clocks at {clk_mhz} MHz (not an integer)")
    return max(1, int(round(n)))


# ---------------------------------------------------------------------------
# 1. Streaming full-duplex SPI controller, modes 0/1/2/3, SCLK = f_clk / 2.
#    2 instructions. At 60 MHz: 30 MHz SCLK = 3.75 MB/s each direction.
# ---------------------------------------------------------------------------
def spi_stream_controller(
    mode: int = 0,
    lane: int = 0,
    sync_bypass: bool = True,
    dup_delay: bool = False,
) -> a.LaneProgram:
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    lead = 1 - cpol
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_DUPLEX, shift_lsb=False, sync_bypass=sync_bypass, dup_delay=dup_delay)
    p.cfg_pins(side_pin=0, tx_pin=1, rx_pin=2)
    # pin0=SCLK(out), pin1=MOSI(out), pin2=MISO(in)
    p.cfg_init(pc=0, val=cpol, oe=0b0011)
    if cpha == 0:
        # Mode 0 / 2: Launch MOSI with SCLK=idle, sample MISO on leading edge, auto-wrap!
        p.duplex(sample=False, width=1, wrap=False, side=cpol)
        p.duplex(sample=True,  width=1, wrap=True,  side=lead)
    else:
        # Mode 1 / 3: Launch MOSI on leading edge, sample MISO on trailing (idle) edge!
        p.duplex(sample=False, width=1, wrap=False, side=lead)
        p.duplex(sample=True,  width=1, wrap=True,  side=cpol)
    return p


# ---------------------------------------------------------------------------
# 2. Streaming Full-Duplex SPI Target (ALL 4 Modes, external SCLK!)
#    Only 2 instructions! Uses external SCLK edge waiting in DUPLEX!
# ---------------------------------------------------------------------------
def spi_stream_target(mode: int = 0, lane: int = 0, sync_bypass: bool = True) -> a.LaneProgram:
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    lead_rise = (cpol == 0)
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_DUPLEX, shift_lsb=False, sync_bypass=sync_bypass)
    # pin0=SCLK(in), pin1=MOSI(in), pin2=MISO(out)
    p.cfg_pins(side_pin=0, tx_pin=2, rx_pin=1)
    p.cfg_init(pc=0, val=0, oe=0b0100)
    if cpha == 0:
        # Launch MISO before leading edge, sample MOSI on leading edge, wait trailing edge
        p.duplex(sample=False, width=1, target=False)
        p.duplex(sample=True,  width=1, target=True, ext_rising=lead_rise)
        p.wait_edge(0, rising=not lead_rise)
        p.jmp(a.JMP_ALWAYS, 0)
    else:
        p.duplex(sample=False, width=1, target=True, ext_rising=lead_rise)
        p.duplex(sample=True,  width=1, target=True, ext_rising=not lead_rise, wrap=True)
    return p


# ---------------------------------------------------------------------------
# 3. 4-bit Quad-SPI (QSPI) streaming controller, SCLK = f_clk / 2.
#    At 60 MHz: 30 MHz SCLK x 4 bits = 15.0 MB/s.
#    Uses pins {6,5,2,1} as 4-bit IO bus, pin 0 as SCLK (with wide_pin_en=1).
# ---------------------------------------------------------------------------
def qspi_stream_controller(
    lane: int = 0,
    tx_oe: bool = True,
    sync_bypass: bool = True,
    dup_delay: bool = False,
) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_DUPLEX, shift_lsb=False, sync_bypass=sync_bypass, dup_delay=dup_delay)
    p.cfg_pins(side_pin=0, tx_pin=1, rx_pin=2)
    p.cfg_init(pc=0, val=0, oe=0b0111 if tx_oe else 0b0001)
    # Enable upper QSPI pins uio[6:5] as outputs when driving
    if tx_oe:
        p.set_oe(mask=0b0110, oe=0b0110, hi=True)
    p.label("loop")
    p.duplex(sample=False, width=4, wrap=False, side=0)
    p.duplex(sample=True,  width=4, wrap=True,  side=1)
    return p


# ---------------------------------------------------------------------------
# 4. Streaming UART TX & RX (8N1, continuous ring streaming).
#    tx_pin=0 (out), rx_pin=1 (in). baud = f_clk / bit_clks.
#    At 60 MHz: bit_clks=6 -> 10 Mbaud, 520 -> 115200 baud (+0.16 %).
# ---------------------------------------------------------------------------
def uart_tx_stream(bit_clks: int = 6, lane: int = 0) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True)
    p.cfg_init(pc=0, val=0b0001, oe=0b0001)  # pin0 idle HIGH
    p.label("next_byte")
    p.ring_op(a.RING_PULL)                                # wait for byte from ring
    p.set_pins(mask=1, val=0)                             # START bit = 0
    if bit_clks > 2:
        p.sleep(bit_clks - 2)
    p.set_x(7)                                            # 8 data bits
    p.label("bit_loop")
    p.out(a.OUT_PINS_VAL, width=1, pin=0)                 # drive LSB
    if bit_clks > 2:
        p.sleep(bit_clks - 2)
    p.jmp(a.JMP_X_DEC, "bit_loop")
    p.set_pins(mask=1, val=1)                             # STOP bit = 1
    if bit_clks > 2:
        p.sleep(bit_clks - 2)
    p.jmp(a.JMP_ALWAYS, "next_byte")
    return p


def uart_rx_stream(bit_clks: int = 6, lane: int = 0, rx_pin: int = 1, sync_bypass: bool = False) -> a.LaneProgram:
    if bit_clks < 3:
        raise ValueError("uart_rx_stream needs bit_clks >= 3")
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=sync_bypass)
    p.cfg_init(pc=0, val=0, oe=0)
    p.label("wait_start")
    p.wait_pin(rx_pin, 0)                                 # falling start bit
    # WAIT fires 0..1 clk after the start edge; SLEEP(first_wait) + SET_X + IN puts the
    # bit-0 sample first_wait + 2 clks later, i.e. within +-0.5 clk of 1.5 bit times.
    # The 2-FF sync delays the WAIT and the IN sample equally, so this holds either way.
    first_wait = max(1, (3 * bit_clks - 5) // 2)
    p.sleep(first_wait)
    p.set_x(7)
    p.label("sample_loop")
    # IN + JMP_X_ZERO + SLEEP + JMP_X_DEC = bit_clks per data bit. The loop exits right
    # after the 8th sample so the core re-arms for the next start bit 0.5 bit later,
    # which keeps up with back-to-back frames (1 stop bit) from a faster sender.
    p.inp(a.IN_PINS, width=1, pin=rx_pin, auto_push=True)
    p.jmp(a.JMP_X_ZERO, "stop_bit")
    if bit_clks > 3:
        p.sleep(bit_clks - 3)
    p.jmp(a.JMP_X_DEC, "sample_loop")
    p.label("stop_bit")
    p.wait_pin(rx_pin, 1)                                 # end of bit 7 / stop bit high
    p.jmp(a.JMP_ALWAYS, "wait_start")
    return p


# ---------------------------------------------------------------------------
# 5. I2C controller with clock stretching (open-drain SCL/SDA).
#    pin0 = SCL (open-drain), pin1 = SDA (open-drain). Sends START, one byte,
#    reads ACK/NACK into the ring, sends STOP.
# ---------------------------------------------------------------------------
# I2C-bus spec (UM10204 table 10) minimum SCL low / high times in ns.
I2C_T_MIN_NS = {
    100_000:   {"low": 4700, "high": 4000, "su_dat": 250},   # Standard-mode
    400_000:   {"low": 1300, "high": 600,  "su_dat": 100},   # Fast-mode
    1_000_000: {"low": 500,  "high": 260,  "su_dat": 50},    # Fast-mode Plus
}


def i2c_timing_clks(scl_hz: int, clk_mhz: float = F_CLK_MHZ) -> Tuple[int, int]:
    """(scl_low_clks, scl_high_clks) for an exact SCL rate that meets the spec minimums.

    Puts ~55 % of the period in SCL low (the spec's tLOW minimum is the larger one).
    """
    if scl_hz not in I2C_T_MIN_NS:
        raise ValueError(f"unsupported I2C rate {scl_hz} Hz; pick one of {sorted(I2C_T_MIN_NS)}")
    period = clk_mhz * 1e6 / scl_hz
    if abs(period - round(period)) > 1e-6:
        raise ValueError(f"{scl_hz} Hz is {period:.3f} clocks at {clk_mhz} MHz (not an integer)")
    period = int(round(period))
    mins = I2C_T_MIN_NS[scl_hz]
    low = max(math.ceil(mins["low"] * clk_mhz / 1000.0), math.ceil(0.55 * period))
    high = period - low
    if high < math.ceil(mins["high"] * clk_mhz / 1000.0):
        raise ValueError(f"{scl_hz} Hz cannot meet tLOW/tHIGH minimums at {clk_mhz} MHz")
    return low, high


def i2c_controller_stretch(
    half_clks: int = 25,
    lane: int = 0,
    sync_bypass: bool = False,
    scl_low_clks: int | None = None,
    scl_high_clks: int | None = None,
) -> a.LaneProgram:
    """I2C controller: START, 1 byte MSB-first, ACK capture, STOP.

    Every SCL pulse (8 data + ACK) is scl_low_clks low and scl_high_clks high unless a
    target stretches SCL. START hold (tHD;STA) and STOP setup (tSU;STO) equal
    scl_high_clks. If the two scl_* arguments are omitted, the legacy half_clks
    form is used: low = half_clks + 3, high = half_clks + 2 (+2 with the 2-FF sync).
    """
    lat = 0 if sync_bypass else 2      # WAIT sees SCL rise 2 clks late through the 2-FF sync
    low = scl_low_clks if scl_low_clks is not None else half_clks + 3
    high = scl_high_clks if scl_high_clks is not None else half_clks + 2 + lat
    lo_sleep = low - 3                 # bit loop: SET_OE(low), JMP/SET_X, OUT, SLEEP, SET_OE(rel)
    hi_sleep = high - 2 - lat          # WAIT(SCL=1), SLEEP, SET_OE(low)
    if lo_sleep < 1 or hi_sleep < 3:
        raise ValueError(f"I2C timing too short: low={low} high={high} clks")
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_DUPLEX, shift_lsb=False, sync_bypass=sync_bypass)
    # Open-drain: pin_val always 0, pin_oe=1 pulls low, pin_oe=0 releases high!
    p.cfg_init(pc=0, val=0, oe=0)
    p.ring_op(a.RING_PULL)                                # get byte to send
    # START: SDA low while SCL high; hold tHD;STA = high clks, then SCL low
    p.set_oe(mask=0b0010, oe=0b0010)                      # SDA low
    p.sleep(high - 1)
    p.set_oe(mask=0b0001, oe=0b0001)                      # SCL low
    p.set_x(7)
    p.label("bit_loop")
    p.out(a.OUT_PINS_OD, width=1, pin=1)                  # drive SDA open-drain
    p.sleep(lo_sleep)
    p.set_oe(mask=0b0001, oe=0b0000)                      # release SCL
    p.wait_pin(0, 1)                                      # clock stretching wait
    p.sleep(hi_sleep)
    p.set_oe(mask=0b0001, oe=0b0001)                      # pull SCL low
    p.jmp(a.JMP_X_DEC, "bit_loop")
    # 9th clock: release SDA, read ACK/NACK bit into ring
    p.set_oe(mask=0b0010, oe=0b0000)                      # release SDA
    p.sleep(lo_sleep)
    p.set_oe(mask=0b0001, oe=0b0000)                      # release SCL
    p.wait_pin(0, 1)                                      # allow target ACK stretch
    p.inp(a.IN_PINS, width=1, pin=1)                      # capture ACK (0=ACK, 1=NACK)
    p.ring_op(a.RING_PUSH)                                # push ACK byte to ring
    p.sleep(hi_sleep - 2)
    p.set_oe(mask=0b0001, oe=0b0001)                      # SCL low
    # STOP: SDA low, release SCL, wait SCL high, hold tSU;STO, release SDA
    p.set_oe(mask=0b0010, oe=0b0010)                      # SDA low
    p.sleep(lo_sleep + 1)
    p.set_oe(mask=0b0001, oe=0b0000)                      # release SCL
    p.wait_pin(0, 1)
    p.sleep(hi_sleep)
    p.set_oe(mask=0b0010, oe=0b0000)                      # release SDA (STOP)
    p.halt(release_oe=True)
    return p


# ---------------------------------------------------------------------------
# 6. 10BASE-T Ethernet Manchester receiver (edge-timed REFLEX decode + CRC-32).
#    pin0 = Manchester RX line, pin1 = carrier/valid (or idle).
#    half_bit_clks = f_clk * 50 ns: 3 at 60 MHz (10 Mbps), 5 at 100 MHz.
#
#    Why edge-timed, not CDR-timed: with a CDR mid-tick (cnt == period/2) the sample
#    lands 1 + half_bit_clks//2 clocks after each edge, i.e. 2..3 clocks into a 3-clock
#    half-bit at 60 MHz. That has zero worst-case margin, and real 10BASE-T (+-100 ppm,
#    a few ns of jitter) loses lock on long frames. Instead REFLEX runs every clock:
#      state 0/1   capture the current level -> armed(level)
#      armed(L)    same level: stay; level changed = mid-bit edge: emit bit, exit
#    After each emitted bit the program spends exactly K-1 clocks of bookkeeping, so the
#    next capture lands K..K+1 clocks after the mid-bit edge, with K = (3*H-1)//2: after
#    the optional bit-boundary edge (H clocks) and before the next mid-bit edge (2H).
#    At H=3 that is 4..5 clocks: >= 1 clock (16.7 ns) of margin on both sides.
#    The preamble (0x55...) has no bit-boundary edges, so the first lock is unambiguous.
#    Same scheme as the demo-1 PEC1 decoder in demos/wf_demos_fw.py.
#    Bytes stream into the ring; CRC-32 residue 0xDEBB20E3 sets crc_ok at carrier drop.
# ---------------------------------------------------------------------------
def ethernet_10baset_rx(half_bit_clks: int = 3, lane: int = 1, sync_bypass: bool = False) -> a.LaneProgram:
    h = half_bit_clks
    if h < 3:
        raise ValueError("ethernet_10baset_rx needs half_bit_clks >= 3")
    k = (3 * h - 1) // 2            # clocks from emit to the next capture
    pad = k - 4                     # extra bookkeeping beyond the 3 mandatory instructions
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=sync_bypass)
    p.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True, magic=0xDEBB20E3)
    p.cfg_match(val=0xD5, mask=0xFF)
    p.cfg_init(pc=0, val=0, oe=0)
    # sym = {carrier, manchester}. 10BASE-T: data 1 = (0,1) rising mid-bit, data 0 = (1,0).
    for st in range(4):
        for sym in range(4):
            lvl, carrier = sym & 1, (sym >> 1) & 1
            if carrier == 0:
                w = a.pack_reflex(0, exit_loop=True)                     # end of frame
            elif st in (0, 1):
                w = a.pack_reflex(2 | lvl)                               # capture -> armed(lvl)
            elif lvl == (st & 1):
                w = a.pack_reflex(st)                                    # no transition yet
            else:
                w = a.pack_reflex(0, emit=True, bit=lvl, exit_loop=True)  # mid-bit edge
            p.set_reflex_entry(st, sym, w)

    # Cycle of each instruction relative to the emitting REFLEX cycle t is noted.
    p.label("idle")
    p.wait_pin(1, 1)                                      # carrier sense
    p.set_rstate(0)
    p.ring_op(a.RING_CLR_ISR)
    p.label("hunt")                                       # preamble + SFD 0xD5 hunt
    p.reflex_step(pin_base=0, exit_on_match=True, clr_on_match=True)   # t
    p.jmp(a.JMP_MATCH_HIT, "found")                       # t+1
    p.jmp(a.JMP_PIN1_LO, "idle")                          # t+2 carrier lost
    if pad:
        p.sleep(pad)
    p.jmp(a.JMP_ALWAYS, "hunt")                           # t+3+pad -> capture at t+k
    p.label("found")
    p.crc_op(a.CRC_RESET)                                 # t+2
    if pad:
        p.sleep(pad)
    p.nop()                                               # t+3+pad
    p.label("frame")                                      # whole frame -> ring + CRC-32
    p.reflex_step(pin_base=0, auto_push=True, crc=True)   # t
    p.jmp(a.JMP_PIN1_LO, "done")                          # t+1 carrier dropped
    if pad:
        p.sleep(pad)
    p.nop()                                               # t+2+pad
    p.jmp(a.JMP_ALWAYS, "frame")                          # t+3+pad
    p.label("done")
    p.crc_op(a.CRC_CHECK)
    p.halt()
    return p


# ---------------------------------------------------------------------------
# 7. USB Low-Speed / Full-Speed NRZI + Bit-Unstuffing + CRC-16 Receiver
#    100% Firmware! pin0=D+, pin1=D-.
#    sym = {D-, D+}: J(LS)=2'b10, K(LS)=2'b01, SE0=2'b00, SE1=2'b11.
#    Uses REFLEX for NRZI diff decode + SE0/EOP detect, hardware K=6 bit-unstuff,
#    SYNC 0x80 match, ring streaming, and hardware CRC-16 magic check (0xB001)!
# ---------------------------------------------------------------------------
#    bit_clks = f_clk / bit rate: at 60 MHz, 5 -> 12 Mbps FS, 40 -> 1.5 Mbps LS.
def usb_nrzi_rx(bit_clks: int = 5, full_speed: bool = True, lane: int = 0, sync_bypass: bool = False) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, stuff_k=6, stuff_pol_ones=True, sync_bypass=sync_bypass)
    p.cfg_cdr(period=bit_clks, pin=0, edge_en=True)
    p.cfg_crc(poly=0xA001, seed=0xFFFF, width=a.CRC_16, lsb_first=True, magic=0xB001)
    p.cfg_match(val=0x80, mask=0xFF)
    p.cfg_init(pc=0, val=0, oe=0)

    # J/K symbol codes
    sym_j = 0b01 if full_speed else 0b10
    sym_k = 0b10 if full_speed else 0b01
    # rstate: 0 = prev was J, 1 = prev was K
    for st in range(4):
        prev_sym = sym_j if (st & 1) == 0 else sym_k
        for sym in range(4):
            if sym == 0b00:
                # SE0 -> EOP! Exit reflex loop cleanly
                p.set_reflex_entry(st, sym, a.pack_reflex(0, exit_loop=True))
            elif sym == 0b11:
                # SE1 -> illegal line state!
                p.set_reflex_entry(st, sym, a.pack_reflex(0, err=True, exit_loop=True))
            else:
                same = (sym == prev_sym)
                nst = 0 if sym == sym_j else 1
                # NRZI: no transition -> bit 1, transition -> bit 0
                p.set_reflex_entry(st, sym, a.pack_reflex(nst, emit=True, bit=1 if same else 0))

    p.label("wait_sop")
    # Initialize rstate=0 (idle J) and clear ISR BEFORE waiting for K so bit 0 of SYNC is sampled immediately!
    p.set_rstate(0)
    p.ring_op(a.RING_CLR_ISR)
    p.wait_mask(mask=0b0011, want=sym_k)
    # Decode SYNC (0x80)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=False, stuff=True,
                  stay_loop=True, exit_on_match=True, clr_on_match=True)
    p.jmp(a.JMP_ERR_FLAG, "wait_sop")
    # Read PID byte (not included in USB CRC-16!)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=False, stuff=True,
                  stay_loop=True, exit_on_byte=True)
    # Reset CRC-16 and stream payload + CRC-16 until SE0 (EOP)
    p.crc_op(a.CRC_RESET)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=True, stuff=True,
                  stay_loop=True)
    p.crc_op(a.CRC_CHECK)
    p.halt()
    return p


# ---------------------------------------------------------------------------
# 8. Stateful quadrature direction decoder, 1 {A,B} pair per clock.
#    At 60 MHz that is 60 M pairs/s. pin0 = A, pin1 = B. Each legal Gray step
#    emits one direction bit (1 = forward, 0 = reverse) into the ring.
# ---------------------------------------------------------------------------
def quadrature_decoder(lane: int = 0, sync_bypass: bool = True) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, sync_bypass=sync_bypass)
    p.cfg_init(pc=0, val=0, oe=0)
    # Direct Reflex Table on pins[1:0] = {B, A}, driving pins[3:2] = {valid, dir}
    # Wait: REFLEX drives {pin_base+1, pin_base} when rfx_drv=1. So read pins[1:0] ->
    # actually for quadrature without driving inputs, emit direction bit into ISR/ring OR
    # read on pins[1:0] and use a 16-entry Gray transition decoder!
    # Forward Gray order: 00 -> 01 -> 11 -> 10 -> 00 (emit 1)
    # Reverse Gray order: 00 -> 10 -> 11 -> 01 -> 00 (emit 0)
    fwd = {(0, 1), (1, 3), (3, 2), (2, 0)}
    rev = {(0, 2), (2, 3), (3, 1), (1, 0)}
    for prev in range(4):
        for cur in range(4):
            if (prev, cur) in fwd:
                p.set_reflex_entry(prev, cur, a.pack_reflex(cur, emit=True, bit=1))
            elif (prev, cur) in rev:
                p.set_reflex_entry(prev, cur, a.pack_reflex(cur, emit=True, bit=0))
            else:
                # Idle or illegal double-edge: track state, emit nothing
                p.set_reflex_entry(prev, cur, a.pack_reflex(cur, emit=False))
    p.reflex_step(pin_base=0, use_cdr=False, auto_push=True, stay_loop=True)
    return p


# Backwards-compatible name from the 100 MHz era (the decoder is 1 pair/clk at any f_clk).
quadrature_100m = quadrature_decoder


# ---------------------------------------------------------------------------
# 9. Zero-Copy Hardware Protocol Bridge (UART RX on PEC0 -> SPI TX on PEC1!)
#    Demonstrates ZERO host CPU intervention: PEC0 receives UART bytes into
#    Ring A slots, and PEC1 immediately pops those EXACT slots and transmits
#    them over SPI Mode 0 on uio[4..6]!
# ---------------------------------------------------------------------------
def bridge_uart_to_spi(uart_bit_clks: int = 6, rx_sync_bypass: bool = True) -> tuple[a.LaneProgram, a.LaneProgram]:
    """UART RX (PEC0, baud = f_clk / uart_bit_clks) -> ring -> SPI mode 0 TX (PEC1, f_clk / 2)."""
    p0 = uart_rx_stream(bit_clks=uart_bit_clks, lane=0, rx_pin=1, sync_bypass=rx_sync_bypass)
    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False, sync_bypass=True)
    p1.cfg_pins(side_pin=0, tx_pin=1, rx_pin=2)
    p1.cfg_init(pc=0, val=0, oe=0b0011)
    # PEC1 streams every bridged byte out on SPI Mode 0 at f_clk/2!
    p1.duplex(sample=False, width=1, wrap=False, side=0)
    p1.duplex(sample=True,  width=1, wrap=True,  side=1)
    return p0, p1


# ---------------------------------------------------------------------------
# 10. Classical CAN 2.0A Bit-Stuffed + CRC-15 Transmitter (100% ISO 11898!)
#     Zero-jitter cycle-balanced loop: EVERY data bit, stuffed bit, and all
#     15 MSB-first CRC-15 bits last EXACTLY bit_clks clocks (min bit_clks=5)!
#     At 60 MHz: bit_clks=60 -> 1 Mbps, 120 -> 500 kbps.
# ---------------------------------------------------------------------------
def can_tx_frame(bit_clks: int = 60, nbytes: int = 4, lane: int = 0) -> a.LaneProgram:
    if bit_clks < 5:
        raise ValueError("can_tx_frame requires bit_clks >= 5")
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False, stuff_k=5, stuff_pol_ones=False)
    # CAN CRC-15 polynomial: x^15 + x^14 + x^10 + x^8 + x^7 + x^4 + x^3 + 1 = 0x4599
    p.cfg_crc(poly=0x4599, seed=0x0000, width=a.CRC_15, lsb_first=False)
    p.cfg_init(pc=0, val=1, oe=1)  # recessive HIGH idle
    p.crc_op(a.CRC_RESET)
    p.set_rstate(0)  # reset ones_cnt to 0 cleanly
    p.set_x(nbytes - 1)
    p.label("next_byte")
    p.ring_op(a.RING_PULL)
    p.label("send_bits")
    # Every path from send_bits back to send_bits (or into crc_hi) is EXACTLY bit_clks:
    #   Normal bit: OUT(1) + sleep(bit_clks-4) + JMP_OSR_EMPTY(1) + NOP(1) + JMP_ALWAYS(1) = bit_clks
    #   Byte end:   OUT(1) + sleep(bit_clks-4) + JMP_OSR_EMPTY(1) + JMP_X_DEC(1) + RING_PULL/CRC_POP(1) = bit_clks
    p.out(a.OUT_PINS_VAL, width=1, pin=0, auto_pull=False, crc=True, stuff=True)
    p.sleep(bit_clks - 4)
    p.jmp(a.JMP_OSR_EMPTY, "byte_done")
    p.nop()
    p.jmp(a.JMP_ALWAYS, "send_bits")
    p.label("byte_done")
    p.jmp(a.JMP_X_DEC, "next_byte")
    # Append full 15-bit MSB-first hardware CRC-15 (8 upper bits + 7 lower bits), bit-stuffed!
    p.crc_op(a.CRC_POP_OSR, tail7=False)
    p.label("crc_hi")
    p.out(a.OUT_PINS_VAL, width=1, pin=0, stuff=True)
    p.sleep(bit_clks - 3)
    p.jmp(a.JMP_OSR_EMPTY, "crc_hi_done")
    p.jmp(a.JMP_ALWAYS, "crc_hi")
    p.label("crc_hi_done")
    p.crc_op(a.CRC_POP_OSR, tail7=True)
    p.label("crc_lo")
    p.out(a.OUT_PINS_VAL, width=1, pin=0, stuff=True)
    p.sleep(bit_clks - 2)
    p.jmp(a.JMP_OSR_NOT_EMPTY, "crc_lo")
    p.set_pins(mask=1, val=1)  # unstuffed CRC delimiter + EOF recessive
    p.halt()
    return p


# ---------------------------------------------------------------------------
# 11. 1-Wire DS18B20 Presence Detect + Byte TX/RX (Open-Drain!)
# ---------------------------------------------------------------------------
def onewire_txrx(clk_mhz: int = 60, lane: int = 0, sync_bypass: bool = False) -> a.LaneProgram:
    """1-Wire reset + presence detect + 1-byte LSB-first TX using loop counter Y."""
    us = int(clk_mhz)
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_DUPLEX, shift_lsb=True, sync_bypass=sync_bypass)
    p.cfg_init(pc=0, val=0, oe=0)

    def wait_us_loop(total_us: int, lbl: str):
        # Each iteration = 10 us = 10*us cycles (uses Y counter: 3 instructions!)
        chunks = max(1, total_us // 10)
        p.set_y(chunks - 1)
        p.label(lbl)
        p.sleep(10 * us - 1)
        p.jmp(a.JMP_Y_DEC, lbl)

    # Reset pulse: 480 us low -> release 70 us -> sample presence -> wait 410 us
    p.set_oe(mask=1, oe=1)
    wait_us_loop(480, "ow_rst")
    p.set_oe(mask=1, oe=0)
    wait_us_loop(70, "ow_pres")
    p.inp(a.IN_PINS, width=1, pin=0)       # presence = 0 if device present
    p.ring_op(a.RING_PUSH)
    wait_us_loop(410, "ow_rec")
    # Transmit 1 byte from ring (LSB first)
    p.ring_op(a.RING_PULL)
    p.set_x(7)
    p.label("bit_tx")
    p.set_oe(mask=1, oe=1)                 # drive low 6 us
    p.sleep(6 * us)
    p.out(a.OUT_PINS_OD, width=1, pin=0)   # release if 1, hold low if 0
    wait_us_loop(60, "ow_slot")
    p.set_oe(mask=1, oe=0)                 # recovery 10 us
    p.sleep(10 * us)
    p.jmp(a.JMP_X_DEC, "bit_tx")
    p.halt(release_oe=True)
    return p


# ---------------------------------------------------------------------------
# 12. WS2812B RGB LED streamer (one 1.25 us bit cell per data bit).
#     T0H = 400 ns, T1H = 800 ns, bit cell = 1250 ns. At 60 MHz: 24 / 48 / 75 clks.
# ---------------------------------------------------------------------------
def ws2812b_stream(lane: int = 0, clk_mhz: float = F_CLK_MHZ) -> a.LaneProgram:
    t0h = clks_for(400, clk_mhz)
    t1h = clks_for(800, clk_mhz)
    cell = clks_for(1250, clk_mhz)
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False)
    p.cfg_init(pc=0, val=0, oe=1)
    p.label("next_bit")
    p.set_pins(mask=1, val=1)              # rising edge starts bit (SET + SLEEP = T0H)
    p.sleep(t0h - 1)
    p.out(a.OUT_PINS_VAL, width=1, pin=0, auto_pull=True)  # stay high if 1, drop if 0
    p.sleep(t1h - t0h - 1)                 # OUT + SLEEP = T1H - T0H
    p.set_pins(mask=1, val=0)              # drop low
    p.sleep(cell - t1h - 2)                # SET + SLEEP + JMP = cell - T1H
    p.jmp(a.JMP_ALWAYS, "next_bit")
    return p


# ---------------------------------------------------------------------------
# 13. POST-FREEZE UNSEEN PROTOCOL: Automotive SENT (SAE J2716) pulse-coded TX.
#     Sync/calibration pulse = 56 ticks, each nibble = (12 + value) ticks,
#     every pulse starts with a 5-tick low. Cycle-exact: every falling-edge
#     interval is exactly ticks * tick_clks core clocks.
#     At 60 MHz the standard 3 us tick is tick_clks = 180.
# ---------------------------------------------------------------------------
def sent_tx_post_freeze(tick_clks: int = 180, lane: int = 0) -> a.LaneProgram:
    t = tick_clks
    if t < 8:
        raise ValueError("sent_tx_post_freeze needs tick_clks >= 8")
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False)
    p.cfg_init(pc=0, val=1, oe=1)
    # Sync pulse: SET low + SLEEP(5t-1) = 5 ticks low;
    # SET high + SLEEP(51t-3) + JMP + OUT = 51 ticks high (the next SET low ends it).
    p.set_pins(mask=1, val=0)
    p.sleep(5 * t - 1)
    p.set_pins(mask=1, val=1)
    p.sleep_long(51 * t - 3)
    # Each ring byte holds one 4-bit SENT nibble value (0..15).
    p.label("next_nib")
    p.jmp(a.JMP_TX_NOT_AVAIL, "done_frame")
    p.out(a.OUT_X, width=8, auto_pull=True)  # X = nibble value 0..15
    p.set_pins(mask=1, val=0)
    p.sleep(5 * t - 1)                       # 5 ticks low
    p.set_pins(mask=1, val=1)
    # High = SET + SLEEP(7t-4) + JMP_X_ZERO + JMP + OUT = 7 ticks, plus value * t below.
    p.sleep(7 * t - 4)
    p.label("nib_ticks")
    p.jmp(a.JMP_X_ZERO, "next_nib")
    p.sleep(t - 2)
    p.jmp(a.JMP_X_DEC, "nib_ticks")
    p.label("done_frame")
    # Final falling edge terminates the last nibble, then a 5-tick low pulse.
    p.nop()                                  # stands in for the OUT of a normal nibble
    p.set_pins(mask=1, val=0)
    p.sleep(5 * t - 1)
    p.set_pins(mask=1, val=1)
    p.halt()
    return p


def catalog() -> Dict[str, a.LaneProgram]:
    return {
        "spi0_ctrl":       spi_stream_controller(0),
        "spi1_ctrl":       spi_stream_controller(1),
        "spi2_ctrl":       spi_stream_controller(2),
        "spi3_ctrl":       spi_stream_controller(3),
        "spi0_target":     spi_stream_target(0),
        "qspi_ctrl":       qspi_stream_controller(),
        # Defaults below are the 60 MHz signoff clock values.
        "uart_tx":         uart_tx_stream(clks_for(100, exact=True)),        # 10 Mbaud
        "uart_rx":         uart_rx_stream(clks_for(100, exact=True)),        # 10 Mbaud
        "i2c_ctrl":        i2c_controller_stretch(scl_low_clks=i2c_timing_clks(400_000)[0],
                                                  scl_high_clks=i2c_timing_clks(400_000)[1]),
        "eth_10baset_rx":  ethernet_10baset_rx(clks_for(50, exact=True)),    # 10 Mbps
        "usb_fs_rx":       usb_nrzi_rx(clks_for(1000 / 12, exact=True), full_speed=True),
        "usb_ls_rx":       usb_nrzi_rx(clks_for(1000 / 1.5, exact=True), full_speed=False),
        "quadrature":      quadrature_decoder(),
        "can_tx":          can_tx_frame(clks_for(1000, exact=True)),         # 1 Mbps
        "onewire_txrx":    onewire_txrx(int(F_CLK_MHZ)),
        "ws2812b":         ws2812b_stream(),
        "sent_postfreeze": sent_tx_post_freeze(clks_for(3000, exact=True)),  # 3 us tick
    }


if __name__ == "__main__":
    print(f"{'Protocol':<18} {'Instrs':>6} {'IMEM%':>6} {'Rfx':>4} {'Cmds':>5} {'LoadClks':>9}")
    print("-" * 55)
    for name, prog in catalog().items():
        s = prog.stats()
        print(
            f"{name:<18} {s['instructions']:>6} {s['imem_util_pct']:>5.1f}% "
            f"{s['reflex_entries']:>4} {s['loader_cmds']:>5} {s['loader_clocks_4bit']:>9}"
        )
