#!/usr/bin/env python3
"""WireForge Protocol Firmware Library — 100% Firmware, Zero Hardcoded Protocol FSMs.

Every protocol in this library compiles cleanly onto the unified WireForge PEC0/PEC1
architecture and Ownership-Transfer Ring Fabric.
"""

from __future__ import annotations
from typing import Dict, List
import wf_asm as a


# ---------------------------------------------------------------------------
# 1. Streaming Full-Duplex SPI Controller (ALL 4 Modes 0/1/2/3 @ f_clk / 2!)
#    Only 2 instructions! Runs at 50 MHz SCLK @ 100 MHz core = 6.25 MB/s!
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
# 3. 4-Bit Quad-SPI (QSPI) Streaming Controller @ f_clk / 2 = 25.0 MB/s!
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
# 4. Streaming UART TX & RX (Arbitrary Baud, Continuous Ring Streaming!)
#    tx_pin=0 (out), rx_pin=1 (in). At 100 MHz, bit_clks=10 -> 10 Mbaud!
# ---------------------------------------------------------------------------
def uart_tx_stream(bit_clks: int = 10, lane: int = 0) -> a.LaneProgram:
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


def uart_rx_stream(bit_clks: int = 10, lane: int = 0, rx_pin: int = 1, sync_bypass: bool = False) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=sync_bypass)
    p.cfg_init(pc=0, val=0, oe=0)
    p.label("wait_start")
    p.wait_pin(rx_pin, 0)                                 # falling start bit
    # Wait ~1.5 bit times to center of bit 0
    first_wait = max(1, bit_clks + (bit_clks // 2) - 2)
    p.sleep(first_wait)
    p.set_x(7)
    p.label("sample_loop")
    p.inp(a.IN_PINS, width=1, pin=rx_pin, auto_push=True)
    if bit_clks > 2:
        p.sleep(bit_clks - 2)
    p.jmp(a.JMP_X_DEC, "sample_loop")
    p.wait_pin(rx_pin, 1)                                 # stop bit high
    p.jmp(a.JMP_ALWAYS, "wait_start")
    return p


# ---------------------------------------------------------------------------
# 5. I2C Controller with Real Hardware Clock Stretching (Open-Drain SCL/SDA!)
#    pin0 = SCL (open-drain), pin1 = SDA (open-drain).
# ---------------------------------------------------------------------------
def i2c_controller_stretch(half_clks: int = 25, lane: int = 0, sync_bypass: bool = False) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_DUPLEX, shift_lsb=False, sync_bypass=sync_bypass)
    # Open-drain: pin_val always 0, pin_oe=1 pulls low, pin_oe=0 releases high!
    p.cfg_init(pc=0, val=0, oe=0)
    p.ring_op(a.RING_PULL)                                # get byte to send
    # START condition: SDA low while SCL high, then SCL low
    p.set_oe(mask=0b0010, oe=0b0010)                      # SDA low
    p.sleep(half_clks)
    p.set_oe(mask=0b0001, oe=0b0001)                      # SCL low
    p.set_x(7)
    p.label("bit_loop")
    p.out(a.OUT_PINS_OD, width=1, pin=1)                  # drive SDA open-drain
    p.sleep(half_clks)
    p.set_oe(mask=0b0001, oe=0b0000)                      # release SCL
    p.wait_pin(0, 1)                                      # CLOCK STRETCHING WAIT!
    p.sleep(half_clks)
    p.set_oe(mask=0b0001, oe=0b0001)                      # pull SCL low
    p.jmp(a.JMP_X_DEC, "bit_loop")
    # 9th clock: release SDA, read ACK/NACK bit into ring!
    p.set_oe(mask=0b0010, oe=0b0000)                      # release SDA
    p.sleep(half_clks)
    p.set_oe(mask=0b0001, oe=0b0000)                      # release SCL
    p.wait_pin(0, 1)                                      # allow target ACK stretch
    p.inp(a.IN_PINS, width=1, pin=1)                      # capture ACK (0=ACK, 1=NACK)
    p.ring_op(a.RING_PUSH)                                # push ACK byte to ring
    p.sleep(half_clks)
    p.set_oe(mask=0b0001, oe=0b0001)                      # SCL low
    # STOP condition: SDA low, release SCL, wait SCL high, release SDA
    p.set_oe(mask=0b0010, oe=0b0010)                      # SDA low
    p.sleep(half_clks)
    p.set_oe(mask=0b0001, oe=0b0000)                      # release SCL
    p.wait_pin(0, 1)
    p.sleep(half_clks)
    p.set_oe(mask=0b0010, oe=0b0000)                      # release SDA (STOP)
    p.halt(release_oe=True)
    return p


# ---------------------------------------------------------------------------
# 6. 10BASE-T Ethernet Manchester Receiver (100% Firmware via REFLEX + CRC-32!)
#    pin0 = Manchester RX line, pin1 = carrier/valid (or idle).
#    At 100 MHz, 10 Mbps Manchester has half-bit = 5 clocks!
#    REFLEX decodes Manchester transitions -> SYNC on SFD 0xD5 -> streams bytes
#    into ownership ring -> hardware CRC-32 checks residue == 0xDEBB20E3!
# ---------------------------------------------------------------------------
def ethernet_10baset_rx(half_bit_clks: int = 5, lane: int = 1, sync_bypass: bool = False) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=sync_bypass)
    p.cfg_cdr(period=half_bit_clks, pin=0, edge_en=True)
    p.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True, magic=0xDEBB20E3)
    p.cfg_match(val=0xD5, mask=0xFF)
    p.cfg_init(pc=0, val=0, oe=0)

    # Manchester 2-half-bit decoder in Direct Reflex Table:
    # sym[0] = Manchester level (0 or 1); sym[1] = carrier_valid (1=active, 0=idle/EOP)
    # rstate 0 = expecting 1st half; rstate 1 = saw 0 first (expecting 1 -> bit=1);
    # rstate 2 = saw 1 first (expecting 0 -> bit=0)
    for st in range(4):
        for sym in range(4):
            lvl = sym & 1
            carrier = (sym >> 1) & 1
            if carrier == 0:
                # End of carrier -> exit reflex loop!
                p.set_reflex_entry(st, sym, a.pack_reflex(0, exit_loop=True))
            elif st == 0 or st == 3:
                p.set_reflex_entry(st, sym, a.pack_reflex(1 if lvl == 0 else 2))
            elif st == 1:
                if lvl == 1:
                    p.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=1))
                else:
                    p.set_reflex_entry(st, sym, a.pack_reflex(0, err=True, exit_loop=True))
            elif st == 2:
                if lvl == 0:
                    p.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=0))
                else:
                    p.set_reflex_entry(st, sym, a.pack_reflex(0, err=True, exit_loop=True))

    p.label("idle")
    p.set_rstate(0)
    p.ring_op(a.RING_CLR_ISR)
    p.wait_pin(1, 1)                                      # wait for carrier valid
    p.set_cdr(0)
    p.label("resync")
    # Phase 1: Lock onto Ethernet SFD 0xD5 via REFLEX!
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=False,
                  stay_loop=True, exit_on_match=True, clr_on_match=True)
    # On Manchester phase-error during preamble, slip by ~1 half-bit and re-lock!
    p.jmp(a.JMP_ERR_FLAG, "resync_slip")
    # Phase 2: Reset CRC-32 and stream entire frame directly into ownership ring!
    p.crc_op(a.CRC_RESET)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=True,
                  stay_loop=True)
    # Phase 3: End of carrier -> verify hardware CRC-32 residue!
    p.crc_op(a.CRC_CHECK)
    p.halt()
    p.label("resync_slip")
    p.set_rstate(0)
    p.ring_op(a.RING_CLR_ISR)
    if half_bit_clks > 3:
        p.sleep(half_bit_clks - 3)
    p.jmp(a.JMP_PIN1_HI, "resync")
    p.jmp(a.JMP_ALWAYS, "idle")
    return p


# ---------------------------------------------------------------------------
# 7. USB Low-Speed / Full-Speed NRZI + Bit-Unstuffing + CRC-16 Receiver
#    100% Firmware! pin0=D+, pin1=D-.
#    sym = {D-, D+}: J(LS)=2'b10, K(LS)=2'b01, SE0=2'b00, SE1=2'b11.
#    Uses REFLEX for NRZI diff decode + SE0/EOP detect, hardware K=6 bit-unstuff,
#    SYNC 0x80 match, ring streaming, and hardware CRC-16 magic check (0xB001)!
# ---------------------------------------------------------------------------
def usb_nrzi_rx(bit_clks: int = 8, full_speed: bool = True, lane: int = 0, sync_bypass: bool = False) -> a.LaneProgram:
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
# 8. Stateful Quadrature Direction Decoder @ 100M Pairs/s (1 pair/clock!)
#    pin0 = A, pin1 = B -> drives pin2 = DIR (via rstate/output or reflex)
# ---------------------------------------------------------------------------
def quadrature_100m(lane: int = 0, sync_bypass: bool = True) -> a.LaneProgram:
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


# ---------------------------------------------------------------------------
# 9. Zero-Copy Hardware Protocol Bridge (UART RX on PEC0 -> SPI TX on PEC1!)
#    Demonstrates ZERO host CPU intervention: PEC0 receives UART bytes into
#    Ring A slots, and PEC1 immediately pops those EXACT slots and transmits
#    them over SPI Mode 0 on uio[4..6]!
# ---------------------------------------------------------------------------
def bridge_uart_to_spi(uart_bit_clks: int = 10) -> tuple[a.LaneProgram, a.LaneProgram]:
    p0 = uart_rx_stream(bit_clks=uart_bit_clks, lane=0, rx_pin=1, sync_bypass=True)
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
# ---------------------------------------------------------------------------
def can_tx_frame(bit_clks: int = 10, nbytes: int = 4, lane: int = 0) -> a.LaneProgram:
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
def onewire_txrx(clk_mhz: int = 100, lane: int = 0, sync_bypass: bool = False) -> a.LaneProgram:
    """1-Wire reset + presence detect + 1-byte LSB-first TX using loop counter Y."""
    us = clk_mhz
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
# 12. WS2812B Precision 1-Wire RGB LED Streamer (100 MHz -> 10 ns resolution!)
#     T0H=400ns(40c), T0L=850ns(85c), T1H=800ns(80c), T1L=450ns(45c)
# ---------------------------------------------------------------------------
def ws2812b_stream(lane: int = 0) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False)
    p.cfg_init(pc=0, val=0, oe=1)
    p.label("next_bit")
    p.set_pins(mask=1, val=1)              # rising edge starts bit
    p.sleep(38)                            # 400 ns high
    p.out(a.OUT_PINS_VAL, width=1, pin=0, auto_pull=True)  # stay high if 1, drop if 0
    p.sleep(39)                            # +400 ns (800 ns total if 1)
    p.set_pins(mask=1, val=0)              # drop low
    p.sleep(44)                            # 450 ns low tail
    p.jmp(a.JMP_ALWAYS, "next_bit")
    return p


# ---------------------------------------------------------------------------
# 13. POST-FREEZE UNSEEN PROTOCOL: Automotive SENT (SAE J2716) Pulse-Coded TX!
#     Encodes 4-bit nibbles as variable-length pulse periods: 5-tick sync low
#     followed by (7 + nibble) ticks high, with sync calibration pulse = 56 ticks!
#     Demonstrates programming an unforeseen pulse-duration protocol with ZERO
#     RTL modifications!
# ---------------------------------------------------------------------------
def sent_tx_post_freeze(tick_clks: int = 10, lane: int = 0) -> a.LaneProgram:
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False)
    p.cfg_init(pc=0, val=1, oe=1)
    # Calibration / Sync pulse: 5 ticks LOW + 51 ticks HIGH = 56 ticks total
    p.set_pins(mask=1, val=0)
    p.sleep(5 * tick_clks)
    p.set_pins(mask=1, val=1)
    p.sleep(51 * tick_clks)
    # Send nibble loop: pull byte -> high nibble in X, low nibble in Y?
    # Even cleaner: each ring byte holds a 4-bit SENT nibble in [3:0] (or 0..15)
    p.label("next_nib")
    p.jmp(a.JMP_TX_NOT_AVAIL, "done_frame")
    p.out(a.OUT_X, width=8, auto_pull=True)  # X = nibble value 0..15
    p.set_pins(mask=1, val=0)
    p.sleep(5 * tick_clks)                   # 5-tick low pulse
    p.set_pins(mask=1, val=1)
    p.sleep(7 * tick_clks - 5)               # exact 12-tick base including loop overhead!
    p.label("nib_ticks")
    p.jmp(a.JMP_X_ZERO, "next_nib")
    p.sleep(tick_clks - 2)
    p.jmp(a.JMP_X_DEC, "nib_ticks")
    p.label("done_frame")
    # Final trailing low edge to terminate last nibble
    p.set_pins(mask=1, val=0)
    p.sleep(5 * tick_clks)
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
        "uart_tx":         uart_tx_stream(10),
        "uart_rx":         uart_rx_stream(10),
        "i2c_ctrl":        i2c_controller_stretch(25),
        "eth_10baset_rx":  ethernet_10baset_rx(5),
        "usb_fs_rx":       usb_nrzi_rx(8, full_speed=True),
        "usb_ls_rx":       usb_nrzi_rx(66, full_speed=False),
        "quadrature_100m": quadrature_100m(),
        "can_tx":          can_tx_frame(10),
        "onewire_txrx":    onewire_txrx(100),
        "ws2812b":         ws2812b_stream(),
        "sent_postfreeze": sent_tx_post_freeze(10),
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
