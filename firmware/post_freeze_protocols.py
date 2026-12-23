# SPDX-License-Identifier: Apache-2.0
"""Post-silicon-freeze bidirectional protocol firmware (added after `rtl-freeze-v1`).

All three programs below were written as WireForge firmware after commit
`03ac08c` (`rtl-freeze-v1`, the signed-off IHP SG13CMOS5L GDS) and change no
RTL file in `src/`.

Every bus timing is derived from `clk_hz`, the core clock the chip runs at.
The default is the 60 MHz signoff clock (info.yaml `clock_hz`,
src/config.json `CLOCK_PERIOD` = 16.6 ns). A builder raises `ValueError` when
the requested bus rate cannot be met at the given core clock.

  1. `i2c_target_responder`: open-drain I2C target (write-only, one data byte
     per transfer). Matches its 7-bit address with the write bit, ACKs with SCL
     held low for `stretch_ns` (clock stretching), receives one data byte into
     the ring, ACKs it, then goes back to waiting for the next START. A wrong
     address or a read request is NACKed (SDA never driven) and the target
     returns to waiting for START. SCL/SDA edges are polled through the 2-FF
     input synchronizer, so the target works at any SCL rate up to Fast-mode
     Plus (1 MHz) at 60 MHz.
  2. `swd_read_idcode_host`: ARM SWD host that reads DP IDCODE at `swclk_hz`
     (default 10 MHz, exactly 6 core clocks per SWCLK at 60 MHz, 50 % duty).
     Follows the ADIv5 line convention: the host drives SWDIO on the falling
     edge of SWCLK and samples it on the rising edge; the target drives on the
     rising edge. Sequence: 8-bit LSB-first request, `CFG_DYN` TX_ONLY ->
     RX_ONLY ring switch, 1-cycle turnaround, 3-bit ACK, 32-bit IDCODE, parity
     bit, 1-cycle turnaround, host reclaims SWDIO. Pushes 6 ring bytes:
     ACK (bits [7:5]), IDCODE[7:0] .. IDCODE[31:24], parity (bit 7). The host
     CPU checks the parity against the IDCODE.
  3. `usb_ls_ack_responder`: USB 2.0 Low-Speed DATA0 -> ACK responder at
     1.5 Mb/s (40 core clocks per bit at 60 MHz). Listens in Hi-Z, decodes
     NRZI with K=6 bit-unstuffing and checks CRC-16 (residue 0xB001), then,
     only if the CRC passes, waits the inter-packet delay and sends
     SYNC(0x80) + ACK PID(0xD2) + 2-bit SE0 + 1-bit J and releases the bus.
     On a CRC error it never drives the bus (USB 2.0 section 8.5.2).
"""

from __future__ import annotations
import wf_asm as a

DEFAULT_CLK_HZ = 60_000_000      # signoff core clock
USB_LS_BIT_HZ = 1_500_000        # USB 2.0 Low-Speed signalling rate


def _clocks(seconds: float, clk_hz: float) -> int:
    """Round a duration to a whole number of core clocks (at least 1)."""
    return max(1, int(round(seconds * clk_hz)))


def i2c_target_responder(
    target_addr7: int = 0x52,
    stretch_ns: float = 10_000.0,
    clk_hz: float = DEFAULT_CLK_HZ,
    lane: int = 0,
) -> a.LaneProgram:
    """Open-drain I2C target: address match (write only), clock stretch, ACK/NACK, 1-byte RX.

    Pins: uio[0] = SCL, uio[1] = SDA, both open-drain (pin value is always 0,
    OE = 1 pulls the line low). `stretch_ns` is how long the target holds SCL
    low after the falling SCL edge that ends the address byte; it only shows
    on the bus when it is longer than the controller's tLOW. The 10 us default
    is longer than tLOW of every I2C mode, so the stretch is always visible.
    """
    if not 0 <= target_addr7 < 0x80:
        raise ValueError(f"7-bit I2C address out of range: {target_addr7:#x}")
    stretch_clks = _clocks(stretch_ns * 1e-9, clk_hz)
    addr_w = (target_addr7 << 1) & 0xFE          # address + R/W = 0 (write)

    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=False, sync_bypass=False)
    p.cfg_match(val=addr_w, mask=0xFF)            # R/W bit included: reads are NACKed
    p.cfg_init(pc=0, val=0, oe=0)                 # open-drain: val=0 always, oe=1 pulls low

    # START: SDA falls while SCL stays high
    p.label("wait_start")
    p.wait_mask(mask=0b0011, want=0b0011)         # bus idle: SCL=1, SDA=1
    p.wait_edge(pin=1, rising=False)              # SDA falling edge
    p.jmp(a.JMP_PIN0_LO, "wait_start")            # SCL low -> data/STOP setup, not a START

    # 8 address + R/W bits, sampled on rising SCL
    p.ring_op(a.RING_CLR_ISR)
    p.set_x(7)
    p.label("addr_loop")
    p.wait_edge(pin=0, rising=True)
    p.inp(a.IN_PINS, width=1, pin=1, auto_push=False)
    p.jmp(a.JMP_X_DEC, "addr_loop")

    p.match(addr_w, use_mask=True)
    p.wait_edge(pin=0, rising=False)              # SCL falls after the 8th bit
    p.jmp(a.JMP_MATCH_HIT, "addr_ack")
    p.jmp(a.JMP_ALWAYS, "wait_start")             # mismatch or read: SDA stays released (NACK)

    # Match: hold SCL low (stretch) and SDA low (ACK), then release SCL
    p.label("addr_ack")
    p.set_oe(mask=0b0011, oe=0b0011)
    p.sleep_long(stretch_clks)
    p.set_oe(mask=0b0001, oe=0b0000)              # release SCL, keep ACK on SDA
    p.wait_edge(pin=0, rising=True)               # controller samples ACK
    p.wait_edge(pin=0, rising=False)              # end of 9th clock
    p.set_oe(mask=0b0010, oe=0b0000)              # release SDA for the data byte

    # 1 data byte, auto-pushed into the ring on the 8th bit
    p.ring_op(a.RING_CLR_ISR)
    p.set_x(7)
    p.label("data_loop")
    p.wait_edge(pin=0, rising=True)
    p.inp(a.IN_PINS, width=1, pin=1, auto_push=True)
    p.jmp(a.JMP_X_DEC, "data_loop")

    # ACK the data byte on the 9th clock, then wait for the next START
    p.wait_edge(pin=0, rising=False)
    p.set_oe(mask=0b0010, oe=0b0010)
    p.wait_edge(pin=0, rising=True)
    p.wait_edge(pin=0, rising=False)
    p.set_oe(mask=0b0010, oe=0b0000)
    p.jmp(a.JMP_ALWAYS, "wait_start")
    return p


def swd_half_period_clks(swclk_hz: float, clk_hz: float = DEFAULT_CLK_HZ) -> int:
    """Core clocks per SWCLK half period. Must be exact and fit the 3-bit delay field."""
    half = clk_hz / (2.0 * swclk_hz)
    hc = int(round(half))
    if abs(half - hc) > 1e-9 * half:
        raise ValueError(f"SWCLK {swclk_hz} Hz is not an integer divisor of 2 x core clock {clk_hz} Hz")
    if not 3 <= hc <= 8:
        raise ValueError(f"SWCLK half period of {hc} core clocks is outside the supported 3..8")
    return hc


def swd_read_idcode_host(
    swclk_hz: float = 10_000_000,
    clk_hz: float = DEFAULT_CLK_HZ,
    lane: int = 0,
) -> a.LaneProgram:
    """ARM SWD host reading the 32-bit DP IDCODE (request 0xA5 pulled from the ring).

    Pins: uio[0] = SWCLK (side-set), uio[1] = SWDIO. Every SWCLK low and high
    phase is exactly `hc` core clocks, including the turnaround and ring
    push cycles, which are folded into the phase they occur in.
    """
    hc = swd_half_period_clks(swclk_hz, clk_hz)
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True, sync_bypass=True)
    p.cfg_pins(side_pin=0, tx_pin=1, rx_pin=1)
    p.cfg_init(pc=0, val=0b0000, oe=0b0011)       # drive SWCLK=0, SWDIO=0

    p.ring_op(a.RING_PULL)                        # request byte (0xA5 = read DP IDCODE)
    p.cfg_dyn(5, a.SLOT_RX_ONLY)                  # ring slot: TX_ONLY -> RX_ONLY for the read data
    p.set_x(7)

    # Request: host drives SWDIO on the falling edge, target samples on the rising edge
    p.label("req_loop")
    p.out(a.OUT_PINS_VAL, width=1, pin=1, side=0, delay=hc - 1)   # low phase
    p.nop(side=1, delay=hc - 2)                                   # high phase ...
    p.jmp(a.JMP_X_DEC, "req_loop")                                # ... last cycle

    # Turnaround: release SWDIO on the falling edge; target drives ACK[0] from the next rising edge
    p.set_oe(mask=0b0010, oe=0b0000, side=0, delay=hc - 1)
    p.ring_op(a.RING_CLR_ISR, side=1, delay=hc - 3)
    p.set_x(1)
    p.set_y(31)

    # ACK[0..1]: sample on the rising edge (data launched by the target one rising edge earlier)
    p.label("ack_loop")
    p.nop(side=0, delay=hc - 1)
    p.inp(a.IN_PINS, width=1, pin=1, side=1, delay=hc - 2)
    p.jmp(a.JMP_X_DEC, "ack_loop")
    # ACK[2] + push the ACK byte inside the same high phase
    p.nop(side=0, delay=hc - 1)
    p.inp(a.IN_PINS, width=1, pin=1, side=1, delay=hc - 2)
    p.ring_op(a.RING_PUSH)                        # ACK in bits [7:5] (OK = 0x20)

    # 32-bit IDCODE, LSB first, auto-pushed as 4 bytes
    p.label("data_loop")
    p.nop(side=0, delay=hc - 1)
    p.inp(a.IN_PINS, width=1, pin=1, auto_push=True, side=1, delay=hc - 2)
    p.jmp(a.JMP_Y_DEC, "data_loop")

    # Parity bit, pushed as bit 7 of a cleared byte
    p.nop(side=0, delay=hc - 2)
    p.ring_op(a.RING_CLR_ISR)
    p.inp(a.IN_PINS, width=1, pin=1, side=1, delay=hc - 2)
    p.ring_op(a.RING_PUSH)

    # Turnaround back to the host, then drive SWDIO low again
    p.nop(side=0, delay=hc - 1)
    p.nop(side=1, delay=hc - 1)
    p.set_pins(mask=0b0010, val=0b0000, side=0)
    p.set_oe(mask=0b0010, oe=0b0010)
    p.halt()
    return p


def usb_ls_bit_clks(clk_hz: float = DEFAULT_CLK_HZ, max_err: float = 0.0025) -> int:
    """Core clocks per USB LS bit; the rounding error must stay well inside the +-1.5 % budget."""
    exact = clk_hz / USB_LS_BIT_HZ
    bc = int(round(exact))
    if bc < 8 or bc > 2047 or abs(bc / exact - 1.0) > max_err:
        raise ValueError(f"core clock {clk_hz} Hz cannot time USB LS bits ({exact:.3f} clocks/bit)")
    return bc


# Core clocks from the host's SE0 -> J on the pins to the first SYNC transition of the
# reply, not counting the inter-packet sleep and the J pre-drive sleep: 3 clocks for the
# 2-FF synchronizer + WAIT, then sleep, jmp, set_pins, set_oe, ring_op, set_x and out.
_USB_REPLY_FIXED_CLKS = 9


def usb_ls_ack_responder(
    clk_hz: float = DEFAULT_CLK_HZ,
    turnaround_bits: float = 3.0,
    lane: int = 0,
) -> a.LaneProgram:
    """USB 2.0 Low-Speed DATA0 receiver -> conditional NRZI ACK responder.

    Pins: uio[0] = D+, uio[1] = D- (LS idle J = D-=1, D+=0 = 2'b10).
    `turnaround_bits` places the first SYNC transition of the reply that many
    LS bit times after the host's EOP SE0 -> J transition. USB 2.0 7.1.18
    allows 2 to 6.5 bit times for a device response.
    """
    bc = usb_ls_bit_clks(clk_hz)
    if not 2.0 < turnaround_bits < 6.5:
        raise ValueError(f"turnaround {turnaround_bits} bit times is outside USB 2.0's 2..6.5")
    predrive = bc - 3                              # J driven for exactly 1 bit before SYNC
    gap = int(round(turnaround_bits * bc)) - predrive - _USB_REPLY_FIXED_CLKS
    if gap < 1:
        raise ValueError("core clock too slow for the requested USB turnaround")

    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, stuff_k=6, stuff_pol_ones=True, sync_bypass=False)
    p.cfg_cdr(period=bc, pin=0, edge_en=True)
    p.cfg_crc(poly=0xA001, seed=0xFFFF, width=a.CRC_16, lsb_first=True, magic=0xB001)
    p.cfg_match(val=0x80, mask=0xFF)
    p.cfg_init(pc=0, val=0b10, oe=0b00)            # LS idle J = {D-=1, D+=0}, Hi-Z

    # Reflex table: LS J=10, K=01, SE0=00 (EOP), SE1=11 (error)
    sym_j, sym_k = 0b10, 0b01
    for st in range(4):
        prev_sym = sym_j if (st & 1) == 0 else sym_k
        for sym in range(4):
            if sym == 0b00:
                p.set_reflex_entry(st, sym, a.pack_reflex(0, exit_loop=True))
            elif sym == 0b11:
                p.set_reflex_entry(st, sym, a.pack_reflex(0, err=True, exit_loop=True))
            else:
                same = (sym == prev_sym)
                nst = 0 if sym == sym_j else 1
                p.set_reflex_entry(st, sym, a.pack_reflex(nst, emit=True, bit=1 if same else 0))

    # Phase 1: receive DATA0
    p.set_rstate(0)
    p.ring_op(a.RING_CLR_ISR)
    p.wait_mask(mask=0b0011, want=sym_k)           # SOP: first K
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=False, stuff=True,
                  stay_loop=True, exit_on_match=True, clr_on_match=True)
    p.jmp(a.JMP_ERR_FLAG, "silent_done")
    # PID byte (not covered by CRC-16)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=False, stuff=True,
                  stay_loop=True, exit_on_byte=True)
    # Payload + CRC-16 until SE0 (EOP)
    p.crc_op(a.CRC_RESET)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=True, stuff=True,
                  stay_loop=True)
    p.crc_op(a.CRC_CHECK)

    # Host EOP: wait for SE0 -> J, then the inter-packet delay
    p.wait_mask(mask=0b0011, want=sym_j)
    p.sleep_long(gap)

    # Reply only if CRC-16 passed
    p.jmp(a.JMP_CRC_OK, "send_ack")
    p.label("silent_done")
    p.halt(release_oe=True)

    # Phase 2: take the bus in J for 1 bit, then SYNC + ACK PID + EOP, every bit exactly bc clocks
    p.label("send_ack")
    p.set_pins(mask=0b0011, val=sym_j)
    p.set_oe(mask=0b0011, oe=0b0011)
    p.sleep(predrive)
    p.ring_op(a.RING_LOAD_IMM, 0x80)
    p.set_x(6)
    p.label("tx_sync")                             # SYNC bits 0..6
    p.out(a.OUT_NRZI, width=1, stuff=False)
    p.sleep(bc - 2)
    p.jmp(a.JMP_X_DEC, "tx_sync")
    p.out(a.OUT_NRZI, width=1, stuff=False)        # SYNC bit 7; PID load folded into this bit
    p.sleep(bc - 3)
    p.ring_op(a.RING_LOAD_IMM, 0xD2)
    p.set_x(7)
    p.label("tx_pid")                              # ACK PID 0xD2, LSB first
    p.out(a.OUT_NRZI, width=1, stuff=False)
    p.sleep(bc - 2)
    p.jmp(a.JMP_X_DEC, "tx_pid")
    # EOP: SE0 for 2 bit times, J for 1 bit time, then release
    p.set_pins(mask=0b0011, val=0b00)
    p.sleep(2 * bc - 1)
    p.set_pins(mask=0b0011, val=sym_j)
    p.sleep(bc - 1)
    p.halt(release_oe=True)
    return p
