# SPDX-License-Identifier: Apache-2.0
"""Post-Silicon-Freeze Bidirectional Protocol Firmware Library (added after `rtl-freeze-v1`).

All three protocols below were authored strictly in WireForge firmware AFTER
commit `03ac08c` (`rtl-freeze-v1`, IHP SG13CMOS5L 8x4 GDS + Precheck + GL-Test
signoff) with ZERO modifications to any RTL file in `src/`:

  1. `i2c_target_responder` (29 instructions):
     Open-drain I2C Target with 7-bit hardware address match, active target
     clock stretching (pulls SCL low), ACK/NACK differentiation, and data RX.
  2. `swd_read_idcode_host` (27 instructions):
     ARM CoreSight Serial Wire Debug (SWD) bidirectional host: shifts 8-bit
     LSB-first request, performs live `CFG_DYN` TX_ONLY -> RX_ONLY ring switch
     and single-wire `SWDIO` turnaround (TRN), reads 3-bit ACK + 32-bit IDCODE
     + parity bit, and reclaims bus ownership.
  3. `usb_ls_ack_responder` (31 instructions):
     USB 2.0 Low-Speed bidirectional DATA0 -> ACK responder: listens in Hi-Z,
     decodes NRZI + K=6 bit-unstuffing + hardware CRC-16 (`0xB001`), waits
     inter-packet turnaround, and transmits a full NRZI-encoded SYNC(0x80) +
     ACK(0xD2) + 2-bit SE0 + J reply iff CRC-16 passes (or stays 100% silent
     on 1-bit corruption per USB 2.0 Section 8.5.2).
"""

from __future__ import annotations
import wf_asm as a


def i2c_target_responder(target_addr7: int = 0x52, stretch_clks: int = 45, lane: int = 0) -> a.LaneProgram:
    """Open-drain I2C Target responder with address matching & clock stretching."""
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=False, sync_bypass=False)
    p.cfg_match(val=(target_addr7 << 1) & 0xFE, mask=0xFE)
    p.cfg_init(pc=0, val=0, oe=0)  # open-drain: val=0 always, oe=1 pulls low

    # Wait for START condition: SCL=1, SDA falls while SCL stays high
    p.label("wait_start")
    p.wait_mask(mask=0b0011, want=0b0011)          # bus idle: SCL=1, SDA=1
    p.wait_edge(pin=1, rising=False)               # SDA falling edge
    p.jmp(a.JMP_PIN0_LO, "wait_start")             # must still have SCL=1 (true START)

    # Receive 8 address+RW bits on rising SCL edges
    p.ring_op(a.RING_CLR_ISR)
    p.set_x(7)
    p.label("addr_loop")
    p.wait_edge(pin=0, rising=True)
    p.inp(a.IN_PINS, width=1, pin=1, auto_push=False)
    p.jmp(a.JMP_X_DEC, "addr_loop")

    # Check 7-bit address match (masked with 0xFE)
    p.match((target_addr7 << 1) & 0xFE, use_mask=True)
    p.wait_edge(pin=0, rising=False)               # falling edge after 8th bit
    p.jmp(a.JMP_MATCH_HIT, "addr_ack")
    # Address mismatch -> leave SDA released (NACK!) and halt
    p.halt(release_oe=True)

    # Matched: stretch SCL low, assert SDA=0 (ACK), then release SCL
    p.label("addr_ack")
    p.set_oe(mask=0b0011, oe=0b0011)               # pull SCL low (stretch) + SDA low (ACK)
    p.sleep(stretch_clks)                          # real target clock stretching
    p.set_oe(mask=0b0001, oe=0b0000)               # release SCL (keep SDA=0 ACK)
    p.wait_edge(pin=0, rising=True)                # host samples ACK
    p.wait_edge(pin=0, rising=False)               # end of 9th clock
    p.set_oe(mask=0b0010, oe=0b0000)               # release SDA for data byte

    # Receive 1 data byte (auto-push into ring)
    p.ring_op(a.RING_CLR_ISR)
    p.set_x(7)
    p.label("data_loop")
    p.wait_edge(pin=0, rising=True)
    p.inp(a.IN_PINS, width=1, pin=1, auto_push=True)
    p.jmp(a.JMP_X_DEC, "data_loop")

    # Drive data ACK on 9th clock
    p.wait_edge(pin=0, rising=False)
    p.set_oe(mask=0b0010, oe=0b0010)               # pull SDA low (ACK)
    p.wait_edge(pin=0, rising=True)
    p.wait_edge(pin=0, rising=False)
    p.set_oe(mask=0b0010, oe=0b0000)               # release SDA
    p.halt(release_oe=True)
    return p


def swd_read_idcode_host(half_clks: int = 4, lane: int = 0) -> a.LaneProgram:
    """ARM CoreSight SWD bidirectional host reading 32-bit DP IDCODE."""
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True, sync_bypass=True)
    p.cfg_pins(side_pin=0, tx_pin=1, rx_pin=1)
    p.cfg_init(pc=0, val=0b0000, oe=0b0011)        # drive SWCLK=0, SWDIO=0

    # Pull 8-bit SWD request byte from ring (e.g. 0xA5 = Read DP IDCODE)
    p.ring_op(a.RING_PULL)
    # Dynamically switch ring slot mode TX_ONLY -> RX_ONLY for 5-byte (ACK + 32b IDCODE) read
    p.cfg_dyn(5, a.SLOT_RX_ONLY)
    p.set_x(7)
    p.label("req_loop")
    p.out(a.OUT_PINS_VAL, width=1, pin=1, side=0, delay=half_clks - 1)
    p.nop(side=1, delay=half_clks - 1)             # target samples request on rising SWCLK
    p.jmp(a.JMP_X_DEC, "req_loop")

    # Turnaround (TRN): release SWDIO OE, clock 1 TRN cycle
    p.set_oe(mask=0b0010, oe=0b0000, side=0, delay=half_clks - 1)
    p.nop(side=1, delay=half_clks - 1)

    # Read 3-bit ACK (LSB-first: OK = 3'b001 -> shifted 3x into ISR[7:5] = 3'b001 -> 0x20)
    p.ring_op(a.RING_CLR_ISR)
    p.set_x(2)
    p.label("ack_loop")
    p.nop(side=0, delay=half_clks - 1)             # target drives ACK bit on SWCLK falling
    p.inp(a.IN_PINS, width=1, pin=1, side=1, delay=half_clks - 1)
    p.jmp(a.JMP_X_DEC, "ack_loop")
    p.ring_op(a.RING_PUSH)                         # push ACK byte (top 3 bits = ACK)

    # Read 32-bit IDCODE (4 bytes LSB-first auto-pushed into ring)
    p.ring_op(a.RING_CLR_ISR)
    p.set_y(3)                                     # 4 bytes
    p.label("word_loop")
    p.set_x(7)                                     # 8 bits/byte
    p.label("data_loop")
    p.nop(side=0, delay=half_clks - 1)             # target drives next data bit on falling SWCLK
    p.inp(a.IN_PINS, width=1, pin=1, auto_push=True, side=1, delay=half_clks - 1)
    p.jmp(a.JMP_X_DEC, "data_loop")
    p.jmp(a.JMP_Y_DEC, "word_loop")

    # Clock parity bit + 1 TRN cycle + reclaim SWDIO OE
    p.nop(side=0, delay=half_clks - 1)
    p.nop(side=1, delay=half_clks - 1)             # parity bit
    p.nop(side=0, delay=half_clks - 1)
    p.nop(side=1, delay=half_clks - 1)             # TRN back to host
    p.set_oe(mask=0b0010, oe=0b0010, side=0)
    p.halt()
    return p


def usb_ls_ack_responder(bit_clks: int = 10, lane: int = 0) -> a.LaneProgram:
    """USB 2.0 Low-Speed bidirectional DATA0 receiver -> conditional NRZI ACK responder."""
    p = a.LaneProgram(lane=lane)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, stuff_k=6, stuff_pol_ones=True, sync_bypass=False)
    p.cfg_cdr(period=bit_clks, pin=0, edge_en=True)
    p.cfg_crc(poly=0xA001, seed=0xFFFF, width=a.CRC_16, lsb_first=True, magic=0xB001)
    p.cfg_match(val=0x80, mask=0xFF)
    p.cfg_init(pc=0, val=0b10, oe=0b00)            # LS idle J = {D-=1, D+=0} = 2'b10, Hi-Z

    # Low-Speed J=10, K=01, SE0=00, SE1=11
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

    # Phase 1: Receive incoming DATA0 packet
    p.set_rstate(0)
    p.ring_op(a.RING_CLR_ISR)
    p.wait_mask(mask=0b0011, want=sym_k)           # SOP: wait for K
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=False, stuff=True,
                  stay_loop=True, exit_on_match=True, clr_on_match=True)
    p.jmp(a.JMP_ERR_FLAG, "silent_done")
    # PID byte (not in CRC-16)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=False, stuff=True,
                  stay_loop=True, exit_on_byte=True)
    # Payload + CRC-16 until SE0 EOP
    p.crc_op(a.CRC_RESET)
    p.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=True, stuff=True,
                  stay_loop=True)
    p.crc_op(a.CRC_CHECK)

    # Wait for host EOP to return to idle J before turnaround
    p.wait_mask(mask=0b0011, want=sym_j)
    p.sleep(2 * bit_clks)                          # USB inter-packet turnaround delay

    # Conditional ACK reply: ONLY transmit ACK if hardware CRC-16 == OK
    p.jmp(a.JMP_CRC_OK, "send_ack")
    p.label("silent_done")
    p.halt(release_oe=True)

    # Phase 2: Turn around D+/D- to output & transmit NRZI SYNC(0x80) + ACK(0xD2) + SE0 + J
    p.label("send_ack")
    p.set_pins(mask=0b0011, val=sym_j)
    p.set_oe(mask=0b0011, oe=0b0011)               # take bus in idle J
    p.sleep(bit_clks)
    # Send SYNC = 0x80 (8 bits LSB-first)
    p.ring_op(a.RING_LOAD_IMM, 0x80)
    p.set_x(7)
    p.label("tx_sync")
    p.out(a.OUT_NRZI, width=1, stuff=False)
    p.sleep(bit_clks - 2)
    p.jmp(a.JMP_X_DEC, "tx_sync")
    # Send ACK PID = 0xD2 (8 bits LSB-first)
    p.ring_op(a.RING_LOAD_IMM, 0xD2)
    p.set_x(7)
    p.label("tx_pid")
    p.out(a.OUT_NRZI, width=1, stuff=False)
    p.sleep(bit_clks - 2)
    p.jmp(a.JMP_X_DEC, "tx_pid")
    # EOP: 2 bit times SE0 (00), 1 bit time J (10), then release OE
    p.set_pins(mask=0b0011, val=0b00)
    p.sleep(2 * bit_clks)
    p.set_pins(mask=0b0011, val=sym_j)
    p.sleep(bit_clks)
    p.halt(release_oe=True)
    return p
