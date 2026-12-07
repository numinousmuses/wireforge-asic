#!/usr/bin/env python3
"""WireForge Autonomous ASIC-Only Demo Firmware Suite.

All four demos run 100% on the frozen WireForge RTL (tt_um_joshua_wireforge)
with ZERO RTL modifications and ZERO host CPU in the active data path:
  1. Protocol Translator in a Box: 10BASE-T Ethernet RX (PEC1) -> Header Strip ->
     Zero-Copy Ownership Ring -> WS2812B RGB LED Strip (PEC0)
  2. Retro Console Showcase: Nintendo GameCube/N64 Joybus Interrogator (PEC0) ->
     Zero-Copy Ownership Ring -> 10 Mbaud UART TX (PEC1)
  3. Wire-Speed ASIC-to-ASIC Protocol Fuzzer & Fault Injector:
     PEC1 Manchester TX + Fault/Glitch Injector -> PEC0 10BASE-T RX + CRC-32 + Violation Monitor
  4. Hitless Live Role Morphing ("Passive Sniffer -> Active Responder"):
     PEC0 passive UART sniffer triggers hardware `hitless_arm` via EVENT[3] on
     magic byte 0xA5 -> atomic 1-cycle handoff to PEC1 active responder!
"""

from __future__ import annotations
import sys
from pathlib import Path
from typing import Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
import wf_asm as a


# ---------------------------------------------------------------------------
# Demo 1: Protocol Translator in a Box (10BASE-T Ethernet -> WS2812B LEDs!)
# ---------------------------------------------------------------------------
def demo1_eth_to_ws2812b(hdr_bytes: int = 14, rgb_bytes: int = 9) -> Tuple[a.LaneProgram, a.LaneProgram]:
    """PEC1 receives 10BASE-T Manchester frame, strips Ethernet header, streams RGB
    payload bytes into Ring B (zero-copy!), and checks IEEE CRC-32.
    PEC0 immediately pops those exact slots and drives 800 kHz WS2812B waveforms!
    """
    # PEC0: WS2812B 800 kHz precision LED driver (100 MHz clock -> 10 ns resolution)
    # T0H=400ns(40c), T0L=850ns(85c), T1H=800ns(80c), T1L=450ns(45c)
    p0 = a.LaneProgram(lane=0)
    p0.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=False)
    p0.cfg_init(pc=0, val=0, oe=1)  # uio[0] push-pull output, idle LOW
    p0.label("next_bit")
    p0.jmp(a.JMP_OSR_NOT_EMPTY, "emit_bit")
    p0.ring_op(a.RING_PULL)                                # blocks with pin LOW until PEC1 delivers byte!
    p0.label("emit_bit")
    p0.set_pins(mask=1, val=1)                             # rising edge (1c)
    p0.sleep(39)                                           # +39c = 400 ns HIGH
    p0.out(a.OUT_PINS_VAL, width=1, pin=0)                 # 1c: drop LOW if bit=0, stay HIGH if bit=1
    p0.sleep(39)                                           # +39c = 800 ns HIGH if bit=1
    p0.set_pins(mask=1, val=0)                             # 1c: drop LOW
    p0.sleep(42)                                           # +42c + loop overhead = 450 ns LOW tail
    p0.jmp(a.JMP_ALWAYS, "next_bit")

    # PEC1: 10BASE-T Manchester RX + SFD Lock + Header Strip + Zero-Copy RGB Push + CRC-32!
    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=True)
    p1.cfg_cdr(period=5, pin=0, edge_en=True)              # 10 Mbps Manchester @ 100 MHz
    p1.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True, magic=0xDEBB20E3)
    p1.cfg_match(val=0xD5, mask=0xFF)
    p1.cfg_init(pc=0, val=0, oe=0)

    # 16-entry Direct Reflex Table for Manchester decoding on sym={carrier, manch}
    for st in range(4):
        for sym in range(4):
            lvl = sym & 1
            carrier = (sym >> 1) & 1
            if carrier == 0:
                p1.set_reflex_entry(st, sym, a.pack_reflex(0, exit_loop=True))
            elif st in (0, 3):
                p1.set_reflex_entry(st, sym, a.pack_reflex(1 if lvl == 0 else 2))
            elif st == 1:
                p1.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=1) if lvl == 1
                                    else a.pack_reflex(0, err=True, exit_loop=True))
            else:
                p1.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=0) if lvl == 0
                                    else a.pack_reflex(0, err=True, exit_loop=True))

    p1.label("idle")
    p1.wait_pin(1, 1)                                      # wait for Ethernet carrier
    p1.set_rstate(0)
    p1.ring_op(a.RING_CLR_ISR)
    p1.set_cdr(0)
    # 1. Lock onto SFD 0xD5
    p1.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=False,
                   stay_loop=True, exit_on_match=True, clr_on_match=True)
    p1.jmp(a.JMP_ERR_FLAG, "idle")
    p1.crc_op(a.CRC_RESET)
    # 2. Strip Ethernet header (feed CRC-32, do NOT push header bytes to WS2812B LEDs!)
    p1.set_x(hdr_bytes - 1)
    p1.label("strip_hdr")
    p1.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=True,
                   stay_loop=True, exit_on_byte=True)
    p1.ring_op(a.RING_CLR_ISR)
    p1.jmp(a.JMP_X_DEC, "strip_hdr")
    # 3. Zero-copy bridge RGB payload bytes directly to PEC0 WS2812B via Ring B!
    p1.set_x(rgb_bytes - 1)
    p1.label("bridge_rgb")
    p1.reflex_step(pin_base=0, use_cdr=True, auto_push=True, crc=True,
                   stay_loop=True, exit_on_byte=True)
    p1.jmp(a.JMP_X_DEC, "bridge_rgb")
    # 4. Consume 4-byte IEEE FCS without pushing to LEDs, then verify CRC-32!
    p1.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=True, stay_loop=True)
    p1.crc_op(a.CRC_CHECK)
    p1.halt()
    return p0, p1


# ---------------------------------------------------------------------------
# Demo 2: Retro Nintendo GameCube / N64 Joybus -> UART Zero-Copy Bridge!
# ---------------------------------------------------------------------------
def demo2_joybus_to_uart(poll_cmd: int = 0x01, reply_bytes: int = 4, clk_mhz: int = 100) -> Tuple[a.LaneProgram, a.LaneProgram]:
    """PEC0 speaks Nintendo's asymmetric open-drain Joybus protocol (1us/3us pulses):
      - Sends 8-bit poll command (0x01) + 1us console stop bit
      - Releases wire and decodes 4-byte controller response (buttons + analog X/Y)
      - Pushes bytes into Ring A (RING_BRIDGE_0TO1)
    PEC1 immediately streams those exact slots out as 10 Mbaud UART frames (zero host CPU!).
    """
    us = clk_mhz
    p0 = a.LaneProgram(lane=0)
    p0.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=False, sync_bypass=True)
    p0.cfg_init(pc=0, val=0, oe=0)                         # open-drain idle released HIGH

    # Load 8-bit Joybus command directly from immediate (no host push needed!)
    p0.ring_op(a.RING_LOAD_IMM, poll_cmd)
    p0.set_x(7)
    p0.label("tx_bit")
    p0.set_oe(mask=1, oe=1)                                # pull LOW (start of bit)
    p0.sleep(us - 1)                                       # 1.00 us LOW
    p0.out(a.OUT_PINS_OD, width=1, pin=0)                  # bit=1 releases HIGH at 1us; bit=0 stays LOW!
    p0.sleep(2 * us - 1)                                   # +2.00 us (total 3us LOW for 0, 2us HIGH for 1)
    p0.set_oe(mask=1, oe=0)                                # release HIGH
    p0.sleep(us - 2)                                       # +1.00 us tail (exact 4.00 us bit period!)
    p0.jmp(a.JMP_X_DEC, "tx_bit")

    # Console STOP bit: 1 us LOW then release bus for controller reply
    p0.set_oe(mask=1, oe=1)
    p0.sleep(us - 1)
    p0.set_oe(mask=1, oe=0)

    # Receive controller reply (reply_bytes * 8 bits, MSB-first)
    p0.set_x(reply_bytes * 8 - 1)
    p0.label("rx_bit")
    p0.wait_edge(0, rising=False)                          # lock onto falling edge of each bit!
    p0.sleep(2 * us - 5)                                   # sample at ~2.00 us midpoint (0=LOW, 1=HIGH)
    p0.inp(a.IN_PINS, width=1, pin=0, auto_push=True)      # auto-push each decoded byte into Ring A!
    p0.jmp(a.JMP_X_DEC, "rx_bit")
    p0.halt(release_oe=True)

    # PEC1: 10 Mbaud UART TX streaming straight from Ring A (RING_BRIDGE_0TO1)
    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True)
    p1.cfg_init(pc=0, val=1, oe=1)                         # uio[4] UART TX idle HIGH
    p1.label("next_byte")
    p1.ring_op(a.RING_PULL)
    p1.set_pins(mask=1, val=0)                             # START bit
    p1.sleep(8)
    p1.set_x(7)
    p1.label("u_bit")
    p1.out(a.OUT_PINS_VAL, width=1, pin=0)
    p1.sleep(8)
    p1.jmp(a.JMP_X_DEC, "u_bit")
    p1.set_pins(mask=1, val=1)                             # STOP bit
    p1.sleep(8)
    p1.jmp(a.JMP_ALWAYS, "next_byte")
    return p0, p1


# ---------------------------------------------------------------------------
# Demo 3: Wire-Speed ASIC-to-ASIC Protocol Fuzzer & Fault Injector!
# ---------------------------------------------------------------------------
def demo3_eth_fuzzer_rx(half_bit_clks: int = 8) -> a.LaneProgram:
    """PEC0 continuous 10BASE-T Manchester RX + Hardware CRC-32 + Violation Detector.
    Logs 1 status byte per frame into Ring A: bit7=CRC_OK, bit6=REFLEX_ERR (violation),
    then automatically re-arms to prove recovery on subsequent frames!
    """
    p0 = a.LaneProgram(lane=0)
    p0.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=True)
    p0.cfg_cdr(period=half_bit_clks, pin=0, edge_en=True)
    p0.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True, magic=0xDEBB20E3)
    p0.cfg_match(val=0xD5, mask=0xFF)
    p0.cfg_init(pc=0, val=0, oe=0)

    for st in range(4):
        for sym in range(4):
            lvl = sym & 1
            carrier = (sym >> 1) & 1
            if carrier == 0:
                p0.set_reflex_entry(st, sym, a.pack_reflex(0, exit_loop=True))
            elif st in (0, 3):
                p0.set_reflex_entry(st, sym, a.pack_reflex(1 if lvl == 0 else 2))
            elif st == 1:
                p0.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=1) if lvl == 1
                                    else a.pack_reflex(0, err=True, exit_loop=True))
            else:
                p0.set_reflex_entry(st, sym, a.pack_reflex(0, emit=True, bit=0) if lvl == 0
                                    else a.pack_reflex(0, err=True, exit_loop=True))

    p0.label("wait_frame")
    p0.wait_pin(1, 1)                                      # carrier active
    p0.set_rstate(0)
    p0.ring_op(a.RING_CLR_ISR)
    p0.set_cdr(0)
    # Lock SFD 0xD5
    p0.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=False,
                   stay_loop=True, exit_on_match=True, clr_on_match=True)
    p0.jmp(a.JMP_ERR_FLAG, "report_status")
    # Reset CRC-32 and decode full frame until carrier drop OR Manchester coding violation!
    p0.crc_op(a.CRC_RESET)
    p0.reflex_step(pin_base=0, use_cdr=True, auto_push=False, crc=True, stay_loop=True)
    p0.crc_op(a.CRC_CHECK)
    p0.label("report_status")
    # Capture {crc_ok, reflex_err, stuff_err, match_flag, rstate, 2'b0} into ISR and push to Ring A!
    p0.inp(a.IN_STATUS, width=8, auto_push=False)
    p0.ring_op(a.RING_PUSH)
    p0.wait_pin(1, 0)                                      # wait for carrier idle before next frame
    p0.jmp(a.JMP_ALWAYS, "wait_frame")
    return p0


def demo3_eth_fuzzer_tx(fault_mode: str = "clean", half_bit_clks: int = 8) -> a.LaneProgram:
    """PEC1 100%-firmware Manchester Ethernet Transmitter + Programmable Fault Injector!
    fault_mode:
      - 'clean':      Valid preamble(0x55) + SFD(0xD5) + 4 payload bytes + hardware CRC-32
      - 'crc_flip':   Injects a 1-bit CRC corruption into the final FCS byte
      - 'manch_viol': Injects a physical-layer illegal (1,1) Manchester coding violation mid-frame
    """
    h_wait = half_bit_clks - 1
    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True)
    p1.cfg_crc(poly=0xEDB88320, seed=0xFFFFFFFF, width=a.CRC_32, lsb_first=True)
    p1.cfg_init(pc=0, val=0, oe=0b0011)                    # pin0=manch, pin1=carrier

    def emit_osr_byte(feed_crc: bool, lbl: str):
        p1.set_x(7)
        p1.label(lbl)
        # OUT_MANCH: imm[5]=0 -> 1st half (!bit), hold OSR; imm[5]=1 -> 2nd half (bit), shift OSR!
        p1.out(a.OUT_MANCH, width=1, pin=0, crc=False)
        p1.sleep(h_wait)
        p1.out(a.OUT_MANCH, width=1, pin=4, crc=feed_crc)  # pin=4 sets imm[5]=1, imm[4:3]=0!
        p1.sleep(h_wait - 1)
        p1.jmp(a.JMP_X_DEC, lbl)

    # Assert carrier HIGH (pin1 = 1)
    p1.set_pins(mask=0b0010, val=0b0010)
    # Send Preamble (0x55) + SFD (0xD5)
    p1.ring_op(a.RING_LOAD_IMM, 0x55)
    emit_osr_byte(False, "pre")
    p1.ring_op(a.RING_LOAD_IMM, 0xD5)
    emit_osr_byte(False, "sfd")

    # Reset hardware CRC-32 and send 4 payload bytes from immediate/loop
    p1.crc_op(a.CRC_RESET)
    p1.set_y(3)
    p1.label("pay_byte")
    p1.ring_op(a.RING_LOAD_IMM, 0xA3)
    emit_osr_byte(True, "pay_bit")
    p1.jmp(a.JMP_Y_DEC, "pay_byte")

    if fault_mode == "manch_viol":
        # Inject physical Manchester violation: constant HIGH for 2 full half-bits (illegal 1,1)!
        p1.set_pins(mask=0b0001, val=0b0001)
        p1.sleep(half_bit_clks * 3)
    else:
        # Append 4 hardware-computed IEEE CRC-32 bytes (inverted)!
        p1.set_y(2)
        p1.label("crc_b")
        p1.crc_op(a.CRC_POP_OSR, invert=True)
        emit_osr_byte(False, "crc_bit")
        p1.jmp(a.JMP_Y_DEC, "crc_b")
        # 4th (final) CRC byte: invert=True for valid FCS, invert=False to inject CRC fault!
        p1.crc_op(a.CRC_POP_OSR, invert=(fault_mode != "crc_flip"))
        emit_osr_byte(False, "crc_last")

    # Drop carrier cleanly (EOP)
    p1.set_pins(mask=0b0011, val=0b0000)
    p1.halt()
    return p1


# ---------------------------------------------------------------------------
# Demo 4: Hitless Live Role Morphing ("Passive Sniffer -> Active Responder")
# ---------------------------------------------------------------------------
def demo4_hitless_sniffer_to_responder(magic_byte: int = 0xA5) -> Tuple[a.LaneProgram, a.LaneProgram]:
    """PEC0 starts as a 100% passive UART bus sniffer (oe=0!) logging every byte on uio[1].
    The instant magic_byte (0xA5) is decoded, PEC0 asserts EVENT[3], triggering WireForge's
    hardware `hitless_arm` to atomically stop PEC0 and launch PEC1 in 1 clock cycle (10 ns),
    which immediately drives an active 2-byte reply (0xCA, 0xFE) with ZERO host CPU and ZERO glitch!
    """
    # PEC0: Strictly passive UART RX sniffer (oe = 0!)
    p0 = a.LaneProgram(lane=0)
    p0.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=True, sync_bypass=True)
    p0.cfg_init(pc=0, val=0, oe=0)                         # LISTEN-ONLY!
    p0.label("sniff_next")
    p0.wait_pin(1, 0)                                      # falling START bit on uio[1]
    p0.sleep(13)                                           # 1.5 bit times @ 10 clks/bit
    p0.set_x(7)
    p0.label("rx_loop")
    p0.inp(a.IN_PINS, width=1, pin=1, auto_push=True)      # log byte to Ring A
    p0.sleep(8)
    p0.jmp(a.JMP_X_DEC, "rx_loop")
    p0.wait_pin(1, 1)                                      # STOP bit
    p0.match(magic_byte)                                   # did we just see magic trigger 0xA5?
    p0.jmp(a.JMP_MATCH_HIT, "trigger_swap")
    p0.jmp(a.JMP_ALWAYS, "sniff_next")
    p0.label("trigger_swap")
    p0.event(0x8)                                          # assert EVENT[3] -> atomic hardware handoff!
    p0.halt(release_oe=True)

    # PEC1: Pre-loaded Active UART Responder (transmits 0xCA, 0xFE immediately on wake!)
    p1 = a.LaneProgram(lane=1)
    p1.cfg_mode(slot_mode=a.SLOT_TX_ONLY, shift_lsb=True)
    p1.cfg_init(pc=0, val=1, oe=1)                         # uio[4] active TX!
    p1.sleep(6)                                            # brief idle high before start bit
    # Reply byte 0: 0xCA
    p1.ring_op(a.RING_LOAD_IMM, 0xCA)
    p1.set_pins(mask=1, val=0); p1.sleep(8)                # START
    p1.set_x(7)
    p1.label("r0")
    p1.out(a.OUT_PINS_VAL, width=1, pin=0); p1.sleep(8)
    p1.jmp(a.JMP_X_DEC, "r0")
    p1.set_pins(mask=1, val=1); p1.sleep(10)               # STOP
    # Reply byte 1: 0xFE
    p1.ring_op(a.RING_LOAD_IMM, 0xFE)
    p1.set_pins(mask=1, val=0); p1.sleep(8)                # START
    p1.set_x(7)
    p1.label("r1")
    p1.out(a.OUT_PINS_VAL, width=1, pin=0); p1.sleep(8)
    p1.jmp(a.JMP_X_DEC, "r1")
    p1.set_pins(mask=1, val=1); p1.sleep(10)               # STOP
    p1.halt()
    return p0, p1


if __name__ == "__main__":
    p1_0, p1_1 = demo1_eth_to_ws2812b()
    p2_0, p2_1 = demo2_joybus_to_uart()
    p3_0 = demo3_eth_fuzzer_rx()
    p3_1 = demo3_eth_fuzzer_tx("clean")
    p4_0, p4_1 = demo4_hitless_sniffer_to_responder()
    for name, pr in [
        ("Demo1 PEC0 (WS2812B)", p1_0),
        ("Demo1 PEC1 (ETH Strip+CRC32)", p1_1),
        ("Demo2 PEC0 (Joybus TX+RX)", p2_0),
        ("Demo2 PEC1 (UART TX)", p2_1),
        ("Demo3 PEC0 (Fuzzer ETH RX)", p3_0),
        ("Demo3 PEC1 (Fuzzer ETH TX)", p3_1),
        ("Demo4 PEC0 (Passive Sniffer)", p4_0),
        ("Demo4 PEC1 (Active Responder)", p4_1),
    ]:
        s = pr.stats()
        print(f"{name:<32} {s['instructions']:>2}/48 instrs ({s['imem_util_pct']:>4.1f}%) | rfx={s['reflex_entries']:>2} | load={s['loader_clocks_4bit']:>3} clks")
