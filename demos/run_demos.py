#!/usr/bin/env python3
"""WireForge Autonomous ASIC-Only Showcase Demo Runner.

Simulates all 4 autonomous ASIC-only demos on the FROZEN tt_um_joshua_wireforge
RTL (zero RTL modifications!) with independent digital peers:
  1. Protocol Translator in a Box: 10BASE-T Ethernet -> Header Strip -> WS2812B LEDs (0 host CPU!)
  2. Retro Console Showcase: Nintendo GameCube/N64 Joybus -> 10 Mbaud UART (0 host CPU!)
  3. Wire-Speed ASIC-to-ASIC Protocol Fuzzer & Fault Injector (PEC1 TX -> PEC0 RX)
  4. Hitless Live Role Morphing: Passive Bus Sniffer -> Active Responder (1-cycle atomic swap!)
"""

from __future__ import annotations
import json
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
sys.path.insert(0, str(ROOT / "demos"))
sys.path.insert(0, str(ROOT / "test"))

import wf_asm as a
import wf_demos_fw as dfw
import run_verification as rv


def run_demo1_eth_to_ws2812b() -> Tuple[bool, dict]:
    """10BASE-T Ethernet frame -> PEC1 strips 14B header & verifies CRC-32 ->
    Zero-Copy Ring B -> PEC0 drives 3 WS2812B RGB LEDs (9 bytes = 72 pulses), ZERO host CPU!
    """
    # 14-byte Ethernet header (Dst MAC 6B + Src MAC 6B + EtherType 2B)
    eth_hdr = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xCA, 0xFE, 0xBA, 0xBE, 0x00, 0x01, 0x88, 0xB5])
    # 3 RGB LEDs in WS2812B GRB order:
    #   LED0 = Red   (G=0x00, R=0xFF, B=0x00)
    #   LED1 = Cyan  (G=0xAA, R=0x00, B=0x55)
    #   LED2 = Amber (G=0x42, R=0xE7, B=0x19)
    rgb_payload = bytes([0x00, 0xFF, 0x00, 0xAA, 0x00, 0x55, 0x42, 0xE7, 0x19])
    body_bytes = eth_hdr + rgb_payload
    fcs = rv.crc32_ieee(body_bytes)
    full_frame = body_bytes + bytes([(fcs >> (8 * k)) & 0xFF for k in range(4)])
    halfs = rv.encode_eth_manchester_halfbits(full_frame)

    p0, p1 = dfw.demo1_eth_to_ws2812b(hdr_bytes=len(eth_hdr), rgb_bytes=len(rgb_payload))
    half_sv = "\n".join(f"        eth_halfs[{i}] = 1'b{h};" for i, h in enumerate(halfs))
    exp_sv = "\n".join(f"        exp_rgb[{i}] = 8'h{b:02x};" for i, b in enumerate(rgb_payload))

    body = f"""
    reg eth_halfs [0:{len(halfs)-1}];
    reg [7:0] exp_rgb [0:{len(rgb_payload)-1}];
    reg [7:0] got_rgb [0:{len(rgb_payload)-1}];
    integer e_idx = 0, e_cnt = 0;
    reg drive_eth = 0;

    // Independent 10BASE-T Manchester generator on uio[5:4] (PEC1 pins 1:0)
    always @(posedge clk) begin
        if (!drive_eth) begin
            e_idx <= 0; e_cnt <= 0;
            ext_oe[5:4]  <= 2'b11;
            ext_drv[5:4] <= 2'b00;
        end else if (e_idx < {len(halfs)}) begin
            ext_drv[5:4] <= {{1'b1, eth_halfs[e_idx]}};
            if (e_cnt == 4) begin e_cnt <= 0; e_idx <= e_idx + 1; end
            else e_cnt <= e_cnt + 1;
        end else begin
            ext_drv[5:4] <= 2'b00; // carrier drop (EOP)
        end
    end

    // Independent WS2812B Pulse-Width Decoder on uio[0] (measures exact ns high durations!)
    reg prev_led = 0;
    integer t_rise = 0, t_high_ns = 0;
    integer min_t0h = 99999, max_t0h = 0, min_t1h = 99999, max_t1h = 0;
    integer bit_cnt = 0, byte_cnt = 0;
    reg [7:0] led_sh = 0;

    always @(posedge clk) begin
        if (rst_n) begin
            prev_led <= uio_in[0];
            if (!prev_led && uio_in[0]) begin
                t_rise <= $time;
            end else if (prev_led && !uio_in[0]) begin
                t_high_ns = $time - t_rise;
                if (t_high_ns >= 250 && t_high_ns <= 550) begin
                    // Valid WS2812B '0' pulse (spec: 400 ns +/- 150 ns)
                    if (t_high_ns < min_t0h) min_t0h = t_high_ns;
                    if (t_high_ns > max_t0h) max_t0h = t_high_ns;
                    led_sh = {{led_sh[6:0], 1'b0}};
                end else if (t_high_ns >= 650 && t_high_ns <= 950) begin
                    // Valid WS2812B '1' pulse (spec: 800 ns +/- 150 ns)
                    if (t_high_ns < min_t1h) min_t1h = t_high_ns;
                    if (t_high_ns > max_t1h) max_t1h = t_high_ns;
                    led_sh = {{led_sh[6:0], 1'b1}};
                end else begin
                    $display("FAIL: Out-of-spec WS2812B pulse %0d ns at bit %0d", t_high_ns, bit_cnt);
                    $finish;
                end
                bit_cnt = bit_cnt + 1;
                if ((bit_cnt % 8) == 0) begin
                    got_rgb[byte_cnt] = led_sh;
                    byte_cnt = byte_cnt + 1;
                end
            end
        end
    end

    integer i;
    initial begin
{half_sv}
{exp_sv}
        do_reset();
        {rv.sv_cmd_lines(p0.to_commands() + p1.to_commands() + [a.status_sel_cmd(1)])}
        // RING_BRIDGE_BI: Ring B zero-copy bridges PEC1 RX (Ethernet) -> PEC0 TX (WS2812B)!
        // Host sends ZERO bytes after this control word!
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_BRIDGE_BI):08x});
        repeat (4) @(posedge clk);
        drive_eth = 1;
        // Wait for Ethernet frame + all 72 WS2812B LED pulses (72 * 1250 ns = 90 us = 9000 clks)
        repeat (14000) @(posedge clk);
        if (!stat1) begin
            $display("FAIL: Ethernet CRC-32 check failed (stat1=%0d)", stat1);
            $finish;
        end
        if (byte_cnt != {len(rgb_payload)}) begin
            $display("FAIL: WS2812B decoded %0d bytes, exp {len(rgb_payload)}", byte_cnt);
            $finish;
        end
        for (i = 0; i < {len(rgb_payload)}; i = i + 1) begin
            if (got_rgb[i] !== exp_rgb[i]) begin
                $display("FAIL: LED byte[%0d] got %02x exp %02x", i, got_rgb[i], exp_rgb[i]);
                $finish;
            end
        end
        $display("PASS: ETH->WS2812B zero-copy bridge (14B hdr stripped, CRC32=OK, 3 RGB LEDs exact, T0H=%0d-%0dns T1H=%0d-%0dns, 0 host bytes)",
                 min_t0h, max_t0h, min_t1h, max_t1h);
        $finish;
    end
"""
    ok, out = rv.run_sv_test("demo1_eth_ws2812b", body)
    return ok, {"demo": "10BASE-T Ethernet -> WS2812B LED Strip (Zero-Copy Bridge)", "passed": ok, "detail": out}


def run_demo2_joybus_to_uart() -> Tuple[bool, dict]:
    """Nintendo GameCube/N64 Joybus interrogator (PEC0) -> Zero-Copy Ring A -> 10 Mbaud UART (PEC1)."""
    poll_cmd = 0x01
    # Simulated N64 controller state: A+Start pressed (0x90), Z+R pressed (0x30), Stick X=+64 (0x40), Stick Y=-32 (0xE0)
    ctrl_reply = [0x90, 0x30, 0x40, 0xE0]
    p0, p1 = dfw.demo2_joybus_to_uart(poll_cmd=poll_cmd, reply_bytes=len(ctrl_reply), clk_mhz=100)
    rep_sv = "\n".join(f"        ctrl_reply[{i}] = 8'h{b:02x};" for i, b in enumerate(ctrl_reply))

    body = f"""
    reg [7:0] ctrl_reply [0:3];
    reg [7:0] uart_got [0:3];
    reg [7:0] joy_cmd_got = 0;
    integer jb_bits = 0, jb_fall = 0, jb_low_ns = 0;
    reg jb_prev = 1, jb_mon = 0, jb_replying = 0;

    // Independent Nintendo GameCube/N64 Joybus Controller Peer on open-drain uio[0]
    integer rb, rbit;
    always @(posedge clk) begin
        if (jb_mon && !jb_replying) begin
            jb_prev <= uio_in[0];
            if (jb_prev && !uio_in[0]) begin
                jb_fall <= $time;
            end else if (!jb_prev && uio_in[0]) begin
                jb_low_ns = $time - jb_fall;
                if (jb_bits < 8) begin
                    // Joybus: 0 = ~3000ns low, 1 = ~1000ns low
                    if (jb_low_ns >= 2500 && jb_low_ns <= 3500)
                        joy_cmd_got = {{joy_cmd_got[6:0], 1'b0}};
                    else if (jb_low_ns >= 600 && jb_low_ns <= 1500)
                        joy_cmd_got = {{joy_cmd_got[6:0], 1'b1}};
                    else begin
                        $display("FAIL: Bad Joybus TX pulse %0d ns at bit %0d", jb_low_ns, jb_bits);
                        $finish;
                    end
                    jb_bits = jb_bits + 1;
                end else if (jb_bits == 8) begin
                    // Console STOP bit (~1000 ns low) -> launch controller 4-byte Joybus reply!
                    jb_bits = 9;
                    jb_replying = 1;
                end
            end
        end
    end

    // Drive Joybus open-drain reply on uio[0] after console STOP bit
    initial begin
        wait (jb_replying == 1);
        #3000; // 3 us turnaround gap
        for (rb = 0; rb < 4; rb = rb + 1) begin
            for (rbit = 7; rbit >= 0; rbit = rbit - 1) begin
                ext_oe[0] = 1'b1; ext_drv[0] = 1'b0;
                if (ctrl_reply[rb][rbit]) begin
                    #1000; ext_oe[0] = 1'b0; #3000; // '1' = 1us LOW + 3us HIGH
                end else begin
                    #3000; ext_oe[0] = 1'b0; #1000; // '0' = 3us LOW + 1us HIGH
                end
            end
        end
        // Controller STOP bit (2 us LOW + release)
        ext_oe[0] = 1'b1; ext_drv[0] = 1'b0; #2000; ext_oe[0] = 1'b0;
    end

    // Independent 10 Mbaud UART RX Decoder on PEC1 pin 0 (uio[4])
    integer u_bytes = 0, ub;
    reg [7:0] u_sh;
    initial begin
        wait (rst_n == 1 && uio_oe[4] == 1);
        repeat (4) begin
            @(negedge uio_in[4]); // START bit
            #150;                 // 1.5 bit times @ 100 ns/bit
            u_sh = 0;
            for (ub = 0; ub < 8; ub = ub + 1) begin
                u_sh[ub] = uio_in[4];
                #100;
            end
            uart_got[u_bytes] = u_sh;
            u_bytes = u_bytes + 1;
        end
    end

    integer i;
    initial begin
{rep_sv}
        do_reset();
        pullup_mask = 8'b0000_0001; // open-drain pull-up on Joybus uio[0]
        {rv.sv_cmd_lines(p0.to_commands() + p1.to_commands())}
        jb_mon = 1;
        // RING_BRIDGE_0TO1: PEC0 (Joybus) -> Zero-Copy Ring A -> PEC1 (10 Mbaud UART TX), 0 host CPU!
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_BRIDGE_0TO1):08x});
        // Wait for 8+1 TX bits (~36us) + 3us gap + 32+1 RX bits (~135us) + UART drain (~5us) = ~180us = 18000 clks
        repeat (22000) @(posedge clk);
        if (joy_cmd_got !== 8'h{poll_cmd:02x}) begin
            $display("FAIL: Joybus poll cmd got %02x exp {poll_cmd:02x}", joy_cmd_got);
            $finish;
        end
        if (u_bytes != 4) begin
            $display("FAIL: Bridged UART received %0d bytes, exp 4", u_bytes);
            $finish;
        end
        for (i = 0; i < 4; i = i + 1) begin
            if (uart_got[i] !== ctrl_reply[i]) begin
                $display("FAIL: Joybus->UART byte[%0d] got %02x exp %02x", i, uart_got[i], ctrl_reply[i]);
                $finish;
            end
        end
        $display("PASS: Nintendo Joybus (poll=0x%02x) -> 10 Mbaud UART zero-copy bridge decoded [90 30 40 E0] (0 host bytes)!", joy_cmd_got);
        $finish;
    end
"""
    ok, out = rv.run_sv_test("demo2_joybus_uart", body)
    return ok, {"demo": "Nintendo GameCube/N64 Joybus -> UART Zero-Copy Bridge", "passed": ok, "detail": out}


def run_demo3_fuzzer_asic_to_asic() -> Tuple[bool, dict]:
    """100% ASIC-to-ASIC Wire-Speed Fuzzer: PEC1 Manchester TX + Fault Injector -> PEC0 10BASE-T RX.
    Runs 4 back-to-back frames WITHOUT restarting PEC0:
      Frame 0: Clean valid Ethernet frame     -> CRC_OK=1, REFLEX_ERR=0
      Frame 1: 1-bit CRC fault injected       -> CRC_OK=0, REFLEX_ERR=0
      Frame 2: Physical Manchester violation  -> CRC_OK=0, REFLEX_ERR=1
      Frame 3: Clean recovery frame           -> CRC_OK=1, REFLEX_ERR=0
    """
    p_rx = dfw.demo3_eth_fuzzer_rx(half_bit_clks=8)
    p_tx_clean = dfw.demo3_eth_fuzzer_tx("clean", half_bit_clks=8)
    p_tx_crc   = dfw.demo3_eth_fuzzer_tx("crc_flip", half_bit_clks=8)
    p_tx_viol  = dfw.demo3_eth_fuzzer_tx("manch_viol", half_bit_clks=8)

    # Note: WireForge allows reloading stopped PEC1 via 4-bit cfg_mode WHILE PEC0 keeps running!
    start_both  = a.global_ctrl_cmd(pec0_run=True, pec1_run=True,  ring_mode=a.RING_SPLIT_64, host_lane_sel=0)
    stop_pec1   = a.global_ctrl_cmd(pec0_run=True, pec1_run=False, ring_mode=a.RING_SPLIT_64, host_lane_sel=0)

    body = f"""
    reg [7:0] st [0:3];
    // Direct ASIC-to-ASIC wire: PEC1 TX (uio[5:4] = carrier,manch) -> PEC0 RX (uio[1:0])!
    always @(*) begin
        ext_oe[1:0]  = 2'b11;
        ext_drv[1:0] = uio_out[5:4];
    end

    initial begin
        do_reset();
        // Load PEC0 (continuous fuzzer monitor) + PEC1 (clean TX)
        {rv.sv_cmd_lines(p_rx.to_commands() + p_tx_clean.to_commands())}
        // Frame 0: Clean frame
        send_cmd(32'h{start_both:08x});
        repeat (1800) @(posedge clk);

        // Stop ONLY PEC1 (PEC0 stays live!) -> reload PEC1 with CRC-fault injector -> fire Frame 1!
        send_cmd(32'h{stop_pec1:08x});
        {rv.sv_cmd_lines(p_tx_crc.to_commands())}
        send_cmd(32'h{start_both:08x});
        repeat (1800) @(posedge clk);

        // Stop ONLY PEC1 -> reload PEC1 with Physical Manchester Violation injector -> fire Frame 2!
        send_cmd(32'h{stop_pec1:08x});
        {rv.sv_cmd_lines(p_tx_viol.to_commands())}
        send_cmd(32'h{start_both:08x});
        repeat (1800) @(posedge clk);

        // Stop ONLY PEC1 -> reload PEC1 with Clean Recovery frame -> fire Frame 3!
        send_cmd(32'h{stop_pec1:08x});
        {rv.sv_cmd_lines(p_tx_clean.to_commands())}
        send_cmd(32'h{start_both:08x});
        repeat (1800) @(posedge clk);

        // Drain the 4 status bytes logged by PEC0: bit7=CRC_OK, bit6=REFLEX_ERR
        host_pop_byte(st[0]);
        host_pop_byte(st[1]);
        host_pop_byte(st[2]);
        host_pop_byte(st[3]);

        // Frame 0: CRC_OK=1, ERR=0
        if (st[0][7] !== 1'b1 || st[0][6] !== 1'b0) begin
            $display("FAIL: Frame 0 (clean) status=%02x exp CRC_OK=1,ERR=0", st[0]); $finish;
        end
        // Frame 1: CRC_OK=0, ERR=0 (CRC fault caught!)
        if (st[1][7] !== 1'b0 || st[1][6] !== 1'b0) begin
            $display("FAIL: Frame 1 (CRC flip) status=%02x exp CRC_OK=0,ERR=0", st[1]); $finish;
        end
        // Frame 2: CRC_OK=0, ERR=1 (Physical Manchester violation caught by Reflex Table!)
        if (st[2][7] !== 1'b0 || st[2][6] !== 1'b1) begin
            $display("FAIL: Frame 2 (Manch viol) status=%02x exp CRC_OK=0,ERR=1", st[2]); $finish;
        end
        // Frame 3: CRC_OK=1, ERR=0 (Clean recovery without resetting PEC0!)
        if (st[3][7] !== 1'b1 || st[3][6] !== 1'b0) begin
            $display("FAIL: Frame 3 (recovery) status=%02x exp CRC_OK=1,ERR=0", st[3]); $finish;
        end
        $display("PASS: ASIC-to-ASIC Fuzzer 4/4 exact: Clean(%02x) -> CRC_Fault(%02x) -> Manch_Glitch(%02x) -> Recovery(%02x)",
                 st[0], st[1], st[2], st[3]);
        $finish;
    end
"""
    ok, out = rv.run_sv_test("demo3_fuzzer", body)
    return ok, {"demo": "Wire-Speed ASIC-to-ASIC Protocol Fuzzer & Fault Injector", "passed": ok, "detail": out}


def run_demo4_hitless_role_morph() -> Tuple[bool, dict]:
    """Hitless Live Role Morphing: PEC0 passive UART sniffer triggers hardware `hitless_arm`
    via EVENT[3] on magic byte 0xA5 -> atomic 1-clock handoff to PEC1 active responder (0xCA, 0xFE)!
    """
    p0, p1 = dfw.demo4_hitless_sniffer_to_responder(magic_byte=0xA5)
    wire_bytes = [0x11, 0x22, 0xA5]
    w_sv = "\n".join(f"        bus_tx[{i}] = 8'h{b:02x};" for i, b in enumerate(wire_bytes))

    # Start PEC0 passive sniffer only
    start_sniff = a.global_ctrl_cmd(pec0_run=True,  pec1_run=False, ring_mode=a.RING_SPLIT_64, host_lane_sel=0)
    # Arm hitless swap: on EVENT[3], atomically set pec0_run=0, pec1_run=1!
    arm_swap    = a.global_ctrl_cmd(pec0_run=False, pec1_run=True,  ring_mode=a.RING_SPLIT_64, host_lane_sel=0, hitless_arm=True)

    body = f"""
    reg [7:0] bus_tx [0:2];
    reg [7:0] sniff_got [0:2];
    reg [7:0] reply_got [0:1];
    integer i, b, ub, r_cnt = 0;
    integer contention_cycles = 0;
    integer evt_cyc = -1, swap_cyc = -1, cyc = 0;
    reg armed = 0;

    // Cycle-by-cycle safety & exact handoff latency monitor!
    always @(posedge clk) begin
        if (rst_n) begin
            cyc <= cyc + 1;
            // PEC0 must NEVER drive any pin while sniffing, and both cores must never contend!
            if (uio_oe[3:0] !== 4'h0) contention_cycles <= contention_cycles + 1;
            if (armed && evt_cyc < 0 && dut.pec0_evt_out[3]) evt_cyc <= cyc;
            if (armed && evt_cyc >= 0 && swap_cyc < 0 && dut.pec1_run && !dut.pec0_run) swap_cyc <= cyc;
        end
    end

    // Independent 10 Mbaud UART decoder watching PEC1's active reply on uio[4]
    reg [7:0] r_sh;
    initial begin
        wait (rst_n == 1 && uio_oe[4] == 1);
        repeat (2) begin
            @(negedge uio_in[4]);
            #150;
            r_sh = 0;
            for (ub = 0; ub < 8; ub = ub + 1) begin
                r_sh[ub] = uio_in[4];
                #100;
            end
            reply_got[r_cnt] = r_sh;
            r_cnt = r_cnt + 1;
        end
    end

    initial begin
{w_sv}
        do_reset();
        ext_oe[1] = 1'b1; ext_drv[1] = 1'b1; // UART idle high on uio[1]
        // Pre-load BOTH PEC0 (passive sniffer) and PEC1 (active responder) before starting!
        {rv.sv_cmd_lines(p0.to_commands() + p1.to_commands())}
        send_cmd(32'h{start_sniff:08x});
        // Arm atomic hardware hitless role morphing (PEC0 -> PEC1 on EVENT[3])!
        send_cmd(32'h{arm_swap:08x});
        armed = 1;
        repeat (10) @(posedge clk);

        // External bus transmits 0x11, 0x22 (ignored -> stays passive), then magic 0xA5!
        for (i = 0; i < 3; i = i + 1) begin
            ext_drv[1] = 1'b0; repeat (10) @(posedge clk); // START
            for (b = 0; b < 8; b = b + 1) begin
                ext_drv[1] = bus_tx[i][b];
                repeat (10) @(posedge clk);
            end
            ext_drv[1] = 1'b1; repeat (20) @(posedge clk); // STOP + gap
        end

        // Wait for PEC1 to finish transmitting its autonomous 0xCA, 0xFE reply!
        repeat (400) @(posedge clk);

        // Drain the 3 bytes sniffed by PEC0 before swap
        for (i = 0; i < 3; i = i + 1) begin
            host_pop_byte(sniff_got[i]);
            if (sniff_got[i] !== bus_tx[i]) begin
                $display("FAIL: Sniffed[%0d] got %02x exp %02x", i, sniff_got[i], bus_tx[i]);
                $finish;
            end
        end
        if (contention_cycles != 0) begin
            $display("FAIL: Sniffer/contention OE violation on %0d cycles", contention_cycles);
            $finish;
        end
        if (evt_cyc < 0 || swap_cyc < 0 || (swap_cyc - evt_cyc) != 1) begin
            $display("FAIL: Handoff latency bad: evt=%0d swap=%0d", evt_cyc, swap_cyc);
            $finish;
        end
        if (r_cnt != 2 || reply_got[0] !== 8'hCA || reply_got[1] !== 8'hFE) begin
            $display("FAIL: Active reply got cnt=%0d [%02x %02x] exp [CA FE]", r_cnt, reply_got[0], reply_got[1]);
            $finish;
        end
        $display("PASS: Hitless role morph (Sniffer->Responder): sniffed [11 22 A5], atomic handoff=%0d clk (10 ns), 0 contention, active reply [CA FE]!",
                 swap_cyc - evt_cyc);
        $finish;
    end
"""
    ok, out = rv.run_sv_test("demo4_hitless", body)
    return ok, {"demo": "Hitless Live Role Morphing (Passive Sniffer -> Active Responder)", "passed": ok, "detail": out}


def main() -> int:
    runners = [
        run_demo1_eth_to_ws2812b,
        run_demo2_joybus_to_uart,
        run_demo3_fuzzer_asic_to_asic,
        run_demo4_hitless_role_morph,
    ]
    results = []
    all_ok = True
    for fn in runners:
        ok, res = fn()
        print(f"[{'PASS' if ok else 'FAIL'}] {res['demo']}\n       {res['detail']}")
        results.append(res)
        if not ok:
            all_ok = False

    out_path = ROOT / "demos" / "demo_results.json"
    out_path.write_text(json.dumps({"all_passed": all_ok, "demos": results}, indent=2))
    print(f"\nSaved ASIC-only demo evidence to {out_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
