#!/usr/bin/env python3
"""WireForge autonomous ASIC-only demo runner.

Simulates the four demos on the frozen tt_um_joshua_wireforge RTL with Icarus
Verilog at the 60 MHz signoff clock (info.yaml clock_hz). Every external peer is
timed in real nanoseconds from the protocol spec and runs asynchronously to the
chip clock; every check measures the waveform on the pads with $realtime.

  1. 10BASE-T (10 Mb/s) Ethernet -> header strip -> WS2812B LEDs, 0 host bytes
  2. Nintendo Joybus (250 kb/s) -> 10 Mbaud UART, 0 host bytes
  3. ASIC-to-ASIC 10 Mb/s Manchester fault injector -> CRC-32 / violation monitor
  4. Hitless role swap: passive 10 Mbaud UART sniffer -> active responder

Negative controls prove the checks can fail: a corrupted Ethernet frame must be
rejected by the CRC check, and a single host byte pushed during a "0 host bytes"
window must be caught by the host-port monitor.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
sys.path.insert(0, str(ROOT / "demos"))
sys.path.insert(0, str(ROOT / "test"))

import wf_asm as a  # noqa: E402
import wf_demos_fw as dfw  # noqa: E402
import run_verification as rv  # noqa: E402

CLK_MHZ = dfw.F_CLK_MHZ
if abs(CLK_MHZ - rv.F_CLK_MHZ) > 1e-9:
    raise SystemExit(f"Clock mismatch: info.yaml {CLK_MHZ} MHz vs test header {rv.F_CLK_MHZ} MHz")
CLK_NS = 1000.0 / CLK_MHZ
UART_BIT_NS = 1e9 / dfw.UART_BAUD


def _sim(name: str, body: str) -> Tuple[bool, str]:
    return rv.run_sv_test(name, body, clk_mhz=CLK_MHZ)


# ---------------------------------------------------------------------------
# Shared SystemVerilog snippets
# ---------------------------------------------------------------------------
# Host-port monitor for the "0 host bytes" claim. While `live` is 1 it counts every
# change on ui_in (the only host input), every accepted host TX/RX nibble at the
# ring fabric, and every decoded 32-bit command. All must stay 0.
HOST_MONITOR_SV = """
    reg live = 0;
    integer host_ui_edges = 0, host_tx_nibbles = 0, host_rx_nibbles = 0, host_cmds = 0;
    always @(ui_in) if (live) host_ui_edges = host_ui_edges + 1;
    always @(posedge clk) if (live) begin
        if (dut.u_ring.host_tx_fire) host_tx_nibbles = host_tx_nibbles + 1;
        if (dut.u_ring.host_rx_fire) host_rx_nibbles = host_rx_nibbles + 1;
        if (dut.cmd_valid)           host_cmds       = host_cmds + 1;
    end
    task automatic check_no_host;
        begin
            if (host_ui_edges != 0 || host_tx_nibbles != 0 || host_rx_nibbles != 0 || host_cmds != 0) begin
                $display("FAIL: host traffic during live window: ui_in edges=%0d tx nibbles=%0d rx nibbles=%0d cmds=%0d",
                         host_ui_edges, host_tx_nibbles, host_rx_nibbles, host_cmds);
                $finish;
            end
        end
    endtask
"""


def uart_monitor_sv(pfx: str, pin: int, nbytes: int, bit_ns: float) -> str:
    """Independent 8N1 UART receiver on uio[pin]. Samples bit centres in real time,
    requires a valid START (low at 0.5 bit) and STOP (high at 9.5 bits), and checks
    that every edge inside a frame lies on the bit grid (+-1 ns), which pins the baud."""
    return f"""
    reg [7:0] {pfx}_got [0:{nbytes - 1}];
    integer {pfx}_cnt = 0, {pfx}_b, {pfx}_q;
    reg [7:0] {pfx}_sh;
    reg {pfx}_in_frame = 0;
    real {pfx}_t0 = 0, {pfx}_dt, {pfx}_dev, {pfx}_maxdev = 0;
    always @(uio_in[{pin}]) if ({pfx}_in_frame) begin
        {pfx}_dt = $realtime - {pfx}_t0;
        {pfx}_q = $rtoi({pfx}_dt / {bit_ns:.4f} + 0.5);
        {pfx}_dev = {pfx}_dt - {pfx}_q * {bit_ns:.4f};
        if ({pfx}_dev < 0) {pfx}_dev = -{pfx}_dev;
        if ({pfx}_dev > {pfx}_maxdev) {pfx}_maxdev = {pfx}_dev;
        if ({pfx}_dev > 1.0) begin
            $display("FAIL: UART uio[{pin}] edge %0.2f ns into frame %0d is off the {bit_ns:.1f} ns bit grid", {pfx}_dt, {pfx}_cnt);
            $finish;
        end
    end
    initial begin
        wait (rst_n == 1 && uio_oe[{pin}] == 1 && uio_in[{pin}] == 1);
        repeat ({nbytes}) begin
            @(negedge uio_in[{pin}]);
            {pfx}_t0 = $realtime;
            {pfx}_in_frame = 1;
            #({bit_ns / 2:.4f});
            if (uio_in[{pin}] !== 1'b0) begin
                $display("FAIL: UART uio[{pin}] byte %0d: START bit not low at its centre", {pfx}_cnt); $finish;
            end
            {pfx}_sh = 0;
            for ({pfx}_b = 0; {pfx}_b < 8; {pfx}_b = {pfx}_b + 1) begin
                #({bit_ns:.4f});
                {pfx}_sh[{pfx}_b] = uio_in[{pin}];
            end
            #({bit_ns:.4f});
            if (uio_in[{pin}] !== 1'b1) begin
                $display("FAIL: UART uio[{pin}] byte %0d: framing error (STOP bit low)", {pfx}_cnt); $finish;
            end
            #({bit_ns / 2 - 1.5:.4f});   // end of STOP bit (minus margin) closes the grid window
            {pfx}_in_frame = 0;
            {pfx}_got[{pfx}_cnt] = {pfx}_sh;
            {pfx}_cnt = {pfx}_cnt + 1;
        end
    end
"""


def _wait_until(cond: str, timeout_ns: float, what: str) -> str:
    cyc = int(timeout_ns / CLK_NS) + 1
    return f"""
        for (w = 0; w < {cyc} && !({cond}); w = w + 1) @(posedge clk);
        if (!({cond})) begin $display("FAIL: timeout after {timeout_ns / 1000:.0f} us waiting for {what}"); $finish; end"""


# ---------------------------------------------------------------------------
# Demo 1: 10BASE-T Ethernet -> WS2812B
# ---------------------------------------------------------------------------
ETH_HDR = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xCA, 0xFE, 0xBA, 0xBE, 0x00, 0x01, 0x88, 0xB5])
# 3 LEDs in WS2812B GRB order: red, cyan, amber
RGB_PAYLOAD = bytes([0x00, 0xFF, 0x00, 0xAA, 0x00, 0x55, 0x42, 0xE7, 0x19])

# Classic WS2812B datasheet (Worldsemi): +-150 ns on every phase.
WS_TOL_NS = 150.0


def run_demo1_once(phase_ns: float = 0.0, ppm: float = 0.0, jitter_ns: float = 0.0, seed: int = 1,
                   corrupt_bit: int = -1) -> Tuple[bool, str]:
    body_bytes = ETH_HDR + RGB_PAYLOAD
    fcs = rv.crc32_ieee(body_bytes)
    frame = bytearray(body_bytes + bytes([(fcs >> (8 * k)) & 0xFF for k in range(4)]))
    if corrupt_bit >= 0:   # negative control: flip one header bit, keep the original FCS
        frame[corrupt_bit // 8] ^= 1 << (corrupt_bit % 8)
    halfs = rv.encode_eth_manchester_halfbits(bytes(frame))
    half_ns = dfw.ETH_HALF_BIT_NS / (1.0 + ppm * 1e-6)

    p0, p1 = dfw.demo1_eth_to_ws2812b(hdr_bytes=len(ETH_HDR), rgb_bytes=len(RGB_PAYLOAD), clk_mhz=CLK_MHZ)
    half_sv = "\n".join(f"        eth_halfs[{i}] = 1'b{h};" for i, h in enumerate(halfs))
    exp_sv = "\n".join(f"        exp_rgb[{i}] = 8'h{b:02x};" for i, b in enumerate(RGB_PAYLOAD))
    nbits = len(RGB_PAYLOAD) * 8
    t0h, t1h = dfw.WS_T0H_NS, dfw.WS_T1H_NS
    t0l, t1l = dfw.WS_T0L_NS, dfw.WS_T1L_NS
    tol = WS_TOL_NS

    body = f"""
    reg eth_halfs [0:{len(halfs) - 1}];
    reg [7:0] exp_rgb [0:{len(RGB_PAYLOAD) - 1}];
    reg [7:0] got_rgb [0:{len(RGB_PAYLOAD) - 1}];
    integer i, w, k, lcg;
    real eth_t0, eth_tgt, eth_jit;
    reg drive_eth = 0, eth_done = 0;
{HOST_MONITOR_SV}
    // 10BASE-T PHY model on uio[5:4] = {{carrier, data}}: {half_ns:.6f} ns half-bits
    // ({ppm:+.0f} ppm), start phase {phase_ns} ns, +-{jitter_ns} ns edge jitter. Asynchronous to clk.
    initial begin
        wait (drive_eth);
        #({phase_ns});
        eth_t0 = $realtime;
        lcg = {seed};
        for (k = 0; k < {len(halfs)}; k = k + 1) begin
            ext_drv[5:4] = {{1'b1, eth_halfs[k]}};
            lcg = lcg * 1103515245 + 12345;
            eth_jit = {jitter_ns} * ($itor((lcg >>> 8) & 32'hFFFF) / 32767.5 - 1.0);
            eth_tgt = eth_t0 + (k + 1) * {half_ns:.6f} + ((k + 1 < {len(halfs)}) ? eth_jit : 0.0);
            #(eth_tgt - $realtime);
        end
        ext_drv[5:4] = 2'b00;   // end of frame: carrier off
        eth_done = 1;
    end

    // WS2812B receiver model on uio[0]: classifies each pulse by its HIGH time and
    // checks HIGH and LOW phases against the datasheet windows (nominal +-{tol:.0f} ns).
    real ws_t_rise = -1.0, ws_t_fall = -1.0, ws_th, ws_tl;
    real min_t0h = 1e9, max_t0h = 0, min_t1h = 1e9, max_t1h = 0;
    real min_t0l = 1e9, max_t0l = 0, min_t1l = 1e9, max_t1l = 0;
    integer bit_cnt = 0, byte_cnt = 0, ws_last = -1;
    reg [7:0] led_sh = 0;
    always @(posedge uio_in[0]) if (live) begin
        if (ws_t_fall >= 0) begin
            ws_tl = $realtime - ws_t_fall;
            if (ws_last == 0) begin
                if (ws_tl < min_t0l) min_t0l = ws_tl;
                if (ws_tl > max_t0l) max_t0l = ws_tl;
                if (ws_tl < {t0l - tol} || ws_tl > {t0l + tol}) begin
                    $display("FAIL: WS2812B T0L %0.2f ns before bit %0d outside {t0l - tol:.0f}-{t0l + tol:.0f} ns", ws_tl, bit_cnt); $finish;
                end
            end else begin
                if (ws_tl < min_t1l) min_t1l = ws_tl;
                if (ws_tl > max_t1l) max_t1l = ws_tl;
                if (ws_tl < {t1l - tol} || ws_tl > {t1l + tol}) begin
                    $display("FAIL: WS2812B T1L %0.2f ns before bit %0d outside {t1l - tol:.0f}-{t1l + tol:.0f} ns", ws_tl, bit_cnt); $finish;
                end
            end
        end
        ws_t_rise = $realtime;
    end
    always @(negedge uio_in[0]) if (live && ws_t_rise >= 0) begin
        ws_th = $realtime - ws_t_rise;
        if (ws_th >= {t0h - tol} && ws_th <= {t0h + tol}) begin
            if (ws_th < min_t0h) min_t0h = ws_th;
            if (ws_th > max_t0h) max_t0h = ws_th;
            led_sh = {{led_sh[6:0], 1'b0}};
            ws_last = 0;
        end else if (ws_th >= {t1h - tol} && ws_th <= {t1h + tol}) begin
            if (ws_th < min_t1h) min_t1h = ws_th;
            if (ws_th > max_t1h) max_t1h = ws_th;
            led_sh = {{led_sh[6:0], 1'b1}};
            ws_last = 1;
        end else begin
            $display("FAIL: out-of-spec WS2812B HIGH pulse %0.2f ns at bit %0d", ws_th, bit_cnt); $finish;
        end
        bit_cnt = bit_cnt + 1;
        if (bit_cnt > {nbits}) begin
            $display("FAIL: WS2812B extra pulse (bit %0d, expected {nbits})", bit_cnt); $finish;
        end
        if ((bit_cnt % 8) == 0) begin
            got_rgb[byte_cnt] = led_sh;
            byte_cnt = byte_cnt + 1;
        end
        ws_t_fall = $realtime;
    end

    initial begin
{half_sv}
{exp_sv}
        do_reset();
        {rv.sv_cmd_lines(p0.to_commands() + p1.to_commands() + [a.status_sel_cmd(1)])}
        // RING_BRIDGE_BI: Ring B carries PEC1 RX bytes straight to PEC0 TX.
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_BRIDGE_BI):08x});
        repeat (4) @(posedge clk);         // let the start command commit
        live = 1;                          // no host activity allowed from here on
        ext_oe[5:4] = 2'b11; ext_drv[5:4] = 2'b00;
        #200;
        drive_eth = 1;
        {_wait_until("eth_done", 60_000, "the Ethernet frame")}
        {_wait_until(f"bit_cnt == {nbits}", 120_000, "all WS2812B bits")}
        // WS2812B latch: the line must stay LOW for the reset time after the last bit.
        #({dfw.WS_RESET_NS + 1000.0});
        if (uio_in[0] !== 1'b0 || bit_cnt != {nbits} || ($realtime - ws_t_fall) < {dfw.WS_RESET_NS}) begin
            $display("FAIL: WS2812B reset/latch: line=%b bits=%0d low for %0.0f ns", uio_in[0], bit_cnt, $realtime - ws_t_fall); $finish;
        end
        live = 0;
        check_no_host();
        if (!dut.pec1_done || !stat1) begin
            $display("FAIL: Ethernet CRC-32 check failed (pec1_done=%0d crc_ok=%0d)", dut.pec1_done, stat1); $finish;
        end
        if (dut.u_pec1.rx_overrun || dut.u_pec0.tx_underrun || dut.ring_b_occ != 0) begin
            $display("FAIL: ring error: rx_overrun=%0d tx_underrun=%0d ring_b_occ=%0d",
                     dut.u_pec1.rx_overrun, dut.u_pec0.tx_underrun, dut.ring_b_occ); $finish;
        end
        if (byte_cnt != {len(RGB_PAYLOAD)}) begin
            $display("FAIL: WS2812B decoded %0d bytes, exp {len(RGB_PAYLOAD)}", byte_cnt); $finish;
        end
        for (i = 0; i < {len(RGB_PAYLOAD)}; i = i + 1)
            if (got_rgb[i] !== exp_rgb[i]) begin
                $display("FAIL: LED byte[%0d] got %02x exp %02x", i, got_rgb[i], exp_rgb[i]); $finish;
            end
        // The firmware is cycle-exact: HIGH times must be exactly nominal, LOW times nominal
        // or nominal + 1 clock (RING_PULL at a byte boundary).
        if (min_t0h < {t0h - 0.5} || max_t0h > {t0h + 0.5} || min_t1h < {t1h - 0.5} || max_t1h > {t1h + 0.5} ||
            min_t0l < {t0l - 0.5} || max_t0l > {t0l + CLK_NS + 0.5} || min_t1l < {t1l - 0.5} || max_t1l > {t1l + CLK_NS + 0.5}) begin
            $display("FAIL: WS2812B timing not exact: T0H %0.2f-%0.2f T1H %0.2f-%0.2f T0L %0.2f-%0.2f T1L %0.2f-%0.2f",
                     min_t0h, max_t0h, min_t1h, max_t1h, min_t0l, max_t0l, min_t1l, max_t1l); $finish;
        end
        $display("PASS: 10BASE-T 10 Mb/s (%0.3f ns half-bits) -> WS2812B: 14B header stripped, CRC-32 OK, 3 LEDs [%02x%02x%02x %02x%02x%02x %02x%02x%02x] exact, T0H=%0.2f-%0.2f T1H=%0.2f-%0.2f T0L=%0.2f-%0.2f T1L=%0.2f-%0.2f ns, reset>=50 us, 0 host bytes",
                 {half_ns:.6f}, got_rgb[0], got_rgb[1], got_rgb[2], got_rgb[3], got_rgb[4], got_rgb[5], got_rgb[6], got_rgb[7], got_rgb[8],
                 min_t0h, max_t0h, min_t1h, max_t1h, min_t0l, max_t0l, min_t1l, max_t1l);
        $finish;
    end
"""
    return _sim("demo1_eth_ws2812b", body)


# Async PHY robustness sweep: start phase across one clock, +-100 ppm (the 802.3
# 10BASE-T transmitter tolerance is +-0.01 %) and +-8 ns random jitter on every edge
# (up to 16 ns edge-to-edge). Measured limits at 60 MHz: the edge-timed PEC1 decoder
# passes all of these and fails 6/12 phase/ppm cases at +-12 ns; a CDR mid-tick decoder
# (the pre-60 MHz design) already fails 6/12 at +-4 ns and 12/12 at +-8 ns.
DEMO1_SWEEP = [(ph, ppm, jit, seed)
               for ph in (0.0, 4.2, 8.3, 12.5)
               for ppm in (-100.0, 0.0, 100.0)
               for (jit, seed) in ((0.0, 1), (8.0, 7))]


def run_demo1_eth_to_ws2812b() -> Tuple[bool, dict]:
    ok, out = run_demo1_once()
    sweep: List[Dict] = []
    for ph, ppm, jit, seed in DEMO1_SWEEP:
        s_ok, s_out = run_demo1_once(phase_ns=ph, ppm=ppm, jitter_ns=jit, seed=seed)
        sweep.append({"phase_ns": ph, "ppm": ppm, "jitter_ns": jit, "passed": s_ok,
                      "detail": s_out.splitlines()[0] if s_out else ""})
    n_ok = sum(s["passed"] for s in sweep)
    all_ok = ok and n_ok == len(sweep)
    detail = out + f"\nPHY sweep (phase x ppm x jitter): {n_ok}/{len(sweep)} passed"
    for s in sweep:
        if not s["passed"]:
            detail += f"\n  FAILED phase={s['phase_ns']} ns ppm={s['ppm']:+.0f} jitter={s['jitter_ns']} ns: {s['detail']}"
    return all_ok, {"demo": "10BASE-T Ethernet (10 Mb/s) -> WS2812B LED strip (zero-copy bridge)",
                    "passed": all_ok, "clk_mhz": CLK_MHZ, "detail": detail, "phy_sweep": sweep}


# ---------------------------------------------------------------------------
# Demo 2: Joybus -> UART
# ---------------------------------------------------------------------------
def run_demo2_once(inject_host_byte: bool = False) -> Tuple[bool, str]:
    poll_cmd = 0x01
    # N64 controller state: A+Start (0x90), Z+R (0x30), stick X=+64 (0x40), stick Y=-32 (0xE0)
    ctrl_reply = [0x90, 0x30, 0x40, 0xE0]
    p0, p1 = dfw.demo2_joybus_to_uart(poll_cmd=poll_cmd, reply_bytes=len(ctrl_reply), clk_mhz=CLK_MHZ)
    rep_sv = "\n".join(f"        ctrl_reply[{i}] = 8'h{b:02x};" for i, b in enumerate(ctrl_reply))
    s, l, per = dfw.JOY_SHORT_NS, dfw.JOY_LONG_NS, dfw.JOY_BIT_NS
    # NEGATIVE CONTROL: one raw host-port byte strobe (2 nibbles on ui_in[3:0] with ui_in[4])
    # mid-run. host_push_byte() is not used because it blocks while the bridged ring refuses
    # host data; the monitor must flag the pin activity whether or not the ring accepts it.
    inject = ("        #20000;\n"
              "        @(negedge clk); ui_in[4] = 1'b1; ui_in[3:0] = 4'h5; @(negedge clk); ui_in[3:0] = 4'hA;\n"
              "        @(negedge clk); ui_in[4] = 1'b0; ui_in[3:0] = 4'h0;\n"
              if inject_host_byte else "")

    body = f"""
    reg [7:0] ctrl_reply [0:3];
    reg [7:0] joy_cmd_got = 0;
    integer jb_bits = 0, rb, rbit, i, w;
    reg jb_mon = 0, jb_replying = 0;
    real jb_t_fall = -1.0, jb_low, jb_per;
    real jb_min_s = 1e9, jb_max_s = 0, jb_min_l = 1e9, jb_max_l = 0, jb_min_p = 1e9, jb_max_p = 0, jb_stop = 0;
{HOST_MONITOR_SV}
    // Joybus controller model on open-drain uio[0]: measures the console's LOW pulses
    // and bit periods in ns.
    always @(negedge uio_in[0]) if (jb_mon && !jb_replying) begin
        if (jb_t_fall >= 0) begin
            jb_per = $realtime - jb_t_fall;
            if (jb_per < jb_min_p) jb_min_p = jb_per;
            if (jb_per > jb_max_p) jb_max_p = jb_per;
        end
        jb_t_fall = $realtime;
    end
    always @(posedge uio_in[0]) if (jb_mon && !jb_replying && jb_t_fall >= 0) begin
        jb_low = $realtime - jb_t_fall;
        if (jb_bits < 8) begin
            if (jb_low >= 2500 && jb_low <= 3500) begin
                joy_cmd_got = {{joy_cmd_got[6:0], 1'b0}};
                if (jb_low < jb_min_l) jb_min_l = jb_low;
                if (jb_low > jb_max_l) jb_max_l = jb_low;
            end else if (jb_low >= 600 && jb_low <= 1500) begin
                joy_cmd_got = {{joy_cmd_got[6:0], 1'b1}};
                if (jb_low < jb_min_s) jb_min_s = jb_low;
                if (jb_low > jb_max_s) jb_max_s = jb_low;
            end else begin
                $display("FAIL: bad Joybus console pulse %0.2f ns at bit %0d", jb_low, jb_bits); $finish;
            end
            jb_bits = jb_bits + 1;
        end else if (jb_bits == 8) begin
            if (jb_low < 600 || jb_low > 1500) begin
                $display("FAIL: bad Joybus console stop bit %0.2f ns", jb_low); $finish;
            end
            jb_stop = jb_low;
            jb_bits = 9;
            jb_replying = 1;
        end
    end

    // Controller reply: 3 us turnaround, 4 bytes MSB-first, then the 2 us controller stop bit.
    initial begin
        wait (jb_replying == 1);
        #3000;
        for (rb = 0; rb < 4; rb = rb + 1)
            for (rbit = 7; rbit >= 0; rbit = rbit - 1) begin
                ext_oe[0] = 1'b1; ext_drv[0] = 1'b0;
                if (ctrl_reply[rb][rbit]) begin #{s:.1f}; ext_oe[0] = 1'b0; #{l:.1f}; end
                else                      begin #{l:.1f}; ext_oe[0] = 1'b0; #{s:.1f}; end
            end
        ext_oe[0] = 1'b1; ext_drv[0] = 1'b0; #2000; ext_oe[0] = 1'b0;
    end
{uart_monitor_sv("u", 4, 4, UART_BIT_NS)}
    initial begin
{rep_sv}
        do_reset();
        pullup_mask = 8'b0000_0001;        // Joybus pull-up on uio[0]
        {rv.sv_cmd_lines(p0.to_commands() + p1.to_commands())}
        jb_mon = 1;
        // RING_BRIDGE_0TO1: PEC0 (Joybus) -> Ring A -> PEC1 (UART TX)
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_BRIDGE_0TO1):08x});
        repeat (4) @(posedge clk);         // let the start command commit
        live = 1;
{inject}        {_wait_until("u_cnt == 4", 400_000, "4 bridged UART bytes")}
        #2000;
        live = 0;
        check_no_host();
        if (joy_cmd_got !== 8'h{poll_cmd:02x} || jb_bits != 9) begin
            $display("FAIL: Joybus poll cmd got %02x (%0d bits) exp {poll_cmd:02x}", joy_cmd_got, jb_bits); $finish;
        end
        // Cycle-exact firmware: pulses and bit period must be nominal to within 1 ns.
        if (jb_min_s < {s - 1} || jb_max_s > {s + 1} || jb_min_l < {l - 1} || jb_max_l > {l + 1} ||
            jb_min_p < {per - 1} || jb_max_p > {per + 1} || jb_stop < {s - 1} || jb_stop > {s + 1}) begin
            $display("FAIL: Joybus timing: 1=%0.2f-%0.2f 0=%0.2f-%0.2f period=%0.2f-%0.2f stop=%0.2f ns",
                     jb_min_s, jb_max_s, jb_min_l, jb_max_l, jb_min_p, jb_max_p, jb_stop); $finish;
        end
        if (u_cnt != 4) begin
            $display("FAIL: bridged UART received %0d bytes, exp 4", u_cnt); $finish;
        end
        for (i = 0; i < 4; i = i + 1)
            if (u_got[i] !== ctrl_reply[i]) begin
                $display("FAIL: Joybus->UART byte[%0d] got %02x exp %02x", i, u_got[i], ctrl_reply[i]); $finish;
            end
        if (dut.u_pec0.rx_overrun || dut.u_pec1.tx_underrun) begin
            $display("FAIL: ring error rx_overrun=%0d tx_underrun=%0d", dut.u_pec0.rx_overrun, dut.u_pec1.tx_underrun); $finish;
        end
        $display("PASS: Joybus poll 0x%02x (1 us LOW=%0.2f ns, 3 us LOW=%0.2f ns, bit=%0.2f ns, stop=%0.2f ns) -> reply [%02x %02x %02x %02x] -> 10 Mbaud 8N1 UART (edges on %0.1f ns grid, max dev %0.3f ns), 0 host bytes",
                 joy_cmd_got, jb_min_s, jb_min_l, jb_min_p, jb_stop, u_got[0], u_got[1], u_got[2], u_got[3], {UART_BIT_NS:.1f}, u_maxdev);
        $finish;
    end
"""
    return _sim("demo2_joybus_uart", body)


def run_demo2_joybus_to_uart() -> Tuple[bool, dict]:
    ok, out = run_demo2_once()
    return ok, {"demo": "Nintendo Joybus (250 kb/s) -> 10 Mbaud UART (zero-copy bridge)",
                "passed": ok, "clk_mhz": CLK_MHZ, "detail": out}


# ---------------------------------------------------------------------------
# Demo 3: ASIC-to-ASIC Manchester fault injector
# ---------------------------------------------------------------------------
def _bits_lsb_first(data: bytes) -> List[int]:
    return [(b >> i) & 1 for b in data for i in range(8)]


def _bitvec(bits: List[int]) -> int:
    return sum(b << i for i, b in enumerate(bits))


def run_demo3_fuzzer_asic_to_asic() -> Tuple[bool, dict]:
    """PEC1 TX + fault injector -> PEC0 RX, four frames without restarting PEC0:
      0 clean -> CRC_OK=1 ERR=0      1 one FCS bit flipped -> CRC_OK=0 ERR=0
      2 Manchester violation -> ERR=1   3 clean recovery -> CRC_OK=1 ERR=0
    An independent wire decoder checks each frame on the pads in real time."""
    p_rx = dfw.demo3_eth_fuzzer_rx(clk_mhz=CLK_MHZ)
    p_tx = {m: dfw.demo3_eth_fuzzer_tx(m, clk_mhz=CLK_MHZ) for m in ("clean", "crc_flip", "manch_viol")}

    head = bytes([0x55] * dfw.DEMO3_PREAMBLE_BYTES + [0xD5])
    payload = bytes([dfw.DEMO3_PAYLOAD] * dfw.DEMO3_PAYLOAD_BYTES)
    fcs = rv.crc32_ieee(payload)
    clean = _bits_lsb_first(head + payload + bytes([(fcs >> (8 * k)) & 0xFF for k in range(4)]))
    flip = clean[:-1] + [clean[-1] ^ 1]
    n_full = len(clean)                              # 128 bits
    n_good_viol = len(head + payload) * 8            # 96 bits before the violation
    exp = [clean, flip, clean[:n_good_viol], clean]
    exp_sv = "\n".join(f"        m_exp[{i}] = 128'h{_bitvec(e):032x};" for i, e in enumerate(exp))

    start_both = a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=0)
    stop_pec1 = a.global_ctrl_cmd(pec0_run=True, pec1_run=False, ring_mode=a.RING_SPLIT_64, host_lane_sel=0)
    half = dfw.ETH_HALF_BIT_NS
    order = ["clean", "crc_flip", "manch_viol", "clean"]

    frames_sv = ""
    for f, mode in enumerate(order):
        if f == 0:
            load = rv.sv_cmd_lines(p_rx.to_commands() + p_tx[mode].to_commands())
        else:
            load = f"send_cmd(32'h{stop_pec1:08x});   // stop PEC1 only, PEC0 keeps running\n" + \
                   rv.sv_cmd_lines(p_tx[mode].to_commands())
        frames_sv += f"""
        // Frame {f}: {mode}
        {load}
        send_cmd(32'h{start_both:08x});
        {_wait_until("dut.pec1_done", 40_000, f"PEC1 to finish frame {f}")}
        {_wait_until(f"m_frame == {f} && !m_in", 5_000, f"wire monitor to close frame {f}")}
        #2000;"""

    body = f"""
    reg [7:0] st [0:3];
    integer i, w;
    // Chip-to-chip wire: PEC1 pads uio[5:4] = {{carrier, data}} -> PEC0 pads uio[1:0].
    always @(*) ext_drv[1:0] = uio_in[5:4];

    // Independent wire decoder (real time, open loop): anchors on the first mid-bit edge e0
    // and samples both halves of bit k at e0 + k*100 -+ 25 ns. Every data edge and the
    // carrier edges must sit on the {half:.0f} ns grid (+-1 ns), which pins the bit rate.
    reg [127:0] m_bits [0:3];
    reg [127:0] m_exp [0:3];
    integer m_n [0:3], m_viol_at [0:3], m_viol_n [0:3];
    integer m_frame = -1, m_k, m_q;
    reg m_in = 0, m_fh, m_sh;
    real m_tc, m_e0, m_dt, m_dev, m_maxdev = 0;
    task automatic m_grid(input real t, input [8*12-1:0] what);
        begin
            m_dt = t - m_e0;
            m_q = $rtoi(m_dt / {half:.4f} + (m_dt >= 0 ? 0.5 : -0.5));
            m_dev = m_dt - m_q * {half:.4f};
            if (m_dev < 0) m_dev = -m_dev;
            if (m_dev > m_maxdev) m_maxdev = m_dev;
            if (m_dev > 1.0) begin
                $display("FAIL: frame %0d %0s edge %0.2f ns after e0 is off the {half:.0f} ns grid", m_frame, what, m_dt); $finish;
            end
        end
    endtask
    always @(uio_in[4]) if (m_in) m_grid($realtime, "data");
    always @(negedge uio_in[5]) if (m_in) m_grid($realtime, "carrier-off");
    initial begin
        for (i = 0; i < 4; i = i + 1) begin m_bits[i] = 0; m_n[i] = 0; m_viol_at[i] = -1; m_viol_n[i] = 0; end
        forever begin
            @(posedge uio_in[5]);
            m_tc = $realtime;
            m_frame = m_frame + 1;
            @(posedge uio_in[4] or negedge uio_in[5]);
            if (uio_in[5]) begin
                m_e0 = $realtime;
                m_in = 1;
                m_grid(m_tc, "carrier-on");       // first half-bit of the preamble is exactly 50 ns
                m_bits[m_frame][0] = 1'b1;        // preamble bit 0 = 1: its half-bits are (0, 1)
                m_n[m_frame] = 1;
                for (m_k = 1; m_k < 136 && uio_in[5]; m_k = m_k + 1) begin
                    #(m_e0 + m_k * {2 * half:.4f} - {half / 2:.4f} - $realtime);
                    if (uio_in[5]) begin
                        m_fh = uio_in[4];
                        #({half:.4f});
                        if (uio_in[5]) begin
                            m_sh = uio_in[4];
                            if (m_fh == m_sh) begin
                                if (m_viol_n[m_frame] == 0) m_viol_at[m_frame] = m_k;
                                m_viol_n[m_frame] = m_viol_n[m_frame] + 1;
                            end
                            if (m_k < 128) m_bits[m_frame][m_k] = m_sh;
                            m_n[m_frame] = m_k + 1;
                        end
                    end
                end
                m_in = 0;
            end
        end
    end

    initial begin
{exp_sv}
        do_reset();
        ext_oe[1:0] = 2'b11;
{frames_sv}
        // Drain the 4 status bytes PEC0 logged: {{crc_ok, reflex_err, stuff_err, sfd_seen, rstate[1:0], rx_overrun, tx_underrun}}
        for (i = 0; i < 4; i = i + 1) host_pop_byte(st[i]);
        if (host_rx_val) begin $display("FAIL: PEC0 logged more than 4 status bytes"); $finish; end
        if (m_frame != 3) begin $display("FAIL: wire monitor saw %0d frames, exp 4", m_frame + 1); $finish; end
        // Wire-level truth: what PEC1 actually transmitted.
        for (i = 0; i < 4; i = i + 1) begin
            if (i != 2 && (m_n[i] != {n_full} || m_viol_n[i] != 0 || m_bits[i] !== m_exp[i])) begin
                $display("FAIL: frame %0d on the wire: %0d bits, %0d violations, bits %h exp %h",
                         i, m_n[i], m_viol_n[i], m_bits[i], m_exp[i]); $finish;
            end
        end
        if (m_viol_n[2] < 1 || m_viol_at[2] != {n_good_viol} || m_bits[2][{n_good_viol - 1}:0] !== m_exp[2][{n_good_viol - 1}:0]) begin
            $display("FAIL: frame 2 on the wire: violation at bit %0d (exp {n_good_viol}), %0d violations, data %h",
                     m_viol_at[2], m_viol_n[2], m_bits[2]); $finish;
        end
        if ((m_bits[0] ^ m_bits[1]) !== (128'h1 << {n_full - 1})) begin
            $display("FAIL: frame 1 must differ from frame 0 in exactly the last FCS bit"); $finish;
        end
        // PEC0's verdicts.
        if (st[0] !== 8'h90) begin $display("FAIL: frame 0 (clean) status=%02x exp 90 (CRC_OK, SFD)", st[0]); $finish; end
        if (st[1] !== 8'h10) begin $display("FAIL: frame 1 (1-bit FCS error) status=%02x exp 10 (SFD, CRC bad)", st[1]); $finish; end
        if (st[2] !== 8'h50) begin $display("FAIL: frame 2 (Manchester violation) status=%02x exp 50 (ERR, SFD)", st[2]); $finish; end
        if (st[3] !== 8'h90) begin $display("FAIL: frame 3 (recovery) status=%02x exp 90", st[3]); $finish; end
        $display("PASS: 10 Mb/s ASIC-to-ASIC fault injector 4/4: clean(%02x) -> 1-bit FCS fault(%02x) -> Manchester violation at bit %0d(%02x) -> recovery(%02x); wire edges on 50 ns grid (max dev %0.3f ns), FCS matches IEEE CRC-32",
                 st[0], st[1], m_viol_at[2], st[2], st[3], m_maxdev);
        $finish;
    end
"""
    ok, out = _sim("demo3_fuzzer", body)
    return ok, {"demo": "ASIC-to-ASIC 10 Mb/s Manchester fault injector -> CRC-32 / violation monitor",
                "passed": ok, "clk_mhz": CLK_MHZ, "detail": out}


# ---------------------------------------------------------------------------
# Demo 4: hitless role swap
# ---------------------------------------------------------------------------
def run_demo4_hitless_role_morph() -> Tuple[bool, dict]:
    p0, p1 = dfw.demo4_hitless_sniffer_to_responder(magic_byte=0xA5, clk_mhz=CLK_MHZ)
    wire_bytes = [0x11, 0x22, 0xA5]
    w_sv = "\n".join(f"        bus_tx[{i}] = 8'h{b:02x};" for i, b in enumerate(wire_bytes))
    start_sniff = a.global_ctrl_cmd(pec0_run=True, pec1_run=False, ring_mode=a.RING_SPLIT_64, host_lane_sel=0)
    arm_swap = a.global_ctrl_cmd(pec0_run=False, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=0,
                                 hitless_arm=True)
    bit = UART_BIT_NS

    body = f"""
    reg [7:0] bus_tx [0:2];
    reg [7:0] sniff_got [0:2];
    integer i, b, w;
    integer passive_viol = 0, contention = 0, overlap = 0, early_pec1 = 0;
    integer evt_cyc = -1, swap_cyc = -1, cyc = 0;
    reg armed = 0;
    real t_magic_stop = -1.0, t_reply = -1.0;

    // Per-clock safety and handoff monitor.
    always @(posedge clk) if (rst_n) begin
        cyc <= cyc + 1;
        if (uio_oe[3:0] !== 4'h0) passive_viol <= passive_viol + 1;          // PEC0 pins never driven
        if ((uio_oe & ext_oe) !== 8'h00) contention <= contention + 1;        // chip vs bus driver
        if (dut.pec0_run && dut.pec1_run) overlap <= overlap + 1;             // both cores live
        if (armed && evt_cyc < 0 && dut.pec1_run) early_pec1 <= early_pec1 + 1;
        if (armed && evt_cyc < 0 && dut.pec0_evt_out[3]) evt_cyc <= cyc;
        if (armed && evt_cyc >= 0 && swap_cyc < 0 && dut.pec1_run && !dut.pec0_run) swap_cyc <= cyc;
    end
    always @(negedge uio_in[4]) if (armed && t_reply < 0 && uio_oe[4]) t_reply = $realtime;
{uart_monitor_sv("r", 4, 2, bit)}
    initial begin
{w_sv}
        do_reset();
        ext_oe[1] = 1'b1; ext_drv[1] = 1'b1;      // bus idle HIGH on uio[1]
        {rv.sv_cmd_lines(p0.to_commands() + p1.to_commands())}
        send_cmd(32'h{start_sniff:08x});
        send_cmd(32'h{arm_swap:08x});              // on EVENT[3]: pec0_run=0, pec1_run=1 atomically
        armed = 1;
        #333.7;                                    // bus is asynchronous to the chip clock
        // Back-to-back 8N1 frames at 10 Mbaud (1 stop bit, no idle gap): 0x11, 0x22, then 0xA5.
        for (i = 0; i < 3; i = i + 1) begin
            ext_drv[1] = 1'b0; #{bit:.4f};
            for (b = 0; b < 8; b = b + 1) begin ext_drv[1] = bus_tx[i][b]; #{bit:.4f}; end
            ext_drv[1] = 1'b1;
            if (i == 2) t_magic_stop = $realtime;
            #{bit:.4f};
        end
        {_wait_until("r_cnt == 2", 20_000, "the 2-byte active reply")}
        #500;
        for (i = 0; i < 3; i = i + 1) begin
            host_pop_byte(sniff_got[i]);
            if (sniff_got[i] !== bus_tx[i]) begin
                $display("FAIL: sniffed[%0d] got %02x exp %02x", i, sniff_got[i], bus_tx[i]); $finish;
            end
        end
        if (host_rx_val) begin $display("FAIL: sniffer logged more than 3 bytes"); $finish; end
        if (passive_viol != 0 || contention != 0 || overlap != 0 || early_pec1 != 0) begin
            $display("FAIL: passive=%0d contention=%0d overlap=%0d early_pec1=%0d cycles", passive_viol, contention, overlap, early_pec1); $finish;
        end
        if (evt_cyc < 0 || swap_cyc < 0 || (swap_cyc - evt_cyc) != 1) begin
            $display("FAIL: handoff latency bad: evt=%0d swap=%0d", evt_cyc, swap_cyc); $finish;
        end
        if (r_cnt != 2 || r_got[0] !== 8'hCA || r_got[1] !== 8'hFE) begin
            $display("FAIL: active reply got cnt=%0d [%02x %02x] exp [CA FE]", r_cnt, r_got[0], r_got[1]); $finish;
        end
        $display("PASS: hitless role swap: sniffed [11 22 A5] at 10 Mbaud (back-to-back), EVENT[3] -> swap in %0d clk ({CLK_NS:.2f} ns @ {CLK_MHZ:g} MHz), 0 contention, reply [CA FE] at 10 Mbaud (grid dev %0.3f ns), reply START %0.1f ns after the 0xA5 STOP bit began",
                 swap_cyc - evt_cyc, r_maxdev, t_reply - t_magic_stop);
        $finish;
    end
"""
    ok, out = _sim("demo4_hitless", body)
    return ok, {"demo": "Hitless live role morphing (passive 10 Mbaud sniffer -> active responder)",
                "passed": ok, "clk_mhz": CLK_MHZ, "detail": out}


# ---------------------------------------------------------------------------
# Negative controls: each must make the corresponding check FAIL.
# ---------------------------------------------------------------------------
def run_controls() -> Tuple[bool, dict]:
    res = []
    ok1, out1 = run_demo1_once(corrupt_bit=50)
    caught1 = (not ok1) and "FAIL: Ethernet CRC-32 check failed" in out1
    res.append({"control": "demo 1 with one flipped header bit must fail the CRC-32 check",
                "caught": caught1, "detail": out1.splitlines()[0] if out1 else ""})
    ok2, out2 = run_demo2_once(inject_host_byte=True)
    caught2 = (not ok2) and "FAIL: host traffic during live window" in out2
    res.append({"control": "demo 2 with one host byte strobed onto ui_in mid-run must fail the 0-host-bytes check",
                "caught": caught2, "detail": out2.splitlines()[0] if out2 else ""})
    ok = caught1 and caught2
    detail = "\n".join(f"{'caught' if r['caught'] else 'MISSED'}: {r['control']} -> {r['detail']}" for r in res)
    return ok, {"demo": "Negative controls (checks must be able to fail)", "passed": ok, "detail": detail,
                "controls": res}


def main() -> int:
    runners = [
        run_demo1_eth_to_ws2812b,
        run_demo2_joybus_to_uart,
        run_demo3_fuzzer_asic_to_asic,
        run_demo4_hitless_role_morph,
        run_controls,
    ]
    print(f"Core clock: {CLK_MHZ:g} MHz ({CLK_NS:.3f} ns/cycle, from info.yaml)")
    results = []
    all_ok = True
    for fn in runners:
        ok, res = fn()
        print(f"[{'PASS' if ok else 'FAIL'}] {res['demo']}\n       " + res["detail"].replace("\n", "\n       "))
        results.append(res)
        all_ok = all_ok and ok

    out_path = ROOT / "demos" / "demo_results.json"
    out_path.write_text(json.dumps({"all_passed": all_ok, "clk_mhz": CLK_MHZ, "demos": results}, indent=2) + "\n")
    print(f"\nSaved ASIC-only demo evidence to {out_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
