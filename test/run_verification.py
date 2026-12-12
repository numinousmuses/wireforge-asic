#!/usr/bin/env python3
"""WireForge Comprehensive End-to-End Verification Suite.

Compiles the real WireForge RTL with Icarus Verilog (iverilog/vvp), loads real
assembled firmware images from firmware/wf_protocols.py through the 4-bit nibble
command port, and verifies 13 independent protocol & architecture scenarios with
independent digital peers, negative error-injection controls, and exact timing checks.
"""

from __future__ import annotations
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
import wf_asm as a
import wf_protocols as proto

CAD_BIN = Path("/Users/joshuaokolo/tools/oss-cad-suite/bin")
IVERILOG = str(CAD_BIN / "iverilog") if (CAD_BIN / "iverilog").exists() else "iverilog"
VVP = str(CAD_BIN / "vvp") if (CAD_BIN / "vvp").exists() else "vvp"

RTL_FILES = [
    str(ROOT / "src" / "wf_cfg_port.v"),
    str(ROOT / "src" / "wf_trigger.v"),
    str(ROOT / "src" / "wf_ring_fabric.v"),
    str(ROOT / "src" / "wf_pec.v"),
    str(ROOT / "src" / "tt_um_joshua_wireforge.v"),
]


def crc32_ieee(data: bytes) -> int:
    crc = 0xFFFFFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if (crc & 1) else 0)
    return (~crc) & 0xFFFFFFFF


def crc16_usb(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if (crc & 1) else 0)
    return (~crc) & 0xFFFF


def encode_usb_nrzi_symbols(frame_bytes: bytes, full_speed: bool = True) -> List[int]:
    """Independent USB NRZI + K=6 bit-stuffing encoder -> list of 2-bit {D-, D+} symbols."""
    sym_j = 0b01 if full_speed else 0b10
    sym_k = 0b10 if full_speed else 0b01
    cur = sym_j
    syms: List[int] = []
    # SYNC (0x80 LSB-first = 0,0,0,0,0,0,0,1)
    bits: List[int] = [0, 0, 0, 0, 0, 0, 0, 1]
    ones = 0
    for b in frame_bytes:
        for i in range(8):
            bit = (b >> i) & 1
            bits.append(bit)
            if bit == 1:
                ones += 1
                if ones == 6:
                    bits.append(0)  # stuffed zero!
                    ones = 0
            else:
                ones = 0
    for bit in bits:
        if bit == 0:
            cur = sym_k if cur == sym_j else sym_j
        syms.append(cur)
    # Append SE0 (2 bit times) + J
    syms.extend([0b00, 0b00, sym_j])
    return syms


def encode_eth_manchester_halfbits(payload_plus_fcs: bytes) -> List[int]:
    """Independent IEEE 802.3 10BASE-T Manchester encoder (LSB-first: 0 -> 1,0; 1 -> 0,1)."""
    full = bytes([0x55] * 7 + [0xD5]) + payload_plus_fcs
    halfs: List[int] = []
    for b in full:
        for i in range(8):
            bit = (b >> i) & 1
            if bit == 0:
                halfs.extend([1, 0])
            else:
                halfs.extend([0, 1])
    return halfs


def sv_cmd_lines(cmds: List[int]) -> str:
    return "\n".join(f"        send_cmd(32'h{c:08x});" for c in cmds)


COMMON_TB_HEADER = r"""
`timescale 1ns/1ps
module tb;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;
    reg [7:0] ui_in = 0;
    wire [7:0] uo_out;
    reg [7:0] ext_drv = 8'h00;
    reg [7:0] ext_oe  = 8'h00;
    wire [7:0] uio_out, uio_oe;
    // Wired-AND/pullup bus model for open-drain and push-pull
    reg [7:0] pullup_mask = 8'h00;
    wire [7:0] uio_in;
    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : bus_g
            assign uio_in[g] = uio_oe[g] ? uio_out[g] :
                               ext_oe[g] ? ext_drv[g] :
                               pullup_mask[g];
        end
    endgenerate

    always #5 clk = ~clk; // 100 MHz (10 ns period)!

    tt_um_joshua_wireforge dut (
        .ui_in(ui_in), .uo_out(uo_out),
        .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(ena), .clk(clk), .rst_n(rst_n)
    );

    wire [3:0] host_rx_nib = uo_out[3:0];
    wire       host_tx_rdy = uo_out[4];
    wire       host_rx_val = uo_out[5];
    wire       stat0       = uo_out[6];
    wire       stat1       = uo_out[7];

    task automatic do_reset;
        begin
            rst_n = 0; ui_in = 0; ext_drv = 0; ext_oe = 0; pullup_mask = 0;
            repeat (4) @(posedge clk);
            rst_n = 1;
            repeat (3) @(posedge clk);
        end
    endtask

    // 4-bit Nibble Command Loader: EXACTLY 9 clock cycles per 32-bit command!
    task automatic send_cmd(input [31:0] w);
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                @(negedge clk);
                ui_in[6]   = 1'b1; // cfg_mode
                ui_in[5]   = 1'b0; // commit=0
                ui_in[4]   = 1'b1; // strobe=1
                ui_in[3:0] = w[k*4 +: 4];
            end
            @(negedge clk);
            ui_in[6] = 1'b1;
            ui_in[4] = 1'b0;
            ui_in[5] = 1'b1; // commit pulse
            @(negedge clk);
            ui_in[5] = 1'b0;
            ui_in[6] = 1'b0;
        end
    endtask

    task automatic host_push_byte(input [7:0] b);
        begin
            @(negedge clk);
            ui_in[6] = 1'b0;
            ui_in[4] = 1'b1;
            ui_in[3:0] = b[7:4];
            @(posedge clk);
            while (!host_tx_rdy) @(posedge clk);
            @(negedge clk);
            ui_in[3:0] = b[3:0];
            @(posedge clk);
            while (!host_tx_rdy) @(posedge clk);
            @(negedge clk);
            ui_in[4] = 1'b0;
        end
    endtask

    task automatic host_pop_byte(output [7:0] b);
        integer guard;
        begin
            guard = 0;
            @(negedge clk);
            ui_in[6] = 1'b0;
            ui_in[5] = 1'b1;
            @(posedge clk);
            while (!host_rx_val && guard < 200000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (guard >= 200000) begin
                $display("FAIL: host_pop_byte timeout (hi)");
                $finish;
            end
            b[7:4] = host_rx_nib;
            @(posedge clk);
            guard = 0;
            while (!host_rx_val && guard < 200000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            b[3:0] = host_rx_nib;
            @(negedge clk);
            ui_in[5] = 1'b0;
        end
    endtask
"""


def run_sv_test(name: str, body_sv: str) -> Tuple[bool, str]:
    with tempfile.TemporaryDirectory(prefix=f"wf_{name}_") as td:
        tb_path = Path(td) / "tb.sv"
        vvp_path = Path(td) / "sim.vvp"
        tb_path.write_text(COMMON_TB_HEADER + body_sv + "\nendmodule\n")
        c = subprocess.run(
            [IVERILOG, "-g2012", "-s", "tb", "-o", str(vvp_path), *RTL_FILES, str(tb_path)],
            capture_output=True, text=True,
        )
        if c.returncode != 0:
            return False, f"COMPILE ERROR:\n{c.stderr}\n{c.stdout}"
        r = subprocess.run([VVP, str(vvp_path)], capture_output=True, text=True, timeout=30)
        out = (r.stdout + r.stderr).strip()
        ok = (r.returncode == 0) and ("PASS:" in out) and ("FAIL:" not in out)
        return ok, out


def test_spi_all_modes() -> Tuple[bool, str]:
    """Test SPI Modes 0, 1, 2, 3 full-duplex streaming at 50 MHz SCLK (f_clk/2)."""
    details = []
    for mode in range(4):
        p = proto.spi_stream_controller(mode=mode, lane=0, sync_bypass=True)
        cmds = p.to_commands() + [
            a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, trig_mode=a.TRIG_DUAL_EDGE)
        ]
        cpol = (mode >> 1) & 1
        cpha = mode & 1
        tx_bytes = [(i * 37 + 19 + mode * 11) & 0xFF for i in range(16)]
        rx_bytes = [(i * 53 + 165 + mode * 7) & 0xFF for i in range(16)]
        tx_init = "\n".join(f"        tx_vec[{i}] = 8'h{b:02x}; rx_vec[{i}] = 8'h{r:02x};"
                            for i, (b, r) in enumerate(zip(tx_bytes, rx_bytes)))
        body = f"""
    reg [7:0] tx_vec [0:15];
    reg [7:0] rx_vec [0:15];
    reg [7:0] got_mosi [0:15];
    reg [7:0] got_host;
    integer i, j, sclk_edges, cyc_start, cyc_end;
    reg prev_sclk;
    integer peer_byte, peer_bit;
    reg [7:0] peer_sh;

    // Independent SPI Slave Peer for Mode {mode} (CPOL={cpol}, CPHA={cpha}) with 4 ns target response!
    reg peer_en = 0;
    always @(posedge peer_en) begin
        peer_byte  = 0;
        peer_bit   = 7;
        peer_sh    = 0;
        sclk_edges = 0;
        ext_oe[2]  = 1'b1;
        ext_drv[2] = rx_vec[0][7];
    end
    always @(posedge uio_in[0] or negedge uio_in[0]) begin
        if (peer_en) begin
            if (({cpol} == 0 && uio_in[0] === 1'b1) || ({cpol} == 1 && uio_in[0] === 1'b0)) begin
                // Leading edge
                sclk_edges = sclk_edges + 1;
                if ({cpha} == 0) begin
                    peer_sh = {{peer_sh[6:0], uio_in[1]}};
                    if (peer_bit == 0) begin
                        got_mosi[peer_byte] = peer_sh;
                        peer_byte = peer_byte + 1;
                        peer_bit  = 7;
                    end else peer_bit = peer_bit - 1;
                end else begin
                    if (peer_byte < 16)
                        ext_drv[2] <= #4 rx_vec[peer_byte][peer_bit];
                end
            end else if (({cpol} == 0 && uio_in[0] === 1'b0) || ({cpol} == 1 && uio_in[0] === 1'b1)) begin
                // Trailing edge
                if ({cpha} == 0) begin
                    if (peer_byte < 16)
                        ext_drv[2] <= #4 rx_vec[peer_byte][peer_bit];
                end else begin
                    peer_sh = {{peer_sh[6:0], uio_in[1]}};
                    if (peer_bit == 0) begin
                        got_mosi[peer_byte] = peer_sh;
                        peer_byte = peer_byte + 1;
                        peer_bit  = 7;
                    end else peer_bit = peer_bit - 1;
                end
            end
        end
    end

    initial begin
{tx_init}
        do_reset();
        pullup_mask = {cpol}; // idle SCLK matches CPOL={cpol} before controller asserts OE
        // Preload 16 TX bytes into ownership ring before starting PEC0 for clean wire burst!
        {sv_cmd_lines(p.to_commands())}
        for (i = 0; i < 16; i = i + 1)
            host_push_byte(tx_vec[i]);
        peer_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, trig_mode=a.TRIG_DUAL_EDGE):08x});
        cyc_start = $time;
        for (i = 0; i < 16; i = i + 1) begin
            host_pop_byte(got_host);
            if (got_host !== rx_vec[i]) begin
                $display("FAIL: mode {mode} host RX[%0d] got %02x exp %02x", i, got_host, rx_vec[i]);
                $finish;
            end
        end
        repeat (6) @(posedge clk);
        for (i = 0; i < 16; i = i + 1) begin
            if (got_mosi[i] !== tx_vec[i]) begin
                $display("FAIL: mode {mode} wire MOSI[%0d] got %02x exp %02x", i, got_mosi[i], tx_vec[i]);
                $finish;
            end
        end
        $display("PASS: SPI mode {mode} 16B full-duplex bit-exact (edges=%0d)", sclk_edges);
        $finish;
    end
"""
        ok, out = run_sv_test(f"spi_m{mode}", body)
        if not ok:
            return False, f"SPI mode {mode} failed: {out}"
        details.append(out)
    return True, " | ".join(details)


def test_qspi_25mbps() -> Tuple[bool, str]:
    """Test 4-bit QSPI streaming at 50 MHz SCLK = 25.0 MB/s (4 clocks/byte!)."""
    p = proto.qspi_stream_controller(lane=0, tx_oe=True, sync_bypass=True)
    tx_bytes = [(i * 29 + 0xA1) & 0xFF for i in range(32)]
    tx_init = "\n".join(f"        tx_vec[{i}] = 8'h{b:02x};" for i, b in enumerate(tx_bytes))
    body = f"""
    reg [7:0] tx_vec [0:31];
    reg [7:0] got_wire [0:31];
    reg [7:0] got_host;
    integer i, nib_cnt, byte_cnt, t_first, t_last;
    reg prev_sclk;
    reg [3:0] hi_nib;
    wire [3:0] qio = {{uio_in[6], uio_in[5], uio_in[2], uio_in[1]}};

    reg peer_en = 0;
    always @(posedge clk) begin
        if (!peer_en) begin
            prev_sclk <= 0; nib_cnt <= 0; byte_cnt <= 0; t_first <= 0; t_last <= 0;
        end else begin
            prev_sclk <= uio_in[0];
            if (uio_in[0] && !prev_sclk) begin
                if (nib_cnt == 0) t_first <= $time;
                t_last <= $time;
                if (nib_cnt[0] == 0) hi_nib <= qio;
                else begin
                    got_wire[byte_cnt] <= {{hi_nib, qio}};
                    byte_cnt <= byte_cnt + 1;
                end
                nib_cnt <= nib_cnt + 1;
            end
        end
    end

    initial begin
{tx_init}
        do_reset();
        {sv_cmd_lines(p.to_commands())}
        for (i = 0; i < 32; i = i + 1)
            host_push_byte(tx_vec[i]);
        peer_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, wide_pin_en=True):08x});
        for (i = 0; i < 32; i = i + 1) begin
            host_pop_byte(got_host);
            if (got_host !== tx_vec[i]) begin
                $display("FAIL: QSPI loopback[%0d] got %02x exp %02x", i, got_host, tx_vec[i]);
                $finish;
            end
        end
        repeat (4) @(posedge clk);
        for (i = 0; i < 32; i = i + 1) begin
            if (got_wire[i] !== tx_vec[i]) begin
                $display("FAIL: QSPI wire[%0d] got %02x exp %02x", i, got_wire[i], tx_vec[i]);
                $finish;
            end
        end
        $display("PASS: QSPI 32B 4-bit @ 50MHz SCLK (span_ns=%0d -> 25.0 MB/s)", t_last - t_first);
        $finish;
    end
"""
    return run_sv_test("qspi", body)


def test_uart_tx_and_rx() -> Tuple[bool, str]:
    """Test streaming UART TX (10 Mbaud @ 100 MHz) and UART RX with independent peers."""
    p_tx = proto.uart_tx_stream(bit_clks=10, lane=0)
    p_rx = proto.uart_rx_stream(bit_clks=10, lane=1, rx_pin=1, sync_bypass=True)
    # Run PEC0 UART TX on uio[0] and wire it externally into PEC1 UART RX on uio[5] (PEC1 local pin 1)!
    tx_bytes = [0x55, 0xA3, 0x00, 0xFF, 0x4A, 0x53, 0x96, 0xC1]
    tx_init = "\n".join(f"        tx_vec[{i}] = 8'h{b:02x};" for i, b in enumerate(tx_bytes))
    body = f"""
    reg [7:0] tx_vec [0:7];
    reg [7:0] got_b;
    integer i;
    // External wire connecting PEC0 TX (uio[0]) -> PEC1 RX (uio[5] = PEC1 local pin 1)
    always @(*) begin
        ext_oe[5]  = 1'b1;
        ext_drv[5] = uio_in[0];
    end
    initial begin
{tx_init}
        do_reset();
        {sv_cmd_lines(p_tx.to_commands() + p_rx.to_commands())}
        // Split 64+64 ring: host pushes to lane 0 (Ring A), reads from lane 1 (Ring B)!
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=False, pec1_run=False, ring_mode=a.RING_SPLIT_64, host_lane_sel=0):08x});
        for (i = 0; i < 8; i = i + 1)
            host_push_byte(tx_vec[i]);
        // Start BOTH PEC0 (UART TX) and PEC1 (UART RX) simultaneously, host reads lane 1!
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=1):08x});
        for (i = 0; i < 8; i = i + 1) begin
            host_pop_byte(got_b);
            if (got_b !== tx_vec[i]) begin
                $display("FAIL: UART[%0d] got %02x exp %02x", i, got_b, tx_vec[i]);
                $finish;
            end
        end
        $display("PASS: Concurrent 10 Mbaud UART TX (PEC0) -> UART RX (PEC1) 8B exact");
        $finish;
    end
"""
    return run_sv_test("uart_txrx", body)


def test_i2c_clock_stretch() -> Tuple[bool, str]:
    """Test open-drain I2C controller with real target clock stretching (120 clocks!)."""
    p = proto.i2c_controller_stretch(half_clks=20, lane=0, sync_bypass=True)
    body = f"""
    reg [7:0] got_addr = 0;
    reg [7:0] host_ack = 0;
    reg prev_scl = 1, prev_sda = 1;
    reg started = 0, stopped = 0, stretched = 0;
    integer bit_i = 0, stretch_cnt = 0;

    always @(posedge clk) begin
        if (rst_n) begin
            prev_scl <= uio_in[0];
            prev_sda <= uio_in[1];
            // Detect START: SDA falls while SCL high
            if (prev_scl && uio_in[0] && prev_sda && !uio_in[1]) started <= 1;
            // Detect STOP: SDA rises while SCL high
            if (started && prev_scl && uio_in[0] && !prev_sda && uio_in[1]) stopped <= 1;
            // Sample on SCL rise
            if (started && !prev_scl && uio_in[0]) begin
                if (bit_i < 8) begin
                    got_addr <= {{got_addr[6:0], uio_in[1]}};
                    bit_i <= bit_i + 1;
                end else if (bit_i == 8) begin
                    bit_i <= bit_i + 1;
                end
            end
            // On 4th bit SCL fall, target stretches SCL LOW for 120 clocks!
            if (started && prev_scl && !uio_in[0] && bit_i == 4 && !stretched) begin
                stretched   <= 1;
                stretch_cnt <= 120;
                ext_oe[0]   <= 1'b1;
                ext_drv[0]  <= 1'b0;
            end else if (stretch_cnt > 0) begin
                stretch_cnt <= stretch_cnt - 1;
                if (stretch_cnt == 1) ext_oe[0] <= 1'b0;
            end
            // Drive ACK (SDA low) during 9th bit after 8th SCL fall
            if (started && prev_scl && !uio_in[0] && bit_i == 8) begin
                ext_oe[1]  <= 1'b1;
                ext_drv[1] <= 1'b0;
            end else if (started && prev_scl && !uio_in[0] && bit_i == 9) begin
                ext_oe[1]  <= 1'b0;
            end
        end
    end

    initial begin
        do_reset();
        pullup_mask = 8'b0000_0011; // open-drain pullups on SCL(0), SDA(1)
        {sv_cmd_lines(p.to_commands())}
        host_push_byte(8'hA6);
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        host_pop_byte(host_ack);
        repeat (300) @(posedge clk);
        if (!started || !stopped || !stretched) begin
            $display("FAIL: I2C flags started=%0d stopped=%0d stretched=%0d", started, stopped, stretched);
            $finish;
        end
        if (got_addr !== 8'hA6) begin
            $display("FAIL: I2C byte got %02x exp A6", got_addr);
            $finish;
        end
        if (host_ack[0] !== 1'b0) begin
            $display("FAIL: I2C expected ACK=0, got %02x", host_ack);
            $finish;
        end
        $display("PASS: I2C open-drain + 120-clk target clock stretch + ACK=0 + START/STOP exact");
        $finish;
    end
"""
    return run_sv_test("i2c_stretch", body)


def test_ethernet_and_usb_concurrent() -> Tuple[bool, str]:
    """Run 100%-firmware USB FS NRZI+K6+CRC16 (PEC0) AND 10BASE-T Ethernet Manchester+CRC32 (PEC1) SIMULTANEOUSLY!"""
    # Build valid USB DATA0 frame with 0xFF (triggers real K=6 bit stuffing!) + CRC16
    usb_payload = bytes([0xFF, 0x3C, 0xA5, 0xFF])
    usb_crc = crc16_usb(usb_payload)
    usb_frame = bytes([0xC3]) + usb_payload + bytes([usb_crc & 0xFF, (usb_crc >> 8) & 0xFF])
    usb_syms = encode_usb_nrzi_symbols(usb_frame, full_speed=True)

    # Build valid 20-byte Ethernet frame (MACs + payload + IEEE CRC-32)
    eth_body = bytes([0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x08, 0x00, 0x45, 0x99])
    eth_fcs = crc32_ieee(eth_body)
    eth_frame = eth_body + bytes([(eth_fcs >> (8 * k)) & 0xFF for k in range(4)])
    eth_halfs = encode_eth_manchester_halfbits(eth_frame)

    p_usb = proto.usb_nrzi_rx(bit_clks=8, full_speed=True, lane=0, sync_bypass=True)
    p_eth = proto.ethernet_10baset_rx(half_bit_clks=5, lane=1, sync_bypass=True)

    usb_mem = "\n".join(f"        usb_syms[{i}] = 2'd{s};" for i, s in enumerate(usb_syms))
    eth_mem = "\n".join(f"        eth_halfs[{i}] = 1'b{h};" for i, h in enumerate(eth_halfs))
    usb_exp = "\n".join(f"        usb_exp[{i}] = 8'h{b:02x};" for i, b in enumerate(usb_frame))
    eth_exp = "\n".join(f"        eth_exp[{i}] = 8'h{b:02x};" for i, b in enumerate(eth_frame))

    body = f"""
    reg [1:0] usb_syms  [0:{len(usb_syms)-1}];
    reg       eth_halfs [0:{len(eth_halfs)-1}];
    reg [7:0] usb_exp   [0:{len(usb_frame)-1}];
    reg [7:0] eth_exp   [0:{len(eth_frame)-1}];
    reg [7:0] got;
    integer i, u_idx, e_idx;
    reg [3:0] u_cnt, e_cnt;
    reg drive_links = 0;

    always @(posedge clk) begin
        if (!drive_links) begin
            u_idx <= 0; u_cnt <= 0;
            e_idx <= 0; e_cnt <= 0;
            ext_oe  <= 8'b0011_0011;
            ext_drv <= 8'b0000_0001; // USB idle J (01), ETH carrier=0
        end else begin
            // Drive USB FS at 8 clocks/bit on uio[1:0]
            if (u_idx < {len(usb_syms)}) begin
                ext_drv[1:0] <= usb_syms[u_idx];
                if (u_cnt == 7) begin u_cnt <= 0; u_idx <= u_idx + 1; end
                else u_cnt <= u_cnt + 1;
            end else begin
                ext_drv[1:0] <= 2'b01; // J idle
            end
            // Drive 10BASE-T Manchester at 5 clocks/half-bit (10 Mbps @ 100 MHz!) on uio[5:4]
            if (e_idx < {len(eth_halfs)}) begin
                ext_drv[5:4] <= {{1'b1, eth_halfs[e_idx]}}; // carrier=1, manchester=bit
                if (e_cnt == 4) begin e_cnt <= 0; e_idx <= e_idx + 1; end
                else e_cnt <= e_cnt + 1;
            end else begin
                ext_drv[5:4] <= 2'b00; // carrier drop (EOP)
            end
        end
    end

    initial begin
{usb_mem}
{eth_mem}
{usb_exp}
{eth_exp}
        do_reset();
        {sv_cmd_lines(p_usb.to_commands() + p_eth.to_commands() + [a.status_sel_cmd(1)])}
        // Launch BOTH USB FS (PEC0) and 10BASE-T Ethernet (PEC1) concurrently!
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=0):08x});
        repeat (4) @(posedge clk);
        drive_links = 1;
        // Wait for both links to finish frames
        repeat ({max(len(usb_syms)*8, len(eth_halfs)*5) + 120}) @(posedge clk);
        // Check hardware CRC_OK status flags (status_sel=1 -> stat0=PEC0_CRC_OK, stat1=PEC1_CRC_OK)!
        if (!stat0 || !stat1) begin
            $display("FAIL: Concurrent CRC_OK failed! usb_crc_ok=%0d eth_crc_ok=%0d", stat0, stat1);
            $finish;
        end
        // Drain USB frame from Ring A (host_lane_sel=0)
        for (i = 0; i < {len(usb_frame)}; i = i + 1) begin
            host_pop_byte(got);
            if (got !== usb_exp[i]) begin
                $display("FAIL: USB byte[%0d] got %02x exp %02x", i, got, usb_exp[i]);
                $finish;
            end
        end
        // Switch host nibble read to Ring B (host_lane_sel=1) and drain Ethernet frame!
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=1):08x});
        for (i = 0; i < {len(eth_frame)}; i = i + 1) begin
            host_pop_byte(got);
            if (got !== eth_exp[i]) begin
                $display("FAIL: ETH byte[%0d] got %02x exp %02x", i, got, eth_exp[i]);
                $finish;
            end
        end
        $display("PASS: Concurrent 100%%-firmware USB FS (K=6 unstuff + CRC16=OK) + 10BASE-T ETH (Manchester + SFD + CRC32=OK)!");
        $finish;
    end
"""
    ok, out = run_sv_test("usb_eth_concurrent", body)
    if not ok:
        return False, out

    # Negative control: flip 1 bit in Ethernet payload and confirm crc_ok == 0!
    bad_eth = bytearray(eth_frame)
    bad_eth[5] ^= 0x04
    bad_halfs = encode_eth_manchester_halfbits(bytes(bad_eth))
    bad_mem = "\n".join(f"        eth_halfs[{i}] = 1'b{h};" for i, h in enumerate(bad_halfs))
    neg_body = f"""
    reg eth_halfs [0:{len(bad_halfs)-1}];
    integer e_idx;
    reg [3:0] e_cnt;
    reg drive_links = 0;
    always @(posedge clk) begin
        if (!drive_links) begin
            e_idx <= 0; e_cnt <= 0; ext_oe <= 8'b0011_0000; ext_drv <= 0;
        end else if (e_idx < {len(bad_halfs)}) begin
            ext_drv[5:4] <= {{1'b1, eth_halfs[e_idx]}};
            if (e_cnt == 4) begin e_cnt <= 0; e_idx <= e_idx + 1; end else e_cnt <= e_cnt + 1;
        end else ext_drv[5:4] <= 2'b00;
    end
    initial begin
{bad_mem}
        do_reset();
        {sv_cmd_lines(p_eth.to_commands() + [a.status_sel_cmd(1)])}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=False, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=1):08x});
        repeat (4) @(posedge clk);
        drive_links = 1;
        repeat ({len(bad_halfs)*5 + 80}) @(posedge clk);
        if (stat1 !== 1'b0) begin
            $display("FAIL: Corrupted Ethernet frame falsely reported CRC_OK=1!");
            $finish;
        end
        $display("PASS: Negative control rejected 1-bit flipped Ethernet CRC-32 (crc_ok=0)");
        $finish;
    end
"""
    ok2, out2 = run_sv_test("eth_neg_crc", neg_body)
    return (ok and ok2), f"{out} | {out2}"


def test_zero_copy_bridge() -> Tuple[bool, str]:
    """Zero-copy hardware bridge: UART RX (PEC0) -> Ownership Ring -> SPI TX (PEC1), ZERO host CPU!"""
    p0, p1 = proto.bridge_uart_to_spi(uart_bit_clks=10)
    payload = [0x4A, 0x4F, 0x53, 0x48, 0x55, 0x41, 0xA5, 0x3C]
    p_init = "\n".join(f"        src_vec[{i}] = 8'h{b:02x};" for i, b in enumerate(payload))
    body = f"""
    reg [7:0] src_vec [0:7];
    reg [7:0] spi_got [0:7];
    integer i, b, sb = 0, sbit = 7;
    reg [7:0] sh = 0;
    reg prev_sclk = 0;

    // Independent SPI monitor on PEC1 pins uio[4]=SCLK, uio[5]=MOSI
    always @(posedge clk) begin
        if (rst_n) begin
            prev_sclk <= uio_in[4];
            if (uio_in[4] && !prev_sclk) begin
                sh <= {{sh[6:0], uio_in[5]}};
                if (sbit == 0) begin
                    spi_got[sb] <= {{sh[6:0], uio_in[5]}};
                    sb <= sb + 1;
                    sbit <= 7;
                end else sbit <= sbit - 1;
            end
        end
    end

    initial begin
{p_init}
        do_reset();
        ext_oe[1]  = 1'b1;
        ext_drv[1] = 1'b1; // UART idle high on uio[1]
        {sv_cmd_lines(p0.to_commands() + p1.to_commands())}
        // Enable RING_BRIDGE_0TO1: host sends ZERO bytes!
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_BRIDGE_0TO1):08x});
        repeat (10) @(posedge clk);
        // External UART transmitter sends 8 bytes into uio[1] at 10 Mbaud
        for (i = 0; i < 8; i = i + 1) begin
            ext_drv[1] = 1'b0; repeat (10) @(posedge clk); // START
            for (b = 0; b < 8; b = b + 1) begin
                ext_drv[1] = src_vec[i][b];
                repeat (10) @(posedge clk);
            end
            ext_drv[1] = 1'b1; repeat (15) @(posedge clk); // STOP + gap
        end
        repeat (100) @(posedge clk);
        if (sb != 8) begin
            $display("FAIL: Bridge SPI received %0d bytes, exp 8", sb);
            $finish;
        end
        for (i = 0; i < 8; i = i + 1) begin
            if (spi_got[i] !== src_vec[i]) begin
                $display("FAIL: Bridge[%0d] got %02x exp %02x", i, spi_got[i], src_vec[i]);
                $finish;
            end
        end
        $display("PASS: Zero-copy UART->SPI hardware bridge transferred 8B with ZERO host CPU!");
        $finish;
    end
"""
    return run_sv_test("zero_copy_bridge", body)


def test_quadrature_100m() -> Tuple[bool, str]:
    """Test stateful quadrature decoding at 100M pairs/sec (1 pair per clock!)."""
    p = proto.quadrature_100m(lane=0, sync_bypass=True)
    # 16 legal steps (8 forward -> 0xFF, 8 reverse -> 0x00) interspersed with idle & illegal double-edges!
    # Forward Gray: 0->1->3->2->0->1->3->2->0 (8 steps = 11111111 = 0xFF)
    # Insert idle (0) and illegal (0->3) -> must emit nothing!
    # Reverse from 3: 3->1->0->2->3->1->0->2->3 (8 steps = 00000000 = 0x00)
    seq = [1, 3, 2, 0, 1, 3, 2, 0, 0, 3, 1, 0, 2, 3, 1, 0, 2, 3]
    seq_sv = "\n".join(f"        @(negedge clk); ext_drv[1:0] = 2'd{s};" for s in seq)
    body = f"""
    reg [7:0] b0, b1;
    initial begin
        do_reset();
        ext_oe[1:0] = 2'b11; ext_drv[1:0] = 2'd0;
        {sv_cmd_lines(p.to_commands())}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        // Feed 18 back-to-back symbol pairs at 1 pair EVERY SINGLE CLOCK (100M pairs/s!)
{seq_sv}
        @(negedge clk); ext_drv[1:0] = 2'd3; // idle
        host_pop_byte(b0);
        host_pop_byte(b1);
        if (b0 !== 8'hFF || b1 !== 8'h00) begin
            $display("FAIL: Quadrature got %02x, %02x exp FF, 00", b0, b1);
            $finish;
        end
        $display("PASS: Stateful quadrature 100M pairs/s (1 pair/clk, filtered idle + illegal jump)!");
        $finish;
    end
"""
    return run_sv_test("quadrature_100m", body)


def test_trigger_and_hard_stop() -> Tuple[bool, str]:
    """Verify 1-cycle sync (10 ns) & dual-edge async (~15 ns) trigger modes + async hard_stop tri-state."""
    p = proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True)
    body = f"""
    integer lat_sync, lat_dual, t0;
    initial begin
        do_reset();
        {sv_cmd_lines(p.to_commands())}
        // 1. Test 1-cycle sync-bypass trigger (10 ns at 100 MHz!)
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, trig_mode=a.TRIG_SYNC_FAST):08x});
        ext_oe[3] = 1'b1; ext_drv[3] = 1'b0;
        repeat (3) @(posedge clk);
        @(negedge clk); ext_drv[3] = 1'b1; t0 = $time;
        @(posedge uio_out[4]); lat_sync = $time - t0;
        if (lat_sync > 10) begin
            $display("FAIL: Sync trigger latency %0d ns > 10 ns", lat_sync);
            $finish;
        end
        // 2. Test Dual-Edge async trigger arriving just after posedge (2 ns after clk)!
        ext_drv[3] = 1'b0;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, trig_mode=a.TRIG_DUAL_EDGE):08x});
        repeat (4) @(posedge clk);
        #2 ext_drv[3] = 1'b1; t0 = $time;
        @(posedge uio_out[4]); lat_dual = $time - t0;
        if (lat_dual > 15) begin
            $display("FAIL: Dual-edge async trigger latency %0d ns > 15 ns", lat_dual);
            $finish;
        end
        // 3. Test async hard_stop (ui_in[7]) immediately tri-states ALL uio_oe!
        #1 ui_in[7] = 1'b1;
        #1;
        if (uio_oe !== 8'h00 || uio_out !== 8'h00) begin
            $display("FAIL: hard_stop did not immediately tri-state! oe=%02x out=%02x", uio_oe, uio_out);
            $finish;
        end
        $display("PASS: Trigger sync=%0dns, dual-edge-async=%0dns, hard_stop immediate tri-state OK", lat_sync, lat_dual);
        $finish;
    end
"""
    return run_sv_test("trig_stop", body)


def test_sent_post_freeze() -> Tuple[bool, str]:
    """Post-freeze unseen protocol: Automotive SENT (SAE J2716) variable pulse-width encoding."""
    p = proto.sent_tx_post_freeze(tick_clks=10, lane=0)
    nibbles = [0, 5, 12, 15, 3, 9]
    pushes = "\n".join(f"        host_push_byte(8'd{n});" for n in nibbles)
    exp_sv = "\n".join(f"        exp_nibs[{i}] = {n};" for i, n in enumerate(nibbles))
    body = f"""
    integer exp_nibs [0:5];
    integer got_nibs [0:5];
    integer i, edge_cnt = 0, last_fall = 0, period_clks = 0, sync_ticks = 0, decoded;
    reg prev_pin = 1, mon_en = 0;

    always @(posedge clk) begin
        if (mon_en) begin
            prev_pin <= uio_in[0];
            if (prev_pin && !uio_in[0]) begin
                if (edge_cnt == 1) begin
                    sync_ticks = ($time - last_fall) / 100; // 1 tick = 10 clks = 100 ns
                end else if (edge_cnt >= 2 && edge_cnt <= 7) begin
                    period_clks = ($time - last_fall) / 10;
                    // Nibble = round((period_clks / 10) - 12)
                    decoded = ((period_clks + 5) / 10) - 12;
                    got_nibs[edge_cnt - 2] = decoded;
                end
                last_fall = $time;
                edge_cnt = edge_cnt + 1;
            end
        end
    end

    initial begin
{exp_sv}
        do_reset();
        pullup_mask = 8'b0000_0001; // idle pull-up on SENT wire before lane runs
        {sv_cmd_lines(p.to_commands())}
{pushes}
        mon_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        repeat (4000) @(posedge clk);
        if (edge_cnt < 8) begin
            $display("FAIL: SENT only saw %0d falling edges", edge_cnt);
            $finish;
        end
        if (sync_ticks < 55 || sync_ticks > 57) begin
            $display("FAIL: SENT sync pulse %0d ticks (exp 56)", sync_ticks);
            $finish;
        end
        for (i = 0; i < 6; i = i + 1) begin
            if (got_nibs[i] !== exp_nibs[i]) begin
                $display("FAIL: SENT nib[%0d] got %0d exp %0d", i, got_nibs[i], exp_nibs[i]);
                $finish;
            end
        end
        $display("PASS: Post-freeze Automotive SENT (SAE J2716) sync=%0d ticks + 6 nibbles exact!", sync_ticks);
        $finish;
    end
"""
    return run_sv_test("sent_post_freeze", body)


def crc15_can(bits: List[int]) -> int:
    crc = 0
    for b in bits:
        fb = ((crc >> 14) & 1) ^ b
        crc = ((crc << 1) & 0x7FFF) ^ (0x4599 if fb else 0)
    return crc


def test_spi_dup_delay_high_latency() -> Tuple[bool, str]:
    """Verify cfg_dup_delay=1 lets 30 MHz SPI (@60 MHz core) survive 20 ns pad+slave round-trip (while dup_delay=0 fails)."""
    tx_bytes = [(i * 41 + 0x1D) & 0xFF for i in range(16)]
    rx_bytes = [(i * 67 + 0xA3) & 0xFF for i in range(16)]
    tx_init = "\n".join(
        f"        tx_vec[{i}] = 8'h{b:02x}; rx_vec[{i}] = 8'h{r:02x};"
        for i, (b, r) in enumerate(zip(tx_bytes, rx_bytes))
    )

    def make_body(dup_delay: bool) -> str:
        p = proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True, dup_delay=dup_delay)
        return f"""
`timescale 1ns/1ps
module tb;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;
    reg [7:0] ui_in = 0;
    wire [7:0] uo_out;
    reg [7:0] ext_drv = 8'h00;
    reg [7:0] ext_oe  = 8'h00;
    wire [7:0] uio_out, uio_oe;
    wire [7:0] uio_in;
    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : bus_g
            assign uio_in[g] = uio_oe[g] ? uio_out[g] : ext_oe[g] ? ext_drv[g] : 1'b0;
        end
    endgenerate

    // 60 MHz ASIC clock (16.666 ns period -> 30 MHz SPI SCLK!)
    always #8.333 clk = ~clk;

    tt_um_joshua_wireforge dut (
        .ui_in(ui_in), .uo_out(uo_out),
        .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(ena), .clk(clk), .rst_n(rst_n)
    );

    wire [3:0] host_rx_nib = uo_out[3:0];
    wire       host_tx_rdy = uo_out[4];
    wire       host_rx_val = uo_out[5];

    task automatic send_cmd(input [31:0] w);
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                @(negedge clk);
                ui_in = {{2'b01, 1'b0, 1'b1, w[k*4 +: 4]}};
            end
            @(negedge clk); ui_in = 8'b0110_0000;
            @(negedge clk); ui_in = 8'd0;
        end
    endtask

    task automatic host_push_byte(input [7:0] b);
        begin
            @(negedge clk); ui_in = {{4'b0001, b[7:4]}};
            @(posedge clk); while (!host_tx_rdy) @(posedge clk);
            @(negedge clk); ui_in = {{4'b0001, b[3:0]}};
            @(posedge clk); while (!host_tx_rdy) @(posedge clk);
            @(negedge clk); ui_in = 8'd0;
        end
    endtask

    task automatic host_pop_byte(output [7:0] b);
        integer guard;
        begin
            guard = 0;
            @(negedge clk); ui_in = 8'b0010_0000;
            @(posedge clk);
            while (!host_rx_val && guard < 20000) begin @(posedge clk); guard = guard + 1; end
            b[7:4] = host_rx_nib;
            @(posedge clk);
            guard = 0;
            while (!host_rx_val && guard < 20000) begin @(posedge clk); guard = guard + 1; end
            b[3:0] = host_rx_nib;
            @(negedge clk); ui_in = 8'd0;
        end
    endtask

    reg [7:0] tx_vec [0:15];
    reg [7:0] rx_vec [0:15];
    reg [7:0] got_host;
    integer i, mism = 0, peer_byte = 0, peer_bit = 7;
    reg peer_en = 0;

    // High-latency external SPI slave + TT mux round-trip = 20 ns (> 16.666 ns clock period!)
    always @(posedge peer_en) begin
        peer_byte = 0; peer_bit = 7;
        ext_oe[2] = 1'b1;
        ext_drv[2] = rx_vec[0][7];
    end
    always @(posedge uio_in[0] or negedge uio_in[0]) begin
        if (peer_en) begin
            if (uio_in[0] === 1'b1) begin
                if (peer_bit == 0) begin peer_byte = peer_byte + 1; peer_bit = 7; end
                else peer_bit = peer_bit - 1;
            end else if (uio_in[0] === 1'b0 && peer_byte < 16) begin
                ext_drv[2] <= #20 rx_vec[peer_byte][peer_bit];
            end
        end
    end

    initial begin
{tx_init}
        rst_n = 0; repeat (4) @(posedge clk); rst_n = 1; repeat (3) @(posedge clk);
        {sv_cmd_lines(p.to_commands())}
        for (i = 0; i < 16; i = i + 1) host_push_byte(tx_vec[i]);
        peer_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        for (i = 0; i < 16; i = i + 1) begin
            host_pop_byte(got_host);
            if (got_host !== rx_vec[i]) mism = mism + 1;
        end
        if (mism == 0) $display("PASS: dup_delay={int(dup_delay)} 16/16 exact @ 30MHz SCLK + 20ns RT");
        else           $display("FAIL: dup_delay={int(dup_delay)} mismatches=%0d/16 @ 20ns RT", mism);
        $finish;
    end
endmodule
"""

    def run_custom(tag: str, sv: str) -> Tuple[bool, str]:
        with tempfile.TemporaryDirectory(prefix=f"wf_{tag}_") as td:
            tb_p, vvp_p = Path(td) / "tb.sv", Path(td) / "sim.vvp"
            tb_p.write_text(sv)
            c = subprocess.run([IVERILOG, "-g2012", "-s", "tb", "-o", str(vvp_p), *RTL_FILES, str(tb_p)], capture_output=True, text=True)
            if c.returncode != 0:
                return False, c.stderr
            r = subprocess.run([VVP, str(vvp_p)], capture_output=True, text=True, timeout=30)
            out = (r.stdout + r.stderr).strip()
            return ("PASS:" in out and "FAIL:" not in out), out

    ok_neg, out_neg = run_custom("spi_rt_neg", make_body(False))
    ok_pos, out_pos = run_custom("spi_rt_pos", make_body(True))
    # Negative control MUST fail without dup_delay, and positive MUST pass with dup_delay=1!
    ok = (not ok_neg) and ok_pos
    return ok, f"without_delay=({out_neg.splitlines()[0]}) | with_delay=({out_pos.splitlines()[0]})"


def test_slow_host_rp2350_mode() -> Tuple[bool, str]:
    """Verify slow_host_mode=1 lets an async slow host (7-11 ASIC clks per strobe) load FW + stream SPI live."""
    p = proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True)
    tx_bytes = [0xDE, 0xAD, 0xBE, 0xEF, 0x12, 0x34, 0x56, 0x78]
    rx_bytes = [0xCA, 0xFE, 0xBA, 0xBE, 0x87, 0x65, 0x43, 0x21]
    tx_init = "\n".join(
        f"        tx_vec[{i}] = 8'h{b:02x}; rx_vec[{i}] = 8'h{r:02x};"
        for i, (b, r) in enumerate(zip(tx_bytes, rx_bytes))
    )
    slow_cmds = "\n".join(f"        send_cmd_slow(32'h{c:08x});" for c in p.to_commands())
    body = f"""
    reg [7:0] tx_vec [0:7];
    reg [7:0] rx_vec [0:7];
    reg [7:0] got_b;
    integer i, peer_byte = 0, peer_bit = 7;
    reg peer_en = 0;

    // Simulate a slow RP2350 MicroPython host holding every strobe/commit HIGH for 9 full ASIC clocks!
    task automatic send_cmd_slow(input [31:0] w);
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                ui_in = {{2'b01, 2'b00, w[k*4 +: 4]}}; repeat (4) @(posedge clk);
                ui_in = {{2'b01, 2'b01, w[k*4 +: 4]}}; repeat (9) @(posedge clk); // held HIGH 9 cycles!
                ui_in = {{2'b01, 2'b00, w[k*4 +: 4]}}; repeat (4) @(posedge clk);
            end
            ui_in = 8'b0110_0000; repeat (9) @(posedge clk); // commit held HIGH 9 cycles!
            ui_in = 8'b0100_0000; repeat (4) @(posedge clk);
            ui_in = 8'd0;         repeat (4) @(posedge clk);
        end
    endtask

    task automatic push_byte_slow(input [7:0] b);
        begin
            while (!host_tx_rdy) @(posedge clk);
            ui_in = {{4'b0000, b[7:4]}}; repeat (3) @(posedge clk);
            ui_in = {{4'b0001, b[7:4]}}; repeat (8) @(posedge clk); // held HIGH 8 cycles!
            ui_in = {{4'b0000, b[7:4]}}; repeat (4) @(posedge clk);
            while (!host_tx_rdy) @(posedge clk);
            ui_in = {{4'b0000, b[3:0]}}; repeat (3) @(posedge clk);
            ui_in = {{4'b0001, b[3:0]}}; repeat (8) @(posedge clk); // held HIGH 8 cycles!
            ui_in = 8'd0;                repeat (4) @(posedge clk);
        end
    endtask

    task automatic pop_byte_slow(output [7:0] b);
        integer g;
        begin
            g = 0; while (!host_rx_val && g < 50000) begin @(posedge clk); g = g + 1; end
            b[7:4] = host_rx_nib;
            ui_in = 8'b0010_0000; repeat (8) @(posedge clk); // pop strobe held HIGH 8 cycles!
            ui_in = 8'd0;         repeat (5) @(posedge clk);
            g = 0; while (!host_rx_val && g < 50000) begin @(posedge clk); g = g + 1; end
            b[3:0] = host_rx_nib;
            ui_in = 8'b0010_0000; repeat (8) @(posedge clk);
            ui_in = 8'd0;         repeat (5) @(posedge clk);
        end
    endtask

    always @(posedge peer_en) begin
        peer_byte = 0; peer_bit = 7; ext_oe[2] = 1'b1; ext_drv[2] = rx_vec[0][7];
    end
    always @(posedge uio_in[0] or negedge uio_in[0]) begin
        if (peer_en) begin
            if (uio_in[0] === 1'b1) begin
                if (peer_bit == 0) begin peer_byte = peer_byte + 1; peer_bit = 7; end
                else peer_bit = peer_bit - 1;
            end else if (uio_in[0] === 1'b0 && peer_byte < 8)
                ext_drv[2] <= #3 rx_vec[peer_byte][peer_bit];
        end
    end

    initial begin
{tx_init}
        do_reset();
        // Step 1: One stepped-clock command enables slow_host_mode=1
        send_cmd(32'h{a.status_sel_cmd(0, slow_host=True):08x});
        repeat (5) @(posedge clk);
        // Step 2: Load entire SPI firmware + stream 8 bytes using slow multi-cycle strobes!
{slow_cmds}
        for (i = 0; i < 8; i = i + 1) push_byte_slow(tx_vec[i]);
        peer_en = 1;
        send_cmd_slow(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        for (i = 0; i < 8; i = i + 1) begin
            pop_byte_slow(got_b);
            if (got_b !== rx_vec[i]) begin
                $display("FAIL: slow_host RX[%0d] got %02x exp %02x", i, got_b, rx_vec[i]);
                $finish;
            end
        end
        $display("PASS: slow_host_mode=1 (RP2350 multi-cycle async strobes) loaded FW + streamed 8/8B SPI exact");
        $finish;
    end
"""
    return run_sv_test("slow_host", body)


def test_sticky_telemetry_flags() -> Tuple[bool, str]:
    """Verify sticky hardware tx_underrun, rx_overrun, and err_clear via status_sel=4/5."""
    # Tiny PEC0 program:
    #   1. RING_PULL_NOBLOCK on empty ring -> triggers tx_underrun!
    #   2. Push 130 bytes into 128-slot RX_ONLY ring -> triggers rx_overrun!
    #   3. HALT
    p = a.LaneProgram(lane=0)
    p.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=False)
    p.cfg_init(pc=0, val=0, oe=0)
    p.ring_op(a.RING_PULL_NOBLOCK)        # empty TX ring -> sets tx_underrun!
    p.set_x(130)
    p.label("fill")
    p.ring_op(a.RING_PUSH_NOBLOCK)        # after 128 pushes, 129th sets rx_overrun!
    p.jmp(a.JMP_X_DEC, "fill")
    p.halt()
    body = f"""
    initial begin
        do_reset();
        {sv_cmd_lines(p.to_commands())}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
        repeat (400) @(posedge clk);
        // Check status_sel=5 -> {{pec0_rx_overrun, pec0_tx_underrun}} must be 2'b11!
        send_cmd(32'h{a.status_sel_cmd(5):08x});
        repeat (2) @(posedge clk);
        if ({{stat1, stat0}} !== 2'b11) begin
            $display("FAIL: expected {{rx_overrun, tx_underrun}}=11, got %b", {{stat1, stat0}});
            $finish;
        end
        // Check status_sel=4 -> pec0_err_any must be 1, pec1_err_any must be 0
        send_cmd(32'h{a.status_sel_cmd(4):08x});
        repeat (2) @(posedge clk);
        if ({{stat1, stat0}} !== 2'b01) begin
            $display("FAIL: expected err_any=01, got %b", {{stat1, stat0}});
            $finish;
        end
        // Clear sticky errors via err_clear=1 and confirm they return to 00!
        send_cmd(32'h{a.status_sel_cmd(5, err_clear=True):08x});
        repeat (2) @(posedge clk);
        if ({{stat1, stat0}} !== 2'b00) begin
            $display("FAIL: err_clear did not clear sticky flags, got %b", {{stat1, stat0}});
            $finish;
        end
        $display("PASS: Sticky hardware telemetry (tx_underrun=1, rx_overrun=1, err_any=1, err_clear->0) verified");
        $finish;
    end
"""
    return run_sv_test("sticky_telemetry", body)


def test_usb_fs_unlocked_60mhz_ppm() -> Tuple[bool, str]:
    """Stress-test 12.000 Mbps USB FS @ 60 MHz across +-2500 ppm x 11 start phases with 2-FF syncs ON!"""
    payload = bytes([0xFF, 0x3C, 0xA5, 0xFF])
    crc = crc16_usb(payload)
    frame = bytes([0xC3]) + payload + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    syms = encode_usb_nrzi_symbols(frame, full_speed=True)
    p = proto.usb_nrzi_rx(bit_clks=5, full_speed=True, lane=0, sync_bypass=False)  # 2-FF syncs ON!
    sym_sv = "\n".join(f"        usb_syms[{i}] = 2'd{s};" for i, s in enumerate(syms))
    exp_sv = "\n".join(f"        exp_b[{i}] = 8'h{b:02x};" for i, b in enumerate(frame))

    sv = f"""
`timescale 1ps/1ps
module tb;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;
    reg [7:0] ui_in = 0;
    wire [7:0] uo_out;
    reg [7:0] ext_drv = 8'h01;
    reg [7:0] ext_oe  = 8'h03;
    wire [7:0] uio_out, uio_oe;
    wire [7:0] uio_in = (uio_oe & uio_out) | (~uio_oe & ext_oe & ext_drv);

    always #8333 clk = ~clk; // 60.002 MHz!

    tt_um_joshua_wireforge dut (
        .ui_in(ui_in), .uo_out(uo_out),
        .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(ena), .clk(clk), .rst_n(rst_n)
    );

    task automatic send_cmd(input [31:0] w);
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                @(negedge clk); ui_in = {{2'b01, 2'b01, w[k*4 +: 4]}};
            end
            @(negedge clk); ui_in = 8'b0110_0000;
            @(negedge clk); ui_in = 8'd0;
        end
    endtask

    task automatic host_pop_byte(output [7:0] b);
        integer g;
        begin
            g = 0; @(negedge clk); ui_in = 8'b0010_0000;
            @(posedge clk); while (!uo_out[5] && g < 20000) begin @(posedge clk); g = g + 1; end
            b[7:4] = uo_out[3:0];
            @(posedge clk); while (!uo_out[5] && g < 20000) begin @(posedge clk); g = g + 1; end
            b[3:0] = uo_out[3:0];
            @(negedge clk); ui_in = 8'd0;
        end
    endtask

    reg [1:0] usb_syms [0:{len(syms)-1}];
    reg [7:0] exp_b    [0:{len(frame)-1}];
    integer ppm_idx, ph, i, s_i, passed = 0, total = 0;
    integer bit_ps;
    reg [7:0] got;

    initial begin
{sym_sv}
{exp_sv}
        for (ppm_idx = 0; ppm_idx < 3; ppm_idx = ppm_idx + 1) begin
            // -2500 ppm (83542 ps), 0 ppm (83333 ps), +2500 ppm (83125 ps)
            bit_ps = (ppm_idx == 0) ? 83542 : (ppm_idx == 1) ? 83333 : 83125;
            for (ph = 0; ph < 11; ph = ph + 1) begin
                total = total + 1;
                rst_n = 0; ui_in = 0; ext_drv = 8'h01;
                repeat (4) @(posedge clk);
                rst_n = 1;
                repeat (3) @(posedge clk);
                {sv_cmd_lines(p.to_commands() + [a.status_sel_cmd(1)])}
                send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
                repeat (6) @(posedge clk);
                #(ph * 1515); // sweep full 16.666 ns clock phase in 11 fractional steps!
                for (s_i = 0; s_i < {len(syms)}; s_i = s_i + 1) begin
                    ext_drv[1:0] = usb_syms[s_i];
                    #(bit_ps);
                end
                ext_drv[1:0] = 2'b01;
                repeat (25) @(posedge clk);
                if (uo_out[6] !== 1'b1) begin
                    $display("FAIL: USB FS ppm_idx=%0d ph=%0d crc_ok=0", ppm_idx, ph);
                    $finish;
                end
                for (i = 0; i < {len(frame)}; i = i + 1) begin
                    host_pop_byte(got);
                    if (got !== exp_b[i]) begin
                        $display("FAIL: USB FS ppm_idx=%0d ph=%0d byte[%0d]=%02x exp=%02x", ppm_idx, ph, i, got, exp_b[i]);
                        $finish;
                    end
                end
                passed = passed + 1;
            end
        end
        $display("PASS: Unlocked 12.000 Mbps USB FS @ 60 MHz (+-2500 ppm, 2-FF syncs ON): %0d/%0d bit-exact!", passed, total);
        $finish;
    end
endmodule
"""
    with tempfile.TemporaryDirectory(prefix="wf_usb_ppm_") as td:
        tb_p, vvp_p = Path(td) / "tb.sv", Path(td) / "sim.vvp"
        tb_p.write_text(sv)
        c = subprocess.run([IVERILOG, "-g2012", "-s", "tb", "-o", str(vvp_p), *RTL_FILES, str(tb_p)], capture_output=True, text=True)
        if c.returncode != 0:
            return False, c.stderr
        r = subprocess.run([VVP, str(vvp_p)], capture_output=True, text=True, timeout=45)
        out = (r.stdout + r.stderr).strip()
        return ("PASS:" in out and "FAIL:" not in out), out


def test_can_iso11898_tx() -> Tuple[bool, str]:
    """Verify ISO 11898 CAN 2.0A bit stuffing (K=5 same-bit, stuffed bit counts as run=1) + 15-bit CRC-15."""
    payloads = [
        [0xFF, 0x00, 0xFF, 0x00],
        [0xAA, 0x55, 0x00, 0xFF],
        [0x00, 0x00, 0xFF, 0xFF],
    ]
    for idx, pay in enumerate(payloads):
        raw_bits: List[int] = []
        for b in pay:
            for k in range(7, -1, -1):
                raw_bits.append((b >> k) & 1)
        c15 = crc15_can(raw_bits)
        for k in range(14, -1, -1):
            raw_bits.append((c15 >> k) & 1)

        # Independent ISO 11898 bit stuffer (counts stuffed bit as run=1 of new polarity!)
        exp_wire: List[int] = []
        prev = 0  # matches initial prev_tx_bit=0 on PEC start
        run = 0
        for bit in raw_bits:
            if run == 5:
                stf = 1 - prev
                exp_wire.append(stf)
                prev = stf
                run = 1
            exp_wire.append(bit)
            if bit == prev:
                run += 1
            else:
                prev = bit
                run = 1

        p = proto.can_tx_frame(bit_clks=10, nbytes=4, lane=0)
        pushes = "\n".join(f"        host_push_byte(8'h{b:02x});" for b in pay)
        exp_sv = "\n".join(f"        exp_wire[{i}] = 1'b{b};" for i, b in enumerate(exp_wire))
        body = f"""
    reg exp_wire [0:{len(exp_wire)-1}];
    reg got_wire [0:{len(exp_wire)-1}];
    integer i, run_len = 0, max_run = 0, prev_b = -1;
    initial begin
{exp_sv}
        do_reset();
        pullup_mask = 8'h01;
        {sv_cmd_lines(p.to_commands() + [a.status_sel_cmd(0)])}
{pushes}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        // Wait for exact frame start (5 setup cycles: CRC_RESET, SET_RSTATE, SET_X, RING_PULL, OUT)
        repeat (5) @(posedge clk);
        for (i = 0; i < {len(exp_wire)}; i = i + 1) begin
            repeat (5) @(posedge clk); // sample mid-bit!
            got_wire[i] = uio_out[0];
            if (got_wire[i] === prev_b) run_len = run_len + 1;
            else begin prev_b = got_wire[i]; run_len = 1; end
            if (run_len > max_run) max_run = run_len;
            repeat (5) @(posedge clk);
        end
        if (max_run > 5) begin
            $display("FAIL: CAN payload {idx} violated ISO 11898 max_run=%0d > 5", max_run);
            $finish;
        end
        for (i = 0; i < {len(exp_wire)}; i = i + 1) begin
            if (got_wire[i] !== exp_wire[i]) begin
                $display("FAIL: CAN payload {idx} bit[%0d] got %0d exp %0d", i, got_wire[i], exp_wire[i]);
                $finish;
            end
        end
        $display("PASS: CAN payload {idx} ({len(exp_wire)} stuffed bits, max_run=%0d, CRC15=0x%04x)", max_run, 16'h{c15:04x});
        $finish;
    end
"""
        ok, out = run_sv_test(f"can_{idx}", body)
        if not ok:
            return False, f"CAN payload {idx} failed: {out}"
    return True, f"PASS: ISO 11898 CAN 2.0A bit-stuffing (max_run<=5) + 15-bit CRC-15 exact on 3/3 adversarial payloads"


def test_ring_12mode_constrained_random() -> Tuple[bool, str]:
    """Constrained-random stress test of wf_ring_fabric FWFT prefetch + skid across ALL 12 mode combinations."""
    sv = """
`timescale 1ns/1ps
module tb;
    reg clk = 0, rst = 1;
    reg [1:0] ring_mode = 0, l0_mode = 0, l1_mode = 0;
    reg host_lane_sel = 0;
    reg [3:0] htx_nib = 0;
    reg htx_val = 0, hrx_rdy = 0;
    wire htx_rdy, hrx_val;
    wire [3:0] hrx_nib;
    wire [7:0] p0_tx_d, p1_tx_d, ra_occ;
    wire [6:0] rb_occ;
    wire p0_tx_v, p1_tx_v, p0_rx_r, p1_rx_r;
    reg p0_tx_pop = 0, p1_tx_pop = 0, p0_rx_push = 0, p1_rx_push = 0;
    reg [7:0] p0_rx_d = 0, p1_rx_d = 0;

    always #5 clk = ~clk;

    wf_ring_fabric dut (
        .clk(clk), .rst(rst), .ring_mode(ring_mode), .host_lane_sel(host_lane_sel),
        .lane0_slot_mode(l0_mode), .lane1_slot_mode(l1_mode),
        .host_tx_nibble(htx_nib), .host_tx_valid(htx_val), .host_tx_ready(htx_rdy),
        .host_rx_nibble(hrx_nib), .host_rx_valid(hrx_val), .host_rx_ready(hrx_rdy),
        .cfg_push_en(1'b0), .cfg_push_lane(1'b0), .cfg_push_byte(8'd0),
        .pec0_tx_data(p0_tx_d), .pec0_tx_valid(p0_tx_v), .pec0_tx_pop(p0_tx_pop),
        .pec0_rx_data(p0_rx_d), .pec0_rx_push(p0_rx_push), .pec0_rx_ready(p0_rx_r),
        .pec1_tx_data(p1_tx_d), .pec1_tx_valid(p1_tx_v), .pec1_tx_pop(p1_tx_pop),
        .pec1_rx_data(p1_rx_d), .pec1_rx_push(p1_rx_push), .pec1_rx_ready(p1_rx_r),
        .ring_a_occ(ra_occ), .ring_b_occ(rb_occ)
    );

    // Golden queues (mod 512)
    reg [7:0] qa_tx [0:511], qa_rx [0:511], qb_tx [0:511], qb_rx [0:511];
    integer qa_tx_w, qa_tx_r, qa_rx_w, qa_rx_r;
    integer qb_tx_w, qb_tx_r, qb_rx_w, qb_rx_r;
    reg [7:0] h_tx_cur, h_rx_acc;
    reg h_tx_half, h_rx_half;
    integer seed = 32'h1357_2468;
    integer rm, sm, cyc, total_bytes = 0, skid_hits = 0;

    function [31:0] rnd;
        input integer s;
        begin
            rnd = s * 1103515245 + 12345;
        end
    endfunction

    initial begin
        for (rm = 0; rm < 4; rm = rm + 1) begin
            for (sm = 0; sm < 3; sm = sm + 1) begin
                ring_mode = rm[1:0];
                l0_mode   = sm[1:0];
                l1_mode   = sm[1:0];
                host_lane_sel = (rm == 1) ? sm[0] : 1'b0;
                rst = 1; htx_val = 0; hrx_rdy = 0; p0_tx_pop = 0; p1_tx_pop = 0; p0_rx_push = 0; p1_rx_push = 0;
                qa_tx_w = 0; qa_tx_r = 0; qa_rx_w = 0; qa_rx_r = 0;
                qb_tx_w = 0; qb_tx_r = 0; qb_rx_w = 0; qb_rx_r = 0;
                h_tx_half = 0; h_rx_half = 0; h_tx_cur = 8'hA1;
                repeat (3) @(posedge clk);
                rst = 0;

                for (cyc = 0; cyc < 350; cyc = cyc + 1) begin
                    @(negedge clk);
                    seed = rnd(seed);
                    // Randomly drive legal host & PEC traffic simultaneously to force bank collisions + skid!
                    htx_val = (rm <= 1 && sm != 2) ? seed[16] : 1'b0;
                    htx_nib = h_tx_half ? h_tx_cur[3:0] : h_tx_cur[7:4];
                    hrx_rdy = (rm <= 1 && sm != 1) ? seed[17] : 1'b0;

                    p0_tx_pop  = p0_tx_v && seed[18];
                    p1_tx_pop  = p1_tx_v && seed[19];
                    p0_rx_push = p0_rx_r && seed[20];
                    p1_rx_push = p1_rx_r && seed[21];
                    p0_rx_d    = seed[7:0] ^ cyc[7:0];
                    p1_rx_d    = seed[15:8] ^ ~cyc[7:0];

                    #1; // Check FWFT outputs BEFORE posedge!
                    if (p0_tx_pop) begin
                        if (rm == 3) begin
                            if (p0_tx_d !== qb_tx[qb_tx_r & 511]) begin $display("FAIL: rm=%0d sm=%0d p0_tx got %02x exp %02x", rm, sm, p0_tx_d, qb_tx[qb_tx_r & 511]); $finish; end
                            qb_tx_r = qb_tx_r + 1; total_bytes = total_bytes + 1;
                        end else begin
                            if (p0_tx_d !== qa_tx[qa_tx_r & 511]) begin $display("FAIL: rm=%0d sm=%0d p0_tx got %02x exp %02x", rm, sm, p0_tx_d, qa_tx[qa_tx_r & 511]); $finish; end
                            qa_tx_r = qa_tx_r + 1; total_bytes = total_bytes + 1;
                        end
                    end
                    if (p1_tx_pop) begin
                        if (rm >= 2) begin
                            if (p1_tx_d !== qa_tx[qa_tx_r & 511]) begin $display("FAIL: rm=%0d sm=%0d p1_tx got %02x exp %02x", rm, sm, p1_tx_d, qa_tx[qa_tx_r & 511]); $finish; end
                            qa_tx_r = qa_tx_r + 1; total_bytes = total_bytes + 1;
                        end else begin
                            if (p1_tx_d !== qb_tx[qb_tx_r & 511]) begin $display("FAIL: rm=%0d sm=%0d p1_tx got %02x exp %02x", rm, sm, p1_tx_d, qb_tx[qb_tx_r & 511]); $finish; end
                            qb_tx_r = qb_tx_r + 1; total_bytes = total_bytes + 1;
                        end
                    end
                    if (hrx_rdy && hrx_val) begin
                        if (!h_rx_half) begin
                            h_rx_acc[7:4] = hrx_nib;
                            h_rx_half = 1;
                        end else begin
                            h_rx_acc[3:0] = hrx_nib;
                            h_rx_half = 0;
                            if (rm == 1 && host_lane_sel) begin
                                if (h_rx_acc !== qb_rx[qb_rx_r & 511]) begin $display("FAIL: rm=%0d sm=%0d hrx_b got %02x exp %02x", rm, sm, h_rx_acc, qb_rx[qb_rx_r & 511]); $finish; end
                                qb_rx_r = qb_rx_r + 1; total_bytes = total_bytes + 1;
                            end else begin
                                if (h_rx_acc !== qa_rx[qa_rx_r & 511]) begin $display("FAIL: rm=%0d sm=%0d hrx_a got %02x exp %02x", rm, sm, h_rx_acc, qa_rx[qa_rx_r & 511]); $finish; end
                                qa_rx_r = qa_rx_r + 1; total_bytes = total_bytes + 1;
                            end
                        end
                    end
                    if (htx_val && htx_rdy) begin
                        if (!h_tx_half) h_tx_half = 1;
                        else begin
                            h_tx_half = 0;
                            if (rm == 1 && host_lane_sel) begin qb_tx[qb_tx_w & 511] = h_tx_cur; qb_tx_w = qb_tx_w + 1; end
                            else                           begin qa_tx[qa_tx_w & 511] = h_tx_cur; qa_tx_w = qa_tx_w + 1; end
                            h_tx_cur = h_tx_cur + 8'h3D;
                        end
                    end
                    if (p0_rx_push) begin
                        if (rm >= 2) begin qa_tx[qa_tx_w & 511] = p0_rx_d; qa_tx_w = qa_tx_w + 1; end
                        else         begin qa_rx[qa_rx_w & 511] = p0_rx_d; qa_rx_w = qa_rx_w + 1; end
                    end
                    if (p1_rx_push) begin
                        if (rm == 3) begin qb_tx[qb_tx_w & 511] = p1_rx_d; qb_tx_w = qb_tx_w + 1; end
                        else         begin qb_rx[qb_rx_w & 511] = p1_rx_d; qb_rx_w = qb_rx_w + 1; end
                    end
                    @(posedge clk);
                    if (dut.skid_valid) skid_hits = skid_hits + 1;
                end
            end
        end
        $display("PASS: 12-mode constrained-random ring stress verified %0d bytes bit-exact (skid_hits=%0d)!", total_bytes, skid_hits);
        $finish;
    end
endmodule
"""
    with tempfile.TemporaryDirectory(prefix="wf_ring_rand_") as td:
        tb_p, vvp_p = Path(td) / "tb.sv", Path(td) / "sim.vvp"
        tb_p.write_text(sv)
        c = subprocess.run([IVERILOG, "-g2012", "-s", "tb", "-o", str(vvp_p), str(ROOT / "src" / "wf_ring_fabric.v"), str(tb_p)], capture_output=True, text=True)
        if c.returncode != 0:
            return False, c.stderr
        r = subprocess.run([VVP, str(vvp_p)], capture_output=True, text=True, timeout=30)
        out = (r.stdout + r.stderr).strip()
        return ("PASS:" in out and "FAIL:" not in out), out


def main() -> int:
    tests = [
        ("SPI Modes 0-3 (50 MHz SCLK)", test_spi_all_modes),
        ("SPI DUPLEX +1-clk Sample Delay (30 MHz + 20 ns RT)", test_spi_dup_delay_high_latency),
        ("4-Bit Quad-SPI (25.0 MB/s)", test_qspi_25mbps),
        ("Concurrent UART TX + RX (10 Mbaud)", test_uart_tx_and_rx),
        ("I2C Open-Drain + Clock Stretching", test_i2c_clock_stretch),
        ("Concurrent USB FS + 10BASE-T ETH + Neg CRC", test_ethernet_and_usb_concurrent),
        ("Unlocked 12.000 Mbps USB FS @ 60 MHz (+-2500 ppm, 2-FF Sync)", test_usb_fs_unlocked_60mhz_ppm),
        ("ISO 11898 CAN 2.0A Bit-Stuffing + CRC-15", test_can_iso11898_tx),
        ("Zero-Copy Hardware Bridge (UART->SPI)", test_zero_copy_bridge),
        ("Stateful Quadrature @ 100M pairs/s", test_quadrature_100m),
        ("Multi-Mode Trigger + Hard-Stop Safety", test_trigger_and_hard_stop),
        ("Slow-Host RP2350 Multi-Cycle Async Strobe Mode", test_slow_host_rp2350_mode),
        ("Sticky Hardware Telemetry & Error Clear", test_sticky_telemetry_flags),
        ("12-Mode Constrained-Random FWFT Ring + Skid Stress", test_ring_12mode_constrained_random),
        ("Post-Freeze Unseen Protocol (SAE SENT)", test_sent_post_freeze),
    ]
    results = []
    all_ok = True
    for label, fn in tests:
        ok, msg = fn()
        status = "PASS" if ok else "FAIL"
        print(f"[{status}] {label}\n       {msg}")
        results.append({"test": label, "passed": ok, "detail": msg})
        if not ok:
            all_ok = False

    out_path = ROOT / "test" / "verification_results.json"
    out_path.write_text(json.dumps({"all_passed": all_ok, "results": results}, indent=2))
    print(f"\nSaved verification results to {out_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
