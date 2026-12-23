#!/usr/bin/env python3
"""WireForge end-to-end RTL verification suite (15 tests).

Compiles the real WireForge RTL with Icarus Verilog (iverilog/vvp), loads assembled
firmware images from firmware/wf_protocols.py through the 4-bit nibble command port,
and checks 15 protocol and architecture scenarios against independent testbench peers.

Timing model: the core clock is the 60 MHz signoff clock (info.yaml clock_hz,
src/config.json CLOCK_PERIOD 16.6 ns). Asynchronous peers (UART senders, USB/Ethernet
line drivers, SENT/CAN/UART monitors) are timed in real nanoseconds from the protocol
spec, never in core clocks, so a firmware timing mistake shows up as a failure.
Synchronous slaves (SPI/QSPI targets, I2C target) react to the DUT's own SCLK/SCL edges.
Firmware timing parameters are derived from F_CLK_MHZ and the target rate.
"""

from __future__ import annotations
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
import wf_asm as a
import wf_protocols as proto


def _find_tool(name: str) -> str:
    """Use $OSS_CAD_BIN/<name> when OSS_CAD_BIN is set, otherwise rely on PATH."""
    cad_bin = os.environ.get("OSS_CAD_BIN")
    if cad_bin:
        cand = Path(cad_bin) / name
        if cand.exists():
            return str(cand)
        raise FileNotFoundError(f"OSS_CAD_BIN={cad_bin} has no {name}")
    return shutil.which(name) or name


IVERILOG = _find_tool("iverilog")
VVP = _find_tool("vvp")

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

    // Core clock comes from run_sv_test(clk_mhz=...). Default is the 60 MHz signoff clock.
    // The half period is rounded to the 1 ps timescale precision, so CLK_PERIOD_NS is the
    // period the simulator really produces (16.666 ns = 60.0024 MHz, +40 ppm vs 60 MHz).
    // Peers timed in real ns therefore run asynchronously to the core, as on a board.
    localparam real CLK_HALF_NS   = @@CLK_HALF_NS@@;
    localparam real CLK_PERIOD_NS = 2.0 * CLK_HALF_NS;
    always #(CLK_HALF_NS) clk = ~clk;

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
        integer guard;
        begin
            @(negedge clk);
            ui_in[6] = 1'b0;
            ui_in[4] = 1'b1;
            ui_in[3:0] = b[7:4];
            @(posedge clk);
            guard = 0;
            while (!host_tx_rdy && guard < 200000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (guard >= 200000) begin
                $display("FAIL: host_push_byte timeout (hi nibble of %02x)", b);
                $finish;
            end
            @(negedge clk);
            ui_in[3:0] = b[3:0];
            @(posedge clk);
            guard = 0;
            while (!host_tx_rdy && guard < 200000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            if (guard >= 200000) begin
                $display("FAIL: host_push_byte timeout (lo nibble of %02x)", b);
                $finish;
            end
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
            if (guard >= 200000) begin
                $display("FAIL: host_pop_byte timeout (lo)");
                $finish;
            end
            b[3:0] = host_rx_nib;
            @(negedge clk);
            ui_in[5] = 1'b0;
        end
    endtask
"""


# Signed-off core clock (info.yaml clock_hz, src/config.json CLOCK_PERIOD=16.6 ns).
F_CLK_MHZ = 60.0


def clk_half_ns(clk_mhz: float = F_CLK_MHZ) -> float:
    """Half period as the 1 ps-precision simulator really produces it."""
    return round(500.0 / clk_mhz, 3)


def clk_period_ns(clk_mhz: float = F_CLK_MHZ) -> float:
    return 2.0 * clk_half_ns(clk_mhz)


T_CLK_NS = clk_period_ns()


def clks(ns: float, clk_mhz: float = F_CLK_MHZ) -> int:
    """Round a duration in ns to a whole number of core clocks."""
    return max(1, int(round(ns * clk_mhz / 1000.0)))


def exact_clks(ns: float, clk_mhz: float = F_CLK_MHZ, tol: float = 1e-6) -> int:
    """Clocks for a protocol interval that must be an integer number of core clocks.

    Raises if the requested real-world rate cannot be generated exactly, so a test can
    never silently run a different rate than its name claims.
    """
    n = ns * clk_mhz / 1000.0
    if abs(n - round(n)) > tol or round(n) < 1:
        raise ValueError(f"{ns} ns is {n:.4f} clocks at {clk_mhz} MHz (not an integer)")
    return int(round(n))


def tb_header(clk_mhz: float = F_CLK_MHZ) -> str:
    return COMMON_TB_HEADER.replace("@@CLK_HALF_NS@@", f"{clk_half_ns(clk_mhz):.3f}")


def watchdog_sv(limit_ns: float) -> str:
    """Global simulation watchdog: FAIL instead of hanging on a missing edge."""
    return f"""
    initial begin
        #({limit_ns:.1f});
        $display("FAIL: watchdog expired after {limit_ns:.0f} ns");
        $finish;
    end
"""


def run_sv_source(tag: str, sv: str, rtl: Sequence[str] = (), timeout_s: float = 60.0) -> Tuple[bool, str]:
    """Compile and run a complete SystemVerilog testbench.

    Passes only if vvp exits 0, printed at least one PASS: line, and printed no FAIL:.
    """
    rtl_files = list(rtl) if rtl else list(RTL_FILES)
    with tempfile.TemporaryDirectory(prefix=f"wf_{tag}_") as td:
        tb_path = Path(td) / "tb.sv"
        vvp_path = Path(td) / "sim.vvp"
        tb_path.write_text(sv)
        c = subprocess.run(
            [IVERILOG, "-g2012", "-s", "tb", "-o", str(vvp_path), *rtl_files, str(tb_path)],
            capture_output=True, text=True,
        )
        if c.returncode != 0:
            return False, f"COMPILE ERROR:\n{c.stderr}\n{c.stdout}"
        try:
            r = subprocess.run([VVP, "-n", str(vvp_path)], capture_output=True, text=True, timeout=timeout_s)
        except subprocess.TimeoutExpired as e:
            partial = (e.stdout or b"")
            if isinstance(partial, bytes):
                partial = partial.decode(errors="replace")
            return False, f"FAIL: vvp wall-clock timeout after {timeout_s:.0f} s\n{partial.strip()}"
        # Drop the "$finish called at ..." chatter so details stay readable.
        lines = [ln for ln in (r.stdout + r.stderr).splitlines() if "$finish called" not in ln]
        out = "\n".join(lines).strip()
        ok = (r.returncode == 0) and ("PASS:" in out) and ("FAIL:" not in out)
        return ok, out


def run_sv_test(
    name: str,
    body_sv: str,
    clk_mhz: float = F_CLK_MHZ,
    watchdog_ns: Optional[float] = None,
    timeout_s: float = 60.0,
) -> Tuple[bool, str]:
    """Wrap body_sv in the shared DUT testbench header and run it."""
    wd = watchdog_sv(watchdog_ns) if watchdog_ns else ""
    return run_sv_source(name, tb_header(clk_mhz) + body_sv + wd + "\nendmodule\n", timeout_s=timeout_s)


SPI_SCLK_MHZ = F_CLK_MHZ / 2.0        # DUPLEX streams 1 bit per 2 core clocks


def test_spi_all_modes() -> Tuple[bool, str]:
    """SPI modes 0-3, 16 B full duplex at SCLK = f_clk/2 (30 MHz at 60 MHz).

    The target peer reacts to the DUT's SCLK edges (synchronous slave, 4 ns clock-to-out).
    The testbench measures every SCLK leading-edge interval and requires exactly 2 core
    periods for all 127 intervals (no bubbles between bytes).
    """
    details = []
    for mode in range(4):
        p = proto.spi_stream_controller(mode=mode, lane=0, sync_bypass=True)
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
    integer i;
    integer peer_byte, peer_bit, sclk_edges;
    reg [7:0] peer_sh;
    real t_first_lead, t_last_lead, dt, dt_min, dt_max;

    // Independent SPI target for mode {mode} (CPOL={cpol}, CPHA={cpha}), 4 ns clock-to-out.
    reg peer_en = 0;
    always @(posedge peer_en) begin
        peer_byte  = 0;
        peer_bit   = 7;
        peer_sh    = 0;
        sclk_edges = 0;
        dt_min = 1.0e9; dt_max = 0.0;
        ext_oe[2]  = 1'b1;
        ext_drv[2] = rx_vec[0][7];
    end
    always @(posedge uio_in[0] or negedge uio_in[0]) begin
        if (peer_en) begin
            if (({cpol} == 0 && uio_in[0] === 1'b1) || ({cpol} == 1 && uio_in[0] === 1'b0)) begin
                // Leading edge
                if (sclk_edges == 0) t_first_lead = $realtime;
                else begin
                    dt = $realtime - t_last_lead;
                    if (dt < dt_min) dt_min = dt;
                    if (dt > dt_max) dt_max = dt;
                end
                t_last_lead = $realtime;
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
        // Preload 16 TX bytes into the ring before starting PEC0 so the burst is continuous
        {sv_cmd_lines(p.to_commands())}
        for (i = 0; i < 16; i = i + 1)
            host_push_byte(tx_vec[i]);
        peer_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, trig_mode=a.TRIG_DUAL_EDGE):08x});
        for (i = 0; i < 16; i = i + 1) begin
            host_pop_byte(got_host);
            if (got_host !== rx_vec[i]) begin
                $display("FAIL: mode {mode} host RX[%0d] got %02x exp %02x", i, got_host, rx_vec[i]);
                $finish;
            end
        end
        repeat (6) @(posedge clk);
        if (sclk_edges != 128 || peer_byte != 16) begin
            $display("FAIL: mode {mode} saw %0d SCLK leading edges / %0d bytes, exp 128 / 16", sclk_edges, peer_byte);
            $finish;
        end
        for (i = 0; i < 16; i = i + 1) begin
            if (got_mosi[i] !== tx_vec[i]) begin
                $display("FAIL: mode {mode} wire MOSI[%0d] got %02x exp %02x", i, got_mosi[i], tx_vec[i]);
                $finish;
            end
        end
        if (dt_min < 2.0 * CLK_PERIOD_NS - 0.01 || dt_max > 2.0 * CLK_PERIOD_NS + 0.01) begin
            $display("FAIL: mode {mode} SCLK period min %0.3f max %0.3f ns, exp %0.3f ns (f_clk/2)", dt_min, dt_max, 2.0 * CLK_PERIOD_NS);
            $finish;
        end
        $display("PASS: SPI mode {mode} 16B full-duplex bit-exact, 128 SCLK edges, period %0.3f ns = %0.3f MHz (f_clk/2, no bubbles)",
                 dt_max, 1000.0 / dt_max);
        $finish;
    end
"""
        ok, out = run_sv_test(f"spi_m{mode}", body, watchdog_ns=500_000)
        if not ok:
            return False, f"SPI mode {mode} failed: {out}"
        details.append(out)
    return True, " | ".join(details)


def test_qspi_15mbps() -> Tuple[bool, str]:
    """4-bit QSPI TX+loopback: SCLK = f_clk/2 = 30 MHz, 4 bits/edge = 15.0 MB/s at 60 MHz.

    The target samples the 4-bit bus on each SCLK rising edge. The testbench requires the
    63 rise-to-rise intervals of the 32-byte burst to total exactly 63 * 2 core periods.
    """
    p = proto.qspi_stream_controller(lane=0, tx_oe=True, sync_bypass=True)
    tx_bytes = [(i * 29 + 0xA1) & 0xFF for i in range(32)]
    tx_init = "\n".join(f"        tx_vec[{i}] = 8'h{b:02x};" for i, b in enumerate(tx_bytes))
    body = f"""
    reg [7:0] tx_vec [0:31];
    reg [7:0] got_wire [0:31];
    reg [7:0] got_host;
    integer i, nib_cnt = 0, byte_cnt = 0;
    real t_first, t_last, span_ns, exp_span, mbps;
    reg [3:0] hi_nib;
    wire [3:0] qio = {{uio_in[6], uio_in[5], uio_in[2], uio_in[1]}};

    // Independent QSPI target: samples the 4-bit bus on SCLK (uio[0]) rising edges.
    reg peer_en = 0;
    always @(posedge uio_in[0]) begin
        if (peer_en) begin
            if (nib_cnt == 0) t_first = $realtime;
            t_last = $realtime;
            if (nib_cnt % 2 == 0) hi_nib = qio;
            else begin
                got_wire[byte_cnt] = {{hi_nib, qio}};
                byte_cnt = byte_cnt + 1;
            end
            nib_cnt = nib_cnt + 1;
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
        if (nib_cnt != 64 || byte_cnt != 32) begin
            $display("FAIL: QSPI target saw %0d nibbles / %0d bytes, exp 64 / 32", nib_cnt, byte_cnt);
            $finish;
        end
        for (i = 0; i < 32; i = i + 1) begin
            if (got_wire[i] !== tx_vec[i]) begin
                $display("FAIL: QSPI wire[%0d] got %02x exp %02x", i, got_wire[i], tx_vec[i]);
                $finish;
            end
        end
        span_ns  = t_last - t_first;
        exp_span = 63.0 * 2.0 * CLK_PERIOD_NS;
        if (span_ns < exp_span - 0.01 || span_ns > exp_span + 0.01) begin
            $display("FAIL: QSPI 64-nibble span %0.3f ns, exp %0.3f ns (f_clk/2 SCLK)", span_ns, exp_span);
            $finish;
        end
        mbps = 0.5 * 1000.0 / (span_ns / 63.0);  // 4 bits per SCLK = 0.5 byte
        $display("PASS: QSPI 32B 4-bit bit-exact, SCLK %0.3f MHz, span %0.3f ns -> %0.3f MB/s", 1000.0 / (span_ns / 63.0), span_ns, mbps);
        $finish;
    end
"""
    return run_sv_test("qspi", body, watchdog_ns=500_000)


UART_BAUD = 10_000_000                 # 10 Mbaud = 6 core clocks at 60 MHz
UART_BIT_NS = 1e9 / UART_BAUD


def _uart_sender_sv(pin: int, nbytes: int, bit_ns: float, phase_ns: float, start_flag: str, done_flag: str) -> str:
    """Asynchronous 8N1 UART sender in real ns, back-to-back frames, exactly 1 stop bit."""
    return f"""
    reg {done_flag} = 0;
    real us_t0;
    integer us_i, us_b;
    initial begin : uart_sender_{pin}
        ext_oe[{pin}] = 1'b1; ext_drv[{pin}] = 1'b1;
        wait ({start_flag});
        #({phase_ns:.3f});
        us_t0 = $realtime;
        for (us_i = 0; us_i < {nbytes}; us_i = us_i + 1) begin
            ext_drv[{pin}] = 1'b0;                                      // START
            #((us_t0 + (us_i * 10 + 1) * {bit_ns:.6f}) - $realtime);
            for (us_b = 0; us_b < 8; us_b = us_b + 1) begin
                ext_drv[{pin}] = src_vec[us_i][us_b];                   // LSB first
                #((us_t0 + (us_i * 10 + 2 + us_b) * {bit_ns:.6f}) - $realtime);
            end
            ext_drv[{pin}] = 1'b1;                                      // 1 STOP bit
            #((us_t0 + (us_i * 10 + 10) * {bit_ns:.6f}) - $realtime);
        end
        {done_flag} = 1;
    end
"""


def test_uart_tx_and_rx() -> Tuple[bool, str]:
    """Concurrent 10 Mbaud 8N1: PEC0 TX checked by a real-time decoder, PEC1 RX fed by an async sender.

    - TX (uio[0]): independent decoder samples at bit centres (100 ns grid) and checks every
      wire edge lands on the 100 ns bit grid (+-0.5 ns).
    - RX (uio[5] = PEC1 pin 1, 2-FF sync ON): independent sender with exactly 1 stop bit,
      back-to-back, at 10 Mbaud and at +2 % / -2 % baud error.
    """
    bit_clks = exact_clks(UART_BIT_NS)
    p_tx = proto.uart_tx_stream(bit_clks=bit_clks, lane=0)
    p_rx = proto.uart_rx_stream(bit_clks=bit_clks, lane=1, rx_pin=1, sync_bypass=False)
    tx_bytes = [0x55, 0xA3, 0x00, 0xFF, 0x4A, 0x53, 0x96, 0xC1]
    rx_bytes = [0x0F, 0xF0, 0x81, 0x7E, 0x00, 0xFF, 0x5A, 0x3C]
    tx_init = "\n".join(f"        tx_vec[{i}] = 8'h{b:02x}; src_vec[{i}] = 8'h{r:02x};"
                        for i, (b, r) in enumerate(zip(tx_bytes, rx_bytes)))
    details = []
    for skew_pct, phase in ((0.0, 3.7), (2.0, 11.2), (-2.0, 7.9)):
        sender_bit = UART_BIT_NS / (1.0 + skew_pct / 100.0)   # skew_pct = sender baud error
        body = f"""
    reg [7:0] tx_vec [0:7];
    reg [7:0] src_vec [0:7];
    reg [7:0] mon_got [0:7];
    reg [7:0] got_b, mon_sh;
    integer i, mon_n = 0, mon_k, edge_bad = 0, edges = 0;
    real mon_t0, rel, ph_err, worst_ph = 0.0;
    reg run_peers = 0, mon_busy = 0;
    reg start_sender = 0;
{_uart_sender_sv(5, 8, sender_bit, phase, "start_sender", "rx_sent")}
    // Independent real-time UART decoder on PEC0 TX (uio[0])
    always @(negedge uio_in[0]) begin
        if (run_peers && !mon_busy) begin
            mon_busy = 1;
            mon_t0 = $realtime;
            #({UART_BIT_NS * 1.5:.3f});
            for (mon_k = 0; mon_k < 8; mon_k = mon_k + 1) begin
                mon_sh = {{uio_in[0], mon_sh[7:1]}};
                #({UART_BIT_NS:.3f});
            end
            if (uio_in[0] !== 1'b1) begin
                $display("FAIL: UART TX frame %0d stop bit = %b", mon_n, uio_in[0]);
                $finish;
            end
            if (mon_n < 8) mon_got[mon_n] = mon_sh;
            mon_n = mon_n + 1;
            mon_busy = 0;
        end
    end
    // Every TX edge must sit on the 100 ns bit grid of its frame
    always @(uio_in[0]) begin
        if (run_peers && mon_busy && $realtime > mon_t0) begin
            rel = ($realtime - mon_t0) / {UART_BIT_NS:.3f};
            ph_err = (rel - $floor(rel + 0.5)) * {UART_BIT_NS:.3f};
            if (ph_err < 0) ph_err = -ph_err;
            if (ph_err > worst_ph) worst_ph = ph_err;
            if (ph_err > 0.5) edge_bad = edge_bad + 1;
            edges = edges + 1;
        end
    end

    initial begin
{tx_init}
        do_reset();
        ext_oe[5] = 1'b1; ext_drv[5] = 1'b1;
        {sv_cmd_lines(p_tx.to_commands() + p_rx.to_commands())}
        // Split 64+64 ring: host pushes to lane 0 (Ring A), reads lane 1 (Ring B)
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=False, pec1_run=False, ring_mode=a.RING_SPLIT_64, host_lane_sel=0):08x});
        for (i = 0; i < 8; i = i + 1)
            host_push_byte(tx_vec[i]);
        run_peers = 1;
        // Start PEC0 (UART TX) and PEC1 (UART RX) together; host reads lane 1
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=1):08x});
        start_sender = 1;  // RX sender starts only once PEC1 is running
        for (i = 0; i < 8; i = i + 1) begin
            host_pop_byte(got_b);
            if (got_b !== src_vec[i]) begin
                $display("FAIL: UART RX[%0d] got %02x exp %02x (sender {skew_pct:+.1f}%% baud)", i, got_b, src_vec[i]);
                $finish;
            end
        end
        wait (rx_sent && mon_n >= 8 && !mon_busy);
        for (i = 0; i < 8; i = i + 1) begin
            if (mon_got[i] !== tx_vec[i]) begin
                $display("FAIL: UART TX wire[%0d] got %02x exp %02x", i, mon_got[i], tx_vec[i]);
                $finish;
            end
        end
        if (edge_bad != 0 || edges == 0) begin
            $display("FAIL: UART TX %0d/%0d edges off the {UART_BIT_NS:.0f} ns grid (worst %0.3f ns)", edge_bad, edges, worst_ph);
            $finish;
        end
        $display("PASS: TX 8B @ 10 Mbaud ({bit_clks} clk/bit, %0d edges within %0.3f ns of 100 ns grid) + RX 8B from async sender @ {UART_BAUD * (1 + skew_pct / 100) / 1e6:.2f} Mbaud ({skew_pct:+.1f}%% baud, {sender_bit:.3f} ns/bit), 1 stop bit, 2-FF sync",
                 edges, worst_ph);
        $finish;
    end
"""
        ok, out = run_sv_test(f"uart_txrx_{int(skew_pct)}", body, watchdog_ns=200_000)
        if not ok:
            return False, f"UART (sender skew {skew_pct:+.1f}%) failed: {out}"
        details.append(out)
    return True, " | ".join(details)


def test_i2c_clock_stretch() -> Tuple[bool, str]:
    """Open-drain I2C at 400 kHz (Fm) and 1 MHz (Fm+) with a target that stretches SCL in real ns.

    The target reacts to SCL/SDA edges, stretches SCL low after the 4th data bit for a fixed
    time in ns, ACKs (or NACKs in the negative control), and checks UM10204 timing:
    tLOW, tHIGH, tHD;STA, tSU;STO, tSU;DAT minimums, SDA stable while SCL high,
    and the unstretched SCL period equal to 1/f_SCL.
    """
    details = []
    for scl_hz, stretch_ns, ack in ((400_000, 3000.0, True), (1_000_000, 1500.0, True), (400_000, 3000.0, False)):
        low, high = proto.i2c_timing_clks(scl_hz, F_CLK_MHZ)
        p = proto.i2c_controller_stretch(lane=0, sync_bypass=False, scl_low_clks=low, scl_high_clks=high)
        mins = proto.I2C_T_MIN_NS[scl_hz]
        period_ns = 1e9 / scl_hz
        tag = f"{scl_hz // 1000}kHz_{'ack' if ack else 'nack'}"
        exp_ack = 0 if ack else 1
        body = f"""
    reg [7:0] got_addr = 0;
    reg [7:0] host_ack = 8'hxx;
    reg started = 0, stopped = 0, stretched = 0, sda_glitch = 0;
    integer bit_i = 0, n_rise = 0;
    real t_scl_fall = 0, t_scl_rise = 0, t_sda_chg = 0, t_start = 0;
    real t_lo, t_hi, t_su_dat, min_lo = 1.0e9, min_hi = 1.0e9, max_hi = 0, min_su_dat = 1.0e9;
    real t_hd_sta = 0, t_su_sto = 0, t_stretch_lo = 0, rise_prev = 0, per, min_per = 1.0e9, max_per = 0;
    reg prev_rise_stretched = 0;
    wire scl = uio_in[0];
    wire sda = uio_in[1];

    // START / STOP / SDA-stability monitor
    always @(sda) begin
        if (scl === 1'b1 && sda === 1'b0 && !started) begin
            started = 1; t_start = $realtime;
        end else if (scl === 1'b1 && sda === 1'b1 && started && !stopped) begin
            if (bit_i >= 9) begin
                stopped = 1; t_su_sto = $realtime - t_scl_rise;
            end else sda_glitch = 1;
        end else if (scl === 1'b1 && started && !stopped) begin
            sda_glitch = 1;
        end
        t_sda_chg = $realtime;
    end

    // Target on SCL edges: sample data, stretch, ACK
    always @(posedge scl) begin
        if (started && !stopped) begin
            t_scl_rise = $realtime;
            t_lo = $realtime - t_scl_fall;
            if (bit_i == 4 && stretched && t_stretch_lo == 0) t_stretch_lo = t_lo;
            else if (t_lo < min_lo) min_lo = t_lo;
            t_su_dat = $realtime - t_sda_chg;
            if (t_su_dat < min_su_dat) min_su_dat = t_su_dat;
            if (n_rise > 0 && !(bit_i == 4 && stretched)) begin
                per = $realtime - rise_prev;
                if (!prev_rise_stretched) begin
                    if (per < min_per) min_per = per;
                    if (per > max_per) max_per = per;
                end
            end
            prev_rise_stretched = (bit_i == 4 && stretched);
            rise_prev = $realtime;
            n_rise = n_rise + 1;
            if (bit_i < 8) got_addr = {{got_addr[6:0], sda}};
            bit_i = bit_i + 1;
        end
    end
    always @(negedge scl) begin
        if (started && !stopped) begin
            if (n_rise == 0) t_hd_sta = $realtime - t_start;
            else begin
                t_hi = $realtime - t_scl_rise;
                if (t_hi < min_hi) min_hi = t_hi;
                if (t_hi > max_hi) max_hi = t_hi;
            end
            t_scl_fall = $realtime;
            if (bit_i == 4 && !stretched) begin
                // Clock stretch: hold SCL low for {stretch_ns:.0f} ns
                stretched = 1;
                ext_oe[0] = 1'b1; ext_drv[0] = 1'b0;
                #({stretch_ns:.1f});
                ext_oe[0] = 1'b0;
            end else if (bit_i == 8 && {int(ack)}) begin
                #20 ext_oe[1] = 1'b1; ext_drv[1] = 1'b0;   // ACK, tHD;DAT = 20 ns
            end else if (bit_i == 9) begin
                #20 ext_oe[1] = 1'b0;                       // release SDA after ACK clock
            end
        end
    end

    initial begin
        do_reset();
        pullup_mask = 8'b0000_0011; // open-drain pull-ups on SCL(0), SDA(1)
        {sv_cmd_lines(p.to_commands())}
        host_push_byte(8'hA6);
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        host_pop_byte(host_ack);
        #({4 * period_ns:.1f});
        if (!started || !stopped || !stretched || sda_glitch) begin
            $display("FAIL: I2C {tag} flags started=%0d stopped=%0d stretched=%0d sda_change_while_scl_high=%0d", started, stopped, stretched, sda_glitch);
            $finish;
        end
        // 8 data + 1 ACK clock + the SCL release that precedes STOP
        if (n_rise != 10) begin
            $display("FAIL: I2C {tag} saw %0d SCL rising edges, exp 10 (8 data + ACK + STOP)", n_rise);
            $finish;
        end
        if (got_addr !== 8'hA6) begin
            $display("FAIL: I2C {tag} byte got %02x exp A6", got_addr);
            $finish;
        end
        if (host_ack !== 8'h0{exp_ack}) begin
            $display("FAIL: I2C {tag} expected ACK bit={exp_ack}, host got %02x", host_ack);
            $finish;
        end
        if (t_stretch_lo < {stretch_ns:.1f} - 0.01) begin
            $display("FAIL: I2C {tag} stretched SCL low only %0.3f ns < {stretch_ns:.0f} ns", t_stretch_lo);
            $finish;
        end
        if (min_lo < {mins['low']} || min_hi < {mins['high']} || t_hd_sta < {mins['high']} || t_su_sto < {mins['high']} || min_su_dat < {mins['su_dat']}) begin
            $display("FAIL: I2C {tag} timing tLOW=%0.1f tHIGH=%0.1f tHD;STA=%0.1f tSU;STO=%0.1f tSU;DAT=%0.1f ns (mins {mins['low']}/{mins['high']}/{mins['high']}/{mins['high']}/{mins['su_dat']})",
                     min_lo, min_hi, t_hd_sta, t_su_sto, min_su_dat);
            $finish;
        end
        if (min_per < {period_ns:.3f} * 0.999 || max_per > {period_ns:.3f} * 1.001) begin
            $display("FAIL: I2C {tag} unstretched SCL period %0.3f..%0.3f ns, exp {period_ns:.1f} ns", min_per, max_per);
            $finish;
        end
        $display("PASS: I2C {tag}: A6 bit-exact, ACK=%0d, f_SCL=%0.2f kHz, tLOW=%0.1f tHIGH=%0.1f tHD;STA=%0.1f tSU;STO=%0.1f tSU;DAT=%0.1f ns, stretch held SCL low %0.1f ns",
                 host_ack[0], 1.0e6 / max_per, min_lo, min_hi, t_hd_sta, t_su_sto, min_su_dat, t_stretch_lo);
        $finish;
    end
"""
        ok, out = run_sv_test(f"i2c_{tag}", body, watchdog_ns=20 * period_ns + 50_000)
        if not ok:
            return False, f"I2C {tag} failed: {out}"
        details.append(out)
    return True, " | ".join(details)


# Real-world line rates checked by the USB/Ethernet tests.
USB_FS_BIT_NS = 1000.0 / 12.0       # USB 2.0 full speed: 12.000 Mbps (5 clks at 60 MHz)
USB_FS_JITTER_NS = 3.5              # USB 2.0 source jitter to next transition (TDJ1)
ETH_HALF_NS = 50.0                  # 10BASE-T: 10 Mbps Manchester, 50 ns half-bit (3 clks)
ETH_JITTER_NS = 5.0                 # per-edge jitter in the concurrent USB+ETH runs
ETH_LONG_JITTER_NS = 8.0            # per-edge jitter in the 512 B long-frame runs
# Measured decoder limit at 60 MHz (512 B frames, +-100 ppm, 4 phases): +-8 ns passes 12/12,
# +-10 ns fails 12/12. Recorded as a non-gated characterization below.
# Start phases of the asynchronous line drivers relative to the core clock (ns).
LINE_PHASES_NS = (0.0, 2.9, 6.1, 9.4, 13.7)


def _eth_usb_frames():
    # Valid USB DATA0 packet with 0xFF bytes (forces real K=6 bit stuffing) + CRC16
    usb_payload = bytes([0xFF, 0x3C, 0xA5, 0xFF])
    usb_crc = crc16_usb(usb_payload)
    usb_frame = bytes([0xC3]) + usb_payload + bytes([usb_crc & 0xFF, (usb_crc >> 8) & 0xFF])
    # 20-byte Ethernet frame body (MACs + type + payload) + IEEE CRC-32 FCS
    eth_body = bytes([0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE, 0x11, 0x22, 0x33, 0x44,
                      0x55, 0x66, 0x08, 0x00, 0x45, 0x99])
    return usb_frame, _eth_frame(eth_body)


def _eth_frame(body: bytes) -> bytes:
    fcs = crc32_ieee(body)
    return body + bytes([(fcs >> (8 * k)) & 0xFF for k in range(4)])


def _edge_times(n: int, unit_ns: float, phase_ns: float, ppm: float, jitter_ns: float, seed: int) -> List[float]:
    """End time of each symbol: ideal grid at (1+ppm) * unit plus bounded pseudo-random jitter."""
    import random
    rnd = random.Random(seed)
    u = unit_ns * (1.0 + ppm * 1e-6)
    return [phase_ns + (k + 1) * u + (rnd.uniform(-jitter_ns, jitter_ns) if jitter_ns else 0.0) for k in range(n)]


def _eth_rx_body(halfs: List[int], times: List[float], exp: bytes, half_clks: int, expect_crc_ok: bool,
                 tag: str) -> str:
    """PEC1-only 10BASE-T RX run with concurrent host drain (frames may exceed the 64 B ring)."""
    p = proto.ethernet_10baset_rx(half_bit_clks=half_clks, lane=1, sync_bypass=False)
    mem = "\n".join(f"        eth_halfs[{i}] = 1'b{h}; eth_t[{i}] = {t:.3f};" for i, (h, t) in enumerate(zip(halfs, times)))
    exp_sv = "\n".join(f"        eth_exp[{i}] = 8'h{b:02x};" for i, b in enumerate(exp))
    crc_exp = 1 if expect_crc_ok else 0
    return f"""
    reg eth_halfs [0:{len(halfs)-1}];
    real eth_t [0:{len(halfs)-1}];
    reg [7:0] eth_exp [0:{len(exp)-1}];
    reg [7:0] got;
    integer i, e_i;
    reg drive_links = 0, eth_done = 0;
    real t0;
    initial begin : eth_drv
        wait (drive_links);
        t0 = $realtime;
        for (e_i = 0; e_i < {len(halfs)}; e_i = e_i + 1) begin
            ext_drv[5:4] = {{1'b1, eth_halfs[e_i]}};
            #((t0 + eth_t[e_i]) - $realtime);
        end
        ext_drv[5:4] = 2'b00; // carrier drop = end of frame
        eth_done = 1;
    end
    initial begin
{mem}
{exp_sv}
        do_reset();
        ext_oe = 8'b0011_0000; ext_drv = 8'h00;
        {sv_cmd_lines(p.to_commands() + [a.status_sel_cmd(1)])}
        send_cmd(32'h{a.global_ctrl_cmd(pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=1):08x});
        repeat (4) @(posedge clk);
        drive_links = 1;
        for (i = 0; i < {len(exp)}; i = i + 1) begin
            host_pop_byte(got);
            if (got !== eth_exp[i]) begin
                $display("FAIL: {tag} byte[%0d] got %02x exp %02x", i, got, eth_exp[i]);
                $finish;
            end
        end
        wait (eth_done);
        #(20 * CLK_PERIOD_NS);
        if (stat1 !== 1'b{crc_exp}) begin
            $display("FAIL: {tag} crc_ok=%0d exp {crc_exp}", stat1);
            $finish;
        end
        repeat (8) @(posedge clk);
        if (host_rx_val !== 1'b0) begin
            $display("FAIL: {tag} ring holds bytes beyond the %0d-byte frame", {len(exp)});
            $finish;
        end
        $display("PASS: {tag} {len(exp)}B bit-exact, crc_ok={crc_exp}");
        $finish;
    end
"""


def _manchester_rx(body: bytes, half_ns: float, half_clks: int, phase: float, ppm: float, jitter: float,
                   seed: int, tag: str, corrupt_byte: Optional[int] = None) -> Tuple[bool, str]:
    frame = bytearray(_eth_frame(body))
    if corrupt_byte is not None:
        frame[corrupt_byte] ^= 0x04
    halfs = encode_eth_manchester_halfbits(bytes(frame))
    times = _edge_times(len(halfs), half_ns, phase, ppm, jitter, seed)
    sv = _eth_rx_body(halfs, times, bytes(frame), half_clks, corrupt_byte is None, tag)
    return run_sv_test(tag, sv, watchdog_ns=times[-1] + 100_000, timeout_s=120)


def test_ethernet_and_usb_concurrent() -> Tuple[bool, str]:
    """USB FS 12 Mbps (PEC0) + 10BASE-T 10 Mbps Ethernet (PEC1), concurrently, at 60 MHz.

    USB: NRZI + K=6 unstuff + CRC16 at the real 12.000 Mbps (5 clks/bit), +-3.5 ns jitter.
    Ethernet: preamble/SFD/CRC-32 at the real 10 Mbps (50 ns half-bit = 3 clks) using the
    edge-timed REFLEX decoder in firmware/wf_protocols.py. Both drivers are asynchronous
    and timed in real ns; both 2-FF synchronizers are ON.
    Gated checks:
      1. 5 start-phase sets, USB + ETH at the same time, both CRC_OK and bytes exact.
      2. 512 B frames at -100/0/+100 ppm (802.3 TX tolerance) x 2 phases with +-8 ns jitter,
         drained live by the host (phase drift sweeps every sampling alignment).
      3. Negative control: 1-bit-flipped frame is received bit-exact but CRC_OK=0.
    Not gated (characterization): the jitter level where the decoder breaks.
    """
    usb_frame, eth_frame = _eth_usb_frames()
    usb_syms = encode_usb_nrzi_symbols(usb_frame, full_speed=True)
    eth_halfs = encode_eth_manchester_halfbits(eth_frame)

    usb_bit_clks = exact_clks(USB_FS_BIT_NS)      # 5 clks at 60 MHz
    eth_half_clks = exact_clks(ETH_HALF_NS)       # 3 clks at 60 MHz
    p_usb = proto.usb_nrzi_rx(bit_clks=usb_bit_clks, full_speed=True, lane=0, sync_bypass=False)
    p_eth = proto.ethernet_10baset_rx(half_bit_clks=eth_half_clks, lane=1, sync_bypass=False)

    usb_exp = "\n".join(f"        usb_exp[{i}] = 8'h{b:02x};" for i, b in enumerate(usb_frame))
    eth_exp = "\n".join(f"        eth_exp[{i}] = 8'h{b:02x};" for i, b in enumerate(eth_frame))

    def body(usb_phase: float, eth_phase: float, seed: int) -> str:
        u_t = _edge_times(len(usb_syms), USB_FS_BIT_NS, usb_phase, 0.0, USB_FS_JITTER_NS, seed)
        e_t = _edge_times(len(eth_halfs), ETH_HALF_NS, eth_phase, 0.0, ETH_JITTER_NS, seed + 100)
        usb_mem = "\n".join(f"        usb_syms[{i}] = 2'd{v}; usb_t[{i}] = {t:.3f};" for i, (v, t) in enumerate(zip(usb_syms, u_t)))
        eth_mem = "\n".join(f"        eth_halfs[{i}] = 1'b{h}; eth_t[{i}] = {t:.3f};" for i, (h, t) in enumerate(zip(eth_halfs, e_t)))
        return f"""
    reg [1:0] usb_syms  [0:{len(usb_syms)-1}];
    real      usb_t     [0:{len(usb_syms)-1}];
    reg       eth_halfs [0:{len(eth_halfs)-1}];
    real      eth_t     [0:{len(eth_halfs)-1}];
    reg [7:0] usb_exp   [0:{len(usb_frame)-1}];
    reg [7:0] eth_exp   [0:{len(eth_frame)-1}];
    reg [7:0] got;
    integer i, u_i, e_i;
    reg drive_links = 0, usb_done = 0, eth_done = 0;
    real usb_t0, eth_t0;

    // Asynchronous USB FS driver on uio[1:0] = {{D-, D+}}: 83.333 ns/bit (12 Mbps) + jitter
    initial begin : usb_drv
        wait (drive_links);
        usb_t0 = $realtime;
        for (u_i = 0; u_i < {len(usb_syms)}; u_i = u_i + 1) begin
            ext_drv[1:0] = usb_syms[u_i];
            #((usb_t0 + usb_t[u_i]) - $realtime);
        end
        ext_drv[1:0] = 2'b01; // J idle
        usb_done = 1;
    end
    // Asynchronous 10BASE-T driver: uio[4] = Manchester data, uio[5] = carrier, 50 ns half-bits + jitter
    initial begin : eth_drv
        wait (drive_links);
        eth_t0 = $realtime;
        for (e_i = 0; e_i < {len(eth_halfs)}; e_i = e_i + 1) begin
            ext_drv[5:4] = {{1'b1, eth_halfs[e_i]}};
            #((eth_t0 + eth_t[e_i]) - $realtime);
        end
        ext_drv[5:4] = 2'b00; // carrier drop = end of frame
        eth_done = 1;
    end

    initial begin
{usb_mem}
{eth_mem}
{usb_exp}
{eth_exp}
        do_reset();
        ext_oe = 8'b0011_0011;
        ext_drv = 8'b0000_0001; // USB idle J (01), ETH carrier=0
        {sv_cmd_lines(p_usb.to_commands() + p_eth.to_commands() + [a.status_sel_cmd(1)])}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=0):08x});
        repeat (4) @(posedge clk);
        drive_links = 1;
        wait (usb_done && eth_done);
        #(20 * CLK_PERIOD_NS);
        // status_sel=1 -> stat0=PEC0 (USB) CRC_OK, stat1=PEC1 (ETH) CRC_OK
        if (!stat0 || !stat1) begin
            $display("FAIL: phases usb={usb_phase} eth={eth_phase} ns: usb_crc_ok=%0d eth_crc_ok=%0d", stat0, stat1);
            $finish;
        end
        for (i = 0; i < {len(usb_frame)}; i = i + 1) begin
            host_pop_byte(got);
            if (got !== usb_exp[i]) begin
                $display("FAIL: USB byte[%0d] got %02x exp %02x (phase {usb_phase} ns)", i, got, usb_exp[i]);
                $finish;
            end
        end
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_SPLIT_64, host_lane_sel=1):08x});
        for (i = 0; i < {len(eth_frame)}; i = i + 1) begin
            host_pop_byte(got);
            if (got !== eth_exp[i]) begin
                $display("FAIL: ETH byte[%0d] got %02x exp %02x (phase {eth_phase} ns)", i, got, eth_exp[i]);
                $finish;
            end
        end
        repeat (8) @(posedge clk);
        if (host_rx_val !== 1'b0) begin
            $display("FAIL: ETH ring holds extra bytes beyond the %0d-byte frame", {len(eth_frame)});
            $finish;
        end
        $display("PASS: phases usb={usb_phase}/eth={eth_phase} ns: USB 12 Mbps {len(usb_frame)}B CRC16 ok + 10BASE-T 10 Mbps {len(eth_frame)}B CRC32 ok");
        $finish;
    end
"""

    n = len(LINE_PHASES_NS)
    n_conc = 0
    for k, ph in enumerate(LINE_PHASES_NS):
        eth_ph = LINE_PHASES_NS[(k + 2) % n]
        frame_ns = max(len(usb_syms) * USB_FS_BIT_NS, len(eth_halfs) * ETH_HALF_NS) + ph + eth_ph
        ok, out = run_sv_test(f"usb_eth_ph{k}", body(ph, eth_ph, 7 + k), watchdog_ns=frame_ns + 200_000)
        if not ok:
            return False, f"USB 12 Mbps + 10BASE-T 10 Mbps (phase set {k}) failed: {out}"
        n_conc += 1

    # Long frames: 512 B payload, +-100 ppm (802.3 TX tolerance), +-8 ns jitter.
    import random
    rnd = random.Random(2024)
    long_body = bytes(rnd.randrange(256) for _ in range(512))
    n_long = 0
    for ppm in (-100.0, 0.0, 100.0):
        for ph in (0.0, 8.3):
            tag = f"eth10_{int(ppm):+d}ppm_ph{ph}"
            ok, out = _manchester_rx(long_body, ETH_HALF_NS, eth_half_clks, ph, ppm, ETH_LONG_JITTER_NS,
                                     int(ppm) + int(ph * 10), tag)
            if not ok:
                return False, f"10BASE-T 512B {ppm:+.0f} ppm phase {ph} ns jitter +-{ETH_LONG_JITTER_NS} ns failed: {out}"
            n_long += 1

    # Negative control: flip 1 bit in the payload; frame still decodes, CRC_OK must stay 0.
    ok_neg, out_neg = _manchester_rx(eth_frame[:-4], ETH_HALF_NS, eth_half_clks, LINE_PHASES_NS[1], 0.0,
                                     ETH_JITTER_NS, 99, "eth10_neg_crc", corrupt_byte=5)
    if not ok_neg:
        return False, f"Negative CRC control failed: {out_neg}"

    # Characterization (not gated): where the 3-clk/half-bit decoder runs out of margin.
    char = []
    for jit in (10.0, 12.0):
        passed = 0
        for ph in (0.0, 8.3):
            ok_c, _ = _manchester_rx(long_body[:128], ETH_HALF_NS, eth_half_clks, ph, 0.0, jit, int(ph * 10) + 3, "eth10_char")
            passed += int(ok_c)
        char.append(f"+-{jit:.0f} ns: {passed}/2")
    char_txt = "CHARACTERIZATION (not gated) 10BASE-T 128B jitter limit at 60 MHz: " + ", ".join(char)

    return True, (f"PASS: USB FS 12.000 Mbps (5 clk/bit, +-{USB_FS_JITTER_NS} ns jitter) + 10BASE-T 10 Mbps "
                  f"(3 clk/half-bit, +-{ETH_JITTER_NS} ns jitter) concurrent: {n_conc}/{n} phase sets | "
                  f"PASS: 10BASE-T 512B frames at -100/0/+100 ppm x 2 phases, +-{ETH_LONG_JITTER_NS} ns jitter: {n_long}/6 | "
                  f"{out_neg.splitlines()[-1]} (negative control) | {char_txt}")


def test_zero_copy_bridge() -> Tuple[bool, str]:
    """Zero-copy bridge: 10 Mbaud UART RX (PEC0) -> ownership ring -> 30 MHz SPI TX (PEC1), no host bytes.

    An asynchronous ns-timed sender streams 8 back-to-back 8N1 frames (1 stop bit) into
    uio[1]; an SCLK-edge-driven SPI target on uio[4]/uio[5] checks bytes and SCLK period.
    """
    bit_clks = exact_clks(UART_BIT_NS)
    p0, p1 = proto.bridge_uart_to_spi(uart_bit_clks=bit_clks, rx_sync_bypass=False)
    payload = [0x4A, 0x4F, 0x53, 0x48, 0x55, 0x41, 0xA5, 0x3C]
    p_init = "\n".join(f"        src_vec[{i}] = 8'h{b:02x};" for i, b in enumerate(payload))
    body = f"""
    reg [7:0] src_vec [0:7];
    reg [7:0] spi_got [0:7];
    integer i, sb = 0, sbit = 7, n_short = 0;
    reg [7:0] sh = 0;
    real t_prev_rise = 0, dt, dt_min = 1.0e9;
    reg start_sender = 0, mon_en = 0;
{_uart_sender_sv(1, 8, UART_BIT_NS, 5.3, "start_sender", "uart_sent")}
    // Independent SPI mode-0 target on PEC1 pins uio[4]=SCLK, uio[5]=MOSI (samples on SCLK rise)
    always @(posedge uio_in[4]) begin
        if (mon_en) begin
            if (sbit != 7) begin
                dt = $realtime - t_prev_rise;
                if (dt < dt_min) dt_min = dt;
            end
            t_prev_rise = $realtime;
            sh = {{sh[6:0], uio_in[5]}};
            if (sbit == 0) begin
                if (sb < 8) spi_got[sb] = sh;
                sb = sb + 1;
                sbit = 7;
            end else sbit = sbit - 1;
        end
    end

    initial begin
{p_init}
        do_reset();
        ext_oe[1]  = 1'b1;
        ext_drv[1] = 1'b1; // UART idle high on uio[1]
        {sv_cmd_lines(p0.to_commands() + p1.to_commands())}
        mon_en = 1;
        // RING_BRIDGE_0TO1: the host sends zero bytes
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, pec1_run=True, ring_mode=a.RING_BRIDGE_0TO1):08x});
        repeat (10) @(posedge clk);
        start_sender = 1;
        wait (uart_sent);
        #(2000);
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
        if (dt_min < 2.0 * CLK_PERIOD_NS - 0.01) begin
            $display("FAIL: Bridge SPI SCLK period %0.3f ns < f_clk/2", dt_min);
            $finish;
        end
        $display("PASS: Zero-copy bridge: 8B 10 Mbaud UART (async sender, 1 stop bit, 2-FF sync) -> SPI @ %0.3f MHz SCLK, 0 host bytes",
                 1000.0 / dt_min);
        $finish;
    end
"""
    return run_sv_test("zero_copy_bridge", body, watchdog_ns=50_000)


def test_quadrature_1_per_clk() -> Tuple[bool, str]:
    """Stateful quadrature decoding at 1 {A,B} pair per core clock = 60 M pairs/s at 60 MHz.

    The encoder model changes A/B on every negedge (synchronous source, sync_bypass=1).
    """
    p = proto.quadrature_decoder(lane=0, sync_bypass=True)
    # 16 legal steps (8 forward -> 0xFF, 8 reverse -> 0x00) with idle + an illegal double edge.
    # Forward Gray: 0->1->3->2->0->1->3->2->0 (8 steps = 11111111 = 0xFF)
    # Idle (0->0) and illegal (0->3) must emit nothing.
    # Reverse from 3: 3->1->0->2->3->1->0->2->3 (8 steps = 00000000 = 0x00)
    seq = [1, 3, 2, 0, 1, 3, 2, 0, 0, 3, 1, 0, 2, 3, 1, 0, 2, 3]
    seq_sv = "\n".join(f"        @(negedge clk); ext_drv[1:0] = 2'd{s};" for s in seq)
    body = f"""
    reg [7:0] b0, b1;
    real t_first, t_last;
    initial begin
        do_reset();
        ext_oe[1:0] = 2'b11; ext_drv[1:0] = 2'd0;
        {sv_cmd_lines(p.to_commands())}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        // 18 back-to-back symbol pairs, one per core clock
        @(negedge clk); t_first = $realtime; ext_drv[1:0] = 2'd0;
{seq_sv}
        t_last = $realtime;
        @(negedge clk); ext_drv[1:0] = 2'd3; // hold
        host_pop_byte(b0);
        host_pop_byte(b1);
        if (b0 !== 8'hFF || b1 !== 8'h00) begin
            $display("FAIL: Quadrature got %02x, %02x exp FF, 00", b0, b1);
            $finish;
        end
        repeat (8) @(posedge clk);
        if (host_rx_val !== 1'b0) begin
            $display("FAIL: Quadrature emitted bits for idle/illegal steps (extra ring byte)");
            $finish;
        end
        $display("PASS: Stateful quadrature: 18 pairs in %0.3f ns = %0.2f M pairs/s (1 pair/clk), 16 legal steps decoded, idle + illegal jump filtered",
                 t_last - t_first, 18.0 * 1000.0 / (t_last - t_first));
        $finish;
    end
"""
    return run_sv_test("quadrature", body, watchdog_ns=200_000)


def test_trigger_and_hard_stop() -> Tuple[bool, str]:
    """Trigger latency vs. the 60 MHz period, swept over 16 arrival phases, plus async hard_stop.

    Expected latency for an input that rises `ph` ns after a clock posedge (T = period):
      TRIG_SYNC_FAST (1 posedge FF):           T - ph            -> bound <= 1 T
      TRIG_DUAL_EDGE (negedge FF -> posedge):  T - ph (ph < T/2), 2T - ph (ph >= T/2) -> <= 1.5 T
      TRIG_ASYNC_2FF (2 posedge FFs):          2T - ph           -> bound <= 2 T
    Every measured latency must equal the expected value within 10 ps.
    """
    p = proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True)
    n_ph = 16
    modes = ((a.TRIG_SYNC_FAST, "sync", 0), (a.TRIG_DUAL_EDGE, "dual", 1), (a.TRIG_ASYNC_2FF, "2ff", 2))
    blocks = []
    for code, name, kind in modes:
        blocks.append(f"""
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, trig_mode=code):08x});
        lat_max = 0.0; lat_min = 1.0e9;
        for (k = 0; k < {n_ph}; k = k + 1) begin
            ext_drv[3] = 1'b0;
            repeat (4) @(posedge clk);
            ph = (k + 0.37) * CLK_PERIOD_NS / {n_ph}.0;
            #(ph);
            ext_drv[3] = 1'b1; t0 = $realtime;
            @(posedge uio_out[4]);
            lat = $realtime - t0;
            if ({kind} == 0) lat_exp = CLK_PERIOD_NS - ph;
            else if ({kind} == 1) lat_exp = (ph < CLK_HALF_NS) ? (CLK_PERIOD_NS - ph) : (2.0 * CLK_PERIOD_NS - ph);
            else lat_exp = 2.0 * CLK_PERIOD_NS - ph;
            if (lat < lat_exp - 0.01 || lat > lat_exp + 0.01) begin
                $display("FAIL: {name} trigger phase %0.3f ns: latency %0.3f ns, exp %0.3f ns", ph, lat, lat_exp);
                $finish;
            end
            if (lat > lat_max) lat_max = lat;
            if (lat < lat_min) lat_min = lat;
        end
        if (lat_max > {[1.0, 1.5, 2.0][kind]} * CLK_PERIOD_NS + 0.01) begin
            $display("FAIL: {name} trigger worst latency %0.3f ns > {[1.0, 1.5, 2.0][kind]} T", lat_max);
            $finish;
        end
        max_{name} = lat_max; min_{name} = lat_min;
""")
    body = f"""
    integer k;
    real t0, ph, lat, lat_exp, lat_min, lat_max;
    real max_sync, min_sync, max_dual, min_dual, max_2ff, min_2ff;
    initial begin
        do_reset();
        {sv_cmd_lines(p.to_commands())}
        ext_oe[3] = 1'b1; ext_drv[3] = 1'b0;
{''.join(blocks)}
        if (!(max_dual < max_2ff)) begin
            $display("FAIL: dual-edge worst latency %0.3f ns not better than 2-FF %0.3f ns", max_dual, max_2ff);
            $finish;
        end
        // Async hard_stop (ui_in[7]) must tri-state ALL uio_oe combinationally
        #1 ui_in[7] = 1'b1;
        #1;
        if (uio_oe !== 8'h00 || uio_out !== 8'h00) begin
            $display("FAIL: hard_stop did not immediately tri-state! oe=%02x out=%02x", uio_oe, uio_out);
            $finish;
        end
        $display("PASS: Trigger latency over {n_ph} phases @ T=%0.3f ns: sync %0.2f..%0.2f ns (<=1T), dual-edge %0.2f..%0.2f ns (<=1.5T), 2-FF %0.2f..%0.2f ns (<=2T), all exact; hard_stop tri-states within 1 ns",
                 CLK_PERIOD_NS, min_sync, max_sync, min_dual, max_dual, min_2ff, max_2ff);
        $finish;
    end
"""
    return run_sv_test("trig_stop", body, watchdog_ns=200_000)


SENT_TICK_NS = 3000.0                  # SAE J2716 standard 3 us clock tick


def test_sent_post_freeze() -> Tuple[bool, str]:
    """Post-freeze protocol: SAE J2716 SENT TX with the standard 3 us tick (180 clks at 60 MHz).

    An edge-driven monitor timestamps every falling edge in ns. The sync pulse must be
    exactly 56 ticks, each nibble exactly 12 + value ticks, each low pulse exactly 5 ticks.
    """
    tick_clks = exact_clks(SENT_TICK_NS)
    p = proto.sent_tx_post_freeze(tick_clks=tick_clks, lane=0)
    nibbles = [0, 5, 12, 15, 3, 9]
    pushes = "\n".join(f"        host_push_byte(8'd{n});" for n in nibbles)
    exp_sv = "\n".join(f"        exp_nibs[{i}] = {n};" for i, n in enumerate(nibbles))
    total_ticks = 56 + sum(12 + n for n in nibbles) + 5
    body = f"""
    integer exp_nibs [0:5];
    integer got_nibs [0:5];
    integer i, edge_cnt = 0, bad_low = 0;
    real t_fall [0:15];
    real t_rise, tick, per, ticks_f, err, worst = 0.0, low_w;
    reg mon_en = 0;

    always @(negedge uio_in[0]) begin
        if (mon_en) begin
            if (edge_cnt < 16) t_fall[edge_cnt] = $realtime;
            edge_cnt = edge_cnt + 1;
        end
    end
    always @(posedge uio_in[0]) begin
        if (mon_en && edge_cnt > 0) begin
            low_w = $realtime - t_fall[edge_cnt - 1];
            if (low_w < 5.0 * tick - 0.01 || low_w > 5.0 * tick + 0.01) bad_low = bad_low + 1;
        end
    end

    initial begin
{exp_sv}
        tick = {tick_clks} * CLK_PERIOD_NS;   // tick as generated by the real core clock
        do_reset();
        pullup_mask = 8'b0000_0001; // idle pull-up on SENT wire before lane runs
        {sv_cmd_lines(p.to_commands())}
{pushes}
        mon_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        #({(total_ticks + 20) * SENT_TICK_NS:.1f});
        if (edge_cnt != 8) begin
            $display("FAIL: SENT saw %0d falling edges, exp 8 (sync + 6 nibbles + end)", edge_cnt);
            $finish;
        end
        if (bad_low != 0) begin
            $display("FAIL: SENT %0d low pulses not exactly 5 ticks", bad_low);
            $finish;
        end
        per = t_fall[1] - t_fall[0];
        if (per < 56.0 * tick - 0.01 || per > 56.0 * tick + 0.01) begin
            $display("FAIL: SENT sync pulse %0.3f ns = %0.4f ticks (exp 56)", per, per / tick);
            $finish;
        end
        for (i = 0; i < 6; i = i + 1) begin
            per = t_fall[i + 2] - t_fall[i + 1];
            ticks_f = per / tick;
            got_nibs[i] = $rtoi(ticks_f + 0.5) - 12;
            err = (ticks_f - (12 + exp_nibs[i])) * tick;
            if (err < 0) err = -err;
            if (err > worst) worst = err;
            if (got_nibs[i] !== exp_nibs[i] || err > 0.01) begin
                $display("FAIL: SENT nib[%0d] period %0.3f ns = %0.4f ticks -> %0d, exp %0d", i, per, ticks_f, got_nibs[i], exp_nibs[i]);
                $finish;
            end
        end
        $display("PASS: Post-freeze SAE J2716 SENT, tick %0.3f ns ({tick_clks} clks): sync=56 ticks + 6 nibbles exact (worst %0.3f ns), 5-tick lows exact",
                 tick, worst);
        $finish;
    end
"""
    return run_sv_test("sent_post_freeze", body, watchdog_ns=(total_ticks + 60) * SENT_TICK_NS)


def crc15_can(bits: List[int]) -> int:
    crc = 0
    for b in bits:
        fb = ((crc >> 14) & 1) ^ b
        crc = ((crc << 1) & 0x7FFF) ^ (0x4599 if fb else 0)
    return crc


def test_spi_dup_delay_high_latency() -> Tuple[bool, str]:
    """cfg_dup_delay=1 lets 30 MHz SPI (f_clk/2 at 60 MHz) survive a 20 ns pad+target round trip.

    The SCLK half period is one core period (16.67 ns) < 20 ns, so with dup_delay=0 the
    controller samples MISO before it settles. The negative control must read all 16 bytes
    and report mismatches (not time out); the positive run must be 16/16 exact.
    """
    tx_bytes = [(i * 41 + 0x1D) & 0xFF for i in range(16)]
    rx_bytes = [(i * 67 + 0xA3) & 0xFF for i in range(16)]
    tx_init = "\n".join(
        f"        tx_vec[{i}] = 8'h{b:02x}; rx_vec[{i}] = 8'h{r:02x};"
        for i, (b, r) in enumerate(zip(tx_bytes, rx_bytes))
    )
    rt_ns = 20.0

    def make_body(dup_delay: bool) -> str:
        p = proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True, dup_delay=dup_delay)
        return f"""
    reg [7:0] tx_vec [0:15];
    reg [7:0] rx_vec [0:15];
    reg [7:0] got_host;
    integer i, mism = 0, peer_byte = 0, peer_bit = 7;
    reg peer_en = 0;

    // High-latency SPI target + pad round trip = {rt_ns:.0f} ns (> {1000.0 / F_CLK_MHZ:.3f} ns core period)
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
                ext_drv[2] <= #({rt_ns:.1f}) rx_vec[peer_byte][peer_bit];
            end
        end
    end

    initial begin
{tx_init}
        do_reset();
        {sv_cmd_lines(p.to_commands())}
        for (i = 0; i < 16; i = i + 1) host_push_byte(tx_vec[i]);
        peer_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        for (i = 0; i < 16; i = i + 1) begin
            host_pop_byte(got_host);
            if (got_host !== rx_vec[i]) mism = mism + 1;
        end
        if (mism == 0) $display("PASS: dup_delay={int(dup_delay)} 16/16 exact @ %0.3f MHz SCLK + {rt_ns:.0f} ns RT", 500.0 / CLK_PERIOD_NS);
        else           $display("FAIL: dup_delay={int(dup_delay)} mismatches=%0d/16 @ {rt_ns:.0f} ns RT", mism);
        $finish;
    end
"""

    ok_neg, out_neg = run_sv_test("spi_rt_neg", make_body(False), watchdog_ns=200_000)
    ok_pos, out_pos = run_sv_test("spi_rt_pos", make_body(True), watchdog_ns=200_000)
    # The negative control must fail by data mismatch (all 16 bytes read), not by timeout/compile error.
    neg_is_mismatch = (not ok_neg) and ("FAIL: dup_delay=0 mismatches=" in out_neg) and ("timeout" not in out_neg)
    ok = neg_is_mismatch and ok_pos
    first = lambda o: o.splitlines()[0] if o else "no output"
    return ok, f"without_delay=({first(out_neg)}) | with_delay=({first(out_pos)})"


def test_slow_host_rp2350_mode() -> Tuple[bool, str]:
    """slow_host_mode=1: an asynchronous slow host (150 ns strobes, ns-timed, not clock aligned)
    loads firmware and streams 8 B of 30 MHz SPI through the 2-FF host input bank."""
    p = proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True)
    tx_bytes = [0xDE, 0xAD, 0xBE, 0xEF, 0x12, 0x34, 0x56, 0x78]
    rx_bytes = [0xCA, 0xFE, 0xBA, 0xBE, 0x87, 0x65, 0x43, 0x21]
    tx_init = "\n".join(
        f"        tx_vec[{i}] = 8'h{b:02x}; rx_vec[{i}] = 8'h{r:02x};"
        for i, (b, r) in enumerate(zip(tx_bytes, rx_bytes))
    )
    slow_cmds = "\n".join(f"        send_cmd_slow(32'h{c:08x});" for c in p.to_commands())
    # Host timing in ns (about 9 core clocks of strobe high at 60 MHz), deliberately not
    # a multiple of the core period so host edges land at every clock phase.
    t_setup, t_high, t_low, t_poll = 71.3, 151.7, 68.9, 7.3
    body = f"""
    reg [7:0] tx_vec [0:7];
    reg [7:0] rx_vec [0:7];
    reg [7:0] got_b;
    integer i, peer_byte = 0, peer_bit = 7;
    reg peer_en = 0;

    // Slow RP2350-style host: every strobe/commit is held high for {t_high} ns, asynchronously
    task automatic send_cmd_slow(input [31:0] w);
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                ui_in = {{2'b01, 2'b00, w[k*4 +: 4]}}; #({t_setup});
                ui_in = {{2'b01, 2'b01, w[k*4 +: 4]}}; #({t_high});
                ui_in = {{2'b01, 2'b00, w[k*4 +: 4]}}; #({t_low});
            end
            ui_in = 8'b0110_0000; #({t_high}); // commit
            ui_in = 8'b0100_0000; #({t_low});
            ui_in = 8'd0;         #({t_low});
        end
    endtask

    task automatic wait_flag(input integer which);  // 0 = tx_rdy, 1 = rx_val
        integer g;
        begin
            g = 0;
            while (((which == 0) ? !host_tx_rdy : !host_rx_val) && g < 100000) begin #({t_poll}); g = g + 1; end
            if (g >= 100000) begin
                $display("FAIL: slow host timeout waiting for %s", which ? "host_rx_val" : "host_tx_rdy");
                $finish;
            end
        end
    endtask

    task automatic push_byte_slow(input [7:0] b);
        begin
            wait_flag(0);
            ui_in = {{4'b0000, b[7:4]}}; #({t_setup});
            ui_in = {{4'b0001, b[7:4]}}; #({t_high});
            ui_in = {{4'b0000, b[7:4]}}; #({t_low});
            wait_flag(0);
            ui_in = {{4'b0000, b[3:0]}}; #({t_setup});
            ui_in = {{4'b0001, b[3:0]}}; #({t_high});
            ui_in = 8'd0;                #({t_low});
        end
    endtask

    task automatic pop_byte_slow(output [7:0] b);
        begin
            wait_flag(1);
            b[7:4] = host_rx_nib;
            ui_in = 8'b0010_0000; #({t_high});
            ui_in = 8'd0;         #({t_low});
            wait_flag(1);
            b[3:0] = host_rx_nib;
            ui_in = 8'b0010_0000; #({t_high});
            ui_in = 8'd0;         #({t_low});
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
        // Step 1: one fast command enables slow_host_mode=1
        send_cmd(32'h{a.status_sel_cmd(0, slow_host=True):08x});
        repeat (5) @(posedge clk);
        #3.1;  // host runs off its own clock from here on
        // Step 2: load the SPI firmware and stream 8 bytes with slow asynchronous strobes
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
        if (peer_byte != 8) begin
            $display("FAIL: slow_host SPI target saw %0d bytes, exp 8", peer_byte);
            $finish;
        end
        $display("PASS: slow_host_mode=1: async host ({t_high} ns strobes, {t_low} ns gaps, unaligned) loaded FW + streamed 8/8B 30 MHz SPI exact");
        $finish;
    end
"""
    return run_sv_test("slow_host", body, watchdog_ns=2_000_000)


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
        // Baseline: flags must read 00 before the program runs (else the check below proves nothing)
        send_cmd(32'h{a.status_sel_cmd(5):08x});
        repeat (2) @(posedge clk);
        if ({{stat1, stat0}} !== 2'b00) begin
            $display("FAIL: sticky flags already set before run: %b", {{stat1, stat0}});
            $finish;
        end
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
    return run_sv_test("sticky_telemetry", body, watchdog_ns=200_000)


def test_usb_fs_unlocked_60mhz_ppm() -> Tuple[bool, str]:
    """12.000 Mbps USB FS RX at the 60 MHz core: -2500/0/+2500 ppm line rate x 11 start phases, 2-FF sync ON."""
    payload = bytes([0xFF, 0x3C, 0xA5, 0xFF])
    crc = crc16_usb(payload)
    frame = bytes([0xC3]) + payload + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    syms = encode_usb_nrzi_symbols(frame, full_speed=True)
    p = proto.usb_nrzi_rx(bit_clks=exact_clks(USB_FS_BIT_NS), full_speed=True, lane=0, sync_bypass=False)
    sym_sv = "\n".join(f"        usb_syms[{i}] = 2'd{s};" for i, s in enumerate(syms))
    exp_sv = "\n".join(f"        exp_b[{i}] = 8'h{b:02x};" for i, b in enumerate(frame))
    # USB 2.0 full-speed data rate tolerance is +-0.25 % (2500 ppm).
    bit_ns = [USB_FS_BIT_NS / (1.0 + ppm * 1e-6) for ppm in (-2500, 0, 2500)]
    n_ph = 11
    body = f"""
    reg [1:0] usb_syms [0:{len(syms)-1}];
    reg [7:0] exp_b    [0:{len(frame)-1}];
    real bit_tab [0:2];
    integer ppm_idx, ph, i, s_i, passed = 0, total = 0;
    real bit_ns, t0;
    reg [7:0] got;

    initial begin
{sym_sv}
{exp_sv}
        bit_tab[0] = {bit_ns[0]:.6f}; bit_tab[1] = {bit_ns[1]:.6f}; bit_tab[2] = {bit_ns[2]:.6f};
        for (ppm_idx = 0; ppm_idx < 3; ppm_idx = ppm_idx + 1) begin
            bit_ns = bit_tab[ppm_idx];
            for (ph = 0; ph < {n_ph}; ph = ph + 1) begin
                total = total + 1;
                do_reset();
                ext_oe = 8'h03; ext_drv = 8'h01;  // J idle
                {sv_cmd_lines(p.to_commands() + [a.status_sel_cmd(1)])}
                send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
                repeat (6) @(posedge clk);
                #(ph * CLK_PERIOD_NS / {n_ph}.0); // sweep the whole core clock phase
                t0 = $realtime;
                for (s_i = 0; s_i < {len(syms)}; s_i = s_i + 1) begin
                    ext_drv[1:0] = usb_syms[s_i];
                    #((t0 + (s_i + 1) * bit_ns) - $realtime);
                end
                ext_drv[1:0] = 2'b01;
                repeat (25) @(posedge clk);
                if (stat0 !== 1'b1) begin
                    $display("FAIL: USB FS bit=%0.3f ns ph=%0d crc_ok=0", bit_ns, ph);
                    $finish;
                end
                for (i = 0; i < {len(frame)}; i = i + 1) begin
                    host_pop_byte(got);
                    if (got !== exp_b[i]) begin
                        $display("FAIL: USB FS bit=%0.3f ns ph=%0d byte[%0d]=%02x exp=%02x", bit_ns, ph, i, got, exp_b[i]);
                        $finish;
                    end
                end
                passed = passed + 1;
            end
        end
        if (total != {3 * n_ph}) begin
            $display("FAIL: USB FS ran %0d cases, exp {3 * n_ph}", total);
            $finish;
        end
        $display("PASS: Unlocked 12.000 Mbps USB FS @ 60 MHz (5 clk/bit; -2500/0/+2500 ppm x {n_ph} phases, 2-FF syncs ON): %0d/%0d bit-exact, CRC16 ok", passed, total);
        $finish;
    end
"""
    return run_sv_test("usb_ppm", body, watchdog_ns=5_000_000, timeout_s=120)


CAN_BITRATE = 1_000_000                # classical CAN maximum, 60 clks/bit at 60 MHz
CAN_BIT_NS = 1e9 / CAN_BITRATE


def test_can_iso11898_tx() -> Tuple[bool, str]:
    """ISO 11898 CAN 2.0A at 1 Mbps: K=5 bit stuffing (stuff bit counts as run=1) + CRC-15.

    The wire is sampled at real-time bit centres (1000 ns grid) and every edge must land on
    the 60-clock bit grid.
    """
    bit_clks = exact_clks(CAN_BIT_NS)
    payloads = [
        [0xFF, 0x00, 0xFF, 0x00],
        [0xAA, 0x55, 0x00, 0xFF],
        [0x00, 0x00, 0xFF, 0xFF],
    ]
    summary = []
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

        p = proto.can_tx_frame(bit_clks=bit_clks, nbytes=4, lane=0)
        pushes = "\n".join(f"        host_push_byte(8'h{b:02x});" for b in pay)
        exp_sv = "\n".join(f"        exp_wire[{i}] = 1'b{b};" for i, b in enumerate(exp_wire))
        nbits = len(exp_wire)
        body = f"""
    reg exp_wire [0:{nbits-1}];
    reg got_wire [0:{nbits-1}];
    integer i, run_len = 0, max_run = 0, prev_b = -1, n_edges = 0, bad_edges = 0;
    real t_start, t_edge0, rel, err, worst = 0.0, grid, start_off;
    reg mon_en = 0;
    // Edge-timing monitor: every transition must sit on the {bit_clks}-clock bit grid
    always @(uio_out[0]) begin
        if (mon_en) begin
            if (n_edges == 0) t_edge0 = $realtime;
            rel = ($realtime - t_edge0) / grid;
            err = (rel - $floor(rel + 0.5)) * grid;
            if (err < 0) err = -err;
            if (err > worst) worst = err;
            if (err > 0.01) bad_edges = bad_edges + 1;
            n_edges = n_edges + 1;
        end
    end
    initial begin
{exp_sv}
        grid = {bit_clks} * CLK_PERIOD_NS;
        do_reset();
        pullup_mask = 8'h01;
        {sv_cmd_lines(p.to_commands() + [a.status_sel_cmd(0)])}
{pushes}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        // Bit 0 reaches the pin at the 6th posedge after the run command: 5 setup
        // instructions (CRC_RESET, SET_RSTATE, SET_X, RING_PULL, OUT) + the pin register.
        repeat (6) @(posedge clk);
        t_start = $realtime;
        mon_en = 1;
        for (i = 0; i < {nbits}; i = i + 1) begin
            #((t_start + (i + 0.5) * {CAN_BIT_NS:.3f}) - $realtime);   // real-time bit centre
            got_wire[i] = uio_out[0];
            if (got_wire[i] === prev_b) run_len = run_len + 1;
            else begin prev_b = got_wire[i]; run_len = 1; end
            if (run_len > max_run) max_run = run_len;
        end
        #({CAN_BIT_NS:.3f});
        mon_en = 0;
        if (max_run > 5) begin
            $display("FAIL: CAN payload {idx} violated ISO 11898 max_run=%0d > 5", max_run);
            $finish;
        end
        for (i = 0; i < {nbits}; i = i + 1) begin
            if (got_wire[i] !== exp_wire[i]) begin
                $display("FAIL: CAN payload {idx} bit[%0d] got %0d exp %0d", i, got_wire[i], exp_wire[i]);
                $finish;
            end
        end
        if (n_edges == 0 || bad_edges != 0) begin
            $display("FAIL: CAN payload {idx} %0d/%0d edges off the bit grid (worst %0.3f ns)", bad_edges, n_edges, worst);
            $finish;
        end
        // The first edge must also sit on the grid that starts at t_start (frame start check)
        start_off = (t_edge0 - t_start) / grid;
        if (start_off - $floor(start_off + 0.5) > 0.001 || start_off - $floor(start_off + 0.5) < -0.001) begin
            $display("FAIL: CAN payload {idx} first edge %0.3f ns after frame start is not on the bit grid", t_edge0 - t_start);
            $finish;
        end
        $display("PASS: CAN payload {idx} ({nbits} stuffed bits @ %0.4f Mbps, %0d edges on grid, max_run=%0d, CRC15=0x%04x)",
                 1000.0 / grid, n_edges, max_run, 16'h{c15:04x});
        $finish;
    end
"""
        ok, out = run_sv_test(f"can_{idx}", body, watchdog_ns=(nbits + 50) * CAN_BIT_NS)
        if not ok:
            return False, f"CAN payload {idx} failed: {out}"
        summary.append(out.splitlines()[-1])
    return True, (f"PASS: ISO 11898 CAN 2.0A @ 1 Mbps ({bit_clks} clk/bit) bit-stuffing (max_run<=5) + CRC-15 exact on "
                  f"3/3 adversarial payloads | " + " | ".join(summary))


def test_ring_12mode_constrained_random() -> Tuple[bool, str]:
    """Constrained-random stress test of wf_ring_fabric FWFT prefetch + skid across ALL 12 mode combinations.

    Unit-level (ring fabric only) at the 60 MHz period. Every (ring_mode, slot_mode)
    combination must move at least one byte, and the skid buffer must actually be hit.
    """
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

    always #(@@HALF@@) clk = ~clk;   // 60 MHz signoff clock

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
    integer rm, sm, cyc, total_bytes = 0, skid_hits = 0, combo_start = 0;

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
                combo_start = total_bytes;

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
                if (total_bytes == combo_start) begin
                    $display("FAIL: ring_mode=%0d slot_mode=%0d moved 0 bytes in 350 cycles", rm, sm);
                    $finish;
                end
            end
        end
        if (skid_hits == 0) begin
            $display("FAIL: skid buffer never engaged; the stress did not exercise it");
            $finish;
        end
        $display("PASS: 12-mode constrained-random ring stress verified %0d bytes bit-exact (skid_hits=%0d)!", total_bytes, skid_hits);
        $finish;
    end
endmodule
"""
    sv = sv.replace("@@HALF@@", f"{clk_half_ns():.3f}")
    return run_sv_source("ring_rand", sv, rtl=[str(ROOT / "src" / "wf_ring_fabric.v")])


def main() -> int:
    tests = [
        ("SPI Modes 0-3 (30 MHz SCLK = f_clk/2, 3.75 MB/s)", test_spi_all_modes),
        ("SPI Duplex +1-clk Sample Delay (30 MHz SCLK + 20 ns RT)", test_spi_dup_delay_high_latency),
        ("4-Bit Quad-SPI (30 MHz SCLK, 15.0 MB/s)", test_qspi_15mbps),
        ("Concurrent UART TX + RX (10 Mbaud, async sender +-2%)", test_uart_tx_and_rx),
        ("I2C Open-Drain 400 kHz + 1 MHz, Clock Stretching, ACK/NACK", test_i2c_clock_stretch),
        ("Concurrent USB FS 12 Mbps + 10BASE-T 10 Mbps ETH + Neg CRC", test_ethernet_and_usb_concurrent),
        ("Unlocked 12.000 Mbps USB FS @ 60 MHz (+-2500 ppm, 2-FF Sync)", test_usb_fs_unlocked_60mhz_ppm),
        ("ISO 11898 CAN 2.0A 1 Mbps Bit-Stuffing + CRC-15", test_can_iso11898_tx),
        ("Zero-Copy Hardware Bridge (10 Mbaud UART -> 30 MHz SPI)", test_zero_copy_bridge),
        ("Stateful Quadrature @ 60M pairs/s (1 pair/clk)", test_quadrature_1_per_clk),
        ("Trigger Latency (sync <=1T, dual-edge <=1.5T, 2-FF <=2T) + Hard-Stop", test_trigger_and_hard_stop),
        ("Slow-Host RP2350 Async Strobe Mode (150 ns strobes)", test_slow_host_rp2350_mode),
        ("Sticky Hardware Telemetry & Error Clear", test_sticky_telemetry_flags),
        ("12-Mode Constrained-Random FWFT Ring + Skid Stress", test_ring_12mode_constrained_random),
        ("Post-Freeze Unseen Protocol (SAE J2716 SENT, 3 us tick)", test_sent_post_freeze),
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
    out_path.write_text(json.dumps({"all_passed": all_ok, "f_clk_mhz": F_CLK_MHZ, "results": results}, indent=2))
    print(f"\nSaved verification results to {out_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
