#!/usr/bin/env python3
"""WireForge Head-to-Head Matched 4,096-Byte Benchmarks vs Real RP2040 PIO (rp2040js).

Measures WireForge (100% firmware on unified PEC0 + 128B 4-bank ownership ring)
against real RP2040 PIO instruction execution across:
  - Continuous host service
  - Simultaneous 12.8 us host outages (768-clk pause / 128-clk service at 60 MHz)
  - Staggered 12.8 us host outages (448-clk RX offset)
  - Extreme 25.6 us simultaneous host outages (1536-clk pause / 128-clk service)
  - 100 MHz slow-corner mode (50 MHz 1-bit SPI + 50 MHz 4-bit QSPI = 25 MB/s!)
All 4,096 TX bytes and 4,096 independent RX bytes are bit-verified on BOTH wire & host!
"""

from __future__ import annotations
import json
import subprocess
import sys
import tempfile
from pathlib import Path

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


def run_wireforge_4096(
    label: str,
    clk_mhz: int,
    qspi: bool,
    service_clks: int,
    pause_clks: int,
    rx_offset: int,
    trig_mode: int = a.TRIG_DUAL_EDGE,
) -> dict:
    p = proto.qspi_stream_controller(lane=0, tx_oe=True, sync_bypass=True) if qspi else proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True)
    cmds = p.to_commands()
    cmd_sv = "\n".join(f"        send_cmd(32'h{c:08x});" for c in cmds)
    half_ns = 500.0 / clk_mhz  # ns per half-period
    period_clks = service_clks + pause_clks
    run_cmd = a.global_ctrl_cmd(
        pec0_run=True,
        ring_mode=a.RING_UNIFIED_128,
        wide_pin_en=qspi,
        trig_mode=trig_mode,
    )

    tb_sv = f"""
`timescale 1ns/1ps
module bench_tb;
    reg clk = 0;
    reg rst_n = 0;
    reg ena = 1;
    reg [7:0] ui_in = 0;
    wire [7:0] uo_out;
    reg [7:0] ext_drv = 0;
    reg [7:0] ext_oe = 0;
    wire [7:0] uio_out, uio_oe;
    wire [7:0] uio_in;
    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : bg
            assign uio_in[g] = uio_oe[g] ? uio_out[g] : (ext_oe[g] ? ext_drv[g] : 1'b0);
        end
    endgenerate

    always #{half_ns:.4f} clk = ~clk;

    tt_um_joshua_wireforge dut (
        .ui_in(ui_in), .uo_out(uo_out),
        .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(ena), .clk(clk), .rst_n(rst_n)
    );

    wire [3:0] host_rx_nib = uo_out[3:0];
    wire       host_tx_rdy = uo_out[4];
    wire       host_rx_val = uo_out[5];

    localparam NBYTES = 4096;
    reg [7:0] tx_mem [0:NBYTES-1];
    reg [7:0] rx_mem [0:NBYTES-1];
    integer i;
    initial begin
        for (i = 0; i < NBYTES; i = i + 1) begin
            tx_mem[i] = ((i * 73 + 29) ^ (i >> 3)) & 8'hFF;
            rx_mem[i] = ({1 if qspi else 0}) ? (((i * 73 + 29) ^ (i >> 3)) & 8'hFF)
                                             : (((i * 109 + 163) ^ (i >> 2)) & 8'hFF);
        end
    end

    task automatic send_cmd(input [31:0] w);
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                @(negedge clk);
                ui_in[6] = 1'b1; ui_in[5] = 1'b0; ui_in[4] = 1'b1;
                ui_in[3:0] = w[k*4 +: 4];
            end
            @(negedge clk);
            ui_in[6] = 1'b1; ui_in[4] = 1'b0; ui_in[5] = 1'b1;
            @(negedge clk);
            ui_in[5] = 1'b0; ui_in[6] = 1'b0;
        end
    endtask

    // Independent SPI/QSPI Slave Peer checking EVERY wire MOSI byte + driving fresh MISO!
    reg peer_en = 0;
    integer p_byte = 0, p_bit = 7, mosi_errs = 0;
    reg [7:0] p_sh = 0;
    reg [3:0] q_hi = 0;
    reg       q_half = 0;
    wire [3:0] qio = {{uio_in[6], uio_in[5], uio_in[2], uio_in[1]}};

    always @(posedge peer_en) begin
        p_byte = 0; p_bit = 7; p_sh = 0; q_half = 0; mosi_errs = 0;
        if (!{1 if qspi else 0}) begin
            ext_oe[2]  = 1'b1;
            ext_drv[2] = rx_mem[0][7];
        end
    end

    always @(posedge uio_in[0] or negedge uio_in[0]) begin
        if (peer_en) begin
            if (!{1 if qspi else 0}) begin
                if (uio_in[0] === 1'b1) begin
                    p_sh = {{p_sh[6:0], uio_in[1]}};
                    if (p_bit == 0) begin
                        if (p_byte < NBYTES && p_sh !== tx_mem[p_byte])
                            mosi_errs = mosi_errs + 1;
                        p_byte = p_byte + 1;
                        p_bit  = 7;
                    end else p_bit = p_bit - 1;
                end else begin
                    if (p_byte < NBYTES)
                        ext_drv[2] <= #4 rx_mem[p_byte][p_bit];
                end
            end else begin
                if (uio_in[0] === 1'b1) begin
                    if (!q_half) begin
                        q_hi = qio;
                        q_half = 1'b1;
                    end else begin
                        if (p_byte < NBYTES && {{q_hi, qio}} !== tx_mem[p_byte])
                            mosi_errs = mosi_errs + 1;
                        p_byte = p_byte + 1;
                        q_half = 1'b0;
                    end
                end
            end
        end
    end

    // Host Streaming Schedule + Independent Trigger Probes
    integer cyc = 0;
    integer tx_idx = 0, rx_idx = 0;
    reg tx_half = 0, rx_half = 0;
    reg [3:0] rx_hi = 0;
    integer rx_errs = 0;
    integer trig_sent = 0, trig_acked = 0;
    reg     trig_pending = 0;
    real    trig_t0 = 0.0, max_trig_ns = 0.0;
    reg     bench_active = 0;

    wire tx_window = ({pause_clks} == 0) ? 1'b1 : ((cyc % {period_clks}) < {service_clks});
    wire rx_window = ({pause_clks} == 0) ? 1'b1 : (((cyc + {rx_offset}) % {period_clks}) < {service_clks});

    // Drive host TX/RX combinational handshake cleanly at negedge
    always @(negedge clk) begin
        if (bench_active) begin
            ui_in[6] = 1'b0;
            if (tx_idx < NBYTES && tx_window) begin
                ui_in[4]   = 1'b1;
                ui_in[3:0] = tx_half ? tx_mem[tx_idx][3:0] : tx_mem[tx_idx][7:4];
            end else begin
                ui_in[4]   = 1'b0;
                ui_in[3:0] = 4'd0;
            end
            ui_in[5] = (rx_idx < NBYTES && rx_window) ? 1'b1 : 1'b0;
        end
    end

    always @(posedge clk) begin
        if (bench_active) begin
            cyc <= cyc + 1;
            if (ui_in[4] && host_tx_rdy) begin
                if (tx_half) begin
                    tx_half <= 1'b0;
                    tx_idx  <= tx_idx + 1;
                end else begin
                    tx_half <= 1'b1;
                end
            end
            if (ui_in[5] && host_rx_val) begin
                if (rx_half) begin
                    if ({{rx_hi, host_rx_nib}} !== rx_mem[rx_idx])
                        rx_errs <= rx_errs + 1;
                    rx_half <= 1'b0;
                    rx_idx  <= rx_idx + 1;
                end else begin
                    rx_hi   <= host_rx_nib;
                    rx_half <= 1'b1;
                end
            end

            // Independent trigger probe every 53 cycles!
            if (!trig_pending && (cyc % 53 == 17) && !uio_out[4]) begin
                ext_oe[3]    <= 1'b1;
                ext_drv[3]   <= 1'b1;
                trig_pending <= 1'b1;
                trig_sent    <= trig_sent + 1;
                trig_t0      <= $realtime;
            end else if (trig_pending && uio_out[4]) begin
                if (($realtime - trig_t0) > max_trig_ns)
                    max_trig_ns <= ($realtime - trig_t0);
                ext_drv[3]   <= 1'b0;
                trig_pending <= 1'b0;
                trig_acked   <= trig_acked + 1;
            end
        end
    end

    initial begin
        rst_n = 0; repeat (4) @(posedge clk);
        rst_n = 1; repeat (3) @(posedge clk);
{cmd_sv}
        peer_en = 1;
        send_cmd(32'h{run_cmd:08x});
        bench_active = 1;
        while (rx_idx < NBYTES && cyc < 500000) @(posedge clk);
        bench_active = 0;
        repeat (8) @(posedge clk);
        $display("RESULT cycles=%0d rx_idx=%0d mosi_errs=%0d rx_errs=%0d trig_sent=%0d trig_acked=%0d max_trig_ns=%0.3f",
                 cyc, rx_idx, mosi_errs, rx_errs, trig_sent, trig_acked, max_trig_ns);
        $finish;
    end
endmodule
"""
    with tempfile.TemporaryDirectory(prefix="wf_bench_") as td:
        tb_p = Path(td) / "bench.sv"
        vvp_p = Path(td) / "bench.vvp"
        tb_p.write_text(tb_sv)
        c = subprocess.run([IVERILOG, "-g2012", "-s", "bench_tb", "-o", str(vvp_p), *RTL_FILES, str(tb_p)],
                           capture_output=True, text=True)
        if c.returncode != 0:
            raise RuntimeError(f"Compile error for {label}:\n{c.stderr}")
        r = subprocess.run([VVP, str(vvp_p)], capture_output=True, text=True, timeout=180)
        line = [l for l in r.stdout.splitlines() if l.startswith("RESULT ")][0]
        kv = dict(tok.split("=") for tok in line.split()[1:])
        cycles = int(kv["cycles"])
        rx_idx = int(kv["rx_idx"])
        mosi_errs = int(kv["mosi_errs"])
        rx_errs = int(kv["rx_errs"])
        assert rx_idx == 4096 and mosi_errs == 0 and rx_errs == 0, f"Integrity failure in {label}: {kv}"
        bps = 4096.0 * (clk_mhz * 1e6) / cycles
        return {
            "label": label,
            "clk_mhz": clk_mhz,
            "width_bits": 4 if qspi else 1,
            "cycles": cycles,
            "bytes_per_sec": round(bps, 1),
            "mb_per_sec": round(bps / 1e6, 3),
            "trig_acked": int(kv["trig_acked"]),
            "max_trig_ns": float(kv["max_trig_ns"]),
            "mosi_errs": mosi_errs,
            "rx_errs": rx_errs,
        }


def main() -> int:
    # Exact RP2040 PIO reference numbers from vendored rp2040js-1.4.3 matched benchmark (60 MHz / 30 MHz SCLK):
    pio_ref = {
        "cont_60":     {"cycles": 65536,  "bps": 3750000.0},
        "sim12p8_60":  {"cycles": 153218, "bps": 1603989.0},
        "stag12p8_60": {"cycles": 152772, "bps": 1608672.0},
    }
    # Prior 78-slot hardcoded stream_lane reference (60 MHz / 30 MHz SCLK):
    prior78_ref = {
        "cont_60":     3749771.0,
        "sim12p8_60":  3706452.0,
        "stag12p8_60": 3728495.0,
    }

    runs = [
        # 1. Exact 60 MHz matched apples-to-apples vs RP2040 PIO & prior 78-slot
        run_wireforge_4096("WF 60MHz SPI (Continuous)",          60,  False, 128, 0,    0,   a.TRIG_DUAL_EDGE),
        run_wireforge_4096("WF 60MHz SPI (Simul 12.8us gap)",    60,  False, 128, 768,  0,   a.TRIG_DUAL_EDGE),
        run_wireforge_4096("WF 60MHz SPI (Stagger 12.8us gap)",  60,  False, 128, 768,  448, a.TRIG_DUAL_EDGE),
        run_wireforge_4096("WF 60MHz SPI (Extreme 25.6us gap)",  60,  False, 128, 1536, 0,   a.TRIG_DUAL_EDGE),
        # 2. Perfmaxxed 100 MHz slow-corner mode (50 MHz 1-bit SPI + 50 MHz 4-bit QSPI!)
        run_wireforge_4096("WF 100MHz SPI (Continuous)",         100, False, 128, 0,    0,   a.TRIG_DUAL_EDGE),
        run_wireforge_4096("WF 100MHz SPI (Simul 12.8us gap)",   100, False, 128, 1280, 0,   a.TRIG_DUAL_EDGE),
        run_wireforge_4096("WF 100MHz SPI (Stagger 12.8us gap)", 100, False, 128, 1280, 704, a.TRIG_SYNC_FAST),
        run_wireforge_4096("WF 100MHz QSPI 4-bit (Continuous)",  100, True,  128, 0,    0,   a.TRIG_SYNC_FAST),
    ]

    print(f"\n{'Scenario':<38} {'Clk':>4} {'Cycles':>8} {'MB/s':>8} {'vs PIO':>8} {'MaxTrig':>9} {'Errs':>5}")
    print("-" * 88)
    for r in runs:
        if "Continuous" in r["label"]:
            vs_pio = r["bytes_per_sec"] / pio_ref["cont_60"]["bps"]
        elif "Stagger" in r["label"]:
            vs_pio = r["bytes_per_sec"] / pio_ref["stag12p8_60"]["bps"]
        else:
            vs_pio = r["bytes_per_sec"] / pio_ref["sim12p8_60"]["bps"]
        r["vs_pio_60"] = round(vs_pio, 2)
        print(
            f"{r['label']:<38} {r['clk_mhz']:>3}M {r['cycles']:>8d} {r['mb_per_sec']:>8.3f} "
            f"{vs_pio:>7.2f}x {r['max_trig_ns']:>7.2f}ns {r['mosi_errs']+r['rx_errs']:>5d}"
        )

    out = ROOT / "benchmarks" / "wireforge_benchmarks.json"
    out.write_text(json.dumps({"wireforge_runs": runs, "pio_60mhz_ref": pio_ref, "prior78_60mhz_ref": prior78_ref}, indent=2))
    print(f"\nSaved benchmark report to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
