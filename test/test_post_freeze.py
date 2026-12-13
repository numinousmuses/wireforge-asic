#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Post-Silicon-Freeze Proof Suite (`rtl-freeze-v1`, commit `03ac08c`).

Verifies two things together:
  1. `git diff rtl-freeze-v1 -- src/` is strictly EMPTY (0 bytes modified in RTL
     since IHP SG13CMOS5L GDS + Precheck + GL-Test signoff).
  2. Three genuinely complex bidirectional / turnaround protocols authored purely
     in WireForge firmware AFTER silicon freeze pass bit-exact end-to-end:
       - Open-Drain I2C Target Responder (match + 45-clk stretch + ACK/NACK)
       - ARM CoreSight SWD Bidirectional Host (req -> live CFG_DYN -> TRN -> ACK -> 32b IDCODE)
       - USB 2.0 Low-Speed Bidirectional DATA0 -> Conditional NRZI ACK Responder
"""

from __future__ import annotations
import json
import subprocess
import sys
from pathlib import Path
from typing import List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
sys.path.insert(0, str(ROOT / "test"))

import wf_asm as a
import post_freeze_protocols as pfp
import run_verification as rv


def check_rtl_immutable() -> Tuple[bool, str]:
    res = subprocess.run(
        ["git", "diff", "rtl-freeze-v1", "--", "src/"],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
    )
    if res.returncode != 0:
        return False, f"git diff rtl-freeze-v1 failed: {res.stderr.strip()}"
    if res.stdout.strip():
        return False, f"src/ was modified after rtl-freeze-v1:\n{res.stdout[:400]}"
    tag_sha = subprocess.run(
        ["git", "rev-parse", "--short", "rtl-freeze-v1^{commit}"],
        cwd=str(ROOT),
        capture_output=True,
        text=True,
    ).stdout.strip()
    return True, f"PASS: git diff rtl-freeze-v1 ({tag_sha}) -- src/ == 0 bytes changed"


def test_i2c_target() -> Tuple[bool, str]:
    p = pfp.i2c_target_responder(target_addr7=0x52, stretch_clks=45, lane=0)
    n_instr = len(p.assemble_words())
    assert n_instr <= 48, f"I2C target too large: {n_instr}"
    body = f"""
    reg [7:0] got_data;
    reg ack_addr = 1, ack_data = 1, ack_nack = 0;

    task automatic i2c_send_byte(input [7:0] b, output reg ack_bit, output integer stretched);
        integer k, g;
        begin
            stretched = 0;
            for (k = 7; k >= 0; k = k - 1) begin
                ext_oe[1]  = ~b[k]; ext_drv[1] = 1'b0;
                repeat (12) @(posedge clk);
                ext_oe[0]  = 1'b0;
                g = 0;
                while (uio_in[0] === 1'b0 && g < 500) begin @(posedge clk); g = g + 1; end
                if (g > 2) stretched = stretched + g;
                repeat (12) @(posedge clk);
                ext_oe[0]  = 1'b1; ext_drv[0] = 1'b0;
                repeat (8) @(posedge clk);
            end
            ext_oe[1] = 1'b0;
            repeat (12) @(posedge clk);
            ext_oe[0] = 1'b0;
            g = 0;
            while (uio_in[0] === 1'b0 && g < 500) begin @(posedge clk); g = g + 1; end
            if (g > 2) stretched = stretched + g;
            repeat (6) @(posedge clk);
            ack_bit = uio_in[1];
            repeat (6) @(posedge clk);
            ext_oe[0] = 1'b1; ext_drv[0] = 1'b0;
            repeat (10) @(posedge clk);
        end
    endtask

    task automatic i2c_start;
        begin
            ext_oe[0] = 1'b0; ext_oe[1] = 1'b0;
            repeat (15) @(posedge clk);
            ext_oe[1] = 1'b1; ext_drv[1] = 1'b0;
            repeat (12) @(posedge clk);
            ext_oe[0] = 1'b1; ext_drv[0] = 1'b0;
            repeat (10) @(posedge clk);
        end
    endtask

    task automatic i2c_stop;
        begin
            ext_oe[1] = 1'b1; ext_drv[1] = 1'b0;
            repeat (10) @(posedge clk);
            ext_oe[0] = 1'b0;
            repeat (12) @(posedge clk);
            ext_oe[1] = 1'b0;
            repeat (15) @(posedge clk);
        end
    endtask

    integer st1, st2;
    initial begin
        do_reset();
        pullup_mask = 8'b0000_0011;
        {rv.sv_cmd_lines(p.to_commands())}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
        repeat (10) @(posedge clk);
        i2c_start();
        i2c_send_byte(8'hA4, ack_addr, st1);
        i2c_send_byte(8'h6D, ack_data, st2);
        i2c_stop();
        repeat (20) @(posedge clk);
        if (ack_addr !== 1'b0 || ack_data !== 1'b0 || st1 < 15) begin
            $display("FAIL: I2C target match failed ack_addr=%0d ack_data=%0d stretch=%0d", ack_addr, ack_data, st1);
            $finish;
        end
        host_pop_byte(got_data);
        if (got_data !== 8'h6D) begin
            $display("FAIL: I2C target data got %02x exp 6D", got_data);
            $finish;
        end
        // Negative control: wrong address 0x33 (0x66) must NACK=1
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=False, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
        repeat (4) @(posedge clk);
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
        repeat (10) @(posedge clk);
        i2c_start();
        i2c_send_byte(8'h66, ack_nack, st2);
        i2c_stop();
        if (ack_nack !== 1'b1) begin
            $display("FAIL: I2C target wrong addr should NACK=1, got %0d", ack_nack);
            $finish;
        end
        $display("PASS: Post-freeze I2C Target ({n_instr} instrs): match=0x52 stretched=%0d clks ACK=0 data=0x6D, wrong-addr NACK=1!", st1);
        $finish;
    end
"""
    return rv.run_sv_test("pf_i2c_target", body)


def test_swd_host() -> Tuple[bool, str]:
    p = pfp.swd_read_idcode_host(half_clks=4, lane=0)
    n_instr = len(p.assemble_words())
    assert n_instr <= 48, f"SWD host too large: {n_instr}"
    idcode = 0x2BA01477  # ARM Cortex-M4 CoreSight SW-DP IDCODE
    body = f"""
    reg [7:0]  swd_req = 0;
    reg [31:0] swd_id  = 32'h{idcode:08x};
    reg [2:0]  swd_ack = 3'b001;
    integer    swd_cyc = 0;
    reg        peer_en = 0;
    reg        swd_par = ^{{32'h{idcode:08x}}};
    reg [7:0]  b_ack, b0, b1, b2, b3;

    always @(posedge uio_in[0] or negedge uio_in[0]) begin
        if (peer_en) begin
            if (uio_in[0] === 1'b1) begin
                if (swd_cyc < 8) swd_req[swd_cyc] <= uio_in[1];
                swd_cyc <= swd_cyc + 1;
            end else begin
                if (swd_cyc >= 9 && swd_cyc <= 11) begin
                    ext_oe[1]  <= 1'b1;
                    ext_drv[1] <= swd_ack[swd_cyc - 9];
                end else if (swd_cyc >= 12 && swd_cyc <= 43) begin
                    ext_oe[1]  <= 1'b1;
                    ext_drv[1] <= swd_id[swd_cyc - 12];
                end else if (swd_cyc == 44) begin
                    ext_oe[1]  <= 1'b1;
                    ext_drv[1] <= swd_par;
                end else begin
                    ext_oe[1]  <= 1'b0;
                end
            end
        end
    end

    initial begin
        do_reset();
        {rv.sv_cmd_lines(p.to_commands())}
        host_push_byte(8'hA5);
        peer_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        host_pop_byte(b_ack);
        host_pop_byte(b0); host_pop_byte(b1); host_pop_byte(b2); host_pop_byte(b3);
        if (swd_req !== 8'hA5) begin $display("FAIL: SWD req got %02x exp A5", swd_req); $finish; end
        if (b_ack[7:5] !== 3'b001) begin $display("FAIL: SWD ACK got %02x exp top3=001", b_ack); $finish; end
        if ({{b3, b2, b1, b0}} !== 32'h{idcode:08x}) begin
            $display("FAIL: SWD IDCODE got %08x exp %08x", {{b3, b2, b1, b0}}, 32'h{idcode:08x});
            $finish;
        end
        $display("PASS: Post-freeze ARM SWD Host ({n_instr} instrs): req=0xA5 -> TRN -> ACK=OK -> IDCODE=0x%08x!", {{b3, b2, b1, b0}});
        $finish;
    end
"""
    return rv.run_sv_test("pf_swd_host", body)


def test_usb_ls_ack_responder() -> Tuple[bool, str]:
    p = pfp.usb_ls_ack_responder(bit_clks=10, lane=0)
    n_instr = len(p.assemble_words())
    assert n_instr <= 48, f"USB LS responder too large: {n_instr}"

    payload = bytes([0xFF, 0x3C, 0xA5, 0x5A])
    crc = rv.crc16_usb(payload)
    good_frame = bytes([0xC3]) + payload + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    bad_frame = bytearray(good_frame)
    bad_frame[2] ^= 0x08

    good_syms = rv.encode_usb_nrzi_symbols(good_frame, full_speed=False)
    bad_syms = rv.encode_usb_nrzi_symbols(bytes(bad_frame), full_speed=False)
    exp_ack_syms = rv.encode_usb_nrzi_symbols(bytes([0xD2]), full_speed=False)

    def run_case(tag: str, syms: List[int], expect_ack: bool) -> Tuple[bool, str]:
        sym_sv = "\n".join(f"        tx_syms[{i}] = 2'd{s};" for i, s in enumerate(syms))
        exp_sv = "\n".join(f"        exp_ack[{i}] = 2'd{s};" for i, s in enumerate(exp_ack_syms))
        body = f"""
    reg [1:0] tx_syms [0:{len(syms)-1}];
    reg [1:0] exp_ack [0:{len(exp_ack_syms)-1}];
    reg [1:0] got_ack [0:{len(exp_ack_syms)-1}];
    integer i, k, got_cnt = 0, drove_cnt = 0;
    initial begin
{sym_sv}
{exp_sv}
        do_reset();
        pullup_mask = 8'b0000_0010;
        {rv.sv_cmd_lines(p.to_commands() + [a.status_sel_cmd(1)])}
        ext_oe[1:0]  = 2'b11;
        ext_drv[1:0] = 2'b10;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
        repeat (10) @(posedge clk);
        for (i = 0; i < {len(syms)}; i = i + 1) begin
            ext_drv[1:0] = tx_syms[i];
            repeat (10) @(posedge clk);
        end
        ext_oe[1:0] = 2'b00;
        for (k = 0; k < 400; k = k + 1) begin
            @(posedge clk);
            if (uio_oe[1:0] == 2'b11) drove_cnt = drove_cnt + 1;
            if (uio_oe[1:0] == 2'b11 && uio_out[1:0] == 2'b01 && got_cnt == 0) begin
                repeat (4) @(posedge clk);
                for (i = 0; i < {len(exp_ack_syms)}; i = i + 1) begin
                    got_ack[i] = uio_out[1:0];
                    got_cnt = got_cnt + 1;
                    repeat (10) @(posedge clk);
                end
            end
        end
        if ({1 if expect_ack else 0}) begin
            if (got_cnt != {len(exp_ack_syms)}) begin
                $display("FAIL: USB LS expected ACK ({len(exp_ack_syms)} syms), got %0d (crc_ok=%0d drove=%0d)", got_cnt, stat0, drove_cnt);
                $finish;
            end
            for (i = 0; i < {len(exp_ack_syms)}; i = i + 1) begin
                if (got_ack[i] !== exp_ack[i]) begin
                    $display("FAIL: USB LS ACK sym[%0d] got %b exp %b", i, got_ack[i], exp_ack[i]);
                    $finish;
                end
            end
            $display("PASS: Post-freeze USB LS Responder ({n_instr} instrs): valid DATA0 -> CRC16=OK -> turnaround -> exact 19-sym NRZI ACK(0xD2)+EOP!");
        end else begin
            if (drove_cnt != 0 || stat0 !== 1'b0) begin
                $display("FAIL: USB LS corrupted DATA0 must stay silent (drove=%0d crc_ok=%0d)", drove_cnt, stat0);
                $finish;
            end
            $display("PASS: USB LS 1-bit corrupted DATA0 -> CRC16=0 -> stayed 100%% silent (0 clocks driven)!");
        end
        $finish;
    end
"""
        return rv.run_sv_test(f"pf_usbls_{tag}", body)

    ok1, out1 = run_case("good", good_syms, True)
    ok2, out2 = run_case("bad", bad_syms, False)
    return (ok1 and ok2), f"{out1.splitlines()[0]} | {out2.splitlines()[0]}"


def main() -> int:
    tests = [
        ("RTL Freeze Immutability (rtl-freeze-v1)", check_rtl_immutable),
        ("Post-Freeze Open-Drain I2C Target Responder", test_i2c_target),
        ("Post-Freeze ARM CoreSight SWD Bidirectional Host", test_swd_host),
        ("Post-Freeze USB LS Bidirectional DATA0->ACK Responder", test_usb_ls_ack_responder),
    ]
    results = []
    all_ok = True
    for name, fn in tests:
        ok, detail = fn()
        all_ok = all_ok and ok
        results.append({"test": name, "pass": ok, "detail": detail})
        print(f"[{'PASS' if ok else 'FAIL'}] {name}\n       {detail}")

    out_path = ROOT / "test" / "post_freeze_results.json"
    out_path.write_text(json.dumps(results, indent=2) + "\n")
    print(f"\nSaved post-freeze proof results to {out_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
