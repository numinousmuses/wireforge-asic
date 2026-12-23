#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Post-silicon-freeze proof suite (`rtl-freeze-v1`, commit `03ac08c`).

Checks two things:
  1. `git diff rtl-freeze-v1 -- src/` is empty and src/ has no untracked or
     uncommitted files. The check fails if git, the repository or the tag is
     missing.
  2. Three bidirectional protocols written in firmware after the freeze work
     against independent peers that keep real time (ns), not core clock
     counts, with the core at the 60 MHz signoff clock:
       - I2C target at 100 kHz (Sm), 400 kHz (Fm) and 1 MHz (Fm+), controller
         timing per NXP UM10204 Table 10
       - ARM SWD host at 10 MHz SWCLK against an ADIv5 target model
       - USB 2.0 Low-Speed DATA0 -> ACK responder at 1.5 Mb/s, reply bit
         timing and turnaround measured in ns against USB 2.0 limits
"""

from __future__ import annotations
import json
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Dict, List, Tuple

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
sys.path.insert(0, str(ROOT / "test"))

import wf_asm as a
import post_freeze_protocols as pfp
import run_verification as rv

FREEZE_TAG = "rtl-freeze-v1"
CLK_HZ = rv.F_CLK_MHZ * 1e6
T_CLK_NS = 1000.0 / rv.F_CLK_MHZ


# ---------------------------------------------------------------------------
# 1. RTL freeze
# ---------------------------------------------------------------------------
def _git(*args: str) -> subprocess.CompletedProcess:
    return subprocess.run(["git", "-C", str(ROOT), *args], capture_output=True, text=True)


def check_rtl_immutable() -> Tuple[bool, str]:
    if shutil.which("git") is None:
        return False, "FAIL: git is not installed, cannot prove src/ matches rtl-freeze-v1"
    top = _git("rev-parse", "--show-toplevel")
    if top.returncode != 0:
        return False, f"FAIL: {ROOT} is not a git work tree: {top.stderr.strip()}"
    if Path(top.stdout.strip()).resolve() != ROOT:
        return False, f"FAIL: repository root is {top.stdout.strip()}, expected {ROOT}"
    tag = _git("rev-parse", "--verify", "--quiet", f"refs/tags/{FREEZE_TAG}^{{commit}}")
    if tag.returncode != 0 or not tag.stdout.strip():
        return False, f"FAIL: tag {FREEZE_TAG} not found (fetch tags: git fetch --tags)"
    tag_sha = tag.stdout.strip()
    diff = _git("diff", "--exit-code", "--stat", tag_sha, "--", "src/")
    if diff.returncode == 1:
        return False, f"FAIL: src/ differs from {FREEZE_TAG}:\n{diff.stdout[:600]}"
    if diff.returncode != 0:
        return False, f"FAIL: git diff {FREEZE_TAG} failed: {diff.stderr.strip()}"
    untracked = _git("ls-files", "--others", "--exclude-standard", "--", "src/")
    if untracked.returncode != 0:
        return False, f"FAIL: git ls-files failed: {untracked.stderr.strip()}"
    if untracked.stdout.strip():
        return False, f"FAIL: untracked files in src/ after {FREEZE_TAG}:\n{untracked.stdout[:600]}"
    return True, f"PASS: git diff {FREEZE_TAG} ({tag_sha[:7]}) -- src/ is empty, no untracked files in src/"


def _first_lines(out: str, prefixes=("PASS:", "FAIL:", "INFO:")) -> str:
    keep = [ln.strip() for ln in out.splitlines() if ln.strip().startswith(prefixes)]
    return "\n".join(keep) if keep else out.strip()[:2000]


# ---------------------------------------------------------------------------
# 2. I2C target against a real-time controller (UM10204 rev. 7, Table 10)
# ---------------------------------------------------------------------------
# Controller timing in ns. tHIGH is the spec minimum (shortest window for the target
# to sample in), tLOW fills the rest of the nominal SCL period. tSU;DAT is the spec
# minimum: SDA becomes valid only tSU;DAT before SCL rises and carries the inverted
# bit before that, so a target that samples anywhere except the SCL high phase reads
# wrong data. tVD is the spec maximum for tVD;DAT and tVD;ACK (target outputs).
I2C_MODES: Dict[str, Dict[str, float]] = {
    "Sm 100 kHz": dict(f=100e3, t_low=6000.0, t_high=4000.0, t_su_dat=250.0, t_hd_dat=5.0,
                       t_hd_sta=4000.0, t_su_sta=4700.0, t_su_sto=4000.0, t_buf=4700.0, t_vd=3450.0),
    "Fm 400 kHz": dict(f=400e3, t_low=1900.0, t_high=600.0, t_su_dat=100.0, t_hd_dat=5.0,
                       t_hd_sta=600.0, t_su_sta=600.0, t_su_sto=600.0, t_buf=1300.0, t_vd=900.0),
    "Fm+ 1 MHz": dict(f=1e6, t_low=740.0, t_high=260.0, t_su_dat=50.0, t_hd_dat=5.0,
                      t_hd_sta=260.0, t_su_sta=260.0, t_su_sto=260.0, t_buf=500.0, t_vd=450.0),
}
I2C_STRETCH_EXTRA_NS = 2000.0   # target stretch beyond the controller's tLOW


def _i2c_case(mode: str, m: Dict[str, float]) -> Tuple[bool, str]:
    assert abs((m["t_low"] + m["t_high"]) - 1e9 / m["f"]) < 1e-6, mode
    stretch_ns = m["t_low"] + I2C_STRETCH_EXTRA_NS
    p = pfp.i2c_target_responder(target_addr7=0x52, stretch_ns=stretch_ns, clk_hz=CLK_HZ, lane=0)
    n_instr = len(p.assemble_words())
    assert n_instr <= 48, f"I2C target too large: {n_instr}"
    # Observed stretch = target SCL hold - controller tLOW + target reaction latency
    st_lo = stretch_ns - m["t_low"] - T_CLK_NS
    st_hi = stretch_ns - m["t_low"] + 6 * T_CLK_NS
    body = f"""
    localparam real T_LOW = {m['t_low']}, T_HIGH = {m['t_high']}, T_SU_DAT = {m['t_su_dat']};
    localparam real T_HD_DAT = {m['t_hd_dat']}, T_HD_STA = {m['t_hd_sta']}, T_SU_STA = {m['t_su_sta']};
    localparam real T_SU_STO = {m['t_su_sto']}, T_BUF = {m['t_buf']}, T_VD = {m['t_vd']};
    localparam real ST_LO = {st_lo}, ST_HI = {st_hi};

    integer errs = 0;
    reg host_cond = 0;          // controller is generating START/STOP (SDA may move while SCL high)
    reg bus_on = 0;
    reg tgt_drove = 0;          // target asserted any OE in the current transfer
    realtime t_sda_chg = 0, t_fall = 0, t_tgt_sda_on = 0, t_tgt_sda_off = 0;
    realtime max_ack_vd = 0, max_rel_vd = 0, min_su_ack = 1.0e9, st_addr_meas = 0;
    event ev_ack_end;

    always @(uio_in[1]) t_sda_chg = $realtime;
    always @(posedge uio_oe[1]) t_tgt_sda_on = $realtime;
    always @(negedge uio_oe[1]) t_tgt_sda_off = $realtime;
    always @(uio_oe[1:0]) if (uio_oe[1:0] != 2'b00) tgt_drove = 1;

    // Open-drain only: the target may pull low, never drive high; nothing on uio[7:2].
    always @(uio_oe or uio_out) begin
        if ((uio_oe[0] && uio_out[0] !== 1'b0) || (uio_oe[1] && uio_out[1] !== 1'b0)) begin
            $display("FAIL: target drove SCL/SDA high (oe=%b out=%b) at %0t", uio_oe[1:0], uio_out[1:0], $realtime);
            errs = errs + 1;
        end
        if (uio_oe[7:2] !== 6'd0) begin
            $display("FAIL: target enabled uio[7:2] oe=%b", uio_oe);
            errs = errs + 1;
        end
    end
    // SDA may only change while SCL is low, except controller START/STOP.
    always @(uio_in[1]) if (bus_on && uio_in[0] === 1'b1 && !host_cond) begin
        $display("FAIL: SDA changed to %b while SCL high at %0t (START/STOP violation)", uio_in[1], $realtime);
        errs = errs + 1;
    end
    // The target may hold SCL low (stretch) but never pull it low while the controller has released it high.
    always @(negedge uio_in[0]) if (bus_on && ext_oe[0] !== 1'b1) begin
        $display("FAIL: target pulled SCL low during the high phase at %0t", $realtime);
        errs = errs + 1;
    end
    // After the 9th clock the target must release SDA within tVD;DAT.
    always @(ev_ack_end) begin : rel_chk
        realtime t0;
        t0 = $realtime;
        #(T_VD);
        if (uio_oe[1] !== 1'b0) begin
            $display("FAIL: target still holds SDA %0.1f ns after the 9th SCL fall (tVD;DAT max %0.0f)", T_VD, T_VD);
            errs = errs + 1;
        end else if (t_tgt_sda_off > t0 && t_tgt_sda_off - t0 > max_rel_vd) max_rel_vd = t_tgt_sda_off - t0;
    end

    task automatic sda_set(input b); begin ext_drv[1] = 1'b0; ext_oe[1] = ~b; end endtask
    task automatic scl_low; begin ext_drv[0] = 1'b0; ext_oe[0] = 1'b1; t_fall = $realtime; end endtask

    // One SCL clock. Entered with SCL low (t_fall = when the controller pulled it low).
    // ack_slot: controller releases SDA and reads the target.
    task automatic clock_bit(input b, input ack_slot, output r, output realtime stretch);
        realtime t_rel, t_rise, t_f;
        begin
            t_f = t_fall;
            #(T_HD_DAT);
            if (ack_slot) sda_set(1'b1);
            else sda_set(~b);                          // data-invalid window carries the wrong bit
            #(T_LOW - T_HD_DAT - T_SU_DAT);
            if (!ack_slot) sda_set(b);                 // valid exactly tSU;DAT before SCL rises
            #(T_SU_DAT);
            t_rel = $realtime;
            ext_oe[0] = 1'b0;                          // release SCL
            wait (uio_in[0] === 1'b1);
            t_rise = $realtime;
            stretch = t_rise - t_rel;
            if (t_rise - t_sda_chg < T_SU_DAT - 0.001) begin
                $display("FAIL: SDA setup %0.1f ns < tSU;DAT %0.0f ns at %0t", t_rise - t_sda_chg, T_SU_DAT, t_rise);
                errs = errs + 1;
            end
            r = uio_in[1];
            if (ack_slot && r === 1'b0) begin
                if (t_tgt_sda_on < t_f || t_tgt_sda_on - t_f > T_VD) begin
                    $display("FAIL: ACK driven %0.1f ns after SCL fall (tVD;ACK window 0..%0.0f)", t_tgt_sda_on - t_f, T_VD);
                    errs = errs + 1;
                end
                if (t_tgt_sda_on - t_f > max_ack_vd) max_ack_vd = t_tgt_sda_on - t_f;
                if (t_rise - t_sda_chg < min_su_ack) min_su_ack = t_rise - t_sda_chg;
            end
            #(T_HIGH);                                 // tHIGH counted from the real rising edge
            scl_low();
        end
    endtask

    task automatic i2c_start;
        begin
            #(T_BUF);
            if (uio_in[1:0] !== 2'b11) begin
                $display("FAIL: bus not idle before START (SCL,SDA)=%b%b", uio_in[0], uio_in[1]);
                errs = errs + 1;
            end
            bus_on = 1; tgt_drove = 0;
            host_cond = 1; sda_set(1'b0); #1; host_cond = 0;
            #(T_HD_STA - 1);
            scl_low();
        end
    endtask

    task automatic i2c_stop;
        begin
            #(T_HD_DAT); sda_set(1'b0);
            #(T_LOW - T_HD_DAT);
            ext_oe[0] = 1'b0;
            wait (uio_in[0] === 1'b1);
            #(T_SU_STO);
            host_cond = 1; sda_set(1'b1); #1; host_cond = 0;
        end
    endtask

    // Send one byte MSB first, then clock the ACK slot. Bits must read back unchanged
    // (the target must not touch SDA) and must not be stretched.
    task automatic i2c_byte(input [7:0] b, output ack, output realtime st_ack);
        integer k;
        reg rb;
        realtime st;
        begin
            for (k = 7; k >= 0; k = k - 1) begin
                clock_bit(b[k], 1'b0, rb, st);
                if (rb !== b[k]) begin
                    $display("FAIL: SDA read back %b, controller sent %b (byte %02x bit %0d)", rb, b[k], b, k);
                    errs = errs + 1;
                end
                if (st > 0.0) begin
                    $display("FAIL: unexpected %0.1f ns SCL stretch on data bit %0d of %02x", st, k, b);
                    errs = errs + 1;
                end
            end
            clock_bit(1'b1, 1'b1, ack, st_ack);
            -> ev_ack_end;
        end
    endtask

    task automatic expect_nack(input [7:0] addr_byte);
        reg ack;
        realtime st;
        begin
            i2c_start();
            i2c_byte(addr_byte, ack, st);
            i2c_stop();
            if (ack !== 1'b1 || tgt_drove !== 1'b0 || st > 0.0) begin
                $display("FAIL: address byte %02x must NACK untouched: ack=%b target_drove=%b stretch=%0.1f", addr_byte, ack, tgt_drove, st);
                errs = errs + 1;
            end
        end
    endtask

    task automatic expect_write(input [7:0] data, input check_stretch);
        reg ack_a, ack_d;
        realtime st_a, st_d;
        begin
            i2c_start();
            i2c_byte(8'hA4, ack_a, st_a);
            i2c_byte(data, ack_d, st_d);
            i2c_stop();
            if (ack_a !== 1'b0 || ack_d !== 1'b0) begin
                $display("FAIL: write %02x to 0x52: addr ACK=%b data ACK=%b (want 0,0)", data, ack_a, ack_d);
                errs = errs + 1;
            end
            if (st_a < ST_LO || st_a > ST_HI) begin
                $display("FAIL: address-ACK stretch %0.1f ns outside %0.1f..%0.1f", st_a, ST_LO, ST_HI);
                errs = errs + 1;
            end
            if (st_d > 0.0) begin
                $display("FAIL: data ACK stretched %0.1f ns (firmware stretches only the address ACK)", st_d);
                errs = errs + 1;
            end
            if (check_stretch) st_addr_meas = st_a;
        end
    endtask

    initial begin
        #(50_000_000);
        $display("FAIL: I2C watchdog timeout");
        $finish;
    end

    reg [7:0] d0, d1;
    realtime t_start;
    initial begin
        do_reset();
        pullup_mask = 8'b0000_0011;
        {rv.sv_cmd_lines(p.to_commands())}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
        repeat (10) @(posedge clk);
        t_start = $realtime;
        // Negative controls first, with no restart in between: the target must keep listening.
        expect_nack(8'h66);                 // write to 0x33
        expect_nack(8'hA5);                 // read from 0x52 (target is write-only)
        #(1000);
        if (host_rx_val !== 1'b0) begin
            $display("FAIL: ring holds a byte after NACKed transfers");
            errs = errs + 1;
        end
        expect_write(8'h6D, 1'b1);
        expect_write(8'hB2, 1'b0);
        expect_nack(8'h66);                 // wrong address after valid traffic
        #(1000);
        host_pop_byte(d0);
        host_pop_byte(d1);
        repeat (20) @(posedge clk);
        if (host_rx_val !== 1'b0) begin
            $display("FAIL: ring holds extra bytes after the two writes");
            errs = errs + 1;
        end
        if (d0 !== 8'h6D || d1 !== 8'hB2) begin
            $display("FAIL: ring got %02x %02x, want 6D B2", d0, d1);
            errs = errs + 1;
        end
        if (errs == 0)
            $display("PASS: I2C target {mode} ({n_instr} instrs, f_core={rv.F_CLK_MHZ:g} MHz): tLOW=%0.0f tHIGH=%0.0f tSU;DAT=%0.0f ns; 0x33-W NACK, 0x52-R NACK, 0x52-W ACK x2 data 6D B2, NACK after; stretch=%0.1f ns; tVD;ACK max=%0.1f ns, tVD;DAT(release) max=%0.1f ns (limit %0.0f); ACK setup min=%0.1f ns", T_LOW, T_HIGH, T_SU_DAT, st_addr_meas, max_ack_vd, max_rel_vd, T_VD, min_su_ack);
        else
            $display("FAIL: I2C target {mode}: %0d timing/protocol errors", errs);
        $finish;
    end
"""
    return rv.run_sv_test(f"pf_i2c_{mode.split()[0].replace('+', 'p').lower()}", body)


def test_i2c_target() -> Tuple[bool, str]:
    ok_all, lines = True, []
    for mode, m in I2C_MODES.items():
        ok, out = _i2c_case(mode, m)
        ok_all = ok_all and ok
        lines.append(_first_lines(out))
    return ok_all, "\n".join(lines)


# ---------------------------------------------------------------------------
# 3. SWD host against an ADIv5 target model
# ---------------------------------------------------------------------------
# ADIv5 (IHI0031) serial wire line timing: the host writes SWDIO on the falling edge
# of SWCLK, the target writes SWDIO on the rising edge, and both read on the rising
# edge. Target model parameters: SWDIO input setup/hold vs SWCLK rising edge, and
# output hold/valid after SWCLK rising edge. Between output hold and output valid the
# target drives the inverted bit, so a host sampling in that window reads wrong data.
SWCLK_HZ = 10e6
SWD_T_SU, SWD_T_HD = 4.0, 4.0          # ns, target input setup / hold
SWD_TCO_MIN, SWD_TCO_MAX = 2.0, 30.0   # ns, target output hold / valid after SWCLK rise


def _swd_case(tag: str, idcode: int, bad_parity: bool) -> Tuple[bool, str]:
    p = pfp.swd_read_idcode_host(swclk_hz=SWCLK_HZ, clk_hz=CLK_HZ, lane=0)
    hc = pfp.swd_half_period_clks(SWCLK_HZ, CLK_HZ)
    n_instr = len(p.assemble_words())
    assert n_instr <= 48, f"SWD host too large: {n_instr}"
    half_ns = hc * T_CLK_NS
    par = bin(idcode).count("1") & 1
    sent_par = par ^ (1 if bad_parity else 0)
    body = f"""
    localparam real T_SU = {SWD_T_SU}, T_HD = {SWD_T_HD}, TCO_MIN = {SWD_TCO_MIN}, TCO_MAX = {SWD_TCO_MAX};
    localparam real HALF = {half_ns};
    integer errs = 0, cyc = 0, n_fall = 0;
    reg peer_en = 0, resp_ok = 0;
    reg [7:0]  swd_req = 0;
    reg [31:0] swd_id  = 32'h{idcode:08x};
    reg [2:0]  swd_ack = 3'b001;
    reg        swd_par = 1'b{sent_par};
    realtime t_io_chg = 0, t_rise = 0, t_fall = 0, t_prev_rise = -1;
    realtime hi_min = 1.0e9, hi_max = 0, lo_min = 1.0e9, lo_max = 0;
    reg [7:0] b_ack, b0, b1, b2, b3, b_par;

    always @(uio_in[1]) t_io_chg = $realtime;
    always @(uio_oe[1] or ext_oe[1]) if (uio_oe[1] && ext_oe[1]) begin
        $display("FAIL: SWDIO contention (host and target both driving) at %0t", $realtime);
        errs = errs + 1;
    end

    // SWCLK phase measurement (every phase after the first rising edge)
    always @(negedge uio_in[0]) if (peer_en && cyc > 0) begin
        t_fall = $realtime; n_fall = n_fall + 1;
        if (t_fall - t_rise < hi_min) hi_min = t_fall - t_rise;
        if (t_fall - t_rise > hi_max) hi_max = t_fall - t_rise;
    end

    // Target bit to launch on rising edge n (n counts from 1)
    function automatic [1:0] tgt_bit(input integer n);   // {{drive, value}}
        begin
            if (!resp_ok)            tgt_bit = 2'b00;
            else if (n >= 9  && n <= 11) tgt_bit = {{1'b1, swd_ack[n - 9]}};
            else if (n >= 12 && n <= 43) tgt_bit = {{1'b1, swd_id[n - 12]}};
            else if (n == 44)        tgt_bit = {{1'b1, swd_par}};
            else                     tgt_bit = 2'b00;
        end
    endfunction

    always @(posedge uio_in[0]) if (peer_en) begin : tgt
        reg [1:0] nb;
        t_rise = $realtime;
        if (cyc > 0) begin
            if (t_rise - t_fall < lo_min) lo_min = t_rise - t_fall;
            if (t_rise - t_fall > lo_max) lo_max = t_rise - t_fall;
        end
        cyc = cyc + 1;
        if (cyc <= 8) begin
            // Target samples the host request on the rising edge. Evaluated T_HD after the
            // edge so a change in the same time step as the edge counts as a violation:
            // SWDIO must not move from T_SU before to T_HD after the rising edge.
            #(T_HD);
            if (uio_oe[1] !== 1'b1) begin $display("FAIL: host not driving SWDIO for request bit %0d", cyc - 1); errs = errs + 1; end
            if (t_io_chg >= t_rise) begin
                $display("FAIL: request bit %0d hold violated (SWDIO changed %0.1f ns after SWCLK rise, need >= %0.1f)", cyc - 1, t_io_chg - t_rise, T_HD); errs = errs + 1;
            end else if (t_rise - t_io_chg < T_SU) begin
                $display("FAIL: request bit %0d setup %0.1f ns < %0.1f", cyc - 1, t_rise - t_io_chg, T_SU); errs = errs + 1;
            end
            swd_req[cyc - 1] = uio_in[1];
        end else begin
            if (cyc == 9)   // full request seen: Start, APnDP=0, RnW=1, A[3:2]=0, parity, Stop, Park
                resp_ok = (swd_req[0] == 1'b1) && (swd_req[1] == 1'b0) && (swd_req[2] == 1'b1) &&
                          (swd_req[4:3] == 2'b00) && (swd_req[5] == ^swd_req[4:1]) &&
                          (swd_req[6] == 1'b0) && (swd_req[7] == 1'b1);
            nb = tgt_bit(cyc);
            #(TCO_MIN);
            if (nb[1]) begin
                ext_oe[1] = 1'b1; ext_drv[1] = ~nb[0];   // output in transition
                #(TCO_MAX - TCO_MIN);
                ext_drv[1] = nb[0];                      // valid
            end else begin
                ext_oe[1] = 1'b0;                        // target released (turnaround)
            end
        end
    end

    initial begin
        #(200_000);
        $display("FAIL: SWD watchdog timeout");
        $finish;
    end

    initial begin
        do_reset();
        pullup_mask = 8'b0000_0010;     // SWDIO pull-up
        {rv.sv_cmd_lines(p.to_commands())}
        host_push_byte(8'hA5);
        peer_en = 1;
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128):08x});
        host_pop_byte(b_ack);
        host_pop_byte(b0); host_pop_byte(b1); host_pop_byte(b2); host_pop_byte(b3);
        host_pop_byte(b_par);
        #(20 * HALF);
        if (cyc !== 46) begin $display("FAIL: %0d SWCLK cycles, want 46 (8 req + TRN + 3 ACK + 32 data + parity + TRN)", cyc); errs = errs + 1; end
        if (uio_oe[1] !== 1'b1 || ext_oe[1] !== 1'b0) begin $display("FAIL: host did not reclaim SWDIO (host oe=%b target oe=%b)", uio_oe[1], ext_oe[1]); errs = errs + 1; end
        if (swd_req !== 8'hA5 || !resp_ok) begin $display("FAIL: SWD request got %02x exp A5", swd_req); errs = errs + 1; end
        if (b_ack !== 8'h20) begin $display("FAIL: SWD ACK byte %02x exp 20 (ACK=OK in [7:5])", b_ack); errs = errs + 1; end
        if ({{b3, b2, b1, b0}} !== swd_id) begin $display("FAIL: SWD IDCODE got %08x exp %08x", {{b3, b2, b1, b0}}, swd_id); errs = errs + 1; end
        if (b_par[6:0] !== 7'd0 || b_par[7] !== swd_par) begin $display("FAIL: SWD parity byte %02x exp %02x", b_par, {{swd_par, 7'd0}}); errs = errs + 1; end
        if (hi_min < HALF - 0.01 || hi_max > HALF + 0.01 || lo_min < HALF - 0.01 || lo_max > HALF + 0.01) begin
            $display("FAIL: SWCLK high %0.2f..%0.2f low %0.2f..%0.2f ns, want %0.2f", hi_min, hi_max, lo_min, lo_max, HALF);
            errs = errs + 1;
        end
        if (errs == 0) begin
            if ((b_par[7] == ^{{b3, b2, b1, b0}}) == {0 if bad_parity else 1})
                $display("PASS: SWD host {tag} ({n_instr} instrs, f_core={rv.F_CLK_MHZ:g} MHz): SWCLK %0.3f MHz (high %0.2f..%0.2f, low %0.2f..%0.2f ns), req=A5 -> TRN -> ACK=OK -> IDCODE=%08x parity=%0d -> %s", 1000.0 / (2.0 * HALF), hi_min, hi_max, lo_min, lo_max, {{b3, b2, b1, b0}}, b_par[7], {'"host parity check FLAGS the error"' if bad_parity else '"host parity check OK"'});
            else
                $display("FAIL: SWD {tag}: host parity check gave the wrong verdict (parity bit %0d, IDCODE %08x)", b_par[7], {{b3, b2, b1, b0}});
        end else
            $display("FAIL: SWD host {tag}: %0d errors", errs);
        $finish;
    end
"""
    return rv.run_sv_test(f"pf_swd_{tag}", body)


def test_swd_host() -> Tuple[bool, str]:
    ok1, out1 = _swd_case("good_parity", 0x2BA01477, bad_parity=False)   # Cortex-M4 SW-DP IDCODE
    ok2, out2 = _swd_case("bad_parity", 0x0BC11477, bad_parity=True)     # Cortex-M0+ SW-DP IDCODE, parity flipped
    return ok1 and ok2, _first_lines(out1) + "\n" + _first_lines(out2)


# ---------------------------------------------------------------------------
# 4. USB 2.0 Low-Speed DATA0 -> ACK responder
# ---------------------------------------------------------------------------
USB_T_BIT = 1e9 / pfp.USB_LS_BIT_HZ       # 666.667 ns
USB_RATE_TOL = 0.015                       # LS device data rate +-1.5 % (USB 2.0 Table 7-9)
USB_TA_MIN, USB_TA_MAX = 2.0, 6.5          # device response inter-packet delay, bit times (7.1.18)
USB_EOP_MIN, USB_EOP_MAX = 1250.0, 1500.0  # LS source SE0 of EOP, ns (Table 7-10)


def _usb_expected_reply() -> List[int]:
    return rv.encode_usb_nrzi_symbols(bytes([0xD2]), full_speed=False)


def _usb_case(tag: str, frame: bytes, expect_ack: bool, host_rate_err: float, phase_ns: float) -> Tuple[bool, str]:
    p = pfp.usb_ls_ack_responder(clk_hz=CLK_HZ, lane=0)
    n_instr = len(p.assemble_words())
    assert n_instr <= 48, f"USB LS responder too large: {n_instr}"
    syms = rv.encode_usb_nrzi_symbols(frame, full_speed=False)
    exp = _usb_expected_reply()
    assert len(exp) == 19
    # Expected transitions of the reply: (bit index from SOP, symbol); index 0 = first J->K
    trans: List[Tuple[int, int]] = []
    prev = 0b10
    for i, s in enumerate(exp):
        if s != prev:
            trans.append((i, s))
        prev = s
    trans.append((len(exp), -1))  # release (end of the J bit)
    t_host = USB_T_BIT / (1.0 + host_rate_err)
    sym_sv = "\n".join(f"        tx_syms[{i}] = 2'd{s};" for i, s in enumerate(syms))
    tr_sv = "\n".join(f"        tr_idx[{k}] = {n}; tr_sym[{k}] = {s if s >= 0 else 4};" for k, (n, s) in enumerate(trans))
    body = f"""
    localparam real T_BIT = {USB_T_BIT}, T_HOST = {t_host}, PHASE = {phase_ns};
    localparam real RATE_TOL = {USB_RATE_TOL}, TA_MIN = {USB_TA_MIN}, TA_MAX = {USB_TA_MAX};
    localparam real EOP_MIN = {USB_EOP_MIN}, EOP_MAX = {USB_EOP_MAX};
    localparam integer NTR = {len(trans)};
    reg [1:0] tx_syms [0:{len(syms) - 1}];
    integer tr_idx [0:NTR - 1];
    integer tr_sym [0:NTR - 1];
    realtime ev_t [0:63];
    integer  ev_s [0:63];
    integer i, k, n_ev = 0, n_drive = 0, drove_clks = 0, errs = 0;
    reg host_tx = 0, mon = 0;
    realtime t_eop_j = 0, t_oe_on = 0, t_sop = 0, err_ns, max_err = 0, ta, eop_w, avg_bit, cell_ns;
    real max_cell_err = 0;

    always @(uio_oe[1:0] or ext_oe[1:0]) if (uio_oe[1:0] != 2'b00 && ext_oe[1:0] != 2'b00) begin
        $display("FAIL: D+/D- contention: device drives while host drives at %0t", $realtime);
        errs = errs + 1;
    end
    always @(uio_oe[1:0]) if (mon) begin
        if (uio_oe[1:0] == 2'b11) begin n_drive = n_drive + 1; t_oe_on = $realtime; end
        else if (uio_oe[1:0] != 2'b00) begin $display("FAIL: device drove only one of D+/D- (oe=%b)", uio_oe[1:0]); errs = errs + 1; end
        else if (n_ev < 64) begin ev_t[n_ev] = $realtime; ev_s[n_ev] = 4; n_ev = n_ev + 1; end
    end
    always @(uio_out[1:0]) if (mon && uio_oe[1:0] == 2'b11 && n_ev < 64) begin
        ev_t[n_ev] = $realtime; ev_s[n_ev] = uio_out[1:0]; n_ev = n_ev + 1;
    end
    always @(posedge clk) if (mon && uio_oe[1:0] != 2'b00) drove_clks = drove_clks + 1;

    initial begin
        #(2_000_000);
        $display("FAIL: USB watchdog timeout");
        $finish;
    end

    initial begin
{sym_sv}
{tr_sv}
        do_reset();
        pullup_mask = 8'b0000_0010;      // LS device pull-up on D- -> idle J
        {rv.sv_cmd_lines(p.to_commands() + [a.status_sel_cmd(1)])}
        send_cmd(32'h{a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True):08x});
        repeat (10) @(posedge clk);
        mon = 1;
        #(PHASE);
        // Host packet in real time; the bit clock is unrelated to the device core clock.
        ext_oe[1:0] = 2'b11;
        for (i = 0; i < {len(syms)}; i = i + 1) begin
            ext_drv[1:0] = tx_syms[i];
            if (i == {len(syms) - 1}) t_eop_j = $realtime;   // SE0 -> J of the host EOP
            #(T_HOST);
        end
        ext_oe[1:0] = 2'b00;             // host back to Hi-Z after 1 bit of J
        #(40 * T_BIT);
        if ({1 if expect_ack else 0}) begin
            if (stat0 !== 1'b1) begin $display("FAIL: crc_ok=%b for a valid DATA0", stat0); errs = errs + 1; end
            if (n_drive != 1) begin $display("FAIL: device drove the bus %0d times, want 1", n_drive); errs = errs + 1; end
            // events: ev[0] = first J->K (SOP); expect NTR events matching the transition list
            if (n_ev != NTR) begin
                $display("FAIL: reply has %0d line events, want %0d", n_ev, NTR); errs = errs + 1;
            end else begin
                t_sop = ev_t[0];
                for (k = 0; k < NTR; k = k + 1) begin
                    if (ev_s[k] != tr_sym[k]) begin
                        $display("FAIL: reply event %0d symbol %0d, want %0d (bit %0d)", k, ev_s[k], tr_sym[k], tr_idx[k]); errs = errs + 1;
                    end
                    err_ns = ev_t[k] - (t_sop + tr_idx[k] * T_BIT);
                    if (err_ns < 0) err_ns = -err_ns;
                    if (err_ns > max_err) max_err = err_ns;
                    if (err_ns > RATE_TOL * tr_idx[k] * T_BIT) begin
                        $display("FAIL: reply edge at bit %0d off by %0.2f ns from the SOP grid (limit %0.2f = 1.5%%)", tr_idx[k], err_ns, RATE_TOL * tr_idx[k] * T_BIT); errs = errs + 1;
                    end
                    if (k > 0) begin
                        // every run of L equal bits must last L bit times +-1.5 %
                        cell_ns = (ev_t[k] - ev_t[k - 1]) / (tr_idx[k] - tr_idx[k - 1]);
                        if (cell_ns / T_BIT - 1.0 > max_cell_err) max_cell_err = cell_ns / T_BIT - 1.0;
                        if (1.0 - cell_ns / T_BIT > max_cell_err) max_cell_err = 1.0 - cell_ns / T_BIT;
                        if (cell_ns < T_BIT * (1.0 - RATE_TOL) || cell_ns > T_BIT * (1.0 + RATE_TOL)) begin
                            $display("FAIL: reply bits %0d..%0d last %0.2f ns per bit, want %0.2f +-1.5%%", tr_idx[k - 1], tr_idx[k] - 1, cell_ns, T_BIT); errs = errs + 1;
                        end
                    end
                end
                ta = (t_sop - t_eop_j) / T_BIT;
                if (ta < TA_MIN || ta > TA_MAX) begin
                    $display("FAIL: turnaround %0.1f ns = %0.3f bit times, want %0.1f..%0.1f", t_sop - t_eop_j, ta, TA_MIN, TA_MAX); errs = errs + 1;
                end
                eop_w = ev_t[NTR - 2] - ev_t[NTR - 3];       // SE0 -> J of the reply EOP
                if (eop_w < EOP_MIN || eop_w > EOP_MAX) begin
                    $display("FAIL: reply SE0 %0.1f ns, want %0.0f..%0.0f", eop_w, EOP_MIN, EOP_MAX); errs = errs + 1;
                end
                avg_bit = (ev_t[NTR - 3] - t_sop) / 16.0;   // SYNC+PID = 16 bits
                if (errs == 0)
                    $display("PASS: USB LS {tag} ({n_instr} instrs, f_core={rv.F_CLK_MHZ:g} MHz, host %+0.2f%%): CRC16 OK -> ACK 19 syms; bit %0.3f ns (%0.4f Mb/s, err %0.3f%%, max SOP-grid edge err %0.3f ns, worst bit cell %0.3f%%); turnaround %0.1f ns = %0.3f bits (2..6.5); J pre-drive %0.1f ns; EOP SE0 %0.1f ns, J %0.1f ns", avg_bit, 1000.0 / avg_bit, 100.0 * (T_BIT / avg_bit - 1.0), max_err, 100.0 * max_cell_err, t_sop - t_eop_j, ta, t_sop - t_oe_on, eop_w, ev_t[NTR - 1] - ev_t[NTR - 2]);
            end
        end else begin
            if (drove_clks != 0 || n_drive != 0 || stat0 !== 1'b0) begin
                $display("FAIL: corrupted DATA0 must stay silent (drove=%0d clks, %0d drives, crc_ok=%b)", drove_clks, n_drive, stat0); errs = errs + 1;
            end else
                $display("PASS: USB LS {tag}: 1-bit corrupted DATA0 -> crc_ok=0 -> 0 clocks driven over %0.1f us after EOP", 40 * T_BIT / 1000.0);
        end
        if (errs != 0) $display("FAIL: USB LS {tag}: %0d errors", errs);
        $finish;
    end
""".replace("host %+0.2f%%", f"host {host_rate_err * 100:+.2f}%%")
    return rv.run_sv_test(f"pf_usbls_{tag}", body)


def test_usb_ls_ack_responder() -> Tuple[bool, str]:
    payload = bytes([0xFF, 0x3C, 0xA5, 0x5A])          # 0xFF forces a stuffed bit
    crc = rv.crc16_usb(payload)
    good = bytes([0xC3]) + payload + bytes([crc & 0xFF, (crc >> 8) & 0xFF])
    bad = bytearray(good)
    bad[2] ^= 0x08
    cases = [
        ("good_nominal", good, True, 0.0, 7.3),
        ("good_host_fast_0p05", good, True, +0.0005, 3.1),
        ("good_host_slow_0p05", good, True, -0.0005, 11.9),
        ("good_host_fast_1p5", good, True, +0.015, 5.0),
        ("good_host_slow_1p5", good, True, -0.015, 13.4),
        ("bad_crc", bytes(bad), False, 0.0, 7.3),
    ]
    ok_all, lines = True, []
    for tag, frame, exp, rate, phase in cases:
        ok, out = _usb_case(tag, frame, exp, rate, phase)
        ok_all = ok_all and ok
        lines.append(_first_lines(out))
    return ok_all, "\n".join(lines)


def main() -> int:
    tests = [
        ("RTL Freeze Immutability (rtl-freeze-v1)", check_rtl_immutable),
        ("Post-Freeze Open-Drain I2C Target (Sm/Fm/Fm+)", test_i2c_target),
        ("Post-Freeze ARM SWD Host (10 MHz SWCLK)", test_swd_host),
        ("Post-Freeze USB LS DATA0->ACK Responder (1.5 Mb/s)", test_usb_ls_ack_responder),
    ]
    results = []
    all_ok = True
    for name, fn in tests:
        ok, detail = fn()
        all_ok = all_ok and ok
        results.append({"test": name, "pass": ok, "f_core_mhz": rv.F_CLK_MHZ, "detail": detail})
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        for ln in detail.splitlines():
            print(f"       {ln}")

    out_path = ROOT / "test" / "post_freeze_results.json"
    out_path.write_text(json.dumps(results, indent=2) + "\n")
    print(f"\nSaved post-freeze proof results to {out_path}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
