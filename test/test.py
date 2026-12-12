"""Tiny Tapeout RTL & Gate-Level (GATES=yes) cocotb verification for WireForge.

Drives ONLY the top-level tt_um_joshua_wireforge external pins (no internal hierarchy
probing) so the exact same suite validates both RTL and post-PnR gate-level netlists!
"""

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "firmware"))
import wf_asm as a
import wf_protocols as proto


async def send_cfg_cmd(dut, word: int):
    """Stream one 32-bit command via the 4-bit nibble loader (ui_in[6]=1)."""
    for shift in range(28, -1, -4):
        nib = (word >> shift) & 0xF
        dut.ui_in.value = (1 << 6) | (1 << 4) | nib
        await RisingEdge(dut.clk)
    # Commit pulse
    dut.ui_in.value = (1 << 6) | (1 << 5)
    await RisingEdge(dut.clk)
    dut.ui_in.value = (1 << 6)
    await RisingEdge(dut.clk)


async def reset_dut(dut):
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)


@cocotb.test()
async def test_reset_and_hard_stop_safety(dut):
    """Verify uio_oe == 0 under reset AND immediate async hard-stop inhibit."""
    cocotb.start_soon(Clock(dut.clk, 16.6, unit="ns").start())  # 60 MHz
    await reset_dut(dut)
    assert int(dut.uio_oe.value) == 0, f"uio_oe must be 0 after reset, got {dut.uio_oe.value}"

    # Load SPI Mode 0 on PEC0 (sets uio_oe[1:0] = 2'b11 when running)
    prog = proto.spi_stream_controller(mode=0, lane=0)
    for cmd in prog.to_commands():
        await send_cfg_cmd(dut, cmd)
    await send_cfg_cmd(dut, a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True))
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 3)
    assert (int(dut.uio_oe.value) & 0x3) == 0x3, f"Expected PEC0 driving SCLK+MOSI, got oe={int(dut.uio_oe.value):02x}"

    # Assert async hard-stop (ui_in[7]=1): uio_oe MUST drop to 0 immediately (combinational kill-switch)!
    dut.ui_in.value = (1 << 7)
    await Timer(2, unit="ns")
    assert int(dut.uio_oe.value) == 0, f"Hard-stop failed to tri-state uio_oe immediately! got {int(dut.uio_oe.value):02x}"


@cocotb.test()
async def test_spi_mode0_full_duplex_pins_only(dut):
    """Load SPI Mode 0 firmware through pins and stream 4 full-duplex bytes against a Python SPI peer."""
    cocotb.start_soon(Clock(dut.clk, 16.6, unit="ns").start())  # 60 MHz
    await reset_dut(dut)

    prog = proto.spi_stream_controller(mode=0, lane=0, sync_bypass=True)
    for cmd in prog.to_commands():
        await send_cfg_cmd(dut, cmd)
    await send_cfg_cmd(dut, a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True))
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 2)

    tx_bytes = [0xA5, 0x3C, 0x7E, 0x19]
    slave_tx = [0x5A, 0xC3, 0x81, 0xE6]
    slave_rx = []

    # Concurrent SPI Mode 0 slave peer operating strictly on uio_out[0]=SCLK, uio_out[1]=MOSI, uio_in[2]=MISO
    async def spi_slave_peer():
        prev_sclk = 0
        for b_idx in range(len(slave_tx)):
            rx_val = 0
            tx_val = slave_tx[b_idx]
            bit_pos = 7
            # Present MSB before first rising edge
            dut.uio_in.value = ((tx_val >> 7) & 1) << 2
            while bit_pos >= 0:
                await RisingEdge(dut.clk)
                await Timer(1, unit="ns")
                cur_sclk = int(dut.uio_out.value) & 1
                mosi = (int(dut.uio_out.value) >> 1) & 1
                if cur_sclk == 1 and prev_sclk == 0:
                    rx_val = (rx_val << 1) | mosi
                    bit_pos -= 1
                elif cur_sclk == 0 and prev_sclk == 1 and bit_pos >= 0:
                    dut.uio_in.value = ((tx_val >> bit_pos) & 1) << 2
                prev_sclk = cur_sclk
            slave_rx.append(rx_val)

    peer_task = cocotb.start_soon(spi_slave_peer())

    # Push 4 TX bytes via 4-bit host nibble port (high nibble then low nibble)
    tx_nibs = []
    for b in tx_bytes:
        tx_nibs.append((b >> 4) & 0xF)
        tx_nibs.append(b & 0xF)

    rx_nibs = []
    tx_i = 0
    for _ in range(400):
        tx_v = 1 if tx_i < len(tx_nibs) else 0
        tx_n = tx_nibs[tx_i] if tx_v else 0
        rx_r = 1 if len(rx_nibs) < len(tx_nibs) else 0
        dut.ui_in.value = (rx_r << 5) | (tx_v << 4) | tx_n
        await Timer(1, unit="ns")
        uo = int(dut.uo_out.value)
        tx_ready = (uo >> 4) & 1
        rx_valid = (uo >> 5) & 1
        rx_nib = uo & 0xF
        await RisingEdge(dut.clk)
        if tx_v and tx_ready:
            tx_i += 1
        if rx_r and rx_valid:
            rx_nibs.append(rx_nib)
        if tx_i == len(tx_nibs) and len(rx_nibs) == len(tx_nibs):
            break

    dut.ui_in.value = 0
    await peer_task

    host_rx = [(rx_nibs[2 * i] << 4) | rx_nibs[2 * i + 1] for i in range(len(tx_bytes))]
    assert slave_rx == tx_bytes, f"SPI MOSI mismatch: got {[hex(x) for x in slave_rx]} exp {[hex(x) for x in tx_bytes]}"
    assert host_rx == slave_tx, f"SPI MISO mismatch: got {[hex(x) for x in host_rx]} exp {[hex(x) for x in slave_tx]}"


@cocotb.test()
async def test_slow_host_and_telemetry_pins_only(dut):
    """Verify slow_host_mode (multi-cycle async RP2350 strobes) & sticky telemetry strictly via external pins."""
    cocotb.start_soon(Clock(dut.clk, 16.6, unit="ns").start())  # 60 MHz
    await reset_dut(dut)

    # Enable slow_host_mode=1 using 1 fast command
    await send_cfg_cmd(dut, a.status_sel_cmd(0, slow_host=True))
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 4)

    async def send_cmd_slow(word: int):
        for shift in range(28, -1, -4):
            nib = (word >> shift) & 0xF
            dut.ui_in.value = (1 << 6) | nib
            await ClockCycles(dut.clk, 3)
            dut.ui_in.value = (1 << 6) | (1 << 4) | nib
            await ClockCycles(dut.clk, 6)  # held HIGH 6 clocks (must count as 1 nibble!)
            dut.ui_in.value = (1 << 6) | nib
            await ClockCycles(dut.clk, 3)
        dut.ui_in.value = (1 << 6) | (1 << 5)
        await ClockCycles(dut.clk, 6)
        dut.ui_in.value = (1 << 6)  # drop commit before dropping cfg_mode
        await ClockCycles(dut.clk, 3)
        dut.ui_in.value = 0
        await ClockCycles(dut.clk, 3)

    # Load tiny program that triggers sticky tx_underrun (RING_PULL_NOBLOCK on empty ring) then halts
    prog = a.LaneProgram(lane=0)
    prog.cfg_mode(slot_mode=a.SLOT_RX_ONLY, shift_lsb=False)
    prog.cfg_init(pc=0, val=0, oe=0)
    prog.ring_op(a.RING_PULL_NOBLOCK)
    prog.halt()
    for cmd in prog.to_commands():
        await send_cmd_slow(cmd)
    await send_cmd_slow(a.global_ctrl_cmd(pec0_run=True, ring_mode=a.RING_UNIFIED_128, ring_flush=True))
    await ClockCycles(dut.clk, 10)

    # Read status_sel=0 (done) WITHOUT passing slow_host -> verifies slow_host_mode is preserved!
    await send_cmd_slow(a.status_sel_cmd(0))
    await Timer(1, unit="ns")
    assert ((int(dut.uo_out.value) >> 6) & 1) == 1, f"Expected pec0_done=1, got uo={int(dut.uo_out.value):02x}"

    # Read status_sel=5 ({rx_overrun, tx_underrun}) -> tx_underrun (uo_out[6]) == 1
    await send_cmd_slow(a.status_sel_cmd(5))
    await Timer(1, unit="ns")
    assert ((int(dut.uo_out.value) >> 6) & 3) == 1, f"Expected tx_underrun=1, got uo={int(dut.uo_out.value):02x}"

    # Clear sticky errors with err_clear=True -> must return to 0!
    await send_cmd_slow(a.status_sel_cmd(5, err_clear=True))
    await ClockCycles(dut.clk, 2)
    await Timer(1, unit="ns")
    assert ((int(dut.uo_out.value) >> 6) & 3) == 0, f"Expected errors cleared, got uo={int(dut.uo_out.value):02x}"
