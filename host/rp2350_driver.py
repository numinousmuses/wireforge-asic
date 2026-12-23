#!/usr/bin/env python3
"""WireForge Tiny Tapeout RP2350 Demo-Board Host Driver (MicroPython / Host-Sim).

Drives tt_um_joshua_wireforge on a real Tiny Tapeout RP2350 demo board:
  1. Boots in stepped-clock mode to send a single CMD_STATUS command enabling
     `slow_host_mode = 1` (2-FF edge-detected strobe/commit/TX/RX handshakes).
  2. Switches the RP2350 clock generator to full wire speed (60+ MHz) so BOTH
     Protocol Execution Cores run at full ASIC clock speed while MicroPython
     loads firmware, pushes TX bytes, pops RX bytes, and reads sticky hardware
     error telemetry (overrun, underrun, bit-stuff error, reflex error) cleanly!

Uses the Tiny Tapeout `ttboard.demoboard.DemoBoard` MicroPython API
(input_byte, output_byte, clock_project_once/stop/PWM, reset_project).
test/test.py::test_rp2350_driver_slow_host_spi runs this file unmodified against
the RTL (and the gate-level netlist under GATES=yes) through a fake DemoBoard
that inserts ~250 ns of host latency between pin accesses.
"""

from __future__ import annotations
from typing import Iterable, List, Optional


class WireForgeRP2350:
    """Host controller for WireForge on the Tiny Tapeout RP2350 demo board."""

    # CMD_STATUS (op=7) payload bits:
    #   [2:0] status_sel (0=done, 1=crc_ok, 2=trig/occ, 3=evt0, 4=err_any, 5=p0_ov/un, 6=p0_stf/rfx, 7=p1_err)
    #   [3]   slow_host_mode (1 = unified 2-FF phase-aligned edge-detected strobes while ASIC runs at 60+ MHz)
    #   [4]   err_clear (1-cycle clear pulse for sticky error flags)
    #   [5]   slow_host_we (1 = update slow_host_mode from bit [3]; 0 = preserve existing slow_host_mode)
    STATUS_DONE    = 0
    STATUS_CRC_OK  = 1
    STATUS_OCC     = 2
    STATUS_EVT0    = 3
    STATUS_ERR_ANY = 4
    STATUS_P0_RING = 5
    STATUS_P0_WIRE = 6
    STATUS_P1_ERR  = 7

    def __init__(self, tt_board, clk_hz: int = 60_000_000):
        self.tt = tt_board
        self.clk_hz = clk_hz
        self._slow_host = False

    def _set_ui(self, val: int) -> None:
        self.tt.input_byte = val & 0xFF

    def _get_uo(self) -> int:
        return int(self.tt.output_byte) & 0xFF

    def _pulse_step_clk(self, n: int = 1) -> None:
        for _ in range(n):
            self.tt.clock_project_once()

    def init_and_enable_slow_host(self) -> None:
        """Reset WireForge, enable slow_host_mode via stepped clock, then start full-speed clock.

        Note on RP2350: default sys_clk is 150 MHz, which divides cleanly to 50 MHz (150/3).
        To generate an exact 60 MHz PWM clock on RP2350, set `machine.freq(120_000_000)` first.
        """
        self.tt.clock_project_stop()
        self.tt.reset_project(True)
        self._set_ui(0)
        self._pulse_step_clk(6)
        self.tt.reset_project(False)
        self._pulse_step_clk(4)

        # Send 1 stepped command: CMD_STATUS(sel=0, slow_host_we=1, slow_host=1)
        cmd = (7 << 29) | (1 << 5) | (1 << 3)
        self._send_cmd_stepped(cmd)
        self._slow_host = True

        # Optional: if running on MicroPython RP2350 and clk_hz == 60 MHz, switch sys_clk to 120 MHz
        try:
            import machine  # type: ignore
            if self.clk_hz == 60_000_000 and machine.freq() == 150_000_000:
                machine.freq(120_000_000)
        except Exception:
            pass

        # Engage full-speed RP2350 PWM clock while host stays slow & glitch-free!
        self.tt.clock_project_PWM(self.clk_hz)

    def _send_cmd_stepped(self, word: int) -> None:
        """Send one 32-bit command in stepped-clock mode (9 clocks)."""
        for shift in range(28, -1, -4):
            nib = (word >> shift) & 0xF
            self._set_ui((1 << 6) | (1 << 4) | nib)
            self._pulse_step_clk(1)
        self._set_ui((1 << 6) | (1 << 5))
        self._pulse_step_clk(1)
        self._set_ui(0)
        self._pulse_step_clk(1)

    def send_cmd(self, word: int) -> None:
        """Send one 32-bit command via 4-bit nibble port (edge-detected in slow_host_mode)."""
        if not self._slow_host:
            self._send_cmd_stepped(word)
            return
        for shift in range(28, -1, -4):
            nib = (word >> shift) & 0xF
            # Present nibble with strobe=0 first so ui_in[3:0] settles before rising edge!
            self._set_ui((1 << 6) | nib)
            self._set_ui((1 << 6) | (1 << 4) | nib)
            self._set_ui((1 << 6) | nib)
        # Rising-edge commit pulse
        self._set_ui((1 << 6) | (1 << 5))
        self._set_ui(1 << 6)
        self._set_ui(0)

    def load_commands(self, cmds: Iterable[int]) -> None:
        for w in cmds:
            self.send_cmd(w)

    def hard_stop(self, enable: bool = True) -> None:
        """Assert/release async hardware tri-state kill-switch (ui_in[7])."""
        self._set_ui((1 << 7) if enable else 0)

    def push_bytes(self, data: bytes, timeout_polls: int = 10_000) -> None:
        """Stream bytes into the active ownership ring via 4-bit edge-detected handshakes."""
        for b in data:
            for nib in ((b >> 4) & 0xF, b & 0xF):
                for _ in range(timeout_polls):
                    if (self._get_uo() >> 4) & 1:  # host_tx_ready
                        break
                else:
                    raise TimeoutError("WireForge TX ring full (host_tx_ready=0)")
                self._set_ui(nib)
                self._set_ui((1 << 4) | nib)
                self._set_ui(nib)
        self._set_ui(0)

    def pop_bytes(self, count: int, timeout_polls: int = 10_000, settle_reads: int = 4) -> bytes:
        """Read `count` bytes from the active ownership ring via 4-bit edge-detected handshakes.

        `settle_reads` performs dummy output_byte reads after deasserting ui_in[5] so that
        fast compiled/PIO hosts (or slow bringup clocks) never re-sample uo_out[3:0] before
        the 2-FF synchronizer + 1-cycle FWFT advance has updated host_rx_nibble.
        """
        out: List[int] = []
        for _ in range(count):
            nibs = []
            for _half in range(2):
                for _ in range(timeout_polls):
                    uo = self._get_uo()
                    if (uo >> 5) & 1:  # host_rx_valid
                        nibs.append(uo & 0xF)
                        break
                else:
                    raise TimeoutError(f"WireForge RX ring empty after {len(out)} bytes")
                # Rising-edge pop strobe on ui_in[5], then settle >=4 cycles before polling next nibble
                self._set_ui(0)
                self._set_ui(1 << 5)
                self._set_ui(0)
                for _ in range(settle_reads):
                    self._get_uo()
            out.append((nibs[0] << 4) | nibs[1])
        return bytes(out)

    def read_status(self, sel: int, clear_errors: bool = False) -> int:
        """Select uo_out[7:6] telemetry channel (preserving slow_host_mode) and return 2-bit value."""
        cmd = (7 << 29) | (int(clear_errors) << 4) | (sel & 7)
        self.send_cmd(cmd)
        return (self._get_uo() >> 6) & 0x3

    def read_diagnostics(self) -> dict:
        """Read full hardware status + sticky error telemetry from both cores."""
        done = self.read_status(self.STATUS_DONE)
        crc  = self.read_status(self.STATUS_CRC_OK)
        err  = self.read_status(self.STATUS_ERR_ANY)
        p0r  = self.read_status(self.STATUS_P0_RING)
        p0w  = self.read_status(self.STATUS_P0_WIRE)
        p1e  = self.read_status(self.STATUS_P1_ERR)
        return {
            "pec0_done": bool(done & 1),
            "pec1_done": bool((done >> 1) & 1),
            "pec0_crc_ok": bool(crc & 1),
            "pec1_crc_ok": bool((crc >> 1) & 1),
            "pec0_err_any": bool(err & 1),
            "pec1_err_any": bool((err >> 1) & 1),
            "pec0_tx_underrun": bool(p0r & 1),
            "pec0_rx_overrun": bool((p0r >> 1) & 1),
            "pec0_reflex_err": bool(p0w & 1),
            "pec0_stuff_err": bool((p0w >> 1) & 1),
            "pec1_ring_err": bool(p1e & 1),
            "pec1_wire_err": bool((p1e >> 1) & 1),
        }
