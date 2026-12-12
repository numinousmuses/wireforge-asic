#!/usr/bin/env python3
"""WireForge Assembler, Command Encoder & Static Timing Analyzer.

Zero external dependencies (Python 3 standard library only).
Encodes 20-bit WireForge PEC instructions, 12-bit Direct Reflex Table entries,
configuration registers, and 32-bit 4-bit-nibble host loader commands.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Union

# ---------------------------------------------------------------------------
# Command Port Encoding (32-bit word: [31:29]=op, [28:22]=addr, [21:0]=data)
# ---------------------------------------------------------------------------
CMD_IMEM0   = 0
CMD_IMEM1   = 1
CMD_REFLEX  = 2
CMD_CFG     = 3
CMD_GLOBAL  = 4
CMD_PUSH    = 5
CMD_SHADOW  = 6
CMD_STATUS  = 7

# Per-lane Config Register Addresses (addr = (lane << 4) | reg)
CFG_CDR       = 0
CFG_CRC_POLY0 = 1
CFG_CRC_POLY1 = 2
CFG_CRC_SEED0 = 3
CFG_CRC_SEED1 = 4
CFG_MODE      = 5
CFG_PINS      = 6
CFG_INIT      = 7
CFG_MATCH     = 8
CFG_CRC_MAG0  = 9
CFG_CRC_MAG1  = 10

# Slot modes
SLOT_DUPLEX  = 0
SLOT_TX_ONLY = 1
SLOT_RX_ONLY = 2

# Ring modes
RING_UNIFIED_128 = 0
RING_SPLIT_64    = 1
RING_BRIDGE_0TO1 = 2
RING_BRIDGE_BI   = 3

# Trigger modes
TRIG_OFF       = 0
TRIG_ASYNC_2FF = 1
TRIG_DUAL_EDGE = 2
TRIG_SYNC_FAST = 3

# CRC widths
CRC_5  = 0
CRC_8  = 1
CRC_15 = 2
CRC_16 = 3
CRC_32 = 4

# JMP conditions
JMP_ALWAYS        = 0
JMP_X_ZERO        = 1
JMP_X_DEC         = 2
JMP_Y_ZERO        = 3
JMP_Y_DEC         = 4
JMP_PIN0_HI       = 5
JMP_PIN0_LO       = 6
JMP_PIN1_HI       = 7
JMP_PIN1_LO       = 8
JMP_PIN2_HI       = 9
JMP_PIN2_LO       = 10
JMP_PIN3_HI       = 11
JMP_PIN3_LO       = 12
JMP_OSR_EMPTY     = 13
JMP_ISR_FULL      = 14
JMP_TX_AVAIL      = 15
JMP_CRC_OK        = 16
JMP_STUFF_HIT     = 17
JMP_MATCH_HIT     = 18
JMP_ERR_FLAG      = 19
JMP_PEER_EVT      = 20
JMP_TX_NOT_AVAIL  = 21
JMP_ISR_NOT_FULL  = 22
JMP_OSR_NOT_EMPTY = 23

# WAIT sources
WAIT_PIN_LVL  = 0
WAIT_PIN_EDGE = 1
WAIT_CDR_MID  = 2
WAIT_CDR_END  = 3
WAIT_TX_RDY   = 4
WAIT_RX_SPC   = 5
WAIT_PEER_SIG = 6
WAIT_PIN_MASK = 7

# OUT destinations
OUT_PINS_VAL = 0
OUT_PINS_OD  = 1
OUT_PINDIRS  = 2
OUT_X        = 3
OUT_Y        = 4
OUT_NRZI     = 5
OUT_MANCH    = 6
OUT_NULL     = 7

# IN sources
IN_PINS   = 0
IN_X      = 1
IN_Y      = 2
IN_ZERO   = 3
IN_ONE    = 4
IN_ALL    = 5
IN_CRC_LO = 6
IN_STATUS = 7

# SET destinations
SET_PINS_VAL    = 0
SET_PINS_OE     = 1
SET_X           = 2
SET_Y           = 3
SET_RSTATE      = 4
SET_CDR_RST     = 5
SET_PINS_VAL_HI = 6
SET_PINS_OE_HI  = 7

# RING sub-ops
RING_PULL         = 0
RING_PULL_NOBLOCK = 1
RING_PUSH         = 2
RING_PUSH_NOBLOCK = 3
RING_CLR_OSR      = 4
RING_CLR_ISR      = 5
RING_LOAD_IMM     = 6

# CRC_OP sub-ops
CRC_RESET    = 0
CRC_POP_OSR  = 1
CRC_CHECK    = 2
CRC_FEED_OSR = 3
CRC_FEED_ISR = 4


def pack_cmd(op: int, addr: int, data: int) -> int:
    if not (0 <= op < 8 and 0 <= addr < 128 and 0 <= data < (1 << 22)):
        raise ValueError(f"Command out of range: op={op}, addr={addr}, data={data:#x}")
    return (op << 29) | (addr << 22) | data


def pack_instr(op: int, imm: int, side: Optional[int] = None, delay: int = 0) -> int:
    if not (0 <= op < 16 and 0 <= imm < 2048 and 0 <= delay < 8):
        raise ValueError(f"Instr field out of range: op={op}, imm={imm:#x}, delay={delay}")
    side_bits = 0 if side is None else (2 | (side & 1))
    return (op << 16) | (side_bits << 14) | (delay << 11) | imm


def pack_reflex(
    nstate: int,
    emit: bool = False,
    bit: int = 0,
    err: bool = False,
    drive: bool = False,
    out_val: int = 0,
    oe: bool = False,
    exit_loop: bool = False,
    rst_ones: bool = False,
) -> int:
    return (
        (nstate & 3)
        | (int(emit) << 2)
        | ((bit & 1) << 3)
        | (int(err) << 4)
        | (int(drive) << 5)
        | ((out_val & 3) << 6)
        | (int(oe) << 8)
        | (int(exit_loop) << 9)
        | (int(rst_ones) << 10)
    )


def global_ctrl_cmd(
    pec0_run: bool = False,
    pec1_run: bool = False,
    ring_mode: int = RING_UNIFIED_128,
    host_lane_sel: int = 0,
    wide_pin_en: bool = False,
    trig_mode: int = TRIG_OFF,
    ring_flush: bool = False,
    hitless_arm: bool = False,
) -> int:
    val = (
        int(pec0_run)
        | (int(pec1_run) << 1)
        | ((ring_mode & 3) << 2)
        | ((host_lane_sel & 1) << 4)
        | (int(wide_pin_en) << 5)
        | ((trig_mode & 3) << 6)
        | (int(ring_flush) << 8)
        | (int(hitless_arm) << 9)
    )
    return pack_cmd(CMD_GLOBAL, 0, val)


def cfg_push_cmd(lane: int, byte: int) -> int:
    return pack_cmd(CMD_PUSH, lane & 1, byte & 0xFF)


def status_sel_cmd(sel: int, slow_host: Optional[bool] = None, err_clear: bool = False) -> int:
    val = (sel & 7) | (int(err_clear) << 4)
    if slow_host is not None:
        val |= (1 << 5) | (int(slow_host) << 3)
    return pack_cmd(CMD_STATUS, 0, val)


@dataclass
class LaneProgram:
    """Symbolic WireForge assembler for a single Protocol Execution Core."""

    lane: int = 0
    _ops: List[Tuple[str, tuple, dict]] = field(default_factory=list)
    _labels: Dict[str, int] = field(default_factory=dict)
    _reflex: Dict[int, int] = field(default_factory=dict)
    _cfgs: Dict[int, int] = field(default_factory=dict)

    def label(self, name: str) -> "LaneProgram":
        if name in self._labels:
            raise ValueError(f"Duplicate label: {name}")
        self._labels[name] = len(self._ops)
        return self

    def _add(self, kind: str, *args, **kwargs) -> "LaneProgram":
        if len(self._ops) >= 48:
            raise ValueError("PEC instruction memory limit (48 instructions) exceeded")
        self._ops.append((kind, args, kwargs))
        return self

    # --- Instructions ---
    def jmp(self, cond: int, target: Union[str, int], side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("JMP", cond, target, side=side, delay=delay)

    def wait_pin(self, pin: int, level: int, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        imm = (WAIT_PIN_LVL << 8) | ((level & 1) << 7) | ((pin & 7) << 4)
        return self._add("RAW", 1, imm, side=side, delay=delay)

    def wait_edge(self, pin: int, rising: bool, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        imm = (WAIT_PIN_EDGE << 8) | (int(rising) << 7) | ((pin & 7) << 4)
        return self._add("RAW", 1, imm, side=side, delay=delay)

    def wait_cdr_mid(self, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 1, WAIT_CDR_MID << 8, side=side, delay=delay)

    def wait_cdr_end(self, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 1, WAIT_CDR_END << 8, side=side, delay=delay)

    def wait_tx_rdy(self, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 1, WAIT_TX_RDY << 8, side=side, delay=delay)

    def wait_rx_spc(self, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 1, WAIT_RX_SPC << 8, side=side, delay=delay)

    def wait_peer(self, bit: int, level: int = 1, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        imm = (WAIT_PEER_SIG << 8) | ((level & 1) << 7) | ((bit & 3) << 4)
        return self._add("RAW", 1, imm, side=side, delay=delay)

    def wait_mask(self, mask: int, want: int, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        imm = (WAIT_PIN_MASK << 8) | ((want & 0xF) << 4) | (mask & 0xF)
        return self._add("RAW", 1, imm, side=side, delay=delay)

    def out(
        self,
        dst: int,
        width: int = 1,
        pin: int = 0,
        auto_pull: bool = False,
        crc: bool = False,
        stuff: bool = False,
        side: Optional[int] = None,
        delay: int = 0,
    ) -> "LaneProgram":
        wcode = {1: 0, 2: 1, 4: 2, 8: 3}[width]
        imm = (
            ((dst & 7) << 8)
            | (wcode << 6)
            | ((pin & 7) << 3)
            | (int(auto_pull) << 2)
            | (int(crc) << 1)
            | int(stuff)
        )
        return self._add("RAW", 2, imm, side=side, delay=delay)

    def inp(
        self,
        src: int = IN_PINS,
        width: int = 1,
        pin: int = 0,
        auto_push: bool = False,
        crc: bool = False,
        stuff: bool = False,
        side: Optional[int] = None,
        delay: int = 0,
    ) -> "LaneProgram":
        wcode = {1: 0, 2: 1, 4: 2, 8: 3}[width]
        imm = (
            ((src & 7) << 8)
            | (wcode << 6)
            | ((pin & 7) << 3)
            | (int(auto_push) << 2)
            | (int(crc) << 1)
            | int(stuff)
        )
        return self._add("RAW", 3, imm, side=side, delay=delay)

    def duplex(
        self,
        sample: bool,
        width: int = 1,
        wrap: bool = False,
        crc: bool = False,
        target: bool = False,
        ext_rising: bool = True,
        side: Optional[int] = None,
        delay: int = 0,
    ) -> "LaneProgram":
        wcode = {1: 0, 2: 1, 4: 2}[width]
        imm = (
            (int(sample) << 10)
            | (wcode << 8)
            | (int(wrap) << 7)
            | (int(crc) << 6)
            | (int(target) << 5)
            | (int(ext_rising) << 4)
        )
        return self._add("RAW", 4, imm, side=side, delay=delay)

    def ring_op(self, sub: int, imm8: int = 0, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        imm = ((imm8 & 0xFF) << 3) | (sub & 7)
        return self._add("RAW", 5, imm, side=side, delay=delay)

    def set_pins(self, mask: int, val: int, hi: bool = False, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        dst = SET_PINS_VAL_HI if hi else SET_PINS_VAL
        return self._add("RAW", 6, (dst << 8) | ((mask & 0xF) << 4) | (val & 0xF), side=side, delay=delay)

    def set_oe(self, mask: int, oe: int, hi: bool = False, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        dst = SET_PINS_OE_HI if hi else SET_PINS_OE
        return self._add("RAW", 6, (dst << 8) | ((mask & 0xF) << 4) | (oe & 0xF), side=side, delay=delay)

    def set_x(self, val: int, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 6, (SET_X << 8) | (val & 0xFF), side=side, delay=delay)

    def set_y(self, val: int, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 6, (SET_Y << 8) | (val & 0xFF), side=side, delay=delay)

    def set_rstate(self, st: int, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 6, (SET_RSTATE << 8) | (st & 3), side=side, delay=delay)

    def set_cdr(self, cnt: int = 0, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 6, (SET_CDR_RST << 8) | (cnt & 0xFF), side=side, delay=delay)

    def mov(self, dst: int, src: int, mod: int = 0, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        imm = ((dst & 7) << 8) | ((src & 7) << 5) | ((mod & 3) << 3)
        return self._add("RAW", 7, imm, side=side, delay=delay)

    def reflex_step(
        self,
        pin_base: int = 0,
        use_cdr: bool = False,
        auto_push: bool = False,
        crc: bool = False,
        stuff: bool = False,
        stay_loop: bool = True,
        exit_on_byte: bool = False,
        exit_on_match: bool = False,
        clr_on_match: bool = False,
        side: Optional[int] = None,
    ) -> "LaneProgram":
        imm = (
            (int(use_cdr) << 10)
            | (int(auto_push) << 9)
            | (int(crc) << 8)
            | (int(stuff) << 7)
            | (int(stay_loop) << 6)
            | (int(exit_on_byte) << 5)
            | (int(exit_on_match) << 4)
            | (int(clr_on_match) << 3)
            | (pin_base & 7)
        )
        return self._add("RAW", 8, imm, side=side, delay=0)

    def sleep(self, cycles: int, side: Optional[int] = None) -> "LaneProgram":
        # Total instruction cycles = cycles (1 exec cycle + (cycles - 1) delay)
        if cycles < 1 or cycles > 2048:
            raise ValueError(f"sleep cycles must be 1..2048, got {cycles}")
        return self._add("RAW", 9, cycles - 1, side=side, delay=0)

    def sleep_long(self, total_cycles: int) -> "LaneProgram":
        rem = total_cycles
        while rem > 0:
            chunk = min(rem, 2048)
            self.sleep(chunk)
            rem -= chunk
        return self

    def event(self, val: int, mask: Optional[int] = None, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        if mask is None:
            imm = val & 0xF
        else:
            imm = (1 << 10) | ((mask & 0xF) << 4) | (val & 0xF)
        return self._add("RAW", 10, imm, side=side, delay=delay)

    def crc_op(
        self,
        sub: int,
        invert: bool = False,
        tail7: bool = False,
        side: Optional[int] = None,
        delay: int = 0,
    ) -> "LaneProgram":
        return self._add("RAW", 11, (int(tail7) << 4) | (int(invert) << 3) | (sub & 7), side=side, delay=delay)

    def cfg_dyn(self, field_id: int, val: int, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 12, ((field_id & 7) << 8) | (val & 0xFF), side=side, delay=delay)

    def match(self, val: int, use_mask: bool = False, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 13, (int(use_mask) << 8) | (val & 0xFF), side=side, delay=delay)

    def nop(self, side: Optional[int] = None, delay: int = 0) -> "LaneProgram":
        return self._add("RAW", 14, 0, side=side, delay=delay)

    def halt(self, release_oe: bool = False, side: Optional[int] = None) -> "LaneProgram":
        return self._add("RAW", 15, int(release_oe), side=side, delay=0)

    # --- Reflex Table & Config Builders ---
    def set_reflex_entry(self, state: int, sym: int, word: int) -> "LaneProgram":
        idx = ((state & 3) << 2) | (sym & 3)
        self._reflex[idx] = word & 0xFFF
        return self

    def cfg_cdr(self, period: int, pin: int = 0, edge_en: bool = False) -> "LaneProgram":
        self._cfgs[CFG_CDR] = (int(edge_en) << 15) | ((pin & 7) << 12) | (period & 0xFFF)
        return self

    def cfg_crc(self, poly: int, seed: int, width: int, lsb_first: bool = True, magic: int = 0) -> "LaneProgram":
        self._cfgs[CFG_CRC_POLY0] = poly & 0xFFFF
        self._cfgs[CFG_CRC_POLY1] = (poly >> 16) & 0xFFFF
        self._cfgs[CFG_CRC_SEED0] = seed & 0xFFFF
        self._cfgs[CFG_CRC_SEED1] = (seed >> 16) & 0xFFFF
        self._cfgs[CFG_CRC_MAG0]  = magic & 0xFFFF
        self._cfgs[CFG_CRC_MAG1]  = (magic >> 16) & 0xFFFF
        cur = self._cfgs.get(CFG_MODE, 0)
        cur = (cur & ~0xF) | (int(lsb_first) << 3) | (width & 7)
        self._cfgs[CFG_MODE] = cur
        return self

    def cfg_mode(
        self,
        slot_mode: int = SLOT_DUPLEX,
        shift_lsb: bool = False,
        stuff_k: int = 0,
        stuff_pol_ones: bool = True,
        sync_bypass: bool = False,
        dup_delay: bool = False,
    ) -> "LaneProgram":
        cur = self._cfgs.get(CFG_MODE, 0)
        cur = (
            (cur & 0xF)
            | ((stuff_k & 7) << 4)
            | (int(shift_lsb) << 7)
            | ((slot_mode & 3) << 8)
            | (int(sync_bypass) << 10)
            | (int(stuff_pol_ones) << 11)
            | (int(dup_delay) << 12)
        )
        self._cfgs[CFG_MODE] = cur
        return self

    def cfg_pins(self, side_pin: int = 0, tx_pin: int = 1, rx_pin: int = 2) -> "LaneProgram":
        self._cfgs[CFG_PINS] = ((rx_pin & 7) << 6) | ((tx_pin & 7) << 3) | (side_pin & 7)
        return self

    def cfg_init(self, pc: int = 0, val: int = 0, oe: int = 0) -> "LaneProgram":
        self._cfgs[CFG_INIT] = ((oe & 0xF) << 10) | ((val & 0xF) << 6) | (pc & 0x3F)
        return self

    def cfg_match(self, val: int, mask: int = 0xFF) -> "LaneProgram":
        self._cfgs[CFG_MATCH] = ((mask & 0xFF) << 8) | (val & 0xFF)
        return self

    # --- Assemble to 20-bit words & 32-bit host loader commands ---
    def assemble_words(self) -> List[int]:
        words: List[int] = []
        for kind, args, kw in self._ops:
            if kind == "RAW":
                op, imm = args
                words.append(pack_instr(op, imm, side=kw.get("side"), delay=kw.get("delay", 0)))
            elif kind == "JMP":
                cond, target = args
                t_pc = self._labels[target] if isinstance(target, str) else target
                if not (0 <= t_pc < 48):
                    raise ValueError(f"Jump target {target} -> {t_pc} out of range")
                imm = ((cond & 0x1F) << 6) | (t_pc & 0x3F)
                words.append(pack_instr(0, imm, side=kw.get("side"), delay=kw.get("delay", 0)))
            else:
                raise ValueError(f"Unknown op kind: {kind}")
        return words

    def to_commands(self) -> List[int]:
        cmds: List[int] = []
        imem_op = CMD_IMEM0 if self.lane == 0 else CMD_IMEM1
        for addr, word in enumerate(self.assemble_words()):
            cmds.append(pack_cmd(imem_op, addr, word))
        for idx, rword in sorted(self._reflex.items()):
            cmds.append(pack_cmd(CMD_REFLEX, ((self.lane & 1) << 4) | idx, rword))
        for reg, val in sorted(self._cfgs.items()):
            cmds.append(pack_cmd(CMD_CFG, ((self.lane & 1) << 4) | reg, val))
        return cmds

    def stats(self) -> dict:
        words = self.assemble_words()
        cmds = self.to_commands()
        return {
            "lane": self.lane,
            "instructions": len(words),
            "imem_util_pct": round(100.0 * len(words) / 48.0, 1),
            "reflex_entries": len(self._reflex),
            "config_regs": len(self._cfgs),
            "loader_cmds": len(cmds),
            "loader_clocks_4bit": len(cmds) * 9,
        }
