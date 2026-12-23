#!/usr/bin/env python3
"""Synthesize WireForge to official IHP 130nm SG13CMOS5L slow & typical Liberty libraries.

Produces exact mapped standard-cell area (um^2), 8x4 Tiny Tapeout utilization %,
FF count, and ABC static timing (stime) critical-path delay in ps!
"""

from __future__ import annotations
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
_CAD_BIN = Path(os.environ["OSS_CAD_BIN"]) if os.environ.get("OSS_CAD_BIN") else None
YOSYS = str(_CAD_BIN / "yosys") if _CAD_BIN and (_CAD_BIN / "yosys").exists() else (shutil.which("yosys") or "yosys")
PDK = os.environ.get("PDK", "ihp-sg13cmos5l")


def find_liberty(lib_name: str) -> Path:
    """Look for a liberty file in synth/ first, then in $PDK_ROOT/$PDK/libs.ref."""
    candidates = [ROOT / "synth" / lib_name]
    if os.environ.get("PDK_ROOT"):
        cell_prefix = PDK.removeprefix("ihp-")
        candidates.append(Path(os.environ["PDK_ROOT"]) / PDK / "libs.ref" / f"{cell_prefix}_stdcell" / "lib" / lib_name)
    for c in candidates:
        if c.exists():
            return c
    raise SystemExit(
        f"Liberty file {lib_name} not found. Looked in:\n  " + "\n  ".join(map(str, candidates)) +
        "\nSet PDK_ROOT to a directory containing ihp-sg13cmos5l (for example `pip install ciel && ciel enable --pdk-family ihp-sg13cmos5l <version>`, then PDK_ROOT=~/.ciel/ciel/ihp-sg13/versions/<version>), or copy the .lib into synth/."
    )
TT_8X4_CORE_UM2 = 1_225_257.0  # Exact Tiny Tapeout 8x4 IHP SG13CMOS5L tile area (1724.16 x 710.64 um)

RTL_FILES = " ".join(
    str(ROOT / "src" / f)
    for f in [
        "wf_cfg_port.v",
        "wf_trigger.v",
        "wf_ring_fabric.v",
        "wf_pec.v",
        "tt_um_joshua_wireforge.v",
    ]
)


def synth_corner(name: str, lib_name: str, target_ps: int) -> dict:
    lib = find_liberty(lib_name)
    log = ROOT / "synth" / f"{name}_report.log"
    net = ROOT / "synth" / f"wireforge_{name}.v"
    script = f"""
read_verilog {RTL_FILES}
hierarchy -check -top tt_um_joshua_wireforge
synth -top tt_um_joshua_wireforge -flatten
dfflibmap -liberty {lib}
abc -D {target_ps} -script +strash;&get,-n;&dch,-f;&nf,-D,{target_ps};&put;buffer,-N,8;topo;stime -liberty {lib}
clean -purge
stat -liberty {lib}
write_verilog -noattr {net}
"""
    r = subprocess.run([YOSYS, "-l", str(log), "-p", script], capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"Yosys failed for {name}:\n{r.stderr[-1000:]}")
    txt = log.read_text()

    area_m = re.findall(r"Chip area for module '\\tt_um_joshua_wireforge':\s*([\d.]+)", txt)
    seq_m = re.findall(r"of which used for sequential elements:\s*([\d.]+)\s*\(([\d.]+)%\)", txt)
    ff_m = re.findall(r"(\d+)\s+[\d.E+-]+\s+sg13cmos5l_dfrbpq_1", txt)
    cell_m = re.findall(r"(\d+)\s+[\d.E+-]+\s+cells", txt)
    # ABC stime reports: "WireLoad = "none"  Gates = ... Area = ... Delay = XXXX.XX ps"
    delay_m = re.findall(r"Delay\s*=\s*([\d.]+)\s*ps", txt)

    area = float(area_m[-1]) if area_m else 0.0
    seq_area = float(seq_m[-1][0]) if seq_m else 0.0
    ff_cnt = int(ff_m[-1]) if ff_m else 0
    cells = int(cell_m[-1]) if cell_m else 0
    delay_ps = float(delay_m[-1]) if delay_m else 0.0

    return {
        "corner": name,
        "liberty": lib_name,
        "stdcell_area_um2": round(area, 2),
        "seq_area_um2": round(seq_area, 2),
        "tt_8x4_preroute_util_pct": round(100.0 * area / TT_8X4_CORE_UM2, 2),
        "flip_flops": ff_cnt,
        "total_cells": cells,
        # ABC's longest combinational path with no wires, clock-to-Q, setup or
        # clock skew. It is a logic-depth indicator, not an fmax. Signoff timing
        # comes from OpenROAD/OpenSTA in the Tiny Tapeout gds flow.
        "abc_comb_delay_ps": delay_ps,
    }


def main() -> int:
    slow = synth_corner("slow_1p08V_125C", "sg13cmos5l_stdcell_slow_1p08V_125C.lib", 8000)
    typ = synth_corner("typ_1p20V_25C", "sg13cmos5l_stdcell_typ_1p20V_25C.lib", 6000)
    summary = {"corners": [slow, typ]}
    out = ROOT / "synth" / "synth_summary.json"
    out.write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
