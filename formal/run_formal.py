#!/usr/bin/env python3
"""Run SymbiYosys unbounded formal proofs + negative mutation control."""

from __future__ import annotations
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CAD_BIN = Path(os.environ.get("OSS_CAD_BIN", "/Users/joshuaokolo/tools/oss-cad-suite/bin"))
SBY = str(CAD_BIN / "sby") if (CAD_BIN / "sby").exists() else (shutil.which("sby") or "sby")
ENV = dict(os.environ)
if CAD_BIN.exists():
    ENV["PATH"] = f"{CAD_BIN}:{ENV.get('PATH', '')}"


def run_sby(sby_file: Path, workdir: Path) -> tuple[bool, str]:
    r = subprocess.run(
        [SBY, "-f", "-d", str(workdir), str(sby_file)],
        cwd=str(sby_file.parent),
        env=ENV,
        capture_output=True,
        text=True,
        timeout=120,
    )
    out = (r.stdout + r.stderr).strip()
    ok = (r.returncode == 0) and ("PASS" in out)
    return ok, "\n".join(out.splitlines()[-12:])


def main() -> int:
    results = {}
    with tempfile.TemporaryDirectory(prefix="wf_formal_") as td:
        tdp = Path(td)

        # 1. Unbounded induction on 4-bank ownership-transfer ring
        ok_ring, log_ring = run_sby(ROOT / "formal" / "ring_prove.sby", tdp / "ring")
        print(f"[{'PASS' if ok_ring else 'FAIL'}] Formal Unbounded Induction: wf_ring_fabric\n{log_ring}\n")
        results["ring_prove"] = {"passed": ok_ring, "tail": log_ring}

        # 2. Unbounded induction on top-level pin safety & trigger ownership
        ok_top, log_top = run_sby(ROOT / "formal" / "top_safety.sby", tdp / "top")
        print(f"[{'PASS' if ok_top else 'FAIL'}] Formal Unbounded Induction: tt_um_joshua_wireforge safety\n{log_top}\n")
        results["top_safety"] = {"passed": ok_top, "tail": log_top}

        # 3. Negative mutation control: break !safe guard and verify SBY catches it!
        mut_dir = tdp / "mut"
        mut_dir.mkdir()
        for f in ("wf_cfg_port.v", "wf_trigger.v", "tt_um_joshua_wireforge.v"):
            shutil.copy(ROOT / "src" / f, mut_dir / f)
        shutil.copy(ROOT / "formal" / "sub_stubs.v", mut_dir / "sub_stubs.v")
        top_src = (mut_dir / "tt_um_joshua_wireforge.v").read_text()
        mutated = top_src.replace("assign uio_oe  = safe ? mux_uio_oe  : 8'd0;", "assign uio_oe  = mux_uio_oe;")
        assert mutated != top_src
        (mut_dir / "tt_um_joshua_wireforge.v").write_text(mutated)
        mut_sby = mut_dir / "mut_safety.sby"
        mut_sby.write_text(
            "[options]\nmode bmc\ndepth 4\nmulticlock on\n[engines]\nsmtbmc bitwuzla\n"
            "[script]\nread -formal wf_cfg_port.v wf_trigger.v sub_stubs.v tt_um_joshua_wireforge.v\n"
            "prep -top tt_um_joshua_wireforge\n[files]\n"
            "wf_cfg_port.v\nwf_trigger.v\nsub_stubs.v\ntt_um_joshua_wireforge.v\n"
        )
        ok_mut_raw, log_mut = run_sby(mut_sby, tdp / "mut_work")
        # Negative control PASSES if SBY catches the mutation (i.e., ok_mut_raw == False and FAIL in log)!
        caught = (not ok_mut_raw) and ("FAIL" in log_mut or "Assert failed" in log_mut)
        print(f"[{'PASS' if caught else 'FAIL'}] Negative Mutation Control (broken hard_stop caught)\n{log_mut}\n")
        results["negative_mutation_caught"] = {"passed": caught, "tail": log_mut}

    out_path = ROOT / "formal" / "formal_results.json"
    out_path.write_text(json.dumps(results, indent=2))
    all_ok = ok_ring and ok_top and caught
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
