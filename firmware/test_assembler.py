#!/usr/bin/env python3
"""Unit tests for the WireForge assembler and protocol catalog."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import wf_asm as a
import wf_protocols as proto


class TestWireForgeAssembler(unittest.TestCase):
    def test_all_catalog_protocols_fit_imem(self):
        cat = proto.catalog()
        self.assertGreaterEqual(len(cat), 15)
        for name, prog in cat.items():
            words = prog.assemble_words()
            cmds = prog.to_commands()
            self.assertGreater(len(words), 0, name)
            self.assertLessEqual(len(words), 48, name)
            for w in words:
                self.assertTrue(0 <= w < (1 << 20), f"{name}: word {w:#x}")
            for c in cmds:
                self.assertTrue(0 <= c < (1 << 32), f"{name}: cmd {c:#x}")

    def test_spi_is_two_instructions(self):
        for mode in range(4):
            p = proto.spi_stream_controller(mode=mode)
            self.assertEqual(len(p.assemble_words()), 2)
            self.assertEqual(p.stats()["loader_clocks_4bit"], 45)

    def test_bridge_pair_assembles(self):
        p0, p1 = proto.bridge_uart_to_spi(10)
        self.assertEqual(p0.lane, 0)
        self.assertEqual(p1.lane, 1)
        self.assertLessEqual(len(p0.assemble_words()), 12)
        self.assertEqual(len(p1.assemble_words()), 2)

    def test_imem_overflow_raises(self):
        p = a.LaneProgram()
        for _ in range(48):
            p.nop()
        with self.assertRaises(ValueError):
            p.nop()


if __name__ == "__main__":
    unittest.main()
