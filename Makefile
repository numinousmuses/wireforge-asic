# WireForge ASIC — Master Build, Verification, Benchmark & Synthesis Makefile
PYTHON ?= python3

.PHONY: all stats verify cocotb demos bench formal synth clean

all: stats verify demos bench formal synth

stats:
	$(PYTHON) firmware/wf_protocols.py

verify:
	$(PYTHON) test/run_verification.py

cocotb:
	$(MAKE) -C test clean && $(MAKE) -C test

demos:
	$(PYTHON) demos/run_demos.py

bench:
	$(PYTHON) benchmarks/run_benchmarks.py

formal:
	$(PYTHON) formal/run_formal.py

synth:
	$(PYTHON) synth/run_synth.py

clean:
	rm -f synth/*_report.log synth/wireforge_*.v
