# iCE40UP5K-SG48 sonar timer: sim, build, timing/size report, pcf check.
export PATH := $(HOME)/tools/oss-cad-suite/bin:$(HOME)/.local/bin:$(PATH)
SHELL := /bin/bash
.SHELLFLAGS := -eo pipefail -c
PY := /usr/bin/python3
RTL := $(wildcard rtl/*.v)

.PHONY: sim build report pcf check clean

sim: $(RTL) $(wildcard tb/*.v)
	@mkdir -p build
	iverilog -g2012 -Wall -o build/tb.vvp $(wildcard tb/*.v) $(RTL)
	vvp -N build/tb.vvp | tee build/tb.log
	@grep -qx 'TB PASS' build/tb.log || { echo "sim: no 'TB PASS' line in build/tb.log"; exit 1; }

build: build/top.bin

build/top.json: $(RTL)
	@mkdir -p build
	yosys -q -l build/yosys.log -p 'synth_ice40 -top top -json build/top.json; tee -q -o build/yosys_stat.json stat -json' $(RTL)

# --freq 12: constrain to the real 12 MHz oscillator; report.py demands 2x headroom on top.
# --seed 1: placement is seed-dependent, so a fixed seed makes Fmax reproducible run to run.
build/top.asc: build/top.json rover.pcf
	nextpnr-ice40 -q --up5k --package sg48 --pcf rover.pcf --json build/top.json --asc build/top.asc \
	  --freq 12 --report build/nextpnr_report.json --seed 1 -l build/nextpnr.log

build/top.bin: build/top.asc
	icepack build/top.asc build/top.bin

report: build/top.bin
	$(PY) report.py

pcf:
	$(PY) check_pcf.py

check: sim build report pcf
	@echo "fpga check: OK"

clean:
	rm -rf build
