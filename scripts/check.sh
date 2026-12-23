#!/usr/bin/env bash
# Runs every phase check in order and prints a STEP / RESULT table.
# Exit 0 only if every step passes. A step is SKIP only when its tool is not installed,
# and any SKIP still fails the run unless ALLOW_SKIP=1.
# Logs: build/check-logs/<step>.log. Writes nothing tracked by git.
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:$PATH"   # pio's installer puts it here
source scripts/env.sh                  # oss-cad-suite (yosys, nextpnr, iverilog) for the fpga step
LOG=build/check-logs
mkdir -p "$LOG"

names=() results=()
step() {  # step NAME TOOL 'shell command'
  local name=$1 tool=$2 cmd=$3
  names+=("$name")
  if ! command -v "$tool" >/dev/null 2>&1; then
    results+=("SKIP ($tool not installed)"); echo "== $name: SKIP, $tool not installed"; return
  fi
  echo "== $name"
  local t0=$SECONDS
  # each step in its own strict shell, so a failure in the middle of a chain is not swallowed
  if bash -euo pipefail -c "$cmd" >"$LOG/$name.log" 2>&1; then
    results+=("PASS ($((SECONDS - t0)) s)")
  else
    results+=("FAIL ($((SECONDS - t0)) s)"); tail -n 40 "$LOG/$name.log"
  fi
}

# Phase 1: control core, simulator, record/replay
step build    cmake   'cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j'
step ctest    ctest   'ctest --test-dir build --output-on-failure'
step replay   cmake   './build/rover_sim --map sim/maps/map01.json --seed 1 --record build/check_rec.csv
                       ./build/rover_sim --replay build/check_rec.csv'
# Phase 2: firmware compiles (never uploaded), benchmark thresholds, committed results are reproducible
step firmware pio     'pio run -e esp32dev'
step bench    python3 './build/rover_sim --bench --assert --json build/bench.json
                       python3 scripts/check_bench.py build/bench.json
                       python3 scripts/check_bench.py results/bench.json
                       python3 -c "import json, sys
a, b = (json.load(open(p)) for p in sys.argv[1:])
key = lambda d: (d[\"params_fnv\"], d[\"overall\"], d[\"maps\"])
sys.exit(key(a) != key(b) and \"fresh bench differs from results/bench.json: rerun the bench and commit it\")" build/bench.json results/bench.json'
# Phases 3-4: schematic, layout, routed board, fab outputs
step erc      kicad-cli 'bash hardware/check_erc.sh'
step layout   kicad-cli 'hardware/check_layout.py'
step drc      kicad-cli 'bash hardware/check_drc.sh'
step fab      python3 'cd hardware/out
                       for f in gerbers/rover-{F_Cu.gtl,B_Cu.gbl,F_Mask.gts,B_Mask.gbs,F_Silkscreen.gto,Edge_Cuts.gm1,PTH.drl,NPTH.drl} \
                                bom.csv rover-pos.csv rover-schematic.pdf rover-pcb-top.svg mount_holes.json; do
                         test -s "$f" || { echo "missing or empty: hardware/out/$f"; exit 1; }
                       done
                       python3 -c "import json; h = json.load(open(\"mount_holes.json\")); assert len(h[\"holes\"]) == 4, h"'
# Phase 5: chassis (offline check of the committed live Onshape report)
step mechanical python3 'python3 -m pytest -q mechanical/tests && python3 mechanical/check_fit.py'
# v2 Phase 2: FPGA testbench, bitstream, size/Fmax asserts, pcf vs netlist; fresh summary must equal the committed one
step fpga     yosys   'make -C fpga check
                       diff fpga/build/summary.json results/fpga_summary.json'
# v2 Phase 5: ngspice ripple reproduces results/ripple.json; noise bench reproduces results/noise.json
step noise    ngspice 'make -C power check && python3 scripts/check_noise.py'
# Phase 6: README numbers match the JSON reports and a fresh ERC/DRC
step readme   kicad-cli 'python3 scripts/check_readme.py'

echo
printf '%-12s %s\n' STEP RESULT
printf '%-12s %s\n' ---- ------
fail=0 skip=0
for i in "${!names[@]}"; do
  printf '%-12s %s\n' "${names[$i]}" "${results[$i]}"
  case ${results[$i]} in FAIL*) fail=1 ;; SKIP*) skip=1 ;; esac
done
if ((fail)); then echo "check.sh: FAILED (logs in $LOG/)"; exit 1; fi
if ((skip)) && [[ ${ALLOW_SKIP:-0} != 1 ]]; then echo "check.sh: steps skipped (set ALLOW_SKIP=1 to accept)"; exit 1; fi
if ((skip)); then echo "check.sh: passed, with skipped steps (ALLOW_SKIP=1)"; else echo "check.sh: all steps passed"; fi
