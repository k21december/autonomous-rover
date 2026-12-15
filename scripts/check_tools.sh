#!/usr/bin/env bash
# Phase 0 check: every v2 engine is installed. Prints versions, exits 1 if any is missing.
set -uo pipefail
source "$(dirname "$0")/env.sh"
miss=0
v() {  # v NAME 'version command'
  if command -v "$1" >/dev/null 2>&1; then printf '%-20s %s\n' "$1" "$(bash -c "$2" 2>&1 | grep -m1 -E '[0-9]+\.[0-9]+|[0-9]{8}' | head -c 100)"
  else printf '%-20s MISSING\n' "$1"; miss=1; fi
}
v yosys              'yosys -V'
v nextpnr-ice40      'nextpnr-ice40 --version'
v icepack            'echo oss-cad-suite $(cat $HOME/tools/oss-cad-suite/VERSION)'
v iverilog           'iverilog -V'
v ngspice            'ngspice -v'
v qemu-system-xtensa 'qemu-system-xtensa --version'
v kicad-cli          'kicad-cli --version'
v pio                'pio --version'
v cmake              'cmake --version'
v python3            'python3 --version'
v java               'java -version'
if command -v qemu-system-xtensa >/dev/null && ! qemu-system-xtensa -M help | grep -q '^esp32 '; then echo "qemu has no esp32 machine"; miss=1; fi
((miss)) && { echo "check_tools: MISSING engines"; exit 1; }
echo "check_tools: all engines present"
