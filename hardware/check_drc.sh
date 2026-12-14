#!/usr/bin/env bash
# Phase-4 board check: ERC clean, DRC with schematic parity has 0 errors, 0 unconnected,
# 0 parity issues. Warnings do not fail it (each is justified in README, Routing).
set -euo pipefail
cd "$(dirname "$0")/kicad"
kicad-cli sch erc --severity-all --exit-code-violations -o /tmp/rover_erc.rpt rover.kicad_sch >/dev/null
json=/tmp/rover_drc.json
kicad-cli pcb drc --schematic-parity --severity-error --format json -o "$json" rover.kicad_pcb >/dev/null
python3 - "$json" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
bad = {k: r.get(k, []) for k in ("violations", "unconnected_items", "schematic_parity")}
for k, items in bad.items():
    for v in items:
        print(f"{k}: {v['type']}: {v['description']} [" +
              "; ".join(i["description"] for i in v.get("items", [])) + "]")
if any(bad.values()):
    sys.exit("DRC FAILED: " + ", ".join(f"{len(v)} {k}" for k, v in bad.items()))
print("ERC clean; DRC clean: 0 errors, 0 unconnected, 0 parity issues")
PY
