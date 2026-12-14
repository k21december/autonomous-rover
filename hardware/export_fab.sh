#!/usr/bin/env bash
# Regenerates fab outputs from the KiCad sources into hardware/out/:
#   gerbers/  Gerbers + Excellon drill (PTH/NPTH) + drill map
#   bom.csv, rover-pos.csv, rover-schematic.pdf, rover-pcb-top.svg, rover-pcb-bottom.svg
#   mount_holes.json  board size and M3 hole centres for the chassis phase
# Outputs are for human review only. Nothing here orders, uploads or quotes anything.
set -euo pipefail
cd "$(dirname "$0")"
PCB=kicad/rover.kicad_pcb
SCH=kicad/rover.kicad_sch
rm -rf out && mkdir -p out/gerbers   # no stale files from an older revision
kicad-cli pcb export gerbers --subtract-soldermask -o out/gerbers/ \
  --layers F.Cu,B.Cu,F.Mask,B.Mask,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,Edge.Cuts "$PCB"
kicad-cli pcb export drill --format excellon --excellon-separate-th \
  --generate-map --map-format gerberx2 -o out/gerbers/ "$PCB"
kicad-cli pcb export pos --format csv --units mm --side both --exclude-dnp -o out/rover-pos.csv "$PCB"
kicad-cli sch export bom --fields 'Reference,${QUANTITY},Value,Footprint' \
  --labels 'Refs,Qty,Value,Footprint' --group-by Value,Footprint \
  --ref-range-delimiter '' --exclude-dnp -o out/bom.csv "$SCH"
sed -i '/MountingHole/d;/NetTie/d' out/bom.csv   # holes are drilled and net ties are copper, not parts
kicad-cli sch export pdf -o out/rover-schematic.pdf "$SCH"
kicad-cli pcb export svg --mode-single --exclude-drawing-sheet --fit-page-to-board \
  --layers F.Cu,F.Silkscreen,F.Mask,Edge.Cuts -o out/rover-pcb-top.svg "$PCB"
kicad-cli pcb export svg --mode-single --exclude-drawing-sheet --fit-page-to-board --mirror \
  --layers B.Cu,B.Silkscreen,B.Mask,Edge.Cuts -o out/rover-pcb-bottom.svg "$PCB"
python3 mount_holes.py
ls out out/gerbers
