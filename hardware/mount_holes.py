#!/usr/bin/env python3
"""Write hardware/out/mount_holes.json for the chassis phase (read by mechanical/).

Origin is the board's lower-left corner, +x right, +y up (KiCad's page frame has +y down,
so y is flipped). Units mm. Holes are the MountingHole_3.2mm_M3 footprints.
"""
import json, os
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
b = pcbnew.LoadBoard(os.path.join(HERE, "kicad", "rover.kicad_pcb"))
mm = lambda v: round(pcbnew.ToMM(v), 3)
edge = [d for d in b.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]
pts = [p for d in edge for p in (d.GetStart(), d.GetEnd())]  # endpoints exclude line width
x0, x1 = min(p.x for p in pts), max(p.x for p in pts)
y0, y1 = min(p.y for p in pts), max(p.y for p in pts)
holes = []
for f in sorted(b.GetFootprints(), key=lambda f: f.GetReference()):
    if str(f.GetFPID().GetLibItemName()).startswith("MountingHole"):
        pad = next(iter(f.Pads()))
        c = f.GetPosition()
        holes.append({"ref": f.GetReference(), "x": mm(c.x - x0), "y": mm(y1 - c.y),
                      "drill": mm(pad.GetDrillSize().x)})
out = {"units": "mm", "origin": "board lower-left corner, +x right, +y up",
       "board": {"width": mm(x1 - x0), "height": mm(y1 - y0), "thickness": mm(b.GetDesignSettings().GetBoardThickness())},
       "holes": holes}
assert len(holes) == 4 and all(0 < h["x"] < out["board"]["width"] and
                               0 < h["y"] < out["board"]["height"] for h in holes), out
os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
json.dump(out, open(os.path.join(HERE, "out", "mount_holes.json"), "w"), indent=2)
print(json.dumps(out))
