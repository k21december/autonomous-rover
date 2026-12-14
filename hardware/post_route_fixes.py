#!/usr/bin/env python3
"""Post-route steps after hardware/autoroute.py: ground pours, then silkscreen clean-up.

1. Bottom-layer pours (replaced on every run):
   - GND (logic) under the left half: ESP32, sensor headers, buck. Gives the 3.3 V
     circuits a low-impedance return plane.
   - GND_MOT under the right half: TB6612s, bulk cap, motor headers, plus the strip along
     the bottom edge to the battery connector J1.
   The two pours are separated by a 1 mm gap and only meet through net tie NT2 at the
   battery entry (star point), so motor return current never flows under the ESP32.
   Freerouting already connected every GND/GND_MOT pad with tracks, so the pours add
   copper in parallel; they do not make the connections DRC counts.
2. Starved thermal reliefs (tracks cutting a pad's spokes off the pour) become solid
   zone connections for those pads only.
3. Silkscreen: every reference designator kicad-cli DRC flags (silk_overlap,
   silk_over_copper, silk_edge_clearance) moves to the first clear spot around its
   footprint (0 then 90 deg, 1.0 then 0.8 mm text). If nothing is clear it is hidden on
   silk; it stays on the fab layer and in the position file.

Usage: python3 hardware/post_route_fixes.py
"""
import json, os, re, subprocess, sys, tempfile
import pcbnew

PCB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kicad", "rover.kicad_pcb")
mm = pcbnew.FromMM

# Board is 100..180 x 100..160 mm in KiCad page coordinates (see place.py).
POURS = {
    "/GND": [(100, 100), (144, 100), (144, 148), (137, 148), (137, 160), (100, 160)],
    "/GND_MOT": [(145, 100), (180, 100), (180, 160), (138, 160), (138, 149), (145, 149)],
}


def add_pours(b):
    for z in list(b.Zones()):
        if not z.GetIsRuleArea():
            b.Delete(z)  # Remove() leaves dangling SWIG objects in the 9.0 bindings
    for net, pts in POURS.items():
        z = pcbnew.ZONE(b)
        z.SetLayer(pcbnew.B_Cu)
        z.SetNet(b.FindNet(net))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)  # reliefs on through-hole pads only
        z.SetThermalReliefGap(mm(0.5))
        z.SetThermalReliefSpokeWidth(mm(0.5))
        z.SetLocalClearance(mm(0.3))
        z.SetMinThickness(mm(0.25))
        ol = z.Outline()
        ol.NewOutline()
        for x, y in pts:
            ol.Append(mm(x), mm(y))
        b.Add(z)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())


def drc():
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, "drc.json")
        subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "-o", out, PCB],
                       check=True, capture_output=True)
        return json.load(open(out))["violations"]


def found(violations, kind, pattern):
    return sorted({m for v in violations if v["type"].startswith(kind) for i in v["items"]
                   for m in re.findall(pattern, i["description"])})


def obstacles(b, skip, silk):
    cu = pcbnew.F_Cu if silk == pcbnew.F_SilkS else pcbnew.B_Cu
    boxes = []
    for f in b.GetFootprints():
        boxes += [p.GetBoundingBox() for p in f.Pads() if p.IsOnLayer(cu)]
        boxes += [g.GetBoundingBox() for g in f.GraphicalItems() if g.GetLayer() == silk]
        boxes += [t.GetBoundingBox() for t in (f.Reference(), f.Value())
                  if t is not skip and t.IsVisible() and t.GetLayer() == silk]
    for bx in boxes:
        bx.Inflate(mm(0.15))  # mask expansion + silk-to-pad margin
    return boxes


def place(b, f, edge):
    txt = f.Reference()
    body = f.GetBoundingBox(False)
    obs = obstacles(b, txt, txt.GetLayer())
    cx, cy = body.GetCenter().x, body.GetCenter().y
    for size in (1.0, 0.8):
        txt.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
        txt.SetTextThickness(mm(size * 0.15))
        for ang in (0, 90):
            txt.SetTextAngleDegrees(ang)
            tb = txt.GetBoundingBox()
            hw, hh, gap = tb.GetWidth() // 2, tb.GetHeight() // 2, mm(0.2)
            for x, y in ((cx, body.GetTop() - hh - gap), (cx, body.GetBottom() + hh + gap),
                         (body.GetLeft() - hw - gap, cy), (body.GetRight() + hw + gap, cy)):
                txt.SetPosition(pcbnew.VECTOR2I(int(x), int(y)))
                tb = txt.GetBoundingBox()
                if edge.Contains(tb) and not any(tb.Intersects(o) for o in obs):
                    return "moved"
    txt.SetVisible(False)
    return "hidden on silk"


def main():
    b = pcbnew.LoadBoard(PCB)
    if not any(t.GetClass() == "PCB_TRACK" for t in b.GetTracks()):
        sys.exit("board has no tracks: run hardware/autoroute.py first")
    add_pours(b)
    pcbnew.SaveBoard(PCB, b)
    print("pours: GND and GND_MOT on B.Cu, filled")

    # Starved thermals: tracks cut a pad's relief spokes off from the main pour. Those pads
    # (header ground pins) get a solid connection instead; still hand-solderable on 1 oz copper.
    # Each refill can shift islands, so repeat until DRC reports none (bounded).
    for _ in range(5):
        starved = found(drc(), "starved_thermal", r"PTH pad (\S+) \[[^]]*\] of (\S+)")
        if not starved:
            break
        b = pcbnew.LoadBoard(PCB)
        for pad, ref in starved:
            p = next(p for p in b.FindFootprintByReference(ref).Pads() if p.GetNumber() == pad)
            p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
            print(f"{ref} pad {pad}: solid zone connection")
        pcbnew.ZONE_FILLER(b).Fill(b.Zones())
        pcbnew.SaveBoard(PCB, b)

    refs = found(drc(), "silk", r"Reference field of (\S+)")
    b = pcbnew.LoadBoard(PCB)
    edge = b.GetBoardEdgesBoundingBox()
    edge.Inflate(-mm(0.3))
    for ref in refs:
        print(ref, place(b, b.FindFootprintByReference(ref), edge))
    pcbnew.SaveBoard(PCB, b)


if __name__ == "__main__":
    main()
