#!/usr/bin/env python3
"""Post-route steps after hardware/autoroute.py: widen necked power tracks, ground pours,
starved thermals, silkscreen clean-up.

0. Widening: Freerouting's neck-down (needed to reach the TB6612's 0.4 mm SSOP pads) leaves
   some whole power runs at the 0.25 mm neck width. Each power/motor track below its
   net-class width is stepped up (class width, then 0.8/0.6/0.5/0.4 mm) and kicad-cli DRC
   reverts any segment that then violates clearance. Track paths are the router's; only
   widths change. The script prints the remaining narrow length per net.
1. Pours (replaced on every run):
   - GND (logic) under the left half: ESP32, sensor headers, buck. Gives the 3.3 V
     circuits a low-impedance return plane.
   - GND_MOT under the right half: TB6612s, bulk cap, motor headers, plus the strip along
     the bottom edge to the battery connector J1.
   The two pours are separated by a 1 mm gap and only meet through net tie NT2 at the
   battery entry (star point), so motor return current never flows under the ESP32.
   - VM on F.Cu over the motor half: with GND_MOT below it this is a supply/return plane
     pair for the drivers, and it parallels the VM runs the widening step could not widen
     (between the TB6612 pin rows).
   Freerouting already connected every pad with tracks, so the pours add copper in
   parallel; they do not make the connections DRC counts.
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
# (net, layer, outline). GND/GND_MOT on B.Cu, VM on F.Cu over the motor half only.
POURS = [
    ("/GND", pcbnew.B_Cu, [(100, 100), (144, 100), (144, 148), (137, 148), (137, 160), (100, 160)]),
    ("/GND_MOT", pcbnew.B_Cu, [(145, 100), (180, 100), (180, 160), (138, 160), (138, 149), (145, 149)]),
    ("/VM", pcbnew.F_Cu, [(145, 100), (180, 100), (180, 160), (145, 160)]),
]


def add_pours(b):
    for z in list(b.Zones()):
        if not z.GetIsRuleArea():
            b.Delete(z)  # Remove() leaves dangling SWIG objects in the 9.0 bindings
    for net, layer, pts in POURS:
        z = pcbnew.ZONE(b)
        z.SetLayer(layer)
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


CLEAR = {"clearance", "shorting_items", "copper_edge_clearance", "hole_clearance",
         "tracks_crossing", "solder_mask_bridge"}
STEPS = (1.0, 0.8, 0.6, 0.5, 0.4)


def widen():
    b = pcbnew.LoadBoard(PCB)
    for z in list(b.Zones()):
        if not z.GetIsRuleArea():
            b.Delete(z)  # judge widths without pours; they are re-added after
    ns = b.GetDesignSettings().m_NetSettings
    want = {}  # uuid -> list of widths still to try, widest first
    for t in b.GetTracks():
        if t.GetClass() != "PCB_TRACK" or t.IsLocked() or \
                t.GetNetClassName() not in ("Power", "Power3V3", "Motor"):
            continue
        cls = ns.GetNetClassByName(t.GetNetClassName()).GetTrackWidth()
        steps = [mm(w) for w in STEPS if t.GetWidth() < mm(w) <= cls]
        if steps:
            want[t.m_Uuid.AsString()] = (t.GetWidth(), steps)
    tried = {u: 0 for u in want}
    while True:
        tracks = {t.m_Uuid.AsString(): t for t in b.GetTracks()}
        for u, i in tried.items():
            orig, steps = want[u]
            tracks[u].SetWidth(steps[i] if i < len(steps) else orig)
        pcbnew.SaveBoard(PCB, b)
        bad = {i["uuid"] for v in drc() if v["severity"] == "error" and v["type"] in CLEAR
               for i in v["items"]} & {u for u, i in tried.items() if i < len(want[u][1])}
        if not bad:
            break
        for u in bad:
            tried[u] += 1  # next narrower step, finally the router's width
        b = pcbnew.LoadBoard(PCB)
    narrow = {}
    for t in b.GetTracks():
        if t.GetClass() == "PCB_TRACK" and t.GetNetClassName() in ("Power", "Motor") \
                and t.GetWidth() < mm(0.5):
            narrow[t.GetNetname()] = narrow.get(t.GetNetname(), 0) + pcbnew.ToMM(t.GetLength())
    print(f"widened {sum(i < len(want[u][1]) for u, i in tried.items())}/{len(want)} tracks; "
          "power/motor length still < 0.5 mm wide:",
          {n: round(l, 1) for n, l in sorted(narrow.items())})


FANOUT_NETS = ("/GND_MOT",)  # SMD-only return net whose B.Cu pour needs vias to reach it
DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)]


def fanout():
    """Give every SMD pad on FANOUT_NETS a short stub + via down to the B.Cu pour.

    Candidates sit just outside the pad in 8 directions; all pads get one candidate per round,
    kicad-cli DRC rejects the ones that collide and those pads try their next direction. A pad
    with no legal spot keeps its routed connection only (reported)."""
    b = pcbnew.LoadBoard(PCB)
    for t in list(b.GetTracks()):
        if t.GetClass() in ("PCB_TRACK", "PCB_VIA") and t.IsLocked() and t.GetNetname() in FANOUT_NETS:
            b.Delete(t)  # previous fan-out (locked marks ours); rebuilt each run
    for z in list(b.Zones()):
        if not z.GetIsRuleArea():
            b.Delete(z)
    pads = [(f.GetReference(), p.GetNumber(), p) for f in b.GetFootprints() for p in f.Pads()
            if p.GetNetname() in FANOUT_NETS and p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
    state = {(r, n): 0 for r, n, _ in pads}
    vd, vdr, w = mm(0.8), mm(0.4), mm(0.5)
    while True:
        added = {}
        for r, n, p in pads:
            i = state[(r, n)]
            if i >= len(DIRS):
                continue
            dx, dy = DIRS[i]
            bb = p.GetBoundingBox()
            c = p.GetPosition()
            ox = (bb.GetWidth() // 2 + mm(0.25) + vd // 2) * dx
            oy = (bb.GetHeight() // 2 + mm(0.25) + vd // 2) * dy
            at = pcbnew.VECTOR2I(c.x + ox, c.y + oy)
            v = pcbnew.PCB_VIA(b); v.SetPosition(at); v.SetWidth(pcbnew.F_Cu, vd); v.SetDrill(vdr)  # normal padstack: F_Cu sets all layers
            v.SetNet(p.GetNet()); v.SetLocked(True); b.Add(v)
            t = pcbnew.PCB_TRACK(b); t.SetStart(c); t.SetEnd(at); t.SetWidth(w)
            t.SetLayer(pcbnew.F_Cu); t.SetNet(p.GetNet()); t.SetLocked(True); b.Add(t)
            added[(r, n)] = (v.m_Uuid.AsString(), t.m_Uuid.AsString())
        if not added:
            break
        pcbnew.SaveBoard(PCB, b)
        bad = {i["uuid"] for v in drc() if v["severity"] == "error" for i in v["items"]}
        b = pcbnew.LoadBoard(PCB)
        items = {x.m_Uuid.AsString(): x for x in b.GetTracks()}
        rejected = [k for k, us in added.items() if bad & set(us)]
        for k in rejected:
            for u in added[k]:
                b.Delete(items[u])
            state[k] += 1
        for k in added:
            if k not in rejected:
                state[k] = 99  # placed
        pcbnew.SaveBoard(PCB, b)
        if not rejected:
            break
    placed = [k for k, i in state.items() if i == 99]
    missed = [f"{r}.{n}" for (r, n), i in state.items() if i != 99]
    print(f"fan-out vias: {len(placed)}/{len(state)} pads", f"(no legal spot: {missed})" if missed else "")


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
    widen()
    fanout()
    b = pcbnew.LoadBoard(PCB)
    add_pours(b)
    pcbnew.SaveBoard(PCB, b)
    print("pours: GND and GND_MOT on B.Cu, VM on F.Cu, filled")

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
