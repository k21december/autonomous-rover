#!/usr/bin/env python3
"""Headless autoroute: pcbnew -> Specctra DSN -> Freerouting -> SES -> pcbnew.

Usage: python3 hardware/autoroute.py [--passes N] [--stagnation N]
Needs Java 21+ and hardware/tools/freerouting-2.6.0.jar (see README, Routing).
Net-class widths (Power 1.0 mm, Power3V3 0.5 mm, Motor 0.5 mm, Default 0.25 mm) come
from rover.kicad_pro and travel into the DSN, so Freerouting routes each net at its width.
Strips any previous tracks/vias and pours first, so a re-run starts from the placed board.
Run hardware/post_route_fixes.py afterwards (pours, silkscreen).
"""
import os, subprocess, sys
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "kicad", "rover.kicad_pcb")
JAR = os.path.join(HERE, "tools", "freerouting-2.6.0.jar")
JAVA = os.environ.get("JAVA", "java")
DSN, SES = "/tmp/rover.dsn", "/tmp/rover.ses"
arg = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
passes = arg("--passes", "100")
stagnation = arg("--stagnation", "30")  # passes without improvement before giving up

board = pcbnew.LoadBoard(PCB)
for t in list(board.GetTracks()):
    board.Delete(t)  # Remove() segfaults on a routed board in the 9.0 bindings
for z in list(board.Zones()):
    board.Delete(z)

# Antenna keepout: 1 mm strips (no tracks, vias or pour) along the top edge either side of the
# module. The phase-3 strip ran 108..136 mm straight across U1 pads 1 and 38 (GND, top corners),
# which left no legal exit for those pads; the strips now stop 0.3 mm short of the pad columns.
for x0, x1 in ((108.0, 112.2), (131.8, 136.0)):
    k = pcbnew.ZONE(board)
    k.SetIsRuleArea(True)
    layers = pcbnew.LSET(); layers.AddLayer(pcbnew.F_Cu); layers.AddLayer(pcbnew.B_Cu)
    k.SetLayerSet(layers)
    k.SetDoNotAllowTracks(True); k.SetDoNotAllowVias(True); k.SetDoNotAllowCopperPour(True)
    k.SetDoNotAllowPads(False); k.SetDoNotAllowFootprints(False)
    k.SetZoneName("antenna_keepout")
    ol = k.Outline(); ol.NewOutline()
    for x, y in ((x0, 100.0), (x1, 100.0), (x1, 101.0), (x0, 101.0)):
        ol.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
    board.Add(k)

# Net-tie bridge copper (NT1, NT2) is a footprint polygon that ExportSpecctraDSN leaves out, so
# Freerouting would run tracks across it (shorting_items). Cover each bridge (plus 0.3 mm
# clearance) with a temporary keepout for routing only; removed again before saving.
temp = []
for ref in ("NT1", "NT2"):
    fp = board.FindFootprintByReference(ref)
    p1, p2 = sorted(fp.Pads(), key=lambda p: p.GetPosition().x)
    x0 = p1.GetPosition().x + pcbnew.FromMM(0.7)
    x1 = p2.GetPosition().x - pcbnew.FromMM(0.7)
    yc, h = p1.GetPosition().y, pcbnew.FromMM(1.3)
    k = pcbnew.ZONE(board)
    k.SetIsRuleArea(True); k.SetLayer(fp.GetLayer())
    k.SetDoNotAllowTracks(True); k.SetDoNotAllowVias(True); k.SetDoNotAllowCopperPour(True)
    k.SetDoNotAllowPads(False); k.SetDoNotAllowFootprints(False)
    ol = k.Outline(); ol.NewOutline()
    for x, y in ((x0, yc - h), (x1, yc - h), (x1, yc + h), (x0, yc + h)):
        ol.Append(x, y)
    board.Add(k); temp.append(k)

# The library ESP32-WROOM-32E footprint has 0.2 mm in-pad thermal vias; most 2-layer fabs
# start at 0.3 mm (and the board rule says so), so open them to 0.3 mm (0.15 mm annular ring
# on the 0.6 mm pad). This is what makes the lib_footprint_mismatch warning on U1.
for p in board.FindFootprintByReference("U1").Pads():
    if p.GetDrillSize().x == pcbnew.FromMM(0.2):
        p.SetDrillSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.3), pcbnew.FromMM(0.3)))

if not pcbnew.ExportSpecctraDSN(board, DSN):
    sys.exit("DSN export failed")
# Guard: phase 3's net classes were once incomplete JSON that KiCad silently ignored, and
# everything routed at 0.25 mm. Check the widths the router will actually see.
import re
dsn = open(DSN).read()
for cls, um in (("Power", 1000), ("Power3V3", 500), ("Motor", 500)):
    m = re.search(r"\(class %s .*?\(width (\d+)\)" % cls, dsn, re.S)
    if not m or int(m.group(1)) != um:
        sys.exit(f"net class {cls} is not {um} um in the DSN; fix rover.kicad_pro first")
if os.path.exists(SES):
    os.remove(SES)
# The DSN carries widths and clearances but not KiCad's 0.5 mm copper-to-edge rule, so pass
# it. Neck-down stays on: 1.0 mm power tracks cannot enter the TB6612's 0.4 mm SSOP pads
# otherwise. The neck is floored at 0.25 mm (the signal width) and is only pad-length long.
subprocess.run([JAVA, "-jar", JAR, "-de", DSN, "-do", SES, "-mp", passes,
                "--gui.enabled=false",
                "--router.automatic_neckdown=true",
                "--router.neck_width_um=250",
                "--router.copper_to_edge_clearance_um=510",
                "--router.autorouter.stagnation_pass_limit=" + stagnation], check=True)
if not os.path.exists(SES):
    sys.exit("Freerouting produced no SES")
if not pcbnew.ImportSpecctraSES(board, SES):
    sys.exit("SES import failed")
for k in temp:
    board.Delete(k)
pcbnew.SaveBoard(PCB, board)
print("routed and saved", PCB, "-", len(board.GetTracks()), "track/via items")
