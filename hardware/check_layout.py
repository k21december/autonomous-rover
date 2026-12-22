#!/usr/bin/env python3
"""Phase-3 layout check for hardware/kicad/rover.kicad_pcb. Exit 0 only if all pass.

Checks:
  1. Board outline exists on Edge.Cuts and is an 80 x 60 mm rectangle.
  2. Exactly 4 MountingHole_3.2mm_M3, each 4 mm in from a corner.
  3. Every schematic part is on the board; every footprint's courtyard is inside
     the outline (U1 exception: only its antenna section may hang past the top
     edge); kicad-cli DRC reports no courtyard overlaps.
  4. Net classes in rover.kicad_pro: Power / Power3V3 / Default widths, clearances
     and net assignments.
  5. Every constant in core/include/rover/pins.h lands on the expected net at the
     expected ESP32 pin, and that net reaches the expected driver/header pin.
     The board pads carry the same nets as the schematic netlist.
  6. VBAT divider resistor values match kVbatDividerRatio in the firmware.

--netlist-only runs only 5 (schematic side) and 6, so pins can be checked before
the board is re-placed.
"""
import json
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import pcbnew

ROOT = Path(__file__).resolve().parents[1]
KICAD = ROOT / "hardware" / "kicad"
PCB = KICAD / "rover.kicad_pcb"
SCH = KICAD / "rover.kicad_sch"
PRO = KICAD / "rover.kicad_pro"
PINS_H = ROOT / "core" / "include" / "rover" / "pins.h"
VBAT_CPP = ROOT / "firmware" / "hal_vbat.cpp"

BOARD_W, BOARD_H = 80.0, 60.0
HOLE_INSET = 4.0
TOL = 0.05
ANTENNA_OVERHANG_MAX = 6.6  # ESP32-WROOM-32E antenna section is 6.19 mm long

# pins.h constant -> (net name, far-end pins that must be on the same net).
# KiCad U2 = pins.h "U1" (left driver), KiCad U3 = pins.h "U2" (right driver).
PIN_TABLE = {
    "U1_PWMA": ("MOT_FL_PWM", [("U2", "PWMA")]),
    "U1_PWMB": ("MOT_RL_PWM", [("U2", "PWMB")]),
    "U1_AIN1": ("MOT_L_IN1", [("U2", "AIN1")]),
    "U1_AIN2": ("MOT_L_IN2", [("U2", "AIN2")]),
    "U1_BIN1": ("MOT_L_IN1", [("U2", "BIN1")]),
    "U1_BIN2": ("MOT_L_IN2", [("U2", "BIN2")]),
    "U2_PWMA": ("MOT_FR_PWM", [("U3", "PWMA")]),
    "U2_PWMB": ("MOT_RR_PWM", [("U3", "PWMB")]),
    "U2_AIN1": ("MOT_R_IN1", [("U3", "AIN1")]),
    "U2_AIN2": ("MOT_R_IN2", [("U3", "AIN2")]),
    "U2_BIN1": ("MOT_R_IN1", [("U3", "BIN1")]),
    "U2_BIN2": ("MOT_R_IN2", [("U3", "BIN2")]),
    "MOTOR_STBY": ("MOTOR_STBY", [("U2", "STBY"), ("U3", "STBY")]),
    # v2: the sonars hang off the FPGA (fpga/check_pcf.py checks those nets)
    "FPGA_SCK": ("FPGA_SCK", [("U5", "IOB_0a")]),
    "FPGA_CS": ("FPGA_CS", [("U5", "IOB_2a")]),
    "FPGA_MISO": ("FPGA_MISO", [("U5", "IOB_4a")]),
    "SD_SCK": ("SD_SCK", [("J13", "CLK")]),
    "SD_MOSI": ("SD_MOSI", [("J13", "CMD"), ("R15", "2")]),
    "SD_CS": ("SD_CS", [("J13", "DAT3/CD"), ("R13", "2")]),
    "SD_MISO": ("SD_MISO", [("J13", "DAT0"), ("R14", "2")]),
    "LIDAR_RX": ("LIDAR_RX", [("J14", "2")]),
    "I2C_SDA": ("I2C_SDA", [("J11", "3")]),
    "I2C_SCL": ("I2C_SCL", [("J11", "4")]),
    "VBAT_SENSE": ("VBAT_SENSE", [("R2", "2"), ("R3", "1")]),
}

NETCLASSES = {
    "Power": {"track_width": 1.0, "clearance": 0.2, "via_diameter": 0.8,
              "nets": {"VBAT", "VM", "GND_MOT"}},
    "Power3V3": {"track_width": 0.5, "nets": {"+3V3", "GND"}},  # logic GND only returns buck + 3V3 current
    "Default": {"track_width": 0.25, "clearance": 0.2, "nets": set()},
}

errors: list[str] = []


def fail(msg: str) -> None:
    errors.append(msg)
    print("FAIL:", msg)


def mm(v) -> float:
    return pcbnew.ToMM(v)


def strip(net: str) -> str:
    return net[1:] if net.startswith("/") else net


def parse_pins_h() -> dict[str, int]:
    text = re.sub(r"//.*", "", PINS_H.read_text())
    raw = dict(re.findall(r"constexpr\s+int\s+(\w+)\s*=\s*(\w+)\s*;", text))
    out = {}
    for name, val in raw.items():
        seen = set()
        while not val.isdigit():  # alias such as U1_BIN1 = U1_AIN1
            if val in seen or val not in raw:
                raise SystemExit(f"pins.h: cannot resolve {name} = {val}")
            seen.add(val)
            val = raw[val]
        out[name] = int(val)
    return out


def esp_pin_name(gpio: int) -> set[str]:
    names = {f"IO{gpio}"}
    if gpio == 36:
        names.add("SENSOR_VP")
    if gpio == 39:
        names.add("SENSOR_VN")
    if gpio == 1:
        names.add("TXD0/IO1")
    if gpio == 3:
        names.add("RXD0/IO3")
    return names


def load_netlist():
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "rover.xml"
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml",
                        "-o", str(out), str(SCH)], check=True, capture_output=True)
        root = ET.parse(out).getroot()
    pin_names = {}  # (lib, part) -> {pin number: pin name}
    for lp in root.iter("libpart"):
        pin_names[(lp.get("lib"), lp.get("part"))] = {
            p.get("num"): p.get("name") for p in lp.iter("pin")}
    comps = {}
    for c in root.iter("comp"):
        ls = c.find("libsource")
        comps[c.get("ref")] = {"value": c.findtext("value"),
                               "pins": pin_names.get((ls.get("lib"), ls.get("part")), {})}
    pad_net = {}  # (ref, pin number) -> net name without '/'
    for n in root.iter("net"):
        for node in n.iter("node"):
            pad_net[(node.get("ref"), node.get("pin"))] = strip(n.get("name"))
    return comps, pad_net


def check_outline(board):
    segs = [d for d in board.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]
    if not segs:
        fail("no Edge.Cuts outline")
        return None
    # endpoints, not GetBoundingBox(), which includes half the line width
    pts = [q for s in segs for q in (s.GetStart(), s.GetEnd())]
    x0, x1 = mm(min(q.x for q in pts)), mm(max(q.x for q in pts))
    y0, y1 = mm(min(q.y for q in pts)), mm(max(q.y for q in pts))
    w, h = x1 - x0, y1 - y0
    print(f"outline: {len(segs)} Edge.Cuts items, {w:.2f} x {h:.2f} mm at ({x0:.2f}, {y0:.2f})")
    if abs(w - BOARD_W) > TOL or abs(h - BOARD_H) > TOL:
        fail(f"outline is {w:.2f} x {h:.2f} mm, expected {BOARD_W} x {BOARD_H}")
    for s in segs:  # rectangular: every edge segment is axis-aligned
        if s.GetShape() == pcbnew.SHAPE_T_SEGMENT:
            a, b = s.GetStart(), s.GetEnd()
            if a.x != b.x and a.y != b.y:
                fail("Edge.Cuts has a non axis-aligned segment; outline must be rectangular")
    return x0, y0, x1, y1


def check_holes(board, rect):
    holes = [f for f in board.GetFootprints()
             if str(f.GetFPID().GetLibItemName()) == "MountingHole_3.2mm_M3"]
    if len(holes) != 4:
        fail(f"expected 4 MountingHole_3.2mm_M3, found {len(holes)}")
    if rect is None:
        return
    x0, y0, x1, y1 = rect
    corners = [(x0 + HOLE_INSET, y0 + HOLE_INSET), (x1 - HOLE_INSET, y0 + HOLE_INSET),
               (x0 + HOLE_INSET, y1 - HOLE_INSET), (x1 - HOLE_INSET, y1 - HOLE_INSET)]
    for h in holes:
        p = (mm(h.GetPosition().x), mm(h.GetPosition().y))
        if not any(abs(p[0] - c[0]) < TOL and abs(p[1] - c[1]) < TOL for c in corners):
            fail(f"{h.GetReference()} at {p} is not {HOLE_INSET} mm in from a corner")
    print(f"mounting holes: {len(holes)}")


def layer_bbox(fp, layer):
    """(left, top, right, bottom) in mm of the footprint's graphics on one layer, or None."""
    xs, ys = [], []
    for g in fp.GraphicalItems():
        if g.GetLayer() == layer:
            b = g.GetBoundingBox()
            xs += [mm(b.GetLeft()), mm(b.GetRight())]
            ys += [mm(b.GetTop()), mm(b.GetBottom())]
    return (min(xs), min(ys), max(xs), max(ys)) if xs else None


def check_inside(board, rect, sch_refs):
    fps = {f.GetReference(): f for f in board.GetFootprints()}
    missing = sorted(sch_refs - set(fps))
    if missing:
        fail(f"schematic parts missing from the board: {missing}")
    if rect is None:
        return
    x0, y0, x1, y1 = rect
    for ref, f in sorted(fps.items()):
        pads = list(f.Pads())
        for p in pads:
            bb = p.GetBoundingBox()
            if mm(bb.GetLeft()) < x0 or mm(bb.GetRight()) > x1 or mm(bb.GetTop()) < y0 \
                    or mm(bb.GetBottom()) > y1:
                fail(f"{ref} pad {p.GetNumber()} outside the outline")
                break
        if ref == "U1":
            body = layer_bbox(f, pcbnew.F_Fab)
            over_top = y0 - body[1]
            if body[0] < x0 or body[2] > x1 or body[3] > y1:
                fail("U1 body crosses the left, right or bottom edge")
            if over_top > ANTENNA_OVERHANG_MAX:
                fail(f"U1 overhangs the top edge by {over_top:.2f} mm (> antenna length)")
            print(f"U1 antenna overhang past top edge: {max(over_top, 0):.2f} mm")
            continue
        cy = layer_bbox(f, pcbnew.F_CrtYd) or layer_bbox(f, pcbnew.B_CrtYd)
        if cy is None:
            if str(f.GetFPID().GetLibItemName()).startswith("NetTie"):
                continue  # net ties have no courtyard by design; their pads were checked above
            fail(f"{ref} has no courtyard")
            continue
        if cy[0] < x0 - TOL or cy[2] > x1 + TOL or cy[1] < y0 - TOL or cy[3] > y1 + TOL:
            fail(f"{ref} courtyard outside the outline")
    print(f"footprints checked inside outline: {len(fps)}")


def check_courtyard_overlap():
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "drc.json"
        subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "--severity-all",
                        "-o", str(out), str(PCB)], check=True, capture_output=True)
        drc = json.loads(out.read_text())
    bad = [v for v in drc.get("violations", [])
           if v["type"] in ("courtyards_overlap", "malformed_courtyard", "missing_courtyard")]
    for v in bad:
        fail(f"DRC {v['type']}: {[i['description'] for i in v['items']]}")
    print(f"courtyard DRC issues: {len(bad)}")


def check_netclasses():
    ns = json.loads(PRO.read_text())["net_settings"]
    classes = {c["name"]: c for c in ns["classes"]}
    # KiCad 9 writes each assignment as a list of class names; older files use a string
    assigned = {strip(k): v[0] if isinstance(v, list) and len(v) == 1 else v
                for k, v in (ns.get("netclass_assignments") or {}).items()}
    for name, want in NETCLASSES.items():
        c = classes.get(name)
        if c is None:
            fail(f"net class {name} missing")
            continue
        for key in ("track_width", "clearance", "via_diameter"):
            if key in want and abs(c.get(key, -1) - want[key]) > 1e-6:
                fail(f"net class {name}.{key} = {c.get(key)}, expected {want[key]}")
        for net in want["nets"]:
            if assigned.get(net) != name:
                fail(f"net {net} is in class {assigned.get(net, 'Default')}, expected {name}")
    print("net classes:", {n: (c.get("track_width"), c.get("clearance")) for n, c in classes.items()})


def check_pins(comps, pad_net, board):
    pins = parse_pins_h()
    unmapped = sorted(set(pins) - set(PIN_TABLE))
    stale = sorted(set(PIN_TABLE) - set(pins))
    if unmapped:
        fail(f"pins.h constants with no entry in PIN_TABLE: {unmapped}")
    if stale:
        fail(f"PIN_TABLE entries not in pins.h: {stale}")
    u1 = comps["U1"]["pins"]

    def pin_num(ref, name):
        nums = [n for n, nm in comps[ref]["pins"].items() if nm == name or n == name]
        return nums[0] if nums else None

    for name, gpio in sorted(pins.items()):
        if name not in PIN_TABLE:
            continue
        want_net, far = PIN_TABLE[name]
        nums = [n for n, nm in u1.items() if nm in esp_pin_name(gpio)]
        if not nums:
            fail(f"{name}: GPIO{gpio} not found on U1")
            continue
        got = pad_net.get(("U1", nums[0]))
        if got != want_net:
            fail(f"{name}: GPIO{gpio} (U1 pin {nums[0]}) is on net {got}, expected {want_net}")
        for ref, pname in far:
            num = pin_num(ref, pname)
            if pad_net.get((ref, num)) != want_net:
                fail(f"{name}: {ref}.{pname} is on {pad_net.get((ref, num))}, expected {want_net}")
    # no ESP32 pin may drive a pins.h-style net that pins.h does not list
    table_nets = {v[0] for v in PIN_TABLE.values()}
    want_gpios = {gpio for n, gpio in pins.items() if n in PIN_TABLE}
    for num, nm in u1.items():
        net = pad_net.get(("U1", num))
        if net in table_nets:
            gpio = re.search(r"IO(\d+)$", nm)
            g = int(gpio.group(1)) if gpio else {"SENSOR_VP": 36, "SENSOR_VN": 39}.get(nm)
            if g not in want_gpios:
                fail(f"U1 pin {num} ({nm}) is on {net} but that GPIO is not in pins.h")
    if board is None:
        print(f"pins.h constants checked: {len(pins)} (netlist only)")
        return
    # board pads carry the schematic nets (PCB updated from schematic)
    fp = board.FindFootprintByReference("U1")
    for p in fp.Pads():
        sch = pad_net.get(("U1", p.GetNumber()))
        brd = strip(p.GetNetname())
        if sch and not sch.startswith("unconnected") and brd != sch:
            fail(f"board U1 pad {p.GetNumber()} on {brd}, schematic says {sch}")
    print(f"pins.h constants checked: {len(pins)}")


def check_divider(comps):
    m = re.search(r"kVbatDividerRatio\s*=\s*\(([\d.]+)f\s*\+\s*([\d.]+)f\)\s*/\s*([\d.]+)f",
                  VBAT_CPP.read_text())
    if not m:
        fail("kVbatDividerRatio not found in firmware/hal_vbat.cpp")
        return
    fw = (float(m.group(1)) + float(m.group(2))) / float(m.group(3))

    def kohm(ref):
        return float(re.match(r"([\d.]+)k", comps[ref]["value"]).group(1))
    hw = (kohm("R2") + kohm("R3")) / kohm("R3")
    if abs(fw - hw) > 1e-6:
        fail(f"divider ratio: firmware {fw}, schematic R2/R3 {hw}")
    print(f"VBAT divider ratio: firmware {fw:.3f}, schematic {hw:.3f}")


def main() -> int:
    comps, pad_net = load_netlist()
    if "--netlist-only" in sys.argv[1:]:
        check_pins(comps, pad_net, None)
        check_divider(comps)
        return finish()
    board = pcbnew.LoadBoard(str(PCB))
    rect = check_outline(board)
    check_holes(board, rect)
    check_inside(board, rect, set(comps))
    check_courtyard_overlap()
    check_netclasses()
    check_pins(comps, pad_net, board)
    check_divider(comps)
    return finish()


def finish() -> int:
    if errors:
        print(f"\ncheck_layout: {len(errors)} problem(s)")
        return 1
    print("\ncheck_layout: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
