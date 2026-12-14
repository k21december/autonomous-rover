"""Every chassis dimension, in one place. Units: mm and deg. chassis.py pushes these to Onshape as variables
(#name) and the FeatureScript in rover.fs reads them, so this file is the single source of truth.

Chassis frame (same as core/include/rover/control_step.h, REP-103): X forward, Y left, Z up.
Origin: centre of the deck in plan (= midpoint between the four wheel axles), Z = 0 on the deck UNDERSIDE.

Sources (read on 2026-12-14):
  [TT]   Adafruit 3777 "TT motor" drawing, https://cdn-shop.adafruit.com/product-files/3777/3777_diagram.jpg
  [WH]   Adafruit 3763 65 mm wheel: page https://www.adafruit.com/product/3763 ("Wheel body: 65 x 18mm")
         and drawing https://cdn-shop.adafruit.com/product-files/3763/3763_diagram.jpg (dia 65.00, tread 15)
  [SR]   HC-SR04: ElecFreaks sheet https://cdn.sparkfun.com/datasheets/Sensors/Proximity/HCSR04.pdf
         ("Dimension 45*20*15mm", "MeasuringAngle 15 degree") and Handsontec sheet p.6
         https://handsontec.com/dataspecs/sensor/SR-04-Ultrasonic.pdf (43 x 20 board, 15 mm tall, holes 40 mm apart)
  [KC]   hardware/out/mount_holes.json (KiCad export) and README "PCB placement" (antenna overhang 6.5 mm)
  [SIM]  sim/run.cpp kTrack = 0.13 m, sim/world.h body 0.20 x 0.15 m, sonar half-cone 15 deg
  [EST]  estimate, not from a drawing: measure the real part before printing
"""
import json
import math
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
MOUNT_HOLES = os.path.join(ROOT, "hardware", "out", "mount_holes.json")

# name: (value, unit, description and source). Every one becomes an Onshape variable.
VARS = {
    # --- TT gear motor, 1:48, straight shaft [TT] ---
    "gb_l":        (37.00, "mm", "gearbox length along the motor axis [TT 37.00]"),
    "gb_h":        (22.44, "mm", "gearbox height [TT 22.44]"),
    "gb_t":        (18.60, "mm", "gearbox thickness along the output shaft [TT bottom view 18.60]"),
    "can_h":       (22.40, "mm", "motor can height [TT 22.40]"),
    "can_t":       (19.00, "mm", "motor can thickness [TT 19.00]"),
    "motor_len":   (56.00, "mm", "shaft axis to the far (terminal) end of the motor [TT 70.00 overall - 14.00 ear hole to shaft]"),
    "shaft_out":   (11.65, "mm", "shaft axis to the gearbox end nearest the shaft [TT scaled from drawing, +/-0.5; EST]"),
    "ear_l":       (4.80, "mm", "mounting ear beyond the gearbox end [TT 4.80]"),
    "shaft_holes": (22.55, "mm", "shaft axis to the two through-holes, along the motor [TT 11.30 + 11.25]"),
    "hole_pitch":  (17.60, "mm", "spacing of the two M3 through-holes, across the motor [TT 17.60]"),
    "motor_hole":  (3.20, "mm", "M3 clearance hole in the mount (motor holes are 3.00 [TT])"),
    "shaft_len":   (9.00, "mm", "shaft protrusion per side [TT 8.70 / 9.30]"),
    # --- wheels [WH] ---
    "wheel_d":     (65.0, "mm", "wheel diameter [WH 65.00]"),
    "wheel_w":     (18.0, "mm", "wheel width incl. hub boss [WH 65 x 18; tread 15]"),
    "hub_gap":     (4.5, "mm", "gearbox face to wheel inner face; leaves 2.85 mm over an M3 button head (1.65) "
                                "and 4.5 mm of the 9 mm shaft in the hub"),
    # --- layout ---
    "wheelbase":   (130.0, "mm", "front to rear axle; >= 2 x motor_len + 2 x 9 gap so facing motor cans clear; "
                                 "wheelbase = track keeps skid-steer turning resistance moderate"),
    "track":       (130.0, "mm", "wheel centre to wheel centre across [SIM kTrack 0.13 m]"),
    "motor_drop":  (3.0, "mm", "deck underside to gearbox top; keeps the upper M3 nut (6.4 mm A/F corners) off the deck"),
    "deck_l":      (200.0, "mm", "deck length [SIM body 0.20 m]"),
    "deck_w":      (104.0, "mm", "deck width; 2 x (wheel inner face - 4 mm)"),
    "deck_t":      (4.0, "mm", "deck thickness, printed PETG; stiff enough over 130 mm without ribs [EST]"),
    "mount_t":     (3.0, "mm", "motor mount plate thickness"),
    "mount_w":     (16.0, "mm", "motor mount plate width along X, centred on the holes"),
    "mount_below": (6.0, "mm", "mount plate material below the lower motor hole"),
    # --- battery: 2 x 18650 side-by-side holder, wire leads ---
    "bat_l":       (77.0, "mm", "holder length [task brief, typical 2x18650 holder listing; EST]"),
    "bat_w":       (41.0, "mm", "holder width [task brief; EST]"),
    "bat_h":       (21.0, "mm", "holder height [task brief; EST]"),
    "bat_x":       (-56.0, "mm", "holder centre X; hangs under the rear deck between the rear motors"),
    "bay_gap":     (0.5, "mm", "holder to wall gap per side"),
    "bay_wall":    (2.0, "mm", "bay wall thickness"),
    "bay_h":       (15.0, "mm", "bay wall height below the deck (holder 21 mm; the strap holds it up)"),
    "strap_w":     (22.0, "mm", "strap slot length along X (20 mm hook-and-loop strap + 2)"),
    "strap_t":     (3.0, "mm", "strap slot width"),
    "strap_dx":    (30.0, "mm", "strap slots at bat_x +/- strap_dx"),
    # --- HC-SR04 sonar brackets [SR] ---
    "sr_w":        (45.0, "mm", "module width [SR ElecFreaks 45; Handsontec 43, larger used]"),
    "sr_h":        (20.0, "mm", "module height [SR 20]"),
    "sr_depth":    (15.0, "mm", "PCB back to transducer face [SR 15]"),
    "sr_pcb":      (1.6, "mm", "module PCB thickness [EST, standard FR4]"),
    "sr_td":       (16.0, "mm", "transducer diameter [SR Handsontec drawing]"),
    "sr_pitch":    (26.0, "mm", "transducer centre spacing [EST: not dimensioned; larger = worse case for the cone check]"),
    "sr_hole_x":   (40.0, "mm", "module hole spacing along the width [SR Handsontec 40]"),
    "sr_hole_z":   (15.0, "mm", "module hole spacing along the height [EST: 2.5 mm from each edge]"),
    "sr_hole":     (2.2, "mm", "M2 clearance hole in the bracket plate"),
    "sr_spacer":   (3.0, "mm", "standoff between bracket plate and module back (SMD parts on the back)"),
    "sr_angle":    (30.0, "deg", "side sonars point +/-30 deg [core/include/rover/control_step.h]"),
    "sr_z":        (40.0, "mm", "transducer axis height; plate bottom sits above the wheel tops"),
    "sr0_x":       (96.0, "mm", "front bracket plate front face X"),
    "sr1_x":       (62.0, "mm", "side bracket plate front face centre X"),
    "sr1_y":       (38.0, "mm", "side bracket plate front face centre |Y|"),
    "plate_t":     (3.0, "mm", "bracket plate thickness"),
    "plate_w":     (48.0, "mm", "bracket plate width (module 45 + margin)"),
    "plate_h":     (26.0, "mm", "bracket plate height, centred on sr_z"),
    "foot_w":      (14.0, "mm", "bracket foot width"),
    "foot_d":      (13.0, "mm", "bracket foot depth (incl. plate)"),
    "beam_half":   (15.0, "deg", "beam half-angle for the keep-out cone [task, SIM half_cone]"),
    "beam_len":    (300.0, "mm", "keep-out cone length [task]"),
    # --- PCB [KC] ---
    "pcb_cx":      (-60.0, "mm", "board centre X in the chassis frame (rear half, antenna forward)"),
    "pcb_cy":      (0.0, "mm", "board centre Y"),
    "so_h":        (6.0, "mm", "PCB standoff height [task: M3, 6 mm]"),
    "so_d":        (8.0, "mm", "standoff outer diameter"),
    "so_hole":     (4.0, "mm", "standoff bore for an M3 heat-set insert (OD about 4.0-4.2) [EST, check insert sheet]"),
    "pcb_comp_h":  (15.0, "mm", "component envelope above the board (screw terminals, electrolytics) [EST]"),
    "antenna":     (6.5, "mm", "ESP32 antenna overhang past the KiCad top edge [KC README]; applied to the full edge"),
    # --- IMU (GY-521 MPU-6050 breakout, about 21 x 16 mm) [EST] ---
    "imu_x":       (0.0, "mm", "IMU pad centre X (chassis centre: gyro rate is the same anywhere on a rigid body, "
                               "the accelerometer sees the least centripetal term here)"),
    "imu_l":       (25.0, "mm", "pad length X"),
    "imu_w":       (20.0, "mm", "pad width Y"),
    "imu_t":       (3.0, "mm", "pad height above the deck top"),
    "imu_hole_dx": (15.2, "mm", "two pilot holes this far apart along X [EST]"),
    "imu_hole_y":  (5.7, "mm", "pilot hole row Y offset [EST]"),
    "imu_hole":    (2.5, "mm", "pilot hole for M3 self-tapping [EST]"),
    # --- wiring slots ---
    "wire_y":      (42.0, "mm", "motor wire slot centre |Y| (between the facing motor cans)"),
    "wire_l":      (12.0, "mm", "motor wire slot length X"),
    "wire_w":      (8.0, "mm", "motor wire slot width Y"),
    "lead_x":      (-93.0, "mm", "battery lead slot centre X (above the holder end, behind the board)"),
    "lead_l":      (4.0, "mm", "battery lead slot length X"),
    "lead_w":      (16.0, "mm", "battery lead slot width Y"),
    # --- requirement ---
    "min_clear":   (2.0, "mm", "minimum clearance between any two parts [task]"),
}

P = {k: v[0] for k, v in VARS.items()}


def load_holes(path=MOUNT_HOLES):
    with open(path) as f:
        return json.load(f)


def kicad_to_chassis(xk, yk, board, p=P):
    """KiCad frame (lower-left origin, +x right, +y up, board top side up) -> chassis XY.
    The board is rotated -90 deg: KiCad +y (ESP32/antenna edge) points forward, KiCad +x (motor connectors)
    points to the right (-Y), the battery entry edge faces the rear. No mirror (det = +1)."""
    u, v = xk - board["width"] / 2, yk - board["height"] / 2
    return (p["pcb_cx"] + v, p["pcb_cy"] - u)


def standoffs(mh=None, p=P):
    mh = mh or load_holes()
    return [{"ref": h["ref"], "kicad": [h["x"], h["y"]],
             "chassis": list(kicad_to_chassis(h["x"], h["y"], mh["board"], p))} for h in mh["holes"]]


def derived(p=P, mh=None):
    """Positions every feature uses, with the same formulas as rover.fs (tests compare the two through the live report)."""
    mh = mh or load_holes()
    d = {}
    d["shaft_z"] = -p["motor_drop"] - p["gb_h"] / 2
    d["ground_z"] = d["shaft_z"] - p["wheel_d"] / 2
    d["wheel_in_y"] = p["track"] / 2 - p["wheel_w"] / 2                # wheel inner face |Y|
    d["gb_out_y"] = d["wheel_in_y"] - p["hub_gap"]                     # gearbox outer face |Y|
    d["gb_in_y"] = d["gb_out_y"] - p["gb_t"]                           # gearbox inner face |Y| (mount plate outer face)
    d["hole_x"] = p["wheelbase"] / 2 - p["shaft_holes"]                # |X| of the motor holes
    d["holes_z"] = (d["shaft_z"] + p["hole_pitch"] / 2, d["shaft_z"] - p["hole_pitch"] / 2)
    d["motor_inner_x"] = p["wheelbase"] / 2 - p["motor_len"]           # |X| of the motor terminal end
    d["deck_top"] = p["deck_t"]
    d["pcb_z"] = p["deck_t"] + p["so_h"]                               # PCB underside
    b = mh["board"]
    d["pcb_x"] = (p["pcb_cx"] - b["height"] / 2, p["pcb_cx"] + b["height"] / 2 + p["antenna"])
    d["pcb_y"] = (p["pcb_cy"] - b["width"] / 2, p["pcb_cy"] + b["width"] / 2)
    d["pcb_top"] = d["pcb_z"] + b["thickness"] + p["pcb_comp_h"]
    bx = p["bat_l"] / 2 + p["bay_gap"] + p["bay_wall"]
    by = p["bat_w"] / 2 + p["bay_gap"] + p["bay_wall"]
    d["bay_x"] = (p["bat_x"] - bx, p["bat_x"] + bx)
    d["bay_y"] = (-by, by)
    return d


def sonar_frames(p=P):
    """(name, origin_xy, angle_rad) of each bracket plate front-face centre; order left, front, right."""
    a = math.radians(p["sr_angle"])
    return [("left", (p["sr1_x"], p["sr1_y"]), a), ("front", (p["sr0_x"], 0.0), 0.0),
            ("right", (p["sr1_x"], -p["sr1_y"]), -a)]


def transducers(p=P):
    """Transducer face centres (x, y, z) and beam axis unit vectors, two per module."""
    out = []
    for name, (ox, oy), a in sonar_frames(p):
        n, t = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
        k = p["sr_spacer"] + p["sr_depth"]  # plate front face -> transducer face
        for s in (-1, 1):
            out.append({"module": name, "face": (ox + k * n[0] + s * p["sr_pitch"] / 2 * t[0],
                                                 oy + k * n[1] + s * p["sr_pitch"] / 2 * t[1], p["sr_z"]),
                        "axis": (n[0], n[1], 0.0)})
    return out
