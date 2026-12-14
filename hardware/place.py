#!/usr/bin/env python3
"""Batch-place every footprint on hardware/kicad/rover.kicad_pcb (pcbnew scripting).

Board is 80 x 60 mm, top-left corner at (100, 100) in KiCad page coordinates.
Left half (x < 145) is the logic side, right half is the motor side; the battery
entry, reverse-polarity FET and both net ties sit together on the bottom edge so
the motor and logic current loops only meet at that one point.
Re-running is idempotent: it only sets positions and rotations.
"""
import sys
from pathlib import Path

import pcbnew

PCB = Path(__file__).resolve().parent / "kicad" / "rover.kicad_pcb"

# ref: (x, y, rotation_deg)
PLACEMENT = {
    # mounting holes, 4 mm in from each corner
    "H1": (104, 104, 0), "H2": (176, 104, 0), "H3": (104, 156, 0), "H4": (176, 156, 0),
    # ESP32: antenna section (-12.75..-6.56 mm from origin) hangs past the top edge y=100
    "U1": (122, 106.3, 0),
    "C9": (109, 110, 90), "C10": (109, 114, 90),          # VDD 10 uF + 100 nF
    "R4": (109, 118, 90), "C8": (109, 122, 90),           # EN RC
    "R2": (109, 127, 90), "R3": (109, 131, 90), "C7": (109, 135, 90),  # VBAT divider
    "J3": (103.5, 112, 0),                                 # UART programming header
    "SW1": (137.5, 104, 0), "SW2": (137.5, 109, 0), "R5": (137.5, 113, 0),
    "R6": (141, 118, 0),                                   # STBY pull-down
    # sensor and IMU headers below the module, each with its 100 nF
    "J8": (116, 124, 0), "J9": (121, 124, 0), "J10": (126, 124, 0), "J11": (131, 124, 0),
    "C21": (116, 138, 90), "C22": (121, 138, 90), "C23": (126, 138, 90), "C24": (131, 138, 90),
    "R7": (136, 128, 90), "R8": (136, 132, 90),            # I2C pull-ups
    # 3.3 V buck near the battery entry
    "U4": (126, 150, 0), "C2": (121, 147, 0), "C3": (121, 150.5, 0), "C4": (126, 146.5, 0),
    "L1": (127, 155.5, 0), "C5": (133, 151, 0), "C6": (133, 154, 0),
    # battery entry and star point
    "J1": (140, 153, 0), "Q1": (149, 155, 0), "R1": (149, 151, 0), "J2": (155, 152, 0),
    "NT1": (162, 153, 0), "NT2": (162, 157, 0),
    # motor side: left driver U2 + J_M1/J_M2, right driver U3 + J_M3/J_M4
    "U2": (158, 117, 180), "C13": (150.5, 113.5, 90), "C14": (147.5, 113.5, 90),
    "C11": (150.5, 120.5, 90), "C12": (147.5, 120.5, 90), "C15": (158, 124, 0),
    "U3": (158, 143, 180), "C18": (150.5, 139.5, 90), "C19": (147.5, 139.5, 90),
    "C16": (150.5, 146.5, 90), "C17": (147.5, 146.5, 90), "C20": (160, 150.5, 0),
    "C1": (163, 130.5, 0),                                 # 470 uF bulk between the drivers
    "J4": (170, 113, 0), "J5": (170, 121, 0), "J6": (170, 139, 0), "J7": (170, 147, 0),
}


def main() -> int:
    board = pcbnew.LoadBoard(str(PCB))
    refs = {fp.GetReference(): fp for fp in board.GetFootprints()}
    missing = sorted(set(refs) - set(PLACEMENT))
    extra = sorted(set(PLACEMENT) - set(refs))
    if missing or extra:
        print(f"placement table mismatch: unplaced={missing} unknown={extra}")
        return 1
    for ref, (x, y, rot) in PLACEMENT.items():
        fp = refs[ref]
        fp.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
        fp.SetOrientationDegrees(rot)
    board.Save(str(PCB))
    print(f"placed {len(PLACEMENT)} footprints")
    return 0


if __name__ == "__main__":
    sys.exit(main())
