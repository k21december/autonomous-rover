#!/usr/bin/env python3
"""Phase 5 check: compare a fresh run_rail.py output with the committed results/ripple.json.

usage: check_ripple.py FRESH.json [COMMITTED.json]
- every numeric leaf within 2 % of the committed value, with an absolute floor of 1 uV for
  voltages (1e-3 on *_mV keys, 1e-6 on *_V keys; other numbers are 2 % relative only),
  so sub-uV "after" values that sit at ngspice noise level don't fail on rounding;
- strings and booleans equal;
- worst-case 40 kHz reduction >= 20 dB; after_dc_at_sonar_peak.min_V >= 3.0 V.
"""
import json
import os
import sys

REL = 0.02
FLOOR = {"_mV": 1e-3, "_V": 1e-6}   # both = 1 uV


def walk(a, b, path, errs):
    if isinstance(b, dict):
        if not isinstance(a, dict) or set(a) != set(b):
            errs.append(f"{path}: keys differ")
            return
        for k in b:
            walk(a[k], b[k], f"{path}.{k}", errs)
    elif isinstance(b, list):
        if not isinstance(a, list) or len(a) != len(b):
            errs.append(f"{path}: list differs")
            return
        for i, (x, y) in enumerate(zip(a, b)):
            walk(x, y, f"{path}[{i}]", errs)
    elif isinstance(b, (int, float)) and not isinstance(b, bool):
        floor = next((f for s, f in FLOOR.items() if path.endswith(s)), 0.0)
        if isinstance(a, bool) or not isinstance(a, (int, float)) or abs(a - b) > max(REL * abs(b), floor):
            errs.append(f"{path}: fresh {a} vs committed {b}")
    elif a != b:
        errs.append(f"{path}: fresh {a!r} vs committed {b!r}")


def main():
    fresh_p = sys.argv[1]
    ref_p = sys.argv[2] if len(sys.argv) > 2 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "results", "ripple.json")
    with open(fresh_p) as f:
        fresh = json.load(f)
    with open(ref_p) as f:
        ref = json.load(f)
    errs = []
    walk(fresh, ref, "ripple", errs)
    red = fresh["v40k_reduction_dB"]
    if red < 20.0:
        errs.append(f"40 kHz reduction {red} dB < 20 dB")
    vmin = fresh["after_dc_at_sonar_peak"]["min_V"]
    if vmin < 3.0:
        errs.append(f"after_dc_at_sonar_peak.min_V {vmin} V < 3.0 V")
    if errs:
        sys.exit("FAIL\n  " + "\n  ".join(errs))
    print(f"OK: fresh ngspice run matches committed ripple.json (2 %, 1 uV floor); "
          f"40 kHz reduction {red} dB; sonar-peak min {vmin} V >= 3.0 V")


if __name__ == "__main__":
    main()
