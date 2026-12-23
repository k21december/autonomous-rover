#!/usr/bin/env python3
"""Run power/rail.cir for each variant x motor case and write results/ripple.json.

Stdlib only. For each case a top deck sets .param duty/emf_frac/isns, picks the sonar
supply variant (Xsns line) and .include's rail.cir. ngspice -b runs the cases in parallel.
Metrics come from the sonar VCC pin (v(svcc) - v(lgnd)) over a window of exactly
WINDOW_PERIODS periods of the 20 kHz PWM, resampled on a uniform TSTEP grid (ngspice
`linearize`). The 40 kHz value is a single-bin DFT at 40 kHz over that whole-period
window: peak amplitude, not RMS. Exits non-zero on any ngspice failure or missing data.
"""
import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RAIL = os.path.join(HERE, "rail.cir")
OUT = os.path.join(ROOT, "results", "ripple.json")

F_PWM = 20e3
TSTEP = 10e-9            # output grid and linearize step
TMAX = 20e-9             # max internal step (buck period is 909 ns)
WINDOW_PERIODS = 20      # 1 ms of 20 kHz
TSTART = 4e-3            # settling time before the window (checked: 8-9 ms window agrees to <1 %)
TSTOP = TSTART + WINDOW_PERIODS / F_PWM
EMF_RUN = 0.8            # back-EMF = 0.8 * duty * 7.4 V when running (assumed, see ASSUMPTIONS.md)
I_SONAR_RX = 15e-3       # A, 3 sonars while one listens (assumed)
I_SONAR_PEAK = 45e-3     # A, all 3 at 15 mA (F13) at once: conservative
INRUSH_DUTY = 0.70       # firmware max_duty: the most a stalled start can see

CASES = {
    "duty30": dict(duty=0.30, emf_frac=EMF_RUN, isns=I_SONAR_RX),
    "duty60": dict(duty=0.60, emf_frac=EMF_RUN, isns=I_SONAR_RX),
    "duty90": dict(duty=0.90, emf_frac=EMF_RUN, isns=I_SONAR_RX),
    "inrush": dict(duty=INRUSH_DUTY, emf_frac=0.0, isns=I_SONAR_RX),
}
SWEEP = ["duty30", "duty60", "duty90"]
VARIANTS = {
    "before": {"desc": "sonars on +3V3 directly", "subckt": "sns_before"},
    "after": {"desc": "+3V3 -> 4.7 ohm -> 3V3_SNS (100 uF, 40 mOhm ESR assumed) -> sonars",
              "subckt": "sns_after", "R_ohm": 4.7, "C_uF": 100.0, "C_esr_ohm": 0.04,
              "corner_Hz": round(1 / (2 * math.pi * 4.7 * 100e-6), 1)},
}
SONAR_MIN_V = 3.0        # F12 HC-SR04P minimum Vcc


def deck(variant, p, data_path):
    return f"""* top deck: {variant} duty={p['duty']} emf_frac={p['emf_frac']} isns={p['isns']}
.param duty={p['duty']} emf_frac={p['emf_frac']} isns={p['isns']}
.include {RAIL}
Xsns p3v3 sns lgnd {VARIANTS[variant]['subckt']}
.options method=gear
.control
tran {TSTEP} {TSTOP} {TSTART} {TMAX} uic
linearize svcc lgnd
let vs = v(svcc) - v(lgnd)
wrdata {data_path} vs
.endc
.end
"""


def run_case(variant, case, p, tmp):
    data = os.path.join(tmp, f"{variant}_{case}.txt")
    cir = os.path.join(tmp, f"{variant}_{case}.cir")
    with open(cir, "w") as f:
        f.write(deck(variant, p, data))
    r = subprocess.run(["ngspice", "-b", cir], capture_output=True, text=True)
    log = r.stdout + r.stderr
    if r.returncode != 0 or re.search(r"aborted|Timestep too small|^Error", log, re.M | re.I):
        sys.exit(f"ngspice failed for {variant}/{case}:\n{log[-2000:]}")
    if not os.path.exists(data):
        sys.exit(f"missing ngspice output for {variant}/{case}")
    rows = [line.split() for line in open(data) if line.strip()]
    n = round(WINDOW_PERIODS / F_PWM / TSTEP)   # drop the closing sample: whole periods only
    if len(rows) < n:
        sys.exit(f"{variant}/{case}: {len(rows)} samples, expected {n}+")
    t = [float(x[0]) for x in rows[:n]]
    v = [float(x[1]) for x in rows[:n]]
    w = 2 * math.pi * 2 * F_PWM
    re_ = sum(x * math.cos(w * tt) for x, tt in zip(v, t))
    im_ = sum(x * math.sin(w * tt) for x, tt in zip(v, t))
    m = {
        "vpp_mV": (max(v) - min(v)) * 1e3,
        "v40k_mV": 2 / n * math.hypot(re_, im_) * 1e3,
        "dc_mean_V": sum(v) / n,
        "min_V": min(v),
    }
    if not all(math.isfinite(x) for x in m.values()):
        sys.exit(f"{variant}/{case}: non-finite measurement {m}")
    # sanity: the buck must be regulating, else every number is meaningless
    assert 3.0 < m["dc_mean_V"] < 3.5, (variant, case, m)
    return {k: round(x, 5) for k, x in m.items()}


def ngspice_version():
    out = subprocess.run(["ngspice", "-v"], capture_output=True, text=True).stdout
    found = re.search(r"ngspice-(\S+)", out)
    if not found:
        sys.exit("cannot read ngspice version")
    return found.group(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=OUT, help="output JSON (default results/ripple.json)")
    out_path = ap.parse_args().out
    jobs = [(v, c, p) for v in VARIANTS for c, p in CASES.items()]
    jobs.append(("after", "sonar_peak", dict(CASES["duty90"], isns=I_SONAR_PEAK)))
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(os.cpu_count() or 4) as ex:
        res = list(ex.map(lambda j: run_case(*j, tmp), jobs))
    by = {}
    for (v, c, _), m in zip(jobs, res):
        by.setdefault(v, {})[c] = m

    worst = {}
    for v in VARIANTS:
        worst[v] = {
            "vpp_mV": max(by[v][c]["vpp_mV"] for c in SWEEP),
            "v40k_mV": max(by[v][c]["v40k_mV"] for c in SWEEP),
            "v40k_case": max(SWEEP, key=lambda c: by[v][c]["v40k_mV"]),
            "min_V": min(by[v][c]["min_V"] for c in SWEEP),
        }
    red = 20 * math.log10(worst["before"]["v40k_mV"] / worst["after"]["v40k_mV"])
    peak = by["after"].pop("sonar_peak")
    out = {
        "ngspice_version": ngspice_version(),
        "netlist": "power/rail.cir",
        "probe": "sonar VCC pin, v(svcc) - v(lgnd) (sonar header GND = logic GND)",
        "sim": {"tstep_s": TSTEP, "tmax_s": TMAX, "tstart_s": TSTART, "tstop_s": TSTOP,
                "window_s": [TSTART, TSTOP], "window_periods_20kHz": WINDOW_PERIODS,
                "method": "gear, uic with .ic near operating point"},
        "v40k_method": "single-bin DFT at 40 kHz over the whole-period window, peak amplitude",
        "cases": {c: {"duty": p["duty"], "back_emf_V": round(p["emf_frac"] * p["duty"] * 7.4, 3),
                      "i_sonar_A": p["isns"]} for c, p in CASES.items()},
        "variants": {k: {x: y for x, y in d.items() if x != "subckt"} for k, d in VARIANTS.items()},
        "results": by,
        "worst_over_duty_sweep": worst,
        "v40k_reduction_dB": round(red, 2),
        "v40k_reduction_inrush_dB": round(
            20 * math.log10(by["before"]["inrush"]["v40k_mV"] / by["after"]["inrush"]["v40k_mV"]), 2),
        "target_dB": 20.0,
        "meets_target": red >= 20.0,
        "after_dc_at_sonar_peak": {
            "i_sonar_A": I_SONAR_PEAK, "motor_case": "duty90",
            "dc_mean_V": peak["dc_mean_V"], "min_V": peak["min_V"],
            "sonar_min_V": SONAR_MIN_V, "margin_V": round(peak["min_V"] - SONAR_MIN_V, 5),
            "ok": peak["min_V"] >= SONAR_MIN_V,
        },
    }
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "w") as f:
        json.dump(out, f, indent=2, sort_keys=True)
        f.write("\n")
    print(f"wrote {out_path}: 40 kHz reduction {red:.1f} dB, "
          f"after DC at sonar peak {peak['dc_mean_V']:.3f} V (min {peak['min_V']:.3f} V)")


if __name__ == "__main__":
    main()
