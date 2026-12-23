#!/usr/bin/env python3
"""Phase 5 noise check (PLAN_V2): run from the repo root after a build.

Asserts: results/noise.json was made from the committed results/ripple.json, a fresh seeded
noise bench reproduces it byte for byte, and the fixed ('after') rail gives fewer bad sonar
reads than 'before' at every coupling. The ngspice side (2 % reproduction, >= 20 dB,
>= 3.0 V) is checked by `make -C power check`; the committed numbers are re-read here too.
"""
import json
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(ROOT)
NOISE, RIPPLE, SIM = "results/noise.json", "results/ripple.json", "./build/rover_sim"

fails = []
def check(ok, msg):
    print(("ok   " if ok else "FAIL ") + msg)
    if not ok:
        fails.append(msg)

ripple, noise = json.load(open(RIPPLE)), json.load(open(NOISE))
check(ripple["v40k_reduction_dB"] >= 20.0, f"40 kHz reduction {ripple['v40k_reduction_dB']} dB >= 20 dB")
dc = ripple["after_dc_at_sonar_peak"]["min_V"]
check(dc >= 3.0, f"3V3_SNS min at 45 mA sonar peak {dc} V >= 3.0 V")

for v in ("before", "after"):
    for case in ("duty30", "duty60", "duty90"):
        want = ripple["results"][v][case]["v40k_mV"]
        got = noise["v40k_mV"][v][case]
        check(abs(got - want) <= 1e-9 + 1e-6 * abs(want), f"noise.json {v}/{case} V40 {got} mV = ripple.json {want} mV")

with tempfile.TemporaryDirectory() as tmp:
    fresh = os.path.join(tmp, "noise.json")
    r = subprocess.run([SIM, "--bench", "--ripple", RIPPLE, "--json", fresh], capture_output=True, text=True)
    check(r.returncode == 0, f"noise bench exit {r.returncode} {r.stderr.strip()[-300:]}")
    same = r.returncode == 0 and open(fresh, "rb").read() == open(NOISE, "rb").read()
    check(same, "fresh seeded noise bench equals committed results/noise.json byte for byte")

cfg = noise["configs"]
for c in noise["couplings"]:
    b, a = cfg[f"before_x{c:g}"]["bad_reads"], cfg[f"after_x{c:g}"]["bad_reads"]
    check(a < b, f"coupling x{c:g}: after bad reads {a} < before {b}")

print("check_noise: " + ("FAILED" if fails else "all passed"))
sys.exit(1 if fails else 0)
