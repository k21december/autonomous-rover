#!/usr/bin/env python3
"""v1 (sonar only) vs v2 (sonar + TF-Luna) on the same 10 maps x 20 seeds. Simulated results.

  compare_v1_v2.py --v1-rerun build/bench_nolidar.json
      exit 1 unless a fresh `rover_sim --bench --no-lidar` equals results/bench_v1.json
      (same params, overall and per-map numbers): lidar off really is the v1 rover.
  compare_v1_v2.py --table
      print the markdown table from results/bench_v1.json and results/bench.json
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
key = lambda d: (d["params_fnv"], d["overall"], d["maps"])


def ms(v):
    return "n/a" if v is None else f"{v * 1e3:.0f}"


def table(v1, v2):
    rows = ["| Map | v1 success | v2 success | v1 timeouts / collisions | v2 timeouts / collisions | v1 front reaction median (ms) | v2 front reaction median (ms) |",
            "|---|---|---|---|---|---|---|"]
    for a, b in zip(v1["maps"] + [dict(v1["overall"], name="**all**")], v2["maps"] + [dict(v2["overall"], name="**all**")]):
        rows.append(f"| {a['name']} | {a['successes']}/{a['runs']} | {b['successes']}/{b['runs']} | "
                    f"{a['timeouts']} / {a['collisions']} | {b['timeouts']} / {b['collisions']} | "
                    f"{ms(a['reaction_median_s'])} | {ms(b['reaction_median_s'])} |")
    o1, o2 = v1["overall"], v2["overall"]
    rows.append("")
    rows.append(f"Front reaction p95: v1 {ms(o1['reaction_p95_s'])} ms, v2 {ms(o2['reaction_p95_s'])} ms. "
                f"Reactions counted: v1 {o1['reactions']}, v2 {o2['reactions']}.")
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--v1-rerun")
    ap.add_argument("--table", action="store_true")
    a = ap.parse_args()
    v1 = json.loads((ROOT / "results/bench_v1.json").read_text())
    if a.v1_rerun:
        rerun = json.loads(Path(a.v1_rerun).read_text())
        if rerun.get("lidar") is not False:
            sys.exit(f"{a.v1_rerun} was not run with --no-lidar")
        if key(rerun) != key(v1):
            sys.exit("lidar-off bench differs from results/bench_v1.json: v2 changed the v1 rover")
        print(f"v1 reproduced: lidar-off bench == results/bench_v1.json ({v1['overall']['successes']}/{v1['overall']['runs']})")
    if a.table:
        print(table(v1, json.loads((ROOT / "results/bench.json").read_text())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
