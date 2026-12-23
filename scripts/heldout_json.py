#!/usr/bin/env python3
"""Held-out seeds (never used by the bench), v1 (--no-lidar) and v2, written to results/heldout.json.

Same runs as scripts/heldout_seeds.sh, in one JSON so RESUME_FACTS.md can quote committed numbers.
usage: scripts/heldout_json.py [--out PATH]   (run from anywhere after a build; ~20,000 simulated runs)
reproduce check: python3 scripts/heldout_json.py --out /tmp/h.json && diff /tmp/h.json results/heldout.json
"""
import json
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RANGES = [(21, 520), (521, 1020)]
MAPS = sorted(p.stem for p in (ROOT / "sim/maps").glob("map0?.json"))


def run(job):
    m, seed, extra = job
    out = subprocess.run([str(ROOT / "build/rover_sim"), "--map", f"sim/maps/{m}.json", "--seed", str(seed), *extra],
                         cwd=ROOT, capture_output=True, text=True, check=True).stdout
    hit = re.search(rf"map={m} seed={seed} success=([01])", out)
    assert hit, f"no result line for {m} seed {seed}"
    return m, hit.group(1) == "1"


def main():
    out = Path(sys.argv[sys.argv.index("--out") + 1]) if "--out" in sys.argv else ROOT / "results/heldout.json"
    res = {"tool": "scripts/heldout_json.py", "maps": MAPS, "ranges": {}}
    with ThreadPoolExecutor() as ex:
        for a, b in RANGES:
            r = res["ranges"][f"{a}-{b}"] = {}
            for name, extra in (("v1", ["--no-lidar"]), ("v2", [])):
                per = dict.fromkeys(MAPS, 0)
                jobs = [(m, s, extra) for m in MAPS for s in range(a, b + 1)]
                for m, ok in ex.map(run, jobs):
                    per[m] += ok
                r[name] = {"runs": len(jobs), "successes": sum(per.values()), "per_map": per}
    out.write_text(json.dumps(res, indent=1) + "\n")
    for k, r in res["ranges"].items():
        print(f"seeds {k}: v1 {r['v1']['successes']}/{r['v1']['runs']}  v2 {r['v2']['successes']}/{r['v2']['runs']}")


if __name__ == "__main__":
    main()
