#!/usr/bin/env python3
"""Validate results/bench.json independently of rover_sim.

Checks: 10 maps x seeds 1..20, no negative reaction times, each map's sha256 equals sim/maps/MANIFEST.sha256
and the file on disk, every aggregate re-derived from the per-run rows, and the
pass thresholds. Exit 0 only if all hold.
usage: check_bench.py results/bench.json [--root REPO_ROOT]
"""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

N_MAPS, SEEDS = 10, list(range(1, 21))
# Same numbers as sim/bench.cpp; kept here too so editing one file cannot loosen the check.
THRESHOLDS = {"min_success": 0.85, "min_success_map00": 1.0,
              "max_rms_lat_map00_m": 0.10, "max_reaction_median_s": 0.150}


def quantile(v, q):
    """Linear interpolation between order statistics (numpy default), as in bench.cpp."""
    if not v:
        return None
    v = sorted(v)
    pos = q * (len(v) - 1)
    i = int(pos)
    return v[i] + (pos - i) * (v[i + 1] - v[i]) if i + 1 < len(v) else v[i]


def close(a, b, tol=1e-4):
    if a is None or b is None:
        return a is b
    return math.isclose(a, b, rel_tol=tol, abs_tol=1e-6)


def aggregate(runs):
    n_y = sum(r["n_y"] for r in runs)
    rx = [x for r in runs for x in r["reactions_s"]]
    return {
        "runs": len(runs),
        "successes": sum(r["success"] for r in runs),
        "success_rate": sum(r["success"] for r in runs) / len(runs),
        "collisions": sum(r["collision"] for r in runs),
        "timeouts": sum(r["timeout"] for r in runs),
        "rms_lat_m": math.sqrt(sum(r["sum_y2"] for r in runs) / n_y),
        "mean_lat_m": sum(r["sum_abs_y"] for r in runs) / n_y,
        "reactions": len(rx),
        "already_responding": sum(r["already_responding"] for r in runs),
        "side_only_passes": sum(r["side_only_passes"] for r in runs),
        "reaction_median_s": quantile(rx, 0.5),
        "reaction_p95_s": quantile(rx, 0.95),
    }


def check(bench, root):
    errors = []
    manifest = {}
    for line in (root / "sim/maps/MANIFEST.sha256").read_text().splitlines():
        if line.strip():
            h, name = line.split()
            manifest[name] = h

    maps = bench.get("maps", [])
    if len(maps) != N_MAPS:
        errors.append(f"expected {N_MAPS} maps, got {len(maps)}")
    all_runs = []
    for i, m in enumerate(maps):
        fname = f"map{i:02d}.json"
        tag = m.get("name", fname)
        if Path(m.get("file", "")).name != fname:
            errors.append(f"{tag}: file {m.get('file')} is not {fname}")
        if m.get("sha256") != manifest.get(fname):
            errors.append(f"{tag}: sha256 {m.get('sha256')} != MANIFEST {manifest.get(fname)}")
        disk = hashlib.sha256((root / "sim/maps" / fname).read_bytes()).hexdigest()
        if disk != manifest.get(fname):
            errors.append(f"{fname} on disk does not match MANIFEST.sha256")
        runs = m.get("runs_detail", [])
        if sorted(r["seed"] for r in runs) != SEEDS:
            errors.append(f"{tag}: seeds are not exactly 1..20")
            continue
        for r in runs:
            if any(x < 0 for x in r["reactions_s"]):
                errors.append(f"{tag} seed {r['seed']}: negative reaction time {min(r['reactions_s'])}")
            if r["success"] != int(not r["collision"] and not r["timeout"]):
                errors.append(f"{tag} seed {r['seed']}: success flag inconsistent with collision/timeout")
        agg = aggregate(runs)
        for k, v in agg.items():
            if not close(m.get(k), v):
                errors.append(f"{tag}: {k} reported {m.get(k)} but runs give {v}")
        all_runs += runs

    if all_runs:
        overall = aggregate(all_runs)
        for k, v in overall.items():
            if not close(bench["overall"].get(k), v):
                errors.append(f"overall: {k} reported {bench['overall'].get(k)} but runs give {v}")
        m0 = aggregate(maps[0]["runs_detail"]) if maps and maps[0].get("runs_detail") else None
        med = overall["reaction_median_s"]
        if overall["success_rate"] < THRESHOLDS["min_success"]:
            errors.append(f"overall success {overall['success_rate']:.3f} < {THRESHOLDS['min_success']}")
        if m0 and m0["success_rate"] < THRESHOLDS["min_success_map00"]:
            errors.append(f"map00 success {m0['success_rate']:.3f} < {THRESHOLDS['min_success_map00']}")
        if m0 and m0["rms_lat_m"] > THRESHOLDS["max_rms_lat_map00_m"]:
            errors.append(f"map00 RMS lateral {m0['rms_lat_m']:.3f} m > {THRESHOLDS['max_rms_lat_map00_m']} m")
        if med is None or med > THRESHOLDS["max_reaction_median_s"]:
            errors.append(f"median reaction {med} s > {THRESHOLDS['max_reaction_median_s']} s")
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bench_json")
    ap.add_argument("--root", default=str(Path(__file__).resolve().parent.parent))
    a = ap.parse_args()
    try:
        bench = json.loads(Path(a.bench_json).read_text())
        errors = check(bench, Path(a.root))
    except (OSError, ValueError, KeyError, TypeError, ZeroDivisionError) as e:
        errors = [f"cannot validate: {type(e).__name__}: {e}"]
    if errors:
        print("check_bench FAIL")
        for e in errors:
            print("  " + e)
        return 1
    o = bench["overall"]
    print(f"check_bench OK: {len(bench['maps'])} maps x {len(SEEDS)} seeds, manifest hashes match, "
          f"success {o['successes']}/{o['runs']}, median reaction {o['reaction_median_s'] * 1e3:.0f} ms "
          f"(commit {bench.get('git_commit')})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
