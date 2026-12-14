"""check_bench.py must accept a consistent bench file and reject tampered ones.
Synthetic data, so this runs before (and independently of) rover_sim --bench."""
import copy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import check_bench  # noqa: E402

manifest = dict(reversed(l.split()) for l in (ROOT / "sim/maps/MANIFEST.sha256").read_text().splitlines() if l)


def run(seed, success=1, collision=0, timeout=0, reactions=(0.05,)):
    return {"seed": seed, "success": success, "collision": collision, "timeout": timeout, "time_s": 9.0,
            "sum_y2": 0.01 * 9000, "sum_abs_y": 0.05 * 9000, "n_y": 9000, "missed": 0, "already_responding": 0,
            "side_only_passes": 0, "reactions_s": list(reactions)}


def make():
    maps = []
    for i in range(10):
        runs = [run(s) for s in range(1, 21)]
        m = {"name": f"map{i:02d}", "file": f"sim/maps/map{i:02d}.json", "sha256": manifest[f"map{i:02d}.json"],
             "runs_detail": runs}
        m.update(check_bench.aggregate(runs))
        maps.append(m)
    overall = check_bench.aggregate([r for m in maps for r in m["runs_detail"]])
    return {"maps": maps, "overall": overall}


def errors(b):
    return check_bench.check(b, ROOT)


good = make()
assert errors(good) == [], errors(good)

b = copy.deepcopy(good)
b["maps"][3]["sha256"] = "0" * 64
assert any("MANIFEST" in e for e in errors(b))

b = copy.deepcopy(good)
del b["maps"][5]["runs_detail"][7]
assert any("seeds" in e for e in errors(b))

b = copy.deepcopy(good)
b["overall"]["success_rate"] = 1.5  # summary not backed by the runs
assert any("overall: success_rate" in e for e in errors(b))

b = copy.deepcopy(good)
b["maps"][0]["runs_detail"][0].update(success=0, collision=1)  # map00 must be 20/20
b["maps"][0].update(check_bench.aggregate(b["maps"][0]["runs_detail"]))
b["overall"] = check_bench.aggregate([r for m in b["maps"] for r in m["runs_detail"]])
assert any("map00 success" in e for e in errors(b))

b = copy.deepcopy(good)
b["maps"][2]["runs_detail"][0]["success"] = 0  # flag contradicts collision/timeout
assert any("inconsistent" in e for e in errors(b))

b = copy.deepcopy(good)
b["maps"][4]["runs_detail"][2]["reactions_s"] = [-0.01]  # reactions are clamped to >= 0 in the sim
assert any("negative reaction" in e for e in errors(b))

assert check_bench.quantile([1, 2, 3, 4], 0.5) == 2.5
print("test_check_bench OK")
