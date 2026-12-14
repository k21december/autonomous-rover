#!/usr/bin/env python3
"""Fail if README.md has drifted from the data it quotes.

Three README tables sit between <!-- NAME:start --> / <!-- NAME:end --> markers and are compared
character for character with tables regenerated here:
  bench-table      from results/bench.json        (scripts/bench_table.py)
  clearance-table  from mechanical/chassis-report.json
  hardware-table   from a fresh kicad-cli ERC and DRC run, mount_holes.json and the board's layer count
Also fails if a required section heading is missing.
usage: check_readme.py [--write]    --write regenerates the three tables in place
"""
import difflib
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
from bench_table import table as bench_table  # noqa: E402

README = ROOT / "README.md"
KICAD = ROOT / "hardware/kicad"
SECTIONS = ["Overview", "Architecture", "How the shared controlStep works", "Design decisions",
            "Simulator models and noise", "Metrics definitions", "Results", "Hardware status",
            "Mechanical clearances", "Simulated vs built", "Known limitations and risks", "Reproduce"]


def clearance_table(rep):
    lines = ["| Clearance (measured in Onshape) | Min (mm) | Closest pair |", "|---|---|---|"]
    for k, v in rep["clearances"].items():
        lines.append(f"| `{k}` | {v['min_mm']:.2f} | {v['pair'][0]} / {v['pair'][1]} |")
    lines.append(f"| **required minimum** (`min_clear_mm`) | {rep['min_clear_mm']:.2f} | every pair above |")
    o = rep["overall_mm"]
    lines += ["", f"Pairs measured: {rep['pairs_measured']}. Overall {o['length']:.0f} x {o['width']:.0f} mm, "
              f"{o['height_above_ground']:.1f} mm tall, ground clearance {rep['ground_clearance_mm']:.1f} mm "
              f"(lowest part: {rep['lowest_part']})."]
    return "\n".join(lines)


def kicad_json(args):
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "r.json"
        subprocess.run(["kicad-cli", *args[:2], "--severity-all", "--format", "json", "-o", str(out), *args[2:]],
                       check=True, capture_output=True)
        return json.loads(out.read_text())


def hardware_table():
    erc = kicad_json(["sch", "erc", str(KICAD / "rover.kicad_sch")])
    erc_v = [v for s in erc["sheets"] for v in s["violations"]]
    drc = kicad_json(["pcb", "drc", "--schematic-parity", str(KICAD / "rover.kicad_pcb")])
    sev = lambda vs, s: sum(v["severity"] == s for v in vs)
    import pcbnew  # KiCad's own Python module, ships with KiCad
    layers = pcbnew.LoadBoard(str(KICAD / "rover.kicad_pcb")).GetCopperLayerCount()
    b = json.loads((ROOT / "hardware/out/mount_holes.json").read_text())["board"]
    warn = ", ".join(sorted(v["type"] for v in drc["violations"] if v["severity"] == "warning")) or "none"
    return "\n".join([
        "| Item | Value |", "|---|---|",
        f"| ERC errors / warnings (`--severity-all`) | {sev(erc_v, 'error')} / {sev(erc_v, 'warning')} |",
        f"| DRC errors / warnings | {sev(drc['violations'], 'error')} / {sev(drc['violations'], 'warning')} |",
        f"| DRC warnings present | {warn} |",
        f"| Unconnected items | {len(drc['unconnected_items'])} |",
        f"| Schematic parity issues | {len(drc['schematic_parity'])} |",
        f"| Board size | {b['width']:g} x {b['height']:g} x {b['thickness']:g} mm |",
        f"| Copper layers | {layers} |",
    ])


def block(text, name):
    m = re.search(rf"<!-- {name}:start -->\n(.*?)\n<!-- {name}:end -->", text, re.S)
    return m.group(1) if m else None


def main():
    text = README.read_text()
    want = {
        "bench-table": bench_table(json.loads((ROOT / "results/bench.json").read_text())),
        "clearance-table": clearance_table(json.loads((ROOT / "mechanical/chassis-report.json").read_text())),
        "hardware-table": hardware_table(),
    }
    fails = []
    for name, t in want.items():
        got = block(text, name)
        if "--write" in sys.argv and got is not None:
            text = text.replace(f"<!-- {name}:start -->\n{got}\n", f"<!-- {name}:start -->\n{t}\n")
        elif got is None:
            fails.append(f"{name}: markers <!-- {name}:start --> / <!-- {name}:end --> not found")
        elif got != t:
            diff = "\n".join(difflib.unified_diff(got.splitlines(), t.splitlines(), "README", "expected", lineterm=""))
            fails.append(f"{name} differs from its source:\n{diff}")
    if "--write" in sys.argv:
        README.write_text(text)
    heads = set(re.findall(r"^## (.+?)\s*$", text, re.M))
    fails += [f"missing section: ## {s}" for s in SECTIONS if s not in heads]
    print("README OK: tables match bench.json, chassis-report.json and a fresh ERC/DRC" if not fails
          else "README FAIL:\n" + "\n".join(fails))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
