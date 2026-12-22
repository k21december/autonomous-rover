#!/usr/bin/python3
"""Summarise the yosys + nextpnr reports in build/, write build/summary.json, assert size and timing budgets."""
import json
import sys
from pathlib import Path

B = Path(__file__).resolve().parent / "build"
cells = json.loads((B / "yosys_stat.json").read_text())["design"]["num_cells_by_type"]
pnr = json.loads((B / "nextpnr_report.json").read_text())
util = pnr["utilization"]
s = {
    "luts": cells.get("SB_LUT4", 0),
    "ffs": sum(n for c, n in cells.items() if c.startswith("SB_DFF")),
    "carry": cells.get("SB_CARRY", 0),
    "lc_used": util["ICESTORM_LC"]["used"], "lc_total": util["ICESTORM_LC"]["available"],
    "io_used": util["SB_IO"]["used"], "io_total": util["SB_IO"]["available"],
    "fmax_mhz": {k: {"achieved": round(v["achieved"], 2), "constraint": v["constraint"]} for k, v in pnr["fmax"].items()},
}
(B / "summary.json").write_text(json.dumps(s, indent=2) + "\n")
print(f"LUTs {s['luts']}  FFs {s['ffs']}  SB_CARRY {s['carry']}  "
      f"LCs {s['lc_used']}/{s['lc_total']}  IO {s['io_used']}/{s['io_total']}")
for k, v in s["fmax_mhz"].items():
    print(f"Fmax {k}: {v['achieved']} MHz (constraint {v['constraint']} MHz)")


def fmax(sub):
    return next((v["achieved"] for k, v in s["fmax_mhz"].items() if sub in k), None)


fail = []
if s["luts"] > 1000:
    fail.append(f"LUTs {s['luts']} > 1000")
clk = fmax("clk_12m")
if clk is None:
    fail.append("clk_12m domain missing from nextpnr fmax report")
elif clk < 24:  # 2x the 12 MHz oscillator
    fail.append(f"clk_12m Fmax {clk:.2f} MHz < 24 MHz")
sck = fmax("fpga_sck")
if sck is None:
    print("WARN: fpga_sck domain missing from nextpnr fmax report")
elif sck < 8:  # 2x the 4 MHz SPI clock
    fail.append(f"fpga_sck Fmax {sck:.2f} MHz < 8 MHz")
for f in fail:
    print("FAIL:", f)
sys.exit(1 if fail else 0)
