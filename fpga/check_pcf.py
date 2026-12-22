#!/usr/bin/python3
"""Check fpga/rover.pcf against the KiCad netlist (FPGA = U5) and the ports of fpga/rtl/top.v.

Usage: check_pcf.py [--pcf PATH]   (needs kicad-cli on PATH: source scripts/env.sh)
"""
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCH = ROOT / "hardware" / "kicad" / "rover.kicad_sch"
TOP_V = ROOT / "fpga" / "rtl" / "top.v"
PCF = Path(sys.argv[2]) if sys.argv[1:2] == ["--pcf"] else ROOT / "fpga" / "rover.pcf"

PORT_NET = {
    "clk_12m": "FPGA_CLK", "fpga_sck": "FPGA_SCK", "fpga_cs_n": "FPGA_CS", "fpga_miso": "FPGA_MISO",
    **{f"sonar_{s}_{k}": f"SONAR_{s.upper()}_{k.upper()}" for s in "lfr" for k in ("trig", "echo")},
}
# power and configuration-flash nets on U5 are wired by the board, not by the bitstream
NOT_SIGNAL = re.compile(r"^(\+.*|GND|VCCPLL|FLASH_.*|FPGA_CDONE|FPGA_CRESET|unconnected-.*)$")


def u5_nets():
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "rover.xml"
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml",
                        "-o", str(out), str(SCH)], check=True, capture_output=True)
        root = ET.parse(out).getroot()
    return {node.get("pin"): n.get("name").lstrip("/")
            for n in root.iter("net") for node in n.iter("node") if node.get("ref") == "U5"}


def main():
    errors = []
    pcf = {}  # port -> pin
    for line in PCF.read_text().splitlines():
        words = line.split("#")[0].split()
        if words[:1] != ["set_io"]:
            continue
        # drop flags and their values (-pullup yes, -nowarn); what's left is port, pin
        args, i = [], 1
        while i < len(words):
            if words[i].startswith("-"):
                i += 1 if words[i] == "-nowarn" else 2
            else:
                args.append(words[i])
                i += 1
        port, pin = args
        if port in pcf:
            errors.append(f"{port}: declared twice in pcf")
        pcf[port] = pin

    for pin in {p for p in pcf.values() if list(pcf.values()).count(p) > 1}:
        errors.append(f"pin {pin} used by more than one port")

    nets = u5_nets()
    for port, pin in pcf.items():
        want, got = PORT_NET.get(port), nets.get(pin)
        if want is None:
            errors.append(f"{port}: not in PORT_NET table")
        elif got != want:
            errors.append(f"{port} pin {pin}: KiCad net is {got}, expected {want}")
        else:
            print(f"{port} {pin} {got} OK")

    covered = set(pcf.values())
    for pin, net in sorted(nets.items(), key=lambda x: int(x[0])):
        if not NOT_SIGNAL.match(net) and pin not in covered:
            errors.append(f"U5 pin {pin} net {net}: signal net with no set_io line")

    if not TOP_V.exists():
        errors.append(f"{TOP_V} not found: can't check pcf against top.v ports (written by another task)")
    else:
        src = re.sub(r"//[^\n]*|/\*.*?\*/", "", TOP_V.read_text(), flags=re.S)
        # shortcut: matches `input/output [wire|reg] [range] name, name`; upgrade if top.v uses interfaces or generate'd ports
        ports = set()
        for decl in re.findall(r"\b(?:input|output|inout)\b([^;)]*)", src):
            decl = re.sub(r"\b(?:wire|reg|logic|signed)\b|\[[^\]]*\]", " ", decl)
            ports |= {w for w in re.findall(r"[A-Za-z_]\w*", decl.split("=")[0])
                      if w not in ("input", "output", "inout")}
        errors += [f"{p}: port in top.v with no set_io line" for p in sorted(ports - pcf.keys())]
        errors += [f"{p}: set_io line with no port in top.v" for p in sorted(pcf.keys() - ports)]

    for e in errors:
        print("ERROR:", e)
    print("check_pcf: FAIL" if errors else "check_pcf: OK")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
