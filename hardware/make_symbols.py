#!/usr/bin/env python3
"""Writes hardware/kicad/rover_v2.kicad_sym: single-unit copies of stock multi-unit symbols.

Why: the kicad-sch MCP place tool places only unit 1 of a multi-unit symbol, so the
iCE40UP5K (4 units in FPGA_Lattice) would lose its power and bank pins. This merges the
units side by side into one unit. Pins, numbers, names and electrical types are unchanged.
"""
import re
from pathlib import Path

STOCK = Path("/usr/share/kicad/symbols")
OUT = Path(__file__).resolve().parent / "kicad" / "rover_v2.kicad_sym"
DX = 38.1  # mm between merged units, a multiple of the 1.27 mm grid


def block(text: str, start: int) -> str:
    """Return the balanced s-expression that opens at text[start] == '('."""
    depth = 0
    for i in range(start, len(text)):
        depth += {"(": 1, ")": -1}.get(text[i], 0)
        if depth == 0:
            return text[start:i + 1]
    raise ValueError("unbalanced")


def shift(body: str, dx: float) -> str:
    return re.sub(r"\((at|start|end|xy|center|mid) (-?[\d.]+) ",
                  lambda m: f"({m.group(1)} {float(m.group(2)) + dx:g} ", body)


def flatten(lib: str, name: str, new: str) -> str:
    text = (STOCK / f"{lib}.kicad_sym").read_text()
    sym = block(text, text.index(f'(symbol "{name}"'))
    units = [m.start() for m in re.finditer(rf'\(symbol "{re.escape(name)}_(\d+)_\d+"', sym)]
    parts = [block(sym, u) for u in units]
    head = sym[:units[0]]
    head = re.sub(r'\(property "ki_locked".*?\n\t\t\)\n', "", head, flags=re.S)
    head = head.replace(f'(symbol "{name}"', f'(symbol "{new}"', 1)
    bodies = []
    for k, p in enumerate(parts):
        inner = p[p.index("\n"):p.rindex(")")]  # drop the unit's own (symbol "..." header and close
        bodies.append(shift(inner, k * DX))
    merged = f'(symbol "{new}_1_1"' + "".join(bodies) + ")"
    return head + merged + "\n\t)"


def main():
    syms = [flatten("FPGA_Lattice", "ICE40UP5K-SG48ITR", "ICE40UP5K-SG48ITR_1U")]
    OUT.write_text("(kicad_symbol_lib\n\t(version 20241209)\n\t(generator \"rover_make_symbols\")\n\t"
                   + "\n\t".join(syms) + "\n)\n")
    print("wrote", OUT)


if __name__ == "__main__":
    main()
