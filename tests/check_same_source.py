"""The sim (CMake) and the firmware (PlatformIO) must compile the same control_step.cpp.
usage: check_same_source.py REPO_ROOT CMAKE_BUILD_DIR"""
import configparser
import json
import re
import sys
from pathlib import Path

root, build = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()

ini = configparser.ConfigParser(inline_comment_prefixes=(";",))
ini.read(root / "platformio.ini")
src_dir = root / ini.get("platformio", "src_dir", fallback="src")
filt = ini.get("env:esp32dev", "build_src_filter")
pio = [(src_dir / p).resolve() for p in re.findall(r"\+<([^>]*control_step\.cpp)>", filt)]
assert len(pio) == 1, f"platformio.ini build_src_filter must name control_step.cpp once: {filt!r}"

cmds = json.loads((build / "compile_commands.json").read_text())
cm = {Path(c["file"]).resolve() for c in cmds if c["file"].endswith("control_step.cpp")}
assert len(cm) == 1, f"CMake compiles {len(cm)} control_step.cpp files: {cm}"

copies = [p for p in root.rglob("control_step.cpp") if not {".pio", ".git", "build"} & set(p.relative_to(root).parts)]
assert len(copies) == 1, f"more than one control_step.cpp in the repo: {copies}"

assert pio[0] == next(iter(cm)) == copies[0].resolve(), f"pio {pio[0]} vs cmake {cm}"
print(f"same source OK: {pio[0].relative_to(root)}")
