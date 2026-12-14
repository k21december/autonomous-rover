"""Rewrite a sim record the way firmware/main.cpp prints it: boot noise before the
header and %.9g decimals instead of %a hex floats. usage: IN.csv OUT.csv"""
import sys

lines = open(sys.argv[1]).read().splitlines()
out = ["ets Jun  8 2016 00:22:57", "rst:0x1 (POWERON_RESET),boot:0x13", "# IMU init failed"] + lines[:12] + ["# FAILSAFE sonar at k=10"]
lines = lines[10:]
for row in lines[2:]:
    c = row.split(",")
    out.append(",".join(v if "x" not in v else "%.9g" % float.fromhex(v) for v in c))
open(sys.argv[2], "w").write("\n".join(out) + "\n")
