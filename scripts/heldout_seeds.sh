#!/usr/bin/env bash
# Success count on seeds outside the bench (simulated), to tell a real controller change from seed luck.
# usage: scripts/heldout_seeds.sh FIRST_SEED LAST_SEED [--no-lidar]   (needs build/rover_sim)
# prints: total successes, runs, then successes per map
set -euo pipefail
cd "$(dirname "$0")/.."
first=$1 last=$2 extra=${3:-}
out=$(for m in sim/maps/map0?.json; do for s in $(seq "$first" "$last"); do echo "$m $s"; done; done |
  xargs -P "$(nproc)" -n 2 sh -c './build/rover_sim --map "$0" --seed "$1" '"$extra"' | grep -o "map=map[0-9]* seed=[0-9]* success=[01]"')
echo "successes $(grep -c 'success=1' <<<"$out") / $(wc -l <<<"$out")"
grep 'success=1' <<<"$out" | cut -d' ' -f1 | sort | uniq -c | awk '{printf "%s %s\n", substr($2,5), $1}'
