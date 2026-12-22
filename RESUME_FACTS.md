# Resume facts: autonomous-rover v1

Every number here is copied from a committed results file or README table at v1 (commit `41ba332`). Source in brackets. All control results are **simulated**. No physical rover, PCB or chassis has been built, flashed, fabricated or printed.

## Control (simulated)

Source: `results/bench.json` (bench run at commit `d170a49`, params `9afce0b3`), re-derived by `scripts/check_bench.py`.

- 10 obstacle maps x 20 seeds = 200 closed-loop runs, with the same `controlStep()` and `RoverParams` the ESP32 firmware compiles.
- Obstacle-avoidance success: **92.0 % (184/200)**, against a 85 % threshold set before tuning. 8 collisions, 8 timeouts.
- 8 of 10 maps at 20/20. map06 (dead-end pocket) 12/20, all timeouts. map07 (clutter) 12/20, all collisions while reversing with no rear sensor.
- Empty-corridor path error (map00): **RMS lateral error 0.010 m** (threshold 0.10 m), 20/20 success.
- Overall lateral error: mean |y| 0.139 m, RMS 0.199 m.
- Reaction time (box inside 0.80 m of the front sonar to the first slowing command): **median 55 ms, p95 109 ms** over 254 timed encounters, 0 missed. Threshold: median <= 150 ms. The noise-free budget is 20-80 ms (60 ms round-robin sonar cycle plus one 20 ms tick). [README, Results]
- Pop-up obstacle unit test: reactions measured 20-75 ms against a 20-100 ms bound. [README, Results]
- Tuning sweep: 3 x 3 grid of `d_backup_clear` x `backup_max_time` gave 147-184 successes out of 200, so the defaults stayed. [README, Results]

## PCB (designed and checked, not fabricated)

Source: README, Hardware status (generated from fresh `kicad-cli` ERC/DRC by `check_readme.py`).

- ERC: 0 errors / 0 warnings at `--severity-all`.
- DRC: 0 errors, 0 unconnected, 0 schematic parity issues. 2 warnings, both accepted with written reasons (`silk_edge_clearance`, `lib_footprint_mismatch` on the ESP32 module).
- 80 x 60 x 1.6 mm, 2 layers, routed with Freerouting: 652 track segments, 71 vias, about 2.0 m of track.
- Separate GND and GND_MOT pours joined at a single star point; four M3 mounting holes exported to `hardware/out/mount_holes.json` for the chassis.
- Gerbers, Excellon drill, BOM, pick-and-place and schematic PDF exported. Never sent to a fab.

## Chassis (designed in Onshape through the API, not printed)

Source: README, Mechanical clearances (from `mechanical/chassis-report.json`, measured live in Onshape).

- 351 part pairs measured. Smallest clearance 3.00 mm (deck to motor FL) against a 2.00 mm required minimum.
- Overall 214 x 148 mm, 99.7 mm tall, ground clearance 17.7 mm.
- PCB mount positions come from the KiCad hole file. PCB to battery bay is 10.00 mm, and the sonar beam cone to the nearest chassis part is 5.92 mm.

## Firmware

- Compiles for `esp32dev` with `pio run`. Never uploaded to a board. [README, Simulated vs built]
- Record/replay is bit-exact on the desktop. [README, Simulated vs built]

## Not claimed

No bench, motor, current or timing measurement on real parts. Simulator motor constants and the 1.5 skid-steer factor are assumed, so real-world success rates will be lower. [README, Known limitations]
