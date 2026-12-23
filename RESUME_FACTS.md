# Resume facts: autonomous-rover (v1 + v2)

Supersedes the v1-only version on main (`f73d584`). That version quoted v1 numbers from `results/bench.json`, which now holds v2 results; the v1 numbers here come from `results/bench_v1.json`, which ctest reproduces exactly.

Rules for this file:
- Each number is copied from the committed file named in its row, and the check command in that row reproduces it.
- Every claim is labelled **simulated** (it comes from a model) or **designed** (a design file that passes its tool checks). **No claim is hardware-measured.** Nothing was built, flashed, programmed, fabricated, printed, ordered or quoted.
- v2 Phase 4 (QEMU loop timing) and Phase 6 (v2 PCB layout and reroute) were skipped. So this file makes **no loop-timing claim**, and **no claim that the v2 parts or the sonar filter are on the PCB**.

Run `source scripts/env.sh` first. `bash scripts/check.sh` runs every check below except the held-out run.

## v1

| Claim | Label | Number | Source file | Check |
|---|---|---|---|---|
| Obstacle-avoidance success, sonar only, 10 fixed maps x 20 seeds | simulated | 184/200 (92.0 %), 8 collisions, 8 timeouts | `results/bench_v1.json` `overall` | `ctest --test-dir build -R bench_v1_reproduces` |
| Per-map and path error, v1 | simulated | 8 of 10 maps 20/20; map06 (dead-end) 12/20, all timeouts; map07 (clutter) 12/20, all 8 collisions; empty-map RMS lateral error 0.010 m (limit 0.10 m); all maps mean \|y\| 0.139 m, RMS 0.199 m | `results/bench_v1.json` `maps`, `overall` | same |
| Front reaction time, v1 | simulated | median 55 ms, p95 109 ms (254 reactions) | `results/bench_v1.json` `overall` | same |
| Record/replay of the shared `controlStep()` | simulated | bit-identical, 0 mismatches | — (pass/fail) | `replay` step |
| ESP32 firmware (PlatformIO, esp32dev) | designed | compiles, never flashed | — | `firmware` step |
| PCB (v1 layout, KiCad 9) | designed | 80 x 60 x 1.6 mm, 2 layers; DRC 0 errors, 0 unconnected; Gerbers exported | README `hardware-table` (made from a fresh kicad-cli run), `hardware/out/mount_holes.json` | `erc`, `drc`, `fab`, `readme` steps |
| Parametric Onshape chassis built through the REST API | designed | 351 part pairs measured, smallest clearance 3.00 mm against a 2.00 mm minimum; 214 x 148 mm, ground clearance 17.7 mm | `mechanical/chassis-report.json` | `mechanical` step |

## v2

| Claim | Label | Number | Source file | Check |
|---|---|---|---|---|
| Success with TF-Luna lidar + `lidarGuard`, same 10 maps x 20 seeds | simulated | 184/200 (92.0 %), 5 collisions, 11 timeouts | `results/bench.json` `overall` | `bench` step |
| Front reaction time, v2 | simulated | median 43 ms, p95 90 ms (236 reactions); v1 was 55 / 109 ms | `results/bench.json`, `results/bench_v1.json` | `bench` step, `ctest` |
| Pop-up obstacle reaction window (lidar on) | simulated | every reaction within 10–25 ms (test bound) | `tests/test_main.cpp` `testPopupReaction` | `ctest` step |
| Straight-line tracking, empty map | simulated | RMS lateral error 0.010 m (limit 0.10 m) | `results/bench.json` map00 | `bench` step |
| Held-out seeds 21–520 (bench never used them) | simulated | v1 4547 → v2 4682 of 5000 | `results/heldout.json` | `python3 scripts/heldout_json.py --out /tmp/h.json && diff /tmp/h.json results/heldout.json` |
| Held-out seeds 521–1020 (looked at only after the rule was fixed) | simulated | v1 4538 → v2 4663 of 5000 | `results/heldout.json` | same |
| Clutter map (map07) on held-out seeds | simulated | v1 199 → v2 334 and v1 194 → v2 318 of 500 | `results/heldout.json` | same |
| iCE40UP5K sonar-echo timer (Verilog), testbench + open-toolchain bitstream | simulated + bitstream, never programmed | 522 LUTs, 334 FFs, 688 of 5280 logic cells; Fmax 28.82 MHz on the 12 MHz clock, 100.65 MHz on the SPI clock | `results/fpga_summary.json` | `fpga` step (`make -C fpga check`, then diff against the committed summary) |
| Pin budget after v2 | designed | 20 ESP32 GPIOs used, 0 spare; FPGA frees 6 sonar pins | `core/include/rover/pins.h` | `erc` step, `check_pcf.py` (in the `fpga` step) |
| Sonar supply ripple at 40 kHz, worst steady-state case, before → after the 4.7 Ω + 100 µF filter | simulated (ngspice 44.2) | 0.580 → 0.0065 mV, 38.95 dB lower (target 20 dB) | `results/ripple.json` | `noise` step (`make -C power check`) |
| Sonar supply peak-to-peak ripple, 30 % duty, before → after | simulated (ngspice) | 8.62 → 0.334 mV | `results/ripple.json` | same |
| Sonar pin DC with all three sonars at peak, after the filter | simulated (ngspice) | 3.088 V min against a 3.0 V minimum (88 mV margin) | `results/ripple.json` | same |
| Bad sonar reads, before → after the filter, at coupling x0.25 / x1 / x4 | simulated, **coupling constants assumed** | 3,887 / 7,369 / 18,404 → 2,896 at all three (= the no-ripple baseline) | `results/noise.json` | `noise` step (`scripts/check_noise.py`) |
| Success with ripple, before → after, at coupling x1 | simulated, coupling assumed | 92/200 → 184/200 | `results/noise.json` | same |
| v2 schematic (FPGA, SD, lidar, 3V3_SNS filter) | designed | ERC 0 errors / 0 warnings | README `hardware-table` | `erc` step |

## Do not claim

- Any loop-timing or CPU-load number. Phase 4 (QEMU) was skipped.
- That the v2 board, the FPGA, the SD socket or the sonar filter is laid out or routed. Phase 6 was skipped, and `layout` fails because the PCB is still the v1 board.
- That the bad-read counts predict real hardware. The coupling constants are assumptions with no datasheet behind them. The before/after direction is the robust result.
- That anything was measured on real parts.

## Safe resume lines

- Built a closed-loop simulator for an ESP32 skid-steer rover that shares one C++ control function with the firmware; with a simulated TF-Luna lidar the rover avoided obstacles in 184/200 fixed runs and cut median front reaction time from 55 ms to 43 ms (simulated).
- Designed an iCE40UP5K Verilog sonar-echo timer with a self-checking testbench and an open-toolchain bitstream (522 LUTs, 28.8 MHz Fmax against a 12 MHz clock), which freed 6 ESP32 pins for an SPI SD logger and a UART lidar (simulated and designed, never programmed).
- Used ngspice to model motor-PWM ripple on the sonar supply and designed a 4.7 Ω + 100 µF RC filter that cut the 40 kHz component by 39 dB (simulated; schematic only).
