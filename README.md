# autonomous-rover

An ESP32 skid-steer rover, designed end to end and tested in simulation. One C++17 function, `controlStep()`, is compiled into both the ESP32 firmware and a desktop closed-loop simulator, so the code that was benchmarked is the code that would run on the board. Around it: a KiCad PCB, a parametric Onshape chassis built through the REST API, and, in v2, a TF-Luna lidar, an iCE40 FPGA sonar timer, an SD logger and an RC filter on the sonar supply.

Built by Krishaan Somwanshi. Every number below is checked against its source file by `bash scripts/check.sh`. Resume-safe claims, each labelled simulated or designed: [RESUME_FACTS.md](RESUME_FACTS.md). v2 plan: [PLAN_V2.md](PLAN_V2.md).

## Simulated vs real

Nothing in this repo was built. No board was assembled, flashed, programmed, fabricated, printed, ordered or quoted, and no number was measured on real parts.

- **Simulated** (numbers from a model): obstacle-avoidance success, reaction times and lateral error (desktop simulator with motor, chassis and sensor noise models); the FPGA timer (Verilog testbench); supply ripple (ngspice); bad sonar reads (noise bench, coupling constants assumed).
- **Designed** (files that pass their tool checks): ESP32 firmware (compiles, never flashed), PCB (ERC/DRC clean, Gerbers exported, never fabricated), FPGA bitstream (built, never programmed), Onshape chassis (clearances measured on the CAD solids, never printed).
- **Skipped in v2**: loop timing on QEMU (Phase 4) and the v2 PCB layout (Phase 6). The PCB is still the v1 board, and the sonar filter exists only in the schematic.
- **v1** is the sonar-only version. It was simulated and designed, not built, same as v2.

The full item-by-item table is in [Simulated vs built](#simulated-vs-built).

## At a glance

All simulated or designed, see above.

| Measure | v1 (sonar only) | v2 (lidar + lidarGuard) | Source |
|---|---|---|---|
| Success, 10 fixed maps x 20 seeds | 184/200 | 184/200 | `results/bench_v1.json`, `results/bench.json` |
| Collisions / timeouts in those 200 runs | 8 / 8 | 5 / 11 | same |
| Front reaction time, median / p95 | 55 / 109 ms | 43 / 90 ms | same |
| Held-out seeds 21-520 (5000 runs) | 4547 | 4682 | `results/heldout.json` |
| Held-out seeds 521-1020 (5000 runs) | 4538 | 4663 | `results/heldout.json` |
| Clutter map, held-out seeds 21-520 (500 runs) | 199 | 334 | `results/heldout.json` |

| v2 design item | Value | Source |
|---|---|---|
| iCE40UP5K sonar timer | 522 LUTs, 688 of 5280 logic cells, Fmax 28.82 MHz against a 12 MHz clock | `results/fpga_summary.json` |
| Sonar supply ripple at 40 kHz, before / after the 4.7 Ω + 100 µF filter | 0.580 / 0.0065 mV, 38.95 dB lower (target 20 dB) | `results/ripple.json` |
| PCB (v1 layout) | 80 x 60 mm, 2 layers, ERC 0, DRC 0 errors, 0 unconnected | [Hardware status](#hardware-status) |

## Overview

A 4-wheel skid-steer ESP32 rover. It drives along a straight reference line (y = 0) toward a goal line at x = 3.5 m, steers around obstacles seen by three ultrasonic sensors, then comes back to the line. The arena is 4.0 x 1.6 m with walls. A run counts as a success if the rover reaches the goal within 30 s without touching anything.

The project has five parts, each with its own check (all run by `bash scripts/check.sh`):

1. **Firmware** (`core/`, `firmware/`): one portable C++17 function, `controlStep()`, drives four DC motors through two TB6612FNG drivers and avoids obstacles with three HC-SR04P sonars and an MPU-6050 gyro. Compiled with PlatformIO for `esp32dev`, never flashed.
2. **Simulator** (`sim/`): closed loop around the same `controlStep()` source file, with motor, chassis and sensor models and noise. Record/replay is bit-exact. A benchmark runs 10 fixed maps x 20 seeds.
3. **PCB** (`hardware/`): KiCad 9, 80 x 60 mm, 2 layers, separate motor and logic rails with a star ground. ERC clean, routed with Freerouting to 0 DRC errors and 0 unconnected, Gerbers exported.
4. **Chassis** (`mechanical/`): a parametric Onshape Part Studio built entirely through the REST API, with PCB standoffs placed from the KiCad hole positions and every clearance measured on the solids.
5. **This README**: `scripts/check_readme.py` fails if any results, clearance or ERC/DRC number here differs from its source.

v2 adds an FPGA sonar timer, a TF-Luna lidar, an SD logger and a sonar supply filter (see [v2](#v2-see-plan_v2md)). v2 Phases 4 (QEMU loop timing) and 6 (v2 PCB layout) were skipped, so the PCB is still the v1 board.

Nothing has been assembled, flashed, ordered or quoted. All performance numbers are simulated (see [Simulated vs built](#simulated-vs-built)).

| PCB, top side (`hardware/out/rover-pcb-top.svg`) | Chassis, rendered from the live Onshape model (`mechanical/chassis-iso.png`) |
|---|---|
| ![PCB top](hardware/out/rover-pcb-top.svg) | ![Chassis](mechanical/chassis-iso.png) |

## Architecture

```
                       core/  (portable C++17, no Arduino, no heap, no I/O)
                       ├─ include/rover/control_step.h   RoverInputs, RoverState, RoverParams, MotorCommands
                       ├─ include/rover/pins.h           ESP32 pin map (single source; checked against the KiCad netlist)
                       └─ src/control_step.cpp           controlStep(): heading hold + reactive avoidance + wheel mixing
                                 ▲                                   ▲
                 same .cpp file  │                                   │ same .cpp file
                                 │                                   │
firmware/ (PlatformIO, esp32dev, Arduino)                sim/ (CMake, desktop)
  main.cpp: 50 Hz loop, failsafe                           physics 1 kHz: motor (1st order, deadband, gain mismatch,
  hal_motors: LEDC 20 kHz PWM -> 2x TB6612FNG              battery sag) -> skid-steer chassis (slip noise)
  hal_sonar: 3x HC-SR04P, round-robin, echo by ISR         -> sensors (ultrasonic cone ray-cast w/ noise+dropout,
  hal_imu: MPU-6050 gyro Z over I2C                        gyro noise+bias, vbat noise) -> controlStep() at 50 Hz
  hal_vbat: ADC1 divider                                   record CSV (hex floats) / replay asserts bit-identical outputs
  `pio run` compile only, never upload                     bench: 10 fixed maps x 20 seeds -> results/bench.json

hardware/kicad/rover.kicad_sch --ERC--> rover.kicad_pcb (net classes, 4x M3) --DSN--> Freerouting --SES--> DRC
       │ netlist vs core/include/rover/pins.h                                                    │
       ▼                                                                                         ▼
                                       hardware/out/{gerbers/, bom.csv, rover-pos.csv, mount_holes.json}
                                                                       │
mechanical/onshape/chassis.py --REST (keys from env)--> Onshape Part Studio (deck, 4 motor mounts, battery bay,
                                       3 sonar brackets, PCB standoffs at mount_holes.json) -> mechanical/chassis-report.json
                                                                       │
README.md <-- scripts/check_readme.py compares its tables with results/bench.json, chassis-report.json, fresh ERC/DRC
scripts/check.sh: runs every phase check in order, prints a STEP / RESULT table
```

| Path | What is there |
|---|---|
| `core/` | `controlStep()`, its parameter struct, the pin map |
| `firmware/` | `main.cpp` (loop, failsafe, log) and the four HAL files (`hal_motors`, `hal_sonar`, `hal_imu`, `hal_vbat`) |
| `sim/` | world and sensor models (`world.cpp`), one closed-loop run (`run.cpp`), metrics, bench, CLI, and the 10 maps with `MANIFEST.sha256` |
| `tests/` | C++ unit tests (one file, plain `CHECK` macro), same-source check, firmware-log replay, `check_bench.py` tamper tests |
| `scripts/` | `check.sh`, `check_bench.py` (re-derives every bench number), `bench_table.py`, `check_readme.py` |
| `hardware/` | KiCad project, placement/routing/fix-up scripts, ERC/DRC/layout checks, `out/` fab files |
| `mechanical/` | `onshape/` (params, FeatureScript, REST client, build script), `check_fit.py`, pytest geometry tests, the live report. More detail in [mechanical/README.md](mechanical/README.md) |
| `PLAN.md`, `plan.json` | the plan, the phase list and the check command for each phase |

## How the shared controlStep works

```cpp
MotorCommands controlStep(const RoverInputs& in, RoverState& state, const RoverParams& p);
```

`RoverInputs` holds dt, the three sonar ranges with a "fresh" flag each, gyro z and battery voltage. `RoverState` is everything the controller remembers. `MotorCommands` holds four duties in [-1, 1] plus debug fields (mode, heading, lateral, fwd, turn). There are no globals, no heap, no I/O, no Arduino headers and only float math.

**One copy, two builds.** CMake compiles `core/src/control_step.cpp` into the simulator and tests. PlatformIO compiles the same file through `build_src_filter = +<*> +<../core/src/control_step.cpp>`. The ctest `firmware_sim_same_source` reads `platformio.ini` and `compile_commands.json` and checks that both point at the same file and that the repo has exactly one `control_step.cpp`.

**One call per 20 ms tick:**

1. **Sensors in.** Only one sonar has a fresh reading per tick (round-robin, so each refreshes every 60 ms). Each sonar keeps the min of its last two readings, so a single dropout (which reads max range) cannot make an obstacle vanish.
2. **Heading.** For the first 0.5 s the robot stands still and averages the gyro into a bias (mode CALIBRATE). After that, heading = integral of (gyro_z - bias).
3. **Lateral offset**, dead-reckoned: `lateral += fwd * v_per_duty * sin(heading) * dt`. TT motors have no encoders, so the commanded speed is the only speed estimate.
4. **Mode**: CRUISE, AVOID_LEFT, AVOID_RIGHT or BACKUP (table below).
5. **Turn command**: `turn = kp * (psi_ref - heading) - kd * gyro_rate`, clamped to ±0.40.
6. **Mixing**: `left = fwd - turn`, `right = fwd + turn`, times `v_nominal / vbat`, capped at `max_duty` 0.70. When a wheel would saturate, forward speed is cut first so the turn survives.

| Mode | Enters when | Does | Leaves when |
|---|---|---|---|
| CRUISE | after CALIBRATE, or AVOID done | speed scales from 100 % (front >= 0.80 m) down to 35 % (front <= 0.30 m). Heading ref = `-k_lat * lateral` (back to the line), or 0 during a 0.5 m post-avoid "commit". A side sonar under 0.30 m pushes the heading away | front < 0.35 m -> AVOID (side with more room); front < 0.15 m -> BACKUP; side < 0.18 m (after 0.2 s dwell) -> AVOID away from it |
| AVOID_L / AVOID_R | see above | pivot in place until the front reads > 0.60 m, then lock that heading plus a 0.15 rad margin and creep forward at 0.30 | obstacle-side sonar > 0.65 m for 0.20 m of travel and >= 0.4 s in AVOID -> CRUISE. Front < 0.15 m, 2.5 s timeout, or turned 1.1 rad and still blocked -> BACKUP |
| BACKUP | see above | turn back to the approach heading, then reverse | >= 0.6 s and front > 1.0 m, or 2 s -> AVOID on the side with more room (ties: opposite to last time), aimed at the steepest allowed heading |

**Record/replay.** `rover_sim --record` writes every tick's inputs and outputs as hex floats (`%a`, exact round trip) with an FNV-1a hash of `RoverParams` in the header. `--replay` feeds the inputs back through `controlStep()` and exits 1 unless every output is bit-identical. The firmware logs the same 19 columns (`%.9g`, also exact for float), so a serial capture from a real rover replays the same way. The ctest `firmware_log_replay` checks that path.

## Design decisions

Each paragraph is a choice, the numbers behind it, and what it costs.

### Control and firmware

**One pure function with explicit state.** The simulator tests the code that would run on the ESP32, not a copy of it. With no globals or I/O, the same inputs always give the same outputs, which is what makes record/replay exact. `core` builds with `-Wdouble-promotion -Wfloat-conversion -Werror` because the ESP32 FPU is single precision and a stray double would be emulated in software. Both builds use `-ffp-contract=off` so GCC does not fuse multiply-adds on Xtensa and round differently from x86.

**TB6612FNG instead of L298N.** The TB6612 is a MOSFET bridge with about 0.5 Ω total, so at 1 A it loses about 0.5 V. The L298N is a bipolar Darlington bridge that drops 1.8-3 V at 1 A, which is a third of a 7.4 V pack and 2-3 W of heat per channel. The TB6612 also takes 3.3 V logic natively (VCC 2.7-5.5 V), switches up to 100 kHz and fits in an SSOP-24. What it costs is current: 1.2 A continuous and 3.2 A peak per channel, against 2 A for the L298N. A TT motor stalls at about 1-1.5 A, so each motor gets its own channel (2 drivers x 2 channels), the duty is capped, and STBY is pulled low so motors stay off while the ESP32 boots. See [Known limitations and risks](#known-limitations-and-risks).

**20 kHz PWM, 10-bit, on the ESP32 LEDC.** 20 kHz is above hearing, so the motors do not whine, and well under the TB6612's 100 kHz limit. LEDC counts the 80 MHz APB clock, so one period is 80 MHz / 20 kHz = 4000 counts and 10 bits (1024 steps, about 0.1 % duty) fits. The driver runs drive/brake: the off part of each period short-brakes, which makes speed close to linear in duty (the sim's motor model assumes that). A zero command sets IN1 = IN2 = low, so the rover coasts instead of jerking to a stop.

**Duty cap 0.70 and battery compensation.** TT motors are rated 3-6 V. A full 2S pack is 8.4 V, and 0.70 x 8.4 V = 5.9 V. Every duty is multiplied by `v_nominal / vbat` (7.4 V / measured), so speed and loop gain stay the same as the pack drains from 8.4 V to 6.6 V. `vbat` is floored at 5.5 V so a bad ADC read cannot ask for a huge duty. The cap is applied after compensation, so it holds at every pack voltage.

**Round-robin sonar timing.** One HC-SR04P is triggered per 20 ms tick, so each fires every 60 ms. That is the datasheet's minimum cycle, and only one ping is in the air at a time, so a sensor cannot hear its neighbour's echo. The echo is timed by a CHANGE interrupt that stores `micros()` on each edge. `pulseIn()` would block for up to 25 ms, more than a whole tick. Each direction can be 60 ms old at worst, and the simulator models exactly this schedule. A pulse over 25 ms (about 4.3 m) reads as 4.0 m, meaning no target. No rising edge at all means the sensor did not answer, and the fault timer runs.

**Gyro heading hold, no encoders.** TT motors differ by about ±5 % in speed, so equal duties drive in a curve. An MPU-6050 gyro on I2C closes the heading loop at the lowest cost. It runs at ±250 deg/s (131 LSB per deg/s, its finest range). The fastest commanded turn is about 200 deg/s, so that leaves about 25 % margin. The DLPF is set to 44 Hz to anti-alias the 50 Hz sampling. The bias is averaged over 0.5 s standing still, since MEMS bias is the main source of drift. The heading controller is P-D with the D on the measured gyro rate instead of the error derivative, so a jump in the heading reference at a mode change does not cause a derivative kick.

**Avoidance state machine with hysteresis.** The four modes are in the table above. AVOID enters at a front range of 0.35 m and exits only once the obstacle-side sonar reads > 0.65 m for 0.20 m of travel. The gap between those thresholds, plus a minimum dwell in every mode (0.4 s AVOID, 0.2 s CRUISE), stops a range hovering at a threshold from flipping the mode back and forth. A unit test feeds exactly that and checks for one transition. AVOID scans first: it pivots until the front sonar sees > 0.60 m, then locks that heading plus 0.15 rad for the body width. A fixed dodge angle, tried first, either cut corners on wide boxes or turned too far on narrow ones. BACKUP reverses along the approach heading, because the way the rover came in is the only space known to be free.

**Mixer gives turn priority.** If a wheel would saturate, forward speed is cut so the left/right difference survives. Clipping each wheel on its own would shrink the turn exactly when the rover is avoiding something.

**Pin choices and strapping pins** (`core/include/rover/pins.h`, checked against the KiCad netlist by `hardware/check_layout.py`). The design avoids the strapping pins 0, 2, 5, 12 and 15, which set boot mode and flash voltage at reset. It avoids flash pins 6-11, and keeps UART0 free for programming. The echo inputs go on input-only GPIO 34/35/36, which need no output driver. Battery sense is on GPIO39 (ADC1), because ADC2 stops working once Wi-Fi is on. That leaves 16 output-capable pins for 18 signals (4 PWM + 8 direction + STBY + 3 TRIG + 2 I2C), so each TB6612 shares IN1/IN2 between its two channels. This is safe because both wheels on a side always turn the same way. PWM stays per channel so a per-motor trim is still possible.

| Signal | GPIO | Signal | GPIO |
|---|---|---|---|
| Left PWM FL / RL | 25 / 26 | Right PWM FR / RR | 32 / 33 |
| Left IN1 / IN2 | 27 / 14 | Right IN1 / IN2 | 13 / 4 |
| STBY (both drivers, pulled down) | 23 | I2C SDA / SCL | 21 / 22 |
| Sonar TRIG L / F / R | 16 / 17 / 18 | Sonar ECHO L / F / R | 34 / 35 / 36 |
| VBAT_SENSE (20k/10k divider) | 39 | | |

**Latched failsafe on STBY.** All motors go off until reset if a tick gap exceeds 25 ms, the gyro has not answered for 0.5 s, or a sonar has not raised ECHO for 0.5 s. An HC-SR04 always raises ECHO after a trigger, so silence means a broken wire. STBY low puts every TB6612 output in high impedance whatever the PWM pins do. The fault is latched because a sensor that comes and goes is not one to trust.

**Smaller choices.** The loop uses `vTaskDelayUntil` at 20 ms, which wakes on absolute times and does not drift. `RoverInputs.dt` is the measured tick time. Battery voltage is read with `analogReadMilliVolts`, which applies the factory eFuse calibration. The firmware logs every tick at 921600 baud (about 14 % of the link) because a stateful controller can only be replayed from every row. Tests use a plain `CHECK` macro and maps use a tiny JSON reader, so there are no dependencies to vendor. Map files are pinned by `sim/maps/MANIFEST.sha256` so they cannot be quietly made easier.

### Electronics

**Separate rails and star ground.** The battery (2S Li-ion, 6.0-8.4 V) goes through a reverse-polarity P-MOSFET and a switch header to VBAT. From there it splits into two named nets at the entry point. VM goes to the motor drivers through net tie NT1, and the rest feeds the 3.3 V buck. There are also two ground nets. `GND_MOT` carries the motor return (both TB6612 ground pins, the bulk cap, all VM caps). `GND` carries the ESP32, buck and sensors. They join at one point, net tie NT2 beside the battery connector. Motor current is amps chopped at 20 kHz. If it flowed through copper the ESP32 also uses as ground, the I x R drop and inductive kicks would move the ESP32's 0 V, which shows up as brown-outs, noisy ADC reads and false sonar echoes. The TB6612 logic inputs are referenced to `GND_MOT`, offset from the ESP32 ground by tens of mV. Their threshold is 0.7 x VCC = 2.3 V, so the margin covers that easily.

```
J1 BAT 2S + ─► Q1 P-FET ─► J2 switch ─► VBAT ─┬─ NT1 ─► VM ─► C1 470 uF, TB6612 VM pins (10 uF + 100 nF each)
                                              ├─► U4 AP63203 buck ─► +3V3 ─► ESP32, TB6612 VCC, sensor + IMU headers
                                              └─► 20k / 10k ─► VBAT_SENSE (GPIO39)
J1 BAT − ─── GND_MOT (drivers, C1, VM caps) ─── NT2 ─── GND (ESP32, buck, sensors, divider)
```

**Decoupling values.**

| Where | Value | Why |
|---|---|---|
| VM bulk, between the drivers (C1) | 470 uF 16 V electrolytic | Supplies motor current steps at start, reversal and every PWM edge, so battery-lead inductance doesn't make VM dip or spike. 16 V is about 2x the 8.4 V maximum |
| Each TB6612 VM pin group | 10 uF 25 V 1206 + 100 nF 0603 | 10 uF is local charge for the 20 kHz edges. The 25 V rating and 1206 size allow for ceramic capacitance loss under DC bias. 100 nF has low ESL for the fastest edges |
| TB6612 VCC | 100 nF | Logic bypass, returned to `GND_MOT` because a decoupling cap must return to its own chip's ground |
| Buck input / bootstrap / output | 10 uF + 100 nF / 100 nF / 2 x 22 uF | AP63203 datasheet Table 2 values for 3.3 V out (L = 3.9 uH) |
| ESP32 VDD | 10 uF + 100 nF | Wi-Fi TX bursts pull a few hundred mA in microseconds |
| Each sensor / IMU header | 100 nF | Sonar pings draw current pulses through a long cable |
| EN | 10k + 1 uF | About 10 ms delay so EN rises after 3.3 V is stable |
| VBAT_SENSE | 100 nF | With the 6.7 kΩ divider source, a 240 Hz low-pass that strips PWM ripple |

**Buck instead of LDO.** Going from 7.4 V to 3.3 V at about 300 mA, an LDO would burn (7.4 - 3.3) x 0.3 ≈ 1.2 W, which is too hot for a small board and wastes battery. The AP63203WU is a fixed 3.3 V, 2 A synchronous buck with a 3.8-32 V input. FB is tied to VOUT and EN to VIN, as the datasheet allows. The cost is switching noise at 1.1 MHz, handled by the input/output caps and by keeping the buck at the battery entry, away from the ESP32 antenna.

**Reverse-polarity P-MOSFET instead of a diode.** The DMP3013SFV has 9.5 mΩ on-resistance and drops about 30 mV at 3 A. A Schottky would drop about 0.45 V and burn about 1.4 W. With the battery reversed, the gate sits above the source and the body diode blocks. V_GS is at most 8.4 V, so no Zener is needed for 2S. A 3S pack would need one.

**Net classes, set before routing.**

| Class | Nets | Track | Clearance | Via |
|---|---|---|---|---|
| Power | VBAT, VM, GND_MOT, BAT_IN, BAT_PROT | 1.0 mm | 0.2 mm | 0.8 / 0.4 mm |
| Power3V3 | +3V3, GND (logic) | 0.5 mm | 0.2 mm | 0.6 / 0.3 mm |
| Motor | M1_A ... M4_B | 0.5 mm | 0.2 mm | 0.8 / 0.4 mm |
| Default | all signals | 0.25 mm | 0.2 mm | 0.6 / 0.3 mm |

By the IPC-2221 chart, 1.0 mm of 1 oz outer copper carries about 2.5-3 A at a 10 °C rise, roughly two stalled TT motors per driver. The motor outputs carry up to 1.2 A, too much for 0.25 mm, but a 1.0 mm track will not fit the TB6612's 0.65 mm pin pitch, hence the separate 0.5 mm Motor class. Logic GND is in Power3V3, not Power. It only carries the return of the buck and 3.3 V circuits, and a 1.0 mm track cannot leave the ESP32's 0.9 mm GND pads. Clearance is 0.2 mm because the TB6612 has about 0.25 mm between pads. IPC-2221 asks for about 0.1 mm at 8.4 V, so that is still a 2x margin.

**Freerouting, then scripted fixes, no hand-placed copper.** On the sister drone project, hand-routing by an LLM cost about $17 and never finished, and Freerouting then routed it for $2.65. Here `hardware/autoroute.py` exports a Specctra DSN, runs Freerouting 2.6.0 headless (about 2.5 minutes, 0 unrouted), and imports the session. It refuses to route unless the DSN actually carries the class widths: the first route came out at 0.25 mm everywhere because the classes were not active. `hardware/post_route_fixes.py` then only changes copper in DRC-checked steps. It widens tracks that came out narrower than their class, adds GND_MOT fan-out vias, pours GND, GND_MOT and VM, makes starved thermals solid, and moves silk. Every step is rerun and checked with kicad-cli DRC.

### Mechanical

**Parametric chassis built from the KiCad holes.** Every dimension lives in `mechanical/onshape/params.py` with its unit and source. Each one becomes an Onshape variable (`#wheelbase`, `#track`, ...). Each item (deck, four motor mounts, battery bay, three sonar brackets, PCB standoffs, IMU pad, wiring slots) is a short FeatureScript feature in `rover.fs` that reads those variables. Editing `#wheelbase` in Onshape regenerates everything. The standoffs come from `hardware/out/mount_holes.json` through a -90° rotation with no mirror (KiCad +y, the antenna edge, points forward). They land at (-34, ±36) and (-86, ±36) mm, matching the transformed holes to 0.000 mm. The board and chassis cannot drift apart, because `check_fit.py` fails if `mount_holes.json` or `params.py` changes after the live build. Wheelbase = track = 130 mm (the sim's track). The sonar axes sit at Z = 40 mm so the brackets clear the wheel tops.

**Clearances measured on solids, not by hand arithmetic.** Bought parts (wheels, motors, battery holder, PCB plus a 15 mm component envelope, sonar modules) are modelled as `REF` envelopes. `check_fit.py --live` measures every solid pair with `evDistance` in one FeatureScript evaluation. It also measures a temporary ±15° x 0.3 m beam cone from each transducer face against everything else. The required minimum is 2 mm.

## Simulator models and noise

Physics runs at 1 kHz and the controller at 50 Hz, with duties held between ticks. Everything random comes from one `std::mt19937` seeded by `--seed`. Per-run constants are drawn first in a fixed order, so a seed fixes the whole run.

| Model | Value | Why |
|---|---|---|
| Motor lag | first order, tau = 0.10 s (exact discrete step) | TT gear motor plus its share of chassis inertia spins up in about 0.1 s |
| Motor deadband | below 0.6 V applied the wheel does not move | gearbox static friction. Small turn commands do nothing, as on real hardware |
| Motor gain mismatch | each motor U(0.95, 1.05) | cheap motors differ by several percent. This is what makes open-loop driving curve |
| Free speed | 0.85 m/s rim speed at 7.4 V | typical TT motor with 65 mm wheels |
| Battery | open-circuit U(7.6, 8.4) V per run, 0.25 Ω internal, 0.15 A logic load | sag under motor current exercises the battery compensation |
| Motor current | (V_applied - back-EMF) / 4 Ω, times duty | high at start-up and stall |
| Chassis | skid-steer unicycle, track 0.13 m x effective factor 1.5 | skid-steer wheels scrub sideways, so it turns slower than ideal. 1.5 is assumed, not measured |
| Wheel slip | per side, Ornstein-Uhlenbeck, sigma 3 % of speed, correlation 0.3 s | slip on real floors is correlated. It shows up as slow drift in heading and dead reckoning |
| Ultrasonic geometry | 3 sensors at -30, 0, +30 deg; ±15 deg cone cast as 7 rays, nearest hit | HC-SR04 beam is about 30 deg wide and returns the first echo |
| Ultrasonic range | clamped to 0.02-4.0 m | datasheet limits |
| Ultrasonic noise | Gaussian, sigma = 1 cm + 1 % of range | timing resolution plus speed-of-sound and angle effects that grow with range |
| Ultrasonic dropouts | 2 % of reads report 4.0 m | missed echoes off angled or soft surfaces |
| Ultrasonic timing | one sensor per 20 ms tick, read one tick later using the pose at trigger time | the firmware's round-robin schedule plus echo latency |
| Gyro | white noise 0.005 rad/s per sample, constant bias U(-0.02, 0.02) rad/s | MPU-6050 class. The bias is what start-up calibration removes |
| Battery reading | Gaussian, 0.03 V | ESP32 ADC noise through a divider |
| Robot footprint | 0.20 x 0.15 m rectangle, separating-axis test against walls and boxes | collision = any overlap |

Not modelled: inertia coupling between sides, floor tilt, specular sonar reflection off angled faces, sonar cross-talk, gyro scale-factor error, temperature drift. Each of these would make real numbers worse than the simulated ones.

## Metrics definitions

Computed in `sim/metrics.cpp` from the true (noise-free) simulator state:

- **Success**: the front bumper centre reaches x = 3.5 m with no collision before the 30 s timeout. Every run ends as exactly one of success, collision or timeout.
- **RMS lateral error**: sqrt(mean(y²)) over every 1 ms physics step, using true y (distance from the reference line). Per-map and overall values pool all steps of all runs, not a mean of per-run values.
- **Reaction time** (`sim/metrics.cpp`): an encounter starts at the first physics step where the true, noise-free range to a box (walls excluded) inside the **front** sonar cone drops below `d_slow` = 0.80 m, the range where CRUISE starts slowing. It ends at the first controller output that is no longer cruising at full speed: fwd below `fwd_cruise`, or mode AVOID/BACKUP. Values are clamped to >= 0, and `check_bench.py` rejects any negative value. A new encounter is armed only once the front range goes back above 0.90 m. Encounters never answered count as `missed`. Two cases are counted but not timed: an encounter that begins while the last output was already slowed or avoiding (`already responding`, usually from the previous box), and a box that comes inside 0.80 m of a side cone without ever entering the front cone (`side-only pass`, which the controller is not meant to slow for). The tables show the median and the 95th percentile (linear interpolation, numpy's default).

## Results

`rover_sim --bench` runs all 10 maps x seeds 1-20 with the default `RoverParams`, the same ones the firmware compiles. `scripts/check_bench.py` recomputes every number from the 200 per-run rows in `results/bench.json` and checks each map's SHA-256 against the manifest. `scripts/check.sh` reruns the bench and fails if the fresh output differs from the committed JSON. The table below is generated from that JSON and `check_readme.py` compares it character for character. All numbers are **simulated**.

<!-- bench-table:start -->
Generated by `scripts/bench_table.py` from `results/bench.json` (commit `f92045e`, uncommitted changes, params `9afce0b3`, seeds 1-20).

| Map | What | Success | Collisions | Timeouts | Mean \|y\| (m) | RMS y (m) | Front encounters timed | Already responding | Side-only passes | Reaction median (ms) | Reaction p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| map00 | Empty corridor | 20/20 | 0 | 0 | 0.007 | 0.010 | 0 | 0 | 0 | - | - |
| map01 | Single box centred on the line | 20/20 | 0 | 0 | 0.091 | 0.152 | 17 | 3 | 19 | 24 | 62 |
| map02 | Single box offset to the left, partly on the line | 20/20 | 0 | 0 | 0.076 | 0.126 | 10 | 10 | 0 | 17 | 40 |
| map03 | Two offset boxes, left then right | 20/20 | 0 | 0 | 0.122 | 0.158 | 28 | 12 | 0 | 32 | 70 |
| map04 | Slalom | 20/20 | 0 | 0 | 0.156 | 0.186 | 35 | 25 | 18 | 53 | 102 |
| map05 | Narrow gap | 18/20 | 0 | 2 | 0.099 | 0.141 | 23 | 62 | 0 | 53 | 140 |
| map06 | Dead-end pocket on the line | 11/20 | 0 | 9 | 0.197 | 0.261 | 35 | 69 | 71 | 52 | 98 |
| map07 | Clutter | 15/20 | 5 | 0 | 0.200 | 0.259 | 30 | 64 | 31 | 56 | 82 |
| map08 | Long wall from the right side, 0.55 m gap at the left wall | 20/20 | 0 | 0 | 0.175 | 0.245 | 30 | 16 | 20 | 52 | 88 |
| map09 | Chicane | 20/20 | 0 | 0 | 0.132 | 0.172 | 28 | 12 | 21 | 31 | 81 |
| **all** | **92.0 % success** | 184/200 | 5 | 11 | 0.141 | 0.202 | 236 | 273 | 180 | 43 | 90 |

| Threshold (chosen before tuning) | Target | Measured | |
|---|---|---|---|
| Overall success | >= 85 % | 92.0 % (184/200) | pass |
| map00 success | 100 % | 100 % (20/20) | pass |
| map00 RMS lateral error | <= 0.10 m | 0.010 m | pass |
| Median reaction time | <= 150 ms | 43 ms | pass |
<!-- bench-table:end -->

**How to read the reaction time.** It measures sensing latency: the time from a box coming inside 0.80 m of the front sonar to the first command that responds to it. The latency budget is the 60 ms sonar refresh plus one 20 ms tick. The three sonars are pinged round-robin, one per 20 ms tick, so the front one is pinged every 60 ms. Each echo is read on the tick after its ping, so the controller sees a ping's range 20 ms after it was fired. If the box crosses 0.80 m just before a front ping, the response comes about 20 ms later. If it crosses just after a ping, it waits up to 60 ms for the next one, then 20 ms more: 80 ms. So a noise-free reaction falls in 20-80 ms, with a mean near 50 ms, and the measured median sits in that window. Values above 80 ms happen when the first ping inside 0.80 m reads high (noise is 1 cm + 1 %, about 1.8 cm here) or drops out, which costs one more 60 ms cycle. Values below 20 ms are the opposite: noise reported the box below 0.80 m one ping early. The `pop-up obstacle` unit test (`testPopupReaction`) checks the budget directly: a box appears 0.6 m ahead on the empty map at 12 times spread across one sonar cycle, and every reaction must land in 20-100 ms. It measured 20-75 ms in v1 (sonar only). With the lidar in v2 the window is 10-40 ms and it measures 20-35 ms (Krishaan approved the new window on Dec 22), see the v2 section. The end condition is "fwd below cruise", not "below 80 % of cruise". CRUISE ramps fwd linearly from 0.80 m down to 0.30 m, so 80 % of cruise is only reached at 0.70 m. That would add about 0.1 m of driving (roughly 210 ms) to every reaction and hide the latency.

**Failures, traced with `--record` and `--traj`** (for params `9afce0b3`):

- **map07 collisions** all happen in BACKUP. The rover reverses with no rear sensor, for up to 2 s, until the front reads 1.0 m. In most runs it backs into the box it has just passed. In the rest it reverses about 1 m back into the start wall.
- **map06 timeouts**: no collisions. The rover cycles between BACKUP and AVOID at the mouth of the pocket until the 30 s run out.

**Tuning tried.** A 3 x 3 sweep of `d_backup_clear` (1.0, 0.8, 0.6 m) and `backup_max_time` (2.0, 1.4, 1.0 s), maps untouched, gave 184, 163, 147, 178, 159, 152, 168, 156 and 156 successes out of 200. Shorter backups break map06 (the rover has to reverse out of the pocket) and do not help map07, so the defaults stayed. The real fix is structural: a rear sensor, or a dead-reckoned cap on reverse distance.

## Hardware status

Generated by `check_readme.py` from a fresh `kicad-cli` ERC (`--severity-all`) and DRC (`--schematic-parity`), `hardware/out/mount_holes.json` and the board file.

<!-- hardware-table:start -->
| Item | Value |
|---|---|
| ERC errors / warnings (`--severity-all`) | 0 / 0 |
| DRC errors / warnings | 0 / 2 |
| DRC warnings present | lib_footprint_mismatch, silk_edge_clearance |
| Unconnected items | 0 |
| Schematic parity issues | 52 |
| Board size | 80 x 60 x 1.6 mm |
| Copper layers | 2 |
<!-- hardware-table:end -->

**Schematic parity issues come from the skipped Phase 6.** The v2 schematic adds the FPGA, SD socket, lidar header and sonar filter, but the PCB is still the v1 layout, so DRC's parity check lists the v2 parts and nets that are not on the board. The 0 DRC errors and 0 unconnected items are for the v1 board. `hardware/check_layout.py` (pins.h vs the board) fails for the same reason; that is expected until Phase 6 is done.

Both DRC warnings are accepted:

| Warning | Why it is accepted |
|---|---|
| `silk_edge_clearance` on U1 | The ESP32 module outline continues onto the antenna, which overhangs the top edge by 6.5 mm on purpose so no copper sits under it. The fab clips silk at the board edge |
| `lib_footprint_mismatch` on U1 | The module's in-pad thermal vias were opened from 0.2 to 0.3 mm drill to meet the 0.3 mm minimum of a common 2-layer process. Pads and pinout are what parity and `check_layout.py` verify |

**Placement.** The logic side is on the left: ESP32 at the top edge with its caps, EN/BOOT parts, UART header, divider, sensor headers and buck. The motor side is on the right: both drivers with their VM caps, C1 between them, and motor connectors on the right edge. The battery entry (J1, Q1, J2, NT1, NT2) sits on the bottom edge where the two halves meet, so the star point is physically at the boundary. On B.Cu, the GND pour covers the left half and the GND_MOT pour the right half, 1 mm apart, joined only at NT2. A VM pour on F.Cu over the motor half pairs with GND_MOT. In total there are 652 track segments, 71 vias and about 2.0 m of track. J1 is JST-VH (about 10 A), the motor connectors are JST-XH (3 A per pin), and J3 is a 6-pin UART header with EN and IO0 for programming.

**Fab outputs** (`bash hardware/export_fab.sh`, in `hardware/out/`): Gerbers (Cu, mask, paste, silk, Edge.Cuts), Excellon drill (PTH and NPTH) with drill maps, `bom.csv`, `rover-pos.csv`, `rover-schematic.pdf`, top and bottom SVG renders, and `mount_holes.json` (four M3 holes at (4, 4), (76, 4), (4, 56), (76, 56) mm from the lower-left corner). Nothing has been sent to a fab. A human must review the Gerbers before anything is ordered.

## Mechanical clearances

From `mechanical/chassis-report.json`, measured live in Onshape (document IDs and the `mount_holes.json` hash are in the report; `check_fit.py` validates it offline). Generated and compared by `check_readme.py`.

<!-- clearance-table:start -->
| Clearance (measured in Onshape) | Min (mm) | Closest pair |
|---|---|---|
| `wheel_to_deck` | 4.00 | Deck / REF wheel FL |
| `wheel_to_battery_bay` | 33.00 | Battery bay / REF wheel RL |
| `wheel_to_any_printed_part` | 4.00 | Deck / REF wheel FL |
| `wheel_to_sonar_bracket` | 10.68 | Sonar bracket right / REF wheel FR |
| `pcb_to_sonar_brackets` | 70.74 | Sonar bracket left / REF PCB envelope |
| `pcb_to_battery_bay` | 10.00 | Battery bay / REF PCB envelope |
| `pcb_to_imu_pad` | 11.40 | IMU pad / REF PCB envelope |
| `motor_to_battery_bay` | 9.70 | Battery bay / REF motor RL |
| `sonar_to_sonar` | 12.61 | REF sonar left / REF sonar front |
| `all_pairs_not_designed_to_touch` | 3.00 | Deck / REF motor FL |
| `beam_cone_to_wheels` | 13.33 | REF sonar left / REF wheel FL |
| `beam_cone_to_chassis_and_parts` | 5.92 | REF sonar left / Sonar bracket front |
| **required minimum** (`min_clear_mm`) | 2.00 | every pair above |

Pairs measured: 351. Overall 214 x 148 mm, 99.7 mm tall, ground clearance 17.7 mm (lowest part: Motor mount FL).
<!-- clearance-table:end -->

The layout is a 200 x 104 x 4 mm deck. Four TT motors hang under it on 3 mm plates, cans facing inward. The 2x18650 holder sits in a walled bay under the rear deck with strap slots. The PCB rides on four 6 mm M3 standoffs on the rear deck, antenna forward, and the IMU pad is at the chassis centre. Three sonar brackets at -30/0/+30° complete it. The Onshape document is at https://cad.onshape.com/documents/811b6ce9d2d7bb8eeae0d3f5/w/180f2dcb37aaf1f55b780c7f/e/cb30a81581763758e3f047f7 (private to the owner's account).

## v2 (see PLAN_V2.md)

v2 puts one real part on each bus (SD card and FPGA on SPI, TF-Luna lidar on UART, MPU-6050 kept on I2C), moves sonar echo timing onto an iCE40 FPGA, and fixes sonar supply noise with an RC filter. Phases done: 0 (tools), 1 (pin map, schematic), 2 (FPGA), 3 (HALs, lidar, SD logger), 5 (noise fix). **Phase 4 (QEMU loop timing) and Phase 6 (v2 PCB layout and reroute) were skipped by Krishaan.** So there is no measured loop timing, and the v2 schematic parts (FPGA, SD socket, lidar header, sonar filter) are not on the PCB: the board in [Hardware status](#hardware-status) is still the v1 layout.

### Buses and pin budget

v1 used 18 ESP32 GPIOs and left only GPIO5 and GPIO19 free. An SD card, a lidar and an FPGA do not fit in 2 pins. Moving the three sonars onto the FPGA frees six pins (trig 16/17/18, echo 34/35/36). That is the main reason the FPGA earns its place. Pin map: `core/include/rover/pins.h`, checked against the KiCad netlist by `hardware/check_layout.py` and against the FPGA pin file by `fpga/check_pcf.py`.

| Bus | Part | ESP32 pins | Why |
|---|---|---|---|
| I2C | MPU-6050 gyro | SDA 21, SCL 22 | unchanged from v1 |
| SPI2 (HSPI) | iCE40UP5K sonar timer | SCK 16, CS 19, MISO 36 | CS falling edge is also the per-tick strobe that fires the next ping. MISO only needs an input, so input-only GPIO36 is fine. GPIO36 has the ADC1 errata glitch, so the FPGA read always runs before the VBAT ADC read, never during it |
| SPI3 (VSPI) | microSD logger | SCK 18, MOSI 17, CS 5, MISO 35 | own host, so a card stuck in busy-polling can never block the control loop's FPGA read. GPIO5 is a strapping pin that must be high at boot: idle-high CS plus a 10 k pull-up does that. GPIO35 has no internal pull-up, so MISO gets an external 10 k |
| UART2 | TF-Luna lidar | RX 34 only | no output pin is left, so there is no lidar TX. The factory default (115200 baud, 100 Hz) is what we want |
| (none) | 2x TB6612 motor drivers | 25, 26, 27, 14, 32, 33, 13, 4, STBY 23 | unchanged from v1 |
| ADC1 | battery divider | 39 | unchanged from v1 |

Total: 20 GPIOs plus UART0 (1/3) for programming. **No spare pin.** The cost of two SPI hosts is zero spare GPIOs and no lidar TX. I took that trade so the logger can never stall the 20 ms loop.

### FPGA sonar timer (simulated plus bitstream, never programmed)

**Designed and simulated, never programmed.** An iCE40UP5K times the three sonar echoes and hands the ESP32 a 10-byte SPI frame with CRC-8 on each 50 Hz tick. The spec, the result codes and the reasons for each choice are in [fpga/README.md](fpga/README.md). Check: `make -C fpga check` runs the iverilog testbench (behavioural HC-SR04: range sweep 0.02-4 m within ±1 µs, round-robin, timeout, glitch reject, echo-never-falls, CRC vectors shared with the future C++ decoder), the yosys → nextpnr → icepack build, the resource and Fmax asserts, and `check_pcf.py` against the KiCad netlist.

The numbers below are tool reports, not hardware measurements. `results/fpga_summary.json` is a committed copy of `fpga/build/summary.json`; the `fpga` step in `scripts/check.sh` rebuilds from scratch and fails if the fresh summary differs.

| Reported by the tools (yosys 0.72, nextpnr-ice40 0.11.1, seed 1) | Value | Limit |
|---|---|---|
| SB_LUT4 | 522 of 5280 | ≤ 1000 |
| Flip-flops | 334 | |
| Logic cells (nextpnr) | 688 of 5280 | |
| Fmax, 12 MHz domain | 28.82 MHz | ≥ 24 MHz (2× clock) |
| Fmax, SPI SCK domain | 100.65 MHz | ≥ 8 MHz (2× 4 MHz SPI) |

The 12 MHz domain clears its limit by only 4.8 MHz, so new logic there should be re-checked. nextpnr does not time the frame-register → MISO path, because it crosses clock domains. That path is protected by design: the frame freezes while CS is low, and the firmware must hold CS ≥ 500 ns before the first SCK edge.

### Lidar, lidarGuard, HALs and SD logger (Phase 3)

**Firmware compiles, controller and lidar simulated, nothing run on hardware.**

| Piece | File | What it does, and why |
|---|---|---|
| FPGA link | `firmware/hal_fpga.cpp`, `core/src/fpga_frame.cpp` | Replaces `hal_sonar.cpp`; the echo interrupt code is gone. Each tick: CS low (plain GPIO), `delayMicroseconds(2)`, read 10 bytes on SPI2 at 4 MHz mode 0, CS high. Phase 2 needs ≥ 500 ns from CS low to the first SCK edge; the core's `delayMicroseconds` counts whole µs, so `(1)` could return almost at once and `(2)` guarantees > 1 µs. Bad CRC → frame ignored, ranges held, `fpgaBadFrames()`++. Fresh = that sensor's seq changed. The first frame after boot only sets the seq baseline, because the FPGA may have kept running across an ESP32 reset. The FPGA read happens before the VBAT ADC1 read (GPIO36 errata, facts F17) |
| Frame decoder | `core/` | Portable, so the host ctest and the firmware run the same decoder. The ctest reads `fpga/tb/crc_vectors.txt`, the same file the iverilog testbench uses, so the RTL CRC and the C++ CRC cannot drift apart |
| Lidar | `firmware/hal_lidar.cpp`, `core/src/lidar_frame.cpp` | UART2 RX only on GPIO34, 115200 8N1. The RX interrupt (FIFO ≥ 9 bytes or 2 idle symbols) wakes the Arduino UART event task, whose `onReceive` callback runs the byte parser. That is a driver callback, not a raw ISR. The latest frame after `lidarGuard` (below) + a sequence number under a `portMUX` spinlock; `lidarTake` returns only new frames. After a bad checksum the parser resyncs on the next `59 59` inside the bytes it already holds, so garbage that starts with 0x59 cannot eat the real frame behind it. Amp < 100 or 65535 → 0 m ("unreliable", F5), counted as a good frame, since the wire was fine |
| SD logger | `firmware/hal_sdlog.cpp` | SPI3 at 10 MHz. A FreeRTOS queue is the ring buffer: 32 rows × 76 B ≈ 2.5 kB, 640 ms at 50 Hz (sized for an assumed few-hundred-ms card write stall; not measured). The control loop only does `xQueueSend(…, 0)`, so a stalled card drops rows (`sdlogDropped()`, plus a `# DROPPED n` line) but can never delay the loop. The writer task is on core 0 and formats rows there, with `flush` (fsync) every 1 s |
| Row formatter | `core/src/record.cpp` | One function makes sim `--record` rows, firmware serial rows and SD rows. Record format **v2** adds `lidar_m,lidar_fresh` (21 columns). Floats use `%.9g` (9 significant digits round-trip every float through `strtof`, and ESP32 newlib prints it) instead of v1's `%a`. `--replay` still reads v1 files. It also checks `k` has no gaps, so a dropped SD row is reported as "logger dropped rows" instead of a misleading output mismatch |
| Controller | `core/src/control_step.cpp` | `front = min(sonar front, lidar)` only when `lidar_fresh` and 0.2 ≤ `lidar_m` ≤ 8 m (F7). `lidar_m` is the latest frame after `lidarGuard`. It is not latched, so a stale lidar value never holds the front range down. An AVOID that times out resumes CRUISE instead of BACKUP when sonar and lidar both read > 0.6 m ahead and the turn is not at its limit (see below). The limits are sensor facts, not tunables, so they are not in `RoverParams`: `params_fnv` is unchanged and v1 logs still replay |
| Sim lidar | `sim/world.cpp`, `sim/run.cpp` | 2° beam (5 rays over ±1°), walls included, 100 Hz frames at a random per-run phase inside the 1 kHz loop, latest frame per tick after `lidarGuard`. σ = max(3 cm, 1 % r): the manual's ±6 cm / ±2 % read as 2σ, which is **an assumption**. Below 0.2 m → 0. The UART transfer (0.8 ms) is ignored. The lidar has its **own RNG**, so sonar, gyro and slip noise are identical to v1 for the same seed |

#### v1 vs v2 bench results

**Same 10 maps × 20 seeds (simulated).** v1 = `rover_sim --bench --no-lidar`. The ctest `bench_v1_reproduces` re-runs it and requires it to equal the committed `results/bench_v1.json` exactly, so the only difference between the columns is the lidar.

| Map | v1 success | v2 success | v1 timeouts / collisions | v2 timeouts / collisions | v1 front reaction median (ms) | v2 front reaction median (ms) |
|---|---|---|---|---|---|---|
| map00 | 20/20 | 20/20 | 0 / 0 | 0 / 0 | n/a | n/a |
| map01 | 20/20 | 20/20 | 0 / 0 | 0 / 0 | 62 | 24 |
| map02 | 20/20 | 20/20 | 0 / 0 | 0 / 0 | 56 | 17 |
| map03 | 20/20 | 20/20 | 0 / 0 | 0 / 0 | 50 | 32 |
| map04 | 20/20 | 20/20 | 0 / 0 | 0 / 0 | 54 | 54 |
| map05 | 20/20 | 18/20 | 0 / 0 | 2 / 0 | 55 | 53 |
| map06 | 12/20 | 11/20 | 8 / 0 | 9 / 0 | 56 | 52 |
| map07 | 12/20 | 15/20 | 0 / 8 | 0 / 5 | 58 | 56 |
| map08 | 20/20 | 20/20 | 0 / 0 | 0 / 0 | 56 | 52 |
| map09 | 20/20 | 20/20 | 0 / 0 | 0 / 0 | 37 | 31 |
| **all** | 184/200 | 184/200 | 8 / 8 | 11 / 5 | 55 | 43 |

Front reaction p95: v1 109 ms, v2 90 ms. Reactions counted: v1 254, v2 236.

What this says:
- **The lidar cuts front reaction time.** The median falls from 55 ms to 43 ms and the p95 from 109 ms to 90 ms. Single-box maps fall to 17–32 ms, because the lidar gives a fresh front range every tick instead of every 60 ms. The pop-up test measures 10–25 ms (v1: 20–75 ms).
- **Success: v1 184/200, v2 184/200.** Two v2 rules got there (both only act when a lidar frame is present, so lidar-off is still bit-identical to v1):
  1. **Lidar noise guard (Dec 23; replaced option A).** `rover::lidarGuard` (core, shared by sim and firmware): use the latest frame, but if it is less than 0.30 m below the previous frame, use the larger of the two. A small dip is noise, so one noisy frame cannot reach the AVOID threshold; a drop of more than 0.30 m in 10 ms (the rover moves 5.5 mm per frame) can only be a new object, so it is used at once. Same 184/200 as option A, with pop-up reaction back to 10–25 ms. A guard that waits for the next frame to confirm a drop was rejected: with ~2 frames per tick it reacts exactly as late as option A (20–35 ms). History: the first v2 run (172/200) used the newest frame. Near the end wall a single noisy frame under the 0.35 m AVOID threshold made the rover swerve just before the finish. Option A (Krishaan, Dec 22) took the max of the ~2 frames that arrive per 20 ms tick, so one low frame cannot trigger AVOID: 172 → 181. It costs about one tick of reaction in the worst case (pop-up 10–25 ms → 20–35 ms).
  2. **Lidar-confirmed AVOID timeout.** After an AVOID that runs past `avoid_max_time` (2.5 s), v1 always backs up. The rover has no rear sensor, so that reverse is blind, and in clutter it is where v1's collisions happen (all 8 bench collisions on map07 are in BACKUP). The usual reason for the timeout there is that the obstacle-side sonar keeps seeing the next box, not that the path is blocked. v2 now resumes CRUISE (with the 0.5 m parallel commit) instead, but only when the sonar **and** the lidar both read more than `d_front_clear` (0.6 m) ahead and the turn is not at its heading limit. With the sonar alone it still backs up, because a single sonar can read "clear" on a dropout. 181 → 184; map07 collisions 8 → 5.
- **Why the gap after option A was not a lidar defect.** 181 vs 184 is 3 runs. On 10,000 runs with seeds the bench never uses (`scripts/heldout_seeds.sh 21 520` and `521 1020`), v2 with option A alone scored 4534 and 4517 of 5000 against v1's 4547 and 4538: within 0.4 points. A noise-free lidar scored 180/200 on the bench, so it is not the lidar's noise either. The 3 bench runs lost were coin flips: v1 finished map05 seeds 1 and 18 at 28.1 s and 29.5 s of the 30 s limit, and map07 seed 18 hinged on a left/right choice that sat right at `chooseDir`'s 5 cm tie band after a BACKUP. Any change to sensing timing flips runs like these both ways. So instead of tuning fusion until the bench seeds came out right, the fix above targets the weakest behaviour (map07 is only 40 % successful on held-out seeds).
- **The fix holds on seeds it was not chosen on.** Held-out success, simulated, current code (`results/heldout.json`, made by `python3 scripts/heldout_json.py`): seeds 21–520, v1 4547 → v2 4682 of 5000; seeds 521–1020 (looked at only after the rule was fixed), v1 4538 → v2 4663. That is about +2.5 points, almost all on map07 (199 → 334, 194 → 318 of 500). The cost: map05 (narrow gap) drops slightly, 488 → 473 and 485 → 478 of 500. There, the rover sometimes times out pointing at the wall beside the gap, and CRUISE drives it back into the same loop where a BACKUP would have given it more room. (The option-A-only held-out numbers in the bullet above are history from BUILDLOG.md, not in a committed JSON.)

**SD log replay (simulated SD path).** ctest `sd_row_replay_round_trip`: a map03 run written through `formatRecordHeader` and `formatRecordRow`, as the logger task does, replays bit-identically. Row count = control ticks of the run, 0 mismatches. A file with one row deleted fails with the dropped-rows message; boot noise and `# DROPPED` lines parse; a v1 file still replays. From the CLI, `rover_sim --map sim/maps/map06.json --seed 3 --record log001.csv && rover_sim --replay log001.csv` gives `replay OK rows=1501 mismatches=0 bit-identical`.

### Power and noise fix: 3V3_SNS RC filter (Phase 5)

**Rail ripple (Phase 5 step 1, task 5A): simulated in ngspice 44.2.** `make -C power ripple` runs `power/rail.cir` (switch-level TB6612 bridges into four motor loads at 20 kHz PWM, a switch-level AP63203 buck with a behavioural loop) and writes `results/ripple.json`. The run is deterministic. Every assumed value is listed in [power/ASSUMPTIONS.md](power/ASSUMPTIONS.md). Probe point: sonar VCC pin. "After" adds 4.7 Ω + 100 µF into a separate 3V3_SNS rail.

| Case | Before Vpp (mV) | Before 40 kHz (mV) | After Vpp (mV) | After 40 kHz (mV) |
|---|---|---|---|---|
| 30 % duty | 8.62 | 0.475 | 0.334 | 0.0064 |
| 60 % duty | 4.13 | 0.051 | 0.075 | 0.0012 |
| 90 % duty | 5.57 | 0.580 | 0.072 | 0.0065 |
| Stalled start, 70 % duty | 33.0 | 7.22 | 0.583 | 0.083 |

The 40 kHz component drops 39.0 dB in the worst steady-state case (38.8 dB in the stalled start), against a 20 dB target. The 60 % duty case sits lowest because a square wave near 50 % duty has almost no 2nd harmonic. Absolute mV are approximate, since the parasitics are assumed and the buck model is not the vendor's; the before/after ratio is the robust number. The steady-state "before" 40 kHz level is already under 1 mV. Whether that is negligible depends on the sonar coupling constants, which Phase 5 sweeps. The fix costs 0.07 V of DC: 3V3_SNS sits at 3.088 V with all three sonars drawing 15 mA at once, 88 mV above the HC-SR04P's 3.0 V minimum. A real buck that runs 1-2 % low would eat most of that margin (see ASSUMPTIONS.md).

**Bad sonar reads before and after the filter (simulated, `results/noise.json`, 10 maps × seeds 1-20 = 200 runs).** `rover_sim --bench --ripple` reads the 40 kHz ripple per duty case from `results/ripple.json` and, on every sonar read, turns it into a false-echo probability: `p = min(0.5, 0.1/mV × coupling × max(0, V40 − 0.1 mV))`, using the mean motor duty of the previous tick. A false echo reports a random range between the minimum and the true range. A "bad read" is any read more than 0.10 m from the true range, so normal dropouts count too.

**The coupling constants are assumptions.** No datasheet says how much supply ripple at 40 kHz makes an HC-SR04P report a false echo. The threshold (0.1 mV), the strength (0.1 per mV) and the cap (0.5) are mine, and I picked them after seeing the ripple numbers. That is why the coupling is swept over three values 16× apart, and why the counts below are a sensitivity study, not a prediction.

| Coupling | Before: bad reads | Before: false echoes | Before: success | Before: collisions | After: bad reads | After: false echoes | After: success | After: collisions |
|---|---|---|---|---|---|---|---|---|
| ×0.25 | 3,887 | 935 | 153/200 | 20 | 2,896 | 0 | 184/200 | 5 |
| ×1 | 7,369 | 4,765 | 92/200 | 64 | 2,896 | 0 | 184/200 | 5 |
| ×4 | 18,404 | 18,233 | 11/200 | 112 | 2,896 | 0 | 184/200 | 5 |

No-ripple baseline: 2,896 bad reads (all but 22 of them are the normal 2 % dropouts), 184/200 success. With the filter, the 40 kHz ripple (≤ 0.0065 mV steady state) sits below the 0.1 mV threshold, so "after" equals the baseline at every coupling. The conclusion holds for any threshold from 0.01 to 0.5 mV; only the "before" counts depend on the constants.

**The filter is schematic and ngspice only.** R20 (4.7 Ω) and C42 (100 µF) are in `hardware/kicad/rover.kicad_sch` and in `power/rail.cir`. They are **not on the PCB**, because the v2 layout (Phase 6) was skipped. Nothing was measured on a real rail.

Checks: `make -C power check` reruns ngspice and requires the fresh run within 2 % of `results/ripple.json`, ≥ 20 dB at 40 kHz and ≥ 3.0 V at the sonar pin. `python3 scripts/check_noise.py` reruns the noise bench, requires it to match `results/noise.json` exactly and requires "after" to beat "before" at every coupling. Both run as the `noise` step of `scripts/check.sh`.

## Simulated vs built

"Built" would mean a physical object. None exists: nothing has been assembled, flashed, programmed, fabricated, printed, ordered or quoted. Every claim below is either **simulated** (a number from a model) or **designed** (a design file that passes its tool checks). No number in this repo is hardware-measured.

| Version | Item | Label | Evidence (check) |
|---|---|---|---|
| v1 | Control results: success, collisions, lateral error, reaction time | simulated | `results/bench_v1.json` (`--no-lidar`), reproduced exactly by ctest `bench_v1_reproduces` |
| v1 | `controlStep()` behaviour, record/replay | simulated | unit tests and closed-loop desktop runs; replay bit-exact (`ctest`, `replay` step) |
| v1 | ESP32 firmware | designed | compiles for `esp32dev` (`firmware` step), never flashed |
| v1 | PCB (80 x 60 mm, 2 layers) | designed | ERC 0, DRC 0 errors, 0 unconnected, Gerbers (`erc`, `drc`, `fab` steps), never fabricated |
| v1 | Chassis | designed | live Onshape Part Studio, clearances measured on the solids (`mechanical` step), never printed |
| v2 | Pin map and bus assignment | designed | `pins.h` vs schematic netlist (`erc`, `fpga` step via `check_pcf.py`) |
| v2 | v2 schematic (FPGA, SD, lidar header, 3V3_SNS filter) | designed | ERC 0 (`erc` step) |
| v2 | iCE40 sonar timer | simulated + bitstream | iverilog testbench, yosys/nextpnr/icepack bitstream, `results/fpga_summary.json` (`fpga` step), never programmed |
| v2 | FPGA SPI link, TF-Luna driver, SD logger task | designed | compile only (`firmware` step); decoders tested on the host (`ctest`) |
| v2 | Lidar, lidarGuard, v2 bench and held-out results | simulated | `results/bench.json` (`bench` step), `results/heldout.json` (`scripts/heldout_json.py`); lidar noise σ assumed |
| v2 | Rail ripple before/after the RC filter | simulated | ngspice, `results/ripple.json` (`noise` step) |
| v2 | Bad sonar reads before/after | simulated | `results/noise.json` (`noise` step); coupling constants assumed |
| v2 | 3V3_SNS RC filter on the PCB | **not done** | Phase 6 skipped: in the schematic only |
| v2 | **Phase 4: QEMU loop timing** | **skipped** | skipped by Krishaan. No loop-timing number is claimed |
| v2 | **Phase 6: v2 PCB placement, reroute, DRC, Gerbers** | **skipped** | skipped by Krishaan. The PCB is the v1 board, so `layout` fails and DRC shows schematic parity issues |
| both | Flashing, FPGA programming, bench tests, ordering | **not done** | never uploaded to any board, no part measured, nothing ordered or quoted |

## Known limitations and risks

- **TT stall current vs the TB6612 rating.** A TT motor stalls at about 1-1.5 A at 6 V, which is at or above the TB6612's 1.2 A continuous rating (3.2 A peak). The mitigations are one motor per channel, the 0.70 duty cap and the driver's own thermal shutdown. Nobody has measured a real motor's stall current. If it is over 1.2 A, a stall longer than the peak rating allows will trip the driver's thermal shutdown. The fix would be a current-sense resistor or a larger driver.
- **About 35 mm of VM track is under 0.5 mm wide**, between and around the TB6612 pin rows. It runs in parallel with the F.Cu VM pour where that fits. A human should thicken it in the KiCad GUI before fabrication.
- **No encoders.** Speed and lateral position come from commanded duty and the gyro. Wheel slip and motor mismatch make dead reckoning drift, so the rover only returns roughly to the line, and it cannot detect a stalled or blocked wheel.
- **No rear sensor.** All map07 collisions happen while reversing.
- **Sim optimism.** The skid-steer factor (1.5) and the motor constants are assumed, not measured. The sonar cone is idealised, with no specular misses on angled faces and no cross-talk. Real success rates will be lower. The reaction-time metric measures sensing latency only (20-80 ms budget, see Results). It says nothing about whether the rover then avoids the box; success and collisions cover that.
- **Estimated dimensions.** Several chassis inputs (TT motor near-end length, sonar can pitch, battery holder size, insert bore) come from scaled drawings or listings. They need measuring before printing (see `mechanical/README.md`).
- **Lidar noise near the AVOID threshold (v2).** Handled by `lidarGuard`: a dip under 0.30 m keeps the larger of the last two frames. A real object that slides into the beam with a step under 0.30 m is seen one frame (10 ms) later. The 3 cm σ is still an assumption: the ±6 cm figure is an accuracy spec, not per-frame noise. Measure the real TF-Luna before trusting the margin.
- **Narrow-gap and dead-end maps are still weak (v1 and v2).** map06 succeeds ~75 % and map05 ~95 % on held-out seeds; the AVOID/BACKUP strategy loops in a 1.6 m-wide arena. The lidar-confirmed timeout makes map05 slightly worse (about −2 points). BACKUP still reverses blind: there is no rear sensor.
- **Lidar checksum is inferred** (facts F6): the manual states the rule for command frames only. If real output frames use another rule, every frame counts as bad and the controller falls back to sonar alone.
- **Replay across CPUs.** `sinf` in newlib (ESP32) and glibc (desktop) can differ in the last bit, so a real log may show tiny `lateral` mismatches on replay. This is untested without hardware.

## Reproduce

Needs cmake, g++, python3 with pytest, PlatformIO (`pio`), KiCad 9 (`kicad-cli` and its `pcbnew` Python module). v2 also needs ngspice and the YosysHQ oss-cad-suite in `~/tools` (`scripts/env.sh` puts it on PATH; see docs/tools.md). Re-routing also needs Java and `hardware/tools/freerouting-2.6.0.jar` (not committed, 64 MB; copy it from the drone repo or download the v2.6.0 release). Rebuilding the chassis needs `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` in the environment.

```sh
# simulator, tests, one recorded run and its replay
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
ctest --test-dir build --output-on-failure
./build/rover_sim --map sim/maps/map01.json --seed 1 --record /tmp/rec.csv
./build/rover_sim --replay /tmp/rec.csv                       # exit 1 unless bit-identical
./build/rover_sim --map sim/maps/map06.json --seed 2 --traj /tmp/pose.csv   # true pose per tick

# firmware (compile only, never upload)
pio run -e esp32dev

# benchmark, independent re-check, README tables
./build/rover_sim --bench --assert --json results/bench.json
python3 scripts/check_bench.py results/bench.json
python3 scripts/check_readme.py --write                       # regenerate the three README tables

# hardware
bash hardware/check_erc.sh && hardware/check_layout.py
python3 hardware/autoroute.py && python3 hardware/post_route_fixes.py   # only to re-route (~3 min)
bash hardware/check_drc.sh && bash hardware/export_fab.sh

# mechanical (offline check of the committed live report; the second line needs Onshape keys)
python3 -m pytest -q mechanical/tests && python3 mechanical/check_fit.py
python3 mechanical/onshape/chassis.py && python3 mechanical/check_fit.py --live

# v2: FPGA (testbench, bitstream, size/Fmax, pcf), ngspice ripple + noise bench, held-out seeds
source scripts/env.sh
make -C fpga check && diff fpga/build/summary.json results/fpga_summary.json
make -C power check && python3 scripts/check_noise.py
python3 scripts/heldout_json.py --out /tmp/heldout.json && diff /tmp/heldout.json results/heldout.json   # ~1 min

# everything above that is a check, in one command; prints STEP / RESULT and exits non-zero on any failure or skip
bash scripts/check.sh
```

If you edit a map on purpose, refresh the hashes with `cd sim/maps && sha256sum map*.json > MANIFEST.sha256`.
