# autonomous-rover

## Overview

A 4-wheel skid-steer ESP32 rover that drives along a straight reference line (y = 0) toward a goal line at x = 3.5 m, steers around obstacles seen by three ultrasonic sensors, then returns to the line. The arena is 4.0 x 1.6 m with walls; a run must finish within 30 s without touching anything.

The controller is one portable C++17 function, `controlStep()` in `core/`. The desktop simulator in `sim/` calls that exact file in closed loop with noisy motor, chassis and sensor models. Phase 2 compiles the same file into the ESP32 firmware. Firmware is only ever compiled, never flashed.

Status: phase 1 (control core, simulator, record/replay, unit tests) is done. Firmware, KiCad board and Onshape chassis are later phases (see `PLAN.md`).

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
  main.cpp: 50 Hz loop                                     physics 1 kHz: motor (1st order, deadband, gain mismatch,
  hal_motors: LEDC 20 kHz PWM -> 2x TB6612FNG              battery sag) -> skid-steer chassis (slip noise)
  hal_sonar: 3x HC-SR04P, round-robin, echo by ISR         -> sensors (ultrasonic cone ray-cast w/ noise+dropout,
  hal_imu: MPU-6050 gyro Z over I2C                        gyro noise+bias, vbat noise) -> controlStep() at 50 Hz
  hal_vbat: ADC1 divider                                   record CSV (hex floats) / replay asserts bit-identical outputs
  `pio run` compile only, never upload                     bench: 10 fixed maps x 20 seeds -> results/bench.json

hardware/kicad/rover.kicad_sch --ERC--> rover.kicad_pcb (net classes, 4x M3) --DSN--> Freerouting --SES--> DRC
       │ netlist vs core/include/rover/pins.h                                                    │
       ▼                                                                                         ▼
                                       hardware/out/{gerbers/, drill, bom.csv, mount_holes.json}
                                                                       │
mechanical/onshape/chassis.py --REST (keys from env)--> Onshape Part Studio (deck, 4 motor mounts, battery bay,
                                       3 sonar brackets, PCB standoffs at mount_holes.json) -> mechanical/chassis-report.json
                                                                       │
README.md: design decisions, results tables copied from results/bench.json and chassis-report.json, simulated vs built
scripts/check.sh: runs every phase check in order
```

Control loop at 50 Hz, one call per tick:

1. **Sensors in.** Only one sonar has a fresh reading per tick (round-robin, so each sensor refreshes every 60 ms). Each sonar keeps the min of its last two readings, so a single dropout (which reads max range) cannot make an obstacle vanish.
2. **Heading.** For the first 0.5 s the robot stands still and averages the gyro into a bias (mode CALIBRATE). After that, heading = integral of (gyro_z - bias).
3. **Lateral offset.** Dead-reckoned: `lateral += fwd * v_per_duty * sin(heading) * dt`. TT motors have no encoders, so the commanded speed is the only speed estimate.
4. **Mode.** CRUISE / AVOID_LEFT / AVOID_RIGHT / BACKUP (below).
5. **Heading reference -> turn.** `turn = kp * (psi_ref - heading) - kd * gyro_rate`, clamped.
6. **Mixing.** `left = fwd - turn`, `right = fwd + turn`, battery compensation `x v_nominal/vbat`, cap at `max_duty`. When a wheel would saturate, forward speed is cut first so the turn term survives.

Modes:

| Mode | Enters when | Does | Leaves when |
|---|---|---|---|
| CRUISE | after CALIBRATE, or AVOID done | speed scales from 100 % (front >= 0.80 m) down to 35 % (front <= 0.30 m). Heading ref = `-k_lat * lateral` (back to the line), or 0 while a 0.5 m post-avoid "commit" runs. Side sonar < 0.30 m pushes the heading away | front < 0.35 m -> AVOID (side with more room); front < 0.15 m -> BACKUP; side < 0.18 m (after 0.2 s dwell) -> AVOID away from it |
| AVOID_L / AVOID_R | see above | pivot in place until the front reads > 0.60 m, then lock that heading plus a 0.15 rad margin and creep forward at 0.30 | the obstacle-side sonar reads > 0.65 m for 0.20 m of travel and >= 0.4 s in AVOID -> CRUISE. Front < 0.15 m, 2.5 s timeout, or turned to 1.1 rad still blocked -> BACKUP |
| BACKUP | see above | turn back to the heading it approached on, then reverse | >= 0.6 s and front > 1.0 m, or 2 s -> AVOID on the side with more room (ties: the other side from last time), aimed at the steepest allowed heading |

Hysteresis: the enter threshold (front 0.35 m) and the exit test (obstacle side > 0.65 m for 0.20 m of travel) are far apart, and every mode has a minimum dwell, so a range hovering at a threshold cannot flip the mode back and forth. A unit test feeds exactly that and checks for one transition.

## Design decisions

- **One pure function, explicit state** (`controlStep(inputs, state&, params)`). The sim tests the code that will run on the ESP32, not a copy. With no globals, I/O or heap, the same inputs always give the same outputs, which is what makes record/replay exact.
- **Float only in `core/`, double in `sim/`.** The ESP32 FPU is single precision; double would be emulated in software. `core` builds with `-Wdouble-promotion -Wfloat-conversion -Werror` so a stray double fails the build. The plant model is not firmware, so it uses double.
- **Gyro heading hold, no encoders.** TT motors differ by about +-5 % in speed, so equal duties drive in a curve. Integrating a gyro is the cheapest way to close the heading loop. The bias is estimated while standing still at start, since MEMS gyro bias is the main source of drift.
- **Lateral offset from dead reckoning.** No encoders, no absolute position sensor. Commanded speed x sin(heading) is crude (slip and gain mismatch make it drift), but it only has to be roughly right over a few metres to bring the rover back near the line. In simulation the true RMS error on the empty map is about 1 cm.
- **P-D heading controller with the D on the measured gyro rate**, not on the error derivative. The gyro rate is clean and avoids a derivative kick when the reference jumps on a mode change.
- **Turn has priority over forward speed in the mixer.** If a wheel would saturate, cutting forward speed keeps the steering the controller asked for. Clipping each wheel on its own would shrink the left/right difference and the robot would turn less than commanded, exactly when it is avoiding something.
- **Duty cap 0.70 and battery compensation (`duty *= v_nominal / vbat`).** TT motors are rated 3-6 V; 0.70 x 8.4 V (full 2S pack) = 5.9 V. Compensation keeps speed and gains the same as the pack goes from 8.4 V to 6.6 V. `vbat` is floored at 5.5 V so a bad ADC read cannot ask for a huge duty.
- **Scan-then-lock avoidance.** AVOID first turns in place until the front sonar sees open space, then holds that heading plus a margin for the body width. A fixed dodge angle (the first version) either cut corners on wide boxes or turned too far on narrow ones.
- **BACKUP reverses along the approach heading.** The way the rover came in is the only space known to be free. It then escapes at the steepest allowed angle, because straight after backing up the front reads clear along the same blocked path.
- **Min-of-two-readings sonar filter.** HC-SR04 dropouts report max range. A plain moving average would let one dropout pull a close obstacle far away; taking the min of the last two only lets a reading go up once two agree. Cost: one extra 60 ms of lag when an obstacle disappears, which is the safe direction.
- **Sonars round-robin, one per 20 ms tick.** Firing all three at once causes cross-talk. An HC-SR04 needs about 60 ms between pings, so three sensors x 20 ms fits exactly.
- **Pins (`core/include/rover/pins.h`).** No strapping pins (0, 2, 5, 12, 15), no flash pins (6-11), UART0 kept for programming. Echo on input-only 34/35/36, battery sense on ADC1 (GPIO39), because ADC2 stops working once Wi-Fi is on. That leaves 16 output-capable pins, but 4 PWM + 8 direction + STBY + 3 TRIG + 2 I2C = 18. So each TB6612's two channels share their IN1/IN2 lines (`U1_BIN1 = U1_AIN1`, etc.). This is safe because the controller always drives both wheels on a side the same direction. PWM stays per channel so a per-motor trim is still possible later.
- **Plain CHECK macro instead of a test framework.** One file, no dependency, nothing to vendor or explain.
- **Hex-float CSV (`%a`) for records.** Decimal printing loses bits; `%a` round-trips exactly. The header carries an FNV-1a hash of `RoverParams`, so a replay with different tunables is refused instead of being reported as a mismatch.
- **Tiny hand-written JSON reader for maps.** The map schema is a few numbers and a list of boxes. A JSON library would be a bigger dependency than the parser. Map files are checked against `sim/maps/MANIFEST.sha256` so they cannot be quietly made easier.

## Simulator models

Physics runs at 1 kHz, the controller at 50 Hz with the duties held between ticks (zero-order hold). Everything random comes from one `std::mt19937` seeded by `--seed`. Per-run constants are drawn first in a fixed order, so a seed fixes the whole run.

| Model | Value | Why |
|---|---|---|
| Motor lag | first order, tau = 0.10 s (exact discrete step) | TT gear motor plus its share of chassis inertia spins up in roughly 0.1 s |
| Motor deadband | below 0.6 V applied the wheel does not move | static friction of the gearbox; makes small turn commands do nothing, as on real hardware |
| Motor gain mismatch | each motor U(0.95, 1.05) | cheap motors differ by several percent; this is what makes open-loop driving curve and the gyro necessary |
| Free speed | 0.85 m/s rim speed at 7.4 V | typical TT motor with 65 mm wheels |
| Battery | open-circuit 7.6-8.4 V (U, per run), internal resistance 0.25 ohm, 0.15 A logic load | 2S Li-ion from part to full charge; sag under motor current exercises the battery compensation |
| Motor current | (V_applied - back-EMF) / 4 ohm, times duty | simple DC motor model so current is high at start-up and stall |
| Chassis | skid-steer unicycle, track 0.13 m x effective factor 1.5 | skid-steer wheels scrub sideways when turning, so it turns slower than an ideal differential drive; 1.5 is an assumed value, not measured |
| Wheel slip | per side, Ornstein-Uhlenbeck, sigma 3 % of speed, correlation 0.3 s | slip on real floors is correlated, not white noise; it shows up as slow drift in heading and dead reckoning |
| Ultrasonic | 3 sensors at -30, 0, +30 deg; cone +-15 deg cast as 7 rays, nearest hit | HC-SR04 beam is about 30 deg wide and returns the first echo |
| Ultrasonic range | clamped to 0.02-4.0 m | HC-SR04 datasheet limits |
| Ultrasonic noise | Gaussian, sigma = 1 cm + 1 % of range | ~3 mm timing resolution plus speed-of-sound and angle effects growing with range |
| Ultrasonic dropouts | 2 % of reads report 4.0 m | missed echoes off angled or soft surfaces |
| Ultrasonic timing | one sensor per 20 ms tick, read one tick after its trigger using the pose at trigger time | 60 ms per sensor, plus the echo latency |
| Gyro | white noise 0.005 rad/s per sample, constant bias U(-0.02, 0.02) rad/s | MPU-6050 class; the bias is what the start-up calibration removes |
| Battery reading | Gaussian noise 0.03 V | ESP32 ADC noise through a divider |
| Robot footprint | 0.20 x 0.15 m rectangle, separating-axis test vs walls and boxes | collision = any overlap |

Not modelled: wheel inertia coupling between sides, floor tilt, sonar specular reflection off angled faces, sensor cross-talk, gyro scale-factor error, temperature drift. These would make real numbers worse than the simulated ones.

## Metrics definitions

Computed in `sim/metrics.cpp`, from true (noise-free) simulator state:

- **Success**: the front bumper centre reaches the goal line x = 3.5 m, with no collision, before the 30 s timeout.
- **RMS lateral error**: sqrt(mean(y^2)) over every 1 ms physics step of the run, using the true y (distance from the reference line).
- **Reaction time**: an encounter starts at the first physics step where the true range to an obstacle (boxes only, walls excluded) inside any of the three sonar cones drops below `d_trigger` = 0.40 m. It ends at the first controller output whose mode is not CRUISE or whose forward command is below 80 % of `fwd_cruise`. A new encounter is only armed once that range is back above 0.50 m. Encounters never answered are counted as `missed`.

What the reaction number means: the controller starts slowing at a front range of 0.80 m, so on a head-on approach it has usually already slowed before the 0.40 m trigger and the reaction is just the time to the next control output (0-20 ms). Large values (0.5-2.5 s) come from obstacles that enter a side cone below 0.40 m while the robot is already passing them correctly, for example a wall beside the gap in map08/map09. Phase 2 should decide whether to report the median only or tighten the definition.

## Results (preliminary, phase 1)

10 maps x 20 seeds (1-20), default `RoverParams`, measured 2026-12-13 with `rover_sim` built from this commit. The formal benchmark (`rover_sim --bench`, `results/bench.json`) is phase 2.

| Map | What | Success | Mean RMS lateral (m) |
|---|---|---|---|
| map00 | empty corridor | 20/20 | 0.009 |
| map01 | single box on the line | 20/20 | 0.151 |
| map02 | box offset left | 20/20 | 0.125 |
| map03 | two offset boxes | 20/20 | 0.156 |
| map04 | slalom, three boxes | 20/20 | 0.182 |
| map05 | wall with a 0.45 m gap | 20/20 | 0.109 |
| map06 | dead-end pocket (needs BACKUP) | 12/20 | 0.255 |
| map07 | clutter, six boxes | 12/20 | 0.249 |
| map08 | long wall, gap at the side wall | 20/20 | 0.245 |
| map09 | chicane | 20/20 | 0.171 |
| **all** | | **164/200 (82 %)** | |

Median reaction time over all 576 encounters: 11 ms. Failures: all 8 map06 failures are timeouts (no collision), all 8 map07 failures are collisions. The causes have not been traced yet; that is phase 2 tuning work.

## How to run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
ctest --test-dir build --output-on-failure                   # unit tests + map hashes + CLI record/replay

./build/rover_sim --map sim/maps/map01.json --seed 1                         # one run, prints a summary line
./build/rover_sim --map sim/maps/map01.json --seed 1 --record /tmp/rec.csv   # also record every control step
./build/rover_sim --replay /tmp/rec.csv                                      # re-run controlStep on the inputs; exit 1 unless bit-identical
./build/rover_sim --map sim/maps/map06.json --seed 2 --traj /tmp/pose.csv    # true pose per tick, for plotting
```

Phase 1 check (what the pipeline runs):

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build --output-on-failure && ./build/rover_sim --map sim/maps/map01.json --seed 1 --record /tmp/rover_rec.csv && ./build/rover_sim --replay /tmp/rover_rec.csv
```

If you edit a map on purpose, refresh the hashes: `cd sim/maps && sha256sum map*.json > MANIFEST.sha256`.

## Simulated vs built

"Built" here means a file this repo produces and checks, not a physical rover.

| Item | State |
|---|---|
| Control step (`core/`) | written and unit-tested on the desktop |
| Simulator, maps, record/replay | written and tested |
| All performance numbers above | **simulated only** |
| ESP32 firmware | not started (phase 2) |
| KiCad board, Gerbers | not started (phases 3-4) |
| Onshape chassis | not started (phase 5) |
| Physical rover | not built, never flashed, never bench-tested |
