# autonomous-rover

## Overview

A 4-wheel skid-steer ESP32 rover that drives along a straight reference line (y = 0) toward a goal line at x = 3.5 m, steers around obstacles seen by three ultrasonic sensors, then returns to the line. The arena is 4.0 x 1.6 m with walls; a run must finish within 30 s without touching anything.

The controller is one portable C++17 function, `controlStep()` in `core/`. The desktop simulator in `sim/` calls that exact file in closed loop with noisy motor, chassis and sensor models. The ESP32 firmware in `firmware/` compiles the same file with PlatformIO. Firmware is only ever compiled, never flashed.

Status: phases 1-3 are done: control core, simulator, record/replay, unit tests, ESP32 firmware (compiles for `esp32dev`), the 10-map x 20-seed benchmark, and the KiCad schematic (ERC clean) and the PCB, which is routed with Freerouting to 0 DRC errors and 0 unconnected, with Gerbers exported (phase 4). The Onshape chassis is the next phase (see `PLAN.md`).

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
- **Freerouting, then scripted fixes; no hand-placed copper.** The drone board burned about $17 on LLM hand-routing and never finished. Here the router draws every path, and the post-route script only changes widths, adds DRC-checked fan-out vias and pours, and moves silk. Every step reruns and is checked with kicad-cli DRC (details under Hardware, Routing).
- **Chassis as FeatureScript custom features driven by Part Studio variables.** Each item (deck, mounts, bay, brackets, standoffs, IMU pad, slots) is a short function in `mechanical/onshape/rover.fs` that reads `#variables`. This is easier to read and explain than hundreds of lines of raw sketch JSON. Editing `#wheelbase` in Onshape regenerates everything (tested). `chassis.py` rebuilds all features on every run, so it is idempotent with no ID bookkeeping.
- **Clearances measured on real solids, not with hand arithmetic.** Bought parts (wheels, motors, holder, PCB with a generous component envelope, sonar modules) are modelled as `REF` envelopes. The check measures all 351 pairs with `evDistance`, plus a temporary ±15° cone per transducer. The offline check fails if `mount_holes.json` or `params.py` changes after the live run.

## Firmware

`firmware/` is an Arduino-framework PlatformIO project (`platformio.ini`, env `esp32dev`, `src_dir = firmware`). It is compiled only: `pio run -e esp32dev`. Nothing in this repo runs `upload` or `monitor`.

**One copy of the controller.** `build_src_filter = +<*> +<../core/src/control_step.cpp>` makes PlatformIO compile `core/src/control_step.cpp` from where it lives, and `-I core/include` finds the headers. The ctest `firmware_sim_same_source` resolves that path from `platformio.ini`, finds what CMake compiles in `compile_commands.json`, checks both are the same file and that there is only one `control_step.cpp` in the repo.

| File | What it does |
|---|---|
| `main.cpp` | 50 Hz loop: sonar, gyro, vbat -> `RoverInputs` -> `controlStep()` -> duties -> log row. Failsafe |
| `hal_motors.cpp` | LEDC PWM on 4 pins, direction pins, STBY |
| `hal_sonar.cpp` | Round-robin TRIG, echo timed by a CHANGE interrupt |
| `hal_imu.cpp` | MPU-6050 gyro Z over I2C |
| `hal_vbat.cpp` | Battery voltage on ADC1 |
| `hal.h` | The declarations for all four |

### Pins (from `core/include/rover/pins.h`)

| Signal | GPIO | Note |
|---|---|---|
| U1 (left TB6612) PWMA / PWMB | 25 / 26 | front-left / rear-left PWM |
| U1 AIN1=BIN1 / AIN2=BIN2 | 27 / 14 | direction, shared by both left channels |
| U2 (right TB6612) PWMA / PWMB | 32 / 33 | front-right / rear-right PWM |
| U2 AIN1=BIN1 / AIN2=BIN2 | 13 / 4 | direction, shared by both right channels |
| MOTOR_STBY (both drivers) | 23 | pulled down on the board: motors off while booting |
| Sonar TRIG left / front / right | 16 / 17 / 18 | |
| Sonar ECHO left / front / right | 34 / 35 / 36 | input-only pins, HC-SR04P drives 3.3 V |
| I2C SDA / SCL (MPU-6050) | 21 / 22 | 400 kHz |
| VBAT_SENSE | 39 | ADC1_CH3, 20k/10k divider |

### Loop timing

- `vTaskDelayUntil` with a 20 ms period. It wakes on absolute times, so the rate does not drift with how long the body takes, and the task sleeps instead of spinning.
- `RoverInputs.dt` is the measured time since the last tick (`micros()`), not a constant, so a late tick still integrates the right heading change.
- Per tick: read the sonar fired last tick and fire the next one (~10 us for the trigger pulse), one 2-byte I2C read, one ADC read, `controlStep()`, 4 LEDC writes, one log row into the serial buffer. That is a small fraction of the 20 ms; it has not been measured on hardware.

### Failsafe

All motors go off and stay off until reset (latched) if any of these happens:

- **Loop overrun**: the gap between ticks is over 25 ms, or the loop body alone took over 20 ms.
- **IMU fault**: no successful gyro read for 0.5 s (I2C error or no answer; `Wire.setTimeOut(5)` keeps a hung bus from stalling the loop).
- **Sonar fault**: a sensor has not started an echo pulse for 0.5 s. An HC-SR04 always raises ECHO after a trigger, even with nothing in front, so silence means a broken wire or dead sensor.

"Off" means STBY low. That puts every TB6612 output in high impedance whatever the PWM and direction pins are doing, so a stuck LEDC channel cannot keep a motor running. Latched because a sensor that comes and goes is not one to trust. The log row still carries the controller's output, so the failsafe never makes a log unreplayable.

### Design decisions (firmware)

- **LEDC at 20 kHz, 10 bits.** 20 kHz is above hearing, so the motors do not whine, and well under the TB6612's 100 kHz limit. LEDC counts the 80 MHz APB clock: 80 MHz / 20 kHz = 4000 counts per period, so 10 bits (1024 steps, ~0.1 % duty) fit. 11 would too; 10 is already finer than the motors can resolve.
- **Drive/brake PWM, coast at zero.** With IN1/IN2 set and PWM on the PWM pin, the TB6612 short-brakes during the off part of each period. Speed is then close to linear in duty, which is what the sim's motor model assumes. A zero command sets IN1 = IN2 = low (coast), so the robot rolls to a stop instead of jerking. The failsafe uses STBY (see above).
- **STBY high only after init.** LEDC channels and direction pins are set to zero first. The board pull-down keeps STBY low during boot and reset, when GPIOs float.
- **Round-robin sonar, one TRIG per tick.** Only one ping is in the air at a time, so a sensor cannot hear its neighbour's echo, and each sensor fires every 60 ms, the HC-SR04 datasheet's minimum cycle. Cost: each direction is 60 ms old at worst. The sim models exactly this schedule.
- **Echo by CHANGE interrupt, not `pulseIn()`.** `pulseIn()` blocks up to the timeout (25 ms is more than a whole tick). The ISR stores `micros()` on each edge and the loop reads the pair on the next tick. Range = pulse width x 343 m/s / 2.
- **25 ms timeout, and "no target" vs "no sensor".** A pulse over 25 ms (~4.3 m) or still high at the next tick (>= ~3.3 m) means nothing in range and is reported as 4.0 m, the sim's max range, so a passed obstacle clears. No rising edge at all means the sensor did not answer: the reading is not marked fresh and the fault timer runs.
- **MPU-6050 at +-250 deg/s.** The finest resolution the part has (131 LSB per deg/s). The fastest turn the controller asks for is ~200 deg/s (`turn_max` 0.40 on a 0.195 m effective track), so it fits with ~25 % margin. DLPF at 44 Hz anti-aliases the 50 Hz sampling. Clock from the gyro PLL, which the datasheet recommends over the internal RC oscillator.
- **`analogReadMilliVolts` on ADC1.** It applies the factory eFuse calibration, so no per-board ADC fit. ADC1 because ADC2 is unusable with Wi-Fi. The 20k/10k divider (ratio 3.0, named `kVbatDividerRatio`) puts a full 8.4 V pack at 2.8 V, inside the ~3.1 V span of the 11 dB attenuation. The KiCad divider must match it.
- **A log row every tick, not every 10th (deviation from the phase brief).** The brief asked for every 10 ticks so logs could be replayed by `rover_sim --replay`. Those two goals conflict: `controlStep()` keeps state, so replay must see every input row or it cannot reproduce the outputs. The firmware logs every tick at 921600 baud (~250 bytes x 50 Hz = 12.5 kB/s, about 14 % of the link) into a 4 kB TX buffer so `print` never blocks. `kLogEveryTicks` in `main.cpp` sets the rate if a lighter log is wanted.
- **Same CSV as the sim recorder, decimal floats.** Header `# rover_sim record v1 map=hardware seed=0 params_fnv=...` and the same 19 columns. Floats are `%.9g`, which round-trips a float exactly and, unlike `%a`, works on every printf. Replay skips boot text before the header and `# ...` notes after it. The ctest `firmware_log_replay` converts a sim record to this format and checks it replays bit-identically.
- **`-ffp-contract=off` on both builds.** The ESP32 FPU has a fused multiply-add; GCC would use it and round differently from the x86 build. Turning contraction off keeps the arithmetic the same. Remaining risk, untested without hardware: `sinf` from newlib (ESP32) and glibc (desktop) can differ in the last bit, so a real log may show tiny `lateral` mismatches on replay.
- **Arduino framework, not ESP-IDF.** Fewer lines for LEDC, Wire, ADC calibration and interrupts, and it is what the drone project used. The installed toolchain is the PlatformIO `espressif32` platform 9.0.0 with arduino-esp32 core 4.x, which has the newer `ledcAttach(pin, freq, bits)` API.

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

What the reaction number means: the controller starts slowing at a front range of 0.80 m, so on a head-on approach it has usually already slowed before the 0.40 m trigger and the reaction is just the time to the next control output (0-20 ms). Large values (0.5-2.5 s) come from obstacles that enter a side cone below 0.40 m while the robot is already passing them correctly, for example a wall beside the gap in map08/map09. Phase 2 kept this definition, so the numbers stay comparable with phase 1, and reports median and p95 side by side; see "How to read the reaction time" under Results.

## Results

`rover_sim --bench --json results/bench.json` runs all 10 maps x seeds 1-20 with the default `RoverParams`, the same ones the firmware compiles. `scripts/check_bench.py` recomputes every number below from the 200 per-run rows in the JSON, checks each map's SHA-256 against `sim/maps/MANIFEST.sha256`, and checks the thresholds. All numbers are **simulated**.

<!-- bench-table:start -->
Generated by `scripts/bench_table.py` from `results/bench.json` (commit `6e29dd0`, params `9afce0b3`, seeds 1-20).

| Map | What | Success | Collisions | Timeouts | Mean \|y\| (m) | RMS y (m) | Encounters | Reaction median (ms) | Reaction p95 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| map00 | Empty corridor | 20/20 | 0 | 0 | 0.007 | 0.010 | 0 | - | - |
| map01 | Single box centred on the line | 20/20 | 0 | 0 | 0.090 | 0.151 | 39 | 12 | 4284 |
| map02 | Single box offset to the left, partly on the line | 20/20 | 0 | 0 | 0.075 | 0.125 | 20 | 9 | 19 |
| map03 | Two offset boxes, left then right | 20/20 | 0 | 0 | 0.120 | 0.156 | 40 | 10 | 18 |
| map04 | Slalom | 20/20 | 0 | 0 | 0.153 | 0.183 | 79 | 13 | 1012 |
| map05 | Narrow gap | 20/20 | 0 | 0 | 0.097 | 0.141 | 33 | 10 | 640 |
| map06 | Dead-end pocket on the line | 12/20 | 0 | 8 | 0.189 | 0.255 | 126 | 11 | 309 |
| map07 | Clutter | 12/20 | 8 | 0 | 0.194 | 0.252 | 108 | 11 | 609 |
| map08 | Long wall from the right side, 0.55 m gap at the left wall | 20/20 | 0 | 0 | 0.178 | 0.249 | 71 | 11 | 170 |
| map09 | Chicane | 20/20 | 0 | 0 | 0.132 | 0.172 | 60 | 12 | 2512 |
| **all** | **92.0 % success** | 184/200 | 8 | 8 | 0.139 | 0.199 | 576 | 11 | 2373 |
<!-- bench-table:end -->

Lateral error columns pool every 1 ms physics step of every run on that map (not a mean of per-run values). Reaction times are over all encounters on that map (see "Metrics definitions").

| Threshold (chosen before tuning) | Target | Measured | |
|---|---|---|---|
| Overall success | >= 85 % | 92.0 % (184/200) | pass |
| map00 success | 100 % | 100 % (20/20) | pass |
| map00 RMS lateral error | <= 0.10 m | 0.010 m | pass |
| Median reaction time | <= 150 ms | 11 ms | pass |

**How to read the reaction time.** The 11 ms median mostly says the controller was already slowing when the obstacle came within 0.40 m (it starts slowing at a front range of 0.80 m), and the reaction is the wait for the next 20 ms tick. It passes the threshold but it is not the time to notice a surprise. The long p95 values come from obstacles that sit in a side cone below 0.40 m while the robot is already passing them correctly. A stricter metric (trigger at `d_slow`, or only head-on encounters) is listed under open issues.

**Failures (16/200), traced from `--record` and `--traj`:**

- map07, 8 collisions: all happen in BACKUP. The robot reverses with no rear sensor, for up to 2 s, until the front reads 1.0 m. In 6 runs it backs into the box it has just passed (x ~ 2.44 m, box at x 2.20-2.32); in 2 runs it reverses ~1 m back into the start wall.
- map06, 8 timeouts, no collisions: the robot cycles between BACKUP and AVOID at the mouth of the pocket until 30 s run out.

**Tuning tried.** A 3 x 3 sweep of `d_backup_clear` (1.0, 0.8, 0.6 m) and `backup_max_time` (2.0, 1.4, 1.0 s), maps untouched: overall success went 184, 163, 147, 178, 159, 152, 168, 156, 156 out of 200. Shorter backups break map06 (the robot has to reverse out of the pocket) and do not help map07. The phase-1 defaults were the best, so they were kept. The real fix is structural: a rear sensor, or a cap on reverse distance from dead reckoning.

The phase-1 README showed 164/200 for an earlier controller version; this table replaces it.

## Hardware

KiCad 9 project in `hardware/kicad/rover.kicad_pro`. One schematic sheet, a 2-layer 80 x 60 mm board, autorouted with Freerouting (see Routing below). Every part comes from the stock KiCad 9 libraries. The project carries its own `sym-lib-table` and `fp-lib-table`, so it opens on any machine with KiCad 9 installed, with no extra setup. The schematic was built with the kicad-sch MCP tools; footprint placement is batch-scripted in `hardware/place.py` (pcbnew Python).

### Power rails

```
J1 BAT 2S (6.0-8.4 V) +
   └─BAT_IN─► Q1 P-FET (reverse polarity) ─BAT_PROT─► J2 switch header ─► VBAT ─┬─ NT1 ─► VM ─► C1 470 uF, U2/U3 VM pins (10 uF + 100 nF each)
                                                                                ├─► U4 AP63203 buck (1.1 MHz) ─► +3V3 ─► U1 ESP32, U2/U3 VCC, sensor + IMU headers
                                                                                └─► R2 20k / R3 10k ─► VBAT_SENSE (GPIO39, ADC1)
J1 BAT − ─── GND_MOT (drivers, C1, all VM caps) ─── NT2 ─── GND (ESP32, buck, sensors, divider)
```

- **Reverse-polarity P-MOSFET (DMP3013SFV, -30 V, 9.5 mOhm) instead of a diode.** Drain goes to the battery, source to the load, and the gate goes to battery minus through R1 (10k). With the battery the right way round, the body diode conducts first, then V_GS = -V_BAT turns the FET fully on. At 3 A it drops about 30 mV. A Schottky would drop about 0.45 V and burn about 1.4 W, and the motors would lose that voltage. Reversed, the gate sits above the source and the body diode is blocking, so nothing conducts. V_GS is at most 8.4 V, so there is no Zener clamp. I haven't checked the gate rating against a 3S pack; a 3S pack would need a Zener.
- **J2 is an optional power-switch header** in series after Q1. A panel switch or a jumper has to be fitted for the board to run.
- **VM is VBAT, joined through net tie NT1 at the battery entry.** VM and VBAT are the same voltage. They are kept as two named nets so the motor supply and the logic supply leave the battery as separate branches, and the net classes and router can treat them separately.
- **Buck, not LDO, for 3.3 V.** Going from 7.4 V to 3.3 V at about 300 mA, an LDO would burn about 1.2 W. The AP63203WU is a fixed-3.3 V, 2 A, 3.8-32 V input synchronous buck. Its parts follow the datasheet's Table 2 for 3.3 V: L = 3.9 uH, C_in = 10 uF, C_out = 2 x 22 uF, C_bst = 100 nF. FB goes straight to VOUT, which is how the fixed versions are wired (datasheet Figure 21). EN is tied to VIN, which the datasheet allows, so the buck starts as soon as power is applied. (The task spec said "22 uF output"; I used the datasheet's 2 x 22 uF.) KiCad's `AP63203WU` symbol inherits from `AP63200WU`, and the MCP tool can't flatten inherited symbols, so the schematic uses the `AP63200WU` symbol (same pinout) with Value = AP63203WU.
- **VBAT divider 20k / 10k (ratio 3.0)** matches `kVbatDividerRatio` in `firmware/hal_vbat.cpp`. A full 8.4 V pack gives 2.8 V at the pin. C7 (100 nF) with the 6.7 k source impedance makes a low-pass at about 240 Hz, which strips the 20 kHz PWM ripple and gives the ADC's sample capacitor a stiff source. `check_layout.py` fails if the resistor values and the firmware constant ever disagree.

### Star ground

There are two ground nets. `GND_MOT` carries the motor return: amps of brushed-motor current chopped at 20 kHz. That covers TB6612 PGND and GND, the bulk cap and all VM caps. `GND` (logic) carries the ESP32, the buck and the sensors. Net tie **NT2** joins them at exactly one point, next to J1's negative pin.

Why: if the motor current flowed through copper that the ESP32 also uses as ground, the I x R drop and inductive kicks along that copper would shift the ESP32's 0 V reference. That shows up as brown-out resets, noisy ADC readings and false sonar echoes. With a single join at the battery, motor current goes from the drivers straight back to the battery and never crosses logic copper. In the schematic they are separate nets, so ERC, the router and copper pours treat them as separate. The net-tie footprint is KiCad's way of saying "these two nets touch here on purpose" without a DRC short.

Both TB6612 ground pins (logic GND and PGND) go to `GND_MOT`, because they are one chip with one ground. Their 3.3 V logic inputs are therefore referenced to `GND_MOT`. The offset to the ESP32's ground is the drop along `GND_MOT` back to the star point, which is tens of mV on a 1 mm trace or pour. The TB6612 input threshold is 0.7 x VCC (2.3 V), so that offset is lost in the noise margin. The TB6612 VCC caps also return to `GND_MOT`, since a decoupling cap has to return to the ground of the chip it decouples.

### Decoupling and why each value

| Where | Parts | Value | Why |
|---|---|---|---|
| VM bulk, between the two drivers | C1 | 470 uF 16 V electrolytic | Supplies the motor current steps at start, reversal and every PWM edge, so the inductance of the battery leads doesn't make VM dip or spike. 16 V is about 2x the 8.4 V maximum. |
| Each TB6612 VM pin group | C11, C13 (U2); C16, C18 (U3) | 10 uF 25 V, 1206 | Local charge for the 20 kHz PWM current edges, close to the pins. The 25 V rating and the 1206 size are there because ceramics lose much of their capacitance under DC bias. |
| Same pins, high frequency | C12, C14; C17, C19 | 100 nF, 0603 | Low ESL for the fast switching edges that the 10 uF can't reach. |
| TB6612 VCC | C15, C20 | 100 nF | Logic supply bypass. |
| Buck input | C2 + C3 | 10 uF 25 V + 100 nF | The datasheet's C_in. The buck draws 1.1 MHz pulsed current from VIN. The 100 nF goes right at the pin for the edges. |
| Buck bootstrap | C4 | 100 nF | The datasheet's C_bst, which supplies the high-side gate drive. |
| Buck output | C5, C6 | 2 x 22 uF | The datasheet's C_out. Sets output ripple and load-step response. |
| ESP32 VDD | C9 + C10 | 10 uF + 100 nF | Wi-Fi TX bursts pull a few hundred mA in microseconds. The 10 uF holds 3.3 V up through a burst and the 100 nF handles the edges. |
| Each sensor / IMU header | C21-C24 | 100 nF | HC-SR04P pings draw current pulses through a long cable. The cap at the header keeps them off the 3.3 V rail. |
| EN | R4 + C8 | 10k + 1 uF | Time constant of about 10 ms, so EN rises only after 3.3 V is stable at power-up. The ESP32 requires that. |
| VBAT_SENSE | C7 | 100 nF | ADC filter (see above). |

The spec asked for "10 uF + 100 nF on each VM pin". The TB6612 has VM1 (pin 24) and VM2/VM3 (pins 13 and 14, which sit next to each other). Each driver gets one pair at VM1 and one pair shared by pins 13/14, so that is two pairs per driver, not three. The two adjacent pins would end up sharing one pair of pads in the layout anyway.

### TB6612FNG, not L298N

| | TB6612FNG | L298N |
|---|---|---|
| Output stage | MOSFET H-bridge, about 0.5 Ohm total | Bipolar Darlington, about 1.8-3 V total drop at 1 A |
| At 7.4 V and 1 A | about 0.5 V lost, about 0.5 W | about 2-3 V lost (a third of the pack), 2-3 W, needs a heatsink |
| Current | 1.2 A continuous / 3.2 A peak per channel | 2 A per channel |
| Logic | VCC 2.7-5.5 V, so 3.3 V logic is native | 5 V logic supply, marginal at 3.3 V |
| PWM | up to 100 kHz (we use 20 kHz) | about 25-40 kHz in practice |
| Size | SSOP-24 | Multiwatt-15 plus heatsink |

The cost is the current rating. A TT motor stall (about 1-1.5 A) is near the 1.2 A continuous limit. That is why each motor gets its own channel (2 drivers x 2 channels), why the firmware caps duty at 0.70, and why STBY is pulled low by R6 so the motors stay off while the ESP32 boots. The TB6612 also has built-in thermal shutdown.

### ESP32 and connectors

- U1 is an ESP32-WROOM-32E. Every GPIO net follows `core/include/rover/pins.h`; `check_layout.py` checks each constant against the netlist. Net names describe function (`MOT_FL_PWM`, `MOT_L_IN1`, ...). A table in the script maps them to the pins.h names. KiCad's U2 is pins.h `U1_*` (left driver) and KiCad's U3 is pins.h `U2_*` (right driver), because U1 is the ESP32 in KiCad.
- J3 is the UART programming header, in this order: 3V3, GND, TX (ESP32 U0TXD), RX (ESP32 U0RXD), EN, IO0. SW1 is EN/reset and SW2 is BOOT (IO0 to GND, with a 10k pull-up R5).
- The spare GPIOs (2, 5, 12, 15, 19) and the module's NC pins have no-connect flags.
- J8/J9/J10 are the sonar headers (3V3, TRIG, ECHO, GND) for HC-SR04P. J11 is the MPU-6050 header (3V3, GND, SDA, SCL) with 4.7k pull-ups R7/R8.
- Battery connector J1 is a JST-VH (3.96 mm pitch, about 10 A). Motor connectors J4-J7 are JST-XH (3 A per pin, above TT stall current).

### PCB placement

- 80 x 60 mm, 2 layers, 4x M3 holes (`MountingHole_3.2mm_M3`) 4 mm in from each corner.
- **The logic side is on the left:** the ESP32 at the top edge, its caps, the EN/BOOT parts, the UART header, the divider, the sensor headers and the buck. **The motor side is on the right:** the two drivers with their VM caps, C1 between them, and the motor connectors on the right edge next to their driver.
- **The battery entry sits on the bottom edge** (J1, Q1, J2, NT1, NT2) between the two sides, with the buck right next to it. So the star point is physically where the two sides meet.
- **The ESP32 antenna overhangs the top edge by 6.5 mm.** The antenna section is 6.2 mm long, so no board copper sits under it. The footprint's own antenna keepout is therefore off the board, and two 1 mm keepout strips (no tracks, vias or pour) run along the top edge either side of the module. (Phase 3 had one strip across the whole module, which also covered ESP32 GND pads 1 and 38 and left them no legal way out; phase 4 split it. See Routing.)
- **Net classes**, set in the project before routing:

| Class | Nets | Track | Clearance | Via |
|---|---|---|---|---|
| Power | VBAT, VM, GND_MOT, BAT_IN, BAT_PROT | 1.0 mm | 0.2 mm | 0.8 / 0.4 mm |
| Power3V3 | +3V3, GND (logic) | 0.5 mm | 0.2 mm | 0.6 / 0.3 mm |
| Motor | M1_A ... M4_B | 0.5 mm | 0.2 mm | 0.8 / 0.4 mm |
| Default | all signals | 0.25 mm | 0.2 mm | 0.6 / 0.3 mm |

  BAT_IN and BAT_PROT carry the full battery current, so they are Power too. Logic GND and the Power clearance changed in phase 4 (see Routing). I added the Motor class, which the spec didn't ask for: the motor outputs carry up to 1.2 A, which is too much for 0.25 mm, but a 1.0 mm track won't fit the TB6612's 0.65 mm pin pitch.
- Local labels make KiCad prefix the board net names with `/` (`/VBAT`). The check script strips that prefix.

### Routing (phase 4)

**How it was routed.** Nothing was hand-placed. `hardware/autoroute.py` strips old copper, exports a Specctra DSN with `pcbnew.ExportSpecctraDSN`, runs Freerouting 2.6.0 headless on Java 25 (`--gui.enabled=false`, max 100 passes, stop after 15 passes without improvement), and imports the session with `pcbnew.ImportSpecctraSES`. It routes completely in about 2.5 minutes (0 unrouted, 0 violations in Freerouting's own check). `hardware/post_route_fixes.py` then runs four scripted steps, each checked with kicad-cli DRC. Result: 652 track segments, 71 vias, about 2.0 m of track.

The jar isn't committed (64 MB, ignored like in the drone repo). Copy it from `../autonomous-drone/hardware/tools/` or download the v2.6.0 release from GitHub into `hardware/tools/`.

**Design decisions made while routing:**

- **The phase-3 net classes were never active.** Phase 3 wrote them as partial JSON entries in `rover.kicad_pro`. `check_layout.py` read that JSON and passed, but KiCad ignored the entries. The first route came out at 0.25 mm everywhere, and pcbnew's save then deleted the classes. They are now complete entries. `autoroute.py` refuses to route unless the exported DSN actually shows Power 1000 um, Power3V3 500 um and Motor 500 um, because the DSN is what the router sees.
- **Logic GND moved from Power (1.0 mm) to Power3V3 (0.5 mm).** The battery negative is GND_MOT, so logic GND only carries the return of the buck and 3.3 V circuits (a few hundred mA). A 1.0 mm track also can't leave the ESP32's 0.9 mm-wide GND pads at 1.27 mm pitch. Freerouting got stuck on exactly those two connections.
- **Power clearance went from 0.3 to 0.2 mm.** The TB6612 is SSOP-24 at 0.65 mm pitch with about 0.25 mm between pads, so 0.3 mm is physically impossible on its VM/PGND pins (Freerouting reported 17 unfixable pad-to-pad violations). At 8.4 V maximum, IPC-2221 asks for about 0.1 mm on outer layers, so 0.2 mm still has a 2x margin.
- **Neck-down on, floored at 0.25 mm.** A 1.0 mm track can't enter a 0.4 mm SSOP pad, so Freerouting has to narrow it. It sometimes kept the narrow width for a whole run. The widening step (below) undoes that wherever DRC allows.
- **Antenna keepout split** into two strips, x 108-112.2 mm and 131.8-136 mm, so ESP32 GND pads 1 and 38 can be reached.
- **Net-tie bridges get a routing-only keepout.** The copper bridge inside NT1/NT2 is a footprint polygon that the DSN export leaves out. Freerouting ran a GND_MOT track straight across NT1 (2 `shorting_items` errors). `autoroute.py` covers each bridge with a temporary keepout while routing and removes it before saving.
- **U1 thermal-pad vias opened from 0.2 to 0.3 mm drill.** The stock footprint has 0.2 mm in-pad vias (12 `drill_out_of_range` errors against the 0.3 mm board minimum, which is a common 2-layer fab limit). With a 0.6 mm pad that leaves a 0.15 mm annular ring.

**Post-route fixes** (`post_route_fixes.py`, rerunnable):

1. **Widen.** Each power/motor/3V3 track that came out narrower than its class steps up through class width, 0.8, 0.6, 0.5 and 0.4 mm. DRC rejects any step that breaks clearance. Paths stay as the router drew them; only widths change. About 107 segments got wider. Still under 0.5 mm: VM 34.9 mm and GND_MOT 69.1 mm of track, mostly between and around the TB6612 pin rows, plus a few mm per motor output at the driver pins.
2. **GND_MOT via fan-out.** All GND_MOT pads are SMD on top, so the bottom GND_MOT pour first came out as unconnected islands (50 mm² filled). Each GND_MOT SMD pad gets a 0.5 mm stub and an 0.8/0.4 mm via just outside the pad. Eight directions are tried per pad, DRC-checked. 12 of 23 pads got one. The other 11 are TB6612 pins at 0.65 mm pitch (and C11, which is boxed in); they reach the pour through their routed tracks to those caps. The pour now fills 1729 mm².
3. **Pours.**
   - GND (logic) on B.Cu covers the left half: ESP32, sensors, buck.
   - GND_MOT on B.Cu covers the right half plus the strip to J1.
   - VM on F.Cu covers the motor half, which makes it a supply/return plane pair with GND_MOT for the drivers. It also runs copper alongside the thin VM segments from step 1.
   - GND and GND_MOT are 1 mm apart and only join through NT2 at the battery, so motor return current never flows under the ESP32.
   - Through-hole pads get thermal reliefs and SMD pads are solid.
4. **Starved thermals.** After the fill, the ground pins of J1, J3, J10 and J11 had relief spokes landing on isolated pour islands (4 `starved_thermal` errors). Those four pads alone get a solid connection, still fine to hand-solder on 1 oz copper. The step repeats until DRC reports none, because each refill can move islands.
5. **Silkscreen.** References flagged by DRC (8 `silk_overlap`, 3 `silk_over_copper`, 2 `silk_edge_clearance` on H1/H2) move to the first clear spot beside their part. C15 and C20 had no clear spot, so they are hidden on silk only; they stay on the fab layer and in the position file.

**DRC result.** 0 errors, 0 unconnected items, 0 schematic-parity issues (`kicad-cli pcb drc --schematic-parity`). Two warnings remain, both accepted:

| Warning | Why it is accepted |
|---|---|
| `silk_edge_clearance`: U1 F.Silkscreen polygon clipped by the board edge | The module outline continues onto the antenna that overhangs the top edge on purpose (see Placement). The fab clips silk at the board edge. Nothing is lost that matters. |
| `lib_footprint_mismatch`: U1 differs from `RF_Module:ESP32-WROOM-32E` | The thermal vias were opened to 0.3 mm (above). The warning was already there after phase 3, before that change, so there is at least one more small difference in the board copy (I didn't track it down). Pads and pinout are what the parity check and `check_layout.py` verify. |

**Open issue for a human reviewer.** About 35 mm of VM track is narrower than 0.5 mm, paralleled by the F.Cu VM pour where it fits. At an estimated 2-3 A per driver at stall, a hand reviewer should check the VM path from C1/NT1 into each TB6612 before anything is built. Hand-thickening those few runs in KiCad's GUI would take a few minutes.

**Fab outputs** (`bash hardware/export_fab.sh`, everything in `hardware/out/`):

- `gerbers/`: Cu, mask, paste, silk and Edge.Cuts Gerbers, Excellon drill files (PTH and NPTH), and drill maps.
- `bom.csv`: grouped by value and footprint; holes and net ties removed.
- `rover-pos.csv`: the position file.
- `rover-schematic.pdf`.
- `rover-pcb-top.svg` and `rover-pcb-bottom.svg`: board renders.
- `mount_holes.json`: board 80 x 60 x 1.6 mm. Origin at the board's lower-left corner, +x right, +y up. Four M3 holes (3.2 mm drill) at (4, 4), (76, 4), (4, 56) and (76, 56). Phase 5 places the chassis standoffs from this file. `hardware/mount_holes.py` regenerates it from the board and asserts there are 4 holes inside the outline.

**Nothing has been ordered or quoted. A human must review the Gerbers (for example in KiCad's Gerber viewer or a fab's online viewer) before anything is ordered.**

### Checks

```sh
bash hardware/check_erc.sh        # kicad-cli sch erc --severity-all --exit-code-violations
python3 hardware/check_layout.py  # outline 80x60, 4 M3 holes 4 mm from corners, every footprint inside, no courtyard
                                  # overlaps (kicad-cli DRC), net classes, pins.h vs netlist (+ far-end pins), divider ratio
python3 hardware/place.py         # re-apply the placement table (idempotent; then re-route)
python3 hardware/autoroute.py     # Freerouting, ~2.5 min; then:
python3 hardware/post_route_fixes.py
bash hardware/check_drc.sh        # ERC + DRC with schematic parity: 0 errors / 0 unconnected / 0 parity
bash hardware/export_fab.sh       # Gerbers, drill, BOM, pos, PDF, SVGs, mount_holes.json
```

`check_layout.py` was tested against a broken pins.h (SONAR_L_TRIG moved to GPIO19) and failed with two messages, as it should.

## Mechanical

A parametric chassis built in Onshape entirely through the REST API. Details, the full parameter table and sources are in [mechanical/README.md](mechanical/README.md). Render: [mechanical/chassis-iso.png](mechanical/chassis-iso.png). Onshape document: https://cad.onshape.com/documents/811b6ce9d2d7bb8eeae0d3f5/w/180f2dcb37aaf1f55b780c7f/e/cb30a81581763758e3f047f7 (private to the owner's account).

- **Frame:** X forward, Y left, Z up (same as `control_step.h`). Origin at the deck centre, Z = 0 on the deck underside, mm.
- **Layout:** a 200 x 104 x 4 mm deck. Four TT motors hang under it on 3 mm mount plates, cans facing inward, with wheelbase = track = 130 mm. The 2x18650 holder hangs under the rear deck in a walled bay with strap slots. The PCB sits on four 6 mm M3 standoffs on the rear deck, antenna forward. The MPU-6050 pad is at the chassis centre. Three HC-SR04 brackets at -30/0/+30° put the transducer axes at Z = 40 mm, above the wheels. Wiring slots let the motor and battery leads up through the deck.
- **Standoffs come from `hardware/out/mount_holes.json`.** The KiCad frame is rotated -90° (no mirror) onto the chassis. They are built at (-34, ±36) and (-86, ±36), matching the transformed KiCad holes to 0.000 mm.
- **Overall** 214 x 148 mm, 99.7 mm tall, 17.7 mm ground clearance.

| Clearance (measured in Onshape) | Min (mm) |
|---|---|
| Wheel to deck | 4.00 |
| Wheel to battery bay | 33.00 |
| PCB envelope to sonar brackets | 70.74 |
| PCB envelope to battery bay | 10.00 |
| ±15° x 0.3 m beam cone to wheels | 13.33 |
| ±15° x 0.3 m beam cone to chassis and other parts | 5.92 |
| Every one of 351 solid pairs not designed to touch | 3.00 |

Required minimum: 2 mm. The beam cones are built from each transducer face as measured, inside the measurement call only.

## How to run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
ctest --test-dir build --output-on-failure                   # unit tests, map hashes, record/replay, check_bench self-test,
                                                             # same-source check, firmware-format log replay

./build/rover_sim --map sim/maps/map01.json --seed 1                         # one run, prints a summary line
./build/rover_sim --map sim/maps/map01.json --seed 1 --record /tmp/rec.csv   # also record every control step
./build/rover_sim --replay /tmp/rec.csv                                      # re-run controlStep on the inputs; exit 1 unless bit-identical
./build/rover_sim --map sim/maps/map06.json --seed 2 --traj /tmp/pose.csv    # true pose per tick, for plotting

./build/rover_sim --bench --assert --json results/bench.json   # 10 maps x 20 seeds; exit 1 if a threshold fails
python3 scripts/check_bench.py results/bench.json              # independent re-check of the JSON
python3 scripts/bench_table.py results/bench.json --readme README.md   # refresh the Results table

~/.local/bin/pio run -e esp32dev                               # compile the firmware (never upload)
```

A serial capture from the rover (921600 baud) can be replayed directly: `./build/rover_sim --replay capture.txt`.

Phase 2 check (what the pipeline runs; includes phase 1):

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build --output-on-failure && pio run -e esp32dev && ./build/rover_sim --bench --assert --json results/bench.json && python3 scripts/check_bench.py results/bench.json
```

Phase 3 check (hardware):

```sh
kicad-cli sch erc --severity-all --exit-code-violations -o /tmp/rover_erc.rpt hardware/kicad/rover.kicad_sch && python3 hardware/check_layout.py
```

Phase 4 check (routing and fab outputs):

```sh
kicad-cli sch erc --severity-all --exit-code-violations -o /tmp/rover_erc.rpt hardware/kicad/rover.kicad_sch && kicad-cli pcb drc --schematic-parity --severity-error --format json -o /tmp/rover_drc.json hardware/kicad/rover.kicad_pcb && python3 -c "import json,glob;d=json.load(open('/tmp/rover_drc.json'));assert not d.get('violations') and not d.get('unconnected_items') and not d.get('schematic_parity'),'DRC';assert glob.glob('hardware/out/gerbers/*.gbr') or glob.glob('hardware/out/gerbers/*.g*'),'gerbers';assert glob.glob('hardware/out/gerbers/*.drl'),'drill';h=json.load(open('hardware/out/mount_holes.json'));assert len(h['holes'])==4,'holes'"
```

Phase 5 check (mechanical; offline, validates the committed live report):

```sh
python3 -m pytest -q mechanical/tests && python3 mechanical/check_fit.py
```

Rebuild and re-measure in Onshape (needs `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` in the environment): `python3 mechanical/onshape/chassis.py && python3 mechanical/check_fit.py --live`.

If you edit a map on purpose, refresh the hashes: `cd sim/maps && sha256sum map*.json > MANIFEST.sha256`.

## Simulated vs built

"Built" here means a file this repo produces and checks, not a physical rover.

| Item | State |
|---|---|
| Control step (`core/`) | written and unit-tested on the desktop |
| Simulator, maps, record/replay, benchmark | written and tested; `results/bench.json` committed |
| All performance numbers above | **simulated only** |
| ESP32 firmware | compiles for `esp32dev` with PlatformIO; never flashed, never run on a board |
| KiCad schematic | ERC 0 errors / 0 warnings; every ESP32 pin net checked against `pins.h` |
| KiCad PCB | routed by Freerouting; DRC 0 errors / 0 unconnected / 0 parity; Gerbers, drill, BOM exported. Never sent to a fab; Gerbers need human review |
| Onshape chassis | live Part Studio regenerates with every feature OK; fit/clearance report measured in Onshape and committed. Never printed; motor-end, can-pitch, holder and insert dimensions marked as estimates need measuring |
| Physical rover | not built, never flashed, never bench-tested |
