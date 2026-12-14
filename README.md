# autonomous-rover

## Overview

A 4-wheel skid-steer ESP32 rover that drives along a straight reference line (y = 0) toward a goal line at x = 3.5 m, steers around obstacles seen by three ultrasonic sensors, then returns to the line. The arena is 4.0 x 1.6 m with walls; a run must finish within 30 s without touching anything.

The controller is one portable C++17 function, `controlStep()` in `core/`. The desktop simulator in `sim/` calls that exact file in closed loop with noisy motor, chassis and sensor models. The ESP32 firmware in `firmware/` compiles the same file with PlatformIO. Firmware is only ever compiled, never flashed.

Status: phases 1-2 are done: control core, simulator, record/replay, unit tests, ESP32 firmware (compiles for `esp32dev`) and the 10-map x 20-seed benchmark. The KiCad board and Onshape chassis are later phases (see `PLAN.md`).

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
Generated by `scripts/bench_table.py` from `results/bench.json` (commit `c8bfed7`, uncommitted changes, params `9afce0b3`, seeds 1-20).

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

If you edit a map on purpose, refresh the hashes: `cd sim/maps && sha256sum map*.json > MANIFEST.sha256`.

## Simulated vs built

"Built" here means a file this repo produces and checks, not a physical rover.

| Item | State |
|---|---|
| Control step (`core/`) | written and unit-tested on the desktop |
| Simulator, maps, record/replay, benchmark | written and tested; `results/bench.json` committed |
| All performance numbers above | **simulated only** |
| ESP32 firmware | compiles for `esp32dev` with PlatformIO; never flashed, never run on a board |
| KiCad board, Gerbers | not started (phases 3-4) |
| Onshape chassis | not started (phase 5) |
| Physical rover | not built, never flashed, never bench-tested |
