# Rover v2 plan: one real part per bus, a measured loop rate, an FPGA sonar timer, a measured noise fix

Date: 2026-12-15. Builds on v1 (`41ba332`). Same rules as v1: every phase ends in a check command, nothing is flashed, ordered or quoted, and every number in the README is labelled simulated, QEMU-measured or host-measured. Owner: Krishaan, who has to defend each choice in an interview.

## Goal, in one paragraph

v1 has one bus part (MPU-6050 on I2C) and does sonar echo timing with ESP32 GPIO interrupts. v2 adds:

1. **A real part on each bus.** I2C keeps the MPU-6050. SPI gets a microSD logger and the FPGA. UART gets a TF-Luna lidar.
2. **A stated loop rate with a measured check.** The loop runs at 50 Hz, checked from per-tick timestamps the firmware logs.
3. **An iCE40UP5K FPGA doing the sonar echo timing**, with a testbench and an open-toolchain build.
4. **One power/sensor noise fix**, with before/after ripple in mV from ngspice and before/after bad-sonar-read counts from the simulator. Both are reproducible by a check command.

Each part has to do a job. The lidar feeds the controller. The SD card stores replayable records. The FPGA frees six ESP32 pins and removes the interrupt jitter.

## What was checked on this machine before planning

| Item | State |
|---|---|
| kicad-cli, pio, cmake, python3 | installed (v1 uses them) |
| KiCad libs | `FPGA_Lattice:ICE40UP5K-SG48ITR` symbol, `QFN-48-1EP_7x7mm_P0.5mm_EP3.5x3.5mm` footprint, `microSD_HC_Hirose_DM3AT-SF-PEJM5` footprint, `TLV76750DRVx` (5 V LDO) symbol: all present |
| yosys, nextpnr-ice40, icepack, iverilog, verilator | **missing**. Install the YosysHQ `oss-cad-suite` tarball into `~/tools` |
| ngspice | **missing**. `sudo apt install ngspice` (sudo works without a password) |
| Espressif QEMU (`qemu-system-xtensa -M esp32`) | **missing**. Install the Espressif release tarball into `~/tools` |
| Free ESP32 pins in v1 `pins.h` | only GPIO5 and GPIO19. This limits the whole design, see Pin plan |

## Pin plan (checked against `core/include/rover/pins.h`)

v1 uses 18 GPIOs. Only 5 and 19 are spare. A microSD card, a lidar and an FPGA do not fit in 2 pins. **Moving the three sonars onto the FPGA frees six pins** (trig 16/17/18, echo 34/35/36). That is the main reason the FPGA earns its place, before counting the timing gain.

| Signal | GPIO | Peripheral | Why this pin |
|---|---|---|---|
| FPGA_SCK | 16 | SPI2 (HSPI) via GPIO matrix | freed trig pin, output-capable |
| FPGA_CS | 19 | SPI2 | was spare. The falling edge doubles as the per-tick sync strobe (see FPGA) |
| FPGA_MISO | 36 | SPI2 | input-only is fine for MISO. GPIO36 has the ESP32 errata glitch (short pull-down when ADC1 powers up). The control task does the FPGA read and then the VBAT ADC read one after the other, so they never overlap. The frame also carries a CRC-8. Phase 0 checks the errata wording |
| SD_SCK | 18 | SPI3 (VSPI), IOMUX-native pin | freed trig pin |
| SD_MOSI | 17 | SPI3 via GPIO matrix | freed trig pin |
| SD_CS | 5 | SPI3, IOMUX-native CS0 | GPIO5 is a strapping pin that must be high at boot. An idle-high CS with a 10 k pull-up meets that |
| SD_MISO | 35 | SPI3 via matrix, 10 k pull-up | input-only. 34-39 have no internal pull-ups, and SD wants a MISO pull-up anyway |
| LIDAR_RX | 34 | UART2 RX via matrix | input-only, receive-only |
| (LIDAR TX) | none | | no output pin is left. The TF-Luna's factory default (115200 baud, 100 Hz frames) is what we want. Strapping pins 0/2/12/15 are out because the lidar's RX pull-up could change boot mode |

**Two SPI hosts, not one shared bus.** On a shared bus, the SD driver can hold the bus while it polls card-busy for tens of ms. The 20 ms control loop would then block behind its own logger. With separate hosts, the control task owns SPI2 (FPGA) and the logger task owns SPI3 (SD), so neither ever waits on the other. The cost is zero spare GPIOs and no lidar TX. I'd take that trade and would say so in an interview.

Pins after v2: all 16 output-capable non-strapping pins used, plus 34/35/36/39. **No spare.** The README states this.

The netlist check reuses `hardware/check_layout.py`. Its pins.h → net table gets the 8 new rows. A new `fpga/check_pcf.py` checks that every FPGA pin in `fpga/rover.pcf` lands on the net the KiCad netlist says.

## Loop rates (stated, then measured)

| Loop | Rate | Where |
|---|---|---|
| Control (`controlStep`) | **50 Hz** (20 ms), `vTaskDelayUntil` | firmware core 1, sim controller |
| Sonar ping | one per tick, round-robin L/F/R, so 16.7 Hz per sensor | FPGA, synced to FPGA_CS |
| Lidar frames | 100 Hz, newest frame per tick used | UART2 ISR → latest-value buffer |
| Gyro | 50 Hz read, 1 kHz internal sample + DLPF | MPU-6050 |
| SD logging | 50 rows/s, `fsync` every 1 s | logger task, core 0, ring buffer |
| Sim physics | 1 kHz | `sim/world.cpp` |

**Timing budget (analytic, to be checked):** I2C gyro read 6 B at 400 kHz ≈ 0.2 ms. FPGA frame 10 B at 4 MHz ≈ 20 µs. `controlStep` well under 0.1 ms. UART is ISR-driven. Body target: ≤ 2 ms = 10 % of the period.

## FPGA: what it does

iCE40UP5K-SG48, with a 12 MHz MEMS oscillator (±50 ppm) and a W25Q32 config flash plus a programming header. The repo never programs the flash; the bitstream is only a build artifact. A 1.2 V LDO from 3V3 powers the core.

- **Why an external oscillator:** the UP5K's internal HFOSC is specified to about ±10 %, which would mean about ±10 % range error. 50 ppm is negligible. Phase 0 checks both figures against the datasheet.
- **Why the UP5K:** the open toolchain (icestorm/nextpnr) is mature for it, the QFN-48 footprint is in the KiCad libs, and 5280 LUTs is far more than the roughly 300 this needs.

**Job:** on each FPGA_CS falling edge, the FPGA:
1. latches the last results into the SPI shift register;
2. fires the next sonar's 10 µs trigger (round-robin);
3. times its echo in 1 µs counts (16 bit, timeout at 30 ms, so range = 0xFFFF plus a status bit);
4. rejects echo pulses shorter than 100 µs as glitches. That is below the HC-SR04's 2 cm minimum (117 µs).

Frame: 3 × {16-bit echo_us, 8-bit seq} + CRC-8 (poly 0x07) = 10 bytes. `range_fresh[i]` = seq changed.

Using CS as the tick strobe keeps the exact v1 timing: ping on tick k, read on tick k+1. **The simulator's sensor timing and the v1 latency analysis stay valid unchanged.** That is why I chose it over a free-running FPGA schedule.

Testbench (iverilog): a behavioural HC-SR04 model. It covers:
- a range sweep from 0.02 to 4 m (within ±1 count);
- timeout;
- glitch rejection;
- an echo that never falls;
- round-robin order;
- SPI readback with CRC.

The CRC test vectors live in one file (`fpga/tb/crc_vectors.txt`) that both the testbench and a C++ ctest read. That ties the RTL and the ESP32 decoder together.

## Noise fix: method, decided before seeing numbers

**Suspected mechanism (physical, citable):** motor PWM is 20 kHz. At a duty other than 50 %, a square wave has even harmonics, so the **2nd harmonic sits at 40 kHz, exactly the HC-SR04 receiver's carrier**. In v1 the sonars run from the shared 3V3 rail. Ripple at 40 kHz on the sonar supply is the path for false early echoes.

**Model** (`power/rail.cir`, ngspice): values taken from `hardware/out/bom.csv`:
- 2S battery with ESR and lead inductance;
- Q1 as R_on;
- C1 with ESR;
- both TB6612 bridges as switches into motor R-L-back-EMF loads at 20 kHz, with duty swept over 30/60/90 % plus a start-up inrush case;
- VM caps with DC-bias derating;
- a switch-level AP63203 buck (1.1 MHz, L1, C5/C6) with a behavioural voltage-mode loop. No vendor ngspice model exists, and the README says so;
- ESP32 and sensor loads;
- GND_MOT–GND star impedance.

Every assumed value (ESR, lead L, motor R/L) gets one line in a table with its source or "assumed".

**Metrics** at the sonar VCC pin, steady-state window after settling, worst case over the duty sweep:
- Vpp in mV;
- the 40 kHz component in mV (`.four 20k`, 2nd harmonic).

Output: `results/ripple.json`.

**Fix candidate (smallest first):** an RC filter feeding a separate `3V3_SNS` rail for the three sonar headers. Starting values are 4.7 Ω + 100 µF (corner ≈ 340 Hz, about 35 dB at 40 kHz). The check confirms the DC drop at sonar current keeps the HC-SR04P above its 3.0 V minimum.
- **Why not a ferrite bead:** at 40 kHz a bead is a few mΩ and does nothing. This is a likely interview question.
- **Considered, not done:** moving PWM to 25 kHz (2nd harmonic at 50 kHz, out of band). It costs nothing on the BOM, but it leaves ripple unchanged, so it would not be the "ripple fix" asked for. The README lists it as the next option.

**Decision rule:**
- If the "before" 40 kHz component is already negligible, the README reports that honestly and the fix is shown as unnecessary. No numbers get tuned to tell a story.
- Target: at least 20 dB reduction of the 40 kHz component at the sonar pin.

**Sensor coupling into the sim (an assumption, labelled as one):** per-read false-echo probability p = min(p_max, a · max(0, V40 − V0)), where V40 is the 40 kHz component read from `results/ripple.json`. A false echo reports a uniform early range. No datasheet gives a and V0, so the results table repeats the count at a/4 and 4a. The claim is "the fix reduces bad reads across a 16× range of coupling". It is not "the rover will see exactly N bad reads".

**Bad read** = a sonar value reaching `controlStep` with |reported − true| > 0.10 m. Dropouts count. Counted over the fixed bench (10 maps × 20 seeds). The table separates the v1 baseline dropout rate (2 %, unaffected by the fix) from the ripple-caused count, and also shows success rate and collisions before and after.

## Phases

Costs are my estimate of agent spend and wall-clock time. They are guesses. No part prices anywhere.

### Phase 0: engines and datasheet facts (~$5, 1 h)
Install oss-cad-suite, ngspice and Espressif QEMU, then record their versions. Write `docs/facts.md`: one row per number the design uses, each with its source:
- TF-Luna supply range, current and UART defaults;
- UP5K VPP_2V5 / VCCPLL handling and HFOSC tolerance;
- HC-SR04P minimum Vcc and current;
- the TLV76750 dropout;
- the GPIO36 errata wording.

**Check:** `bash scripts/check_tools.sh` (fails if any engine is missing, prints versions).

### Phase 1: pins and schematic (~$15, 3 h)
1. Update `pins.h` to v2 per the Pin plan.
2. Add to the schematic: iCE40UP5K + flash + 12 MHz oscillator + 1.2 V LDO + decoupling; microSD socket + pull-ups; TF-Luna 4-pin header + TLV76750 5 V LDO from VBAT. TF-Luna runs on 5 V and the board has no 5 V rail.
3. Move the sonar headers to FPGA I/O.

`check_layout.py` gets a `--netlist-only` mode, so pins can be checked before the board is re-placed.

**Check:** `bash hardware/check_erc.sh && python3 hardware/check_layout.py --netlist-only` (ERC 0, every pins.h constant on its net).

### Phase 2: FPGA RTL, testbench, bitstream (~$15, 3 h)
Files: `fpga/rtl/{top,sonar_timer,spi_frame,crc8}.v`, `fpga/tb/`, `fpga/rover.pcf`, `fpga/Makefile`.

**Check:** `make -C fpga check`, which asserts:
- the iverilog testbench passes;
- the yosys `synth_ice40` → `nextpnr-ice40 --up5k --package sg48` → `icepack` build succeeds;
- nextpnr Fmax ≥ 24 MHz (2× the clock);
- LUTs ≤ 1000;
- `check_pcf.py` matches the KiCad netlist.

### Phase 3: firmware HALs, lidar in the controller and sim, SD logger (~$20, 4 h)
- `hal_fpga.cpp` replaces `hal_sonar.cpp`. The interrupt code goes away.
- `hal_lidar.cpp`: UART2 ISR, frame checksum, bad-frame counter.
- `hal_sdlog.cpp`: core-0 task, ring buffer, dropped-row counter. The row formatter moves into `core/` so SD rows and sim records come from one function, and an SD file replays in `rover_sim --replay`.
- `RoverInputs` gets `lidar_m`, `lidar_fresh`. `controlStep` uses min(sonar front, lidar) when the lidar is fresh and valid.
- The sim gets a lidar model: narrow beam, 100 Hz, noise and minimum range from `docs/facts.md`.
- Record format bumps to v2. Re-bench, and report v1 vs v2 success and front reaction time. I expect the median to fall toward the 20 ms tick floor; the bench will say.

**Check:** `bash scripts/check.sh` steps `build ctest replay firmware bench`, plus the new ctests: CRC vectors, lidar frame parser, an SD-row replay round trip.

### Phase 4: measured loop timing (~$15, 4 h, time-boxed)
- The firmware logs `gap_us` and `body_us` every tick as two extra record columns. The sim writes 0 there and replay ignores them.
- A `pio` env `esp32qemu` builds the real firmware with HAL fakes. QEMU emulates no MPU/FPGA/lidar, so the fakes busy-wait the Phase-3 analytic bus times. The SD task runs and writes to a RAM sink, so its core-0 load is present.
- Run under `qemu-system-xtensa -M esp32 -icount` (deterministic virtual time) for 3000+ ticks.
- `scripts/check_timing.py` asserts: mean rate 50.0 ± 0.1 Hz; p99 gap ≤ 20.5 ms; max gap < 25 ms (the existing overrun trip); max body ≤ 2 ms.
- Separately, host-measured `controlStep` p50/p99 µs (`rover_sim --timing`).

**Honest label:** QEMU timing is not silicon timing. It does prove the scheduling, that nothing blocks the loop, and the instruction budget. The same `check_timing.py` runs unchanged on a real serial or SD log once a board exists.

**Fallback if QEMU won't boot the Arduino image within half a day:** ship host timing plus the script, and the README states the firmware timing check is still unrun.

**Check:** `bash scripts/check_timing.sh`.

### Phase 5: noise fix (~$15, 4 h)
1. Build `power/rail.cir` with `before` and `after` variants.
2. Add `rover_sim --bench --ripple results/ripple.json --variant before|after --coupling {0.25,1,4}` → `results/noise.json`.
3. Add the RC filter and `3V3_SNS` to the schematic, then re-run ERC.

**Check:** `make -C power check && python3 scripts/check_noise.py`, which asserts:
- ngspice reproduces the committed `ripple.json` within 2 %;
- the 40 kHz component drops ≥ 20 dB;
- sonar VCC DC ≥ 3.0 V;
- a fresh seeded bench equals the committed `noise.json` exactly;
- `after` bad reads < `before` at all three coupling values.

### Phase 6: board, Gerbers, chassis refit (~$20, 5 h)
1. Re-place on the 80 × 60 mm board if it fits. If not, go to 90 × 60 mm, which moves the mount holes.
2. Keep the logic/motor split and the star point. Put the FPGA and SD on the logic half, and the `3V3_SNS` filter next to the sonar headers.
3. Run Freerouting to DRC 0 errors and 0 unconnected, then export Gerbers.
4. `mount_holes.json` feeds the Onshape chassis. Add one TF-Luna bracket and a clearance check for the SD card slot.

**Check:** the existing `scripts/check.sh` steps `erc layout drc fab mechanical`.

### Phase 7: README and full check (~$5, 1 h)
Write new README sections: Buses and pin budget; Loop rates with the timing table; FPGA; Noise with before/after tables and coupling sensitivity. Update the Simulated-vs-built table: FPGA is simulated plus a bitstream; timing is QEMU- plus host-measured; ripple comes from ngspice; bad reads come from the model.

**Check:** `bash scripts/check.sh` all PASS (new steps `fpga timing noise` added) and `python3 scripts/check_readme.py`.

**Total estimate:** about $110 of agent spend and 25 h of work. The biggest risks are Phase 4 (QEMU plus Arduino) and Phase 6 (fitting the board).

## Out of scope (deliberately)

- Wheel encoders: v1 motors have none, so the FPGA's encoder job would have no input.
- GPS: useless in a 4 m indoor arena.
- ESP32-configured FPGA: needs two more pins we don't have.
- Wi-Fi telemetry.
- 4-layer board.
- PWM-frequency retune: listed as the next noise option.
- A software outlier filter on sonar: it would blur the before/after attribution of the hardware fix.

## Risks

- **No spare GPIO.** Any future addition means a port expander or dropping a feature.
- **The false-echo coupling constants are assumed.** The sensitivity sweep is the defence, and the README must not present those counts as predictions.
- **The switch-level buck model is not the vendor's.** Absolute ripple mV are approximate. The before/after ratio is the robust number.
- **Board growth past 80 × 60** forces a chassis refit, which is already in Phase 6.
