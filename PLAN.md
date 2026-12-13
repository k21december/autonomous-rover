# Autonomous rover plan: ESP32 4WD, shared control step, simulator, KiCad board, Onshape chassis

Date: 2026-12-13. Repo starts empty (`master`, no commits). Built the same way as `../autonomous-drone`: one portable control function shared by firmware and simulator, KiCad checked with kicad-cli and autorouted with Freerouting, an Onshape part built through the REST API, and a check command for every phase. Owner: Krishaan, who has to defend every choice in an interview. Nothing gets flashed, ordered or quoted.

**What the rover does:** a 4-wheel skid-steer ESP32 rover drives along a straight reference line toward a goal line, uses three HC-SR04 ultrasonic sensors to steer around obstacles, then returns to the line. In the simulator it must reach the goal line at x = L = 3.5 m in a 4.0 m x 1.6 m walled arena within 30 s without touching anything.

**"Simulated" vs "built" (the README's required section):** "built" means a file this repo produces and checks: compiled firmware binary, ERC/DRC-clean KiCad board and Gerbers, a live Onshape part. It does not mean a physical rover. No hardware is assembled, flashed or bench-tested, so every performance number is simulated.

## What was checked on this machine before planning

| Item | State |
|---|---|
| kicad-cli | 9.0.2, plus `pcbnew` Python module 9.0.2 (needed for the DSN export/SES import) |
| Java | OpenJDK 25. Freerouting 2.6.0 jar already exists at `../autonomous-drone/hardware/tools/freerouting-2.6.0.jar` (copy it; download only if missing) |
| pio, cmake, g++, python3 | installed |
| Onshape keys | `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` are injected into the environment from Vault. No `vault` CLI. Keys are read from env and never written to disk |
| gh | logged in. No push is planned |
| codex, opencode | installed |
| Chromium | not installed. No phase has a UI, so no screenshot check is needed |
| git identity | not set in this repo. Phase 1 sets it locally to the same identity the drone repo uses (`Krishaan`, GitHub noreply email) |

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

### Key design decisions (each one is an interview answer)

| Decision | Choice | Why |
|---|---|---|
| Shared entry point | `MotorCommands controlStep(const RoverInputs&, RoverState&, const RoverParams&)` | Same file compiled into firmware and sim, so the sim tests the real code. Pure function plus explicit state makes record/replay exact |
| Drive layout | 4 TT gear motors, skid steer, left pair and right pair commanded together on 4 driver channels | Differential drive with 4 wheels. Separate channels keep per-motor current inside driver limits |
| Motor driver | 2x TB6612FNG (2 channels each) | MOSFET bridge, ~0.5 V drop versus ~2 V for an L298N, 1.2 A continuous / 3.2 A peak, 3.3 V logic. Stall current is the main risk (see Risks) |
| PWM | ESP32 LEDC, 20 kHz, 10-bit | Above hearing, within TB6612 100 kHz max |
| Battery and rails | 2S Li-ion 7.4 V nominal. Motor rail VM straight from battery after reverse-polarity P-MOSFET. Logic 3.3 V from a buck (AP63203 class). Single-point ground join near the battery connector | Separate rails keep motor noise and brown-outs off the ESP32. Buck instead of LDO because 7.4 V to 3.3 V at ~300 mA would burn ~1.2 W in an LDO |
| Decoupling | VM: 470 uF bulk + 10 uF + 100 nF per TB6612 VM pin. 3.3 V: buck output caps, 10 uF + 100 nF at the ESP32, 100 nF per TB6612 VCC and per header | Bulk cap absorbs motor current steps. Small caps handle high-frequency edges close to each pin |
| Motor overvoltage | `max_duty` 0.70 and duty scaled by `v_nominal / vbat` | TT motors are rated 3-6 V. 0.70 x 8.4 V is about 5.9 V |
| Sensors | 3x HC-SR04P (3.3 V-capable) at -30, 0, +30 deg, fired round-robin one per 20 ms tick (each sensor every 60 ms) | 3.3 V variant means no level shifter on echo. Staggering avoids cross-talk and respects the 60 ms cycle |
| Heading | MPU-6050 gyro Z on an I2C header, integrated in `controlStep` | No encoders on TT motors, and motor gain mismatch makes open-loop driving curve. A gyro is the cheapest fix |
| Control | Heading hold to the reference line, speed scaled by front distance, avoidance state machine with hysteresis (CRUISE, AVOID_L/R, BACKUP), then return to the line using dead-reckoned lateral offset | Simple, explainable, deterministic. Hysteresis stops left/right dithering |
| Task in sim | Start at x=0 on reference line y=0, reach the goal line x = L = 3.5 m inside a 4.0 x 1.6 m arena within 30 s, no collision | Gives clear success, path error (lateral deviation from y=0) and reaction time |
| Metrics | success rate over 10 fixed maps x 20 fixed seeds. Path error: RMS true lateral offset on the obstacle-free map plus mean over all maps. Reaction time: from the first physics step where true range to an obstacle in a sensor cone drops below `d_trigger` = 0.40 m (about 0.8 s of travel at 0.5 m/s cruise), to the first control output that turns or slows | Defined in code and README so the numbers mean something |
| Pins | `pins.h` is the single source. Avoid strapping pins (0, 2, 12, 15), echoes on input-only pins 34/35/36, vbat on ADC1 (39) because ADC2 is unusable with Wi-Fi, I2C on 21/22 | Checked against the KiCad netlist in phase 3 |
| Routing | Net classes first (Power: VM/VBAT/GND 1.0 mm, 3V3 0.5 mm, signal 0.25 mm), then Freerouting headless, then fix leftover DRC | Lesson from the drone: hand-routing by LLM cost ~$17 and failed |
| Chassis | Python script driving the Onshape REST API with named variables (wheelbase, track, deck size, clearances). Standoff positions read from `hardware/out/mount_holes.json` | Parametric and reproducible. The board and chassis cannot drift apart |

## Phases and engine choice

**How phases run.** A local pipeline script (state in `.build/pipeline.json`) reads `plan.json` and runs the phases in order. For each phase it starts the chosen engine headless in this folder with the phase `prompt`, waits for it to exit, then runs the phase `check` command itself. Exit 0 marks the phase done and moves on. A non-zero exit stops the pipeline at that phase: nothing later runs, the check output is kept, and a human (Krishaan) decides whether to re-run the phase, fix by hand or change the plan. The engine never grades its own work.

**Engines** are the coding agents the pipeline can hand a phase to:
- **claude**: Claude Code CLI (this agent). Has the kicad-sch/kicad-pcb MCP tools.
- **codex**: OpenAI Codex CLI, installed here.
- **free**: a no-cost model run through the same pipeline. Costs nothing but errored on all 3 earlier runs.
- **lovable**: a hosted web-app builder. It does not edit a local repo headless and its output cannot be tested here; scored only for completeness.

**Plan credit** is Krishaan's existing prepaid Claude Code plan. Claude phases are billed against it, about $0.75 to $4.61 per phase in the pipeline's cost log for the drone, so it is not free and it is finite. That is why claude gets b=2 and not 5, and why "if plan credit gets tight" is the fallback trigger below.

**The lessons** are the drone project's build notes in `../autonomous-drone/BUILDLOG.md`: LLM hand-routing of the drone PCB cost about $17 and failed, Freerouting then did it for $2.65, and board edits made outside the KiCad MCP tools (direct pcbnew/file edits) were listed as deviations to avoid.

Rubric per engine: (a) capability fit, (b) cost to Krishaan, (c) runs unattended here, (d) output testable here. Each criterion is scored 1 (poor) to 5 (best). Total = 2a + b + c + d, so the maximum is 25. Capability counts double because a cheap engine that cannot do the job costs a re-run.

Fixed scores for all phases: claude b=2 (plan credit), c=5, d=5. codex b=2 (plan cost unclear, so not treated as free), c=4 (installed, no track record here), d=5. free b=5, c=2 (errored on 3 of 3 earlier runs, two `UnknownError`s before any code), d=5. lovable b=3, c=1, d=1, a=1 everywhere (no embedded, scripts, KiCad or CAD), total 7 in every phase.

| # | Phase | claude a / total | codex a / total | free a / total | lovable total | Pick | Reason |
|---|---|---|---|---|---|---|---|
| 1 | Portable control core + closed-loop sim + record/replay | 5 / **22** | 4 / 19 | 2 / 16 | 7 | claude | Multi-file C++ with physics, noise models and a deterministic replay contract: long reasoning |
| 2 | ESP32 firmware HAL + PlatformIO build + benchmark results | 5 / **22** | 4 / 19 | 3 / 18 | 7 | claude | Needs ESP32 LEDC/ISR knowledge plus tuning the controller until bench thresholds pass |
| 3 | KiCad schematic, ERC 0, PCB outline, placement, net classes | 5 / **22** | 3 / 17 | 1 / 14 | 7 | claude | Only claude has the kicad-sch/kicad-pcb MCP tools, and the drone BUILDLOG lists edits made outside those tools as deviations |
| 4 | Freerouting autoroute, DRC 0 / 0 unconnected, Gerbers, hole export | 5 / **22** | 4 / 19 | 2 / 16 | 7 | claude | Did the same job on the drone board for $2.65; DRC fix-ups need judgement |
| 5 | Onshape parametric chassis + fit/clearance check | 5 / **22** | 4 / 19 | 2 / 16 | 7 | claude | REST + FeatureScript is niche; claude has already built the drone frame this way |
| 6 | README, results tables, top-level check | 4 / **20** | 4 / 19 | 3 / 18 | 7 | claude | Routine, but has to reconcile numbers across JSON reports; free's reliability score loses it |

Claude wins every phase on the rubric. No ties to break. If plan credit gets tight, phase 6 is the cheapest to hand to codex (1 point behind).

Phase checks (each is run by the pipeline from the project folder after the engine exits; full commands in `plan.json`):

| # | Check |
|---|---|
| 1 | cmake build + `ctest` + record a run and replay it bit-identically |
| 2 | phase-1 checks + `pio run -e esp32dev` + `rover_sim --bench --assert` + `scripts/check_bench.py`. Pass needs, over 10 maps x 20 seeds: overall success >= 85 %, map00 success 100 %, map00 RMS lateral error <= 0.10 m, median reaction time <= 150 ms |
| 3 | `kicad-cli sch erc --severity-all --exit-code-violations` + `hardware/check_layout.py` (outline, holes, net classes, pins.h vs netlist) |
| 4 | ERC 0 + DRC JSON with 0 violations and 0 unconnected (with schematic parity) + Gerber/drill/mount_holes.json present |
| 5 | `pytest mechanical/tests` + `mechanical/check_fit.py` validating the live-run report against `mount_holes.json` and clearance minimums |
| 6 | `bash scripts/check.sh` (all of the above) + `scripts/check_readme.py` (tables match JSON) |

## Risks

- **TT motor stall current** (about 1-1.5 A at 6 V) is near the TB6612 1.2 A continuous rating. Mitigated by the duty cap and one motor per channel. Documented as unverified until a motor is measured.
- **Sim optimism.** No encoders, a simplified skid-steer model and ideal-ish sonar cones. README must state which numbers are simulated and that nothing was built or bench-tested.
- **Bench thresholds** (success >= 85 %, median reaction <= 150 ms, clear-map RMS lateral error <= 0.10 m) are targets chosen before tuning. If the controller cannot meet them honestly, the phase should report that and not loosen the maps.
- **Gaming the checks.** An engine could write a check script that always passes. Checks call kicad-cli, ctest and pio directly where possible, and `check_bench.py` verifies the map file hashes listed in `sim/maps/MANIFEST.sha256`.
- **Freerouting on Java 25.** It worked for the drone with 2.6.0. If headless mode fails, install a Temurin 21 JRE in `~/tools`.
- **Onshape API** availability and rate limits. The check is offline against the saved report, so a network outage after the run does not fail the phase, but the report must carry the document/element IDs and a hash of `mount_holes.json` to prove it came from a live build.
- **KiCad library gaps** (AP63203, HC-SR04 header symbols). Use generic connectors for modules and standard-library symbols where possible. Custom symbols only if needed, kept in `hardware/kicad/lib/`.
- **Cost.** Drone hardware phases ran out of turns once ($5.34). Phases here are scoped so each ends in a passing check. Phase 1 is the largest.
