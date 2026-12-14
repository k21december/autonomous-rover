# Mechanical: parametric Onshape chassis

Built entirely through the Onshape REST API. Nothing here has been printed, ordered or quoted.

- Onshape document (private to the owner's account): https://cad.onshape.com/documents/811b6ce9d2d7bb8eeae0d3f5/w/180f2dcb37aaf1f55b780c7f/e/cb30a81581763758e3f047f7
- Render from the live model: [chassis-iso.png](chassis-iso.png)
- Live measurement report: [chassis-report.json](chassis-report.json)

## Files

| File | What it does |
|---|---|
| `onshape/params.py` | Every dimension, with its unit and source. The single source of truth |
| `onshape/rover.fs` | FeatureScript: one custom feature per item (deck, motor mounts, battery bay, sonar brackets, PCB standoffs, IMU pad, wiring slots, reference parts). Each one reads Part Studio variables |
| `onshape/chassis.py` | Uploads `rover.fs` to the Feature Studio, deletes every Part Studio feature, re-adds the variables and features, fails if any feature does not regenerate OK, renders `chassis-iso.png`. Same result on every run |
| `onshape/client.py` | 40-line REST client. Keys come only from `ONSHAPE_ACCESS_KEY` / `ONSHAPE_SECRET_KEY` in the environment |
| `onshape/doc.json` | Document, workspace, Part Studio, Feature Studio and feature IDs. No keys |
| `check_fit.py` | `--live` measures the model and writes the report; the default mode re-validates the saved report offline |
| `tests/test_geometry.py` | Offline pytest: parameter sanity, the KiCad-to-chassis transform, clearance math, and tamper tests on the validator |

## Coordinate convention

The chassis frame is the controller's frame (REP-103, `core/include/rover/control_step.h`): **X forward, Y left, Z up**, in mm. The origin is the deck centre in plan, which is also the midpoint of the four axles. Z = 0 is the deck **underside**, so the deck top is at Z = 4 and the ground at Z = -46.72.

The PCB is placed by a rigid transform from the KiCad frame (`mount_holes.json`: lower-left origin, +x right, +y up, board top side up):

```
X = pcb_cx + (y_k - height/2)      KiCad +y (ESP32 / antenna edge)  -> chassis +X (forward)
Y = pcb_cy - (x_k - width/2)       KiCad +x (motor connector edge)  -> chassis -Y (right side)
```

That is a -90° rotation about Z with no mirror (determinant +1, tested). The battery-entry edge faces the rear, next to the battery lead slot. The same formula is in `params.kicad_to_chassis` (Python) and in `roverPcbStandoffs` (FeatureScript). The check compares the two implementations: the Python transform of the current `mount_holes.json` against the bore axes measured in Onshape.

| Hole | KiCad (x, y) | Chassis (X, Y) as built |
|---|---|---|
| H1 | (4, 56) | (-34.0, 36.0) |
| H2 | (76, 56) | (-34.0, -36.0) |
| H3 | (4, 4) | (-86.0, 36.0) |
| H4 | (76, 4) | (-86.0, -36.0) |

## Main parameters

The full list with sources is in `onshape/params.py`. Every entry there becomes an Onshape variable (`#name`).

| Parameter | Value | Source / reason |
|---|---|---|
| TT gearbox L x H x T | 37.00 x 22.44 x 18.60 mm | Adafruit 3777 drawing. The shaft runs along the 18.60 mm thickness |
| TT shaft to the two M3 holes | 22.55 mm (11.30 + 11.25), holes 17.60 mm apart, Ø3.00 | Adafruit 3777 drawing |
| TT shaft to far (terminal) end | 56.0 mm | 70.00 overall − 14.00 (ear hole to shaft), both dimensioned |
| TT shaft to near gearbox end | 11.65 mm | **Scaled from the drawing, ±0.5**. Measure before printing |
| Wheel | Ø65 x 18 mm | Adafruit 3763 page ("65 x 18mm") and drawing (Ø65.00, 15 mm tread) |
| Wheelbase / track | 130 / 130 mm | Track = `kTrack` in the sim. Wheelbase ≥ 2 x 56 + gap so the facing motor cans clear (18 mm gap) |
| Deck | 200 x 104 x 4 mm | 200 = sim body length. 104 = 2 x (wheel inner face 56 − 4) |
| Motor drop | 3 mm below the deck | Keeps the upper M3 nut (6.35 mm across corners) off the deck underside |
| Hub gap | 4.5 mm gearbox to wheel | M3 button head (1.65) + 2.85 clearance; 4.5 of the 9 mm shaft stays in the hub |
| Battery holder | 77 x 41 x 21 mm, hung under the rear deck | Task brief / typical 2x18650 holder listing. **Estimate**, measure the holder |
| HC-SR04 | 45 x 20 mm board, 15 mm deep, Ø16 cans, holes 40 mm apart | ElecFreaks and Handsontec sheets. Can pitch 26 mm is an **estimate** (not dimensioned) |
| Sonar angles / axis height | −30 / 0 / +30°, Z = 40 mm | Angles from `control_step.h`. Height puts the bracket plates above the wheel tops |
| Beam keep-out | ±15° cone, 0.3 m long, starting at each Ø16 transducer face | Task. Also the sim's `half_cone` |
| PCB standoffs | M3, 6 mm tall, Ø8, Ø4.0 bore for a heat-set insert | Task (M3, 6 mm). Insert bore is an **estimate** |
| PCB envelope | board + 15 mm components + 6.5 mm antenna overhang on the whole front edge | KiCad README (antenna). Component height is an **estimate**, deliberately generous |
| IMU pad | 25 x 20 x 3 mm at the chassis centre | GY-521 is about 21 x 16 mm (**estimate**) |
| Minimum clearance | 2 mm | Task |

## Clearances (measured in Onshape, from `chassis-report.json`)

Each value is the minimum 3-D distance between real solids, from FeatureScript `evDistance`, over every instance (all 4 wheels, all 3 brackets). The beam cones exist only inside the measurement call and are never added to the model.

| Check | Min (mm) | Closest pair |
|---|---|---|
| Wheel to deck | 4.00 | Deck / wheel FL |
| Wheel to battery bay | 33.00 | Battery bay / wheel RL |
| Wheel to any printed part | 4.00 | Deck / wheel FL |
| Wheel to sonar bracket | 10.68 | Sonar bracket right / wheel FR |
| PCB envelope to sonar brackets | 70.74 | Sonar bracket left / PCB |
| PCB envelope to battery bay | 10.00 | Battery bay / PCB (deck + standoff between them) |
| PCB envelope to IMU pad | 11.40 | IMU pad / PCB |
| Motor to battery bay | 9.70 | Battery bay / motor RL |
| Sonar module to sonar module | 12.61 | left / front |
| Beam cone to wheels | 13.33 | left sonar / wheel FL |
| Beam cone to chassis and other parts | 5.92 | left sonar / front bracket |
| **Every pair not designed to touch** (351 pairs measured) | **3.00** | Deck / motor FL (the 3 mm motor drop) |

Designed contacts are excluded: printed features joined to the deck, each motor on its mount, the holder against the deck and inside the bay, and the PCB on its standoffs. Ground clearance is 17.7 mm (motor mount bottom). The overall size is 214 x 148 mm, 99.7 mm tall. All four standoffs match the KiCad holes to 0.000 mm (tolerance 0.05).

## Design decisions

- **FeatureScript custom features, not REST sketch JSON.** The drone frame built sketches from raw `BTMSketch` JSON with constraints, which runs to hundreds of opaque lines. Here each item is a short, readable function in `rover.fs` (boxes, cylinders, booleans), and every dimension is `getVariable("#name")`. Changing `#wheelbase` in Onshape regenerates the whole chassis. This was tested: setting it to 150 moved the FL wheel to X = 75 and its mount to X = 52.45, with all features OK, and the rebuild then restored 130.
- **Rebuild instead of patch.** `chassis.py` deletes every feature and re-adds them. That makes it idempotent by construction (a rerun gave the same geometry and render), with no feature-ID bookkeeping.
- **Bought parts modelled as `REF` envelopes** (wheels, motors, battery holder, PCB with component height, HC-SR04 modules). Clearances are then real 3-D solid-to-solid distances, not hand arithmetic. Envelopes are deliberately conservative: the motor ear is modelled at full gearbox section, and the antenna overhang covers the whole front edge.
- **Beam cones live only inside the measurement.** Built from the transducer faces as measured (not from the parameters), measured, then deleted, so they never clutter the model or the render. The face positions are also checked against `params.transducers()` to catch a frame or sign error.
- **Motors under the deck, cans facing inward, shafts at ±65 mm.** With the shaft 11.65 mm from the gearbox end and 56 mm from the can end, cans inward is the only way to keep the wheels inside a 200 mm deck. Wheelbase = track keeps skid-steer turning resistance moderate.
- **Battery under the rear deck, between the rear motor mounts.** That lowers the centre of gravity and leaves the deck top free for the board. The bay walls are 2 mm and 15 mm deep, and a hook-and-loop strap through four deck slots holds the holder up. Cells come out from below.
- **PCB on the rear deck, antenna forward.** The antenna faces open deck and plastic, away from the motors and battery. The 80 mm side fits the 104 mm deck width.
- **Sonars mounted high (axis Z = 40 mm).** The side brackets reach out over the front wheels. Mounting high is what keeps both the brackets and the side beam cones above the tyres (10.7 mm and 13.3 mm). The landscape orientation keeps the header pins pointing down, as every HC-SR04 cable expects.
- **IMU at the chassis centre.** The gyro rate is the same anywhere on a rigid body. The centre just minimises the centripetal term on the accelerometer.

## Simulated vs built (mechanical)

"Built" means the live Onshape Part Studio regenerates with every feature OK and the measured report passes. Nothing has been printed or assembled. Open differences from the simulator (`sim/`): the physical footprint is 214 x 148 mm against the sim's 200 x 150 body (the front transducers stick out 14 mm past the deck). The transducer faces are at (114, ±13) for the front sonar and about (84, ±36) / (71, ±58) for the sides, against the sim mounts at (100, 0) and (90, ±50).

## How to run

```sh
python3 -m pytest -q mechanical/tests && python3 mechanical/check_fit.py   # offline, what the pipeline runs
python3 mechanical/onshape/chassis.py        # rebuild the Part Studio (needs ONSHAPE_* keys in the env)
python3 mechanical/check_fit.py --live       # re-measure, rewrite chassis-report.json, validate
```

If `hardware/out/mount_holes.json` or `params.py` changes, the offline check fails (hash or variable mismatch) until both live commands are rerun.
