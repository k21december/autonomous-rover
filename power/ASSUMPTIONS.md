# power/rail.cir: values and where they come from

Topology is from the KiCad netlist (`hardware/kicad/rover.kicad_sch`): J1 → Q1 → J2 → VBAT → NT1 → VM; battery negative on GND_MOT; NT2 joins GND_MOT to GND; U4 (AP63203) runs from VBAT to +3V3 with its GND on logic GND. Part values are from `hardware/out/bom.csv`. "Assumed" means no datasheet or measurement backs the number.

| Item | Value in model | Source |
|---|---|---|
| Battery | 2S Li-ion, 7.4 V OCV | PLAN.md (2S, 7.4 V nominal) |
| Pack ESR + lead R | 0.10 + 0.02 Ω | assumed (the v1 sim uses 0.25 Ω for pack + switch + wiring) |
| Lead inductance | 0.3 µH | assumed (~25 cm wire pair) |
| Q1 DMP3013SFV R_on | 20 mΩ | assumed, from the part's ~13 mΩ class rating, derated for Vgs ≈ −7.4 V |
| J2 switch contact | 10 mΩ | assumed |
| C1 470 µF 16 V | ESR 0.15 Ω, ESL 5 nH, no derating | BOM value; ESR/ESL assumed (10×10 mm electrolytic) |
| VM 10 µF 25 V 1206 (×4) | 6 µF each (−40 % at 7.4 V), ESR 5 mΩ | BOM value; DC-bias derating assumed |
| 100 nF 0603 | 90 nF (−10 %) | BOM value; derating assumed |
| VBAT caps C2/C3 | 10 µF→6 µF, 100 nF→90 nF | BOM values, same derating |
| NT1, NT2 (star) impedance | 1 mΩ + 5 nH each | assumed (short copper net tie) |
| TB6612 R_on | 0.25 Ω per switch (0.5 Ω high+low) | assumed, TB6612FNG typical class value |
| Bridge switching | 50 ns edges, ~25 ns dead time, body diodes | assumed |
| PWM | 20 kHz, all 4 channels edge-aligned | PLAN.md (LEDC 20 kHz); aligned because one LEDC timer drives all channels (worst case) |
| Motor R | 4 Ω | `sim/world.h` r_winding |
| Motor L | 1 mH | assumed (small brushed TT gear motor) |
| Back-EMF, running | 0.8 × duty × 7.4 V (motor loaded at 80 % of no-load speed) | assumed: the v1 sim has no load torque, so its steady-state current is 0 |
| Back-EMF, inrush | 0 V (stalled), duty 0.70 | 0.70 = firmware `max_duty`, the most a stalled start can be driven |
| AP63203 | 1.1 MHz switch-level synchronous buck | F18 (frequency). No vendor ngspice model exists |
| Buck switches | 80 mΩ high, 50 mΩ low | assumed |
| L1 | 3.9 µH, DCR 30 mΩ | BOM value; DCR assumed |
| C5, C6 22 µF 0805 | 11 µF each (−50 % at 3.3 V), ESR 2.5 mΩ combined | BOM value; derating assumed |
| Rest of +3V3 | C9 10 µF→6 µF + 18 × 90 nF, lumped | BOM/netlist count; derating assumed |
| Buck loop | voltage-mode PID: Kp 1.1, Ki 1e4 /s, Kd 3.5 µs with a 300 kHz derivative filter, duty 0.02-0.95 | assumed, chosen only for stability (~60 kHz crossover); the real part is current-mode |
| ESP32 + FPGA + IMU load | 0.20 A DC on +3V3 | assumed (the v1 sim uses 0.15 A on the input side) |
| TF-Luna LDO load | 70 mA DC on VBAT | F2 average |
| Sonar trace to header | 20 mΩ + 10 nH | assumed |
| Sonar headers | 3 headers lumped at one pin, 3 × 100 nF local | netlist (100 nF per header) |
| Sonar current, ripple runs | 15 mA DC (one listening + two idle at 3 mA) | F12 idle current; listening current assumed |
| Sonar current, peak | 45 mA DC (all three at 15 mA at once) | F13 15 mA per sonar; all three at once is deliberately conservative (the FPGA round-robins them) |
| Fix RC | 4.7 Ω + 100 µF, ESR 40 mΩ, ESL 2 nH, no derating | R20 4.7 Ω 0805 (0.125 W); C42 KEMET T520B107M006ATE040, 100 µF 6.3 V polymer tantalum, EIA 3528-21 (B case), 40 mΩ max ESR from its datasheet; polymer has no DC-bias derating. ESL assumed |
| Settling | 4 ms before a 1 ms (20 PWM periods) window | checked once: an 8-9 ms window gives the same numbers within 1 % |

**What the model can and cannot claim.** The absolute millivolt values are approximate. Nearly every parasitic that sets them (battery ESR, lead inductance, motor inductance, cap ESR, the star impedance) is assumed. The buck is a behavioural stand-in with a voltage-mode loop, so its line rejection at 40 kHz is not the real AP63203's, and the "before" 40 kHz level depends directly on that. Layout coupling (shared copper, magnetic pickup) and the sonar's own sensitivity to supply ripple are not modelled. The robust number is the before/after ratio at 40 kHz. It comes mostly from the RC divider (4.7 Ω against the 100 µF impedance plus ESR), and it hardly changes with the assumed upstream parasitics. The DC check at sonar peak current depends on the buck holding 3.3 V. The model's buck has no setpoint tolerance, so a real part with an output 1-2 % low takes 33-66 mV off the reported margin.

**Why this sonar filter (R20 + C42 → `3V3_SNS`).**
- RC, not a ferrite bead: a bead is a few mΩ at 40 kHz and does nothing; it only works in the MHz range. The 4.7 Ω resistor is what does the work.
- 4.7 Ω + 100 µF puts the corner at 339 Hz. At 40 kHz the cap is ESR-limited (|Z| ≈ 56 mΩ), so the divider gives about 4.7 / 0.056 ≈ 84×, matching the 39 dB the model reports. A bigger cap barely helps: 3.3 Ω + 220 µF would also be ESR-limited (≈ 37.5 dB), and it would need a larger D-case part. Its one gain is DC margin: 0.15 V drop instead of 0.21 V. So 4.7/100 stays, and 3.3/220 is the fallback if the measured buck output is low.
- DC: 45 mA (all three sonars at peak) × 4.7 Ω = 0.21 V. The model gives 3.088 V at the pin, 88 mV above the HC-SR04P's 3.0 V minimum. An AP63203 running 1-2 % low (33-66 mV) eats most of that, leaving 22-55 mV. Real use is gentler because the FPGA fires one sonar at a time.
- R20 dissipates 45 mA² × 4.7 Ω ≈ 10 mW, well inside an 0805's 125 mW.
- C42 is a polymer tantalum because it keeps its 100 µF at 3.3 V (0 % DC-bias loss), and its 40 mΩ datasheet ESR is the value the model assumed. A 1210 X5R 6.3 V 100 µF MLCC would lose roughly half its capacitance at 3.3 V. With its ~mΩ ESR it should still clear 20 dB (roughly 34-35 dB), but it would not match the model. The 6.3 V rating at 3.3 V is 52 % of rated, inside KEMET's 20 % derating rule for polymer parts at ≤ 10 V. At power-up, inrush into C42 is limited to 0.7 A by R20.
