# Datasheet facts used by the v2 design

One row per number the design depends on. Looked up 2026-12-15 from manufacturer documents where one exists.
"Vendor sheet" means there is no manufacturer datasheet (HC-SR04 clones), so the figure is weaker and the design keeps margin around it.

| # | Fact | Value | Source | Where the design uses it |
|---|---|---|---|---|
| F1 | TF-Luna supply | 3.7–5.2 V | Benewake *TF-Luna User Manual* (A05, footer REV 01/04/2024), Table 5 | 5 V LDO (TLV76750) instead of 3V3; 2S VBAT feeds it |
| F2 | TF-Luna current | ≤70 mA average, 150 mA peak | same, Table 5 | LDO sizing and dissipation: (8.4−5)·0.07 ≈ 0.24 W |
| F3 | TF-Luna UART | 115200 8N1, LVTTL 3.3 V, no over-voltage protection | same, §6.2, Table 5 | wired straight to GPIO34, no level shifter |
| F4 | TF-Luna default frame rate | 100 Hz (1–250 Hz, 500/n) | same, §6.5 | no TX pin: we rely on the factory default |
| F5 | TF-Luna frame | `59 59 DistL DistH AmpL AmpH TempL TempH Sum`, dist in cm; dist unreliable if Amp < 100 or Amp = 65535 | same, Appendix I | `core/` lidar parser |
| F6 | TF-Luna checksum | manual states it only for command frames ("low 8 bits of the sum from head to payload"); we apply it to the output frame (low byte of sum of bytes 0–7). **Inferred** | same, §6.2 | parser rejects frames whose sum differs |
| F7 | TF-Luna range / accuracy / beam | 0.2–8 m; ±6 cm 0.2–3 m, ±2 % 3–8 m; FoV 2° | same, Table 4 | sim lidar model: 0.2 m min range, σ = 3 cm, 2° beam |
| F8 | iCE40UP5K VPP_2V5 | 2.30–3.46 V when booting from external SPI flash (master SPI) | Lattice FPGA-DS-02008 v2.4, Table 4.2 note 4 | tied to 3V3 with 100 nF |
| F9 | iCE40UP5K VCC, VCCPLL | 1.14–1.26 V; VCCPLL tied to VCC through an RC noise filter (see FPGA-TN-02006) | FPGA-DS-02008 Table 4.2 note 1, §5.2 | LP5907-1.2 LDO; 100 Ω + 10 µF + 100 nF into VCCPLL |
| F10 | iCE40UP5K power-up order | VCC/VCCPLL, then SPI_VCCIO1, then VPP_2V5, each ≥0.5 V before the next | FPGA-DS-02008 §4.5 | 1.2 V LDO runs from 3V3, so 1.2 V can never lead 3V3 by much; **not guaranteed** on this board — open item for a real build (sequencing check on a scope) |
| F11 | iCE40UP5K HFOSC | 48 MHz ±10 % (commercial), ±20 % (industrial) | FPGA-DS-02008 Table 4.11 | why the board has an external 12 MHz ±50 ppm oscillator: ±10 % clock = ±10 % range |
| F12 | HC-SR04P supply / current | 3.0–5.5 V (some listings 3.3–5 V), <2–3 mA idle. **Vendor sheet / shop listings only** | e.g. x2robotics HC-SR04P listing | 3V3_SNS rail minimum 3.0 V (Phase 5) |
| F13 | HC-SR04 range / carrier | 2 cm – 4 m, 40 kHz, 15 mA at 5 V, ~15° | Elecfreaks HC-SR04 sheet (vendor) | FPGA glitch reject < 100 µs (2 cm = 117 µs); 40 kHz noise analysis |
| F14 | HC-SR04 trigger | ≥10 µs high; cycle ≥60 ms | Elecfreaks / AccuDIY sheets (vendor) | FPGA 10 µs trigger; round-robin gives each sensor 60 ms |
| F15 | HC-SR04 no-echo pulse | ~38 ms per Iteadstudio sheet; Jaycar measured ≥90 ms on some modules. **Not firm** | Iteadstudio sheet (vendor), Jaycar XC4442 manual | FPGA timeout at 30 ms; an echo still high at the next trigger is reported with a status bit, not hidden |
| F16 | TLV767 LDO | VIN 2.5–16 V, 1 A; dropout 0.9 V typ / 1.4 V max at 1 A (DRV) | TI SLVSE84D §6.5 | 5 V from VBAT (6.0–8.4 V); at 70 mA dropout is far below the 1 V headroom |
| F17 | ESP32 errata GPIO-3.11 | "When certain RTC peripherals are powered on, the inputs of GPIO36 and GPIO39 will be pulled down for approximately 80 ns" (SAR ADC1, SAR ADC2, AMP). Workaround: ignore input from GPIO36/39 at that time. Revisions v0.0–v3.1 | *ESP32 Series SoC Errata* v3.1, item GPIO-3.11 | FPGA_MISO on GPIO36: FPGA read and VBAT ADC read never overlap; frame CRC-8 catches a glitch |
| F18 | AP63203 buck | 1.1 MHz, VIN 3.8–32 V, 2 A | Diodes DS41326 Rev 3-2 | ngspice buck model (Phase 5) |
| F19 | ESP32 GPIO34–39 | input-only, no internal pull-up/pull-down | *ESP32 Series Datasheet* v5.3, Table 6-1 note 2 | external 10 k pull-up on SD_MISO (GPIO35) |

URLs:
- TF-Luna manual: https://en.benewake.com/uploadfiles/2024/04/20240426135946148.pdf
- iCE40 UltraPlus datasheet: https://www.latticesemi.com/view_document?document_id=51968
- HC-SR04 (Elecfreaks copy): https://web.iitd.ac.in/~ddz198403/assignment%205/datasheet.pdf
- TLV767: https://www.ti.com/lit/ds/symlink/tlv767.pdf
- ESP32 errata: https://docs.espressif.com/projects/esp-chip-errata/en/latest/esp32/03-errata-description/index.html
- AP63203: https://www.diodes.com/assets/Datasheets/AP63200-AP63201-AP63203-AP63205.pdf
- ESP32 datasheet: https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf

Corrections to PLAN_V2 found while checking:
- The current errata lists SAR ADC1, SAR ADC2 and AMP. HALL was dropped in errata v2.6.
- The HC-SR04 no-echo pulse can exceed 38 ms, so the 30 ms FPGA timeout is a reporting limit, not a guarantee that the module is ready again.
