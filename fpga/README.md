# FPGA sonar timer (iCE40UP5K-SG48)

Status: **designed and simulated** (iverilog testbench, yosys/nextpnr build, bitstream as an artifact).
Nothing here has been programmed onto a chip. The repo never flashes the config memory.

Check: `make -C fpga check` (after `source scripts/env.sh`).

## Job

On each FPGA_CS falling edge (the ESP32's 50 Hz control tick) the FPGA:

1. freezes the latest results into the SPI frame (it reads them out during that same CS-low window);
2. fires the next sonar's trigger, round-robin L → F → R → L …;
3. times that sonar's echo in 1 µs counts, with its own timer per sensor (a 4 m echo is ~23 ms, longer than one 20 ms tick, so three independent timers);
4. ignores echo pulses shorter than 100 µs (below the HC-SR04's 2 cm minimum of 117 µs) and keeps waiting for a real echo.

## Ports (`rtl/top.v`) and pins (`rover.pcf`, checked against the KiCad netlist by `check_pcf.py`)

| Port | Dir | SG48 pin | KiCad net | Notes |
|---|---|---|---|---|
| `clk_12m` | in | 35 (IOT_46b_G0) | FPGA_CLK | 12 MHz ±50 ppm MEMS oscillator, global buffer pin |
| `fpga_sck` | in | 46 (IOB_0a) | FPGA_SCK | SPI mode 0, ≤4 MHz, from ESP32 GPIO16 |
| `fpga_cs_n` | in | 47 (IOB_2a) | FPGA_CS | from ESP32 GPIO19, internal pull-up so it idles high while the ESP32 boots |
| `fpga_miso` | out | 48 (IOB_4a) | FPGA_MISO | to ESP32 GPIO36, always driven (only device on SPI2) |
| `sonar_l_trig` | out | 2 (IOB_6a) | SONAR_L_TRIG | |
| `sonar_l_echo` | in | 3 (IOB_9b) | SONAR_L_ECHO | |
| `sonar_f_trig` | out | 4 (IOB_8a) | SONAR_F_TRIG | |
| `sonar_f_echo` | in | 6 (IOB_13b) | SONAR_F_ECHO | |
| `sonar_r_trig` | out | 9 (IOB_16a) | SONAR_R_TRIG | |
| `sonar_r_echo` | in | 10 (IOB_18a) | SONAR_R_ECHO | |

No reset pin: `top.v` holds an internal power-on reset for 16 clocks after configuration.

## Timing rules

- Trigger pulse: **12 µs** (144 clocks). The HC-SR04 needs ≥10 µs. Exactly 10 µs from a 12 MHz clock is 120 clocks, which a −50 ppm oscillator makes 9.9995 µs. 12 µs keeps margin.
- Echo width counted in µs from a ÷12 prescaler, saturating; result is within ±1 count of the true width.
- Timeout: 30 000 µs after the trigger starts. HC-SR04 echo rises ~0.5 ms after the trigger, so a 4 m echo (23.3 ms) fits.
- Glitch reject: an echo high for < 100 µs is ignored; the timer keeps waiting for the next rising edge until the timeout.
- Asynchronous inputs (`fpga_cs_n`, echoes) go through 2-flop synchronisers into the 12 MHz domain.

### Result codes (16-bit `echo_us`)

| Value | Meaning |
|---|---|
| 100 … 30 000 | echo width in µs (range m = echo_us × 343 / 2 / 1e6) |
| `0xFFFF` | timeout, no valid echo seen |
| `0xFFFE` | echo still high at timeout ("echo never fell": a stuck or 38 ms+ no-target pulse). This is the status flag PLAN_V2 asks for, carried as a reserved code so the frame stays 10 bytes |

Reset value of each result: `0xFFFF`, seq `0`.

## SPI frame (10 bytes, MSB first, SPI mode 0)

```
byte 0  1  2      3  4  5      6  7  8      9
     L_hi L_lo L_seq F_hi F_lo F_seq R_hi R_lo R_seq CRC
```

- `x_seq` is an 8-bit counter per sensor that increments (wrapping) every time that sensor posts a new result, timeouts included. The firmware sets `range_fresh[i]` when `seq` changed since the last read.
- CRC-8: poly 0x07, init 0x00, no reflection, no final XOR (CRC-8/SMBUS) over bytes 0–8. Check value of ASCII "123456789" is 0xF4.
- The frame register follows the results while CS is high and holds while CS is low, so one read is self-consistent.
- The shift side runs on `fpga_sck` itself (MISO changes on the SCK falling edge; the ESP32 samples on the rising edge). Its bit counter is cleared asynchronously while CS is high.
- **Firmware requirement:** CS must fall at least 500 ns before the first SCK edge (ESP32 `cs_ena_pretrans = 2` at 4 MHz). The 12 MHz domain sees CS fall after its 2-flop synchroniser (≤ 3 clocks = 250 ns) and stops updating the frame; 500 ns doubles that.

The CRC test vectors are in `tb/crc_vectors.txt`. The testbench reads them, and the Phase 3 C++ decoder test will read the same file, which ties the RTL CRC to the ESP32 decoder.

Format of `tb/crc_vectors.txt`: lines starting with `#` are comments; every other line is 18 hex digits (the 9 payload bytes) a space and 2 hex digits (the CRC), e.g. `313233343536373839 F4`.

## Files

| File | What |
|---|---|
| `rtl/top.v` | pins, POR, CS sync and falling-edge detect, round-robin, 3 × `sonar_timer`, `spi_frame` |
| `rtl/sonar_timer.v` | one sensor: trigger, echo sync, width count, glitch reject, timeout, result + seq |
| `rtl/spi_frame.v` | frame register, CRC, SCK-domain shifter |
| `rtl/crc8.v` | combinational CRC-8/SMBUS over 72 bits |
| `tb/` | iverilog testbench with a behavioural HC-SR04 model, `crc_vectors.txt` |
| `rover.pcf` | pin constraints |
| `check_pcf.py` | pcf ↔ KiCad netlist check (runs under `/usr/bin/python3`) |
| `Makefile` | `sim`, `build`, `check` |
