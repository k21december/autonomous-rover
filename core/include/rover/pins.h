// ESP32-WROOM-32E pin map. Single source of truth: the KiCad netlist is checked
// against this file in phase 3. Constexpr ints only.
//
// Avoided: strapping pins 0, 2, 12, 15; flash pins 6-11; UART0 1/3 (serial log
// and programming header); ADC2 for analog (unusable with Wi-Fi on).
// Output-capable pins left after that: 4 5 13 14 16 17 18 19 21 22 23 25 26 27 32 33
// (16 pins). Separate IN1/IN2 for every channel would need 18, so the two
// channels of one driver share their direction pins: the controller always
// commands FL == RL and FR == RR, so they never need different directions.
// PWM stays per channel so a per-motor trim stays possible.
#pragma once

namespace rover::pins {

// TB6612FNG U1 = left side: channel A front-left, channel B rear-left
constexpr int U1_PWMA = 25;
constexpr int U1_PWMB = 26;
constexpr int U1_AIN1 = 27;
constexpr int U1_AIN2 = 14;
constexpr int U1_BIN1 = U1_AIN1; // shared direction pin (see above)
constexpr int U1_BIN2 = U1_AIN2;

// TB6612FNG U2 = right side: channel A front-right, channel B rear-right
constexpr int U2_PWMA = 32;
constexpr int U2_PWMB = 33;
constexpr int U2_AIN1 = 13;
constexpr int U2_AIN2 = 4;
constexpr int U2_BIN1 = U2_AIN1;
constexpr int U2_BIN2 = U2_AIN2;

// Shared standby for both drivers: low = outputs off. Pulled down on the board
// so the motors stay off while the ESP32 boots.
constexpr int MOTOR_STBY = 23;

// v2: the three HC-SR04P sonars hang off the iCE40 FPGA, which times the echoes.
// That frees trig 16/17/18 and echo 34/35/36 for the FPGA link, the SD card and the lidar.

// SPI2 (HSPI) to the FPGA, read-only (no MOSI). Owned by the control task.
constexpr int FPGA_SCK = 16;
constexpr int FPGA_CS = 19;   // falling edge is also the per-tick strobe that fires the next ping
constexpr int FPGA_MISO = 36; // SENSOR_VP, input-only; ADC1 errata glitch, so never read during an ADC1 read

// SPI3 (VSPI) to the microSD card. Owned by the logger task on core 0.
constexpr int SD_SCK = 18;
constexpr int SD_MOSI = 17;
constexpr int SD_CS = 5;    // strapping pin, must be high at boot: idle-high CS + 10k pull-up does that
constexpr int SD_MISO = 35; // input-only, external 10k pull-up (34-39 have no internal pulls)

// TF-Luna lidar on UART2, receive only (factory default 115200 8N1, 100 Hz frames)
constexpr int LIDAR_RX = 34;

// MPU-6050 gyro on I2C
constexpr int I2C_SDA = 21;
constexpr int I2C_SCL = 22;

// Battery sense divider on ADC1 channel 3 (GPIO39, SENSOR_VN)
constexpr int VBAT_SENSE = 39;

// Spare: none. All 16 output-capable non-strapping pins plus 34/35/36/39 are used.

} // namespace rover::pins
