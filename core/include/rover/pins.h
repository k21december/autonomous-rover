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

// HC-SR04P ultrasonic sensors (3.3 V variant, so echo needs no level shifter)
constexpr int SONAR_L_TRIG = 16;
constexpr int SONAR_F_TRIG = 17;
constexpr int SONAR_R_TRIG = 18;
constexpr int SONAR_L_ECHO = 34; // input-only pins are fine for echo
constexpr int SONAR_F_ECHO = 35;
constexpr int SONAR_R_ECHO = 36; // SENSOR_VP

// MPU-6050 gyro on I2C
constexpr int I2C_SDA = 21;
constexpr int I2C_SCL = 22;

// Battery sense divider on ADC1 channel 3 (GPIO39, SENSOR_VN)
constexpr int VBAT_SENSE = 39;

// Spare: 5 (strapping-ish, boot log), 19

} // namespace rover::pins
