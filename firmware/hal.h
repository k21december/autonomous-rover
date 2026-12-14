// Thin hardware layer around controlStep(). Pins come from core/include/rover/pins.h.
#pragma once
#include <stdint.h>

namespace hal {

// TB6612FNG x2. Init leaves STBY low until LEDC and direction pins are set up.
void motorsInit();
void motorsWrite(const float duty[4]); // FL, RL, FR, RR in [-1, 1]
void motorsOff();                      // STBY low: both drivers' outputs high-impedance

// HC-SR04P x3, round-robin. Call once per tick: reads the sensor fired on the
// previous tick into range_m/fresh, then fires the next one. range_m holds the
// last value of every sensor (same contract as the sim).
void sonarInit();
void sonarTick(float range_m[3], bool fresh[3]);
uint32_t sonarLastEchoUs(int i); // micros() of the last echo pulse start from sensor i (0 = never)

// MPU-6050 gyro Z, +-250 deg/s. Returns false on an I2C error or wrong WHO_AM_I.
bool imuInit();
bool imuReadGyroZ(float& rad_s);

// Battery voltage through the divider on GPIO39 (ADC1).
void vbatInit();
float vbatRead();

} // namespace hal
