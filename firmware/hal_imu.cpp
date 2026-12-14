// MPU-6050 on I2C (SDA 21, SCL 22), gyro Z only.
// Mounted chip face up, so its +Z points up and a CCW turn reads positive,
// matching the controller frame (REP-103).
#include <Arduino.h>
#include <Wire.h>

#include "hal.h"
#include "rover/pins.h"

namespace {
constexpr uint8_t kAddr = 0x68;        // AD0 low
constexpr uint8_t kPwrMgmt1 = 0x6B;
constexpr uint8_t kConfig = 0x1A;
constexpr uint8_t kGyroConfig = 0x1B;
constexpr uint8_t kGyroZoutH = 0x47;
constexpr uint8_t kWhoAmI = 0x75;
// +-250 deg/s full scale = 131 LSB per deg/s. Highest yaw rate the controller
// asks for is ~200 deg/s (turn_max 0.40 on a 0.195 m effective track), so it fits
// with the finest resolution the part offers.
constexpr float kRadPerLsb = (1.0f / 131.0f) * 0.01745329252f;

bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(kAddr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(kAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(kAddr, n) != n) return false;
    for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
    return true;
}
} // namespace

namespace hal {

bool imuInit() {
    Wire.begin(rover::pins::I2C_SDA, rover::pins::I2C_SCL, 400000);
    Wire.setTimeOut(5); // ms: a hung bus must not stall the 20 ms loop
    uint8_t who = 0;
    if (!readRegs(kWhoAmI, &who, 1) || who != 0x68) return false;
    return writeReg(kPwrMgmt1, 0x01)     // wake, clock from the X gyro PLL (more stable than the RC osc)
        && writeReg(kConfig, 0x03)       // DLPF 44 Hz: anti-alias for the 50 Hz sampling
        && writeReg(kGyroConfig, 0x00);  // FS_SEL 0 = +-250 deg/s
}

bool imuReadGyroZ(float& rad_s) {
    uint8_t b[2];
    if (!readRegs(kGyroZoutH, b, 2)) return false;
    rad_s = static_cast<int16_t>((b[0] << 8) | b[1]) * kRadPerLsb;
    return true;
}

} // namespace hal
