// Motor outputs: 2x TB6612FNG, 4 PWM channels, shared direction pins per driver.
//
// TB6612 truth table: IN1/IN2 set the direction; while PWM is low the bridge
// short-brakes. So PWM on the PWM pin gives drive/brake ("slow decay"), whose
// speed is close to linear in duty, which is what the sim motor model assumes.
// A zero command sets IN1 = IN2 = low (coast) so the robot rolls to a stop.
// The failsafe drops STBY instead: that forces every output off regardless of
// the PWM and direction pins, so a stuck LEDC channel cannot keep a motor on.
#include <Arduino.h>

#include "hal.h"
#include "rover/pins.h"

namespace {
using namespace rover::pins;

// 20 kHz: above hearing (no motor whine) and well under the TB6612 100 kHz max.
// 80 MHz APB / 20 kHz = 4000 counts, so 10 bits (1024 steps) fit with room.
constexpr uint32_t kPwmHz = 20000;
constexpr uint8_t kPwmBits = 10;
constexpr uint32_t kPwmMax = (1u << kPwmBits) - 1;

constexpr int kPwmPin[4] = {U1_PWMA, U1_PWMB, U2_PWMA, U2_PWMB}; // FL, RL, FR, RR

void setDir(int in1, int in2, float d) {
    digitalWrite(in1, d > 0.0f ? HIGH : LOW);
    digitalWrite(in2, d < 0.0f ? HIGH : LOW);
}
} // namespace

namespace hal {

void motorsInit() {
    pinMode(MOTOR_STBY, OUTPUT);
    digitalWrite(MOTOR_STBY, LOW); // the board pull-down already holds it low during boot
    for (int pin : {U1_AIN1, U1_AIN2, U2_AIN1, U2_AIN2}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    for (int pin : kPwmPin) {
        ledcAttach(pin, kPwmHz, kPwmBits);
        ledcWrite(pin, 0);
    }
    digitalWrite(MOTOR_STBY, HIGH); // only now can the bridges drive
}

void motorsWrite(const float duty[4]) {
    // controlStep always gives FL == RL and FR == RR, so one direction pair per side is enough.
    setDir(U1_AIN1, U1_AIN2, duty[0]);
    setDir(U2_AIN1, U2_AIN2, duty[2]);
    for (int i = 0; i < 4; ++i) {
        const float a = fminf(fabsf(duty[i]), 1.0f);
        ledcWrite(kPwmPin[i], static_cast<uint32_t>(a * kPwmMax + 0.5f));
    }
}

void motorsOff() {
    digitalWrite(MOTOR_STBY, LOW);
    for (int pin : kPwmPin) ledcWrite(pin, 0);
}

} // namespace hal
