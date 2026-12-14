// 3x HC-SR04P, fired round-robin: one TRIG per 20 ms tick, so each sensor runs
// every 60 ms (the datasheet's minimum cycle) and only one ping is in the air
// at a time (no cross-talk between the three). The echo pulse is timed by a
// CHANGE interrupt storing micros() on each edge, so the loop never blocks.
// The echo is read on the next tick, ~20 ms after the trigger, like the sim.
#include <Arduino.h>

#include "hal.h"
#include "rover/pins.h"

namespace {
using namespace rover::pins;

constexpr int kTrig[3] = {SONAR_L_TRIG, SONAR_F_TRIG, SONAR_R_TRIG};
constexpr int kEcho[3] = {SONAR_L_ECHO, SONAR_F_ECHO, SONAR_R_ECHO};
constexpr float kSoundMps = 343.0f;      // speed of sound at ~20 C
constexpr uint32_t kTimeoutUs = 25000;   // 25 ms ~ 4.3 m round trip: longer = invalid
constexpr float kMaxRange = 4.0f;        // m, reported when there is no target (sim r_max)

volatile uint32_t rise_us[3], fall_us[3], last_rise_us[3];
float held[3] = {kMaxRange, kMaxRange, kMaxRange};
int fired = -1; // sensor triggered on the previous tick

void IRAM_ATTR echoIsr(void* arg) {
    const int i = static_cast<int>(reinterpret_cast<intptr_t>(arg));
    const uint32_t now = micros();
    if (digitalRead(kEcho[i])) {
        rise_us[i] = now;
        last_rise_us[i] = now;
    } else if (rise_us[i] != 0) {
        fall_us[i] = now;
    }
}
} // namespace

namespace hal {

void sonarInit() {
    for (int i = 0; i < 3; ++i) {
        pinMode(kTrig[i], OUTPUT);
        digitalWrite(kTrig[i], LOW);
        pinMode(kEcho[i], INPUT); // 34/35/36 are input-only with no pulls; the sensor drives the line
        attachInterruptArg(kEcho[i], echoIsr, reinterpret_cast<void*>(static_cast<intptr_t>(i)), CHANGE);
    }
}

void sonarTick(float range_m[3], bool fresh[3]) {
    if (fired >= 0) {
        const int i = fired;
        noInterrupts();
        const uint32_t r = rise_us[i], f = fall_us[i];
        interrupts();
        if (r != 0) { // the sensor answered
            const uint32_t width = f != 0 ? f - r : kTimeoutUs + 1;
            // Pulse still high after one tick (>= 3.3 m) or longer than the timeout: no target
            // in range. Reported as max range, as the sim does, so a passed obstacle clears.
            held[i] = width <= kTimeoutUs ? width * 1e-6f * kSoundMps * 0.5f : kMaxRange;
            fresh[i] = true;
        } // no echo start at all: not fresh; sonarLastEchoUs() ages and the failsafe trips
    }
    fired = (fired + 1) % 3;
    noInterrupts();
    rise_us[fired] = 0;
    fall_us[fired] = 0;
    interrupts();
    digitalWrite(kTrig[fired], HIGH);
    delayMicroseconds(10); // HC-SR04 needs a >= 10 us trigger pulse
    digitalWrite(kTrig[fired], LOW);
    for (int j = 0; j < 3; ++j) range_m[j] = held[j];
}

uint32_t sonarLastEchoUs(int i) { return last_rise_us[i]; }

} // namespace hal
