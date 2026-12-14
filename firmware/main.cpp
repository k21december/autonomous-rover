// Rover firmware: 50 Hz loop around the shared controlStep().
//   sense (sonar round-robin, gyro Z, vbat) -> controlStep() -> motor duties -> log
// Compile only (`pio run -e esp32dev`); this repo never flashes a board.
#include <Arduino.h>

#include "hal.h"
#include "rover/control_step.h"

namespace {
constexpr uint32_t kPeriodMs = 20;        // 50 Hz, same as the sim controller rate
constexpr uint32_t kLateUs = 25000;       // tick-to-tick gap above this = loop overrun
constexpr uint32_t kFaultUs = 500000;     // a sensor silent this long = fault
constexpr uint32_t kBaud = 921600;        // a full log row every tick needs ~125 kbit/s
// Every tick, not every 10th: controlStep() keeps state, so replay can only be
// bit-identical if it sees every input row (see README "Firmware").
constexpr int kLogEveryTicks = 1;

const rover::RoverParams params{};
rover::RoverState state{};
long tick = 0;
uint32_t prev_us = 0, imu_ok_us = 0, boot_us = 0;
float gyro_held = 0.0f;
bool failsafe = false; // latched: once tripped, motors stay off until reset
TickType_t wake;

void trip(const char* why) {
    if (!failsafe) Serial.printf("# FAILSAFE %s at k=%ld\n", why, tick);
    failsafe = true;
    hal::motorsOff();
}

// Same columns as sim::writeRecordRow so `rover_sim --replay` reads it.
// %.9g round-trips a float exactly and, unlike %a, works with every printf.
void logRow(const rover::RoverInputs& in, const rover::MotorCommands& out) {
    char buf[320];
    const int n = snprintf(buf, sizeof buf, "%ld,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%.9g,%.9g,%.9g,%.9g\n",
        tick, double(in.dt), double(in.range_m[0]), double(in.range_m[1]), double(in.range_m[2]),
        int(in.range_fresh[0]), int(in.range_fresh[1]), int(in.range_fresh[2]), double(in.gyro_z), double(in.vbat),
        double(out.duty[0]), double(out.duty[1]), double(out.duty[2]), double(out.duty[3]), int(out.dbg.mode),
        double(out.dbg.heading), double(out.dbg.lateral), double(out.dbg.fwd), double(out.dbg.turn));
    if (n > 0 && n < int(sizeof buf)) Serial.write(reinterpret_cast<const uint8_t*>(buf), n);
}
} // namespace

void setup() {
    Serial.setTxBufferSize(4096); // with a buffer, print never blocks the loop at this rate
    Serial.begin(kBaud);
    hal::motorsInit();
    hal::sonarInit();
    hal::vbatInit();
    if (!hal::imuInit()) Serial.println("# IMU init failed");
    Serial.printf("# rover_sim record v1 map=hardware seed=0 params_fnv=%08lx\n",
                  static_cast<unsigned long>(rover::paramsHash(params)));
    Serial.println("k,dt,range_l,range_f,range_r,fresh_l,fresh_f,fresh_r,gyro_z,vbat,"
                   "duty_fl,duty_rl,duty_fr,duty_rr,mode,heading,lateral,fwd,turn");
    boot_us = prev_us = imu_ok_us = micros();
    wake = xTaskGetTickCount();
}

void loop() {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPeriodMs)); // fixed-rate: drift-free, sleeps instead of spinning
    const uint32_t now = micros();
    const uint32_t gap = now - prev_us;
    prev_us = now;
    if (tick > 0 && gap > kLateUs) trip("overrun");

    rover::RoverInputs in{};
    in.dt = gap * 1e-6f; // measured, so a late tick integrates the right heading change
    hal::sonarTick(in.range_m, in.range_fresh);
    if (hal::imuReadGyroZ(gyro_held)) imu_ok_us = now;
    in.gyro_z = gyro_held;
    in.vbat = hal::vbatRead();

    if (now - imu_ok_us > kFaultUs) trip("imu");
    for (int i = 0; i < 3; ++i) {
        const uint32_t last = hal::sonarLastEchoUs(i);
        if (now - (last != 0 ? last : boot_us) > kFaultUs) trip("sonar");
    }

    const rover::MotorCommands out = rover::controlStep(in, state, params);
    if (!failsafe) hal::motorsWrite(out.duty);
    if (tick % kLogEveryTicks == 0) logRow(in, out); // controller output, before the failsafe gate

    if (micros() - now > kPeriodMs * 1000u) trip("overrun"); // body alone took longer than a period
    ++tick;
}
