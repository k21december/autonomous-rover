// Rover firmware: 50 Hz loop around the shared controlStep().
//   sense (FPGA sonar frame, lidar, gyro Z, vbat) -> controlStep() -> motor duties -> log
// The log row goes to Serial and to the SD logger task; both use rover::formatRecordRow.
// Compile only (`pio run -e esp32dev`); this repo never flashes a board.
#include <Arduino.h>

#include "hal.h"
#include "rover/control_step.h"
#include "rover/record.h"

namespace {
constexpr uint32_t kPeriodMs = 20;        // 50 Hz, same as the sim controller rate
constexpr uint32_t kLateUs = 25000;       // tick-to-tick gap above this = loop overrun
constexpr uint32_t kFaultUs = 500000;     // a sensor silent this long = fault
constexpr uint32_t kBaud = 921600;        // a full log row every tick needs ~125 kbit/s
// Every tick, not every 10th: controlStep() keeps state, so replay can only be
// bit-identical if it sees every input row (see README "Firmware").
constexpr int kLogEveryTicks = 1;
constexpr long kStatsEveryTicks = 250;    // 5 s: bus error counters as a '#' comment row (replay skips it)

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

void logRow(const rover::RoverInputs& in, const rover::MotorCommands& out) {
    char buf[rover::kRecordRowMax];
    const int n = rover::formatRecordRow(buf, sizeof buf, tick, in, out);
    if (n > 0 && n < int(sizeof buf)) Serial.write(reinterpret_cast<const uint8_t*>(buf), n);
    hal::sdlogPush(tick, in, out);
}
} // namespace

void setup() {
    Serial.setTxBufferSize(4096); // with a buffer, print never blocks the loop at this rate
    Serial.begin(kBaud);
    hal::motorsInit();
    hal::fpgaInit();
    hal::lidarInit();
    hal::vbatInit();
    if (!hal::imuInit()) Serial.println("# IMU init failed");
    char header[256];
    rover::formatRecordHeader(header, sizeof header, "hardware", 0, rover::paramsHash(params));
    Serial.print(header);
    if (!hal::sdlogInit(header)) Serial.println("# SD init failed, logging to serial only");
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
    hal::fpgaTick(in.range_m, in.range_fresh); // before the ADC1 read: GPIO36 errata (docs/facts.md F17)
    in.lidar_fresh = hal::lidarTake(in.lidar_m);
    if (hal::imuReadGyroZ(gyro_held)) imu_ok_us = now;
    in.gyro_z = gyro_held;
    in.vbat = hal::vbatRead();

    if (now - imu_ok_us > kFaultUs) trip("imu");
    for (int i = 0; i < 3; ++i) {
        const uint32_t last = hal::fpgaLastFreshUs(i);
        if (now - (last != 0 ? last : boot_us) > kFaultUs) trip("sonar");
    }

    const rover::MotorCommands out = rover::controlStep(in, state, params);
    if (!failsafe) hal::motorsWrite(out.duty);
    if (tick % kLogEveryTicks == 0) logRow(in, out); // controller output, before the failsafe gate

    if (tick % kStatsEveryTicks == 0)
        Serial.printf("# stats k=%ld fpga_bad=%lu lidar_bad=%lu sd_dropped=%lu\n", tick,
                      static_cast<unsigned long>(hal::fpgaBadFrames()), static_cast<unsigned long>(hal::lidarBadFrames()),
                      static_cast<unsigned long>(hal::sdlogDropped()));

    if (micros() - now > kPeriodMs * 1000u) trip("overrun"); // body alone took longer than a period
    ++tick;
}
