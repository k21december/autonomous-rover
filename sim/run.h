// Closed-loop run: plant at 1 kHz, controlStep() at 50 Hz, record/replay.
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "metrics.h"
#include "rover/control_step.h"
#include "world.h"

namespace sim {

struct RunConfig {
    uint32_t seed = 1;
    rover::RoverParams params{};
    std::FILE* record = nullptr; // CSV rows written here when set (see writeRecordHeader)
    // Test hook: extra true yaw rate (rad/s) added to the chassis between kick_t0 and kick_t1.
    double kick_t0 = -1.0, kick_t1 = -1.0, kick_rate = 0.0;
    // Test hook: at popup_t a 0.1 x 0.4 m box appears popup_dist ahead of the front sonar.
    double popup_t = -1.0, popup_dist = 0.6;
    bool lidar = true; // false: lidar_m 0, lidar_fresh false, run bit-identical to v1
};

struct TrajPoint { double t; Pose pose; };

struct RunResult {
    Metrics metrics;
    std::vector<TrajPoint> traj; // one point per control tick
};

constexpr double kPhysicsDt = 0.001; // s, 1 kHz
constexpr int kStepsPerTick = 20;    // controller at 50 Hz

RunResult runSim(const Map& map, const RunConfig& cfg);

// ---- record / replay ----
void writeRecordHeader(std::FILE* f, const std::string& map, uint32_t seed, const rover::RoverParams& p);
void writeRecordRow(std::FILE* f, long k, const rover::RoverInputs& in, const rover::MotorCommands& out);

struct ReplayResult {
    bool ok = false;     // file parsed, params match, every output bit-identical
    long rows = 0;
    long mismatches = 0;
    std::string error;   // parse/params problem or first mismatch
};
ReplayResult replayFile(const std::string& path, const rover::RoverParams& p);

} // namespace sim
