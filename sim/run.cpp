#include "run.h"

#include <cinttypes>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>

namespace sim {
namespace {

// Plant constants. Values and reasons are listed in README "Simulator models".
constexpr double kTrack = 0.13;          // m, wheel centre-to-centre
constexpr double kTrackFactor = 1.5;     // skid-steer: effective track is wider than geometric
constexpr double kSlipSigma = 0.03;      // -, wheel slip (fractional speed error), stationary std
constexpr double kSlipTau = 0.3;         // s, slip correlation time
constexpr double kBatRint = 0.25;        // ohm, pack + switch + wiring
constexpr double kLogicCurrent = 0.15;   // A, ESP32 + sensors through the buck (approx, input side)
constexpr double kGyroNoise = 0.005;     // rad/s, per-sample white noise
constexpr double kGyroBiasMax = 0.02;    // rad/s, constant bias drawn from U(-max, max)
constexpr double kVbatNoise = 0.03;      // V, ADC noise on the battery reading

} // namespace

RunResult runSim(const Map& map, const RunConfig& cfg) {
    const rover::RoverParams& p = cfg.params;
    std::mt19937 rng(cfg.seed);
    std::normal_distribution<double> gauss(0.0, 1.0);
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    // Per-run constants, drawn in a fixed order so a seed fixes the whole run.
    MotorModel motors[rover::MOTOR_COUNT];
    for (auto& mo : motors) mo.gain = 0.95 + 0.10 * uni(rng);
    const double gyro_bias = kGyroBiasMax * (2.0 * uni(rng) - 1.0);
    const double v_oc = 7.6 + 0.6 * uni(rng); // open-circuit voltage, partly to fully charged 2S

    SonarModel sonar;
    Pose pose;
    double slip_l = 0.0, slip_r = 0.0, omega = 0.0, vbat = v_oc;
    const float r_max_f = static_cast<float>(sonar.r_max);
    float held_range[3] = {r_max_f, r_max_f, r_max_f};
    Pose trigger_pose = pose; // pose when the sonar now being read was fired (one tick ago)
    Map world = map;          // live world: map plus the pop-up box once it has appeared
    bool trigger_popup = false; // pop-up box existed when that sonar was fired (echo sees the world at the ping)

    RunResult res;
    Metrics& m = res.metrics;
    m.d_slow = p.d_slow;
    m.fwd_cruise = p.fwd_cruise;
    rover::RoverState st{};
    const double slip_k = std::sqrt(2.0 * kPhysicsDt / kSlipTau) * kSlipSigma;
    double t = 0.0;

    for (long k = 0;; ++k) {
        // ---- sense: one sonar per tick, round-robin, read one tick after its trigger ----
        rover::RoverInputs in{};
        in.dt = static_cast<float>(kStepsPerTick * kPhysicsDt);
        if (k > 0) {
            const int j = static_cast<int>((k - 1) % 3);
            held_range[j] = static_cast<float>(sonar.measure(trigger_popup ? world : map, trigger_pose, kSonarMounts[j], rng));
            in.range_fresh[j] = true;
        }
        trigger_pose = pose;
        trigger_popup = world.boxes.size() > map.boxes.size();
        for (int j = 0; j < 3; ++j) in.range_m[j] = held_range[j];
        in.gyro_z = static_cast<float>(omega + gyro_bias + kGyroNoise * gauss(rng));
        in.vbat = static_cast<float>(vbat + kVbatNoise * gauss(rng));

        // ---- control: the shared firmware function ----
        const rover::MotorCommands out = rover::controlStep(in, st, p);
        if (cfg.record) writeRecordRow(cfg.record, k, in, out);
        m.controlOutput(t, out.dbg);
        res.traj.push_back({t, pose});
        if (m.goal || m.collision || m.timeout) break; // last output recorded, then stop

        // ---- physics at 1 kHz with the duties held (zero-order hold) ----
        for (int s = 0; s < kStepsPerTick; ++s) {
            double i_total = kLogicCurrent;
            for (int i = 0; i < rover::MOTOR_COUNT; ++i) i_total += motors[i].current(out.duty[i], vbat);
            vbat = v_oc - kBatRint * i_total; // sag from the previous step's current
            for (int i = 0; i < rover::MOTOR_COUNT; ++i) motors[i].step(out.duty[i], vbat, kPhysicsDt);

            slip_l += -slip_l * kPhysicsDt / kSlipTau + slip_k * gauss(rng);
            slip_r += -slip_r * kPhysicsDt / kSlipTau + slip_k * gauss(rng);
            const double vl = 0.5 * (motors[rover::FL].v + motors[rover::RL].v) * (1.0 + slip_l);
            const double vr = 0.5 * (motors[rover::FR].v + motors[rover::RR].v) * (1.0 + slip_r);
            const double v = 0.5 * (vl + vr);
            omega = (vr - vl) / (kTrack * kTrackFactor);
            if (t >= cfg.kick_t0 && t < cfg.kick_t1) omega += cfg.kick_rate;

            pose.x += v * std::cos(pose.th) * kPhysicsDt;
            pose.y += v * std::sin(pose.th) * kPhysicsDt;
            pose.th += omega * kPhysicsDt;
            t += kPhysicsDt;

            if (cfg.popup_t >= 0 && t >= cfg.popup_t - 1e-9 && world.boxes.size() == map.boxes.size()) {
                // shortcut: axis-aligned box, so only meaningful while the heading is near 0 (straight runs)
                const double x0 = pose.x + kSonarMounts[1].x + cfg.popup_dist;
                world.boxes.push_back({x0, pose.y - 0.2, x0 + 0.1, pose.y + 0.2});
            }
            const double front = sonar.trueRange(world, pose, kSonarMounts[1], false);
            const double side = std::min(sonar.trueRange(world, pose, kSonarMounts[0], false),
                                         sonar.trueRange(world, pose, kSonarMounts[2], false));
            m.physicsStep(t, front, side, pose.y);

            if (collides(world, pose)) { m.collision = true; break; }
            if (pose.x + 0.5 * kBodyLength * std::cos(pose.th) >= map.goal_x) { m.goal = true; break; } // front bumper
            if (t >= map.timeout - 1e-9) { m.timeout = true; break; }
        }
        // round so the time-out tick lands on a clean value
        t = std::round(t / kPhysicsDt) * kPhysicsDt;
    }
    m.finish(t);
    return res;
}

void writeRecordHeader(std::FILE* f, const std::string& map, uint32_t seed, const rover::RoverParams& p) {
    std::fprintf(f, "# rover_sim record v1 map=%s seed=%" PRIu32 " params_fnv=%08" PRIx32 "\n", map.c_str(), seed,
                 rover::paramsHash(p));
    std::fprintf(f, "k,dt,range_l,range_f,range_r,fresh_l,fresh_f,fresh_r,gyro_z,vbat,"
                    "duty_fl,duty_rl,duty_fr,duty_rr,mode,heading,lateral,fwd,turn\n");
}

void writeRecordRow(std::FILE* f, long k, const rover::RoverInputs& in, const rover::MotorCommands& out) {
    // %a = exact hex float: the text round-trips to the same bits
    std::fprintf(f, "%ld,%a,%a,%a,%a,%d,%d,%d,%a,%a,%a,%a,%a,%a,%d,%a,%a,%a,%a\n", k, double(in.dt),
                 double(in.range_m[0]), double(in.range_m[1]), double(in.range_m[2]), int(in.range_fresh[0]),
                 int(in.range_fresh[1]), int(in.range_fresh[2]), double(in.gyro_z), double(in.vbat),
                 double(out.duty[0]), double(out.duty[1]), double(out.duty[2]), double(out.duty[3]),
                 int(out.dbg.mode), double(out.dbg.heading), double(out.dbg.lateral), double(out.dbg.fwd),
                 double(out.dbg.turn));
}

namespace {
bool sameBits(float a, float b) {
    uint32_t x, y;
    std::memcpy(&x, &a, 4);
    std::memcpy(&y, &b, 4);
    return x == y;
}
} // namespace

ReplayResult replayFile(const std::string& path, const rover::RoverParams& p) {
    ReplayResult r;
    std::ifstream f(path);
    if (!f) { r.error = "cannot open " + path; return r; }
    std::string line;
    // Skip anything before the header: a firmware serial capture starts with boot messages.
    bool found = false;
    while (!found && std::getline(f, line)) found = line.rfind("# rover_sim record v1", 0) == 0;
    if (!found) { r.error = "not a rover_sim record (no '# rover_sim record v1' header)"; return r; }
    const size_t hp = line.find("params_fnv=");
    if (hp == std::string::npos) { r.error = "header has no params_fnv"; return r; }
    const uint32_t want = static_cast<uint32_t>(std::stoul(line.substr(hp + 11), nullptr, 16));
    if (want != rover::paramsHash(p)) { r.error = "RoverParams differ from the ones used to record"; return r; }
    std::getline(f, line); // column names

    rover::RoverState st{};
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue; // firmware notes such as "# FAILSAFE ..."
        std::vector<std::string> c;
        std::stringstream ss(line);
        for (std::string cell; std::getline(ss, cell, ',');) c.push_back(cell);
        if (c.size() != 19) { r.error = "row " + std::to_string(r.rows) + ": expected 19 columns"; return r; }
        auto fl = [&](int i) { return std::strtof(c[i].c_str(), nullptr); };
        rover::RoverInputs in{};
        in.dt = fl(1);
        for (int j = 0; j < 3; ++j) {
            in.range_m[j] = fl(2 + j);
            in.range_fresh[j] = c[5 + j] == "1";
        }
        in.gyro_z = fl(8);
        in.vbat = fl(9);
        const rover::MotorCommands out = rover::controlStep(in, st, p);
        bool same = static_cast<int>(out.dbg.mode) == std::stoi(c[14]);
        for (int i = 0; i < 4; ++i) same = same && sameBits(out.duty[i], fl(10 + i));
        same = same && sameBits(out.dbg.heading, fl(15)) && sameBits(out.dbg.lateral, fl(16)) &&
               sameBits(out.dbg.fwd, fl(17)) && sameBits(out.dbg.turn, fl(18));
        if (!same && r.mismatches++ == 0) r.error = "first mismatch at row k=" + c[0];
        ++r.rows;
    }
    r.ok = r.rows > 0 && r.mismatches == 0;
    if (r.rows == 0) r.error = "no rows";
    return r;
}

} // namespace sim
