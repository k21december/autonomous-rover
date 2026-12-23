#include "run.h"
#include "rover/lidar_frame.h"

#include <cmath>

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

    // Lidar has its own RNG so the main stream (sonar, gyro, slip) is unchanged from v1.
    LidarModel lidar;
    std::mt19937 lidar_rng(cfg.seed ^ 0x9E3779B9u);
    const long lidar_every = std::lround(lidar.period / kPhysicsDt);   // physics steps per frame
    const long lidar_phase = static_cast<long>(lidar_rng() % lidar_every); // per-run frame offset, 0..9 ms
    float lidar_m = 0.0f;   // guarded latest frame (0 = unreliable)
    float lidar_prev = 0.0f; // previous raw frame, for the guard
    bool lidar_new = false; // a frame arrived since the previous control tick
    long n_phys = 0;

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
        in.lidar_m = lidar_m;
        in.lidar_fresh = lidar_new;
        lidar_new = false;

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
            // Frame measured at this instant; the 0.8 ms UART transfer is ignored (well under one tick).
            if (cfg.lidar && ++n_phys % lidar_every == lidar_phase) { // n_phys counts physics steps
                // Latest frame through the noise guard (Dec 23): a small dip keeps the larger of the last two
                // frames, a big drop (new object) is used at once. Same rule as firmware/hal_lidar.cpp.
                const float raw = static_cast<float>(lidar.measure(world, pose, kLidarMount, lidar_rng));
                lidar_m = rover::lidarGuard(raw, lidar_prev);
                lidar_prev = raw;
                lidar_new = true;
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

} // namespace sim
