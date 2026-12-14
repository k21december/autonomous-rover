// Unit tests. Plain CHECK macro instead of a framework: one file, no dependency.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "rover/control_step.h"
#include "run.h"
#include "world.h"

static int g_fail = 0;
#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
            ++g_fail;                                                               \
        }                                                                           \
    } while (0)

using namespace rover;

static sim::Map loadOrDie(const std::string& name) {
    sim::Map m;
    std::string err;
    const bool ok = sim::loadMap(std::string(ROVER_SOURCE_DIR) + "/sim/maps/" + name + ".json", m, err);
    if (!ok) std::printf("map %s: %s\n", name.c_str(), err.c_str());
    CHECK(ok);
    return m;
}

static void testMixing() {
    RoverParams p;
    float d[MOTOR_COUNT];
    // Saturation: full forward plus a left turn. Forward gives way, the turn survives.
    mixWheels(2.0f, 0.2f, p.v_nominal, p, d);
    CHECK(d[FR] > d[FL]);                              // still turning left (CCW)
    CHECK(std::fabs((d[FR] - d[FL]) - 0.4f) < 1e-5f);  // full turn term kept
    CHECK(d[FR] <= p.max_duty + 1e-6f);
    mixWheels(-2.0f, -0.3f, p.v_nominal, p, d);        // reversing, right turn
    CHECK(d[FL] > d[FR]);
    CHECK(std::fabs((d[FL] - d[FR]) - 0.6f) < 1e-5f);
    // Pairs are equal.
    CHECK(d[FL] == d[RL] && d[FR] == d[RR]);
}

static void testCapAndBattery() {
    RoverParams p;
    float d[MOTOR_COUNT];
    mixWheels(0.3f, 0.0f, 8.4f, p, d); // full pack: duty scaled down
    CHECK(std::fabs(d[FL] - 0.3f * 7.4f / 8.4f) < 1e-6f);
    mixWheels(0.6f, 0.0f, 5.0f, p, d); // sagging pack below vbat_min: compensation uses the floor
    CHECK(std::fabs(d[FL] - p.max_duty) < 1e-6f); // 0.6 * 7.4 / 5.5 = 0.807 -> capped
    mixWheels(5.0f, 5.0f, 7.4f, p, d);
    for (float x : d) CHECK(std::fabs(x) <= p.max_duty + 1e-6f);
}

static RoverInputs inputs(float l, float f, float r, int fresh) {
    RoverInputs in{};
    in.dt = 0.02f;
    in.range_m[0] = l;
    in.range_m[1] = f;
    in.range_m[2] = r;
    in.range_fresh[fresh] = true;
    in.vbat = 7.4f;
    return in;
}

static void testHysteresis() {
    RoverParams p;
    RoverState st{};
    for (int k = 0; k < 40; ++k) controlStep(inputs(4, 4, 4, k % 3), st, p); // calibrate, then cruise
    CHECK(st.mode == Mode::CRUISE);
    // Front range hovers +-1 cm around the AVOID threshold for 2 s (round-robin updates).
    int changes = 0;
    Mode prev = st.mode;
    for (int k = 0; k < 100; ++k) {
        const float f = p.d_avoid_enter + ((k / 3) % 2 ? 0.01f : -0.01f);
        const MotorCommands out = controlStep(inputs(4, f, 4, k % 3), st, p);
        if (out.dbg.mode != prev) ++changes;
        prev = out.dbg.mode;
    }
    CHECK(changes == 1); // entered AVOID once, never flipped back to CRUISE
    CHECK(st.mode == Mode::AVOID_LEFT || st.mode == Mode::AVOID_RIGHT);
}

static void testHeadingHold() {
    // +10 deg yaw kick on the empty map after calibration; the gyro loop must remove it.
    const sim::Map m = loadOrDie("map00");
    sim::RunConfig cfg;
    cfg.seed = 3;
    cfg.kick_t0 = 1.0;
    cfg.kick_t1 = 1.1;
    cfg.kick_rate = (10.0 * M_PI / 180.0) / 0.1;
    const sim::RunResult r = sim::runSim(m, cfg);
    double th_kick = 0, th_after = 1, y_after = 1;
    for (const auto& tp : r.traj) {
        if (std::fabs(tp.t - 1.1) < 0.011) th_kick = tp.pose.th;
        if (std::fabs(tp.t - 4.0) < 0.011) { th_after = tp.pose.th; y_after = tp.pose.y; }
    }
    CHECK(th_kick > 7.0 * M_PI / 180.0); // the kick really happened
    CHECK(std::fabs(th_after) < 2.0 * M_PI / 180.0);
    CHECK(std::fabs(y_after) < 0.05);
    CHECK(r.metrics.success());
}

static void testMotorStep() {
    sim::MotorModel mo;
    const double ss = mo.steadyState(1.0, mo.v_nominal);
    double t = 0;
    while (mo.v < 0.632 * ss) {
        mo.step(1.0, mo.v_nominal, 0.001);
        t += 0.001;
    }
    CHECK(std::fabs(t - mo.tau) < 0.002);
    CHECK(mo.steadyState(0.05, 7.4) == 0.0); // 0.37 V is inside the deadband
}

static void testSonar() {
    sim::Map m;
    m.boxes = {{1.0, -0.1, 1.2, 0.1}, {2.0, -0.5, 2.2, 0.5}};
    sim::SonarModel s;
    const sim::SonarMount& front = sim::kSonarMounts[1];
    CHECK(std::fabs(s.trueRange(m, sim::Pose{}, front) - 0.9) < 1e-9); // nearest of two boxes
    // Box ~22 deg off-axis is outside the +-15 deg cone (walls excluded): nothing hit.
    sim::Map side;
    side.boxes = {{1.0, 0.40, 1.2, 0.60}};
    CHECK(s.trueRange(side, sim::Pose{}, front, false) == s.r_max);
    side.boxes = {{1.0, 0.20, 1.2, 0.40}}; // ~11 deg: inside the cone, seen by an edge ray
    CHECK(s.trueRange(side, sim::Pose{}, front, false) < 1.1);
    // Range limits: nothing in front for >4 m reads r_max, a box touching the sensor reads r_min.
    sim::Map open;
    open.arena = {-1, -3, 9, 3};
    CHECK(s.trueRange(open, sim::Pose{}, front) == s.r_max);
    sim::Map touch;
    touch.boxes = {{0.105, -0.1, 0.3, 0.1}};
    CHECK(s.trueRange(touch, sim::Pose{}, front) == s.r_min);
    // Noisy reads stay inside [r_min, r_max]; dropouts report r_max at about 2 %.
    std::mt19937 rng(7);
    int drops = 0;
    for (int i = 0; i < 5000; ++i) {
        const double r = s.measure(m, sim::Pose{}, front, rng);
        CHECK(r >= s.r_min && r <= s.r_max);
        if (r == s.r_max) ++drops;
    }
    CHECK(drops > 50 && drops < 150);
}

static void testDeterminism() {
    const sim::Map m = loadOrDie("map03");
    sim::RunConfig cfg;
    cfg.seed = 11;
    const sim::RunResult a = sim::runSim(m, cfg), b = sim::runSim(m, cfg);
    CHECK(a.traj.size() == b.traj.size());
    bool same = a.traj.size() == b.traj.size();
    for (size_t i = 0; same && i < a.traj.size(); ++i)
        same = a.traj[i].pose.x == b.traj[i].pose.x && a.traj[i].pose.y == b.traj[i].pose.y &&
               a.traj[i].pose.th == b.traj[i].pose.th;
    CHECK(same);
    cfg.seed = 12;
    const sim::RunResult c = sim::runSim(m, cfg);
    CHECK(c.traj.back().pose.y != a.traj.back().pose.y); // the seed matters
}

static void testRecordReplay() {
    const sim::Map m = loadOrDie("map05");
    const std::string path = std::string(ROVER_BUILD_DIR) + "/test_rec.csv";
    sim::RunConfig cfg;
    cfg.seed = 4;
    cfg.record = std::fopen(path.c_str(), "w");
    CHECK(cfg.record != nullptr);
    if (!cfg.record) return;
    sim::writeRecordHeader(cfg.record, m.name, cfg.seed, cfg.params);
    const sim::RunResult r = sim::runSim(m, cfg);
    std::fclose(cfg.record);
    const sim::ReplayResult ok = sim::replayFile(path, cfg.params);
    CHECK(ok.ok);
    CHECK(ok.rows == static_cast<long>(r.traj.size()));
    // Replay must notice a change: different gains are refused up front.
    RoverParams other;
    other.kp_head += 0.01f;
    CHECK(!sim::replayFile(path, other).ok);
}

static void testMap00() {
    const sim::Map m = loadOrDie("map00");
    for (uint32_t seed = 1; seed <= 5; ++seed) {
        sim::RunConfig cfg;
        cfg.seed = seed;
        const sim::RunResult r = sim::runSim(m, cfg);
        CHECK(r.metrics.success());
        CHECK(r.metrics.rmsLateral() < 0.10);
    }
}

static void testPopupReaction() {
    // A box appears 0.6 m ahead during straight cruise on the empty map. The front sonar is read
    // every 3rd tick (60 ms) and its echo lands one tick after the ping, so the response must come
    // 20..80 ms later; 100 ms leaves room for one noisy reading. Sweep one full round-robin cycle.
    const sim::Map m = loadOrDie("map00");
    double lo = 1.0, hi = 0.0;
    for (int i = 0; i < 12; ++i) {
        sim::RunConfig cfg;
        cfg.seed = 7;
        cfg.popup_t = 2.0 + 0.005 * i;
        const sim::Metrics r = sim::runSim(m, cfg).metrics;
        CHECK(!r.reactions.empty() && r.already == 0);
        if (r.reactions.empty()) continue;
        const double rx = r.reactions.front();
        CHECK(rx >= 0.020 && rx <= 0.100);
        lo = std::min(lo, rx);
        hi = std::max(hi, rx);
    }
    CHECK(hi - lo >= 0.040); // the sonar phase really varies across the sweep
    std::printf("pop-up reaction %.0f..%.0f ms over one sonar cycle\n", 1e3 * lo, 1e3 * hi);
}

static void testMapsLoad() {
    for (int i = 0; i < 10; ++i) {
        char name[8];
        std::snprintf(name, sizeof name, "map%02d", i);
        const sim::Map m = loadOrDie(name);
        CHECK(m.name == name);
        CHECK(std::fabs((m.arena.x1 - m.arena.x0) - 4.0) < 1e-9 && std::fabs((m.arena.y1 - m.arena.y0) - 1.6) < 1e-9);
        CHECK(m.goal_x == 3.5 && m.timeout == 30.0);
        CHECK(i == 0 ? m.boxes.empty() : !m.boxes.empty());
    }
}

int main() {
    testMixing();
    testCapAndBattery();
    testHysteresis();
    testHeadingHold();
    testMotorStep();
    testSonar();
    testDeterminism();
    testRecordReplay();
    testMap00();
    testMapsLoad();
    testPopupReaction();
    std::printf("%s (%d failures)\n", g_fail ? "FAILED" : "all tests passed", g_fail);
    return g_fail ? 1 : 0;
}
