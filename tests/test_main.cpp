// Unit tests. Plain CHECK macro instead of a framework: one file, no dependency.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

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
    // A box appears 0.6 m ahead during straight cruise on the empty map. v2: the lidar (100 Hz, the
    // larger of the ~2 frames per 20 ms tick) sees it first, so the response comes in the first or
    // second tick after the box appears. Approved window 10..25 ms (Krishaan, Dec 22: the lidar
    // changed this timing on purpose); an earlier edit had written 10..40 ms. Set back to 10..25 ms
    // on his instruction, and not widened if measurements exceed 25 ms.
    // (v1 sonar-only window was 20..100 ms.)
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
        CHECK(rx >= 0.010 && rx <= 0.025);
        lo = std::min(lo, rx);
        hi = std::max(hi, rx);
    }
    CHECK(hi - lo >= 0.010); // the lidar/tick phase really varies across the 55 ms sweep
    std::printf("pop-up reaction %.0f..%.0f ms over the 55 ms sweep\n", 1e3 * lo, 1e3 * hi);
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

static void testLidarModel() {
    sim::LidarModel L;
    const sim::SonarMount& at = sim::kLidarMount;
    // Under 0.2 m the real sensor is unreliable: report 0, like the firmware HAL.
    sim::Map touch;
    touch.boxes = {{0.25, -0.1, 0.4, 0.1}}; // 0.15 m from the lidar
    std::mt19937 rng(5);
    CHECK(L.measure(touch, sim::Pose{}, at, rng) == 0.0);
    // Box straight ahead at 1.0 m: within 4 sigma of the truth.
    sim::Map ahead;
    ahead.boxes = {{1.1, -0.1, 1.3, 0.1}};
    CHECK(std::fabs(L.trueRange(ahead, sim::Pose{}, at) - 1.0) < 1e-9);
    CHECK(std::fabs(L.measure(ahead, sim::Pose{}, at, rng) - 1.0) < 4 * 0.03);
    // Box ~6 deg off-axis: outside the 2 deg beam (lidar sees the far wall), inside the sonar cone.
    sim::Map off;
    off.boxes = {{1.1, 0.08, 1.3, 0.16}}; // atan(0.08/1.0) = 4.6 deg to its near edge
    CHECK(L.trueRange(off, sim::Pose{}, at) > 3.0);
    CHECK(sim::SonarModel{}.trueRange(off, sim::Pose{}, sim::kSonarMounts[1], false) < 1.05);
    // Noise std at 1 m is the 3 cm floor; reads stay in [r_min, r_max].
    double sum = 0, sum2 = 0;
    const int n = 20000;
    for (int i = 0; i < n; ++i) {
        const double r = L.measure(ahead, sim::Pose{}, at, rng);
        CHECK(r >= L.r_min && r <= L.r_max);
        sum += r;
        sum2 += r * r;
    }
    const double mean = sum / n, sd = std::sqrt(sum2 / n - mean * mean);
    CHECK(std::fabs(mean - 1.0) < 0.002);
    CHECK(std::fabs(sd - 0.03) < 0.002);
}

// Runs map05 seed 4 with a record and returns the lidar_fresh column (empty if missing).
static std::vector<int> lidarFreshColumn(bool lidar, sim::RunResult* out) {
    const sim::Map m = loadOrDie("map05");
    sim::RunConfig cfg;
    cfg.seed = 4;
    cfg.lidar = lidar;
    cfg.record = std::tmpfile();
    std::vector<int> fresh;
    if (!cfg.record) return fresh;
    sim::writeRecordHeader(cfg.record, m.name, cfg.seed, cfg.params);
    *out = sim::runSim(m, cfg);
    std::rewind(cfg.record);
    char line[1024];
    int col = -1;
    while (std::fgets(line, sizeof line, cfg.record)) {
        if (line[0] == '#') continue;
        std::vector<std::string> c;
        std::string cell;
        for (const char* q = line; *q && *q != '\n'; ++q) {
            if (*q == ',') { c.push_back(cell); cell.clear(); } else cell += *q;
        }
        c.push_back(cell);
        if (col < 0) { // column-name line
            col = static_cast<int>(std::find(c.begin(), c.end(), "lidar_fresh") - c.begin());
            if (col == static_cast<int>(c.size())) break;
            continue;
        }
        fresh.push_back(c.at(col) == "1");
    }
    std::fclose(cfg.record);
    return fresh;
}

static void testLidarInRun() {
    sim::RunResult on, off;
    const std::vector<int> f_on = lidarFreshColumn(true, &on), f_off = lidarFreshColumn(false, &off);
    CHECK(!f_on.empty() && f_on.size() == on.traj.size());
    // 100 Hz frames, 50 Hz ticks: two frames per tick, so every tick after the first is fresh.
    CHECK(!f_on.empty() && f_on[0] == 0);
    long fresh = 0;
    for (int x : f_on) fresh += x;
    CHECK(fresh == static_cast<long>(f_on.size()) - 1);
    // Lidar off: never fresh.
    CHECK(!f_off.empty() && std::count(f_off.begin(), f_off.end(), 1) == 0);
    // The lidar has its own RNG, so the sonar/plant stream is untouched: the two runs agree exactly
    // until the controller first acts on the lidar, i.e. at least through calibration (robot still).
    // Full v1 equivalence of lidar-off is checked against results/bench_v1.json (bench_v1_reproduces).
    bool same = on.traj.size() > 25 && off.traj.size() > 25;
    for (size_t i = 0; same && i < 25; ++i)
        same = on.traj[i].pose.x == off.traj[i].pose.x && on.traj[i].pose.th == off.traj[i].pose.th;
    CHECK(same);
    // Determinism with the lidar on.
    sim::RunResult again;
    CHECK(lidarFreshColumn(true, &again) == f_on);
    CHECK(again.traj.size() == on.traj.size() && again.traj.back().pose.y == on.traj.back().pose.y);
}

// controlStep: front = min(sonar, lidar) only for a fresh lidar frame inside 0.2-8 m.
static void testLidarFront() {
    RoverParams p;
    auto run = [&](float lidar_m, bool fresh) {
        RoverState st{};
        MotorCommands out{};
        for (int k = 0; k < 40; ++k) { // past calibration, sonar front reads 2 m
            RoverInputs in = inputs(2.0f, 2.0f, 2.0f, k % 3);
            in.lidar_m = lidar_m;
            in.lidar_fresh = fresh;
            out = controlStep(in, st, p);
        }
        return out.dbg;
    };
    const RoverDebug clear = run(0.0f, false);
    CHECK(clear.mode == Mode::CRUISE && clear.fwd == p.fwd_cruise);
    CHECK(run(0.30f, true).mode == Mode::AVOID_LEFT || run(0.30f, true).mode == Mode::AVOID_RIGHT); // lidar alone triggers AVOID
    CHECK(run(0.60f, true).fwd < p.fwd_cruise);                       // and slows the cruise
    CHECK(run(0.30f, false).mode == Mode::CRUISE);                    // stale frame ignored
    CHECK(run(0.0f, true).mode == Mode::CRUISE);                      // unreliable frame (0) ignored
    CHECK(run(0.15f, true).mode == Mode::CRUISE);                     // under the 0.2 m minimum ignored
    CHECK(run(NAN, true).mode == Mode::CRUISE);
    CHECK(run(5.0f, true).fwd == p.fwd_cruise);                       // farther than sonar: sonar wins
}

// AVOID timeout: with sonar and lidar both reading clear ahead (and not at the turn limit) the rover
// resumes CRUISE instead of reversing blind; with the sonar alone it still backs up (v1 behaviour).
static void testAvoidTimeoutConfirmed() {
    RoverParams p;
    auto leaveAvoid = [&](bool lidar_after) {
        RoverState st{};
        for (int k = 0; k < 400; ++k) { // side sonars at 0.4 m keep the obstacle side "not clear"
            RoverInputs in = inputs(0.4f, 2.0f, 0.4f, k % 3);
            in.lidar_m = k == 40 ? 0.30f : 1.0f;      // one close frame at k = 40 starts AVOID
            in.lidar_fresh = k <= 40 || lidar_after;
            const Mode m = controlStep(in, st, p).dbg.mode;
            if (k > 40 && m != Mode::AVOID_LEFT && m != Mode::AVOID_RIGHT) return std::make_pair(m, st.t);
        }
        return std::make_pair(Mode::CALIBRATE, 0.0f);
    };
    const auto with = leaveAvoid(true), without = leaveAvoid(false);
    CHECK(with.first == Mode::CRUISE);
    CHECK(without.first == Mode::BACKUP);
    CHECK(with.second > 0.82f + p.avoid_max_time - 0.05f && std::fabs(with.second - without.second) < 1e-6f);
}

int main() {
    testLidarFront();
    testAvoidTimeoutConfirmed();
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
    testLidarModel();
    testLidarInRun();
    std::printf("%s (%d failures)\n", g_fail ? "FAILED" : "all tests passed", g_fail);
    return g_fail ? 1 : 0;
}
