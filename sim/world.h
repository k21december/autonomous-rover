// Desktop-only simulator: maps, geometry, noisy plant models.
// Physics in double; only the controller (core/) is float.
#pragma once
#include <cstdint>
#include <random>
#include <string>
#include <vector>

namespace sim {

struct Box { double x0, y0, x1, y1; }; // axis-aligned, x0 < x1, y0 < y1

struct Map {
    std::string name;
    Box arena{-0.12, -0.8, 3.88, 0.8}; // inner wall faces, 4.0 x 1.6 m
    std::vector<Box> boxes;
    double goal_x = 3.5;              // m, goal line, crossed by the front bumper centre
    double timeout = 30.0;            // s
};

// Reads the tiny JSON schema used by sim/maps/*.json. Returns false and sets err on failure.
bool loadMap(const std::string& path, Map& m, std::string& err);

struct Pose { double x = 0, y = 0, th = 0; };

// Robot body: 0.20 m long x 0.15 m wide rectangle centred on the pose.
constexpr double kBodyLength = 0.20;
constexpr double kBodyWidth = 0.15;

// Distance along a ray to the first box face (and the arena walls if walls=true).
// Returns +inf when nothing is hit.
double rayCast(const Map& m, double ox, double oy, double ang, bool walls);
bool collides(const Map& m, const Pose& p);

// ---- models ----

struct MotorModel {
    double tau = 0.10;        // s, first-order lag (motor + share of chassis inertia)
    double v_dead = 0.6;      // V, applied voltage below which static friction wins
    double v_free = 0.85;     // m/s wheel rim speed at v_nominal
    double v_nominal = 7.4;   // V
    double gain = 1.0;        // per-motor mismatch, drawn from U(0.95, 1.05)
    double r_winding = 4.0;   // ohm
    double v = 0.0;           // m/s, current wheel rim speed

    double steadyState(double duty, double vbat) const;
    void step(double duty, double vbat, double dt);
    double current(double duty, double vbat) const; // A, drawn from the battery
};

struct SonarMount { double x, y, ang; }; // body frame, ang CCW from forward

struct SonarModel {
    double half_cone = 15.0 * 3.14159265358979 / 180.0;
    int rays = 7;
    double r_min = 0.02, r_max = 4.0;
    double noise_abs = 0.01, noise_rel = 0.01; // sigma = 1 cm + 1 % of range
    double p_dropout = 0.02;                   // reports r_max
    // Noise-free nearest hit inside the cone, clamped to [r_min, r_max].
    double trueRange(const Map& m, const Pose& p, const SonarMount& s, bool walls = true) const;
    // *dropped (if given) is set to whether this read was a dropout.
    double measure(const Map& m, const Pose& p, const SonarMount& s, std::mt19937& rng, bool* dropped = nullptr) const;
};

extern const SonarMount kSonarMounts[3]; // left, front, right

// TF-Luna single-point lidar (docs/facts.md F4, F7). Narrow beam, so it misses what the sonar cone catches off-axis.
struct LidarModel {
    double half_fov = 1.0 * 3.14159265358979 / 180.0; // F7: FoV 2 deg
    int rays = 5;
    double r_min = 0.2, r_max = 8.0; // F7
    double period = 0.01;            // s, F4: 100 Hz factory default
    // Noise-free nearest hit inside the beam (walls included), not clamped; +inf when nothing is hit.
    double trueRange(const Map& m, const Pose& p, const SonarMount& s) const;
    // sigma = max(3 cm, 1 % of range). Assumed: the manual's +-6 cm / +-2 % read as 2 sigma.
    // Under r_min returns 0, the same "unreliable" value the firmware HAL reports.
    double measure(const Map& m, const Pose& p, const SonarMount& s, std::mt19937& rng) const;
};

extern const SonarMount kLidarMount; // front centre, beside the front sonar, looking straight ahead

} // namespace sim
