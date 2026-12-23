#include "world.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

namespace sim {

const SonarMount kSonarMounts[3] = {
    {0.09, 0.05, 30.0 * M_PI / 180.0},  // left
    {0.10, 0.00, 0.0},                  // front
    {0.09, -0.05, -30.0 * M_PI / 180.0} // right
};

const SonarMount kLidarMount = {0.10, 0.0, 0.0};

namespace {

// Numbers following "key": a single number, or every number inside its [...] (any nesting).
bool numbersFor(const std::string& txt, const std::string& key, std::vector<double>& out) {
    out.clear();
    size_t pos = txt.find("\"" + key + "\"");
    if (pos == std::string::npos) return false;
    pos = txt.find(':', pos);
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < txt.size() && std::isspace(static_cast<unsigned char>(txt[pos]))) ++pos;
    if (pos >= txt.size()) return false;
    if (txt[pos] != '[') {
        char* end = nullptr;
        double v = std::strtod(txt.c_str() + pos, &end);
        if (end == txt.c_str() + pos) return false;
        out.push_back(v);
        return true;
    }
    int depth = 0;
    for (; pos < txt.size(); ++pos) {
        char c = txt[pos];
        if (c == '[') ++depth;
        else if (c == ']') { if (--depth == 0) return true; }
        else if (c == '-' || c == '.' || std::isdigit(static_cast<unsigned char>(c))) {
            char* end = nullptr;
            out.push_back(std::strtod(txt.c_str() + pos, &end));
            pos = static_cast<size_t>(end - txt.c_str()) - 1;
        }
    }
    return false; // unbalanced
}

bool stringFor(const std::string& txt, const std::string& key, std::string& out) {
    size_t pos = txt.find("\"" + key + "\"");
    if (pos == std::string::npos) return false;
    size_t a = txt.find('"', txt.find(':', pos) + 1);
    size_t b = txt.find('"', a + 1);
    if (a == std::string::npos || b == std::string::npos) return false;
    out = txt.substr(a + 1, b - a - 1);
    return true;
}

// Ray vs axis-aligned box (slab method). Ray starts outside or inside.
double rayBox(const Box& b, double ox, double oy, double dx, double dy) {
    const double inf = std::numeric_limits<double>::infinity();
    double tmin = -inf, tmax = inf;
    const double o[2] = {ox, oy}, d[2] = {dx, dy}, lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1};
    for (int i = 0; i < 2; ++i) {
        if (std::fabs(d[i]) < 1e-12) {
            if (o[i] < lo[i] || o[i] > hi[i]) return inf;
        } else {
            double t1 = (lo[i] - o[i]) / d[i], t2 = (hi[i] - o[i]) / d[i];
            if (t1 > t2) std::swap(t1, t2);
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
        }
    }
    if (tmax < tmin || tmax < 0) return inf;
    return tmin >= 0 ? tmin : 0.0; // origin inside the box: range 0
}

// Ray from inside the arena to its walls.
double rayArena(const Box& a, double ox, double oy, double dx, double dy) {
    double t = std::numeric_limits<double>::infinity();
    if (dx > 1e-12) t = std::min(t, (a.x1 - ox) / dx);
    if (dx < -1e-12) t = std::min(t, (a.x0 - ox) / dx);
    if (dy > 1e-12) t = std::min(t, (a.y1 - oy) / dy);
    if (dy < -1e-12) t = std::min(t, (a.y0 - oy) / dy);
    return std::max(t, 0.0);
}

void corners(const Pose& p, double cx[4], double cy[4]) {
    const double hl = kBodyLength / 2, hw = kBodyWidth / 2, c = std::cos(p.th), s = std::sin(p.th);
    const double lx[4] = {hl, hl, -hl, -hl}, ly[4] = {hw, -hw, -hw, hw};
    for (int i = 0; i < 4; ++i) {
        cx[i] = p.x + c * lx[i] - s * ly[i];
        cy[i] = p.y + s * lx[i] + c * ly[i];
    }
}

// Separating-axis test: oriented robot rectangle vs axis-aligned box.
bool rectHitsBox(const Pose& p, const double cx[4], const double cy[4], const Box& b) {
    // box axes (x, y)
    if (*std::max_element(cx, cx + 4) < b.x0 || *std::min_element(cx, cx + 4) > b.x1) return false;
    if (*std::max_element(cy, cy + 4) < b.y0 || *std::min_element(cy, cy + 4) > b.y1) return false;
    // robot axes
    const double ax[2][2] = {{std::cos(p.th), std::sin(p.th)}, {-std::sin(p.th), std::cos(p.th)}};
    const double half[2] = {kBodyLength / 2, kBodyWidth / 2};
    const double bx[4] = {b.x0, b.x1, b.x1, b.x0}, by[4] = {b.y0, b.y0, b.y1, b.y1};
    for (int k = 0; k < 2; ++k) {
        const double c = ax[k][0] * p.x + ax[k][1] * p.y;
        double lo = 1e9, hi = -1e9;
        for (int i = 0; i < 4; ++i) {
            const double v = ax[k][0] * bx[i] + ax[k][1] * by[i];
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        if (hi < c - half[k] || lo > c + half[k]) return false;
    }
    return true;
}

} // namespace

bool loadMap(const std::string& path, Map& m, std::string& err) {
    std::ifstream f(path);
    if (!f) { err = "cannot open " + path; return false; }
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string txt = ss.str();
    m = Map{};
    std::vector<double> v;
    if (!stringFor(txt, "name", m.name)) { err = "missing name"; return false; }
    if (!numbersFor(txt, "arena", v) || v.size() != 4) { err = "arena must be [x0,y0,x1,y1]"; return false; }
    m.arena = {v[0], v[1], v[2], v[3]};
    if (!numbersFor(txt, "goal_x", v) || v.size() != 1) { err = "missing goal_x"; return false; }
    m.goal_x = v[0];
    if (!numbersFor(txt, "timeout_s", v) || v.size() != 1) { err = "missing timeout_s"; return false; }
    m.timeout = v[0];
    if (!numbersFor(txt, "boxes", v) || v.size() % 4 != 0) { err = "boxes must be a list of [x0,y0,x1,y1]"; return false; }
    for (size_t i = 0; i < v.size(); i += 4) {
        Box b{v[i], v[i + 1], v[i + 2], v[i + 3]};
        if (!(b.x0 < b.x1 && b.y0 < b.y1)) { err = "box with x0>=x1 or y0>=y1"; return false; }
        m.boxes.push_back(b);
    }
    if (!(m.arena.x0 < 0 && m.arena.x1 > m.goal_x && m.arena.y0 < 0 && m.arena.y1 > 0)) {
        err = "start or goal outside the arena";
        return false;
    }
    if (collides(m, Pose{})) { err = "start pose collides"; return false; }
    return true;
}

double rayCast(const Map& m, double ox, double oy, double ang, bool walls) {
    const double dx = std::cos(ang), dy = std::sin(ang);
    double t = walls ? rayArena(m.arena, ox, oy, dx, dy) : std::numeric_limits<double>::infinity();
    for (const Box& b : m.boxes) t = std::min(t, rayBox(b, ox, oy, dx, dy));
    return t;
}

bool collides(const Map& m, const Pose& p) {
    double cx[4], cy[4];
    corners(p, cx, cy);
    for (int i = 0; i < 4; ++i)
        if (cx[i] <= m.arena.x0 || cx[i] >= m.arena.x1 || cy[i] <= m.arena.y0 || cy[i] >= m.arena.y1) return true;
    for (const Box& b : m.boxes)
        if (rectHitsBox(p, cx, cy, b)) return true;
    return false;
}

double MotorModel::steadyState(double duty, double vbat) const {
    const double va = duty * vbat;
    if (std::fabs(va) < v_dead) return 0.0;
    return gain * v_free * va / v_nominal;
}

void MotorModel::step(double duty, double vbat, double dt) {
    v += (steadyState(duty, vbat) - v) * (1.0 - std::exp(-dt / tau)); // exact for constant input
}

double MotorModel::current(double duty, double vbat) const {
    // DC motor: I = (V - back-EMF) / R, back-EMF proportional to speed. Battery
    // current is roughly |duty| x motor current for a PWM bridge.
    const double ke = v_nominal / v_free; // V per (m/s)
    const double va = duty * vbat;
    const double i_motor = (va - ke * v / gain) / r_winding;
    return std::max(0.0, std::fabs(duty) * (va >= 0 ? i_motor : -i_motor));
}

double SonarModel::trueRange(const Map& m, const Pose& p, const SonarMount& s, bool walls) const {
    const double c = std::cos(p.th), sn = std::sin(p.th);
    const double ox = p.x + c * s.x - sn * s.y, oy = p.y + sn * s.x + c * s.y;
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < rays; ++i) {
        const double a = p.th + s.ang - half_cone + 2.0 * half_cone * i / (rays - 1);
        best = std::min(best, rayCast(m, ox, oy, a, walls));
    }
    return std::clamp(best, r_min, r_max);
}

double SonarModel::measure(const Map& m, const Pose& p, const SonarMount& s, std::mt19937& rng, bool* dropped) const {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::normal_distribution<double> n(0.0, 1.0);
    const double drop = u(rng), z = n(rng); // always draw both: fixed RNG consumption per call
    if (dropped) *dropped = drop < p_dropout;
    if (drop < p_dropout) return r_max;
    const double r = trueRange(m, p, s);
    return std::clamp(r + z * (noise_abs + noise_rel * r), r_min, r_max);
}

double LidarModel::trueRange(const Map& m, const Pose& p, const SonarMount& s) const {
    const double c = std::cos(p.th), sn = std::sin(p.th);
    const double ox = p.x + c * s.x - sn * s.y, oy = p.y + sn * s.x + c * s.y;
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < rays; ++i)
        best = std::min(best, rayCast(m, ox, oy, p.th + s.ang - half_fov + 2.0 * half_fov * i / (rays - 1), true));
    return best;
}

double LidarModel::measure(const Map& m, const Pose& p, const SonarMount& s, std::mt19937& rng) const {
    std::normal_distribution<double> n(0.0, 1.0);
    const double z = n(rng); // drawn before any early return: fixed RNG consumption per call
    const double r = trueRange(m, p, s);
    if (r < r_min) return 0.0;
    return std::clamp(r + z * std::max(0.03, 0.01 * r), r_min, r_max);
}

} // namespace sim
