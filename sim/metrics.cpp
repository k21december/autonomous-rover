#include "metrics.h"

#include <cmath>
#include <cstdio>

namespace sim {

double Metrics::rmsLateral() const { return n_y ? std::sqrt(sum_y2 / static_cast<double>(n_y)) : 0.0; }

void Metrics::physicsStep(double t, double obstacle_range, double y) {
    sum_y2 += y * y;
    sum_abs_y += std::fabs(y);
    ++n_y;
    if (armed_ && obstacle_range < d_trigger) {
        pending_ = t;
        armed_ = false;
    } else if (!armed_ && pending_ < 0 && obstacle_range > d_trigger + 0.10) {
        armed_ = true; // hysteresis: one hovering obstacle is one encounter
    }
}

void Metrics::controlOutput(double t, const rover::RoverDebug& dbg) {
    if (pending_ < 0) return;
    const bool left_cruise = dbg.mode != rover::Mode::CRUISE && dbg.mode != rover::Mode::CALIBRATE;
    const bool slowed = dbg.fwd < 0.8f * fwd_cruise; // forward speed dropped by more than 20 %
    if (left_cruise || slowed) {
        reactions.push_back(t - pending_);
        pending_ = -1.0;
    }
}

void Metrics::finish(double t) {
    time = t;
    if (pending_ >= 0) ++missed;
}

std::string Metrics::summary() const {
    char buf[96];
    std::string s;
    std::snprintf(buf, sizeof buf, "success=%d collision=%d timeout=%d time=%.2fs rms_lat=%.3fm reactions_ms=[",
                  success() ? 1 : 0, collision ? 1 : 0, timeout ? 1 : 0, time, rmsLateral());
    s = buf;
    for (size_t i = 0; i < reactions.size(); ++i) {
        std::snprintf(buf, sizeof buf, "%s%.0f", i ? "," : "", reactions[i] * 1000.0);
        s += buf;
    }
    std::snprintf(buf, sizeof buf, "] missed=%d", missed);
    return s + buf;
}

} // namespace sim
