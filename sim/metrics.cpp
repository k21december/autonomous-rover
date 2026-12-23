#include "metrics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace sim {

double Metrics::rmsLateral() const { return n_y ? std::sqrt(sum_y2 / static_cast<double>(n_y)) : 0.0; }

void Metrics::physicsStep(double t, double front_range, double side_range, double y) {
    sum_y2 += y * y;
    sum_abs_y += std::fabs(y);
    ++n_y;
    if (armed_ && front_range < d_slow) {
        armed_ = false;
        if (responding_) ++already; // nothing to react to: the last output is already slowed/avoiding
        else pending_ = t;
    } else if (!armed_ && pending_ < 0 && front_range > d_slow + 0.10) {
        armed_ = true; // hysteresis: one hovering obstacle is one encounter
    }
    // Side-cone passes: the controller is not meant to slow for these, so they are only counted.
    if (!side_active_ && side_range < d_slow) {
        side_active_ = true;
        side_front_ = false;
    }
    if (side_active_ && front_range < d_slow) side_front_ = true;
    if (side_active_ && side_range > d_slow + 0.10) {
        side_active_ = false;
        if (!side_front_) ++side_only;
    }
}

void Metrics::controlOutput(double t, const rover::RoverDebug& dbg) {
    // CRUISE commands exactly fwd_cruise until the filtered front range drops below d_slow,
    // so any lower fwd (or leaving CRUISE) is the controller's first response.
    responding_ = (dbg.mode != rover::Mode::CRUISE && dbg.mode != rover::Mode::CALIBRATE) || dbg.fwd < fwd_cruise;
    if (pending_ >= 0 && responding_) {
        // Both times sit on the 1 ms physics grid; round to 1 us so float drift in t (summed per step)
        // does not turn 25 ms into 25.0000000000017 ms. Clamp: an output never precedes its encounter.
        reactions.push_back(std::max(0.0, std::round((t - pending_) * 1e6) / 1e6));
        pending_ = -1.0;
    }
}

void Metrics::finish(double t) {
    time = t;
    if (pending_ >= 0) ++missed;
    if (side_active_ && !side_front_) ++side_only;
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
    std::snprintf(buf, sizeof buf, "] missed=%d already=%d side_only=%d", missed, already, side_only);
    return s + buf;
}

} // namespace sim
