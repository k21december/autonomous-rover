#include "rover/control_step.h"

#include <cmath>
#include <cstring>

namespace rover {
namespace {

constexpr float kNoEcho = 4.0f; // m, what an unseen sensor is assumed to read
// TF-Luna rated range (docs/facts.md F7). Sensor limits, not tunables, so they are not in RoverParams
// (that keeps params_fnv unchanged and v1 logs still replay).
constexpr float kLidarMin = 0.20f;
constexpr float kLidarMax = 8.0f;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float minf(float a, float b) { return a < b ? a : b; }
float absf(float v) { return v < 0.0f ? -v : v; }

void setMode(RoverState& st, Mode m) {
    st.mode = m;
    st.mode_time = 0.0f;
}

void enterAvoid(RoverState& st, int32_t dir) {
    setMode(st, dir > 0 ? Mode::AVOID_LEFT : Mode::AVOID_RIGHT);
    st.approach_heading = st.heading; // BACKUP reverses along this
    st.avoid_locked = false; // first turn in place until the front reads clear
    st.avoid_dist = 0.0f;
    st.last_avoid_dir = dir;
}

// Pick the side with more room. Ties (within 5 cm) keep the previous choice,
// or head back toward the reference line, so the robot does not dither.
int32_t chooseDir(const RoverState& st, float left, float right) {
    if (left > right + 0.05f) return +1;
    if (right > left + 0.05f) return -1;
    if (st.last_avoid_dir != 0) return st.last_avoid_dir;
    return st.lateral > 0.0f ? -1 : +1;
}

} // namespace

void mixWheels(float fwd, float turn, float vbat, const RoverParams& p, float duty[MOTOR_COUNT]) {
    const float scale = p.v_nominal / (vbat > p.vbat_min ? vbat : p.vbat_min);
    const float limit = p.max_duty / scale; // largest |wheel| in nominal units
    turn = clampf(turn, -limit, limit);     // turn keeps priority...
    const float room = limit - absf(turn);
    fwd = clampf(fwd, -room, room);         // ...forward speed gives way
    const float left = clampf((fwd - turn) * scale, -p.max_duty, p.max_duty);
    const float right = clampf((fwd + turn) * scale, -p.max_duty, p.max_duty);
    duty[FL] = left;
    duty[RL] = left;
    duty[FR] = right;
    duty[RR] = right;
}

uint32_t paramsHash(const RoverParams& p) {
    static_assert(sizeof(RoverParams) % sizeof(float) == 0, "RoverParams must be all floats");
    unsigned char bytes[sizeof p];
    std::memcpy(bytes, &p, sizeof p);
    uint32_t h = 2166136261u;
    for (unsigned char b : bytes) h = (h ^ b) * 16777619u;
    return h;
}

MotorCommands controlStep(const RoverInputs& in, RoverState& st, const RoverParams& p) {
    MotorCommands out{};
    const float dt = (in.dt > 0.0f && in.dt < 0.2f) ? in.dt : 0.0f; // reject glitches
    const float gz = std::isfinite(in.gyro_z) ? in.gyro_z : 0.0f;
    st.t += dt;
    st.mode_time += dt;

    for (int i = 0; i < SONAR_COUNT; ++i) {
        const float r = in.range_m[i];
        if (!in.range_fresh[i] || !std::isfinite(r) || r <= 0.0f) continue;
        st.range_prev[i] = st.range_seen[i] ? st.range_last[i] : r;
        st.range_last[i] = r;
        st.range_filt[i] = minf(st.range_prev[i], r); // one max-range dropout cannot clear an obstacle
        st.range_seen[i] = true;
    }
    const float left = st.range_seen[SONAR_LEFT] ? st.range_filt[SONAR_LEFT] : kNoEcho;
    float front = st.range_seen[SONAR_FRONT] ? st.range_filt[SONAR_FRONT] : kNoEcho;
    // Lidar: 2 deg beam at 100 Hz vs a 15 deg sonar cone read every 60 ms. Take the nearer of the two,
    // but only for a frame that arrived this tick and is inside the rated range (0 = unreliable frame).
    // Not latched: a stale lidar value never holds the front range down.
    const float lidar = in.lidar_m;
    const bool lidar_ok = in.lidar_fresh && std::isfinite(lidar) && lidar >= kLidarMin && lidar <= kLidarMax;
    const float sonar_front = front;
    if (lidar_ok) front = minf(front, lidar);
    const float right = st.range_seen[SONAR_RIGHT] ? st.range_filt[SONAR_RIGHT] : kNoEcho;

    if (st.mode == Mode::CALIBRATE) {
        if (st.t < p.calib_time) {
            st.bias_sum += gz;
            st.bias_n += 1;
            mixWheels(0.0f, 0.0f, in.vbat, p, out.duty);
            out.dbg = {st.mode, st.heading, st.lateral, 0.0f, 0.0f};
            return out;
        }
        st.gyro_bias = st.bias_n > 0 ? st.bias_sum / static_cast<float>(st.bias_n) : 0.0f;
        setMode(st, Mode::CRUISE);
        st.commit_left = 0.0f;
    }

    const float rate = gz - st.gyro_bias;
    st.heading += rate * dt;

    // ---- mode transitions ----
    const bool avoiding = st.mode == Mode::AVOID_LEFT || st.mode == Mode::AVOID_RIGHT;
    if (st.mode == Mode::CRUISE) {
        if (front < p.d_backup) {
            st.approach_heading = st.heading;
            setMode(st, Mode::BACKUP);
        } else if (front < p.d_avoid_enter) {
            // no dwell here: exit needs the obstacle-side sonar > 0.65 m for 0.2 m of travel,
            // so a front range hovering at 0.40 m cannot make the mode flip back and forth.
            enterAvoid(st, chooseDir(st, left, right));
        } else if (st.mode_time >= p.cruise_min_time) {
            if (left < p.d_side_enter) enterAvoid(st, -1);
            else if (right < p.d_side_enter) enterAvoid(st, +1);
        }
    } else if (avoiding) {
        // After turning away, the sonar on the obstacle side looks roughly along
        // the line, so it is the one that says whether the obstacle is passed.
        const float obstacle_side = st.mode == Mode::AVOID_LEFT ? right : left;
        const float dir = st.mode == Mode::AVOID_LEFT ? 1.0f : -1.0f;
        const bool at_limit = dir * st.heading >= p.avoid_heading_max;
        if (!st.avoid_locked && front > p.d_front_clear) {
            // found a clear direction: hold it, plus a margin for the body width
            st.avoid_locked = true;
            st.avoid_target = clampf(st.heading + dir * p.avoid_margin, -p.avoid_heading_max, p.avoid_heading_max);
        } else if (st.avoid_locked && front < p.d_avoid_enter) {
            st.avoid_locked = false; // blocked again: resume turning
        }
        // Timed out, but sonar and lidar both read clear ahead and the turn is not pinned at its limit:
        // the obstacle-side sonar keeps seeing the next box (clutter), the path itself is open. Reversing
        // blind (no rear sensor) is then the riskier move, so resume CRUISE with the parallel commit.
        // Needs the lidar's independent confirmation: with the sonar alone (v1) this stays a BACKUP.
        const bool clear_confirmed = lidar_ok && lidar > p.d_front_clear && sonar_front > p.d_front_clear;
        if (st.mode_time > p.avoid_max_time && clear_confirmed && !at_limit) {
            setMode(st, Mode::CRUISE);
            st.commit_left = p.d_commit;
        }
        // turned as far as allowed and still blocked, too close, or taking too long: back up
        else if (front < p.d_backup || st.mode_time > p.avoid_max_time || (!st.avoid_locked && at_limit)) {
            setMode(st, Mode::BACKUP);
        } else if (obstacle_side <= p.d_avoid_exit) {
            st.avoid_dist = 0.0f; // not clear yet: restart the clear-distance count
        } else if (st.mode_time >= p.avoid_min_time && st.avoid_dist >= p.d_clear) {
            setMode(st, Mode::CRUISE);
            st.commit_left = p.d_commit; // drive parallel to the line before turning back
        }
    } else if (st.mode == Mode::BACKUP) {
        if ((st.mode_time >= p.backup_time && front > p.d_backup_clear) || st.mode_time >= p.backup_max_time) {
            // side with more room; on a tie, not the side that just ended in BACKUP
            st.last_avoid_dir = -st.last_avoid_dir;
            const int32_t dir = chooseDir(st, left, right);
            const float heading_in = st.approach_heading;
            enterAvoid(st, dir);
            // After backing up the front reads clear straight ahead, so a scan would
            // lock onto the same blocked path. Escape at the steepest allowed heading.
            st.approach_heading = heading_in;
            st.avoid_locked = true;
            st.avoid_target = static_cast<float>(dir) * p.avoid_heading_max;
        }
    }

    // ---- commands for the current mode ----
    float fwd = 0.0f;
    float psi_ref = st.heading;
    switch (st.mode) {
    case Mode::CRUISE: {
        const float frac = clampf((front - p.d_stop) / (p.d_slow - p.d_stop), p.fwd_min_frac, 1.0f);
        fwd = p.fwd_cruise * frac;
        psi_ref = st.commit_left > 0.0f ? 0.0f : clampf(-p.k_lat * st.lateral, -p.psi_max, p.psi_max);
        break;
    }
    case Mode::AVOID_LEFT:
    case Mode::AVOID_RIGHT:
        if (st.avoid_locked) {
            psi_ref = st.avoid_target;
            fwd = p.fwd_avoid; // may become a pivot below
        } else {
            const float lead = st.mode == Mode::AVOID_LEFT ? p.scan_lead : -p.scan_lead;
            psi_ref = st.heading + lead; // turn in place (unclamped: a clamp near the limit stalls in the deadband)
        }
        break;
    case Mode::BACKUP:
        // Reverse along the heading we approached on: the way we came is the only
        // space known to be free. Turn back to it in place first if far off.
        psi_ref = st.approach_heading;
        fwd = absf(psi_ref - st.heading) > p.pivot_err ? 0.0f : p.fwd_backup;
        break;
    case Mode::CALIBRATE:
        break;
    }
    if (st.mode == Mode::CRUISE || ((st.mode == Mode::AVOID_LEFT || st.mode == Mode::AVOID_RIGHT) && st.avoid_locked)) {
        // side push: steer away from anything closer than d_side on either side
        if (left < p.d_side) psi_ref -= p.k_side * (p.d_side - left);
        if (right < p.d_side) psi_ref += p.k_side * (p.d_side - right);
    }
    // AVOID: pivot in place while far from the (side-pushed) heading reference
    if ((st.mode == Mode::AVOID_LEFT || st.mode == Mode::AVOID_RIGHT) && absf(psi_ref - st.heading) > p.pivot_err)
        fwd = 0.0f;
    const float turn = clampf(p.kp_head * (psi_ref - st.heading) - p.kd_head * rate, -p.turn_max, p.turn_max);

    // dead reckoning from the command (no encoders on TT motors)
    const float v = fwd * p.v_per_duty;
    st.lateral += v * std::sin(st.heading) * dt;
    const float dx = v * std::cos(st.heading) * dt;
    if (st.mode == Mode::CRUISE && st.commit_left > 0.0f) st.commit_left -= dx;
    if (st.mode == Mode::AVOID_LEFT || st.mode == Mode::AVOID_RIGHT) st.avoid_dist += absf(v) * dt;

    mixWheels(fwd, turn, in.vbat, p, out.duty);
    out.dbg = {st.mode, st.heading, st.lateral, fwd, turn};
    return out;
}

} // namespace rover
