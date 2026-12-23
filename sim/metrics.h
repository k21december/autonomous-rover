// Run metrics. Definitions are copied into README "Metrics definitions".
#pragma once
#include <string>
#include <vector>

#include "rover/control_step.h"

namespace sim {

struct Metrics {
    // inputs
    float d_slow = 0.80f;     // m, from RoverParams::d_slow (front range where the controller starts slowing)
    float fwd_cruise = 0.55f; // nominal-duty units, from RoverParams::fwd_cruise

    // results
    bool goal = false, collision = false, timeout = false;
    double time = 0.0;          // s, simulated time at the end of the run
    double sum_y2 = 0.0;        // sum of true y^2 over physics steps
    double sum_abs_y = 0.0;     // sum of true |y| over physics steps
    long n_y = 0;
    std::vector<double> reactions; // s, one per front-cone encounter that got a response, >= 0
    int missed = 0;                // front encounters still unanswered when the run ended
    int already = 0;               // front encounters that began with the controller already responding
    int side_only = 0;             // side-cone passes with no front encounter: counted, not reactions
    // Sonar read quality (PLAN_V2 "Noise fix"). Bad read: value handed to controlStep with
    // |reported - true| > 0.10 m, true = SonarModel::trueRange at the trigger pose (walls included, clamped).
    long sonar_reads = 0, bad_reads = 0;
    long false_echoes = 0;         // reads replaced by a ripple-caused early echo (0 without --ripple)
    long dropouts = 0;             // reads that were v1 dropouts (reported r_max)
    long bad_excl_ripple = 0;      // bad reads that were not ripple false echoes

    bool success() const { return goal && !collision && !timeout; }
    double rmsLateral() const;

    // Called every physics step with the true (noise-free) box range inside the front
    // cone and the nearer of the two side cones (walls excluded), and the true lateral offset.
    void physicsStep(double t, double front_range, double side_range, double y);
    // Called with every controller output (t = time the output takes effect).
    void controlOutput(double t, const rover::RoverDebug& dbg);
    void finish(double t);

    std::string summary() const;

private:
    double pending_ = -1.0;    // time the current front encounter started, < 0 when none
    bool armed_ = true;        // re-armed once the front range is back above d_slow + 0.1 m
    bool responding_ = false;  // last controller output was slowed (fwd < cruise) or not in CRUISE
    bool side_active_ = false; // a side cone has a box inside d_slow
    bool side_front_ = false;  // ...and the front cone had one too during that side pass
};

} // namespace sim
