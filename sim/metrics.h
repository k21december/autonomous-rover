// Run metrics. Definitions are copied into README "Metrics definitions".
#pragma once
#include <string>
#include <vector>

#include "rover/control_step.h"

namespace sim {

struct Metrics {
    // inputs
    float d_trigger = 0.40f;  // m, from RoverParams::d_trigger
    float fwd_cruise = 0.55f; // nominal-duty units, from RoverParams::fwd_cruise

    // results
    bool goal = false, collision = false, timeout = false;
    double time = 0.0;          // s, simulated time at the end of the run
    double sum_y2 = 0.0;        // sum of true y^2 over physics steps
    double sum_abs_y = 0.0;     // sum of true |y| over physics steps
    long n_y = 0;
    std::vector<double> reactions; // s, one per obstacle encounter that got a reaction
    int missed = 0;                // encounters still unanswered when the run ended

    bool success() const { return goal && !collision && !timeout; }
    double rmsLateral() const;

    // Called every physics step with the true (noise-free) nearest obstacle range
    // over all three sonar cones, walls excluded, and the true lateral offset.
    void physicsStep(double t, double obstacle_range, double y);
    // Called with every controller output (t = time the output takes effect).
    void controlOutput(double t, const rover::RoverDebug& dbg);
    void finish(double t);

    std::string summary() const;

private:
    double pending_ = -1.0; // time the current encounter started, < 0 when none
    bool armed_ = true;     // re-armed once the obstacle range is back above d_trigger + 0.1 m
};

} // namespace sim
