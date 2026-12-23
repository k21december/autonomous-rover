// Fixed benchmark: sim/maps/map00..09 x seeds 1..20 (see bench.cpp).
#pragma once
#include <string>

#include "rover/control_step.h"

namespace sim {
// Prints a table, writes JSON when json_path is set. Returns 0, 1 when
// assert_thresholds is set and a threshold fails, 2 on an I/O error.
// lidar=false runs every map with the simulated TF-Luna off: the v1 sensor set, same seeds.
int runBench(const rover::RoverParams& params, const std::string& json_path, bool assert_thresholds, bool lidar = true);
// --bench --ripple: rail-ripple false-echo study (PLAN_V2 phase 5). variant "" runs the full sweep
// (baseline + before/after x coupling 0.25, 1, 4); otherwise just variant at coupling. 0 ok, 2 on bad input/I/O.
int runNoiseBench(const rover::RoverParams& params, const std::string& ripple_path, const std::string& variant,
                  double coupling, const std::string& json_path);
}
