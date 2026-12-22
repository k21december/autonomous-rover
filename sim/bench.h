// Fixed benchmark: sim/maps/map00..09 x seeds 1..20 (see bench.cpp).
#pragma once
#include <string>

#include "rover/control_step.h"

namespace sim {
// Prints a table, writes JSON when json_path is set. Returns 0, 1 when
// assert_thresholds is set and a threshold fails, 2 on an I/O error.
// lidar=false runs every map with the simulated TF-Luna off: the v1 sensor set, same seeds.
int runBench(const rover::RoverParams& params, const std::string& json_path, bool assert_thresholds, bool lidar = true);
}
