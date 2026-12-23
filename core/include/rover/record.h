// Record format v2: one text row per control tick. The sim's --record file, the
// firmware's serial log and the SD card log all come from these two functions,
// so `rover_sim --replay` reads any of them. Portable: snprintf only, no heap.
#pragma once
#include <cstddef>
#include <cstdint>

#include "rover/control_step.h"

namespace rover {

constexpr int kRecordVersion = 2;
constexpr size_t kRecordRowMax = 384; // bytes, enough for the longest row plus '\n' and NUL

// Writes the two header lines ("# rover_sim record v2 map=... seed=... params_fnv=...\n" and the
// column names + "\n") into buf. Returns the length as snprintf does (>= n means truncated).
int formatRecordHeader(char* buf, size_t n, const char* map, uint32_t seed, uint32_t params_fnv);

// Writes one row + "\n". Floats use %.9g, which round-trips every float exactly through strtof.
int formatRecordRow(char* buf, size_t n, long k, const RoverInputs& in, const MotorCommands& out);

} // namespace rover
