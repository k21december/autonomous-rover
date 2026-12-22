// Record format v2 (see record.h). The only place the row text is defined.
#include "rover/record.h"

#include <cinttypes>
#include <cstdio>

namespace rover {

int formatRecordHeader(char* buf, size_t n, const char* map, uint32_t seed, uint32_t params_fnv) {
    return std::snprintf(buf, n,
                         "# rover_sim record v%d map=%s seed=%" PRIu32 " params_fnv=%08" PRIx32 "\n"
                         "k,dt,range_l,range_f,range_r,fresh_l,fresh_f,fresh_r,lidar_m,lidar_fresh,gyro_z,vbat,"
                         "duty_fl,duty_rl,duty_fr,duty_rr,mode,heading,lateral,fwd,turn\n",
                         kRecordVersion, map, seed, params_fnv);
}

int formatRecordRow(char* buf, size_t n, long k, const RoverInputs& in, const MotorCommands& out) {
    // %.9g: 9 significant digits always parse back (strtof) to the same float bits; ESP32 newlib has it, %a it lacks
    return std::snprintf(buf, n, "%ld,%.9g,%.9g,%.9g,%.9g,%d,%d,%d,%.9g,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%.9g,%.9g,%.9g,%.9g\n",
                         k, double(in.dt), double(in.range_m[0]), double(in.range_m[1]), double(in.range_m[2]),
                         int(in.range_fresh[0]), int(in.range_fresh[1]), int(in.range_fresh[2]), double(in.lidar_m),
                         int(in.lidar_fresh), double(in.gyro_z), double(in.vbat), double(out.duty[0]),
                         double(out.duty[1]), double(out.duty[2]), double(out.duty[3]), int(out.dbg.mode),
                         double(out.dbg.heading), double(out.dbg.lateral), double(out.dbg.fwd), double(out.dbg.turn));
}

} // namespace rover
