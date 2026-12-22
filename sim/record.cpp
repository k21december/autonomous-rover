// Record / replay. The row text comes from rover::formatRecordRow (core/), the same
// function the firmware uses for its serial and SD logs, so all three replay here.
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <vector>

#include "rover/record.h"
#include "run.h"

namespace sim {

void writeRecordHeader(std::FILE* f, const std::string& map, uint32_t seed, const rover::RoverParams& p) {
    char buf[512];
    rover::formatRecordHeader(buf, sizeof buf, map.c_str(), seed, rover::paramsHash(p));
    std::fputs(buf, f);
}

void writeRecordRow(std::FILE* f, long k, const rover::RoverInputs& in, const rover::MotorCommands& out) {
    char buf[rover::kRecordRowMax];
    rover::formatRecordRow(buf, sizeof buf, k, in, out);
    std::fputs(buf, f);
}

namespace {
bool sameBits(float a, float b) {
    uint32_t x, y;
    std::memcpy(&x, &a, 4);
    std::memcpy(&y, &b, 4);
    return x == y;
}
} // namespace

ReplayResult replayFile(const std::string& path, const rover::RoverParams& p) {
    ReplayResult r;
    std::ifstream f(path);
    if (!f) { r.error = "cannot open " + path; return r; }
    std::string line;
    // Skip anything before the header: a firmware serial capture starts with boot messages.
    const std::string magic = "# rover_sim record v";
    bool found = false;
    while (!found && std::getline(f, line)) found = line.rfind(magic, 0) == 0;
    if (!found) { r.error = "not a rover_sim record (no '" + magic + "N' header)"; return r; }
    const int version = std::atoi(line.c_str() + magic.size());
    if (version != 1 && version != 2) { r.error = "unsupported record version " + std::to_string(version); return r; }
    const size_t hp = line.find("params_fnv=");
    if (hp == std::string::npos) { r.error = "header has no params_fnv"; return r; }
    const uint32_t want = static_cast<uint32_t>(std::stoul(line.substr(hp + 11), nullptr, 16));
    if (want != rover::paramsHash(p)) { r.error = "RoverParams differ from the ones used to record"; return r; }
    std::getline(f, line); // column names

    const size_t ncols = version == 2 ? 21 : 19;
    const int o = version == 2 ? 2 : 0; // v2 inserts lidar_m, lidar_fresh after fresh_r
    rover::RoverState st{};
    long expect_k = 0; // replay starts from a zeroed state, so the file must start at k=0
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue; // firmware notes such as "# FAILSAFE ..." or "# DROPPED n"
        std::vector<std::string> c;
        std::stringstream ss(line);
        for (std::string cell; std::getline(ss, cell, ',');) c.push_back(cell);
        if (c.size() != ncols) {
            r.error = "row " + std::to_string(r.rows) + ": expected " + std::to_string(ncols) + " columns";
            return r;
        }
        // Checked before comparing outputs: with a row missing, controlStep's state diverges and
        // every later row would show up as a confusing mismatch.
        const long k = std::stol(c[0]);
        if (k > expect_k) { r.error = "rows missing before k=" + c[0] + " (logger dropped rows)"; return r; }
        if (k < expect_k) { r.error = "k=" + c[0] + " out of order, expected k=" + std::to_string(expect_k); return r; }
        ++expect_k;
        auto fl = [&](int i) { return std::strtof(c[i].c_str(), nullptr); };
        rover::RoverInputs in{};
        in.dt = fl(1);
        for (int j = 0; j < 3; ++j) {
            in.range_m[j] = fl(2 + j);
            in.range_fresh[j] = c[5 + j] == "1";
        }
        if (version == 2) { // v1 had no lidar: 0 m, not fresh
            in.lidar_m = fl(8);
            in.lidar_fresh = c[9] == "1";
        }
        in.gyro_z = fl(8 + o);
        in.vbat = fl(9 + o);
        const rover::MotorCommands out = rover::controlStep(in, st, p);
        bool same = static_cast<int>(out.dbg.mode) == std::stoi(c[14 + o]);
        for (int i = 0; i < 4; ++i) same = same && sameBits(out.duty[i], fl(10 + o + i));
        same = same && sameBits(out.dbg.heading, fl(15 + o)) && sameBits(out.dbg.lateral, fl(16 + o)) &&
               sameBits(out.dbg.fwd, fl(17 + o)) && sameBits(out.dbg.turn, fl(18 + o));
        if (!same && r.mismatches++ == 0) r.error = "first mismatch at row k=" + c[0];
        ++r.rows;
    }
    r.ok = r.rows > 0 && r.mismatches == 0;
    if (r.rows == 0) r.error = "no rows";
    return r;
}

} // namespace sim
