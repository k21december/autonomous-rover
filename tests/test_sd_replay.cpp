// SD-row replay round trip: rows formatted the way hal_sdlog.cpp writes them must
// replay bit-exactly in sim::replayFile, v1 files must still replay, and a dropped
// row must be reported as such. Plain CHECK macro, like tests/test_main.cpp.
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "rover/record.h"
#include "run.h"
#include "world.h"

static int g_fail = 0;
#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
            ++g_fail;                                                               \
        }                                                                           \
    } while (0)

static const std::string kDir = ROVER_BUILD_DIR;

static std::vector<std::string> readLines(const std::string& path) {
    std::vector<std::string> v;
    std::ifstream f(path);
    for (std::string l; std::getline(f, l);) v.push_back(l);
    return v;
}

static void writeLines(const std::string& path, const std::vector<std::string>& v) {
    std::ofstream f(path);
    for (const auto& l : v) f << l << "\n";
}

static size_t columns(const std::string& line) {
    size_t n = 1;
    for (char ch : line) n += ch == ',';
    return n;
}

int main() {
    const rover::RoverParams p{};
    sim::Map map;
    std::string err;
    CHECK(sim::loadMap(std::string(ROVER_SOURCE_DIR) + "/sim/maps/map03.json", map, err));

    // 1. Round trip: header + rows exactly as the SD logger writes them.
    const std::string sd = kDir + "/sd_round_trip.csv";
    std::FILE* f = std::fopen(sd.c_str(), "w");
    CHECK(f != nullptr);
    if (!f) return 1;
    char hdr[512];
    rover::formatRecordHeader(hdr, sizeof hdr, map.name.c_str(), 7, rover::paramsHash(p));
    std::fputs(hdr, f);
    sim::RunConfig cfg;
    cfg.seed = 7;
    cfg.record = f; // sim rows go through rover::formatRecordRow, the SD writer's formatter
    const sim::RunResult res = sim::runSim(map, cfg);
    std::fclose(f);
    sim::ReplayResult rr = sim::replayFile(sd, p);
    if (!rr.ok) std::printf("round trip: %s\n", rr.error.c_str());
    CHECK(rr.ok);
    CHECK(rr.rows == long(res.traj.size()));
    CHECK(rr.mismatches == 0);

    const std::vector<std::string> lines = readLines(sd);
    CHECK(lines.size() > 3);
    CHECK(lines[0].rfind("# rover_sim record v2 ", 0) == 0);
    CHECK(columns(lines[1]) == 21);
    CHECK(columns(lines[2]) == 21);

    // 2. One row deleted -> reported as dropped rows, not as an output mismatch.
    std::vector<std::string> gap = lines;
    gap.erase(gap.begin() + 2 + 20); // row k=20
    writeLines(kDir + "/sd_gap.csv", gap);
    rr = sim::replayFile(kDir + "/sd_gap.csv", p);
    CHECK(!rr.ok);
    CHECK(rr.error.find("rows missing before k=21 (logger dropped rows)") != std::string::npos);
    CHECK(rr.mismatches == 0);

    // 3. Boot noise before the header and a "# DROPPED" note still parse.
    std::vector<std::string> noisy = {"ets Jun  8 2016 00:22:57", "rst:0x1 (POWERON_RESET),boot:0x13"};
    noisy.insert(noisy.end(), lines.begin(), lines.end());
    noisy.insert(noisy.begin() + 2 + 2 + 5, "# DROPPED 1");
    writeLines(kDir + "/sd_noisy.csv", noisy);
    rr = sim::replayFile(kDir + "/sd_noisy.csv", p);
    if (!rr.ok) std::printf("noisy: %s\n", rr.error.c_str());
    CHECK(rr.ok && rr.rows == long(res.traj.size()));

    // 4. v1 file (19 columns, %a floats, no lidar) from a short synthetic run still replays.
    const std::string v1 = kDir + "/sd_v1.csv";
    f = std::fopen(v1.c_str(), "w");
    CHECK(f != nullptr);
    if (!f) return 1;
    std::fprintf(f, "# rover_sim record v1 map=synthetic seed=0 params_fnv=%08x\n", unsigned(rover::paramsHash(p)));
    std::fputs("k,dt,range_l,range_f,range_r,fresh_l,fresh_f,fresh_r,gyro_z,vbat,"
               "duty_fl,duty_rl,duty_fr,duty_rr,mode,heading,lateral,fwd,turn\n", f);
    rover::RoverState st{};
    for (long k = 0; k < 200; ++k) {
        rover::RoverInputs in{};
        in.dt = 0.02f;
        for (int j = 0; j < 3; ++j) in.range_m[j] = 2.0f - 0.008f * float(k) + 0.1f * float(j);
        in.range_fresh[k % 3] = true;
        in.gyro_z = 0.01f * float(k % 7) - 0.03f;
        in.vbat = 7.6f;
        const rover::MotorCommands out = rover::controlStep(in, st, p);
        std::fprintf(f, "%ld,%a,%a,%a,%a,%d,%d,%d,%a,%a,%a,%a,%a,%a,%d,%a,%a,%a,%a\n", k, double(in.dt),
                     double(in.range_m[0]), double(in.range_m[1]), double(in.range_m[2]), int(in.range_fresh[0]),
                     int(in.range_fresh[1]), int(in.range_fresh[2]), double(in.gyro_z), double(in.vbat),
                     double(out.duty[0]), double(out.duty[1]), double(out.duty[2]), double(out.duty[3]),
                     int(out.dbg.mode), double(out.dbg.heading), double(out.dbg.lateral), double(out.dbg.fwd),
                     double(out.dbg.turn));
    }
    std::fclose(f);
    rr = sim::replayFile(v1, p);
    if (!rr.ok) std::printf("v1: %s\n", rr.error.c_str());
    CHECK(rr.ok && rr.rows == 200 && rr.mismatches == 0);

    if (g_fail) std::printf("%d check(s) failed\n", g_fail);
    else std::puts("sd replay: all checks passed");
    return g_fail ? 1 : 0;
}
