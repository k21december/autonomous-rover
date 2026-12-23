// rover_sim: closed-loop run of the shared controlStep(), with record/replay.
//   rover_sim --map sim/maps/map01.json [--seed N] [--record out.csv] [--traj pose.csv]
//   rover_sim --replay out.csv
//   rover_sim --bench [--assert] [--json results/bench.json]
//   rover_sim --bench --ripple results/ripple.json [--variant before|after --coupling X] [--json results/noise.json]
//   --no-lidar (with --map or --bench): simulated TF-Luna off, i.e. the v1 sensor set
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "bench.h"
#include "run.h"

static int usage() {
    std::fprintf(stderr, "usage: rover_sim --map MAP.json [--seed N] [--record OUT.csv] [--traj POSE.csv]\n"
                         "       rover_sim --replay REC.csv\n"
                         "       rover_sim --bench [--assert] [--json OUT.json]\n"
                         "       rover_sim --bench --ripple RIPPLE.json [--variant before|after --coupling X] [--json OUT.json]\n"
                         "       --no-lidar: TF-Luna off (v1 sensors), with --map or --bench\n");
    return 2;
}

int main(int argc, char** argv) {
    std::string map_path, record_path, replay_path, traj_path, json_path, ripple_path, variant;
    double coupling = -1.0;
    bool bench = false, assert_thresholds = false, lidar = true;
    uint32_t seed = 1;
    for (int i = 1; i < argc; ++i) {
        const bool has_val = i + 1 < argc;
        if (!std::strcmp(argv[i], "--map") && has_val) map_path = argv[++i];
        else if (!std::strcmp(argv[i], "--seed") && has_val) seed = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        else if (!std::strcmp(argv[i], "--record") && has_val) record_path = argv[++i];
        else if (!std::strcmp(argv[i], "--replay") && has_val) replay_path = argv[++i];
        else if (!std::strcmp(argv[i], "--traj") && has_val) traj_path = argv[++i];
        else if (!std::strcmp(argv[i], "--json") && has_val) json_path = argv[++i];
        else if (!std::strcmp(argv[i], "--ripple") && has_val) ripple_path = argv[++i];
        else if (!std::strcmp(argv[i], "--variant") && has_val) variant = argv[++i];
        else if (!std::strcmp(argv[i], "--coupling") && has_val) coupling = std::strtod(argv[++i], nullptr);
        else if (!std::strcmp(argv[i], "--bench")) bench = true;
        else if (!std::strcmp(argv[i], "--assert")) assert_thresholds = true;
        else if (!std::strcmp(argv[i], "--no-lidar")) lidar = false;
        else return usage();
    }
    const rover::RoverParams params{};

    if (!ripple_path.empty() || !variant.empty() || coupling >= 0) {
        // --variant and --coupling go together; both or neither
        if (!bench || ripple_path.empty() || !lidar || assert_thresholds || (variant.empty() != (coupling < 0)) ||
            (!variant.empty() && variant != "before" && variant != "after") || (!variant.empty() && !(coupling > 0)))
            return usage();
        return sim::runNoiseBench(params, ripple_path, variant, coupling, json_path);
    }
    if (bench) return sim::runBench(params, json_path, assert_thresholds, lidar);
    if (!replay_path.empty()) {
        const sim::ReplayResult r = sim::replayFile(replay_path, params);
        std::printf("replay %s rows=%ld mismatches=%ld %s%s\n", r.ok ? "OK" : "FAIL", r.rows, r.mismatches,
                    r.ok ? "bit-identical" : "", r.error.c_str());
        return r.ok ? 0 : 1;
    }
    if (map_path.empty()) return usage();

    sim::Map map;
    std::string err;
    if (!sim::loadMap(map_path, map, err)) {
        std::fprintf(stderr, "map error: %s\n", err.c_str());
        return 2;
    }
    sim::RunConfig cfg;
    cfg.seed = seed;
    cfg.params = params;
    cfg.lidar = lidar;
    if (!record_path.empty()) {
        cfg.record = std::fopen(record_path.c_str(), "w");
        if (!cfg.record) {
            std::fprintf(stderr, "cannot write %s\n", record_path.c_str());
            return 2;
        }
        sim::writeRecordHeader(cfg.record, map.name, seed, params);
    }
    const sim::RunResult res = sim::runSim(map, cfg);
    if (cfg.record && std::fclose(cfg.record) != 0) {
        std::fprintf(stderr, "error closing %s\n", record_path.c_str());
        return 2;
    }
    if (!traj_path.empty()) { // true pose per control tick, for plots
        std::FILE* f = std::fopen(traj_path.c_str(), "w");
        if (!f) {
            std::fprintf(stderr, "cannot write %s\n", traj_path.c_str());
            return 2;
        }
        std::fprintf(f, "t,x,y,th\n");
        for (const auto& tp : res.traj) std::fprintf(f, "%.3f,%.4f,%.4f,%.4f\n", tp.t, tp.pose.x, tp.pose.y, tp.pose.th);
        std::fclose(f);
    }
    // exit 0 = the run completed; the outcome is in the summary line
    std::printf("map=%s seed=%u %s\n", map.name.c_str(), seed, res.metrics.summary().c_str());
    return 0;
}
