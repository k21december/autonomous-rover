// rover_sim --bench: every map in sim/maps x seeds 1..20, aggregated into JSON.
// check_bench.py re-derives every aggregate from the per-run rows, so this file
// cannot report a number the runs do not support.
#include "bench.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "run.h"

namespace sim {
namespace {

constexpr int kMaps = 10;
constexpr int kSeeds = 20;

// Pass thresholds (PLAN.md phase 2). Chosen before tuning, not after.
constexpr double kMinSuccess = 0.85;
constexpr double kMinSuccessMap00 = 1.0;
constexpr double kMaxRmsMap00 = 0.10;     // m
constexpr double kMaxReactionMed = 0.150; // s

// Linear interpolation between order statistics (numpy's default), so
// check_bench.py can recompute the same value.
double quantile(std::vector<double> v, double q) {
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    const double pos = q * static_cast<double>(v.size() - 1);
    const size_t i = static_cast<size_t>(pos);
    const double frac = pos - static_cast<double>(i);
    return i + 1 < v.size() ? v[i] + frac * (v[i + 1] - v[i]) : v[i];
}

// First line of a shell command's output, "" on failure.
// shortcut: uses popen + sha256sum/git from PATH (Linux dev box), switch to an in-process SHA-256 for other hosts.
std::string shell(const std::string& cmd) {
    std::FILE* p = popen(cmd.c_str(), "r");
    if (!p) return "";
    char buf[256] = {0};
    const bool got = std::fgets(buf, sizeof buf, p) != nullptr;
    pclose(p);
    std::string s = got ? buf : "";
    while (!s.empty() && (s.back() == '\n' || s.back() == ' ')) s.pop_back();
    return s;
}

std::string num(double v) { // JSON has no NaN
    if (!std::isfinite(v)) return "null";
    char b[32];
    std::snprintf(b, sizeof b, "%.6g", v);
    return b;
}

void writeParams(std::FILE* o, const rover::RoverParams& p) {
    int n = 0;
#define P(f) std::fprintf(o, "%s\"" #f "\": %s", n++ ? ", " : "", num(double(p.f)).c_str())
    P(v_nominal); P(vbat_min); P(max_duty); P(calib_time); P(v_per_duty); P(fwd_cruise); P(fwd_min_frac);
    P(d_slow); P(d_stop); P(k_lat); P(psi_max); P(kp_head); P(kd_head); P(turn_max); P(d_side); P(k_side);
    P(d_avoid_enter); P(d_avoid_exit); P(d_side_enter); P(d_front_clear); P(scan_lead); P(avoid_margin);
    P(avoid_heading_max); P(fwd_avoid); P(pivot_err); P(d_clear); P(d_commit); P(avoid_min_time);
    P(avoid_max_time); P(cruise_min_time); P(d_backup); P(fwd_backup); P(backup_time); P(d_backup_clear);
    P(backup_max_time); P(d_trigger);
#undef P
    static_assert(sizeof(rover::RoverParams) == 36 * sizeof(float), "add the new RoverParams field to writeParams");
}

struct Agg {
    int runs = 0, ok = 0, collisions = 0, timeouts = 0, missed = 0, already = 0, side_only = 0;
    double sum_y2 = 0, sum_abs_y = 0;
    long n_y = 0;
    std::vector<double> reactions;
    void add(const Metrics& m) {
        ++runs;
        ok += m.success();
        collisions += m.collision;
        timeouts += m.timeout;
        missed += m.missed;
        already += m.already;
        side_only += m.side_only;
        sum_y2 += m.sum_y2;
        sum_abs_y += m.sum_abs_y;
        n_y += m.n_y;
        reactions.insert(reactions.end(), m.reactions.begin(), m.reactions.end());
    }
    double success() const { return runs ? double(ok) / runs : 0.0; }
    double rms() const { return n_y ? std::sqrt(sum_y2 / double(n_y)) : 0.0; }
    double meanAbs() const { return n_y ? sum_abs_y / double(n_y) : 0.0; }
    void write(std::FILE* o) const {
        std::fprintf(o,
                     "\"success_rate\": %s, \"successes\": %d, \"runs\": %d, \"collisions\": %d, \"timeouts\": %d, "
                     "\"mean_lat_m\": %s, \"rms_lat_m\": %s, \"reactions\": %zu, \"missed_reactions\": %d, "
                     "\"already_responding\": %d, \"side_only_passes\": %d, \"reaction_median_s\": %s, \"reaction_p95_s\": %s",
                     num(success()).c_str(), ok, runs, collisions, timeouts, num(meanAbs()).c_str(), num(rms()).c_str(),
                     reactions.size(), missed, already, side_only, num(quantile(reactions, 0.5)).c_str(),
                     num(quantile(reactions, 0.95)).c_str());
    }
};

} // namespace

int runBench(const rover::RoverParams& params, const std::string& json_path, bool assert_thresholds, bool lidar) {
    std::vector<Agg> per_map(kMaps);
    Agg all;
    std::string runs_json[kMaps], names[kMaps], files[kMaps], hashes[kMaps];

    for (int mi = 0; mi < kMaps; ++mi) {
        char path[64];
        std::snprintf(path, sizeof path, "sim/maps/map%02d.json", mi);
        Map map;
        std::string err;
        if (!loadMap(path, map, err)) {
            std::fprintf(stderr, "bench: %s (run from the repo root)\n", err.c_str());
            return 2;
        }
        names[mi] = map.name;
        files[mi] = path;
        hashes[mi] = shell("sha256sum " + std::string(path)).substr(0, 64);
        for (uint32_t seed = 1; seed <= kSeeds; ++seed) {
            RunConfig cfg;
            cfg.seed = seed;
            cfg.params = params;
            cfg.lidar = lidar;
            const Metrics m = runSim(map, cfg).metrics;
            per_map[mi].add(m);
            all.add(m);
            std::string rx;
            for (double r : m.reactions) rx += (rx.empty() ? "" : ", ") + num(r);
            char b[512];
            std::snprintf(b, sizeof b,
                          "%s\n        {\"seed\": %u, \"success\": %d, \"collision\": %d, \"timeout\": %d, \"time_s\": %s, "
                          "\"sum_y2\": %s, \"sum_abs_y\": %s, \"n_y\": %ld, \"missed\": %d, \"already_responding\": %d, "
                          "\"side_only_passes\": %d, \"reactions_s\": [",
                          seed == 1 ? "" : ",", seed, m.success(), m.collision, m.timeout, num(m.time).c_str(),
                          num(m.sum_y2).c_str(), num(m.sum_abs_y).c_str(), m.n_y, m.missed, m.already, m.side_only);
            runs_json[mi] += b + rx + "]}";
        }
        const Agg& a = per_map[mi];
        std::printf("%-6s success %2d/%d  coll %d  tmo %d  rms_lat %.3f m  mean_lat %.3f m  react med %.0f ms p95 %.0f ms\n",
                    map.name.c_str(), a.ok, a.runs, a.collisions, a.timeouts, a.rms(), a.meanAbs(),
                    1e3 * quantile(a.reactions, 0.5), 1e3 * quantile(a.reactions, 0.95));
    }

    const double med = quantile(all.reactions, 0.5);
    const bool pass_all = all.success() >= kMinSuccess;
    const bool pass_m0 = per_map[0].success() >= kMinSuccessMap00;
    const bool pass_rms = per_map[0].rms() <= kMaxRmsMap00;
    const bool pass_med = med <= kMaxReactionMed; // NaN (no reactions) fails
    const bool pass = pass_all && pass_m0 && pass_rms && pass_med;
    std::printf("all    success %d/%d (%.1f %%)  coll %d  tmo %d  rms_lat %.3f m  react med %.0f ms p95 %.0f ms (%zu)\n",
                all.ok, all.runs, 100.0 * all.success(), all.collisions, all.timeouts, all.rms(), 1e3 * med,
                1e3 * quantile(all.reactions, 0.95), all.reactions.size());
    std::printf("thresholds: success>=%.2f %s, map00 success>=%.2f %s, map00 rms<=%.2f m %s, median reaction<=%.3f s %s\n",
                kMinSuccess, pass_all ? "ok" : "FAIL", kMinSuccessMap00, pass_m0 ? "ok" : "FAIL", kMaxRmsMap00,
                pass_rms ? "ok" : "FAIL", kMaxReactionMed, pass_med ? "ok" : "FAIL");

    if (!json_path.empty()) {
        // before fopen: truncating a tracked results file would itself count as a change
        const std::string commit = shell("git rev-parse --short HEAD 2>/dev/null");
        const bool dirty = !shell("git status --porcelain --untracked-files=no 2>/dev/null").empty();
        std::FILE* o = std::fopen(json_path.c_str(), "w");
        if (!o) {
            std::fprintf(stderr, "bench: cannot write %s\n", json_path.c_str());
            return 2;
        }
        std::fprintf(o, "{\n  \"tool\": \"rover_sim --bench\",\n  \"git_commit\": \"%s\",\n  \"git_dirty\": %s,\n",
                     commit.c_str(), dirty ? "true" : "false");
        std::fprintf(o, "  \"lidar\": %s,\n", lidar ? "true" : "false");
        std::fprintf(o, "  \"seeds\": [1, %d],\n  \"params_fnv\": \"%08x\",\n  \"params\": {", kSeeds,
                     rover::paramsHash(params));
        writeParams(o, params);
        std::fprintf(o, "},\n  \"thresholds\": {\"min_success\": %s, \"min_success_map00\": %s, \"max_rms_lat_map00_m\": %s, "
                        "\"max_reaction_median_s\": %s},\n",
                     num(kMinSuccess).c_str(), num(kMinSuccessMap00).c_str(), num(kMaxRmsMap00).c_str(),
                     num(kMaxReactionMed).c_str());
        std::fprintf(o, "  \"pass\": %s,\n  \"overall\": {", pass ? "true" : "false");
        all.write(o);
        std::fprintf(o, "},\n  \"maps\": [");
        for (int mi = 0; mi < kMaps; ++mi) {
            std::fprintf(o, "%s\n    {\"name\": \"%s\", \"file\": \"%s\", \"sha256\": \"%s\", ", mi ? "," : "",
                         names[mi].c_str(), files[mi].c_str(), hashes[mi].c_str());
            per_map[mi].write(o);
            std::fprintf(o, ",\n      \"runs_detail\": [%s]}", runs_json[mi].c_str());
        }
        std::fprintf(o, "\n  ]\n}\n");
        if (std::fclose(o) != 0) {
            std::fprintf(stderr, "bench: error writing %s\n", json_path.c_str());
            return 2;
        }
    }
    return assert_thresholds && !pass ? 1 : 0;
}

} // namespace sim
