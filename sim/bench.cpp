// rover_sim --bench: every map in sim/maps x seeds 1..20, aggregated into JSON.
// check_bench.py re-derives every aggregate from the per-run rows, so this file
// cannot report a number the runs do not support.
#include "bench.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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
        sonar_reads += m.sonar_reads;
        bad_reads += m.bad_reads;
        false_echoes += m.false_echoes;
        dropouts += m.dropouts;
        bad_excl_ripple += m.bad_excl_ripple;
    }
    long sonar_reads = 0, bad_reads = 0, false_echoes = 0, dropouts = 0, bad_excl_ripple = 0; // not in bench.json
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

// sim/maps/mapNN.json; prints the error and returns false on failure.
bool loadBenchMap(int mi, Map& map, std::string& path) {
    char b[64];
    std::snprintf(b, sizeof b, "sim/maps/map%02d.json", mi);
    path = b;
    std::string err;
    if (loadMap(path, map, err)) return true;
    std::fprintf(stderr, "bench: %s (run from the repo root)\n", err.c_str());
    return false;
}

} // namespace

int runBench(const rover::RoverParams& params, const std::string& json_path, bool assert_thresholds, bool lidar) {
    std::vector<Agg> per_map(kMaps);
    Agg all;
    std::string runs_json[kMaps], names[kMaps], files[kMaps], hashes[kMaps];

    for (int mi = 0; mi < kMaps; ++mi) {
        Map map;
        std::string path;
        if (!loadBenchMap(mi, map, path)) return 2;
        names[mi] = map.name;
        files[mi] = path;
        hashes[mi] = shell("sha256sum " + path).substr(0, 64);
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

namespace {

// Value of the first number after `key` that comes after position `from` in `s`, and before the next '}'
// (so a missing key is not silently read from the next object). Returns npos on failure.
size_t findKey(const std::string& s, const std::string& key, size_t from) {
    return from == std::string::npos ? from : s.find("\"" + key + "\"", from);
}

// results.<variant>.duty30/60/90.v40k_mV from ripple.json. shortcut: targeted text search, not a JSON parser;
// relies on ripple.json's key order (results before worst_over_duty_sweep). Upgrade if the file layout changes.
bool loadRipple(const std::string& path, const std::string& variant, double v40[3]) {
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (!f) {
        std::fprintf(stderr, "noise: cannot read %s\n", path.c_str());
        return false;
    }
    std::string s;
    char buf[4096];
    for (size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) s.append(buf, n);
    std::fclose(f);
    const size_t var = findKey(s, variant, findKey(s, "results", 0));
    const char* duties[3] = {"duty30", "duty60", "duty90"};
    for (int i = 0; i < 3; ++i) {
        const size_t dk = findKey(s, duties[i], var);
        const size_t vk = findKey(s, "v40k_mV", dk);
        const size_t colon = vk == std::string::npos ? vk : s.find(':', vk);
        char* end = nullptr;
        if (colon != std::string::npos && colon < s.find('}', dk)) v40[i] = std::strtod(s.c_str() + colon + 1, &end);
        if (!end || end == s.c_str() + colon + 1 || !std::isfinite(v40[i]) || v40[i] < 0) {
            std::fprintf(stderr, "noise: %s has no numeric results.%s.%s.v40k_mV\n", path.c_str(), variant.c_str(), duties[i]);
            return false;
        }
    }
    return true;
}

struct NoiseCfg {
    std::string name;
    const RippleNoise* ripple; // null = baseline
    Agg all;
    std::vector<Agg> per_map;
};

void runNoiseCfg(NoiseCfg& c, const rover::RoverParams& params, const std::vector<Map>& maps) {
    c.per_map.assign(maps.size(), Agg{});
    for (size_t mi = 0; mi < maps.size(); ++mi)
        for (uint32_t seed = 1; seed <= kSeeds; ++seed) {
            RunConfig cfg;
            cfg.seed = seed;
            cfg.params = params;
            cfg.ripple = c.ripple; // lidar stays on: the v2 sensor set, as in the normal bench
            const Metrics m = runSim(maps[mi], cfg).metrics;
            c.per_map[mi].add(m);
            c.all.add(m);
        }
    const Agg& a = c.all;
    std::printf("%-16s success %3d/%d  coll %3d  tmo %2d  sonar_reads %6ld  bad %5ld  false_echo %5ld  dropout %4ld  "
                "bad_excl_ripple %4ld\n",
                c.name.c_str(), a.ok, a.runs, a.collisions, a.timeouts, a.sonar_reads, a.bad_reads, a.false_echoes,
                a.dropouts, a.bad_excl_ripple);
    std::fflush(stdout);
}

} // namespace

int runNoiseBench(const rover::RoverParams& params, const std::string& ripple_path, const std::string& variant,
                  double coupling, const std::string& json_path) {
    std::vector<Map> maps(kMaps);
    for (int mi = 0; mi < kMaps; ++mi) {
        std::string path;
        if (!loadBenchMap(mi, maps[mi], path)) return 2;
    }
    RippleNoise rn[2]; // before, after
    const char* variants[2] = {"before", "after"};
    for (int v = 0; v < 2; ++v)
        if (!loadRipple(ripple_path, variants[v], rn[v].v40_mV)) return 2;

    std::vector<double> couplings = {0.25, 1.0, 4.0};
    std::vector<RippleNoise> rns; // one per (variant, coupling); reserved so NoiseCfg pointers stay valid
    std::vector<NoiseCfg> cfgs;
    if (!variant.empty()) { // single config
        const int v = variant == "after";
        rns.push_back(rn[v]);
        rns.back().coupling = coupling;
        couplings = {coupling};
        cfgs.push_back({variant + "_x" + num(coupling), &rns.back(), {}, {}});
    } else {
        rns.reserve(6);
        cfgs.push_back({"baseline", nullptr, {}, {}});
        for (int v = 0; v < 2; ++v)
            for (double c : couplings) {
                rns.push_back(rn[v]);
                rns.back().coupling = c;
                cfgs.push_back({std::string(variants[v]) + "_x" + num(c), &rns.back(), {}, {}});
            }
    }
    for (auto& c : cfgs) runNoiseCfg(c, params, maps);
    if (json_path.empty()) return 0;

    std::FILE* o = std::fopen(json_path.c_str(), "w");
    if (!o) {
        std::fprintf(stderr, "noise: cannot write %s\n", json_path.c_str());
        return 2;
    }
    // Deterministic on purpose (no git hash or time): a fresh run must equal the committed file byte for byte.
    std::fprintf(o, "{\n  \"tool\": \"rover_sim --bench --ripple\",\n  \"ripple_file\": \"%s\",\n", ripple_path.c_str());
    std::fprintf(o, "  \"v40k_mV\": {");
    for (int v = 0; v < 2; ++v)
        std::fprintf(o, "%s\"%s\": {\"duty30\": %s, \"duty60\": %s, \"duty90\": %s}", v ? ", " : "", variants[v],
                     num(rn[v].v40_mV[0]).c_str(), num(rn[v].v40_mV[1]).c_str(), num(rn[v].v40_mV[2]).c_str());
    std::fprintf(o, "},\n  \"model\": \"p = min(p_max, a * coupling * max(0, V40(mean |duty| of previous tick) - V0)); "
                    "false echo reports U(r_min, true range)\",\n");
    std::fprintf(o, "  \"V0_mV\": %s,\n  \"a_per_mV\": %s,\n  \"p_max\": %s,\n  \"couplings\": [", num(kRippleV0).c_str(),
                 num(kRippleA).c_str(), num(kRipplePMax).c_str());
    for (size_t i = 0; i < couplings.size(); ++i) std::fprintf(o, "%s%s", i ? ", " : "", num(couplings[i]).c_str());
    std::fprintf(o, "],\n  \"lidar\": true,\n  \"seeds\": [1, %d],\n  \"params_fnv\": \"%08x\",\n  \"bad_read_threshold_m\": 0.1,\n"
                    "  \"configs\": {",
                 kSeeds, rover::paramsHash(params));
    for (size_t ci = 0; ci < cfgs.size(); ++ci) {
        const NoiseCfg& c = cfgs[ci];
        const Agg& a = c.all;
        std::fprintf(o, "%s\n    \"%s\": {\"runs\": %d, \"successes\": %d, \"collisions\": %d, \"timeouts\": %d, "
                        "\"sonar_reads\": %ld, \"bad_reads\": %ld, \"false_echoes\": %ld, \"dropouts\": %ld, "
                        "\"bad_reads_excl_ripple\": %ld,\n      \"maps\": [",
                     ci ? "," : "", c.name.c_str(), a.runs, a.ok, a.collisions, a.timeouts, a.sonar_reads, a.bad_reads,
                     a.false_echoes, a.dropouts, a.bad_excl_ripple);
        for (size_t mi = 0; mi < c.per_map.size(); ++mi)
            std::fprintf(o, "%s{\"name\": \"%s\", \"successes\": %d, \"bad_reads\": %ld}", mi ? ", " : "",
                         maps[mi].name.c_str(), c.per_map[mi].ok, c.per_map[mi].bad_reads);
        std::fprintf(o, "]}");
    }
    std::fprintf(o, "\n  }\n}\n");
    if (std::fclose(o) != 0) {
        std::fprintf(stderr, "noise: error writing %s\n", json_path.c_str());
        return 2;
    }
    return 0;
}

} // namespace sim
