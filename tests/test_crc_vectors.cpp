// FPGA frame decoder test. Reads the same CRC vectors as the iverilog testbench
// (argv[1] = fpga/tb/crc_vectors.txt), so the RTL CRC and the ESP32 decoder cannot drift apart.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "rover/fpga_frame.h"

static int g_fail = 0;
#define CHECK(cond)                                                                 \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
            ++g_fail;                                                               \
        }                                                                           \
    } while (0)

using namespace rover;

struct Vec { uint8_t b[kFpgaFrameLen]; }; // 9 payload bytes + CRC = one whole frame

int main(int argc, char** argv) {
    if (argc < 2) { std::printf("usage: %s crc_vectors.txt\n", argv[0]); return 2; }
    std::ifstream in(argv[1]);
    CHECK(in.good());
    std::vector<Vec> vecs;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        Vec v;
        unsigned x[kFpgaFrameLen];
        const int n = std::sscanf(line.c_str(), "%2x%2x%2x%2x%2x%2x%2x%2x%2x %2x", &x[0], &x[1], &x[2], &x[3],
                                  &x[4], &x[5], &x[6], &x[7], &x[8], &x[9]);
        CHECK(n == 10); // a malformed line fails instead of being skipped
        if (n != 10) continue;
        for (size_t i = 0; i < kFpgaFrameLen; ++i) v.b[i] = static_cast<uint8_t>(x[i]);
        vecs.push_back(v);
    }
    std::printf("%zu vectors\n", vecs.size());
    CHECK(vecs.size() >= 10); // an empty or misread file must fail

    for (const Vec& v : vecs) {
        CHECK(crc8Smbus(v.b, 9) == v.b[9]);
        FpgaFrame f;
        CHECK(decodeFpgaFrame(v.b, f));
        // Every single-bit flip in any of the 10 bytes must be rejected (CRC-8 poly 0x07 catches all).
        for (size_t i = 0; i < kFpgaFrameLen; ++i)
            for (int bit = 0; bit < 8; ++bit) {
                Vec c = v;
                c.b[i] = static_cast<uint8_t>(c.b[i] ^ (1u << bit));
                CHECK(!decodeFpgaFrame(c.b, f));
            }
    }

    // Byte order: L, F, R; each {hi, lo, seq}.
    uint8_t fr[kFpgaFrameLen] = {0x12, 0x34, 7, 0xAB, 0xCD, 8, 0xFF, 0xFE, 9, 0};
    fr[9] = crc8Smbus(fr, 9);
    FpgaFrame f{};
    CHECK(decodeFpgaFrame(fr, f));
    CHECK(f.echo_us[0] == 0x1234 && f.echo_us[1] == 0xABCD && f.echo_us[2] == 0xFFFE);
    CHECK(f.seq[0] == 7 && f.seq[1] == 8 && f.seq[2] == 9);
    // A bad frame leaves out untouched.
    fr[0] ^= 1;
    FpgaFrame g{};
    g.echo_us[0] = 42;
    CHECK(!decodeFpgaFrame(fr, g) && g.echo_us[0] == 42);

    CHECK(echoToRangeM(kEchoTimeout) == 4.0f);
    CHECK(echoToRangeM(kEchoStuckHigh) == 4.0f);
    CHECK(std::fabs(echoToRangeM(5831) - 1.0f) < 1e-3f);
    CHECK(echoToRangeM(0) == 0.0f);

    if (g_fail) std::printf("%d check(s) failed\n", g_fail);
    else std::printf("all fpga frame checks passed\n");
    return g_fail ? 1 : 0;
}
