// TF-Luna frame parser tests (core/src/lidar_frame.cpp). Plain CHECK macro, like test_main.cpp.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

#include "rover/lidar_frame.h"

static int g_fail = 0;
static int g_checks = 0;
#define CHECK(cond)                                                                 \
    do {                                                                            \
        ++g_checks;                                                                 \
        if (!(cond)) {                                                              \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
            ++g_fail;                                                               \
        }                                                                           \
    } while (0)

using namespace rover;
using Bytes = std::vector<uint8_t>;

static Bytes frame(uint16_t dist, uint16_t amp, uint16_t temp = 2000) {
    Bytes f = {0x59, 0x59, uint8_t(dist), uint8_t(dist >> 8), uint8_t(amp), uint8_t(amp >> 8),
               uint8_t(temp), uint8_t(temp >> 8), 0};
    for (int i = 0; i < 8; ++i) f[8] = uint8_t(f[8] + f[i]);
    return f;
}

// Feeds all bytes, returns how many frames completed.
static int feedAll(LidarParser& p, const Bytes& bs) {
    int got = 0;
    for (uint8_t b : bs) got += p.feed(b) ? 1 : 0;
    return got;
}

static void testValid() {
    LidarParser p;
    const Bytes f = frame(123, 500);
    for (size_t i = 0; i < f.size(); ++i) CHECK(p.feed(f[i]) == (i == f.size() - 1));
    CHECK(p.dist_cm == 123 && p.amp == 500);
    CHECK(p.good_frames == 1 && p.bad_frames == 0);
    CHECK(std::fabs(lidarRangeM(p.dist_cm, p.amp) - 1.23f) < 1e-6f);
}

static void testChecksumBytes0to7() {
    // Hand-computed: 59+59+7B+00+F4+01+D0+07 = 0x2F9 -> 0xF9. Including byte 8 would differ.
    const Bytes f = frame(123, 500);
    CHECK(f[8] == 0xF9);
    LidarParser p;
    CHECK(feedAll(p, {0x59, 0x59, 0x7B, 0x00, 0xF4, 0x01, 0xD0, 0x07, 0xF9}) == 1);
}

static void testBadChecksum() {
    LidarParser p;
    Bytes f = frame(123, 500);
    f[8] = uint8_t(f[8] + 1);
    CHECK(feedAll(p, f) == 0);
    CHECK(p.bad_frames == 1 && p.good_frames == 0);
    CHECK(p.dist_cm == 0);  // nothing published from the bad frame
}

static void testResyncAfterGarbage() {
    // Garbage that starts with 59 59 swallows the start of a real frame; resync must find it.
    LidarParser p;
    Bytes s = {0x59, 0x59, 0x01, 0x02};
    const Bytes f = frame(321, 800);
    s.insert(s.end(), f.begin(), f.end());
    CHECK(feedAll(p, s) == 1);
    CHECK(p.dist_cm == 321 && p.amp == 800);
    CHECK(p.bad_frames == 1);

    // Garbage starting with a single 59, then a real frame.
    LidarParser q;
    Bytes t = {0x59, 0x13};
    t.insert(t.end(), f.begin(), f.end());
    CHECK(feedAll(q, t) == 1 && q.dist_cm == 321 && q.bad_frames == 0);

    // Garbage "59 59 59 ..." so the real header straddles the resync point by one byte.
    LidarParser r;
    Bytes u = {0x59, 0x59, 0x59, 0x00, 0x00, 0x00, 0x00, 0x00};
    u.push_back(0x59);  // lone 59 at position 8 of the bad candidate = real frame byte 0
    u.insert(u.end(), f.begin() + 1, f.end());
    CHECK(feedAll(r, u) == 1 && r.dist_cm == 321);
}

static void testSplitFeeds() {
    // Byte-at-a-time with a different parser state between calls is what the UART callback does.
    LidarParser p;
    const Bytes f = frame(42, 1000);
    int got = 0;
    for (size_t i = 0; i < f.size(); ++i) got += feedAll(p, {f[i]});
    CHECK(got == 1 && p.dist_cm == 42);
}

static void testBackToBack() {
    LidarParser p;
    Bytes s;
    for (uint16_t d = 100; d < 110; ++d) {
        const Bytes f = frame(d, 300);
        s.insert(s.end(), f.begin(), f.end());
    }
    CHECK(feedAll(p, s) == 10);
    CHECK(p.dist_cm == 109 && p.good_frames == 10 && p.bad_frames == 0);
}

static void testAmplitudeRule() {
    CHECK(lidarRangeM(250, 99) == 0.0f);
    CHECK(lidarRangeM(250, 65535) == 0.0f);
    CHECK(std::fabs(lidarRangeM(250, 100) - 2.5f) < 1e-6f);
    CHECK(std::fabs(lidarRangeM(250, 65534) - 2.5f) < 1e-6f);
}

static void testRandomStream() {
    // Fixed seed: every frame the parser reports must be the last 9 bytes fed, with a
    // 59 59 header and a correct checksum. Real frames sprinkled in must all be found.
    std::mt19937 rng(12345);
    LidarParser p;
    Bytes hist;
    int reported = 0, planted = 0;
    for (int k = 0; k < 20000; ++k) {
        Bytes chunk;
        if (k % 50 == 0) {
            chunk = frame(uint16_t(rng() % 800), uint16_t(100 + rng() % 1000));
            ++planted;
        } else {
            chunk = {uint8_t(rng() % 4 == 0 ? 0x59 : rng())};  // extra 59s to stress resync
        }
        for (uint8_t b : chunk) {
            hist.push_back(b);
            if (!p.feed(b)) continue;
            ++reported;
            CHECK(hist.size() >= 9);
            const uint8_t* f = hist.data() + hist.size() - 9;
            uint8_t sum = 0;
            for (int i = 0; i < 8; ++i) sum = uint8_t(sum + f[i]);
            CHECK(f[0] == 0x59 && f[1] == 0x59 && f[8] == sum);
            CHECK(p.dist_cm == uint16_t(f[2] | f[3] << 8) && p.amp == uint16_t(f[4] | f[5] << 8));
        }
    }
    // Planted frames can still be eaten when random bytes before them look like a
    // header and form a valid-checksum frame (1 in 256), so allow a small loss.
    CHECK(reported >= planted * 9 / 10);
    std::printf("random stream: %d planted, %d reported, %u bad\n", planted, reported,
                unsigned(p.bad_frames));
}

static void testGuard() {
    CHECK(lidarGuard(0.33f, 0.40f) == 0.40f);   // small dip: noise, keep the larger
    CHECK(lidarGuard(0.41f, 0.40f) == 0.41f);
    CHECK(lidarGuard(0.60f, 3.10f) == 0.60f);   // big drop: new object, use at once
    CHECK(lidarGuard(3.10f, 0.60f) == 3.10f);   // object gone
    CHECK(lidarGuard(0.0f, 0.10f) == 0.10f);    // small: keep the valid frame
    CHECK(lidarGuard(0.0f, 2.0f) == 0.0f);      // unreliable after a far frame passes through
    CHECK(lidarGuard(0.5f, 0.0f) == 0.5f);
}

int main() {
    testGuard();
    testValid();
    testChecksumBytes0to7();
    testBadChecksum();
    testResyncAfterGarbage();
    testSplitFeeds();
    testBackToBack();
    testAmplitudeRule();
    testRandomStream();
    std::printf("%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
