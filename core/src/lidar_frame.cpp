// TF-Luna output frame parser (docs/facts.md F5, F6). See lidar_frame.h.
#include "rover/lidar_frame.h"

namespace rover {

static constexpr uint8_t HDR = 0x59;
static constexpr uint8_t LEN = 9;

bool LidarParser::feed(uint8_t b) {
    // Header hunt: byte 0 and byte 1 must both be 0x59.
    if (n < 2 && b != HDR) {
        n = 0;
        return false;
    }
    buf[n++] = b;
    if (n < LEN) return false;

    uint8_t sum = 0;
    for (uint8_t i = 0; i < LEN - 1; ++i) sum = static_cast<uint8_t>(sum + buf[i]);  // bytes 0-7 only
    if (sum == buf[LEN - 1]) {
        dist_cm = static_cast<uint16_t>(buf[2] | (buf[3] << 8));
        amp = static_cast<uint16_t>(buf[4] | (buf[5] << 8));
        ++good_frames;
        n = 0;
        return true;
    }

    // Bad checksum: the real frame may start inside these bytes, so keep everything from
    // the next "59 59" (or a trailing lone 59) instead of throwing all 9 bytes away.
    ++bad_frames;
    uint8_t i = 1;
    while (i < LEN && !(buf[i] == HDR && (i == LEN - 1 || buf[i + 1] == HDR))) ++i;
    n = static_cast<uint8_t>(LEN - i);
    for (uint8_t k = 0; k < n; ++k) buf[k] = buf[i + k];
    return false;  // n <= 8 here, so the shifted candidate cannot be complete yet
}

float lidarRangeM(uint16_t dist_cm, uint16_t amp) {
    if (amp < 100 || amp == 65535) return 0.0f;  // manual: distance unreliable (F5)
    return static_cast<float>(dist_cm) / 100.0f;
}

float lidarGuard(float latest, float prev) {
    return prev - latest > kLidarJumpM ? latest : (latest > prev ? latest : prev);
}

} // namespace rover
