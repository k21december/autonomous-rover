// TF-Luna UART output frame parser (docs/facts.md F5, F6).
// Frame: 59 59 DistL DistH AmpL AmpH TempL TempH Sum, Sum = low byte of the sum of bytes 0-7.
// Byte-at-a-time so the firmware's UART callback and the host ctest drive the same code.
#pragma once
#include <cstdint>

namespace rover {

struct LidarParser {
    uint8_t buf[9] = {};
    uint8_t n = 0;            // bytes of the current candidate frame held in buf
    uint16_t dist_cm = 0;     // last valid frame
    uint16_t amp = 0;
    uint32_t good_frames = 0;
    uint32_t bad_frames = 0;  // frames with both header bytes but a wrong checksum

    // Feed one received byte. Returns true when this byte completes a checksum-valid
    // frame; dist_cm and amp then hold it. After a bad checksum the parser resyncs
    // on the next 0x59 0x59 inside the bytes already received, so no frame is lost
    // when garbage happens to start with 0x59.
    bool feed(uint8_t b);
};

// Metres for the controller, or 0 when the manual calls the distance unreliable
// (Amp < 100 or Amp == 65535, F5).
float lidarRangeM(uint16_t dist_cm, uint16_t amp);

// Noise guard on the latest frame, given the previous raw frame (both in metres, 0 = unreliable).
// A drop of more than kLidarJumpM is a new object and is used at once (pop-up reaction stays one
// frame). A smaller dip is treated as noise: the larger of the two frames is used, so one noisy
// frame cannot pull the reading under the AVOID threshold.
constexpr float kLidarJumpM = 0.30f;  // 7 sigma of the difference of two frames (3 cm noise each); the rover moves 5.5 mm per frame
float lidarGuard(float latest, float prev);

} // namespace rover
