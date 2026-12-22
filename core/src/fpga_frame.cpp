// iCE40 sonar-timer frame decoder. Pure C++ so the host test and the firmware share it.
#include "rover/fpga_frame.h"

namespace rover {

// Bitwise, not a 256-byte table: 9 bytes at 50 Hz is ~72 shift steps, nothing to save.
uint8_t crc8Smbus(const uint8_t* data, size_t n) {
    uint8_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc = static_cast<uint8_t>(crc ^ data[i]);
        for (int b = 0; b < 8; ++b)
            crc = static_cast<uint8_t>((crc & 0x80u) ? (crc << 1) ^ 0x07u : crc << 1);
    }
    return crc;
}

bool decodeFpgaFrame(const uint8_t frame[kFpgaFrameLen], FpgaFrame& out) {
    if (crc8Smbus(frame, kFpgaFrameLen - 1) != frame[kFpgaFrameLen - 1]) return false;
    for (int i = 0; i < 3; ++i) {
        const uint8_t* p = frame + 3 * i; // {hi, lo, seq} per sensor, L F R
        out.echo_us[i] = static_cast<uint16_t>((p[0] << 8) | p[1]);
        out.seq[i] = p[2];
    }
    return true;
}

float echoToRangeM(uint16_t echo_us) {
    if (echo_us == kEchoTimeout || echo_us == kEchoStuckHigh) return 4.0f;
    return static_cast<float>(echo_us) * (343.0f * 0.5f * 1e-6f); // round trip at ~20 C
}

} // namespace rover
