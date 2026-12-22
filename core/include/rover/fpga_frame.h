// Decoder for the iCE40 sonar-timer SPI frame (fpga/README.md "SPI frame").
// 10 bytes MSB first: {L_hi L_lo L_seq F_hi F_lo F_seq R_hi R_lo R_seq CRC},
// CRC-8/SMBUS (poly 0x07, init 0) over bytes 0-8. Test vectors: fpga/tb/crc_vectors.txt.
#pragma once
#include <cstddef>
#include <cstdint>

namespace rover {

constexpr size_t kFpgaFrameLen = 10;
constexpr uint16_t kEchoTimeout = 0xFFFF;   // no valid echo before the 30 ms timeout
constexpr uint16_t kEchoStuckHigh = 0xFFFE; // echo still high at the timeout

uint8_t crc8Smbus(const uint8_t* data, size_t n);

struct FpgaFrame {
    uint16_t echo_us[3]; // left, front, right
    uint8_t seq[3];
};

// Returns false (and leaves out untouched) when the CRC does not match.
bool decodeFpgaFrame(const uint8_t frame[kFpgaFrameLen], FpgaFrame& out);

// Range in metres from an echo width: echo_us * 343 / 2 / 1e6, or 4.0 m (the sim's
// no-target value) for either status code.
float echoToRangeM(uint16_t echo_us);

} // namespace rover
