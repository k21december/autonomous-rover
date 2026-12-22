// ESP32 side of the iCE40 sonar timer: one 10-byte SPI read per 20 ms tick.
// The FPGA does all the echo timing, so there are no interrupts here (v1's echo ISR is gone).
#include <Arduino.h>
#include <SPI.h>

#include "hal.h"
#include "rover/fpga_frame.h"
#include "rover/pins.h"

namespace {
using namespace rover::pins;

SPIClass fpga_spi(HSPI); // SPI2; SPI3 is the SD card's, so the two never share a bus
// Mode 0, MSB first, 4 MHz: the FPGA's max (fpga/README.md). Its MISO changes on the falling edge.
const SPISettings kSettings(4000000, MSBFIRST, SPI_MODE0);

float held[3] = {4.0f, 4.0f, 4.0f}; // no-target value until a sensor reports (same as v1 and the sim)
uint8_t last_seq[3];
bool have_seq = false; // false until the first good frame sets the seq baseline
uint32_t last_fresh_us[3];
uint32_t bad_frames = 0;
} // namespace

namespace hal {

void fpgaInit() {
    pinMode(FPGA_CS, OUTPUT);
    digitalWrite(FPGA_CS, HIGH); // plain GPIO, not hardware CS: we need a set gap before the first SCK
    fpga_spi.begin(FPGA_SCK, FPGA_MISO, -1, -1); // read-only link: no MOSI, no hardware SS
}

void fpgaTick(float range_m[3], bool fresh[3]) {
    uint8_t buf[rover::kFpgaFrameLen] = {}; // transferBytes clocks out zeros (no MOSI pin anyway)
    fpga_spi.beginTransaction(kSettings);
    digitalWrite(FPGA_CS, LOW); // this edge freezes the frame and fires the next ping
    // FPGA needs >= 500 ns from CS low to first SCK (2-flop CS sync at 12 MHz + latch).
    // delayMicroseconds polls a 1 us timer, so (1) can return after ~0 ns; (2) guarantees > 1 us.
    delayMicroseconds(2);
    fpga_spi.transferBytes(buf, buf, sizeof buf);
    digitalWrite(FPGA_CS, HIGH); // stays high ~20 ms until the next tick, far above the 3 clocks (250 ns) needed
    fpga_spi.endTransaction();

    rover::FpgaFrame f;
    const bool ok = rover::decodeFpgaFrame(buf, f);
    const uint32_t now = micros();
    for (int i = 0; i < 3; ++i) {
        fresh[i] = false;
        if (!ok) continue; // bad CRC: hold everything
        // First frame: take the value but not as fresh. The seq we would compare to is unknown
        // (the FPGA may have run while the ESP32 rebooted), so freshness starts on the next change.
        if (!have_seq || f.seq[i] != last_seq[i]) held[i] = rover::echoToRangeM(f.echo_us[i]);
        if (have_seq && f.seq[i] != last_seq[i]) {
            fresh[i] = true;
            last_fresh_us[i] = now;
        }
        last_seq[i] = f.seq[i];
    }
    if (ok) have_seq = true;
    else ++bad_frames;
    for (int i = 0; i < 3; ++i) range_m[i] = held[i];
}

uint32_t fpgaLastFreshUs(int i) { return last_fresh_us[i]; }
uint32_t fpgaBadFrames() { return bad_frames; }

} // namespace hal
