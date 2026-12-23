// TF-Luna lidar on UART2, receive only (docs/facts.md F3-F6). Arduino-ESP32 4.0.0 HardwareSerial.
#include <Arduino.h>

#include "hal.h"
#include "rover/lidar_frame.h"
#include "rover/pins.h"

namespace hal {

static HardwareSerial g_uart(2);
static rover::LidarParser g_parser;  // only touched by the UART event task after init
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static float g_range_m = 0.0f;  // latest frame after lidarGuard, guarded by g_mux
static float g_prev_m = 0.0f;   // previous raw frame (UART event task only)
static uint32_t g_seq = 0;      // bumps once per valid frame, guarded by g_mux
static uint32_t g_taken = 0;    // seq seen by the last lidarTake (control loop only)

// Runs in the core's UART event task, which the RX interrupt (FIFO-full or RX timeout) wakes.
// It is not the ISR itself, so Serial reads are allowed here.
static void onRx() {
    while (g_uart.available() > 0) {
        if (!g_parser.feed(static_cast<uint8_t>(g_uart.read()))) continue;
        const float m = rover::lidarRangeM(g_parser.dist_cm, g_parser.amp);
        const float guarded = rover::lidarGuard(m, g_prev_m);
        g_prev_m = m;
        portENTER_CRITICAL(&g_mux);  // float + seq must change together for lidarTake
        // Latest frame through the noise guard (core/lidar_frame.h), same rule as the sim.
        g_range_m = guarded;
        ++g_seq;
        portEXIT_CRITICAL(&g_mux);
    }
}

void lidarInit() {
    g_uart.onReceive(onRx, false);  // false: also fire on FIFO-full, not only on RX timeout
    g_uart.begin(115200, SERIAL_8N1, rover::pins::LIDAR_RX, -1);  // -1: no TX pin wired (F4)
    // One frame is 9 bytes (~0.8 ms at 115200). Fire at 9 bytes or after 2 idle symbols
    // (~0.2 ms), so a frame reaches the parser about 1 ms after the sensor starts sending it.
    g_uart.setRxFIFOFull(9);
    g_uart.setRxTimeout(2);
}

bool lidarTake(float& m) {
    portENTER_CRITICAL(&g_mux);
    const bool fresh = g_seq != g_taken;
    if (fresh) {
        m = g_range_m;
        g_taken = g_seq;
    }
    portEXIT_CRITICAL(&g_mux);
    return fresh;
}

// No lock: a single aligned 32-bit load is atomic on Xtensa, and a count may be one frame stale.
uint32_t lidarBadFrames() { return g_parser.bad_frames; }

} // namespace hal
