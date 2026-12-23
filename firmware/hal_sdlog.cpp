// microSD logger. The control loop only copies a small POD into a FreeRTOS queue
// (never blocks); a low-priority task on core 0 formats with rover::formatRecordRow
// and writes, so an SD write stall can never delay the 50 Hz loop on core 1.
#include <Arduino.h>
#include <SD.h>
#include <SPI.h>

#include <atomic>

#include "hal.h"
#include "rover/pins.h"
#include "rover/record.h"

namespace hal {
namespace {
namespace pins = rover::pins;

struct Row { // raw values, formatted later on core 0 so the control loop skips snprintf for the SD copy
    long k;
    rover::RoverInputs in;
    rover::MotorCommands out;
};
static_assert(sizeof(Row) <= 80, "RAM figure below assumes <= 80 B per row");

// 32 rows = 640 ms at 50 Hz, covers a typical SD erase/write stall (100-500 ms) at ~2.5 kB of RAM.
constexpr UBaseType_t kQueueDepth = 32;
// Logging needs ~10 kB/s; 10 MHz leaves big margin and stays safe with MOSI/MISO routed via the GPIO matrix.
constexpr uint32_t kSpiHz = 10000000;
constexpr uint32_t kSyncMs = 1000; // fsync every 1 s: at most 1 s of rows lost on power cut
constexpr uint32_t kTaskStack = 4096; // bytes (Arduino-ESP32 counts stack in bytes)

SPIClass sd_spi(VSPI); // SPI3; SPI2 belongs to the FPGA, so the two never share a bus
File file;
QueueHandle_t queue = nullptr;
std::atomic<uint32_t> dropped{0};

void writerTask(void*) {
    char buf[rover::kRecordRowMax];
    Row r;
    uint32_t reported = 0, last_sync = millis();
    for (;;) {
        // Timeout so the periodic fsync also happens when rows stop arriving.
        if (xQueueReceive(queue, &r, pdMS_TO_TICKS(100)) == pdTRUE) {
            const uint32_t d = dropped.load();
            if (d != reported) { // a gap in k follows; the note tells a reader why
                const int n = snprintf(buf, sizeof buf, "# DROPPED %lu\n", static_cast<unsigned long>(d - reported));
                file.write(reinterpret_cast<const uint8_t*>(buf), n);
                reported = d;
            }
            const int n = rover::formatRecordRow(buf, sizeof buf, r.k, r.in, r.out);
            if (n > 0 && n < int(sizeof buf)) file.write(reinterpret_cast<const uint8_t*>(buf), n);
        }
        if (millis() - last_sync >= kSyncMs) {
            file.flush(); // fflush + fsync in this core version
            last_sync = millis();
        }
    }
}
} // namespace

bool sdlogInit(const char* header) {
    sd_spi.begin(pins::SD_SCK, pins::SD_MISO, pins::SD_MOSI, pins::SD_CS);
    if (!SD.begin(pins::SD_CS, sd_spi, kSpiHz)) return false;
    char path[16];
    for (int i = 0; i < 1000 && !file; ++i) { // next free /logNNN.csv: never overwrite an old run
        snprintf(path, sizeof path, "/log%03d.csv", i);
        if (!SD.exists(path)) file = SD.open(path, FILE_WRITE);
    }
    if (!file) return false;
    file.print(header);
    file.flush();
    queue = xQueueCreate(kQueueDepth, sizeof(Row));
    if (!queue) return false;
    // Core 0 (loop() runs on core 1), priority 1 = just above idle.
    return xTaskCreatePinnedToCore(writerTask, "sdlog", kTaskStack, nullptr, 1, nullptr, 0) == pdPASS;
}

void sdlogPush(long k, const rover::RoverInputs& in, const rover::MotorCommands& out) {
    if (!queue) return; // no card: serial log only
    const Row r{k, in, out};
    if (xQueueSend(queue, &r, 0) != pdTRUE) dropped.fetch_add(1); // full: drop, never wait
}

uint32_t sdlogDropped() { return dropped.load(); }

} // namespace hal
