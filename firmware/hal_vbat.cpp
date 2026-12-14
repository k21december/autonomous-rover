// Battery sense on GPIO39 = ADC1 channel 3. ADC1 because ADC2 is unusable while Wi-Fi runs.
#include <Arduino.h>

#include "hal.h"
#include "rover/pins.h"

namespace {
// Divider 20k (top) / 10k (bottom): 8.4 V full 2S -> 2.8 V at the pin, inside the
// ~3.1 V usable span of the 11 dB attenuation. Must match the KiCad schematic.
constexpr float kVbatDividerRatio = (20.0f + 10.0f) / 10.0f;
} // namespace

namespace hal {

void vbatInit() { analogSetPinAttenuation(rover::pins::VBAT_SENSE, ADC_11db); }

// analogReadMilliVolts applies the eFuse calibration, so no per-board ADC fit is needed.
float vbatRead() { return analogReadMilliVolts(rover::pins::VBAT_SENSE) * 1e-3f * kVbatDividerRatio; }

} // namespace hal
