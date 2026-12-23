// Thin hardware layer around controlStep(). Pins come from core/include/rover/pins.h.
#pragma once
#include <stdint.h>

#include "rover/control_step.h"

namespace hal {

// TB6612FNG x2. Init leaves STBY low until LEDC and direction pins are set up.
void motorsInit();
void motorsWrite(const float duty[4]); // FL, RL, FR, RR in [-1, 1]
void motorsOff();                      // STBY low: both drivers' outputs high-impedance

// iCE40UP5K sonar timer on SPI2 (FPGA_SCK/CS/MISO). Call once per tick: the CS
// falling edge makes the FPGA freeze its frame and fire the next sonar (round-robin),
// so the echo read on tick k+1 is the ping fired on tick k, as in v1 and the sim.
// range_m holds the last value of every sensor; fresh[i] = its seq changed.
// A frame with a bad CRC changes nothing and counts in fpgaBadFrames().
void fpgaInit();
void fpgaTick(float range_m[3], bool fresh[3]);
uint32_t fpgaLastFreshUs(int i); // micros() of the last fresh result from sensor i (0 = never)
uint32_t fpgaBadFrames();

// TF-Luna lidar on UART2 RX (GPIO34), 115200 8N1, 100 Hz frames, no TX.
// lidarTake returns the latest checksum-valid frame after rover::lidarGuard (metres, 0 = unreliable
// reading), or false if none arrived since the previous call.
void lidarInit();
bool lidarTake(float& m);
uint32_t lidarBadFrames(); // checksum failures since boot

// microSD logger on SPI3, writer task pinned to core 0. sdlogInit mounts the card,
// opens a new /logNNN.csv, writes the record header and starts the task; false if
// there is no card (the rover still drives). sdlogPush never blocks: if the queue
// is full the row is dropped and counted.
bool sdlogInit(const char* header);
void sdlogPush(long k, const rover::RoverInputs& in, const rover::MotorCommands& out);
uint32_t sdlogDropped();

// MPU-6050 gyro Z, +-250 deg/s. Returns false on an I2C error or wrong WHO_AM_I.
bool imuInit();
bool imuReadGyroZ(float& rad_s);

// Battery voltage through the divider on GPIO39 (ADC1).
void vbatInit();
float vbatRead();

} // namespace hal
