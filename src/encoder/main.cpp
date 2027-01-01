// MT6835 encoder test: both encoders on SPI0, angle and speed printed 10 times a second.
// Turn each motor by hand: the angle should change smoothly over the full turn,
// one revolution = 360 deg, and the status should show no warnings.
//
// Wiring (both encoder boards, VCC at 3.3 V only):
//   MISO -> GP16 (pin 21)   SCK -> GP18 (pin 24)   MOSI -> GP19 (pin 25)   G -> GND
//   CS: encoder A -> GP17 (pin 22), encoder B -> GP22 (pin 29)
// Leave HVPP, A/B/Z, U/V/W and PWM unconnected. A silent encoder reads raw 2097151, status WOU.
//
// Status flags: W = weak magnetic field (magnet too far or off-centre),
//               O = overspeed, U = supply undervoltage.

#include <Arduino.h>
#include <SPI.h>
#include <SimpleFOC.h>
#include <SimpleFOCDrivers.h>
#include "encoders/mt6835/MagneticSensorMT6835.h"

constexpr int SPI_MISO = 16, SPI_SCK = 18, SPI_MOSI = 19;
constexpr int CS_A = 17, CS_B = 22;
constexpr uint32_t PRINT_PERIOD_MS = 100;

// 1 MHz to start: safe on long jumper wires. The MT6835 can run much faster.
MagneticSensorMT6835 encA(CS_A), encB(CS_B);

void printEncoder(const char *name, MagneticSensorMT6835 &e) {
  const uint32_t raw = e.readRawAngle21();
  const uint8_t st = e.getStatus();
  Serial.printf("%s raw %7lu  angle %7.2f deg  turns %+8.3f  speed %+7.2f rad/s  status %c%c%c",
                name, (unsigned long)raw, raw * 360.0f / MT6835_CPR, e.getAngle() / _2PI,
                e.getVelocity(), (st & MT6835_STATUS_WEAKFIELD) ? 'W' : '-',
                (st & MT6835_STATUS_OVERSPEED) ? 'O' : '-', (st & MT6835_STATUS_UNDERVOLT) ? 'U' : '-');
}

void setup() {
  Serial.begin(115200);
  const uint32_t start = millis();
  while (!Serial && millis() - start < 3000) {}

  SPI.setRX(SPI_MISO);
  SPI.setSCK(SPI_SCK);
  SPI.setTX(SPI_MOSI);
  encA.init(&SPI);
  encB.init(&SPI);
  // Weak pull-up on MISO: a chip that isn't answering then reads all 1s (raw 2097151,
  // status WOU) instead of 0, so "silent" can't be mistaken for "angle 0".
  gpio_pull_up(SPI_MISO);
  Serial.println("MT6835 encoders started. Turn the motors by hand.");
}

void loop() {
  encA.update();  // keeps the turn count and speed estimate up to date
  encB.update();

  static uint32_t last_print = 0;
  if (millis() - last_print < PRINT_PERIOD_MS) return;
  last_print = millis();
  printEncoder("A", encA);
  Serial.print("  |  ");
  printEncoder("B", encB);
  Serial.println();
}
