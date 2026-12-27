// iBUS receiver test: prints all 14 channels plus the decoded robot controls.
//
// Wiring: receiver servo iBUS signal -> GP21 (pin 27, UART1 RX), GND -> pin 28,
//         receiver 5 V from the buck converter (or a USB 5 V supply on the bench).
//         Check the signal is 3.3 V logic first; if it reaches 5 V, add a 1k/2k divider.
//
// Watch: "connected" should go to "no" within 0.1 s of switching the transmitter off.

#include <Arduino.h>
#include <IBus.h>

constexpr int IBUS_RX = 21, IBUS_TX = 20;  // UART1 (Serial2); TX unused for now
constexpr uint32_t PRINT_PERIOD_MS = 100;

IBus rc(Serial2);

void setup() {
  Serial.begin(115200);
  Serial2.setRX(IBUS_RX);
  Serial2.setTX(IBUS_TX);
  Serial2.begin(115200);
}

void loop() {
  rc.poll();

  static uint32_t last_print = 0, frames_at_print = 0;
  if (millis() - last_print < PRINT_PERIOD_MS) return;
  const uint32_t elapsed = millis() - last_print;
  last_print = millis();
  const uint32_t fps = (rc.frames() - frames_at_print) * 1000 / elapsed;
  frames_at_print = rc.frames();

  Serial.printf("%s %3lu fps bad %lu | ch", rc.connected() ? "connected   " : "NOT connected",
                (unsigned long)fps, (unsigned long)rc.badFrames());
  for (int i = 0; i < IBus::NUM_CHANNELS; i++) Serial.printf(" %4u", rc.raw(i));
  Serial.printf(" | speed %+.2f turn %+.2f knobs %.2f %.2f enable %s | mode %d\n",
                rc.axis(IBus::SPEED), rc.axis(IBus::TURN), rc.knob(IBus::KNOB_1),
                rc.knob(IBus::KNOB_2), rc.switchOn(IBus::ENABLE) ? "ON" : "off",
                rc.switchPos<3>(IBus::MODE));
}
