// Hello world: blinks the on-board LED and prints a line every half second.
// Proves the toolchain, the upload and the USB serial monitor before anything is wired.

#include <Arduino.h>

#if defined(PICO_RP2350)
static const char *CHIP = "RP2350";
#else
static const char *CHIP = "RP2040";
#endif

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
}

void loop() {
  static uint32_t count = 0;
  digitalWrite(LED_BUILTIN, count & 1);
  Serial.printf("hello from %s at %lu MHz | count %lu | up %lu ms | chip %.1f C\n",
                CHIP, (unsigned long)(rp2040.f_cpu() / 1000000), (unsigned long)count,
                (unsigned long)millis(), analogReadTemp());
  count++;
  delay(500);
}
