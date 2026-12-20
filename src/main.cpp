// Open-loop velocity test: SimpleFOC on a Pico 2 (RP2350) with a 3-PWM driver
// (SimpleFOC Mini / SimpleFOC Shield) and a gimbal BLDC motor. No encoder needed.
//
// Wiring (Pico 2 -> driver):
//   GP2  -> IN1        GP3 -> IN2        GP4 -> IN3        GP5 -> EN
//   GND  -> GND        (common ground with the motor supply is essential)
//   Motor supply (e.g. 12 V) -> driver VM/VIN. The three motor wires -> M1/M2/M3 (any order;
//   swapping two of them only reverses the direction).
//
// Serial monitor (USB, 115200), commands:
//   T<rad/s>  target velocity, e.g. T10 or T-5
//   L<volts>  voltage applied to the motor, e.g. L2
//   ?         list commands

#include <Arduino.h>
#include <SimpleFOC.h>

// ---- adjust these for your hardware ----
constexpr int PIN_IN1 = 2;
constexpr int PIN_IN2 = 3;
constexpr int PIN_IN3 = 4;
constexpr int PIN_EN = 5;
constexpr int POLE_PAIRS = 12;          // count magnets / 2; most 22xx/28xx gimbal motors have 7
constexpr float SUPPLY_VOLTAGE = 12.0f;
// Measured 0.6 ohm lead-to-lead (0.3 V at 0.5 A); phase resistance (star) ~0.3 ohm, KV 316.
// Rough current ~= volts / 0.6: 0.5 V ~= 0.8 A, 1.0 V ~= 1.7 A. The DRV8313 manages ~1.5 A
// continuous, 2.5 A peak. Raise with L only in small steps and feel the motor/driver.
constexpr float MOTOR_VOLTAGE = 0.5f;
constexpr float MAX_MOTOR_VOLTAGE = 1.0f;  // hard ceiling: L cannot exceed this
// ----------------------------------------

BLDCMotor motor(POLE_PAIRS);
BLDCDriver3PWM driver(PIN_IN1, PIN_IN2, PIN_IN3, PIN_EN);
Commander command(Serial);

float target_velocity = 5.0f;  // rad/s

void doTarget(char *cmd) { command.scalar(&target_velocity, cmd); }
void doLimit(char *cmd) { command.scalar(&motor.voltage_limit, cmd); }

void setup() {
  Serial.begin(115200);
  const uint32_t start = millis();
  while (!Serial && millis() - start < 3000) {}  // give USB serial a moment to attach

  SimpleFOCDebug::enable(&Serial);

  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = MAX_MOTOR_VOLTAGE;  // hard ceiling, whatever L is set to
  if (!driver.init()) {
    Serial.println("Driver init failed - check pins");
    return;
  }

  motor.linkDriver(&driver);
  motor.voltage_limit = MOTOR_VOLTAGE;
  motor.controller = MotionControlType::velocity_openloop;
  if (!motor.init()) {
    Serial.println("Motor init failed");
    return;
  }

  command.add('T', doTarget, "target velocity [rad/s]");
  command.add('L', doLimit, "voltage limit [V]");

  Serial.println("Motor ready. T<rad/s> sets speed, L<V> sets voltage.");
}

void loop() {
  motor.move(target_velocity);
  command.run();
}
