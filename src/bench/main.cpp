// Bench test: two motors in open loop + MPU6050 tilt readout. No encoders needed.
//
//   Core 1: both SimpleFOC motors (open-loop velocity), as fast as it can loop.
//   Core 0: MPU6050 at 1 kHz with a complementary filter, serial commands, status prints.
//
// Build target: bench. Wiring: see docs/wiring.html. Motor A on GP2-5, motor B on GP6-9, MPU6050 on I2C1
// (GP14 SDA, GP15 SCL, powered from 3.3 V), battery divider on GP26, Mini nFT on GP10/11.
//
// Serial monitor (USB, 115200). Motors start DISABLED. Commands:
//   E1 / E0    enable / disable both motors
//   T<rad/s>   both motors' target speed, e.g. T5 or T-5
//   A<rad/s>   motor A only           B<rad/s>  motor B only
//   L<volts>   voltage limit for both (capped at MAX_MOTOR_VOLTAGE)
//   Z          re-calibrate the gyro (keep the IMU still)
//   R          toggle raw accelerometer/gyro output
//   P          toggle the status line
//   ?          list commands

#include <Arduino.h>
#include <Wire.h>
#include <SimpleFOC.h>
#include <Mpu6050.h>

// ---- pins ----
constexpr int A_IN1 = 2, A_IN2 = 3, A_IN3 = 4, A_EN = 5;
constexpr int B_IN1 = 6, B_IN2 = 7, B_IN3 = 8, B_EN = 9;
constexpr int A_NFAULT = 10, B_NFAULT = 11;
constexpr int IMU_SDA = 14, IMU_SCL = 15;
constexpr int VBAT_PIN = 26;
constexpr float VBAT_DIVIDER = (47.0f + 10.0f) / 10.0f;  // 47k over 10k

// ---- motors ----
// 12 pole pairs, 0.6 ohm lead-to-lead: current ~= volts / 0.6 (0.5 V ~= 0.8 A).
// The Mini v1 (DRV8313) manages ~1.5 A continuous, 2.5 A peak.
constexpr int POLE_PAIRS = 12;
constexpr float SUPPLY_VOLTAGE = 12.0f;
constexpr float START_VOLTAGE = 0.5f;
constexpr float MAX_MOTOR_VOLTAGE = 1.0f;

// ---- IMU: axis setup lives in PitchFilter (lib/Mpu6050/Mpu6050.h) ----
constexpr uint32_t IMU_PERIOD_US = 1000;
constexpr uint32_t PRINT_PERIOD_MS = 50;

// ---- shared between the cores ----
volatile float target_a = 0, target_b = 0;
volatile float voltage_limit = START_VOLTAGE;
volatile bool motors_enabled = false;
volatile bool motors_ok = false;
volatile bool core1_go = false;
volatile uint32_t core1_loops = 0;

// =====================================================================
// Core 1: motors
// =====================================================================
BLDCMotor motorA(POLE_PAIRS), motorB(POLE_PAIRS);
BLDCDriver3PWM driverA(A_IN1, A_IN2, A_IN3, A_EN);
BLDCDriver3PWM driverB(B_IN1, B_IN2, B_IN3, B_EN);

bool initMotor(BLDCMotor &m, BLDCDriver3PWM &d, const char *name) {
  d.voltage_power_supply = SUPPLY_VOLTAGE;
  d.voltage_limit = MAX_MOTOR_VOLTAGE;  // hard ceiling, whatever L is set to
  if (!d.init()) {
    Serial.printf("%s: driver init failed - check pins\n", name);
    return false;
  }
  m.linkDriver(&d);
  m.voltage_limit = START_VOLTAGE;
  m.controller = MotionControlType::velocity_openloop;
  if (!m.init()) {
    Serial.printf("%s: motor init failed\n", name);
    return false;
  }
  m.disable();
  return true;
}

void setup1() {
  while (!core1_go) {}  // let core 0 open the serial port first
  bool a = initMotor(motorA, driverA, "Motor A");
  bool b = initMotor(motorB, driverB, "Motor B");
  motors_ok = a && b;
  Serial.println(motors_ok ? "Motors ready (disabled). E1 to enable, T5 to spin."
                           : "Motor init failed: motors stay off.");
}

void loop1() {
  if (!motors_ok) return;
  static bool enabled = false;
  if (motors_enabled != enabled) {
    enabled = motors_enabled;
    if (enabled) { motorA.enable(); motorB.enable(); }
    else { motorA.disable(); motorB.disable(); }
  }
  const float vl = voltage_limit;
  motorA.voltage_limit = vl;
  motorB.voltage_limit = vl;
  motorA.move(target_a);
  motorB.move(target_b);
  core1_loops = core1_loops + 1;
}

// =====================================================================
// Core 0: IMU, commands, status
// =====================================================================
Commander command(Serial);
Mpu6050 imu(Wire1);
PitchFilter tilt;
bool imu_ok = false;
bool print_status = true, print_raw = false;
uint32_t imu_samples = 0, imu_errors = 0;

void calibrateGyro() {
  Serial.println("Calibrating gyro: keep the IMU still...");
  imu.calibrateGyro();
  imu.read();
  tilt.reset(imu);
  Serial.printf("Gyro bias (deg/s): x %.2f  y %.2f  z %.2f\n", imu.bias[0], imu.bias[1], imu.bias[2]);
}

bool imuInit() {
  if (!imu.begin()) {
    Serial.println("MPU6050: no answer on I2C1 (GP14 SDA, GP15 SCL)");
    return false;
  }
  Serial.printf("MPU6050: WHO_AM_I = 0x%02X\n", imu.whoAmI());
  return true;
}

float scalarArg(char *cmd, float current) {
  float v = current;
  command.scalar(&v, cmd);
  return v;
}
void cmdEnable(char *c) { motors_enabled = scalarArg(c, motors_enabled ? 1 : 0) > 0.5f; }
void cmdBoth(char *c) { const float v = scalarArg(c, target_a); target_a = v; target_b = v; }
void cmdA(char *c) { target_a = scalarArg(c, target_a); }
void cmdB(char *c) { target_b = scalarArg(c, target_b); }
void cmdLimit(char *c) { voltage_limit = constrain(scalarArg(c, voltage_limit), 0.0f, MAX_MOTOR_VOLTAGE); }
void cmdZero(char *) { if (imu_ok) calibrateGyro(); }
void cmdRaw(char *) { print_raw = !print_raw; }
void cmdPrint(char *) { print_status = !print_status; }

void setup() {
  Serial.begin(115200);
  const uint32_t start = millis();
  while (!Serial && millis() - start < 3000) {}
  SimpleFOCDebug::enable(&Serial);

  pinMode(A_NFAULT, INPUT_PULLUP);
  pinMode(B_NFAULT, INPUT_PULLUP);
  analogReadResolution(12);

  Wire1.setSDA(IMU_SDA);
  Wire1.setSCL(IMU_SCL);
  Wire1.begin();
  Wire1.setClock(400000);
  imu_ok = imuInit();
  if (imu_ok) calibrateGyro();

  command.add('E', cmdEnable, "enable motors 1/0");
  command.add('T', cmdBoth, "both targets [rad/s]");
  command.add('A', cmdA, "motor A target [rad/s]");
  command.add('B', cmdB, "motor B target [rad/s]");
  command.add('L', cmdLimit, "voltage limit [V]");
  command.add('Z', cmdZero, "re-calibrate gyro");
  command.add('R', cmdRaw, "toggle raw IMU output");
  command.add('P', cmdPrint, "toggle status line");

  core1_go = true;  // let core 1 set up the motors
}

void loop() {
  static uint32_t last_imu = micros(), last_print = millis(), last_retry = millis();
  static uint32_t samples_at_print = 0, loops_at_print = 0;

  const uint32_t now = micros();
  if (now - last_imu >= IMU_PERIOD_US) {
    const float dt = (now - last_imu) * 1e-6f;
    last_imu = now;
    if (imu_ok && imu.read()) {
      tilt.update(imu, dt);
      imu_samples++;
    } else if (imu_ok) {
      imu_errors++;
    }
  }

  if (!imu_ok && millis() - last_retry > 1000) {  // keep trying until the IMU answers
    last_retry = millis();
    if ((imu_ok = imuInit())) calibrateGyro();
  }

  command.run();

  if (millis() - last_print >= PRINT_PERIOD_MS) {
    const uint32_t elapsed = millis() - last_print;
    last_print = millis();
    const uint32_t imu_hz = (imu_samples - samples_at_print) * 1000 / elapsed;
    const uint32_t motor_hz = (core1_loops - loops_at_print) * 1000 / elapsed;
    samples_at_print = imu_samples;
    loops_at_print = core1_loops;
    const float vbat = analogRead(VBAT_PIN) * 3.3f / 4095.0f * VBAT_DIVIDER;
    const char fa = digitalRead(A_NFAULT) ? '-' : 'F';
    const char fb = digitalRead(B_NFAULT) ? '-' : 'F';

    if (print_status)
      Serial.printf("pitch %7.2f  acc %7.2f  rate %7.1f | A %5.1f B %5.1f L %.2f %s | vbat %5.2f | fault %c%c | imu %4lu Hz err %lu | motor loop %6lu Hz\n",
                    tilt.pitch, tilt.accPitch, tilt.rate, target_a, target_b, voltage_limit,
                    motors_enabled ? "ON " : "off", vbat, fa, fb,
                    (unsigned long)imu_hz, (unsigned long)imu_errors, (unsigned long)motor_hz);
    if (print_raw)
      Serial.printf("  acc g: %6.3f %6.3f %6.3f   gyro deg/s: %7.2f %7.2f %7.2f\n",
                    imu.acc[0], imu.acc[1], imu.acc[2], imu.gyro[0], imu.gyro[1], imu.gyro[2]);
  }
}
