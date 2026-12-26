// MPU6050 test: tilt angle from a complementary filter, 1 kHz, printed 20 times a second.
//
// Wiring: MPU6050 VCC -> 3V3 OUT (pin 36), GND -> GND (pin 18),
//         SDA -> GP14 (pin 19), SCL -> GP15 (pin 20).
//
// Serial monitor (USB, 115200). Type a letter and press Enter:
//   z  re-calibrate the gyro (keep the IMU still)
//   r  toggle raw accelerometer/gyro output
//   p  toggle the status line
//   d  dump the raw data registers (diagnostics)

#include <Arduino.h>
#include <Wire.h>
#include <Mpu6050.h>

constexpr int IMU_SDA = 14, IMU_SCL = 15;
constexpr uint32_t IMU_PERIOD_US = 1000;
constexpr uint32_t PRINT_PERIOD_MS = 50;
constexpr size_t BURST_SIZES[] = {1, 2, 3, 6, 8, 14};

Mpu6050 imu(Wire1);
PitchFilter tilt;  // axis setup: see PitchFilter in lib/Mpu6050/Mpu6050.h
bool imu_ok = false, print_status = true, print_raw = false;
uint32_t samples = 0, errors = 0;

void calibrate() {
  Serial.println("Calibrating gyro: keep the IMU still...");
  imu.calibrateGyro();
  imu.read();
  tilt.reset(imu);
  Serial.printf("Gyro bias (deg/s): x %.2f  y %.2f  z %.2f\n", imu.bias[0], imu.bias[1], imu.bias[2]);
}

bool startImu() {
  if (!imu.begin()) {
    Serial.println("MPU6050: no answer on I2C1 (GP14 SDA, GP15 SCL). Check wiring and 3.3 V.");
    return false;
  }
  Serial.printf("MPU6050: WHO_AM_I 0x%02X | PWR_MGMT_1 0x%02X (want 0x01) | CONFIG 0x%02X (0x02) | GYRO 0x%02X (0x08) | ACCEL 0x%02X (0x08)\n",
                imu.whoAmI(), imu.reg(0x6B), imu.reg(0x1A), imu.reg(0x1B), imu.reg(0x1C));
  calibrate();
  return true;
}

void setup() {
  Serial.begin(115200);
  const uint32_t start = millis();
  while (!Serial && millis() - start < 3000) {}

  Wire1.setSDA(IMU_SDA);
  Wire1.setSCL(IMU_SCL);
  Wire1.begin();
  Wire1.setClock(400000);
  imu_ok = startImu();
}

void loop() {
  static uint32_t last_imu = micros(), last_print = millis(), last_retry = millis(), samples_at_print = 0;

  const uint32_t now = micros();
  if (imu_ok && now - last_imu >= IMU_PERIOD_US) {
    const float dt = (now - last_imu) * 1e-6f;
    last_imu = now;
    if (imu.read()) {
      tilt.update(imu, dt);
      samples++;
    } else {
      errors++;
    }
  }

  if (!imu_ok && millis() - last_retry > 1000) {  // keep trying until it answers
    last_retry = millis();
    imu_ok = startImu();
    last_imu = micros();
  }

  while (Serial.available()) {
    switch (Serial.read()) {
      case 'z': if (imu_ok) calibrate(); break;
      case 'r': print_raw = !print_raw; break;
      case 'p': print_status = !print_status; break;
      case 'b':
        for (size_t n : BURST_SIZES) {
          uint8_t buf[14] = {0};
          bool ok = imu.regs(0x3B, buf, n);
          Serial.printf("burst %2u %s:", (unsigned)n, ok ? "ok" : "FAIL");
          for (size_t i = 0; i < n; i++) Serial.printf(" %02X", buf[i]);
          Serial.println();
        }
        break;
      case 'd':  // dump the raw data registers
        Serial.print("raw 0x3B..0x48:");
        for (uint8_t r = 0x3B; r <= 0x48; r++) Serial.printf(" %02X", imu.reg(r));
        Serial.printf(" | PWR_MGMT_1 0x%02X\n", imu.reg(0x6B));
        {
          bool ok = imu.read();
          Serial.printf("burst read %s: acc %.3f %.3f %.3f  gyro %.2f %.2f %.2f  temp %.1f\n", ok ? "ok" : "FAILED",
                        imu.acc[0], imu.acc[1], imu.acc[2], imu.gyro[0], imu.gyro[1], imu.gyro[2], imu.tempC);
        }
        break;
    }
  }

  if (millis() - last_print >= PRINT_PERIOD_MS) {
    const uint32_t elapsed = millis() - last_print;
    last_print = millis();
    const uint32_t hz = (samples - samples_at_print) * 1000 / elapsed;
    samples_at_print = samples;
    if (print_status && imu_ok)
      Serial.printf("pitch %7.2f  acc %7.2f  rate %7.1f deg/s | %4lu Hz  errors %lu | %.1f C\n",
                    tilt.pitch, tilt.accPitch, tilt.rate, (unsigned long)hz, (unsigned long)errors, imu.tempC);
    if (print_raw && imu_ok)
      Serial.printf("  acc g: %6.3f %6.3f %6.3f   gyro deg/s: %7.2f %7.2f %7.2f\n",
                    imu.acc[0], imu.acc[1], imu.acc[2], imu.gyro[0], imu.gyro[1], imu.gyro[2]);
  }
}
