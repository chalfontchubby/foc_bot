// Minimal MPU6050 driver plus a complementary filter for one tilt axis.
//
// Settings: 1 kHz sample rate, built-in low-pass ~94/98 Hz (accel/gyro),
// gyro +-500 deg/s, accel +-4 g. Readings: acc in g, gyro in deg/s (bias removed).

#pragma once
#include <Arduino.h>
#include <Wire.h>

class Mpu6050 {
public:
  explicit Mpu6050(TwoWire &wire, uint8_t addr = 0x68) : w_(wire), addr_(addr) {}

  // Returns false if nothing answers. Genuine parts report WHO_AM_I 0x68;
  // clones often report 0x70, 0x72 or 0x98 and still work.
  bool begin() {
    if (!readRegs(0x75, &who_, 1)) return false;
    write(0x6B, 0x80);  // reset
    delay(100);
    write(0x6B, 0x00);  // wake (some clones ignore a combined wake + clock write)
    delay(10);
    write(0x6B, 0x01);  // clock from the X gyro PLL
    delay(10);
    write(0x1A, 0x02);  // DLPF: accel 94 Hz, gyro 98 Hz, 1 kHz internal rate
    write(0x19, 0x00);  // sample rate = 1 kHz / (1 + 0)
    write(0x1B, 0x08);  // gyro +-500 deg/s (65.5 LSB per deg/s)
    write(0x1C, 0x08);  // accel +-4 g (8192 LSB per g)
    return true;
  }

  uint8_t whoAmI() const { return who_; }

  // Read one register (0xFF if the read fails). For diagnostics.
  uint8_t reg(uint8_t r) { uint8_t v = 0xFF; readRegs(r, &v, 1); return v; }
  bool regs(uint8_t r, uint8_t *buf, size_t n) { return readRegs(r, buf, n); }

  // One burst read of accel + temp + gyro (14 bytes, about 0.4 ms at 400 kHz).
  bool read() {
    uint8_t b[14];
    if (!readRegs(0x3B, b, 14)) return false;
    // Not "word": Arduino.h defines word() as a macro (makeWord), which silently ate the data.
    auto be16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
    for (int i = 0; i < 3; i++) {
      acc[i] = be16(2 * i) / 8192.0f;
      gyro[i] = be16(8 + 2 * i) / 65.5f - bias[i];
    }
    tempC = be16(6) / 340.0f + 36.53f;
    return true;
  }

  // Average the gyro while the IMU is still; the result is subtracted from every read.
  void calibrateGyro(int samples = 500) {
    float sum[3] = {0, 0, 0};
    for (int i = 0; i < 3; i++) bias[i] = 0;
    int good = 0;
    for (int k = 0; k < samples; k++) {
      if (read()) {
        for (int i = 0; i < 3; i++) sum[i] += gyro[i];
        good++;
      }
      delay(2);
    }
    if (good) for (int i = 0; i < 3; i++) bias[i] = sum[i] / good;
  }

  float acc[3] = {0, 0, 0};   // g
  float gyro[3] = {0, 0, 0};  // deg/s
  float bias[3] = {0, 0, 0};  // deg/s
  float tempC = 0;

private:
  bool write(uint8_t reg, uint8_t val) {
    w_.beginTransmission(addr_);
    w_.write(reg);
    w_.write(val);
    return w_.endTransmission() == 0;
  }

  bool readRegs(uint8_t reg, uint8_t *buf, size_t n) {
    w_.beginTransmission(addr_);
    w_.write(reg);
    if (w_.endTransmission(false) != 0) return false;
    if (w_.requestFrom(addr_, n) != n) return false;
    for (size_t i = 0; i < n; i++) buf[i] = w_.read();
    return true;
  }

  TwoWire &w_;
  uint8_t addr_;
  uint8_t who_ = 0;
};

// Tilt about the wheel axle from one gyro axis and two accelerometer axes.
// Axis indices: x=0, y=1, z=2. Default: axle along the IMU's X axis, Y forward, Z up
// (module flat, chip facing up).
//   For an axle along Y instead: accFwd = 0, gyroAxis = 1, gyroSign = +1.
// Why gyroSign is -1 here: turning +theta about X (right-hand rule) gives a_y = +sin(theta),
// but accelPitch() uses -a_fwd (correct for the Y-axle case), so the gyro must be negated to match.
// Check: tilt the board quickly. "pitch" should move the same way as "acc" at once.
// If pitch first jumps the wrong way and then creeps back, flip gyroSign.
// If "acc" reads about +-180 deg when level, the module is upside down: negate accUp's reading.
struct PitchFilter {
  int accFwd = 1, accUp = 2, gyroAxis = 0;
  float gyroSign = -1.0f;
  float pitchSign = 1.0f;  // flip to make "leaning forward" positive
  // Gyro weight. Time constant = dt / (1 - alpha): 0.998 at 1 kHz is ~0.5 s. Longer rides out
  // the wheels' own acceleration (which tips "acc" ~6 deg per m/s^2); shorter corrects drift faster.
  float alpha = 0.998f;

  float pitch = 0, accPitch = 0, rate = 0;  // deg, deg, deg/s

  // Tilt from gravity: atan2(-a_fwd, a_up).
  float accelPitch(const Mpu6050 &imu) const {
    return pitchSign * atan2f(-imu.acc[accFwd], imu.acc[accUp]) * RAD_TO_DEG;
  }

  void reset(const Mpu6050 &imu) { pitch = accPitch = accelPitch(imu); rate = 0; }

  void update(const Mpu6050 &imu, float dt) {
    accPitch = accelPitch(imu);
    rate = gyroSign * pitchSign * imu.gyro[gyroAxis];
    pitch = alpha * (pitch + rate * dt) + (1.0f - alpha) * accPitch;
  }
};
