// Non-blocking FlySky iBUS receiver decoder (servo iBUS output).
// Ported from mecanum/ibus.py: same frame format and channel layout.
//
// Frame: 0x20 0x40, 14 x uint16 little-endian channels (1000..2000),
//        uint16 LE checksum = 0xFFFF - sum(all preceding 30 bytes).
// Sent every ~7 ms at 115200 8N1, not inverted.
//
// Call poll() often (every loop); it only consumes bytes already waiting in
// the UART FIFO, so it never blocks the control loop.

#pragma once
#include <Arduino.h>

class IBus {
public:
  static constexpr int NUM_CHANNELS = 14;
  static constexpr uint32_t TIMEOUT_MS = 100;  // no valid frame for this long => signal lost

  // Channel layout, matching the mecanum robot's transmitter setup (0-based)
  static constexpr int TURN = 0;
  static constexpr int SPEED = 1;
  static constexpr int STRAFE = 3;
  static constexpr int KNOB_1 = 4;
  static constexpr int KNOB_2 = 5;
  static constexpr int ENABLE = 6;
  static constexpr int PASSTHROUGH = 7;
  static constexpr int MODE = 8;   // 3-position switch (transmitter channel 9): use switchPos<3>(MODE)

  explicit IBus(Stream &uart) : uart_(uart) {
    for (auto &c : channels_) c = 1500;
  }

  // Consume any waiting bytes. Returns true when a new valid frame arrived.
  bool poll() {
    bool got_frame = false;
    while (uart_.available()) {
      uint8_t b = uart_.read();
      if (pos_ == 0) {
        if (b != 0x20) continue;            // hunt for the header
      } else if (pos_ == 1) {
        if (b != 0x40) {                     // not a header after all
          pos_ = (b == 0x20) ? 1 : 0;        // ...but this byte may start one
          if (pos_) buf_[0] = b;
          continue;
        }
      }
      buf_[pos_++] = b;
      if (pos_ == FRAME_LEN) {
        pos_ = 0;
        if (checksumOk()) {
          for (int i = 0; i < NUM_CHANNELS; i++)
            channels_[i] = buf_[2 + 2 * i] | (buf_[3 + 2 * i] << 8);
          last_frame_ms_ = millis();
          frames_++;
          got_frame = true;
        } else {
          bad_frames_++;
        }
      }
    }
    return got_frame;
  }

  // Raw channel value, 1000..2000 (1500 = centre)
  uint16_t raw(int ch) const { return channels_[ch]; }

  // Stick/knob value scaled to -1..+1 (centre 0)
  float axis(int ch) const { return constrain((channels_[ch] - 1500) / 500.0f, -1.0f, 1.0f); }

  // Knob value scaled to 0..1
  float knob(int ch) const { return constrain((channels_[ch] - 1000) / 1000.0f, 0.0f, 1.0f); }

  // Two-position switch
  bool switchOn(int ch) const { return channels_[ch] > 1500; }

  // N-position switch: 0 .. N-1, nearest of N evenly spaced values across 1000..2000.
  // A 3-position switch sends 1000 / 1500 / 2000, giving 0 / 1 / 2.
  //   int mode = rc.switchPos<3>(IBus::ENABLE);
  template <int N>
  int switchPos(int ch) const {
    static_assert(N >= 2, "a switch needs at least 2 positions");
    const int v = constrain((int)channels_[ch], 1000, 2000) - 1000;  // 0..1000
    return (v * (N - 1) + 500) / 1000;                               // round to nearest
  }

  // True while frames are arriving. Treat false as failsafe.
  bool connected() const { return frames_ > 0 && (millis() - last_frame_ms_) < TIMEOUT_MS; }

  uint32_t frames() const { return frames_; }
  uint32_t badFrames() const { return bad_frames_; }

private:
  static constexpr int FRAME_LEN = 32;

  bool checksumOk() const {
    uint16_t sum = 0xFFFF;
    for (int i = 0; i < FRAME_LEN - 2; i++) sum -= buf_[i];
    return sum == (buf_[30] | (buf_[31] << 8));
  }

  Stream &uart_;
  uint8_t buf_[FRAME_LEN];
  int pos_ = 0;
  uint16_t channels_[NUM_CHANNELS];
  uint32_t last_frame_ms_ = 0;
  uint32_t frames_ = 0;
  uint32_t bad_frames_ = 0;
};
