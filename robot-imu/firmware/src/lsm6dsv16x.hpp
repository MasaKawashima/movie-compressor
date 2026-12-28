// LSM6DSV16X register-level driver for 16 sensors: slot k selects one sensor on each of two SPI buses.
// Bus must provide: void transfer(int slot, const uint8_t* tx, uint8_t* rx_top, uint8_t* rx_bottom, int n)
//                   void delayUs(uint32_t)
#pragma once
#include <cstdint>

#include "rimu/estimator.hpp"

namespace lsm {

enum Reg : uint8_t {
  IF_CFG = 0x03, ODR_TRIG_CFG = 0x06, INT1_CTRL = 0x0D, WHO_AM_I = 0x0F, CTRL1 = 0x10, CTRL2 = 0x11,
  CTRL3 = 0x12, CTRL6 = 0x15, CTRL8 = 0x17, OUT_TEMP_L = 0x20, HAODR_CFG = 0x62,
};
constexpr uint8_t kWhoAmI = 0x70, kRead = 0x80;
constexpr int kSlots = 8, kSensors = 16;             // sensor index = slot (top) or slot + 8 (bottom)
constexpr float kGyroLsb = 0.070f * rimu::kDeg;      // +-2000 dps
constexpr float kAccelLsb = 0.488e-3f * rimu::kGravity;  // +-16 g

// ODR-triggered mode: the reference on INT2 runs at kRate / kSamplesPerRef = 12.5 Hz.
// AN5763 table 15, ODR code 1001: nominal 800 Hz, at least 32 samples and 40 ms per reference period.
// 64 samples in 80 ms keep both margins and ask for exactly the nominal rate.
constexpr int kRate = 800, kSamplesPerRef = 64;
static_assert(kSamplesPerRef >= 32 && kSamplesPerRef * 1000 / kRate >= 40);

enum class Mode : uint8_t { kTriggered = 3, kFreeRunning = 1 };  // OP_MODE_XL / OP_MODE_G values (1 = high-accuracy ODR)

template <class Bus>
class Array {
 public:
  explicit Array(Bus& bus) : bus_(bus) {}

  // Resets every sensor and leaves it in power-down. Returns the number that answered.
  int reset() {
    writeAll(CTRL3, 0x01);  // SW_RESET, self clearing; also turns INT2 back into an output
    bus_.delayUs(10000);
    int found = 0;
    for (int slot = 0; slot < kSlots; ++slot) {
      uint8_t top, bottom;
      read(slot, WHO_AM_I, &top, &bottom, 1);
      id_[slot] = top, id_[slot + kSlots] = bottom;
      found += (top == kWhoAmI) + (bottom == kWhoAmI);
    }
    writeAll(IF_CFG, 0x01);   // SPI only
    writeAll(CTRL3, 0x44);    // BDU, IF_INC
    writeAll(CTRL6, 0x04);    // +-2000 dps
    writeAll(CTRL8, 0x03);    // +-16 g
    writeAll(INT1_CTRL, 0x02);  // gyro data ready on INT1 (only sensor 0 is wired)
    return found;
  }

  // Mode changes are only allowed in power-down.
  void start(Mode mode) {
    writeAll(CTRL1, 0), writeAll(CTRL2, 0);
    bus_.delayUs(1000);
    writeAll(HAODR_CFG, 0x02);  // 800 Hz rate family
    writeAll(ODR_TRIG_CFG, mode == Mode::kTriggered ? kSamplesPerRef : 0);
    const uint8_t ctrl = static_cast<uint8_t>(static_cast<uint8_t>(mode) << 4 | 0x9);  // 0x9 = 800 Hz
    writeAll(CTRL1, ctrl), writeAll(CTRL2, ctrl);
  }

  // One burst per slot: temperature, gyro, accel. ok[i] is false for absent or dead sensors.
  void sample(rimu::Vec3 (&gyro)[kSensors], rimu::Vec3 (&accel)[kSensors], bool (&ok)[kSensors]) {
    for (int slot = 0; slot < kSlots; ++slot) {
      uint8_t top[14], bottom[14];
      read(slot, OUT_TEMP_L, top, bottom, 14);
      decode(top, slot, gyro, accel, ok);
      decode(bottom, slot + kSlots, gyro, accel, ok);
    }
  }

  uint8_t id(int i) const { return id_[i]; }
  bool present(int i) const { return id_[i] == kWhoAmI; }
  float temperature(int i) const { return 25.0f + static_cast<float>(temp_[i]) / 256.0f; }

 private:
  void writeAll(uint8_t reg, uint8_t value) {
    for (int slot = 0; slot < kSlots; ++slot) {
      const uint8_t tx[2] = {reg, value};
      uint8_t a[2], b[2];
      bus_.transfer(slot, tx, a, b, 2);
    }
  }
  void read(int slot, uint8_t reg, uint8_t* top, uint8_t* bottom, int n) {
    uint8_t tx[16] = {static_cast<uint8_t>(reg | kRead)}, a[16], b[16];
    bus_.transfer(slot, tx, a, b, n + 1);
    for (int i = 0; i < n; ++i) top[i] = a[i + 1], bottom[i] = b[i + 1];
  }
  void decode(const uint8_t* p, int i, rimu::Vec3* gyro, rimu::Vec3* accel, bool* ok) {
    int16_t v[7];
    bool alive = false;  // a dead or missing chip reads as constant 0x00 or 0xFF
    for (int k = 0; k < 7; ++k) v[k] = static_cast<int16_t>(p[2 * k] | p[2 * k + 1] << 8);
    for (int k = 1; k < 7; ++k) alive = alive || (v[k] != 0 && v[k] != -1);
    temp_[i] = v[0];
    gyro[i] = {v[1] * kGyroLsb, v[2] * kGyroLsb, v[3] * kGyroLsb};
    accel[i] = {v[4] * kAccelLsb, v[5] * kAccelLsb, v[6] * kAccelLsb};
    ok[i] = alive && present(i);
  }

  Bus& bus_;
  uint8_t id_[kSensors] = {};
  int16_t temp_[kSensors] = {};
};

}  // namespace lsm
