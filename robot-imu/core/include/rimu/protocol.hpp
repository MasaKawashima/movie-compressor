// Wire format shared by the firmware, robot STM32 boards and the Raspberry Pi. Little endian.
//   CAN : four classic 8-byte frames, IDs base+0 .. base+3
//   UART/USB : the same 32 bytes + CRC16, COBS encoded, 0x00 terminated
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

#include "estimator.hpp"

namespace rimu {

constexpr uint16_t kDefaultCanBase = 0x150;  // clear of RoboMaster motor IDs (0x1FE-0x20B, 0x2FE, 0x2FF)

// Commands to the IMU: ID base + 8, first byte selects.
constexpr uint16_t kCanCommandOffset = 8;
constexpr uint8_t kCanSetYaw = 1;       // followed by int32, 0.0001 deg
constexpr uint8_t kCanRecalibrate = 2;  // robot must be at rest; the yaw restarts at 0

enum Status : uint8_t { kCalibrated = 1, kStationary = 2, kSensorError = 4 };

struct Sample {
  Quat attitude;
  Vec3 rate;       // rad/s
  Vec3 accel;      // m/s^2
  float yaw = 0;   // rad, continuous
  uint8_t status = 0;
  uint8_t seq = 0; // identical in frames 1-3 of one sample
};

using Payload = std::array<uint8_t, 32>;  // bytes 8*i .. 8*i+7 are CAN frame base+i

namespace detail {
constexpr float kQuatLsb = 1.0f / 32767, kRateLsb = kDeg / 16, kAccelLsb = 0.01f, kYawLsb = kDeg / 10000;

inline int32_t quantize(float v, float lsb, float limit) {
  const float r = std::round(v / lsb);
  return static_cast<int32_t>(r > limit ? limit : r < -limit ? -limit : r);
}
inline void put16(uint8_t* p, float v, float lsb) {
  const auto u = static_cast<uint16_t>(quantize(v, lsb, 32767));
  p[0] = static_cast<uint8_t>(u);
  p[1] = static_cast<uint8_t>(u >> 8);
}
inline float get16(const uint8_t* p, float lsb) { return static_cast<int16_t>(p[0] | p[1] << 8) * lsb; }
}  // namespace detail

inline Payload pack(const Sample& s) {
  using namespace detail;
  Payload b{};
  put16(&b[0], s.attitude.w, kQuatLsb);
  put16(&b[2], s.attitude.x, kQuatLsb);
  put16(&b[4], s.attitude.y, kQuatLsb);
  put16(&b[6], s.attitude.z, kQuatLsb);
  put16(&b[8], s.rate.x, kRateLsb);
  put16(&b[10], s.rate.y, kRateLsb);
  put16(&b[12], s.rate.z, kRateLsb);
  put16(&b[16], s.accel.x, kAccelLsb);
  put16(&b[18], s.accel.y, kAccelLsb);
  put16(&b[20], s.accel.z, kAccelLsb);
  const auto yaw = static_cast<uint32_t>(quantize(s.yaw, kYawLsb, 2.0e9f));
  for (int i = 0; i < 4; ++i) b[24 + i] = static_cast<uint8_t>(yaw >> (8 * i));
  put16(&b[28], s.rate.z, kRateLsb);
  for (int f = 1; f < 4; ++f) {
    b[8 * f + 6] = s.status;
    b[8 * f + 7] = s.seq;
  }
  return b;
}

inline Sample unpack(const Payload& b) {
  using namespace detail;
  Sample s;
  s.attitude = {get16(&b[0], kQuatLsb), get16(&b[2], kQuatLsb), get16(&b[4], kQuatLsb), get16(&b[6], kQuatLsb)};
  s.rate = {get16(&b[8], kRateLsb), get16(&b[10], kRateLsb), get16(&b[12], kRateLsb)};
  s.accel = {get16(&b[16], kAccelLsb), get16(&b[18], kAccelLsb), get16(&b[20], kAccelLsb)};
  uint32_t yaw = 0;
  for (int i = 0; i < 4; ++i) yaw |= static_cast<uint32_t>(b[24 + i]) << (8 * i);
  s.yaw = static_cast<float>(static_cast<int32_t>(yaw)) * kYawLsb;
  s.status = b[30];
  s.seq = b[31];
  return s;
}

inline uint16_t crc16(const uint8_t* p, size_t n) {  // CRC-16/CCITT-FALSE
  uint16_t c = 0xFFFF;
  while (n--) {
    c = static_cast<uint16_t>(c ^ (*p++ << 8));
    for (int i = 0; i < 8; ++i) c = static_cast<uint16_t>(c & 0x8000 ? (c << 1) ^ 0x1021 : c << 1);
  }
  return c;
}

using SerialFrame = std::array<uint8_t, 36>;  // COBS code + 34 bytes + 0x00

inline SerialFrame encodeSerial(const Sample& s) {
  const Payload p = pack(s);
  const uint16_t crc = crc16(p.data(), p.size());
  SerialFrame out{};
  size_t code_at = 0;
  uint8_t code = 1;
  for (size_t i = 0; i < 34; ++i) {
    const uint8_t v = i < 32 ? p[i] : static_cast<uint8_t>(i == 32 ? crc & 0xFF : crc >> 8);
    if (v == 0) {
      out[code_at] = code;
      code_at = i + 1;
      code = 1;
    } else {
      out[i + 1] = v;
      ++code;
    }
  }
  out[code_at] = code;
  return out;
}

// Feed received bytes one at a time; push() returns true when `sample` holds a new valid sample.
class SerialDecoder {
 public:
  Sample sample;
  uint32_t errors = 0;

  bool push(uint8_t v) {
    if (v != 0) {
      if (n_ < buf_.size()) buf_[n_] = v;
      if (n_ <= buf_.size()) ++n_;
      return false;
    }
    const size_t n = n_;
    n_ = 0;
    if (n == 0) return false;
    if (n != buf_.size() || !decode()) {
      ++errors;
      return false;
    }
    return true;
  }

 private:
  bool decode() {
    for (size_t at = 0; at < buf_.size();) {  // replace each COBS code by the zero it stands for
      const uint8_t code = buf_[at];
      buf_[at] = 0;
      at += code;
      if (at > buf_.size()) return false;
    }
    Payload p;
    for (size_t i = 0; i < p.size(); ++i) p[i] = buf_[i + 1];
    if (crc16(p.data(), p.size()) != (buf_[33] | buf_[34] << 8)) return false;
    sample = unpack(p);
    return true;
  }
  std::array<uint8_t, 35> buf_{};
  size_t n_ = 0;
};

}  // namespace rimu
