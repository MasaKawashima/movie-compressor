#pragma once
#include <cstdint>
#include <cstring>

#include "board.hpp"
#include "lsm6dsv16x.hpp"
#include "rimu/protocol.hpp"

struct Settings {
  uint32_t magic = 0x52494D31;  // "RIM1"; change when the layout changes
  float scale_z = 1.0f;         // gyro sensitivity correction, see the "turns" command
  uint16_t can_base = rimu::kDefaultCanBase;
  uint16_t rate_hz = 200;       // output rate
  uint16_t crc = 0;
  uint16_t pad = 0;

  uint16_t computeCrc() const { return rimu::crc16(reinterpret_cast<const uint8_t*>(this), offsetof(Settings, crc)); }
  bool sane() const {
    return scale_z > 0.9f && scale_z < 1.1f && can_base <= 0x7F0 && rate_hz >= 1 && rate_hz <= lsm::kRate && lsm::kRate % rate_hz == 0;
  }
  static Settings load() {
    Settings s;
    std::memcpy(&s, board::flashData(), sizeof s);
    return s.magic == Settings{}.magic && s.crc == s.computeCrc() && s.sane() ? s : Settings{};
  }
  void save() {
    crc = computeCrc();
    board::flashSave(this, sizeof *this);
  }
};
