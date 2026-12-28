// robot-imu firmware: 16 IMUs -> one attitude, sent on CAN, UART and USB.
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "board.hpp"
#include "lsm6dsv16x.hpp"
#include "rimu/array.hpp"
#include "rimu/estimator.hpp"
#include "rimu/protocol.hpp"
#include "settings.hpp"
#include "tusb.h"

using namespace rimu;

namespace {

constexpr float kDt = 1.0f / lsm::kRate;
constexpr uint32_t kPeriodUs = 1000000 / lsm::kRate;

Settings settings;
board::ImuBus bus;
lsm::Array<board::ImuBus> imus(bus);
ImuArray<lsm::kSensors> array;
Estimator est;
bool synced = false;   // sensors locked to IMU_SYNC
bool imu_fault = false;
uint32_t missed = 0;   // sample periods without data
uint32_t busy_us = 0;  // longest processing time of one sample
uint32_t rate_count = 0, measured_rate = 0;

Estimator makeEstimator() {
  Config c;
  c.gyro_scale = {1, 1, settings.scale_z};
  return Estimator(c);
}

// ---- text console on USB and UART. The first typed line stops that port's binary stream; "run" resumes it. ----
struct Port {
  bool usb;
  bool streaming = true;
  char line[48] = {};
  int len = 0;

  void write(const uint8_t* p, int n) {
    if (!usb) return board::uartWrite(p, n);
    if (tud_cdc_connected() && tud_cdc_write_available() >= static_cast<uint32_t>(n)) {
      tud_cdc_write(p, static_cast<uint32_t>(n));
      tud_cdc_write_flush();
    }
  }
  __attribute__((format(printf, 2, 3))) void print(const char* fmt, ...) {
    char s[112];
    va_list args;
    va_start(args, fmt);
    const int n = vsnprintf(s, sizeof s, fmt, args);
    va_end(args);
    write(reinterpret_cast<const uint8_t*>(s), n < static_cast<int>(sizeof s) ? n : static_cast<int>(sizeof s) - 1);
  }
};
Port ports[2] = {{.usb = true}, {.usb = false}};

int milli(float v) { return static_cast<int>(lroundf(v * 1000)); }

void help(Port& p) {
  p.print("info | zero | cal | turns N | rate HZ | id HEX\r\n");
  p.print("save | run | dfu\r\n");
}

void info(Port& p) {
  p.print("sensors %d/%d %s %luHz missed %lu busy %luus\r\n", array.count(), lsm::kSensors, synced ? "sync" : "FREE-RUNNING",
          static_cast<unsigned long>(measured_rate), static_cast<unsigned long>(missed), static_cast<unsigned long>(busy_us));
  char ids[lsm::kSensors + 2];
  for (int i = 0, k = 0; i < lsm::kSensors; ++i) {
    if (i == lsm::kSlots) ids[k++] = ' ';
    ids[k++] = !imus.present(i) ? 'x' : array.used(i) ? 'o' : '?';
    ids[k] = 0;
  }
  p.print("top U10-17 / bottom U20-27: %s\r\n", ids);
  const Vec3 b = est.bias();
  p.print("%s yaw %d mdeg, bias %d %d %d mdps, %d mC\r\n", est.calibrated() ? "calibrated" : "CALIBRATING", milli(est.yaw() / kDeg),
          milli(b.x / kDeg), milli(b.y / kDeg), milli(b.z / kDeg), milli(imus.temperature(0)));
  p.print("id 0x%X rate %u scale_z %d ppm%s\r\n", settings.can_base, settings.rate_hz,
          static_cast<int>(lroundf(settings.scale_z * 1e6f)), board::hseFailed() ? " CRYSTAL FAILED" : "");
}

void command(Port& p, char* s) {
  p.streaming = false;
  char* arg = std::strchr(s, ' ');
  if (arg) *arg++ = 0;
  const auto is = [s](const char* name) { return std::strcmp(s, name) == 0; };
  Settings next = settings;
  if (is("run")) {
    p.streaming = true;
    return;
  } else if (is("info")) {
    return info(p);
  } else if (is("zero")) {
    est.setYaw(0);
  } else if (is("cal")) {
    est.recalibrate();
  } else if (is("turns") && arg) {  // after "zero", turn the board exactly N times, then "turns N"
    const float target = std::fabs(strtof(arg, nullptr)) * 2 * kPi, seen = std::fabs(est.yaw());
    next.scale_z = seen > 1 ? settings.scale_z * target / seen : 0;
    if (!next.sane()) return p.print("error: turned %d mdeg, that does not match\r\n", milli(seen / kDeg));
    settings = next;
    est.setGyroScale({1, 1, settings.scale_z});
    est.setYaw(0);
    return p.print("scale_z %d ppm, \"save\" to keep\r\n", static_cast<int>(lroundf(settings.scale_z * 1e6f)));
  } else if (is("rate") && arg) {
    next.rate_hz = static_cast<uint16_t>(std::atoi(arg));
    if (!next.sane()) return p.print("error: rate must divide %d\r\n", lsm::kRate);
    settings = next;
  } else if (is("id") && arg) {
    next.can_base = static_cast<uint16_t>(std::strtoul(arg, nullptr, 16));
    if (!next.sane()) return p.print("error: id 0 to 7F0\r\n");
    settings = next;
    board::canInit(static_cast<uint16_t>(settings.can_base + kCanCommandOffset));
  } else if (is("save")) {
    settings.save();
  } else if (is("dfu")) {
    p.print("bootloader\r\n");
    for (uint32_t t = board::micros(); board::micros() - t < 50000;) tud_task(), board::uartPump();
    tud_disconnect();
    board::delayUs(20000);
    board::rebootToBootloader();
  } else {
    return help(p);
  }
  p.print("ok\r\n");
}

void receive(Port& p, int c) {
  if (c < 0) return;
  if (c == '\r' || c == '\n') {
    p.line[p.len] = 0;
    if (p.len > 0) command(p, p.line);
    p.len = 0;
  } else if (c >= ' ' && c < 127 && p.len < static_cast<int>(sizeof p.line) - 1) {
    p.line[p.len++] = static_cast<char>(c);
  }
}

// ---- CAN ----
board::CanFrame can_queue[4];
int can_next = 4;
uint32_t can_since = 0;

void canQueue(const Payload& payload) {
  if (can_next < 4) {  // still sending the previous sample: nobody acknowledges, or the bus is full
    if (board::micros() - can_since < 20000) return;
    board::canAbort();
    board::canRecover();
  }
  for (int i = 0; i < 4; ++i) {
    can_queue[i].id = static_cast<uint16_t>(settings.can_base + i);
    can_queue[i].len = 8;
    std::memcpy(can_queue[i].data, &payload[static_cast<size_t>(8 * i)], 8);
  }
  can_next = 0;
  can_since = board::micros();
}

void canReceive() {
  board::CanFrame f;
  if (!board::canReceive(f) || f.len < 1) return;
  if (f.data[0] == kCanSetYaw && f.len >= 5) {
    int32_t yaw;
    std::memcpy(&yaw, &f.data[1], 4);
    est.setYaw(static_cast<float>(yaw) * 1e-4f * kDeg);
  } else if (f.data[0] == kCanRecalibrate) {
    est.recalibrate();
  }
}

// Everything that must keep moving while waiting for the next sample.
void background() {
  tud_task();
  board::uartPump();
  if (can_next < 4 && board::canSend(can_queue[can_next])) ++can_next;
  canReceive();
  if (tud_cdc_available()) receive(ports[0], static_cast<int>(tud_cdc_read_char()));
  receive(ports[1], board::uartRead());
}

// ---- sampling ----
int countDataReady(uint32_t us) {
  int n = 0;
  Vec3 g[lsm::kSensors], a[lsm::kSensors];
  bool ok[lsm::kSensors];
  for (uint32_t t = board::micros(); board::micros() - t < us;) {
    background();
    if (!board::imuReady()) continue;
    imus.sample(g, a, ok);  // clears data-ready
    ++n;
  }
  return n;
}

void startImus() {
  board::syncOutput(false);  // INT2 is an output on every sensor until triggered mode is configured
  imu_fault = imus.reset() < lsm::kSensors;
  imus.start(lsm::Mode::kTriggered);
  board::syncOutput(true);
  countDataReady(500000);  // gyro start-up and lock to the reference
  const int n = countDataReady(200000);
  constexpr int kExpected = lsm::kRate / 5;
  synced = n >= kExpected - 4 && n <= kExpected + 4;
  if (synced) return;
  board::syncOutput(false);
  imus.reset();
  imus.start(lsm::Mode::kFreeRunning);
  countDataReady(100000);
}

// Returns the number of sample periods since the previous call (1 unless something stalled).
int waitForSample() {
  // Synced: follow the data-ready pin. Free-running: every sensor has its own clock, so follow the crystal.
  static uint32_t last = board::micros();
  static int silent = 0;
  for (;;) {
    background();
    const uint32_t dt = board::micros() - last;
    if (synced ? board::imuReady() : dt >= kPeriodUs) {
      silent = 0;
      break;
    }
    if (dt > 3 * kPeriodUs) {
      if (++silent == 20) synced = false;  // sensor U10 died; the others go on
      break;
    }
  }
  if (synced) board::delayUs(20);  // let the slowest of the 16 finish
  const uint32_t now = board::micros(), n = (now - last + kPeriodUs / 2) / kPeriodUs;
  last = synced ? now : last + n * kPeriodUs;
  if (n > 1) missed += n - 1;
  return n > 0 ? static_cast<int>(n) : 1;
}

void transmit(uint8_t seq) {
  Sample s;
  s.attitude = est.attitude();
  s.rate = est.rate();
  s.accel = est.accel();
  s.yaw = est.yaw();
  s.seq = seq;
  s.status = static_cast<uint8_t>((est.calibrated() ? kCalibrated : 0) | (est.stationary() ? kStationary : 0) |
                                  (imu_fault ? kSensorError : 0));
  canQueue(pack(s));
  const SerialFrame f = encodeSerial(s);
  for (Port& p : ports)
    if (p.streaming) p.write(f.data(), static_cast<int>(f.size()));
}

}  // namespace

int main() {
  board::bootloaderIfRequested();
  board::ensureBootOptions();
  board::init();
  if (board::button()) board::rebootToBootloader();

  settings = Settings::load();
  est = makeEstimator();
  for (int i = 0; i < lsm::kSensors; ++i) array.mount[i].axis = i < lsm::kSlots ? kTopSide : kBottomSide;
  board::canInit(static_cast<uint16_t>(settings.can_base + kCanCommandOffset));
  const tusb_rhport_init_t usb = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL};
  tusb_init(0, &usb);
  startImus();

  uint32_t second = board::micros(), tick = 0, held = 0;
  uint8_t seq = 0;
  for (;;) {
    const int periods = waitForSample();
    const uint32_t start = board::micros();
    Vec3 g[lsm::kSensors], a[lsm::kSensors], gyro, accel;
    bool ok[lsm::kSensors];
    imus.sample(g, a, ok);
    const bool good = array.combine(g, a, ok, gyro, accel);
    imu_fault = !good || array.count() < lsm::kSensors;
    if (good) {
      est.update(gyro, accel, kDt * static_cast<float>(periods));
      if (est.stationary()) array.learnOffsets(gyro);
      ++rate_count;
    }
    if (++tick % (static_cast<uint32_t>(lsm::kRate) / settings.rate_hz) == 0) transmit(seq++);

    held = board::button() ? held + 1 : 0;
    if (held == 50) est.recalibrate();  // also zeroes the yaw; keep the robot still

    const uint32_t now = board::micros();
    if (now - start > busy_us) busy_us = now - start;
    if (now - second >= 1000000) {
      second += 1000000;
      measured_rate = rate_count;
      rate_count = 0;
    }
    // STAT: blinking while calibrating, then on. ERR: a sensor is missing or rejected, or no sync.
    board::led(est.calibrated() || (tick / 128) % 2, imu_fault || !synced);
  }
}
