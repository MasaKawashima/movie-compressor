// Host tests: 16 simulated LSM6DSV16X (datasheet noise / offset / drift) driving the estimator, plus wire format.
#include <cstdio>
#include <functional>
#include <random>

#include "rimu/array.hpp"
#include "rimu/estimator.hpp"
#include "rimu/protocol.hpp"

using namespace rimu;

static int failures = 0;
static void check(bool ok, const char* what, double value, double limit) {
  std::printf("%s  %-52s %9.3f (limit %g)\n", ok ? "PASS" : "FAIL", what, value, limit);
  if (!ok) ++failures;
}
static void below(const char* what, double value, double limit) { check(value < limit, what, value, limit); }

struct Motion {  // truth at time t
  double roll = 0, pitch = 0, yaw = 0;  // rad
  double ax = 0, ay = 0, az = 0;        // body-frame linear acceleration, m/s^2
};
struct Result {
  double density = 0;               // combined z-gyro white noise, mdps/sqrt(Hz), measured over 2-5 s
  double yaw_err = 1e9, tilt_max = 1e9;  // deg; yaw error at the end; stays huge if never calibrated
  int used = 0;
  double true_bias_z = 0;           // deg/s, board axes
  Estimator est;
};
struct Sim {
  double seconds = 60;
  double warm_up = 0;         // temperature rise over the run, K
  double dead_at = 1e9;       // sensors 3 and 12 start returning garbage / failing at this time
  double scale_error = 0;     // actual gyro sensitivity error
  double vib_accel = 0;       // m/s^2 rms, white, while driving (t > 5 s)
  Config config;
  std::function<Motion(double)> motion = [](double) { return Motion{}; };
  unsigned seed = 1;

  Result run() const {
    constexpr int N = 16;
    constexpr double fs = 960, dt = 1 / fs, h = 1e-5;
    std::mt19937 rng(seed);
    std::normal_distribution<double> n(0, 1);
    const double bw = std::sqrt(fs / 2);
    const double ng = 0.0028 * kDeg * bw, na = 60e-6 * kGravity * bw;
    // zero-rate offset +-1 deg/s; drift 0.006 deg/s/K, half common to all chips (sensor frame), half individual
    double b0[N][3], tc[N][3];
    for (int i = 0; i < N; ++i)
      for (int k = 0; k < 3; ++k) b0[i][k] = n(rng) * kDeg, tc[i][k] = (0.003 + 0.003 * n(rng)) * kDeg;
    ImuArray<N> array;
    for (int i = 0; i < N; ++i) array.mount[i].axis = i < N / 2 ? kTopSide : kBottomSide;
    Result r{.est = Estimator(config)};
    double tilt = 0, sum = 0, sq = 0;
    int count = 0;
    for (int i = 0; i < N; ++i) r.true_bias_z += b0[i][2] / kDeg / N * array.mount[i].axis.z;
    const int steps = static_cast<int>(seconds * fs);
    for (int i = 1; i <= steps; ++i) {
      const double t = i * dt;
      const Motion m = motion(t), p = motion(t - h), q = motion(t + h);
      const double dr = (q.roll - p.roll) / (2 * h), dp = (q.pitch - p.pitch) / (2 * h), dy = (q.yaw - p.yaw) / (2 * h);
      const double sr = std::sin(m.roll), cr = std::cos(m.roll), sp = std::sin(m.pitch), cp = std::cos(m.pitch);
      const double w[3] = {dr - dy * sp, dp * cr + dy * sr * cp, -dp * sr + dy * cr * cp};
      const double f[3] = {-sp * kGravity + m.ax, sr * cp * kGravity + m.ay, cr * cp * kGravity + m.az};
      double vib[3];
      for (double& v : vib) v = t > 5 ? vib_accel * n(rng) : 0;
      Vec3 g[N], a[N], gyro, accel;
      bool ok[N];
      for (int j = 0; j < N; ++j) {
        const Vec3 ax = array.mount[j].axis;
        const double sign[3] = {ax.x, ax.y, ax.z};
        float gg[3], aa[3];
        for (int k = 0; k < 3; ++k) {
          gg[k] = static_cast<float>(sign[k] * w[k] * (1 + scale_error) + b0[j][k] + tc[j][k] * warm_up * t / seconds + ng * n(rng));
          aa[k] = static_cast<float>(sign[k] * (f[k] + vib[k]) + na * n(rng));
        }
        g[j] = {gg[0], gg[1], gg[2]};
        a[j] = {aa[0], aa[1], aa[2]};
        ok[j] = !(j == 12 && t > dead_at);
        if (j == 3 && t > dead_at) g[j] = {-35, -35, -35};
      }
      if (!array.combine(g, a, ok, gyro, accel)) continue;
      r.est.update(gyro, accel, static_cast<float>(dt));
      if (r.est.stationary()) array.learnOffsets(gyro);
      if (t > 2 && t < 5) sum += gyro.z, sq += double(gyro.z) * gyro.z, ++count;
      if (!r.est.calibrated()) continue;
      const Vec3 u = upInBody(r.est.attitude());
      const double c = -sp * u.x + sr * cp * u.y + cr * cp * u.z;
      tilt = std::fmax(tilt, std::acos(std::fmin(1.0, c)) / kDeg);
      r.tilt_max = tilt;
      r.yaw_err = std::fabs(r.est.yaw() - m.yaw) / kDeg;
    }
    r.density = std::sqrt(sq / count - sum / count * sum / count) / kDeg / bw * 1000;
    r.used = array.count();
    return r;
  }
};

// Drives after 5 s: spins at up to 360 deg/s, 3 m/s^2 accelerations, 1.5 deg chassis rocking, 10 g launch shocks.
static Motion match(double t) {
  Motion m;
  if (t < 5) return m;
  const double s = t - 5, ramp = std::fmin(1.0, s);
  m.yaw = ramp * 2 * kPi * (1 - std::cos(s));
  m.roll = ramp * 1.5 * kDeg * std::sin(2.1 * s);
  m.pitch = ramp * 1.5 * kDeg * std::sin(3.3 * s);
  m.ax = ramp * 3 * std::sin(1.7 * s);
  m.ay = ramp * 3 * std::sin(2.3 * s);
  if (std::fmod(s, 2.0) < 0.003) m.ax -= 98;
  return m;
}

int main() {
  double worst = 0, tilt = 0;
  below("16-sensor gyro noise [mdps/sqrt(Hz)]", Sim{.seconds = 5}.run().density, 1.0);
  for (unsigned s = 1; s <= 3; ++s) {
    const Result r = Sim{.seconds = 180, .warm_up = 15, .seed = s}.run();
    worst = std::fmax(worst, r.yaw_err), tilt = std::fmax(tilt, r.tilt_max);
  }
  below("rest 180 s, warming 15 K: yaw [deg]", worst, 0.2);
  below("  tilt [deg]", tilt, 0.5);

  worst = tilt = 0;
  for (unsigned s = 1; s <= 3; ++s) {
    const Result r = Sim{.seconds = 185, .warm_up = 5, .vib_accel = 5, .motion = match, .seed = s}.run();
    worst = std::fmax(worst, r.yaw_err), tilt = std::fmax(tilt, r.tilt_max);
  }
  below("match 180 s, warming 5 K, perfect scale: yaw [deg]", worst, 3.0);
  below("  tilt [deg]", tilt, 3.0);

  const Result broken = Sim{.seconds = 65, .dead_at = 20, .vib_accel = 5, .motion = match}.run();
  below("2 of 16 sensors fail while driving: yaw [deg]", broken.yaw_err, 1.0);
  check(broken.used == 14, "  sensors in use", broken.used, 14);

  // Ten turns one way: an uncorrected 0.3 % scale error must show up, and gyro_scale must remove it.
  auto turns = [](double t) {
    Motion m;
    const double s = std::fmin(std::fmax(t - 5, 0.0), 20.0);
    m.yaw = 20 * kPi * (s / 20 - std::sin(2 * kPi * s / 20) / (2 * kPi));
    return m;
  };
  Sim scale{.seconds = 27, .scale_error = 0.003, .motion = turns};
  const double raw = scale.run().yaw_err;
  check(std::fabs(raw - 10.8) < 2, "10 turns, 0.3 % scale error, uncorrected: yaw [deg]", raw, 10.8);
  scale.config.gyro_scale = {1 / 1.003f, 1 / 1.003f, 1 / 1.003f};
  below("  with gyro_scale set", scale.run().yaw_err, 1.0);

  // Powered on while moving: must wait instead of learning a wrong bias.
  auto shaken = [](double t) {
    Motion m;
    if (t < 6) m.yaw = 0.5 * std::sin(3 * t);
    else m.yaw = 0.5 * std::sin(18.0);
    return m;
  };
  check(!Sim{.seconds = 5.9, .motion = shaken}.run().est.calibrated(), "moving at power-on: not calibrated", 0, 0);
  const Result late = Sim{.seconds = 10, .motion = shaken}.run();
  check(late.est.calibrated(), "  calibrates once still", 0, 0);
  below("  bias error [deg/s]", std::fabs(late.est.bias().z / kDeg - late.true_bias_z), 0.05);

  // Hundreds of turns must not cost resolution: 0.01 deg/s for 60 s is 0.6 deg.
  Estimator slow;
  for (int i = 0; i < 3000; ++i) slow.update({}, {0, 0, kGravity}, 0.001f);
  slow.setYaw(300 * 2 * kPi);
  for (int i = 0; i < 60000; ++i) slow.update({0, 0, 0.01f * kDeg}, {0, i % 2 ? 1.0f : -1.0f, kGravity}, 0.001f);
  below("0.01 deg/s resolved after 300 turns: error [deg]", std::fabs((slow.yaw() - 600 * kPi) / kDeg - 0.6), 0.02);

  Estimator e = Sim{.seconds = 5}.run().est;
  e.setYaw(3.0f);
  below("setYaw [rad]", std::fabs(yawOf(e.attitude()) - 3.0) + std::fabs(e.yaw() - 3.0), 1e-4);

  Sample s;
  s.attitude = normalized({0.5f, -0.1f, 0.7f, 0.2f});
  s.rate = {1, -2, 30};
  s.accel = {0, -200, 9.8f};
  s.yaw = -100;
  s.status = kCalibrated;
  SerialDecoder dec;
  int good = 0;
  dec.push(0x55), dec.push(0);  // joined mid-frame
  double err = 0;
  for (int i = 0; i < 256; ++i) {
    s.seq = static_cast<uint8_t>(i);
    for (uint8_t b : encodeSerial(s))
      if (dec.push(b)) {
        ++good;
        const Sample& d = dec.sample;
        err = std::fmax(err, std::fabs(d.attitude.y - s.attitude.y) + std::fabs(d.rate.z - s.rate.z) +
                                 std::fabs(d.accel.y - s.accel.y) + std::fabs(d.yaw - s.yaw) + std::abs(d.seq - s.seq));
      }
  }
  check(good == 256 && dec.errors == 1, "serial frames decoded", good, 256);
  below("  round-trip error", err, 0.01);
  int accepted = 0;
  const SerialFrame f = encodeSerial(s);
  for (size_t i = 0; i + 1 < f.size(); ++i)
    for (int bit = 0; bit < 8; ++bit) {
      SerialFrame bad = f;
      bad[i] = static_cast<uint8_t>(bad[i] ^ (1 << bit));
      for (uint8_t b : bad) accepted += dec.push(b);
      dec.push(0);
    }
  check(accepted == 0, "corrupted frames accepted", accepted, 0);

  std::printf("%d failure(s)\n", failures);
  return failures != 0;
}
