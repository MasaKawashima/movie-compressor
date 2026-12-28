// 6-axis attitude estimator (Mahony style). Header-only C++17, no heap, single precision.
// Body frame: x forward, y left, z up. World frame: z up. Units: rad/s, m/s^2, s.
#pragma once
#include <cmath>

namespace rimu {

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg = kPi / 180.0f;
constexpr float kGravity = 9.80665f;

struct Vec3 {
  float x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float norm(Vec3 a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

struct Quat {  // body -> world
  float w = 1, x = 0, y = 0, z = 0;
};
inline Quat operator*(Quat a, Quat b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline Quat normalized(Quat q) {
  const float s = 1.0f / std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  return {q.w * s, q.x * s, q.y * s, q.z * s};
}
inline Quat fromRotationVector(Vec3 r) {
  const float a = norm(r);
  const float k = a < 1e-4f ? 0.5f : std::sin(0.5f * a) / a;
  return {std::cos(0.5f * a), r.x * k, r.y * k, r.z * k};
}
// World +z seen from the body (what a resting accelerometer measures, normalized).
inline Vec3 upInBody(Quat q) {
  return {2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)};
}
inline float rollOf(Quat q) { return std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)); }
inline float pitchOf(Quat q) { return std::asin(std::fmax(-1.0f, std::fmin(1.0f, 2 * (q.w * q.y - q.z * q.x)))); }
inline float yawOf(Quat q) { return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); }
inline float wrapPi(float a) { return a - 2 * kPi * std::round(a / (2 * kPi)); }

struct Config {
  Vec3 gyro_scale{1, 1, 1};           // per-board factor, see README "calibration"
  float kp = 0.5f;                    // tilt correction gain [1/s] (time constant 1/kp)
  float accel_gate = 0.4f;            // tilt correction fades to 0 at this | |a|-g | [m/s^2]
  float window = 0.5f;                // stationary-detection window [s]
  float still_gyro_std = 0.3f * kDeg; // stationary if below both std limits ...
  float still_accel_std = 0.15f;
  float still_rate = 0.2f * kDeg;     // ... and the mean rate is within this of the known bias
  float max_bias = 5.0f * kDeg;       // largest bias accepted at start-up
  int startup_windows = 4;            // consecutive still windows needed at start-up
  float bias_blend = 0.2f;            // weight of each later still window
};

class Estimator {
 public:
  explicit Estimator(Config c = {}) : c_(c) {}

  void update(Vec3 gyro, Vec3 accel, float dt) {
    gyro = {gyro.x * c_.gyro_scale.x, gyro.y * c_.gyro_scale.y, gyro.z * c_.gyro_scale.z};
    stationaryWindow(gyro, accel, dt);
    rate_ = gyro - bias_;
    accel_ = accel;
    if (!calibrated_) return;

    Vec3 w = (rate_ + prev_rate_) * 0.5f;
    prev_rate_ = rate_;
    const float a = norm(accel);
    const float weight = 1.0f - std::fabs(a - kGravity) / c_.accel_gate;
    // The correction is perpendicular to world z, so the accelerometer never disturbs yaw.
    if (weight > 0) w = w + cross(accel * (1.0f / a), upInBody(attitude())) * (c_.kp * weight);

    const float before = yawOf(attitude());
    integrate(fromRotationVector(w * dt));
    const float jump = yawOf(attitude()) - before;
    turns_ += (jump < -kPi) - (jump > kPi);
  }

  // Heading correction from odometry / field features, or zeroing at match start.
  void setYaw(float yaw) {
    const float turn = wrapPi(yaw - yawOf(attitude()));
    setAttitude(normalized(fromRotationVector({0, 0, turn}) * attitude()));
    turns_ = static_cast<int>(std::lround((yaw - yawOf(attitude())) / (2 * kPi)));
  }
  // Restart start-up calibration. The board must be at rest.
  void recalibrate() {
    calibrated_ = false;
    still_count_ = 0;
    startup_sum_g_ = startup_sum_a_ = {};
    resetWindow();
  }

  void setGyroScale(Vec3 scale) { c_.gyro_scale = scale; }

  bool calibrated() const { return calibrated_; }
  bool stationary() const { return stationary_; }
  Quat attitude() const {
    return {static_cast<float>(q_[0]), static_cast<float>(q_[1]), static_cast<float>(q_[2]), static_cast<float>(q_[3])};
  }
  float yaw() const { return yawOf(attitude()) + 2 * kPi * static_cast<float>(turns_); }  // continuous, does not wrap at +-180 deg
  Vec3 rate() const { return rate_; }
  Vec3 accel() const { return accel_; }
  Vec3 bias() const { return bias_; }

 private:
  // The attitude is stored in double: at 1 kHz a 0.001 deg/s rate turns 2e-8 rad per step,
  // which single precision would round away.
  void setAttitude(Quat q) { q_[0] = q.w, q_[1] = q.x, q_[2] = q.y, q_[3] = q.z; }
  void integrate(Quat d) {
    const double w = d.w, x = d.x, y = d.y, z = d.z;
    const double r[4] = {q_[0] * w - q_[1] * x - q_[2] * y - q_[3] * z, q_[0] * x + q_[1] * w + q_[2] * z - q_[3] * y,
                         q_[0] * y - q_[1] * z + q_[2] * w + q_[3] * x, q_[0] * z + q_[1] * y - q_[2] * x + q_[3] * w};
    const double k = 1.5 - 0.5 * (r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3]);  // 1/sqrt near 1
    for (int i = 0; i < 4; ++i) q_[i] = r[i] * k;
  }

  static float variance(Vec3 sum_sq, Vec3 mean, float n) {
    return sum_sq.x / n - mean.x * mean.x + sum_sq.y / n - mean.y * mean.y + sum_sq.z / n - mean.z * mean.z;
  }
  static Vec3 squared(Vec3 v) { return {v.x * v.x, v.y * v.y, v.z * v.z}; }

  void resetWindow() {
    sg_ = sgg_ = sa_ = saa_ = {};
    n_ = 0;
    t_ = 0;
  }

  void stationaryWindow(Vec3 g, Vec3 a, float dt) {
    if (n_ == 0) a0_ = a;  // offset keeps the float variance well conditioned
    const Vec3 da = a - a0_;
    sg_ = sg_ + g;
    sgg_ = sgg_ + squared(g);
    sa_ = sa_ + da;
    saa_ = saa_ + squared(da);
    ++n_;
    t_ += dt;
    if (t_ < c_.window) return;

    const float n = static_cast<float>(n_);
    const Vec3 mg = sg_ * (1 / n), mda = sa_ * (1 / n);
    const float limit = calibrated_ ? c_.still_rate : c_.max_bias;
    stationary_ = variance(sgg_, mg, n) < 3 * c_.still_gyro_std * c_.still_gyro_std &&
                  variance(saa_, mda, n) < 3 * c_.still_accel_std * c_.still_accel_std &&
                  norm(mg - (calibrated_ ? bias_ : Vec3{})) < limit;
    if (calibrated_) {
      if (stationary_) bias_ = bias_ + (mg - bias_) * c_.bias_blend;
    } else if (stationary_) {
      startup_sum_g_ = startup_sum_g_ + mg;
      startup_sum_a_ = startup_sum_a_ + a0_ + mda;
      if (++still_count_ >= c_.startup_windows) finishStartup();
    } else {
      still_count_ = 0;
      startup_sum_g_ = startup_sum_a_ = {};
    }
    resetWindow();
  }

  void finishStartup() {
    bias_ = startup_sum_g_ * (1.0f / still_count_);
    const Vec3 u = startup_sum_a_;
    const float roll = std::atan2(u.y, u.z), pitch = std::atan2(-u.x, std::sqrt(u.y * u.y + u.z * u.z));
    setAttitude(normalized(fromRotationVector({0, pitch, 0}) * fromRotationVector({roll, 0, 0})));
    turns_ = 0;
    prev_rate_ = {};
    calibrated_ = true;
  }

  Config c_;
  double q_[4] = {1, 0, 0, 0};
  Vec3 bias_, rate_, prev_rate_, accel_;
  int turns_ = 0;
  bool calibrated_ = false, stationary_ = false;
  Vec3 sg_, sgg_, sa_, saa_, a0_, startup_sum_g_, startup_sum_a_;
  int n_ = 0, still_count_ = 0;
  float t_ = 0;
};

}  // namespace rimu
