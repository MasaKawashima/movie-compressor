// Combines N synchronously sampled 6-axis IMUs into one virtual IMU.
#pragma once
#include "estimator.hpp"

namespace rimu {

struct Mount {       // sensor -> board axes (diagonal: 0 or 180 deg rotations) times per-sensor gyro scale
  Vec3 axis{1, 1, 1};
  Vec3 gyro_scale{1, 1, 1};
};
constexpr Vec3 kTopSide{1, 1, 1};
constexpr Vec3 kBottomSide{1, -1, -1};  // flipped about x: z drift common to all chips cancels in the mean

template <int N>
class ImuArray {
 public:
  Mount mount[N];
  float gyro_limit = 3 * kDeg, gyro_limit_rel = 0.02f;  // allowed distance from the median
  float gyro_limit_raw = 10 * kDeg;                     // same, until the individual offsets are known
  float accel_limit = 5.0f, accel_limit_rel = 0.1f;

  // Raw sensor-frame data in; ok[i] = false for a failed SPI read. False if fewer than half agree.
  bool combine(const Vec3 (&g)[N], const Vec3 (&a)[N], const bool (&ok)[N], Vec3& gyro, Vec3& accel) {
    int n = 0;
    float axis[6][N];
    for (int i = 0; i < N; ++i) {
      const Mount& m = mount[i];
      g_[i] = mul(mul(g[i], m.axis), m.gyro_scale) - offset_[i];
      a_[i] = mul(a[i], m.axis);
      used_[i] = ok[i];
      if (!ok[i]) continue;
      const float v[6] = {g_[i].x, g_[i].y, g_[i].z, a_[i].x, a_[i].y, a_[i].z};
      for (int k = 0; k < 6; ++k) insert(axis[k], n, v[k]);
      ++n;
    }
    if (2 * n < N) return false;
    const Vec3 mg{axis[0][n / 2], axis[1][n / 2], axis[2][n / 2]}, ma{axis[3][n / 2], axis[4][n / 2], axis[5][n / 2]};
    const float lg = (learned_ < kLearnSamples ? gyro_limit_raw : gyro_limit) + gyro_limit_rel * norm(mg), la = accel_limit + accel_limit_rel * norm(ma);
    gyro = accel = {};
    count_ = 0;
    for (int i = 0; i < N; ++i) {
      used_[i] = used_[i] && norm(g_[i] - mg) < lg && norm(a_[i] - ma) < la;
      if (!used_[i]) continue;
      gyro = gyro + g_[i];
      accel = accel + a_[i];
      ++count_;
    }
    if (2 * count_ < N) return false;
    gyro = gyro * (1.0f / static_cast<float>(count_));
    accel = accel * (1.0f / static_cast<float>(count_));
    return true;
  }

  // Call after combine() while the board is at rest: learns each sensor's offset from the mean,
  // so losing a sensor later does not step the combined bias.
  void learnOffsets(Vec3 gyro, float blend = 0.002f) {
    if (learned_ < kLearnSamples) ++learned_;
    for (int i = 0; i < N; ++i)
      if (used_[i]) offset_[i] = offset_[i] + (g_[i] - gyro) * blend;
  }

  int count() const { return count_; }
  bool used(int i) const { return used_[i]; }

 private:
  static Vec3 mul(Vec3 a, Vec3 b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
  static void insert(float* sorted, int n, float v) {
    for (; n > 0 && sorted[n - 1] > v; --n) sorted[n] = sorted[n - 1];
    sorted[n] = v;
  }
  static constexpr int kLearnSamples = 1500;  // 3 time constants of the default blend
  int learned_ = 0;
  Vec3 offset_[N], g_[N], a_[N];
  bool used_[N] = {};
  int count_ = 0;
};

}  // namespace rimu
