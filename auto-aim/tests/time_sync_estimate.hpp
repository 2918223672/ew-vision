#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace time_sync
{
struct Sample
{
  double ms;
  double angle;  // rad
};

struct Result
{
  std::string error;
  std::vector<int> offsets_ms;
  double median_ms = 0;
};

// 固定参照物，主要绕俯仰轴运动。正偏差表示同一动作在相机侧较晚到达。
// 在每个候选偏差 d 上比较 camera(t) 和 imu(t - d)，不预先施加主程序的 1ms。
inline Result estimate(const std::vector<Sample> & camera, const std::vector<Sample> & imu)
{
  constexpr int radius = 100;      // ms
  constexpr double window = 5000;  // ms
  constexpr double max_gap = 50;   // ms，禁止跨过 IMU 断流插值
  Result result;
  if (camera.size() < 90 || imu.size() < 2) {
    result.error = "有效画面或 IMU 样本不足";
    return result;
  }

  // 每个窗口独立计算归一化互相关，允许两个坐标系的俯仰正方向相反。
  struct Moments
  {
    double x = 0, y = 0, xx = 0, yy = 0, xy = 0;
    void add(double a, double b)
    {
      x += a;
      y += b;
      xx += a * a;
      yy += b * b;
      xy += a * b;
    }
    double correlation(double n) const
    {
      const double vx = xx - x * x / n, vy = yy - y * y / n;
      // 角度标准差至少约 0.29°，避免用静止时的噪声估计延迟。
      if (vx < n * 0.005 * 0.005 || vy < n * 0.005 * 0.005) return 0;
      return (xy - x * y / n) / std::sqrt(vx * vy);
    }
  };

  auto frame = camera.begin();
  int direction = 0;
  int windows = 0;
  for (double start = camera.front().ms; start + 2500 <= camera.back().ms; start += window) {
    ++windows;
    std::array<Moments, 2 * radius + 1> stats{};
    int n = 0;
    for (; frame != camera.end() && frame->ms < start + window; ++frame) {
      // 所有候选值使用相同的帧，边缘和断流附近的帧整帧排除。
      const auto first = std::upper_bound(
        imu.begin(), imu.end(), frame->ms - radius,
        [](double t, const Sample & s) { return t < s.ms; });
      if (first == imu.begin() || frame->ms + radius > imu.back().ms) continue;
      auto right = first;
      std::array<double, 2 * radius + 1> angles;
      bool valid = true;
      for (int d = radius; d >= -radius; --d) {
        const double t = frame->ms - d;
        while (right->ms < t) ++right;
        const auto & left = *(right - 1);
        const double dt = right->ms - left.ms;
        if (dt <= 0 || dt > max_gap) {
          valid = false;
          break;
        }
        angles[d + radius] = left.angle + (right->angle - left.angle) * (t - left.ms) / dt;
      }
      if (!valid) continue;
      for (size_t i = 0; i < stats.size(); ++i) stats[i].add(frame->angle, angles[i]);
      ++n;
    }
    if (n < 30) continue;
    std::array<double, 2 * radius + 1> score{};
    for (size_t i = 0; i < stats.size(); ++i) score[i] = stats[i].correlation(n);
    const auto best = std::max_element(
      score.begin(), score.end(), [](double a, double b) { return std::abs(a) < std::abs(b); });
    const int peak = static_cast<int>(best - score.begin());
    if (std::abs(*best) < 0.9 || peak == 0 || peak == 2 * radius) continue;
    // 近似匀速、重复周期太短或峰值不唯一时不能分辨时差。
    double alternative = 0;
    for (int i = 0; i <= 2 * radius; ++i)
      if (std::abs(i - peak) >= 30) alternative = std::max(alternative, std::abs(score[i]));
    if (std::abs(*best) - alternative < 0.001) continue;
    direction += *best > 0 ? 1 : -1;
    result.offsets_ms.push_back(peak - radius);
  }

  auto sorted = result.offsets_ms;
  const int count = static_cast<int>(sorted.size());
  if (count < 3 || 2 * count < windows) {
    result.error = "有效运动分段不足，请保持单块固定板可见，变速上下摆动约 30 秒";
  } else {
    std::sort(sorted.begin(), sorted.end());
    if (std::abs(direction) != count || sorted.back() - sorted.front() > 15) {
      result.error = "各段方向或偏差不一致，无法确定稳定时差";
    } else {
      result.median_ms = (sorted[count / 2] + sorted[(count - 1) / 2]) / 2.0;
    }
  }
  return result;
}
}  // namespace time_sync
