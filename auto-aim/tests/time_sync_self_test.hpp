#pragma once

#include <iostream>
#include <stdexcept>

#include "time_sync_estimate.hpp"

namespace time_sync
{
inline int self_test()
{
  // 模拟两种采样频率、相机漏检、符号相反、接收抖动和非整周期运动。
  auto motion = [](double ms) {
    return 0.05 * std::sin(0.006 * ms) + 0.02 * std::sin(0.00953 * ms);
  };
  std::vector<Sample> imu;
  for (int t = 0; t < 30500; t += 10) imu.push_back({t + std::sin(t * 0.12), motion(t)});
  for (const int lag : {-24, 0, 18, 140}) {
    std::vector<Sample> frames;
    for (int t = 100; t < 30100; t += 39)
      if (t % 7 != 0)
        frames.push_back(
          {t + std::sin(t * 0.018), 0.2 - 1.1 * motion(t - lag) + 0.0004 * std::sin(t)});
    const auto r = time_sync::estimate(frames, imu);
    if (lag == 140 ? r.error.empty() : !r.error.empty() || std::abs(r.median_ms - lag) > 2)
      throw std::runtime_error("模拟时差测试失败，输入 " + std::to_string(lag) + " ms");
    std::cout << "模拟 " << lag << " ms -> "
              << (r.error.empty() ? std::to_string(r.median_ms) + " ms" : "拒绝") << '\n';
  }
  std::vector<Sample> stationary(imu);
  for (auto & s : stationary) s.angle = 0.05;
  if (
    time_sync::estimate(stationary, stationary).error.empty() ||
    time_sync::estimate({}, imu).error.empty() || time_sync::estimate(imu, {}).error.empty())
    throw std::runtime_error("无效数据检查失败");
  std::cout << "静止、无检测、无 IMU 检查通过\n";
  return 0;
}
}  // namespace time_sync
