#pragma once

#include <opencv2/core/cvdef.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include "io/command.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace auto_aim
{
// 只供实机 tracking_test 使用。限幅沿用原有角度单位、默认值和机械俯仰符号。
class TrackingGuard
{
  using Time = std::chrono::steady_clock::time_point;

public:
  explicit TrackingGuard(const YAML::Node & yaml)
  {
    const auto config = yaml["tracking_test"];
    if (!config) return;
    if (!config.IsMap()) throw std::invalid_argument("tracking_test must be a mapping");
    enabled_ = tools::read<bool>(config, "enabled", false);
    max_gap_ = tools::read<double>(yaml, "max_frame_gap", 0.1);
    const auto angle = [&](const char * key, double fallback) {
      return tools::read<double>(config, key, fallback) * (CV_PI / 180.0);
    };
    pitch_min_ = angle("pitch_min_deg", -20);
    pitch_max_ = angle("pitch_max_deg", 15);
    acquire_yaw_ = angle("max_acquire_yaw_error_deg", 30);
    yaw_rate_ = angle("max_yaw_rate_deg_s", 60);
    pitch_rate_ = angle("max_pitch_rate_deg_s", 30);
    if (max_gap_ <= 0 || pitch_min_ > pitch_max_ || acquire_yaw_ < 0 || yaw_rate_ < 0 || pitch_rate_ < 0)
      throw std::invalid_argument("Invalid tracking_test pitch or rate limits");
  }

  bool enabled() const { return enabled_; }
  void reset() { last_ = {}; }

  // 直接修改待发送的副本，返回值只作诊断。硬保护清空指令，软限速保留控制。
  const char * apply(
    io::Command & command, double gimbal_yaw, double gimbal_pitch, Time timestamp, Time track_start)
  {
    const auto hold = [&](const char * reason) {
      command = {};
      reset();
      return reason;
    };
    if (!command.control) return hold(nullptr);
    if (!std::isfinite(command.yaw) || !std::isfinite(command.pitch) ||
        !std::isfinite(gimbal_yaw) || !std::isfinite(gimbal_pitch)) return hold("nonfinite");
    if (!enabled_) return nullptr;
    if (-command.pitch < pitch_min_ || -command.pitch > pitch_max_) return hold("pitch_limit");

    const bool acquire = !last_.control || track_start != track_start_;
    const double dt = acquire ? 0.0 : tools::delta_time(timestamp, last_timestamp_);
    if (!acquire && dt <= 0) return hold("nonpositive_dt");
    if (dt > max_gap_) return hold("frame_gap");
    // 首帧只对齐反馈，不透支丢失期间的时间。后续跟着最新目标走，不排队旧指令。
    const double yaw = acquire ? gimbal_yaw : last_.yaw;
    const double pitch = acquire ? gimbal_pitch : last_.pitch;
    const double dy = std::remainder(command.yaw - yaw, 2 * CV_PI);
    const double dp = command.pitch - pitch;
    if (!std::isfinite(dy) || !std::isfinite(dp)) return hold("nonfinite");
    if (acquire && std::abs(dy) > acquire_yaw_) return hold("acquire_yaw");
    const double sy = yaw_rate_ * dt, sp = pitch_rate_ * dt;
    // 相减的舍入误差不能把恰好到达目标的帧标成仍在限速。
    constexpr double epsilon = 1e-12;
    command.yaw_limited = std::abs(dy) > sy + epsilon;
    command.pitch_limited = std::abs(dp) > sp + epsilon;
    if (command.yaw_limited) command.yaw = yaw + std::clamp(dy, -sy, sy);
    command.yaw = std::remainder(command.yaw, 2 * CV_PI);
    if (command.pitch_limited) command.pitch = pitch + std::clamp(dp, -sp, sp);
    if (-command.pitch < pitch_min_ || -command.pitch > pitch_max_) return hold("pitch_limit");
    if (command.limited()) {
      command.shoot = false;
      command.yaw_vel = command.pitch_vel = 0.0;
    }
    last_ = command;
    last_timestamp_ = timestamp;
    track_start_ = track_start;
    if (command.limited()) return "rate_limited";
    return nullptr;
  }

private:
  bool enabled_ = false;
  double pitch_min_ = 0, pitch_max_ = 0, acquire_yaw_ = 0, yaw_rate_ = 0, pitch_rate_ = 0;
  io::Command last_{};
  Time last_timestamp_{}, track_start_{};
  double max_gap_ = 0.1;
};
}  // namespace auto_aim
