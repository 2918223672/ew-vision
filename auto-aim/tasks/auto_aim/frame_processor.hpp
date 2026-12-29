#pragma once

#include <chrono>
#include <functional>

#include "aimer.hpp"
#include "shooter.hpp"
#include "tracker.hpp"
#include "yolo.hpp"

namespace auto_aim
{
struct FrameTimings
{
  double detection_ms = 0, tracking_ms = 0, aim_ms = 0, shoot_ms = 0;
};

struct FrameResult
{
  std::list<Armor> armors;
  const Target * target = nullptr;  // 借用当前轨迹，有效期到下一次 observe 或 reset。
  io::Command raw_command{}, command{};
  FrameTimings timings;
  const char * shoot_reason = "not_evaluated";
};

// 两阶段之间由入口刷新仿真状态或获取实机反馈，保留各自的时钟和安全策略。
class FrameProcessor
{
public:
  explicit FrameProcessor(const YAML::Node & yaml, bool debug = false)
  : solver(yaml), tracker(yaml, solver), aimer(yaml), shooter_(yaml), detector_(yaml, debug)
  {
  }
  FrameProcessor(const FrameProcessor &) = delete;
  FrameProcessor & operator=(const FrameProcessor &) = delete;

  void reset()
  {
    tracker.reset();
    aimer.reset();
    shooter_.reset();
  }

  FrameResult observe(
    const cv::Mat & image, std::chrono::steady_clock::time_point timestamp,
    const Eigen::Quaterniond & orientation, int frame_count = -1)
  {
    solver.set_R_gimbal2world(orientation);
    FrameResult result;
    const auto start = Clock::now();
    result.armors = detector_.detect(image, frame_count);
    const auto detected = Clock::now();
    result.target = tracker.track(result.armors, timestamp);
    result.timings.detection_ms = milliseconds(detected - start);
    result.timings.tracking_ms = milliseconds(Clock::now() - detected);
    return result;
  }

  void decide(
    FrameResult & frame, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    const Eigen::Vector3d & gimbal, bool to_now,
    const std::function<void(io::Command &)> & guard = {})
  {
    const auto start = Clock::now();
    frame.raw_command =
      aimer.aim(frame.target, timestamp, bullet_speed, solver.R_gimbal2world(), to_now);
    frame.timings.aim_ms = milliseconds(Clock::now() - start);
    frame.command = frame.raw_command;
    if (guard) guard(frame.command);
    const auto checked = Clock::now();
    frame.command.shoot =
      shooter_.shoot(frame.command, aimer, frame.target, gimbal, &frame.shoot_reason);
    frame.timings.shoot_ms = milliseconds(Clock::now() - checked);
  }

  Solver solver;
  Tracker tracker;
  Aimer aimer;

private:
  using Clock = std::chrono::steady_clock;
  static double milliseconds(Clock::duration dt)
  {
    return std::chrono::duration<double, std::milli>(dt).count();
  }
  Shooter shooter_;
  YOLO detector_;
};
}  // namespace auto_aim
