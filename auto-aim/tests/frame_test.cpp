#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "io/camera.hpp"
#include "src/tracking_guard.hpp"
#include "tasks/auto_aim/frame_processor.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace
{
using Clock = std::chrono::steady_clock;

void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

struct FakeCamera final : io::CameraBase
{
  tools::ThreadSafeQueue<int, true> frames{1};
  void read(cv::Mat &, Clock::time_point &) override { throw std::runtime_error("Blocking read"); }
  bool read_for(
    cv::Mat & img, Clock::time_point & stamp, std::chrono::milliseconds timeout,
    io::CameraMetadata * metadata) override
  {
    int frame;
    std::size_t overwrites;
    if (!frames.pop_for(frame, timeout, &overwrites)) return false;
    img = cv::Mat(1, 1, CV_8U, cv::Scalar(frame));
    stamp = Clock::time_point{} + std::chrono::milliseconds(frame);
    if (metadata) {
      metadata->frame_number = frame;
      metadata->overwrites = overwrites;
    }
    return true;
  }
};

void check_camera()
{
  auto backend = std::make_unique<FakeCamera>();
  auto & queue = backend->frames;
  io::Camera camera(std::move(backend));
  cv::Mat img;
  Clock::time_point stamp{};
  io::CameraMetadata metadata;
  for (int i = 1; i <= 3; ++i) queue.push(i);
  check(
    camera.read_for(img, stamp, 0ms, &metadata) && img.at<unsigned char>(0) == 3 &&
      metadata.frame_number == 3 && metadata.overwrites == 2 && stamp.time_since_epoch() == 3ms,
    "Camera must return the latest frame and its own timestamp");
  const auto start = Clock::now();
  check(
    !camera.read_for(img, stamp, 10ms, &metadata) && Clock::now() - start >= 8ms &&
      stamp.time_since_epoch() == 3ms && metadata.overwrites == 2 && metadata.frame_number == 3,
    "Empty queue did not time out correctly");
  std::thread producer([&] {
    std::this_thread::sleep_for(5ms);
    queue.push(4);
  });
  const bool received = camera.read_for(img, stamp, 1s);
  producer.join();
  check(received && stamp.time_since_epoch() == 4ms, "Queue did not recover from timeout");
  int full = 0;
  tools::ThreadSafeQueue<int> fifo(1, [&] { ++full; });
  fifo.push(1);
  fifo.push(2);
  int value = 0;
  std::size_t dropped = 0;
  check(
    fifo.pop_for(value, 0ms, &dropped) && value == 1 && full == 1 && dropped == 1,
    "Default queue policy changed");
  dropped = 42;
  check(
    !fifo.pop_for(value, 0ms, &dropped) && dropped == 42 && value == 1,
    "Timeout must leave queue outputs untouched");
}

void check_guard()
{
  auto_aim::TrackingGuard guard(YAML::Load(R"(
tracking_test:
  enabled: true
  pitch_min_deg: -14
  pitch_max_deg: 30
  max_acquire_yaw_error_deg: 30
  max_yaw_rate_deg_s: 40
  max_pitch_rate_deg_s: 40
)"));
  const auto start = Clock::now();
  constexpr double rad = CV_PI / 180.0;
  io::Command out{};
  const auto apply = [&](double yaw, double pitch, int ms, double gy = 0, double gp = 0, int id = 0) {
    out = {true, true, yaw * rad, pitch * rad};
    const auto * value = guard.apply(out, gy * rad, gp * rad,
                                    start + std::chrono::milliseconds(ms),
                                    start + std::chrono::milliseconds(id));
    return std::string(value ? value : "");
  };
  const auto at = [&](double yaw, double pitch) {
    return out.control && std::abs(out.yaw / rad - yaw) < 1e-6 &&
           std::abs(out.pitch / rad - pitch) < 1e-6;
  };
  check(
    apply(0, -31, 0) == "pitch_limit" && apply(0, 15, 0) == "pitch_limit" && !out.control,
    "Mechanical pitch sign changed");
  check(
    apply(std::numeric_limits<double>::quiet_NaN(), 0, 0) == "nonfinite" &&
      apply(0, 0, 0, 0, INFINITY) == "nonfinite" && !out.control && !out.shoot,
    "Non-finite angle accepted");
  check(apply(31, 0, 0) == "acquire_yaw" && !out.control, "Missing acquisition gate");
  check(apply(0, -30, 0, 0, -30).empty(), "Configured maximum pitch must be accepted");
  check(apply(0, -30, 0) == "nonpositive_dt" && !out.control, "Nonpositive dt accepted");
  check(apply(12, 4, 40, 1, 2) == "rate_limited" && at(1, 2) && !out.shoot,
        "First frame did not align to feedback");
  check(apply(12, 3, 90) == "rate_limited" && at(3, 3) && out.yaw_limited &&
          !out.pitch_limited && !out.shoot, "Yaw slew blocked independent pitch");
  check(apply(2, 9, 115) == "rate_limited" && at(2, 4) && out.pitch_limited &&
          !out.yaw_limited && !out.shoot, "Pitch slew blocked independent yaw");
  check(apply(-10, -8, 165) == "rate_limited" && at(0, 2) && out.yaw_limited &&
          out.pitch_limited && !out.shoot, "Slew ignored new target or previous output");
  check(apply(0, 1, 205).empty() && at(0, 1) && !out.limited(), "Slew did not settle");
  check(apply(9, 3, 245, 8, 2, 1) == "rate_limited" && at(8, 2), "Rebuilt track reused old angles");
  check(apply(10, 2, 346, 8, 2, 1) == "frame_gap" && !out.control, "Long gap accepted");
  check(apply(-179, 0, 386, 179) == "rate_limited" && at(179, 0), "Wrap rejected at acquisition");
  check(apply(-179, 0, 411) == "rate_limited" && at(180, 0), "Wrong slew direction across pi");
  check(apply(-179, 0, 451).empty() && at(-179, 0), "Failed to settle across pi");
  out = {};
  guard.apply(out, 0, 0, start + 491ms, start);
  check(apply(10, 5, 531, 7, 4) == "rate_limited" && at(7, 4), "Hold retained a stale reference");
  guard.reset();
  check(apply(20, 14, 571, 20, 14).empty(), "Reacquisition retained a stale rate reference");
  auto_aim::TrackingGuard disabled(YAML::Load("{}"));
  out = {true, false, 2, 1};
  check(
    !disabled.enabled() && !disabled.apply(out, 0, 0, start, start) && out.yaw == 2 && out.pitch == 1,
    "Absent tracking_test must leave the guard disabled");
}

void check_reacquisition()
{
  // 两块装甲板都可见。旧轨迹应保持原锁定，新轨迹应重新选择更接近正面的板。
  const auto start = Clock::now();
  const auto make_target = [](double degrees, Clock::time_point created) {
    const double yaw = degrees / 57.3;
    auto_aim::Armor armor(9, 1.f, {0, 0, 40, 20}, {{0, 0}, {40, 0}, {40, 20}, {0, 20}});
    armor.xyz_in_world = {4 - 0.2 * std::cos(yaw), -0.2 * std::sin(yaw), 0};
    armor.ypr_in_world = {yaw, 0, 0};
    auto_aim::Target target(armor, created, 0.2, 4, Eigen::VectorXd::Ones(11));
    target.jumped = true;
    return target;
  };
  auto_aim::Aimer aimer(tools::load("configs/demo.yaml"));
  const auto locked = [&](const auto_aim::Target & track) {
    const auto command = aimer.aim(&track, start + 10ms, 27, Eigen::Matrix3d::Identity(), false);
    check(command.control && aimer.debug_aim_point.valid, "Expected a valid aim point");
    return aimer.debug_aim_point.armor_id;
  };
  check(locked(make_target(40, start)) == 0, "Unexpected initial lock");
  check(locked(make_target(50, start)) == 0, "Same track lost its lock");
  check(locked(make_target(50, start + 10ms)) == 3, "Rebuilt track inherited a stale lock");
}

void check_spin_selection(const YAML::Node & yaml)
{
  // 实机一圈约 1.4 s。四个起始板号、两个旋向都应在同一相位换板。
  for (int direction : {-1, 1}) {
    auto_aim::Aimer aimer(yaml);
    for (int quarter = 0; quarter < 4; ++quarter) {
      const int old_id = (4 - direction * quarter) % 4;
      const int incoming_id = (old_id + 4 - direction) % 4;
      for (double phase : {0., 20., 40.}) {
        auto_aim::Target target(1.95, direction * 4.5, 0.2, -0.05);
        target.jumped = true;
        target.predict((quarter * 90 + phase) * CV_PI / 180. / 4.5);
        const auto cmd = aimer.aim(&target, {}, 20, Eigen::Matrix3d::Identity(), false);
        const auto & prediction = aimer.debug_prediction;
        check(cmd.control && prediction.converged && aimer.debug_aim_point.valid,
              "Spin prediction failed");
        check(prediction.initial_armor_id == (phase < 35. ? old_id : incoming_id),
              "Spin selection depends on ID order or retained the outgoing plate");
        check(aimer.debug_aim_point.armor_id == (phase == 0. ? old_id : incoming_id),
              "Spin selection missed the approaching plate at the predicted time");
      }
    }
  }
}

void check_spin_rebound(const YAML::Node & yaml)
{
  const auto rotation = Eigen::Matrix3d::Identity();
  for (int direction : {-1, 1}) {
    auto_aim::Aimer aimer(yaml);
    auto_aim::Shooter shooter(yaml);
    const int incoming = (4 - direction) % 4;
    const auto sample = [&](int ms, double phase, double speed = 4.5,
                            auto_aim::ArmorName name = auto_aim::three) {
      const auto t = Clock::time_point{} + std::chrono::milliseconds(ms);
      auto_aim::Target target(2.90, direction * speed, 0.2, -0.09);
      target.name = name;
      target.jumped = true;
      // 扣除约 127 ms 飞行时间，构造落点时刻的相位，正负旋向镜像。
      target.predict((360 + phase) * CV_PI / 180. / std::abs(speed) - 0.127 - ms * 0.001);
      const auto cmd = aimer.aim(&target, t, 20, rotation, false);
      const auto & point = aimer.debug_aim_point;
      check(cmd.control && aimer.debug_prediction.converged, "Lost tracking during a spin");
      if (point.rejected_id >= 0) {
        const Eigen::Vector3d aligned(cmd.yaw, cmd.pitch, 0);
        const char * reason = nullptr;
        check(!point.valid && !shooter.shoot(cmd, aimer, &target, aligned, &reason) &&
                std::string(reason) == "invalid_point",
              "An out-of-window plate became valid during spin retention");
      }
      return point.armor_id;
    };
    // 同向预测相位跨回 35° 边界，对应日志 7506～7509 帧。
    check(sample(0, 33, 5.41) == 0 && sample(41, 38, 4.83) == incoming &&
            sample(83, 30, 3.73) == incoming && aimer.debug_aim_point.rejected_id == 0 &&
            aimer.debug_prediction.initial_armor_id == 0 &&
            sample(125, 67, 5.35) == incoming && aimer.debug_aim_point.valid &&
            sample(166, 128) == 2,
          "Spin bounced back or missed the next plate");

    aimer.reset();
    check(sample(0, 38) == incoming && sample(41, 30) == incoming &&
            sample(83, 30) == incoming && sample(125, 30) == 0,
          "Retention renewed itself during a sustained slowdown");
    check(sample(166, 38) == incoming && sample(207, 20) == 0,
          "A large phase correction was suppressed");
    check(sample(248, 38) == incoming && sample(289, 30, -4.5) == 0 &&
            sample(330, 30) == 0,
          "Reversal inherited an old spin selection");
    check(sample(371, 38) == incoming && sample(412, 20, 1) == 0 && sample(453, 30) == 0,
          "Low speed did not clear the spin selection");
    check(sample(494, 38) == incoming && sample(535, 30, 4.5, auto_aim::four) == 0,
          "New target inherited the spin selection");
    check(sample(576, 38) == incoming, "Failed to acquire incoming plate");
    aimer.aim(nullptr, Clock::time_point{} + 617ms, 20, rotation, false);
    check(sample(658, 30) == 0 && sample(699, 38) == incoming && sample(810, 30) == 0,
          "Lost or stale track retained a plate");
  }
}

void check_frame()
{
  auto yaml = tools::load("configs/demo.yaml");
  yaml["auto_fire"] = true;
  auto_aim::FrameProcessor processor(yaml);
  const auto now = Clock::now();
  auto frame =
    processor.observe(cv::Mat::zeros(480, 640, CV_8UC3), now, Eigen::Quaterniond::Identity());
  const auto gimbal = Eigen::Vector3d::Zero();
  processor.decide(frame, now, 27, gimbal, false);
  check(!frame.target && !frame.command.control && !frame.command.shoot &&
          std::string(frame.shoot_reason) == "no_target", "Empty frame controlled");
  auto_aim::Target target(4, 0, 0.2, 0);
  frame.target = &target;
  const auto prior = target.ekf_x();
  processor.decide(frame, {}, 27, gimbal, false, [](io::Command & command) { command = {}; });
  check(
    frame.raw_command.control && !frame.command.control && !frame.command.shoot &&
      processor.aimer.debug_aim_point.valid && target.ekf_x() == prior &&
      std::string(frame.shoot_reason) == "no_control",
    "Guard must execute between aim and shoot without mutating the track");
  const Eigen::Vector3d aligned(frame.raw_command.yaw, frame.raw_command.pitch, 0);
  processor.decide(frame, {}, 27, aligned, false, [](io::Command & c) { c.yaw_limited = true; });
  check(frame.command.control && !frame.command.shoot && std::string(frame.shoot_reason) == "limited",
        "Shooter re-enabled a limited command");
  for (int axis : {0, 1}) {
    auto offset = aligned;
    offset[axis] += 1.0;
    processor.decide(frame, {}, 27, offset, false);
    check(!frame.command.shoot &&
            std::string(frame.shoot_reason) == (axis ? "pitch_error" : "yaw_error"),
          "Missing axis rejection reason");
  }
  processor.decide(frame, {}, 27, aligned, false);
  check(frame.command.shoot && std::string(frame.shoot_reason) == "requested",
        "Shooter did not reevaluate after the transition");
  yaml["auto_fire"] = false;
  auto_aim::Shooter disabled(yaml);
  const char * reason = nullptr;
  check(!disabled.shoot(frame.command, processor.aimer, frame.target, aligned, &reason) &&
          std::string(reason) == "auto_fire_off",
        "auto_fire=false must suppress requests even when aligned");
  frame.target = nullptr;
  processor.decide(frame, now, 27, gimbal, false);
  check(
    !processor.aimer.debug_aim_point.valid && !processor.aimer.fire_command.control &&
      !processor.aimer.debug_prediction.valid && !frame.command.shoot,
    "Stale aim after loss");
  processor.reset();
  check(processor.tracker.state() == "lost", "Reset did not clear tracker");
}
}  // namespace

int main()
{
  check_camera();
  check_guard();
  check_reacquisition();
  // 这两项验证逐板跟踪在 35° 处换板和 10° 重叠区的回切保护。
  auto yaml = tools::load("configs/sentry_step1.yaml");
  yaml["spin_center_aim"] = false;
  yaml["comming_angle"] = 55;
  yaml["leaving_angle"] = 45;
  check_spin_selection(yaml);
  check_spin_rebound(yaml);
  check_frame();
}
