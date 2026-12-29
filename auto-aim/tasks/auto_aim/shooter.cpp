#include "shooter.hpp"

#include <algorithm>
#include <cmath>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"
//planner / aimer / shooter: 负责根据目标的运动轨迹，预测未来的位置，并决定云台该如何转动，以及何时触发发射。
namespace auto_aim
{
Shooter::Shooter(const std::string & config_path)
: Shooter(tools::load(config_path))
{
}

Shooter::Shooter(const YAML::Node & yaml)
{
  first_tolerance_ = tools::read<double>(yaml, "first_tolerance") / 57.3;    // degree to rad
  second_tolerance_ = tools::read<double>(yaml, "second_tolerance") / 57.3;  // degree to rad
  judge_distance_ = tools::read<double>(yaml, "judge_distance");
  spin_tolerance_ = tools::read<double>(yaml, "spin_tolerance", 0.0) / 57.3;
  spin_moving_tolerance_ = tools::read<double>(yaml, "spin_moving_tolerance", 0.0) / 57.3;
  spin_speed_threshold_ = tools::read<double>(yaml, "spin_speed_threshold", 0.0);
  auto_fire_ = tools::read<bool>(yaml, "auto_fire");
  if (first_tolerance_ < 0 || second_tolerance_ < 0 || judge_distance_ < 0 ||
      spin_tolerance_ < 0 || spin_moving_tolerance_ < 0 || spin_speed_threshold_ < 0)
    throw std::invalid_argument("Invalid shooter distance, speed or tolerance");
}

void Shooter::reset()
{
  observed_translation_ = false;
  target_identity_.reset();
}

bool Shooter::shoot(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const Target * tracked, const Eigen::Vector3d & gimbal_pos, const char ** reason)
{
  // 只记录本帧第一个未通过的条件，字符串常量不依赖下一帧的状态。
  const auto reject = [reason](const char * why) {
    if (reason) *reason = why;
    return false;
  };
  if (!tracked) {
    reset();
    return reject("no_target");
  }
  if (target_identity_ != tracked->identity()) {
    reset();
    target_identity_ = tracked->identity();
  }
  if (!command.control) return reject("no_control");
  if (command.limited()) return reject("limited");
  if (!auto_fire_) return reject("auto_fire_off");

  const auto & target_state = tracked->ekf_x();
  const auto target_x = target_state[0];
  const auto target_y = target_state[2];
  auto tolerance = std::sqrt(tools::square(target_x) + tools::square(target_y)) > judge_distance_
                     ? second_tolerance_
                     : first_tolerance_;
  if (std::hypot(target_state[1], target_state[3]) > 0.8)
    observed_translation_ = true;
  if (spin_tolerance_ > 0 &&
      std::abs(target_state[7]) >= spin_speed_threshold_)
    tolerance = std::min(
      tolerance, observed_translation_ && spin_moving_tolerance_ > 0 ?
                   spin_moving_tolerance_ : spin_tolerance_);
  if (!aimer.fire_command.control) return reject("no_fire_command");
  // 保留原有严格小于判断，非有限误差也不能通过。
  if (!(std::abs(tools::limit_rad(gimbal_pos[0] - aimer.fire_command.yaw)) < tolerance))
    return reject("yaw_error");
  if (!(std::abs(tools::limit_rad(gimbal_pos[1] - aimer.fire_command.pitch)) < tolerance))
    return reject("pitch_error");
  if (!aimer.debug_aim_point.valid) return reject("invalid_point");
  if (reason) *reason = "requested";
  return true;
}

}  // namespace auto_aim
