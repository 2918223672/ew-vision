#ifndef AUTO_AIM__SHOOTER_HPP
#define AUTO_AIM__SHOOTER_HPP

#include <yaml-cpp/yaml.h>

#include <optional>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace auto_aim
{
class Shooter
{
public:
  Shooter(const std::string & config_path);
  Shooter(const YAML::Node & yaml);

  void reset();
  bool shoot(
    const io::Command & command, const auto_aim::Aimer & aimer,
    const Target * tracked, const Eigen::Vector3d & gimbal_pos,
    const char ** reason = nullptr);

private:
  double judge_distance_;
  double first_tolerance_;
  double second_tolerance_;
  double spin_tolerance_ = 0;
  double spin_moving_tolerance_ = 0;
  double spin_speed_threshold_ = 0;
  bool observed_translation_ = false;
  std::optional<Target::Identity> target_identity_;
  bool auto_fire_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SHOOTER_HPP
