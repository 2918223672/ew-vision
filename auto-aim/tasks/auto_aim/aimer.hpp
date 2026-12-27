#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <chrono>
#include <optional>

#include "io/command.hpp"
#include "target.hpp"

namespace auto_aim
{

struct AimPoint
{
  bool valid = false;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
  int armor_id = -1;
  int rejected_id = -1;  // 仅在拦截同向回切时记录原候选板
};

// Diagnostics for the iterative armor-center prediction; never used by control logic.
struct AimPredictionDebug
{
  bool valid = false;
  std::chrono::steady_clock::time_point reference_timestamp{};
  std::chrono::steady_clock::time_point prediction_timestamp{};
  double fly_time = 0;
  int iterations = 0;
  bool converged = false;
  int initial_armor_id = -1;  // 补偿处理延迟后、迭代预测飞行时间前的选板
  double face_error_rad = 0;  // 预测板朝向相对同一时刻车心方位的偏角
};

class Aimer
{
public:
  AimPoint debug_aim_point{};
  AimPredictionDebug debug_prediction;
  io::Command fire_command{false, false, 0, 0};
  explicit Aimer(const std::string & config_path);
  explicit Aimer(const YAML::Node & yaml);
  double spin_threshold() const
  {
    return spin_speed_threshold_ > 0.0 ? spin_speed_threshold_ : decision_speed_;
  }
  void reset();
  io::Command aim(
    const Target * tracked, std::chrono::steady_clock::time_point timestamp,
    double bullet_speed,
    const Eigen::Matrix3d & R_gimbal2world, bool to_now = true);

private:
  double yaw_offset_;
  double pitch_offset_;
  double comming_angle_;
  double leaving_angle_;
  int lock_id_ = -1;
  struct SpinSelection
  {
    int id = -1;
    int direction = 0;
    std::chrono::steady_clock::time_point timestamp{};
  };
  SpinSelection spin_selection_;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;
  double drag_k_ = 0.0;
  Eigen::Vector3d t_muzzle2gimbal_{Eigen::Vector3d::Zero()};
  bool spin_center_aim_ = false;
  bool spin_use_both_heights_ = false;
  bool observed_translation_ = false;
  std::optional<Target::Identity> target_identity_;
  double spin_moving_fire_half_width_ = 0;
  double spin_speed_threshold_ = 0;
  double spin_fire_half_width_ = 0;
  AimPoint choose_aim_point(const Target & target, int recent_spin_id = -1);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
