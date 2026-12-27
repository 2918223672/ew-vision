#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <chrono>
#include <deque>
#include <list>
#include <string>
#include <vector>

#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"

namespace auto_aim
{
struct TrackingDebug
{
  struct Detection
  {
    Color color;
    ArmorName name;
    ArmorType type;
    const char * decision;
  };
  std::vector<Detection> detections;  // 筛选、强制改名和排序之前的原始标签
  std::size_t detected = 0;    // 颜色和兵种过滤前
  std::size_t candidates = 0;  // 实际送入位姿解算的数量
  std::size_t valid = 0;       // 解算成功且通过几何检查
  std::vector<PlateMatch> matches;
};

class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);
  Tracker(const YAML::Node & yaml, Solver & solver);

  std::string state() const;
  const TrackingDebug & debug() const { return debug_; }

  void reset();

  // 结果由 Tracker 持有，仅在下一次 track/reset 前有效。
  const Target * track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t,
    bool use_enemy_color = true);

private:
  Solver & solver_;
  Color enemy_color_;
  double max_frame_gap_;
  int detect_window_size_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  std::deque<bool> detect_history_;
  bool fixed_normal_geometry_ = false;
  double max_spatial_error_ = 0;
  double relative_spatial_error_ = 0;
  double max_association_yaw_error_ = 0;
  double max_angular_speed_ = 0;
  double imm_mode_time_constant_ = 0.35;
  double cv_acceleration_variance_ = 20.0;
  double ca_jerk_variance_ = 300.0;
  double angular_acceleration_variance_ = 400.0;
  double single_plate_spin_threshold_ = 0;
  double armor_yaw_noise_base_ = 0.09;
  double armor_yaw_distance_scale_ = -1.0;
  double max_armor_height_error_ = 0;
  double max_coast_image_error_px_ = 0;
  int max_spin_coast_frames_ = 0;
  int invalid_coast_count_ = 0;
  ArmorName forced_armor_name_ = ArmorName::not_armor;
  double normal_radius_ = 0;
  double normal_radius_difference_ = 0;
  double normal_height_difference_ = 0;
  double normal_center_z_ = 0;
  std::string state_;
  TrackingDebug debug_;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;

  void state_machine(bool found);
  void configure_target();

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
  bool valid_observation(const Armor & armor) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
