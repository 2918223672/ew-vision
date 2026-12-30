#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <functional>
#include <tuple>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{

// 只保存本帧实际用于建轨或更新的观测。板号相对于当前轨迹，重建后可能改变。
struct PlateMatch
{
  PlateMatch(int plate_id, const Armor & armor, double innovation_nis = -1)
  : id(plate_id),
    z_m(armor.xyz_in_world.z()),
    distance_m(armor.ypd_in_world[2]),
    bearing_rad(armor.ypd_in_world[0]),
    face_rad(armor.ypr_in_world[0]),
    face_raw_rad(armor.yaw_raw),
    nis(innovation_nis)
  {
  }

  int id;
  double z_m;
  double distance_m;
  double bearing_rad;  // 从世界坐标原点看向装甲板的方位
  double face_rad;     // 解算出的装甲板朝向
  double face_raw_rad; // IPPE 原始朝向，optimize_yaw 之前的值
  double nis;          // 建轨时还没有创新量，记为 -1
  double face_variance_scale = 1.0;  // 本次更新使用的朝向观测方差倍率
};

class Target
{
public:
  ArmorName name = ArmorName::not_armor;
  ArmorType armor_type = ArmorType::small;
  ArmorPriority priority = ArmorPriority::first;
  bool jumped = false;
  int last_id = 0;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  bool update(const Armor & armor);
  // 同一帧的观测共享预测，每个预测板号最多更新一次。
  bool update_frame(
    const std::vector<std::reference_wrapper<const Armor>> & observations,
    std::vector<PlateMatch> * matches = nullptr);
  void set_spatial_association(
    double max_error, double relative_error = 0.0, double max_yaw_error = 0.0);
  void set_max_angular_speed(double max_speed);
  void set_angular_acceleration_variance(double variance);
  void set_single_plate_spin_threshold(double speed);
  void set_armor_yaw_noise(double base_variance, double distance_scale);
  void set_imm_parameters(double mode_time_constant, double cv_acceleration_variance,
                          double ca_jerk_variance);
  void fix_normal_geometry(double radius, double radius_difference, double height_difference,
                           double center_z, bool initial_armor_is_low);

  // 同一编号在断流后重建时也属于新轨迹。
  using Identity = std::tuple<ArmorName, ArmorType, std::chrono::steady_clock::time_point>;
  Identity identity() const { return {name, armor_type, created_at_}; }
  const Eigen::VectorXd & ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;
  Eigen::Vector2d armor_velocity(int id) const;

  bool diverged() const;

  bool convergened();

  bool isinit = false;

  bool checkinit();

private:
  int armor_num_ = 0;
  int switch_count_ = 0;
  int update_count_ = 0;

  bool is_switch_ = false, is_converged_ = false;
  bool fixed_geometry_ = false;
  double fixed_radius_ = 0;
  double fixed_radius_difference_ = 0;
  double fixed_height_difference_ = 0;
  double fixed_center_z_ = 0;
  double max_spatial_error_ = 0;
  double relative_spatial_error_ = 0;
  double max_association_yaw_error_ = 0;
  double max_angular_speed_ = 0;
  double armor_yaw_noise_base_ = 0.09;
  double armor_yaw_distance_scale_ = -1.0;
  double single_plate_spin_threshold_ = 0;

  tools::ExtendedKalmanFilter ekf_;
  tools::ExtendedKalmanFilter cv_;
  tools::ExtendedKalmanFilter ca_;
  Eigen::Vector2d model_probability_{0.9, 0.1};
  double imm_mode_time_constant_ = 0.35;
  double cv_acceleration_variance_ = 20.0;
  double ca_jerk_variance_ = 300.0;
  double angular_acceleration_variance_ = 400.0;
  std::chrono::steady_clock::time_point created_at_{}, t_{};

  bool update_ypda(const Armor & armor, int id, bool single_spin, double & face_variance_scale);
  void apply_fixed_geometry();
  void predict_model(tools::ExtendedKalmanFilter & filter, double dt, bool constant_acceleration);
  void fuse_models();

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
