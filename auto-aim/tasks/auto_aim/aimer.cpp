#include "aimer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"
//planner / aimer / shooter: 负责根据目标的运动轨迹，预测未来的位置，并决定云台该如何转动，以及何时触发发射。
namespace auto_aim
{
Aimer::Aimer(const std::string & config_path)
: Aimer(tools::load(config_path))
{
}

Aimer::Aimer(const YAML::Node & yaml)
{
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;        // degree to rad
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;    // degree to rad
  comming_angle_ = tools::read<double>(yaml, "comming_angle") / 57.3;  // degree to rad
  leaving_angle_ = tools::read<double>(yaml, "leaving_angle") / 57.3;  // degree to rad
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  drag_k_ = tools::read<double>(yaml, "drag_k", 0.0);
  if (yaml["t_muzzle2gimbal"]) {
    const auto t_muzzle2gimbal_data = tools::read<std::vector<double>>(yaml, "t_muzzle2gimbal");
    if (t_muzzle2gimbal_data.size() != 3 ||
        !std::all_of(t_muzzle2gimbal_data.begin(), t_muzzle2gimbal_data.end(),
                     [](double x) { return std::isfinite(x); }))
      throw std::invalid_argument("t_muzzle2gimbal must contain exactly 3 finite values");
    t_muzzle2gimbal_ = Eigen::Vector3d(t_muzzle2gimbal_data.data());
  }
  spin_center_aim_ = tools::read<bool>(yaml, "spin_center_aim", false);
  spin_use_both_heights_ = tools::read<bool>(yaml, "spin_use_both_heights", false);
  spin_speed_threshold_ = tools::read<double>(yaml, "spin_speed_threshold", 0.0);
  spin_fire_half_width_ = tools::read<double>(yaml, "spin_fire_half_width", 0.0);
  spin_moving_fire_half_width_ =
    tools::read<double>(yaml, "spin_moving_fire_half_width", spin_fire_half_width_);
  if (drag_k_ < 0 || decision_speed_ < 0 || spin_speed_threshold_ < 0 ||
      spin_fire_half_width_ < 0 || spin_moving_fire_half_width_ < 0)
    throw std::invalid_argument("Invalid drag, speed or spin window");
}

void Aimer::reset()
{
  lock_id_ = -1;
  spin_selection_ = {};
  observed_translation_ = false;
  target_identity_.reset();
  fire_command = {};
  debug_prediction = {};
  debug_aim_point = {};
}

io::Command Aimer::aim(
  const Target * tracked, std::chrono::steady_clock::time_point timestamp,
  double bullet_speed,
  const Eigen::Matrix3d & R_gimbal2world, bool to_now)
{
  fire_command = {false, false, 0, 0};
  debug_prediction = {};
  debug_aim_point = {};
  if (!tracked) {
    reset();
    return {};
  }
  if (target_identity_ != tracked->identity()) {
    reset();
    target_identity_ = tracked->identity();
  }
  // 同一帧的初选和所有迭代共用上一帧结果。中途求解失败时不沿用旧状态。
  const auto previous = std::exchange(spin_selection_, SpinSelection{});
  const Eigen::Vector3d muzzle_in_world = R_gimbal2world * t_muzzle2gimbal_;
  Target target = *tracked;
  const auto & target_state = target.ekf().x;
  if (std::hypot(target_state[1], target_state[3]) > 0.8)
    observed_translation_ = true;

  double delay_time =
    std::abs(target_state[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  if (bullet_speed < 14) bullet_speed = 23;

  // 考虑detecor和tracker所消耗的时间，此外假设aimer的用时可忽略不计
  auto future = timestamp;
  if (to_now) {
    double dt;
    dt = tools::delta_time(std::chrono::steady_clock::now(), timestamp) + delay_time;
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  else {
    // The caller supplies a timestamp already aligned to its latest state snapshot.
    future += std::chrono::microseconds(int(delay_time * 1e6));
    target.predict(future);
  }

  if (spin_center_aim_ && std::abs(target.ekf_x()[7]) >= spin_speed_threshold_) {
    const bool use_both_heights = spin_use_both_heights_;
    const auto & initial_state = target.ekf_x();
    const double initial_yaw =
      std::atan2(initial_state[2] - muzzle_in_world.y(), initial_state[0] - muzzle_in_world.x());
    const double initial_x =
      initial_state[0] - initial_state[8] * std::cos(initial_yaw) - muzzle_in_world.x();
    const double initial_y =
      initial_state[2] - initial_state[8] * std::sin(initial_yaw) - muzzle_in_world.y();
    tools::Trajectory initial_trajectory(
      bullet_speed, std::hypot(initial_x, initial_y), initial_state[4] - muzzle_in_world.z(), drag_k_);
    if (initial_trajectory.unsolvable) return {false, false, 0, 0};

    target.predict(future + std::chrono::microseconds(
                              static_cast<int64_t>(initial_trajectory.fly_time * 1e6)));
    const auto & state = target.ekf_x();
    const double center_x = state[0] - muzzle_in_world.x();
    const double center_y = state[2] - muzzle_in_world.y();
    const double center_yaw = std::atan2(center_y, center_x);
    const double front_x = state[0] - state[8] * std::cos(center_yaw) - muzzle_in_world.x();
    const double front_y = state[2] - state[8] * std::sin(center_yaw) - muzzle_in_world.y();
    const auto armors = target.armor_xyza_list();
    double smallest_angle = 1e10;
    int closest_id = 0;
    Eigen::Vector4d closest = armors.front();
    for (size_t i = 0; i < armors.size(); ++i) {
      const auto & armor = armors[i];
      if (!use_both_heights && std::abs(armor[2] - state[4]) > 0.01) continue;
      const double angle = std::abs(tools::limit_rad(armor[3] - center_yaw));
      if (angle < smallest_angle) {
        smallest_angle = angle;
        closest = armor;
        closest_id = static_cast<int>(i);
      }
    }
    const double lateral_error =
      std::abs((closest[0] - muzzle_in_world.x()) * std::sin(center_yaw) -
               (closest[1] - muzzle_in_world.y()) * std::cos(center_yaw));
    const double fire_half_width =
      observed_translation_ ? spin_moving_fire_half_width_ : spin_fire_half_width_;
    debug_aim_point = {smallest_angle < 0.5 && lateral_error <= fire_half_width,
                       closest, closest_id};
    tools::Trajectory trajectory(
      bullet_speed, std::hypot(front_x, front_y), closest[2] - muzzle_in_world.z(), drag_k_);
    if (trajectory.unsolvable) return {false, false, 0, 0};
    const double center_distance_sq = center_x * center_x + center_y * center_y;
    const double yaw_rate = center_distance_sq > 1e-6 ?
      (center_x * state[3] - center_y * state[1]) / center_distance_sq : 0.0;
    fire_command = {
      true, false, center_yaw + yaw_offset_, -(trajectory.pitch + pitch_offset_), yaw_rate};
    return fire_command;
  }

  const double omega = target.ekf_x()[7];
  const bool spinning = target.jumped && std::abs(omega) >= spin_threshold();
  const int direction = omega > 0 ? 1 : -1;
  // 24 Hz 下覆盖约两帧。初选只估算飞行时间，不与上一帧的预测落点比较。
  const bool continuous = spinning && direction == previous.direction &&
    timestamp > previous.timestamp &&
    timestamp - previous.timestamp <= std::chrono::milliseconds(100);
  auto aim_point0 = choose_aim_point(target);
  debug_aim_point = aim_point0;

  Eigen::Vector3d xyz0 = aim_point0.xyza.head(3) - muzzle_in_world;
  auto d0 = std::sqrt(xyz0[0] * xyz0[0] + xyz0[1] * xyz0[1]);
  tools::Trajectory trajectory0(bullet_speed, d0, xyz0[2], drag_k_);
  if (trajectory0.unsolvable) {
    tools::logger()->debug(
      "[Aimer] Unsolvable trajectory0: {:.2f} {:.2f} {:.2f}", bullet_speed, d0, xyz0[2]);
    debug_aim_point.valid = false;
    return {false, false, 0, 0};
  }

  // 迭代求解飞行时间 (最多10次，收敛条件：相邻两次fly_time差 <0.001)
  double prev_fly_time = trajectory0.fly_time;
  tools::Trajectory current_traj = trajectory0;
  Eigen::Vector2d final_velocity = Eigen::Vector2d::Zero();

  for (int iter = 0; iter < 10; ++iter) {
    // 预测目标在 future + prev_fly_time 时刻的位置
    auto predict_time = future + std::chrono::microseconds(static_cast<int>(prev_fly_time * 1e6));
    Target iteration_target = target;
    iteration_target.predict(predict_time);

    // 计算瞄准点
    auto aim_point = choose_aim_point(iteration_target, continuous ? previous.id : -1);
    debug_aim_point = aim_point;
    final_velocity = iteration_target.armor_velocity(aim_point.armor_id);

    // 计算新弹道
    Eigen::Vector3d xyz = aim_point.xyza.head(3) - muzzle_in_world;
    double d = std::sqrt(xyz.x() * xyz.x() + xyz.y() * xyz.y());
    current_traj = tools::Trajectory(bullet_speed, d, xyz.z(), drag_k_);

    // 检查弹道是否可解
    if (current_traj.unsolvable) {
      tools::logger()->debug(
        "[Aimer] Unsolvable trajectory in iter {}: speed={:.2f}, d={:.2f}, z={:.2f}", iter + 1,
        bullet_speed, d, xyz.z());
      debug_aim_point.valid = false;
      return {false, false, 0, 0};
    }

    // Record the exact time used for this prediction, including the last iteration.
    const bool converged = std::abs(current_traj.fly_time - prev_fly_time) < 0.001;
    debug_prediction = {
      true, future, predict_time, current_traj.fly_time, iter + 1, converged, aim_point0.armor_id};
    const auto & predicted = iteration_target.ekf_x();
    debug_prediction.face_error_rad =
      tools::limit_rad(aim_point.xyza[3] - std::atan2(predicted[2], predicted[0]));
    // 仅收敛后的最终选板可以跨帧。窗口外的临时跟随不能续期。
    if (converged) {
      if (spinning && aim_point.valid)
        spin_selection_ = {aim_point.armor_id, direction, timestamp};
      else if (aim_point.rejected_id >= 0)
        spin_selection_ = previous;
      break;
    }
    prev_fly_time = current_traj.fly_time;
  }

  // 计算最终角度
  Eigen::Vector3d final_xyz = debug_aim_point.xyza.head(3) - muzzle_in_world;
  double yaw = std::atan2(final_xyz.y(), final_xyz.x()) + yaw_offset_;
  double pitch = -(current_traj.pitch + pitch_offset_);  //世界坐标系下pitch向上为负
  const double distance_sq = final_xyz.x() * final_xyz.x() + final_xyz.y() * final_xyz.y();
  const double yaw_rate = distance_sq > 1e-6 ?
    (final_xyz.x() * final_velocity.y() - final_xyz.y() * final_velocity.x()) / distance_sq : 0.0;
  fire_command = {true, false, yaw, pitch, yaw_rate};
  return fire_command;
}

AimPoint Aimer::choose_aim_point(const Target & target, int recent_spin_id)
{
  const auto & ekf_x = target.ekf().x;
  const auto armor_xyza_list = target.armor_xyza_list();
  auto armor_num = armor_xyza_list.size();
  // 如果装甲板未发生过跳变，则只有当前装甲板的位置已知
  if (!target.jumped) return {true, armor_xyza_list[0], 0};

  // 整车旋转中心的球坐标yaw
  auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

  // 如果delta_angle为0，则该装甲板中心和整车中心的连线在世界坐标系的xy平面过原点
  std::vector<double> delta_angle_list;
  for (int i = 0; i < armor_num; i++) {
    auto delta_angle = tools::limit_rad(armor_xyza_list[i][3] - center_yaw);
    delta_angle_list.emplace_back(delta_angle);
  }

  if (std::abs(ekf_x[7]) < spin_threshold()) {
    // 选择在可射击范围内的装甲板
    std::vector<int> id_list;
    for (int i = 0; i < armor_num; i++) {
      if (std::abs(delta_angle_list[i]) > 60 / 57.3) continue;
      id_list.push_back(i);
    }
    if (id_list.empty()) {
      const auto nearest = std::min_element(
        delta_angle_list.begin(), delta_angle_list.end(),
        [](double a, double b) { return std::abs(a) < std::abs(b); });
      const auto id = std::distance(delta_angle_list.begin(), nearest);
      return {false, armor_xyza_list[id], static_cast<int>(id)};
    }

    // 锁定模式：防止在两个都呈45度的装甲板之间来回切换
    if (id_list.size() > 1) {
      int id0 = id_list[0], id1 = id_list[1];

      // 未处于锁定模式时，选择delta_angle绝对值较小的装甲板，进入锁定模式
      if (lock_id_ != id0 && lock_id_ != id1)
        lock_id_ = (std::abs(delta_angle_list[id0]) < std::abs(delta_angle_list[id1])) ? id0 : id1;

      return {true, armor_xyza_list[lock_id_], static_cast<int>(lock_id_)};
    }

    // 只有一个装甲板在可射击范围内时，退出锁定模式
    lock_id_ = -1;
    return {true, armor_xyza_list[id_list[0]], id_list[0]};
  }

  // 沿旋向统一相位，负值为转入，正值为转出。双板同时在窗口内时优先转入板，
  // 避免用板号顺序决定切换时机。低速锁定不能跨过旋转阶段继续生效。
  lock_id_ = -1;
  int selected = -1;
  double best_phase = leaving_angle_;
  for (int i = 0; i < armor_num; i++) {
    const double phase = ekf_x[7] > 0 ? delta_angle_list[i] : -delta_angle_list[i];
    if (std::abs(phase) > comming_angle_ || phase >= best_phase) continue;
    selected = i;
    best_phase = phase;
  }
  if (selected >= 0) {
    const int direction = ekf_x[7] > 0 ? 1 : -1;
    if (armor_num == 4 && recent_spin_id >= 0 &&
        selected == (recent_spin_id + direction + 4) % 4) {
      // 只挡退回上一块板。借用相邻板窗口的重叠角（55° + 45° - 90° = 10°），
      // 不提前切板，也不扩大原来的有效窗口。窗口外只能跟随。
      const double overlap = comming_angle_ + leaving_angle_ - CV_PI / 2;
      const double phase = direction * delta_angle_list[recent_spin_id];
      if (phase < -comming_angle_ && phase >= -comming_angle_ - overlap)
        return {false, armor_xyza_list[recent_spin_id], recent_spin_id, selected};
    }
    return {true, armor_xyza_list[selected], selected};
  }

  const auto nearest = std::min_element(
    delta_angle_list.begin(), delta_angle_list.end(),
    [](double a, double b) { return std::abs(a) < std::abs(b); });
  const auto id = std::distance(delta_angle_list.begin(), nearest);
  return {false, armor_xyza_list[id], static_cast<int>(id)};
}

}  // namespace auto_aim
