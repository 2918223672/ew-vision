#include "tracker.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"
//(追踪器): 负责记住目标，处理目标的短暂丢失。
namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver)
: Tracker(tools::load(config_path), solver)
{
}

Tracker::Tracker(const YAML::Node & yaml, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now())
{
  const auto color = tools::read<std::string>(yaml, "enemy_color");
  if (color != "red" && color != "blue") throw std::invalid_argument("Invalid enemy_color");
  enemy_color_ = color == "red" ? Color::red : Color::blue;
  max_frame_gap_ = tools::read<double>(yaml, "max_frame_gap", 0.1);
  min_detect_count_ = tools::read<int>(yaml, "min_detect_count");
  detect_window_size_ = tools::read<int>(yaml, "detect_window_size", min_detect_count_);
  if (detect_window_size_ <= 0 || min_detect_count_ <= 0 ||
      min_detect_count_ > detect_window_size_)
    throw std::invalid_argument("min_detect_count must be within detect_window_size");
  max_angular_speed_ = tools::read<double>(yaml, "max_angular_speed", 0.0);
  const auto ekf = yaml["ekf"];
  if (ekf) {
    imm_mode_time_constant_ = tools::read<double>(ekf, "imm_mode_time_constant", 0.35);
    cv_acceleration_variance_ = tools::read<double>(ekf, "imm_cv_acceleration_variance", 20.0);
    ca_jerk_variance_ = tools::read<double>(ekf, "imm_ca_jerk_variance", 300.0);
    angular_acceleration_variance_ = tools::read<double>(ekf, "angular_acceleration", 400.0);
    if (tools::read<bool>(ekf, "robust_single_plate_yaw", false))
      single_plate_spin_threshold_ = tools::read<double>(yaml, "spin_speed_threshold");
    armor_yaw_noise_base_ = tools::read<double>(ekf, "armor_yaw_noise_base", 0.09);
    if (ekf["armor_yaw_noise_base"] || ekf["armor_yaw_distance_scale"])
      armor_yaw_distance_scale_ = tools::read<double>(ekf, "armor_yaw_distance_scale", 0.0);
  }
  if (ekf && ekf["armor_yaw_distance_scale"] && armor_yaw_distance_scale_ < 0)
    throw std::invalid_argument("armor_yaw_distance_scale must be non-negative");
  if (ekf && tools::read<bool>(ekf, "use_spatial_association", false)) {
    max_spatial_error_ = tools::read<double>(ekf, "max_spatial_error", 0.25);
    relative_spatial_error_ = tools::read<double>(ekf, "relative_spatial_error", 0.0);
    max_association_yaw_error_ = tools::read<double>(ekf, "max_association_yaw_error", 0.0);
  }
  const auto sim = yaml["sim"];
  if (sim) {
    const auto forced_name = tools::read<std::string>(sim, "force_armor_name", "");
    const auto found = std::find(ARMOR_NAMES.begin(), ARMOR_NAMES.end(), forced_name);
    if (found != ARMOR_NAMES.end())
      forced_armor_name_ = static_cast<ArmorName>(std::distance(ARMOR_NAMES.begin(), found));
    max_coast_image_error_px_ = tools::read<double>(sim, "max_coast_image_error_px", 0.0);
    max_spin_coast_frames_ = tools::read<int>(sim, "max_spin_coast_frames", 0);
  }
  const auto geometry = yaml["normal_target_geometry"];
  if (geometry && tools::read<bool>(geometry, "fixed", false)) {
    fixed_normal_geometry_ = true;
    normal_radius_ = tools::read<double>(geometry, "radius");
    normal_radius_difference_ = tools::read<double>(geometry, "radius_difference");
    normal_height_difference_ = tools::read<double>(geometry, "height_difference");
    normal_center_z_ = tools::read<double>(geometry, "reference_center_z");
    max_armor_height_error_ = tools::read<double>(geometry, "max_armor_height_error", 0.0);
  }
  max_temp_lost_count_ = tools::read<int>(yaml, "max_temp_lost_count");
  if (max_frame_gap_ <= 0 || max_angular_speed_ < 0 || max_temp_lost_count_ < 0 ||
      max_armor_height_error_ < 0 || max_coast_image_error_px_ < 0 || max_spin_coast_frames_ < 0)
    throw std::invalid_argument("Invalid tracking time, speed or observation limits");
  if (fixed_normal_geometry_ && (normal_radius_ <= 0 || normal_radius_ + normal_radius_difference_ <= 0))
    throw std::invalid_argument("Invalid normal_target_geometry radii");
  configure_target();  // 启动时复用 Target 的参数校验，避免首次检测到目标后才报错。
}

void Tracker::configure_target()
{
  target_.set_spatial_association(
    max_spatial_error_, relative_spatial_error_, max_association_yaw_error_);
  target_.set_max_angular_speed(max_angular_speed_);
  target_.set_angular_acceleration_variance(angular_acceleration_variance_);
  target_.set_single_plate_spin_threshold(single_plate_spin_threshold_);
  if (armor_yaw_distance_scale_ >= 0.0)
    target_.set_armor_yaw_noise(armor_yaw_noise_base_, armor_yaw_distance_scale_);
  target_.set_imm_parameters(
    imm_mode_time_constant_, cv_acceleration_variance_, ca_jerk_variance_);
}

std::string Tracker::state() const { return state_; }

void Tracker::reset()
{
  state_ = "lost";
  detect_count_ = 0;
  temp_lost_count_ = 0;
  detect_history_.clear();
  invalid_coast_count_ = 0;
}

const Target * Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  debug_.detected = armors.size();
  debug_.detections.clear();
  debug_.candidates = debug_.valid = 0;
  debug_.matches.clear();
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > max_frame_gap_) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    reset();
  }
  // 过滤非敌方装甲板和前哨站
  armors.remove_if([&](const auto_aim::Armor & a) {
    const bool wrong_color = a.color != enemy_color_;
    const bool outpost = a.name == ArmorName::outpost;
    const char * decision = wrong_color ? (outpost ? "color+outpost" : "color")
                                       : (outpost ? "outpost" : "keep");
    debug_.detections.push_back({a.color, a.name, a.type, decision});
    return wrong_color || outpost;
  });
  if (forced_armor_name_ != ArmorName::not_armor)
    for (auto & armor : armors)
      if (armor.type == ArmorType::small) armor.name = forced_armor_name_;

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    const cv::Point2f img_center(0.5f, 0.5f);
    auto distance_1 = cv::norm(a.center_norm - img_center);
    auto distance_2 = cv::norm(b.center_norm - img_center);
    return distance_1 < distance_2;
  });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  if (state_ == "lost") return nullptr;

  // 发散检测
  if (target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    reset();
    return nullptr;
  }

  // 保留原有门槛，最近 100 次有效观测累计 40 次超限才重置。
  const auto & filter = target_.ekf();
  if (std::count(filter.recent_nis_failures.begin(), filter.recent_nis_failures.end(), 1) >=
      0.4 * filter.window_size) {
    tools::logger()->debug("[Tracker] NIS failure limit reached");
    reset();
    return nullptr;
  }
  return &target_;
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 0;
    detect_history_.clear();
  }

  if (state_ == "detecting") {
    detect_history_.push_back(found);
    if (found) ++detect_count_;

    if (detect_history_.size() > static_cast<std::size_t>(detect_window_size_)) {
      if (detect_history_.front()) --detect_count_;
      detect_history_.pop_front();
    }

    if (detect_count_ >= min_detect_count_) {
      state_ = "tracking";
      detect_count_ = 0;
      detect_history_.clear();
    } else if (detect_count_ == 0 &&
               detect_history_.size() >= static_cast<std::size_t>(detect_window_size_)) {
      reset();
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    if (max_temp_lost_count_ <= 0) {
      reset();
    } else {
      temp_lost_count_ = 1;
      state_ = "temp_lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > max_temp_lost_count_) reset();
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto candidate = armors.begin();
  for (; candidate != armors.end(); ++candidate) {
    ++debug_.candidates;
    if (solver_.solve(*candidate) && valid_observation(*candidate)) break;
  }
  if (candidate == armors.end()) return false;
  auto & armor = *candidate;

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);
  }

  else {
    // 四板车的半径和半径差各按 10 cm 初始标准差估计，仍允许后续观测修正。
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 0.01, 0.01, 1}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);
    if (
      fixed_normal_geometry_ &&
      (armor.name == ArmorName::three || armor.name == ArmorName::four ||
       armor.name == ArmorName::five))
      target_.fix_normal_geometry(
        normal_radius_, normal_radius_difference_, normal_height_difference_, normal_center_z_,
        std::abs(armor.xyz_in_world.z() - normal_center_z_ - normal_height_difference_) <
          std::abs(armor.xyz_in_world.z() - normal_center_z_));
  }

  configure_target();
  invalid_coast_count_ = 0;
  debug_.valid = 1;
  debug_.matches.emplace_back(target_.last_id, armor);

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

  std::vector<std::reference_wrapper<const Armor>> observations;
  observations.reserve(armors.size());
  bool visually_consistent = false;
  const auto predicted_armors = max_coast_image_error_px_ > 0 ? target_.armor_xyza_list() :
    std::vector<Eigen::Vector4d>{};
  for (auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;

    if (max_coast_image_error_px_ > 0) {
      for (const auto & predicted : predicted_armors) {
        const auto projected = solver_.reproject_armor(
          predicted.head(3), predicted[3], armor.type, armor.name);
        if (projected.size() != 4) continue;
        cv::Point2f center(0, 0);
        for (const auto & point : projected) center += point;
        center *= 0.25f;
        if (cv::norm(center - armor.center) <= max_coast_image_error_px_)
          visually_consistent = true;
      }
    }

    ++debug_.candidates;
    if (solver_.solve(armor) && valid_observation(armor)) observations.emplace_back(armor);
  }

  debug_.valid = observations.size();
  if (target_.update_frame(observations, &debug_.matches)) {
    invalid_coast_count_ = 0;
    return true;
  }
  if (!visually_consistent) return false;
  const auto & state = target_.ekf_x();
  const bool nearly_stationary = std::hypot(state[1], state[3]) < 0.15 &&
                                std::abs(state[7]) < 0.5;
  if (nearly_stationary || invalid_coast_count_ < max_spin_coast_frames_) {
    ++invalid_coast_count_;
    return true;
  }
  return false;
}

bool Tracker::valid_observation(const Armor & armor) const
{
  if (!fixed_normal_geometry_ || max_armor_height_error_ <= 0 ||
      (armor.name != ArmorName::three && armor.name != ArmorName::four &&
       armor.name != ArmorName::five))
    return true;

  const auto height = armor.xyz_in_world.z();
  const auto high_error = std::abs(height - normal_center_z_);
  const auto low_error = std::abs(height - normal_center_z_ - normal_height_difference_);
  return std::min(high_error, low_error) <= max_armor_height_error_;
}

}  // namespace auto_aim
