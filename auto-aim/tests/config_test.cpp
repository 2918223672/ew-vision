#include <chrono>
#include <filesystem>
#include <stdexcept>
#include <type_traits>

#include "src/tracking_guard.hpp"
#include "tasks/auto_aim/frame_processor.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace
{
void check_config(const YAML::Node & yaml)
{
  auto_aim::Solver solver(yaml);
  auto_aim::Tracker tracker(yaml, solver);
  auto_aim::Aimer aimer(yaml);
  auto_aim::Shooter shooter(yaml);
  auto_aim::TrackingGuard guard(yaml);
  if (tracker.state() != "lost" || aimer.debug_aim_point.valid || aimer.fire_command.control)
    throw std::runtime_error("Invalid initial state");
}

void expect_invalid(const YAML::Node & overrides)
{
  auto yaml = tools::load("configs/sentry_step1.yaml");
  for (const auto & entry : overrides) yaml[entry.first.as<std::string>()] = entry.second;
  try {
    check_config(yaml);
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("Invalid config accepted: " + YAML::Dump(overrides));
}
}  // namespace

int main()
{
  static_assert(std::has_virtual_destructor_v<auto_aim::YOLOBase>);
  for (const auto * path : {"configs/sentry_step1.yaml", "configs/sim.yaml", "configs/demo.yaml"})
    check_config(tools::load(path));

  for (const auto * bad :
       {"camera_matrix: [1, 2]", "R_gimbal2imubody: [0]", "t_muzzle2gimbal: [1, .nan, 2]",
        "t_muzzle2gimbal: [1, 2]", "t_muzzle2gimbal: bad", "tracking_test: {enabled: bad}",
        "tracking_test: {pitch_min_deg: .nan}", "enemy_color: unknown", "min_detect_count: 0",
        "max_frame_gap: nope", "ekf: {imm_mode_time_constant: 0}",
        "ekf: {angular_acceleration: .inf}", "ekf: {robust_single_plate_yaw: bad}",
        "tracking_test: {pitch_min_deg: 31, pitch_max_deg: 30}", "yaw_offset: .nan",
        "second_tolerance: -1"})
    expect_invalid(YAML::Load(bad));

  namespace fs = std::filesystem;
  const auto dir =
    fs::temp_directory_path() /
    ("vision-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  tools::configure_logger(dir.string());
  tools::logger()->info("log directory test");
  if (fs::is_empty(dir)) throw std::runtime_error("No log file created");
  fs::remove_all(dir);
}
