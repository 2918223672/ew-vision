#include <chrono>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{display d | | 显示检测画面，按q退出}"
  "{@config-path | configs/standard3.yaml | YAML 配置文件路径}";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);
  const bool display = cli.has("display");

  tools::Exiter exiter;
  io::CBoard cboard(config_path);
  io::Camera camera(config_path);
  auto_aim::YOLO detector(config_path, display);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);

  const auto yaml = YAML::LoadFile(config_path);
  const auto tracking_test = yaml["tracking_test"];
  const auto tracking_test_value = [&tracking_test](const char * key, double fallback) {
    return tracking_test && tracking_test[key] ? tracking_test[key].as<double>() : fallback;
  };
  const bool tracking_test_enabled =
    tracking_test && tracking_test["enabled"] && tracking_test["enabled"].as<bool>();
  const double pitch_min = tracking_test_value("pitch_min_deg", -20.0) / 57.3;
  const double pitch_max = tracking_test_value("pitch_max_deg", 15.0) / 57.3;
  const double max_yaw_rate = tracking_test_value("max_yaw_rate_deg_s", 60.0) / 57.3;
  const double max_pitch_rate = tracking_test_value("max_pitch_rate_deg_s", 30.0) / 57.3;
  const double max_acquire_yaw_error =
    tracking_test_value("max_acquire_yaw_error_deg", 30.0) / 57.3;
  bool last_command_valid = false;
  io::Command last_command{false, false, 0, 0};
  std::chrono::steady_clock::time_point last_command_timestamp{};

  while (!exiter.exit()) {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    camera.read(img, timestamp);
    if (img.empty()) {
      cboard.send({false, false, 0, 0});
      continue;
    }

    try {
      const auto q = cboard.imu_at(timestamp - 1ms);
      solver.set_R_gimbal2world(q);
      auto armors = detector.detect(img);
      auto targets = tracker.track(armors, timestamp);
      if (tracking_test_enabled && tracker.state() != "tracking") targets.clear();
      const auto gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
      auto command =
        aimer.aim(targets, timestamp, cboard.bullet_speed, solver.R_gimbal2world(), true);

      if (tracking_test_enabled && command.control) {
        const double mechanical_pitch = -command.pitch;
        bool valid = mechanical_pitch >= pitch_min && mechanical_pitch <= pitch_max;
        if (valid && !last_command_valid) {
          valid = std::abs(tools::limit_rad(command.yaw - gimbal_pos[0])) <=
                  max_acquire_yaw_error;
        } else if (valid) {
          const double dt = tools::delta_time(timestamp, last_command_timestamp);
          const double yaw_step = std::abs(tools::limit_rad(command.yaw - last_command.yaw));
          const double pitch_step = std::abs(command.pitch - last_command.pitch);
          valid = dt > 0.0 && yaw_step <= max_yaw_rate * dt &&
                  pitch_step <= max_pitch_rate * dt;
        }
        if (!valid) {
          tools::logger()->warn(
            "Rejected tracking command: yaw={:.2f}deg pitch={:.2f}deg",
            command.yaw * 57.3, command.pitch * 57.3);
          tracker.reset();
          targets.clear();
          command = {false, false, 0, 0};
          last_command_valid = false;
        } else {
          last_command = command;
          last_command_timestamp = timestamp;
          last_command_valid = true;
        }
      } else if (!command.control) {
        last_command_valid = false;
      }
      command.shoot = shooter.shoot(command, aimer, targets, gimbal_pos);
      cboard.send(command);
      if (display && cv::waitKey(1) == 'q') break;
    } catch (const std::exception & e) {
      cboard.send({false, false, 0, 0});
      tools::logger()->warn("Auto aim frame skipped: {}", e.what());
    }
  }

  cboard.send({false, false, 0, 0});
  if (display) cv::destroyAllWindows();
  return 0;
}
