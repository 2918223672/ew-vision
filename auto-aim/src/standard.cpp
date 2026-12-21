#include <chrono>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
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

namespace
{
class CommandTelemetry
{
public:
  CommandTelemetry()
  {
    if (!rclcpp::ok()) {
      int argc = 0;
      char ** argv = nullptr;
      rclcpp::init(argc, argv);
      owns_rclcpp_context_ = true;
    }

    node_ = std::make_shared<rclcpp::Node>("ew_auto_aim_telemetry");
    raw_command_pub_ =
      node_->create_publisher<sensor_msgs::msg::JointState>("/auto_aim/raw_command", 10);
    cboard_command_pub_ =
      node_->create_publisher<sensor_msgs::msg::JointState>("/auto_aim/cboard_command", 10);
    gimbal_feedback_pub_ =
      node_->create_publisher<sensor_msgs::msg::JointState>("/auto_aim/gimbal_feedback", 10);
  }

  ~CommandTelemetry()
  {
    if (owns_rclcpp_context_ && rclcpp::ok()) rclcpp::shutdown();
  }

  void publish_commands(const io::Command & raw, const io::Command & cboard) const
  {
    const auto stamp = node_->now();
    publish_command(raw_command_pub_, stamp, raw);
    publish_command(cboard_command_pub_, stamp, cboard);
  }

  void publish_feedback(const Eigen::Vector3d & gimbal_pos) const
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = node_->now();
    msg.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
    msg.position = {gimbal_pos[1], gimbal_pos[0]};
    gimbal_feedback_pub_->publish(msg);
  }

private:
  using JointStatePublisher = rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr;

  static void publish_command(
    const JointStatePublisher & publisher, const rclcpp::Time & stamp,
    const io::Command & command)
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = stamp;
    msg.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
    msg.position = {command.pitch, command.yaw};
    msg.velocity = {command.pitch_vel, command.yaw_vel};
    publisher->publish(msg);
  }

  bool owns_rclcpp_context_{false};
  rclcpp::Node::SharedPtr node_;
  JointStatePublisher raw_command_pub_;
  JointStatePublisher cboard_command_pub_;
  JointStatePublisher gimbal_feedback_pub_;
};
}  // namespace

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{display d | | 显示检测画面，按q退出}"
  "{@config-path | configs/sentry_step1.yaml | YAML 配置文件路径}";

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
  CommandTelemetry telemetry;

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
      const io::Command idle_command{false, false, 0, 0};
      telemetry.publish_commands(idle_command, idle_command);
      cboard.send(idle_command);
      continue;
    }

    try {
      const auto q = cboard.imu_at(timestamp - 1ms);
      solver.set_R_gimbal2world(q);
      auto armors = detector.detect(img);
      auto targets = tracker.track(armors, timestamp);
      if (tracking_test_enabled && tracker.state() != "tracking") targets.clear();
      const auto gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
      telemetry.publish_feedback(gimbal_pos);
      auto command =
        aimer.aim(targets, timestamp, cboard.bullet_speed, solver.R_gimbal2world(), true);
      const auto raw_command = command;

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
          // 只丢弃当前帧命令，保留跟踪状态和上次有效命令用于后续限速检查。
          command = {false, false, 0, 0};
        } else {
          last_command = command;
          last_command_timestamp = timestamp;
          last_command_valid = true;
        }
      } else if (!command.control) {
        last_command_valid = false;
      }
      command.shoot = shooter.shoot(command, aimer, targets, gimbal_pos);
      telemetry.publish_commands(raw_command, command);
      cboard.send(command);
      if (display && cv::waitKey(1) == 'q') break;
    } catch (const std::exception & e) {
      const io::Command idle_command{false, false, 0, 0};
      telemetry.publish_commands(idle_command, idle_command);
      cboard.send(idle_command);
      tools::logger()->warn("Auto aim frame skipped: {}", e.what());
    }
  }

  const io::Command idle_command{false, false, 0, 0};
  telemetry.publish_commands(idle_command, idle_command);
  cboard.send(idle_command);
  if (display) cv::destroyAllWindows();
  return 0;
}
