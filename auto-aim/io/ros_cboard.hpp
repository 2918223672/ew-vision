#ifndef IO__ROS_CBOARD_HPP
#define IO__ROS_CBOARD_HPP

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <auto_aim_interfaces/msg/vision_command.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <string>
#include <thread>

#include "io/command.hpp"

namespace io
{
class RosCBoard
{
public:
  struct IMUData
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  static constexpr char protocol[] = "master_machine_v2";
  double bullet_speed;
  explicit RosCBoard(const YAML::Node & yaml);
  explicit RosCBoard(const std::string & config_path);
  ~RosCBoard();
  RosCBoard(const RosCBoard &) = delete;
  RosCBoard & operator=(const RosCBoard &) = delete;

  Eigen::Quaterniond imu_at(
    std::chrono::steady_clock::time_point timestamp,
    std::chrono::steady_clock::time_point * latest_received = nullptr);
  TrackingState send(Command command, bool confirmed_lost = false) const;

private:
  bool owns_rclcpp_context_{false};
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  using VisionCommand = auto_aim_interfaces::msg::VisionCommand;
  rclcpp::Publisher<VisionCommand>::SharedPtr command_pub_;
  std::thread spin_thread_;
  std::mutex mutex_;
  std::condition_variable received_;
  std::deque<IMUData> samples_;
  std::chrono::milliseconds timeout_{1000};
  std::chrono::milliseconds max_imu_age_{100};

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg);
};
}  // namespace io

#endif  // IO__ROS_CBOARD_HPP
