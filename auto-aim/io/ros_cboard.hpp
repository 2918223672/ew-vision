#ifndef IO__ROS_CBOARD_HPP
#define IO__ROS_CBOARD_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <auto_aim_interfaces/msg/target.hpp>
#include <example_interfaces/msg/u_int8.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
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

  double bullet_speed;
  explicit RosCBoard(const std::string & config_path);
  ~RosCBoard();
  RosCBoard(const RosCBoard &) = delete;
  RosCBoard & operator=(const RosCBoard &) = delete;

  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);
  void send(Command command) const;

private:
  bool owns_rclcpp_context_{false};
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gimbal_pub_;
  rclcpp::Publisher<example_interfaces::msg::UInt8>::SharedPtr shoot_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;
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
