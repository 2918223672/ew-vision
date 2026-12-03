#include "io/ros_cboard.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

#include "tools/yaml.hpp"

namespace io
{
RosCBoard::RosCBoard(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  bullet_speed = yaml["bullet_speed"].as<double>(23.0);
  if (!std::isfinite(bullet_speed) || bullet_speed <= 0)
    throw std::runtime_error("bullet_speed must be positive (m/s)");
  timeout_ = std::chrono::milliseconds(yaml["serial_timeout_ms"].as<int>(1000));
  if (timeout_.count() <= 0) throw std::runtime_error("serial_timeout_ms must be positive");
  max_imu_age_ = std::chrono::milliseconds(yaml["max_imu_age_ms"].as<int>(100));
  if (max_imu_age_.count() <= 0) throw std::runtime_error("max_imu_age_ms must be positive");

  if (!rclcpp::ok()) {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
    owns_rclcpp_context_ = true;
  }

  node_ = std::make_shared<rclcpp::Node>("ew_auto_aim");
  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    "serial/imu", rclcpp::SensorDataQoS(),
    std::bind(&RosCBoard::on_imu, this, std::placeholders::_1));
  gimbal_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>("cmd_gimbal_joint", 10);
  shoot_pub_ = node_->create_publisher<example_interfaces::msg::UInt8>("cmd_shoot", 10);
  target_pub_ = node_->create_publisher<auto_aim_interfaces::msg::Target>("tracker/target", 10);
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_thread_ = std::thread([this] { executor_->spin(); });
}

RosCBoard::~RosCBoard()
{
  if (executor_) executor_->cancel();
  if (spin_thread_.joinable()) spin_thread_.join();
  if (owns_rclcpp_context_ && rclcpp::ok()) rclcpp::shutdown();
}

void RosCBoard::on_imu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  const auto & orientation = msg->orientation;
  Eigen::Quaterniond q(orientation.w, orientation.x, orientation.y, orientation.z);
  const auto norm = q.norm();
  if (!q.coeffs().allFinite() || norm < 0.8 || norm > 1.2) return;
  q.normalize();

  {
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.push_back({q, std::chrono::steady_clock::now()});
    while (samples_.size() > 5000) samples_.pop_front();
  }
  received_.notify_all();
}

Eigen::Quaterniond RosCBoard::imu_at(std::chrono::steady_clock::time_point timestamp)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!received_.wait_for(lock, timeout_, [this, timestamp] {
        return !samples_.empty() && samples_.back().timestamp >= timestamp;
      })) {
    throw std::runtime_error("ROS CBoard IMU timeout on serial/imu");
  }
  if (std::chrono::steady_clock::now() - samples_.back().timestamp > max_imu_age_)
    throw std::runtime_error("ROS CBoard IMU data is stale");
  while (samples_.size() > 2 && samples_[1].timestamp <= timestamp)
    samples_.pop_front();
  if (timestamp <= samples_.front().timestamp) return samples_.front().q;
  const auto & a = samples_[0];
  const auto & b = samples_[1];
  const auto span = std::chrono::duration<double>(b.timestamp - a.timestamp).count();
  const auto offset = std::chrono::duration<double>(timestamp - a.timestamp).count();
  const auto k = std::clamp(offset / span, 0.0, 1.0);
  return a.q.slerp(k, b.q).normalized();
}

void RosCBoard::send(Command command) const
{
  if (!std::isfinite(command.yaw) || !std::isfinite(command.pitch))
    command = {false, false, 0, 0};

  sensor_msgs::msg::JointState gimbal;
  gimbal.header.stamp = node_->now();
  gimbal.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
  gimbal.position = {command.pitch, command.yaw};
  gimbal_pub_->publish(gimbal);

  example_interfaces::msg::UInt8 shoot;
  shoot.data = command.control && command.shoot ? 1 : 0;
  shoot_pub_->publish(shoot);

  auto_aim_interfaces::msg::Target target;
  target.header.stamp = gimbal.header.stamp;
  target.tracking = command.control;
  target_pub_->publish(target);
}
}  // namespace io
