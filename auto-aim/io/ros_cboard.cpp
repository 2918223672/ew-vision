#include "io/ros_cboard.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
RosCBoard::RosCBoard(const std::string & config_path) : RosCBoard(tools::load(config_path)) {}

RosCBoard::RosCBoard(const YAML::Node & yaml)
{
  if (tools::read<std::string>(yaml, "serial_protocol", protocol) != protocol ||
      yaml["receive_frame_size"])
    throw std::invalid_argument("ROS USB bridge requires master_machine_v2 with fixed frame sizes");
  bullet_speed = tools::read<double>(yaml, "bullet_speed", 23.0);
  if (!std::isfinite(bullet_speed) || bullet_speed <= 0)
    throw std::runtime_error("bullet_speed must be positive (m/s)");
  timeout_ = std::chrono::milliseconds(tools::read<int>(yaml, "serial_timeout_ms", 1000));
  if (timeout_.count() <= 0) throw std::runtime_error("serial_timeout_ms must be positive");
  max_imu_age_ = std::chrono::milliseconds(tools::read<int>(yaml, "max_imu_age_ms", 100));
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
  command_pub_ = node_->create_publisher<VisionCommand>("auto_aim/vision_command", 1);
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  // 在启动相机之前确认有双向链路。旧桥只发 IMU，不能接收新命令。
  const auto deadline = std::chrono::steady_clock::now() + timeout_;
  while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
    executor_->spin_some();
    if (samples_.size() >= 2 && command_pub_->get_subscription_count() != 0 &&
        std::chrono::steady_clock::now() - samples_.back().timestamp < max_imu_age_) {
      tools::logger()->info("[RosCBoard] /serial/imu -> vision -> /auto_aim/vision_command ready");
      spin_thread_ = std::thread([this] { executor_->spin(); });
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const bool no_bridge = command_pub_->get_subscription_count() == 0;
  if (owns_rclcpp_context_ && rclcpp::ok()) rclcpp::shutdown();
  throw std::runtime_error(no_bridge ?
    "No subscriber for /auto_aim/vision_command. Check eee-serial.service and ROS_DOMAIN_ID" :
    "No fresh IMU samples on /serial/imu. Check the USB bridge");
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
    const auto & stamp = msg->header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) return;
    const auto age = std::chrono::nanoseconds(
      node_->now().nanoseconds() - rclcpp::Time(stamp).nanoseconds());
    if (age.count() < 0 || age >= max_imu_age_) return;
    const auto received = std::chrono::steady_clock::now() - age;
    if (!samples_.empty() && received <= samples_.back().timestamp) return;
    if (!samples_.empty() && received - samples_.back().timestamp >= max_imu_age_)
      samples_.clear();  // 断线前后的姿态不能拿来插值
    samples_.push_back({q, received});
    while (samples_.size() > 5000) samples_.pop_front();
  }
  received_.notify_all();
}

Eigen::Quaterniond RosCBoard::imu_at(
  std::chrono::steady_clock::time_point timestamp,
  std::chrono::steady_clock::time_point * latest_received)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!received_.wait_for(lock, timeout_, [this, timestamp] {
        return samples_.size() >= 2 && samples_.back().timestamp >= timestamp;
      })) {
    throw std::runtime_error("ROS CBoard IMU timeout on serial/imu");
  }
  if (std::chrono::steady_clock::now() - samples_.back().timestamp > max_imu_age_)
    throw std::runtime_error("ROS CBoard IMU data is stale");
  if (timestamp < samples_.front().timestamp && samples_.front().timestamp - timestamp > max_imu_age_)
    throw std::runtime_error("Camera frame predates available ROS IMU samples");
  if (latest_received) *latest_received = samples_.back().timestamp;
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

TrackingState RosCBoard::send(Command command, bool confirmed_lost) const
{
  static_assert(static_cast<int>(TrackingState::Tracking) == VisionCommand::TRACKING &&
                static_cast<int>(TrackingState::Hold) == VisionCommand::HOLD &&
                static_cast<int>(TrackingState::Lost) == VisionCommand::LOST);
  if (!rclcpp::ok() || command_pub_->get_subscription_count() == 0)
    return TrackingState::SendFailed;

  const auto state = prepare_command(command, confirmed_lost);
  VisionCommand msg;
  msg.stamp_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  msg.state = static_cast<uint8_t>(state);
  msg.pitch = static_cast<float>(command.pitch);
  msg.yaw = static_cast<float>(command.yaw);
  msg.fire = command.control && command.shoot;
  try {
    command_pub_->publish(msg);
  } catch (const std::exception & e) {
    tools::logger()->warn("[RosCBoard] publish failed: {}", e.what());
    return TrackingState::SendFailed;
  }
  return state;  // 已发布到 ROS 2，不代表收到电控确认
}
}  // namespace io
