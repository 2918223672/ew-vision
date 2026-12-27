#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>

#include "io/ros_cboard.hpp"

// No arguments: only verify IMU reception. Synthetic commands are confined to a test namespace.
int main(int argc, char ** argv)
try {
  using namespace std::chrono_literals;
  using Clock = std::chrono::steady_clock;
  const bool test = argc == 2 && std::string(argv[1]) == "--pty";
  if (argc != 1 && !test) return 1;
  if (test) {
    const char * args[] = {"probe", "--ros-args", "-r", "__ns:=/ew_pty_test"};
    rclcpp::init(4, args);
  }
  {
    io::RosCBoard board(YAML::Load("{serial_timeout_ms: 3000, max_imu_age_ms: 100}"));
    Clock::time_point latest;
    auto q = board.imu_at(Clock::now(), &latest);
    if (!q.coeffs().allFinite() || Clock::now() - latest > 100ms) return 2;
    std::cout << "IMU_OK age_ms=" << std::chrono::duration<double, std::milli>(Clock::now() - latest).count()
              << std::endl;
    if (!test) return 0;
    const Eigen::Quaterniond expected =
      Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-0.5, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(0.125, Eigen::Vector3d::UnitX());
    if (q.angularDistance(expected) > 1e-6) return 3;
    for (const auto state : {io::TrackingState::Tracking, io::TrackingState::Hold,
                             io::TrackingState::Lost}) {
      const bool track = state == io::TrackingState::Tracking;
      const io::Command command{track, false, 0.25, -0.5};
      for (int i = 0; i < 6; ++i) {
        if (board.send(command, state == io::TrackingState::Lost) != state) return 4;
        std::this_thread::sleep_for(15ms);
      }
    }
  }
  rclcpp::shutdown();
  return 0;
} catch (const std::exception & e) {
  std::cerr << e.what() << std::endl;
  return 5;
}
