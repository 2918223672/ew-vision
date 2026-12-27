#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <thread>

#include "io/cboard.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2 && argc != 3) return 1;
  try {
    io::CBoard board(argv[1]);
    const auto q = board.imu_at(std::chrono::steady_clock::now());
    const bool states = argc == 3 && std::string(argv[2]) == "--states";
    if (states) {
      const Eigen::Quaterniond expected =
        Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-0.5, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(0.125, Eigen::Vector3d::UnitX());
      if (!q.coeffs().allFinite() || q.angularDistance(expected) > 1e-6) return 2;
    } else if (std::abs(q.w() - 1) > 1e-6) {
      return 2;
    }
    if (board.send({true, false, 0.25, -0.5}) != io::TrackingState::Tracking) return 5;
    if (states) {
      if (board.send({}) != io::TrackingState::Hold ||
          board.send({}, true) != io::TrackingState::Lost) return 6;
      io::Command limited{true, true, 0.25, -0.5};
      limited.pitch_limited = true;
      if (board.send(limited) != io::TrackingState::Tracking) return 7;
      if (board.send({true, true, std::numeric_limits<double>::quiet_NaN(), 1}) !=
          io::TrackingState::Hold) return 8;
      if (board.send({false, true, 1, -1}) != io::TrackingState::Hold) return 9;
    }
    std::cout << "IMU_OK" << std::endl;
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    try {
      board.imu_at(std::chrono::steady_clock::now() - std::chrono::seconds(2));
      return 3;
    } catch (const std::runtime_error & e) {
      if (std::string(e.what()) != "CBoard IMU data is stale") throw;
      std::cout << "STALE_OK" << std::endl;
    }
    try {
      board.imu_at(std::chrono::steady_clock::now());
      return 4;
    } catch (const std::runtime_error & e) {
      if (std::string(e.what()) != "CBoard IMU timeout") throw;
      std::cout << "TIMEOUT_OK" << std::endl;
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << std::endl;
    return 5;
  }
}
