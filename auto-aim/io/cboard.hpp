#ifndef IO__CBOARD_HPP
#define IO__CBOARD_HPP

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <serial/serial.h>
#include <string>
#include <thread>

#include "io/command.hpp"

namespace io
{
class CBoard
{
public:
  static constexpr char protocol[] = "master_machine_v2";

  struct IMUData
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  double bullet_speed;
  explicit CBoard(const std::string & config_path);
  explicit CBoard(const YAML::Node & yaml);
  ~CBoard();
  CBoard(const CBoard &) = delete;
  CBoard & operator=(const CBoard &) = delete;

  Eigen::Quaterniond imu_at(
    std::chrono::steady_clock::time_point timestamp,
    std::chrono::steady_clock::time_point * latest_received = nullptr);
  // 独占采集时取走尚未读取的原始样本。不要与 imu_at 共用同一实例。
  std::deque<IMUData> take_imu_samples();
  // 空命令默认保持。仅跟踪器明确进入 lost 后才允许请求巡航。
  TrackingState send(Command command, bool confirmed_lost = false) const;

private:
  std::unique_ptr<serial::Serial> serial_;
  std::thread receive_thread_;
  std::atomic<bool> running_{false};
  std::mutex mutex_;
  std::condition_variable received_;
  std::deque<IMUData> samples_;
  std::chrono::milliseconds timeout_{1000};
  std::chrono::milliseconds max_imu_age_{100};

  void receive_loop();
};
}  // namespace io
#endif
