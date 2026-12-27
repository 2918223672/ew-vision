#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <utility>

namespace io
{
// 主机接收时间由 read/read_for 的 timestamp 返回。SDK 原始时钟仅用于诊断。
struct CameraMetadata
{
  std::uint32_t frame_number = 0;
  std::uint64_t device_ticks = 0;
  std::int64_t sdk_host_timestamp = 0;
  std::size_t overwrites = 0;
};

class CameraBase
{
public:
  virtual ~CameraBase() = default;
  virtual void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;
  virtual bool read_for(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp,
    std::chrono::milliseconds timeout, CameraMetadata * metadata = nullptr) = 0;
};

class Camera
{
public:
  Camera(const std::string & config_path);
  Camera(const YAML::Node & yaml);
  explicit Camera(std::unique_ptr<CameraBase> camera) : camera_(std::move(camera))
  {
    if (!camera_) throw std::invalid_argument("Camera backend is required");
  }
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  bool read_for(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp,
    std::chrono::milliseconds timeout, CameraMetadata * metadata = nullptr)
  {
    return camera_->read_for(img, timestamp, timeout, metadata);
  }

private:
  std::unique_ptr<CameraBase> camera_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP
