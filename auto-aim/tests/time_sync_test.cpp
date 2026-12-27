#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "io/cboard.hpp"
#include "io/hikrobot/hikrobot.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "time_sync_self_test.hpp"
#include "tools/yaml.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

namespace
{
using Clock = std::chrono::steady_clock;
using Samples = std::vector<time_sync::Sample>;
const std::string keys =
  "{help h usage ? |                           | 输出命令行参数说明}"
  "{@config-path   | configs/sentry_step1.yaml | 配置文件路径}"
  "{output o       | logs/time_sync            | 数据输出目录}"
  "{duration t     | 30                        | 采集秒数，建议至少 15 秒}"
  "{self-test      |                           | 仅测试模拟信号，不打开相机和串口}";

int64_t to_ns(Clock::time_point timestamp)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(timestamp.time_since_epoch()).count();
}

int record(const std::string & config, const std::string & output, double duration_s)
{
  const auto yaml = tools::load(config);
  if (yaml["camera_name"].as<std::string>() != "hikrobot")
    throw std::runtime_error("该测试需要海康相机");
  const auto k = yaml["camera_matrix"].as<std::vector<double>>();
  const auto dist = yaml["distort_coeffs"].as<std::vector<double>>();
  const auto rot = yaml["R_camera2gimbal"].as<std::vector<double>>();
  if (k.size() != 9 || !(k[0] > 0 && k[4] > 0) || dist.size() != 5 || rot.size() != 9)
    throw std::runtime_error("相机内参、畸变或旋转矩阵无效");
  const cv::Matx33d intrinsics(k.data()), camera_to_gimbal(rot.data());
  const auto port = yaml["serial_port"].as<std::string>();
  if (!std::filesystem::exists(port)) throw std::runtime_error("未找到 C 板串口 " + port);

  tools::configure_logger(tools::read<std::string>(yaml, "log_directory", "logs"));
  auto log = tools::logger();
  tools::Exiter exiter;
  auto_aim::YOLO detector(yaml, false);
  io::CBoard cboard(yaml);
  // 禁止测试时自动重置 USB。相机接收时间戳仍由原海康驱动产生。
  io::HikRobot camera(
    yaml["exposure_ms"].as<double>(), yaml["gain"].as<double>(), yaml["vid_pid"].as<std::string>(),
    false);

  const auto id = std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::system_clock::now().time_since_epoch())
                    .count();
  const auto dir = std::filesystem::absolute(output) / std::to_string(id);
  if (!std::filesystem::create_directories(dir)) throw std::runtime_error("本次采集目录已存在");
  std::ofstream camera_csv(dir / "camera.csv"), imu_csv(dir / "imu.csv");
  camera_csv.exceptions(std::ios::badbit | std::ios::failbit);
  imu_csv.exceptions(std::ios::badbit | std::ios::failbit);
  camera_csv
    << std::setprecision(17)
    << "timestamp_ns,frame_index,detected,pixel_x,pixel_y,bearing_x_rad,bearing_y_rad,confidence,"
    << "frame_number,device_ticks,sdk_host_timestamp,queue_overwrites\n";
  imu_csv << std::setprecision(17) << "timestamp_ns,yaw_rad,pitch_rad,roll_rad\n";
  log->info("数据目录 {}", dir.string());

  Samples frames, imu;
  Clock::time_point start{}, timestamp{}, last_imu{};
  int index = 0;
  double next_report = 2;
  auto collect_imu = [&] {
    for (const auto & s : cboard.take_imu_samples()) {
      if (s.timestamp <= last_imu) continue;
      const auto ypr = tools::eulers(s.q, 2, 1, 0);
      if (!ypr.allFinite()) continue;
      imu_csv << to_ns(s.timestamp) << ',' << ypr[0] << ',' << ypr[1] << ',' << ypr[2] << '\n';
      imu.push_back({tools::delta_time(s.timestamp, start) * 1000, ypr[1]});
      last_imu = s.timestamp;
    }
    if (imu.empty() || Clock::now() - last_imu > 1s)
      throw std::runtime_error("IMU 断流，已停止采集");
  };

  while (!exiter.exit()) {
    cv::Mat image;
    io::CameraMetadata metadata;
    if (!camera.read_for(image, timestamp, index == 0 ? 5s : 2s, &metadata) || image.empty())
      throw std::runtime_error("海康相机取帧超时，已停止采集");
    if (index == 0) {
      start = timestamp;
      log->info("开始采集 {:.1f} 秒。请保持一块装甲板静止可见，变速上下摆动云台。", duration_s);
    }
    collect_imu();
    const double elapsed = tools::delta_time(timestamp, start);
    const auto armors = detector.detect(image, ++index);
    // 多块时不猜测哪一块是参照物，避免把换板当成俯仰运动。
    double x = NAN, y = NAN, horizontal = NAN, vertical = NAN, confidence = NAN;
    if (armors.size() == 1 && armors.front().points.size() == 4) {
      const auto & a = armors.front();
      cv::Point2d center{};
      for (const auto & p : a.points) center += cv::Point2d(p) * 0.25;
      std::vector<cv::Point2d> normalized;
      cv::undistortPoints(std::vector<cv::Point2d>{center}, normalized, intrinsics, dist);
      const auto ray = camera_to_gimbal * cv::Vec3d(normalized[0].x, normalized[0].y, 1);
      if (ray[0] > 0 && std::isfinite(ray[1]) && std::isfinite(ray[2])) {
        x = center.x;
        y = center.y;
        horizontal = std::atan2(ray[1], ray[0]);
        vertical = std::atan2(ray[2], ray[0]);
        confidence = a.confidence;
        frames.push_back({1000 * elapsed, vertical});
      }
    }
    camera_csv << to_ns(timestamp) << ',' << index << ',' << std::isfinite(vertical) << ',' << x
               << ',' << y << ',' << horizontal << ',' << vertical << ',' << confidence << ','
               << metadata.frame_number << ',' << metadata.device_ticks << ','
               << metadata.sdk_host_timestamp << ',' << metadata.overwrites << '\n';
    if (elapsed >= next_report) {
      camera_csv.flush();
      imu_csv.flush();
      log->info(
        "{:.1f}s，单板有效帧 {}/{}，IMU 样本 {}", elapsed, frames.size(), index, imu.size());
      next_report = elapsed + 2;
    }
    if (elapsed >= duration_s) break;
  }
  if (exiter.exit()) {
    log->warn("已中断采集，保留已写入的 CSV");
    return 130;
  }
  collect_imu();
  camera_csv.close();
  imu_csv.close();
  const auto result = time_sync::estimate(frames, imu);
  std::ofstream summary(dir / "result.txt");
  summary.exceptions(std::ios::badbit | std::ios::failbit);
  summary << "相机帧 " << index << "，单板有效帧 " << frames.size() << "，IMU 样本 " << imu.size()
          << "\n分段时差（相机接收时间减 IMU 接收时间，ms）";
  for (int d : result.offsets_ms) summary << ' ' << d;
  summary << '\n';
  if (!result.error.empty()) {
    summary << "结果无效，" << result.error << '\n';
    summary.close();
    log->warn("本次未得到可信时差，{}", result.error);
    return 3;
  }
  const auto range = std::minmax_element(result.offsets_ms.begin(), result.offsets_ms.end());
  const auto text = fmt::format(
    "相机相对 IMU 的有效时差中位数 {:+.1f} ms，分段范围 [{:+d}, {:+d}] ms。正值表示相机较晚。",
    result.median_ms, *range.first, *range.second);
  summary << text << '\n';
  summary.close();
  log->info("{}", text);
  return 0;
}
}  // namespace

int main(int argc, char * argv[])
try {
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  if (cli.has("self-test")) return time_sync::self_test();
  const auto config = cli.get<std::string>(0);
  const auto output = cli.get<std::string>("output");
  const auto duration = cli.get<double>("duration");
  if (!cli.check()) {
    cli.printErrors();
    return 2;
  }
  if (!std::isfinite(duration) || duration <= 0 || output.empty())
    throw std::runtime_error("采集秒数必须大于 0，输出目录不能为空");
  return record(config, output, duration);
} catch (const std::exception & e) {
  std::cerr << "时间同步测试失败，" << e.what() << '\n';
  return 2;
}
