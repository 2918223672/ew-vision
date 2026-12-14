#include <fmt/core.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <regex>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ?  |                          | 输出命令行参数说明}"
  "{@config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{output-folder o |      assets/img_with_q   | 输出文件夹路径   }"
  "{imu             |                          | 同步采集IMU姿态（手眼标定用）}";

void prepare_output_folder(const std::string & output_folder)
{
  std::filesystem::create_directories(output_folder);
  const std::regex sample_name(R"(^[0-9]+\.(jpg|txt)$)");
  size_t removed = 0;
  for (const auto & entry : std::filesystem::directory_iterator(output_folder)) {
    if (
      entry.is_regular_file() &&
      std::regex_match(entry.path().filename().string(), sample_name)) {
      std::filesystem::remove(entry.path());
      ++removed;
    }
  }
  if (removed > 0)
    tools::logger()->info("已删除输出目录中的 {} 个旧标定样本", removed);
}

void write_q(const std::string q_path, const Eigen::Quaterniond & q)
{
  std::ofstream q_file(q_path);
  Eigen::Vector4d xyzw = q.coeffs();
  // 输出顺序为wxyz
  q_file << fmt::format("{} {} {} {}", xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  q_file.close();
}

void capture_loop(
  const std::string & config_path, const std::string & output_folder, bool capture_imu)
{
  std::unique_ptr<io::CBoard> cboard;
  if (capture_imu) cboard = std::make_unique<io::CBoard>(config_path);
  io::Camera camera(config_path);
  // 设备均初始化成功后再清理旧样本，避免启动失败时丢失数据。
  prepare_output_folder(output_folder);
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;

  int count = 0;
  while (true) {
    camera.read(img, timestamp);

    auto img_with_ypr = img.clone();
    Eigen::Quaterniond q;
    if (cboard) {
      q = cboard->imu_at(timestamp);
      Eigen::Vector3d zyx = tools::eulers(q, 2, 1, 0) * 57.3;  // degree
      tools::draw_text(img_with_ypr, fmt::format("Z {:.2f}", zyx[0]), {40, 40}, {0, 0, 255});
      tools::draw_text(img_with_ypr, fmt::format("Y {:.2f}", zyx[1]), {40, 80}, {0, 0, 255});
      tools::draw_text(img_with_ypr, fmt::format("X {:.2f}", zyx[2]), {40, 120}, {0, 0, 255});
    }

    std::vector<cv::Point2f> centers_2d;
    auto success = cv::findCirclesGrid(img, cv::Size(10, 7), centers_2d);  // 默认是对称圆点图案
    cv::drawChessboardCorners(img_with_ypr, cv::Size(10, 7), centers_2d, success);  // 显示识别结果
    cv::resize(img_with_ypr, img_with_ypr, {}, 0.5, 0.5);  // 显示时缩小图片尺寸

    // 按“s”保存图片和对应四元数，按“q”退出程序
    cv::imshow("Press s to save, q to quit", img_with_ypr);
    auto key = cv::waitKey(1);
    if (key == 'q')
      break;
    else if (key != 's')
      continue;

    // 保存图片和四元数
    count++;
    auto img_path = fmt::format("{}/{}.jpg", output_folder, count);
    cv::imwrite(img_path, img);
    if (cboard) {
      auto q_path = fmt::format("{}/{}.txt", output_folder, count);
      write_q(q_path, q);
    }
    tools::logger()->info("[{}] Saved in {}", count, output_folder);
  }

  // 离开该作用域时，camera和cboard会自动关闭
}

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  auto output_folder = cli.get<std::string>("output-folder");
  auto capture_imu = cli.has("imu");

  tools::logger()->info("默认标定板尺寸为10列7行");
  tools::logger()->info(
    capture_imu ? "同步采集IMU姿态" : "仅采集图像，不连接C板IMU");
  capture_loop(config_path, output_folder, capture_imu);

  if (capture_imu) tools::logger()->warn("注意四元数输出顺序为wxyz");

  return 0;
}
