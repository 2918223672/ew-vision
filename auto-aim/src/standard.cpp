#include <algorithm>
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <iostream>
#include <map>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <system_error>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include "aim_frame_log.hpp"
#include "io/camera.hpp"
#include "io/ros_cboard.hpp"
#include "tasks/auto_aim/frame_processor.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"
#include "tracking_guard.hpp"

using namespace std::chrono_literals;

namespace
{
class CommandTelemetry
{
public:
  CommandTelemetry()
  {
    node_ = std::make_shared<rclcpp::Node>("ew_auto_aim_telemetry");
    raw_command_pub_ =
      node_->create_publisher<sensor_msgs::msg::JointState>("/auto_aim/raw_command", 10);
    cboard_command_pub_ =
      node_->create_publisher<sensor_msgs::msg::JointState>("/auto_aim/cboard_command", 10);
    gimbal_feedback_pub_ =
      node_->create_publisher<sensor_msgs::msg::JointState>("/auto_aim/gimbal_feedback", 10);
  }

  void publish_commands(const io::Command & raw, const io::Command & cboard) const
  {
    const auto stamp = node_->now();
    publish_command(raw_command_pub_, stamp, raw);
    publish_command(cboard_command_pub_, stamp, cboard);
  }

  void publish_feedback(const Eigen::Vector3d & gimbal_pos) const
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = node_->now();
    msg.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
    msg.position = {gimbal_pos[1], gimbal_pos[0]};
    gimbal_feedback_pub_->publish(msg);
  }

private:
  using JointStatePublisher = rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr;

  static void publish_command(
    const JointStatePublisher & publisher, const rclcpp::Time & stamp,
    const io::Command & command)
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = stamp;
    msg.name = {"gimbal_pitch_joint", "gimbal_yaw_joint"};
    msg.position = {command.pitch, command.yaw};
    msg.velocity = {command.pitch_vel, command.yaw_vel};
    publisher->publish(msg);
  }

  rclcpp::Node::SharedPtr node_;
  JointStatePublisher raw_command_pub_;
  JointStatePublisher cboard_command_pub_;
  JointStatePublisher gimbal_feedback_pub_;
};

void draw_aim_point(
  cv::Mat & image, const std::list<auto_aim::Armor> & armors,
  const auto_aim::Aimer & aimer, auto_aim::Solver & solver)
{
  for (const auto & armor : armors) {
    tools::draw_points(image, armor.points, {0, 255, 0});
  }

  const auto & aim_point = aimer.debug_aim_point;
  if (!aim_point.valid || !aim_point.xyza.allFinite()) return;

  const std::vector<cv::Point3f> world_points{{
    static_cast<float>(aim_point.xyza[0]), static_cast<float>(aim_point.xyza[1]),
    static_cast<float>(aim_point.xyza[2])}};
  const auto image_points = solver.world2pixel(world_points);
  if (image_points.size() != 1) return;

  tools::draw_point(image, image_points.front(), {0, 0, 255}, 6);
}
}  // namespace

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{display d | | 显示检测画面，按q退出}"
  "{@config-path | configs/sentry_step1.yaml | YAML 配置文件路径}";

int main(int argc, char * argv[])
try {
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  // OpenCV 会忽略未知选项。旧的禁发参数必须在连接设备前报错，避免误用。
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg.empty() || arg.front() != '-') continue;
    const auto option = arg.substr(0, arg.find('='));
    if (option != "-d" && option != "--display" && option != "--d" && option != "-display")
      throw std::invalid_argument("不支持的参数 " + arg + "，请在 YAML 中设置 auto_fire");
  }
  const auto config_path = cli.get<std::string>(0);
  const bool display = cli.has("display");

  // 自启、手动调试和联动采集共用同一相机和指令话题。进程退出时内核释放锁。
  const auto lock_path = "/tmp/ew-auto-aim-" + std::to_string(::getuid()) + ".lock";
  const int lock_fd = ::open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
  if (lock_fd < 0) throw std::system_error(errno, std::generic_category(), lock_path);
  if (::flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
    if (errno != EWOULDBLOCK) throw std::system_error(errno, std::generic_category(), lock_path);
    std::cerr << "自瞄已在运行。手动调试前请先停止 ew-auto-aim.service 或已有的 standard。\n";
    return 75;
  }

  const auto yaml = tools::load(config_path);
  tools::configure_logger(tools::read<std::string>(yaml, "log_directory", "logs"));
  const bool log_frames = tools::read<bool>(yaml, "log_aim_frames", false);
  tools::logger()->info(
    "[AimLog] protocol={} transport=ros2 tx_state_source=publisher auto_fire={}", io::RosCBoard::protocol,
    tools::read<bool>(yaml, "auto_fire"));

  tools::Exiter exiter;
  auto_aim::TrackingGuard guard(yaml);
  auto_aim::FrameProcessor pipeline(yaml, display);
  io::RosCBoard cboard(yaml);
  io::Camera camera(yaml);
  CommandTelemetry telemetry;

  using Clock = std::chrono::steady_clock;
  constexpr auto imu_offset = 10ms;
  if (log_frames) {
    YAML::Emitter guard_config;
    if (yaml["tracking_test"]) guard_config << YAML::Flow << yaml["tracking_test"];
    tools::logger()->info(
      "[AimLog] config={} imu_query_offset_ms={} pitch_up=negative obs_nis_init=-1 "
      "decision_speed_rad_s={} spin_threshold_rad_s={} tracking_test={}",
      config_path, -imu_offset.count(), yaml["decision_speed"].Scalar(),
      pipeline.aimer.spin_threshold(),
      guard_config.size() ? guard_config.c_str() : "disabled");
  }
  Clock::time_point timestamp{}, latest_imu{};
  io::CameraMetadata metadata;
  auto next_report = Clock::now() + 1s;
  int frames = 0;
  int missed = 0;
  std::map<std::string, int> reasons;
  std::string last_error;
  auto_aim::FrameTimings totals;
  double imu_wait_ms = 0, send_ms = 0;
  const auto report = [&] {
    const auto now = Clock::now();
    if (now < next_report) return;
    const auto age = [now](Clock::time_point time) {
      return time == Clock::time_point{} ? -1.0 : tools::delta_time(now, time) * 1e3;
    };
    const int n = std::max(frames, 1);
    std::string counts;
    for (const auto & [reason, count] : reasons) counts += fmt::format(" {}={}", reason, count);
    tools::logger()->info(
      "[Vision] frames={} missed={} frame={} device_ticks={} sdk_host_timestamp={} "
      "host_receive_steady_ns={} queue_overwrites={} frame_age_ms={:.1f} imu_age_ms={:.1f} "
      "mean_ms imu_wait={:.2f} detect={:.2f} track={:.3f} aim={:.3f} shoot={:.3f} send={:.3f}{}",
      frames, missed, metadata.frame_number, metadata.device_ticks, metadata.sdk_host_timestamp,
      std::chrono::duration_cast<std::chrono::nanoseconds>(timestamp.time_since_epoch()).count(),
      metadata.overwrites, age(timestamp), age(latest_imu), imu_wait_ms / n, totals.detection_ms / n,
      totals.tracking_ms / n, totals.aim_ms / n, totals.shoot_ms / n, send_ms / n, counts);
    if (!last_error.empty()) tools::logger()->warn("Last skipped frame: {}", last_error);
    frames = missed = 0;
    totals = {};
    imu_wait_ms = send_ms = 0;
    reasons.clear();
    last_error.clear();
    next_report = now + 1s;
  };
  const auto idle = [&](const char * reason) {
    const auto sent = cboard.send({});
    if (rclcpp::ok()) telemetry.publish_commands({}, {});
    guard.reset();
    pipeline.reset();
    if (log_frames)
      tools::logger()->trace("[AimSkip] reason={} tx_state={} out_shoot=0", reason, int(sent));
  };

  while (!exiter.exit() && rclcpp::ok()) {
    cv::Mat img;
    try {
      const bool received = camera.read_for(img, timestamp, 100ms, &metadata);
      if (!received || img.empty()) {
        ++missed;
        const char * reason = received ? "empty_frame" : "camera_timeout";
        ++reasons[reason];
        idle(reason);
        report();
        if (display && cv::waitKey(1) == 'q') break;
        continue;
      }

      const auto imu_start = Clock::now();
      const auto q = cboard.imu_at(timestamp - imu_offset, &latest_imu);
      const auto imu_end = Clock::now();
      auto result = pipeline.observe(img, timestamp, q);
      const auto * tracked = result.target;
      const auto state = pipeline.tracker.state();
      const char * frame_reason = nullptr;
      if (state != "tracking") {
        ++reasons[state];
        frame_reason = state.c_str();
        result.target = nullptr;
      }
      const auto gimbal_pos = tools::eulers(pipeline.solver.R_gimbal2world(), 2, 1, 0);
      // 即使跟踪器已丢失目标，异常姿态也只能走保持分支。
      if (!gimbal_pos.allFinite()) throw std::runtime_error("Non-finite gimbal feedback");
      telemetry.publish_feedback(gimbal_pos);
      pipeline.decide(result, timestamp, cboard.bullet_speed, gimbal_pos, true,
        [&](io::Command & command) {
          const auto track_start = tracked ? std::get<2>(tracked->identity()) : Clock::time_point{};
          if (const auto * reason = guard.apply(
                command, gimbal_pos[0], gimbal_pos[1], timestamp, track_start)) {
            ++reasons[reason];
            frame_reason = reason;
          }
        });
      telemetry.publish_commands(result.raw_command, result.command);
      const auto send_start = Clock::now();
      const auto sent = cboard.send(result.command, state == "lost");
      if (sent == io::TrackingState::SendFailed) guard.reset();
      send_ms += tools::delta_time(Clock::now(), send_start) * 1e3;
      if (log_frames) {
        // 写日志出错不能触发外层的 idle()，否则会额外发送一条空命令并清空轨迹。
        try {
          auto_aim::log_aim_frame(
            metadata.frame_number, timestamp, send_start, pipeline, result, tracked, gimbal_pos,
            frame_reason, sent);
        } catch (const std::exception & e) {
          tools::logger()->warn("[AimLog] frame={} error={}", metadata.frame_number, e.what());
        }
      }
      imu_wait_ms += tools::delta_time(imu_end, imu_start) * 1e3;
      ++frames;
      totals.detection_ms += result.timings.detection_ms;
      totals.tracking_ms += result.timings.tracking_ms;
      totals.aim_ms += result.timings.aim_ms;
      totals.shoot_ms += result.timings.shoot_ms;
      if (display) {
        auto visualization = img.clone();
        draw_aim_point(visualization, result.armors, pipeline.aimer, pipeline.solver);
        cv::resize(visualization, visualization, {}, 0.5, 0.5);
        cv::imshow("detection", visualization);
        if (cv::waitKey(1) == 'q') break;
      }
    } catch (const std::exception & e) {
      ++missed;
      ++reasons["frame_error"];
      last_error = e.what();
      idle("frame_error");
      if (log_frames) tools::logger()->trace("[AimError] error={}", last_error);
    }
    report();
  }
  idle("exit");
  if (display) cv::destroyAllWindows();
  return 0;
} catch (const std::exception & e) {
  std::cerr << "standard stopped: " << e.what() << std::endl;
  return 1;
}
