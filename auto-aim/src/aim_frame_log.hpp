#pragma once

#include <fmt/format.h>

#include <chrono>
#include <cstdint>
#include <iterator>

#include "tasks/auto_aim/frame_processor.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
// 在发送后记录。tracked 是保护逻辑清空 frame.target 之前的轨迹，只在当前帧内使用。
inline void log_aim_frame(
  std::uint32_t frame_number, std::chrono::steady_clock::time_point timestamp,
  std::chrono::steady_clock::time_point send_time, const FrameProcessor & pipeline,
  const FrameResult & frame, const Target * tracked, const Eigen::Vector3d & gimbal,
  const char * reason, io::TrackingState sent)
{
  using namespace std::chrono;
  const auto ns = [](steady_clock::time_point t) {
    return duration_cast<nanoseconds>(t.time_since_epoch()).count();
  };
  const auto ms = [](steady_clock::duration dt) {
    return duration<double, std::milli>(dt).count();
  };
  const auto & debug = pipeline.tracker.debug();
  const auto & point = pipeline.aimer.debug_aim_point;
  const auto & prediction = pipeline.aimer.debug_prediction;
  const auto & raw = frame.raw_command;
  const auto & out = frame.command;
  constexpr double deg = 180.0 / CV_PI;

  fmt::basic_memory_buffer<char, 1024> buffer;
  auto it = std::back_inserter(buffer);
  fmt::format_to(
    it,
    "[AimFrame] frame={} t_ns={} send_delay_ms={:.2f} state={} detected={} kept={} "
    "candidates={} valid={} kept_labels=",
    frame_number, ns(timestamp), ms(send_time - timestamp), pipeline.tracker.state(),
    debug.detected, frame.armors.size(), debug.candidates, debug.valid);
  if (frame.armors.empty()) fmt::format_to(it, "-");
  const char * separator = "";
  for (const auto & armor : frame.armors) {
    fmt::format_to(it, "{}{}-{}", separator, ARMOR_NAMES[armor.name], ARMOR_TYPES[armor.type]);
    separator = ",";
  }
  fmt::format_to(it, " raw_labels=");
  if (debug.detections.empty()) fmt::format_to(it, "-");
  separator = "";
  for (const auto & d : debug.detections) {
    fmt::format_to(it, "{}{}-{}-{}/{}", separator, COLORS.at(d.color), ARMOR_NAMES.at(d.name),
                   ARMOR_TYPES.at(d.type), d.decision);
    separator = ",";
  }
  fmt::format_to(it, " obs_ids=");
  if (debug.matches.empty()) {
    fmt::format_to(it, "-");
  } else {
    // 同一行的各个列表一一对应，保留双板同框时的两次有效更新。
    for (std::size_t i = 0; i < debug.matches.size(); ++i)
      fmt::format_to(it, "{}{}", i ? "," : "", debug.matches[i].id);
    const auto values = [&](const char * key, double PlateMatch::*field, double scale = 1.0) {
      fmt::format_to(it, " {}=", key);
      for (std::size_t i = 0; i < debug.matches.size(); ++i)
        fmt::format_to(it, "{}{:.4f}", i ? "," : "", (debug.matches[i].*field) * scale);
    };
    values("obs_z_m", &PlateMatch::z_m);
    values("obs_dist_m", &PlateMatch::distance_m);
    values("obs_bearing_deg", &PlateMatch::bearing_rad, deg);
    values("obs_face_deg", &PlateMatch::face_rad, deg);
    values("obs_yaw_raw_deg", &PlateMatch::face_raw_rad, deg);
    values("obs_nis", &PlateMatch::nis);
    values("obs_face_var_scale", &PlateMatch::face_variance_scale);
  }
  if (tracked) {
    const auto & x = tracked->ekf_x();
    fmt::format_to(
      it,
      " track_ns={} name={} cx_m={:.4f} cy_m={:.4f} z_m={:.4f} vz_mps={:.4f} "
      "phase_rad={:.4f} omega_rad_s={:.4f} r_m={:.4f} dr_m={:.4f} dh_m={:.4f}",
      ns(std::get<2>(tracked->identity())), ARMOR_NAMES[tracked->name], x[0], x[2], x[4], x[5],
      x[6], x[7], x[8], x[9], x[10]);
  }
  fmt::format_to(
    it, " pre_id={} pred_id={} pred_valid={}", prediction.initial_armor_id, point.armor_id,
    int(point.valid));
  if (point.armor_id >= 0)
    fmt::format_to(
      it, " pred_x_m={:.4f} pred_y_m={:.4f} pred_z_m={:.4f}", point.xyza[0], point.xyza[1],
      point.xyza[2]);
  if (prediction.valid)
    fmt::format_to(
      it, " lead_ms={:.2f} flight_ms={:.2f} iterations={} converged={} pred_face_error_deg={:.2f}"
      " candidate_id={} spin_retained={}",
      ms(prediction.prediction_timestamp - timestamp), prediction.fly_time * 1e3,
      prediction.iterations, int(prediction.converged), prediction.face_error_rad * deg,
      point.rejected_id >= 0 ? point.rejected_id : point.armor_id, int(point.rejected_id >= 0));

  // 角度与 ROS 反馈/指令同号，pitch 向上为负。control=0 时角度不表示回零命令。
  fmt::format_to(
    it,
    " raw_control={} raw_yaw_deg={:.4f} raw_pitch_deg={:.4f} "
    "out_control={} out_yaw_deg={:.4f} out_pitch_deg={:.4f} "
    "gimbal_yaw_deg={:.4f} gimbal_pitch_deg={:.4f} reason={} "
    "tx_state={} yaw_limited={} pitch_limited={} out_shoot={} shoot_reason={}",
    int(raw.control), raw.yaw * deg, raw.pitch * deg, int(out.control), out.yaw * deg,
    out.pitch * deg, gimbal[0] * deg, gimbal[1] * deg,
    reason ? reason : (out.control ? "ok" : "no_command"), int(sent),
    int(out.yaw_limited), int(out.pitch_limited), int(out.shoot), frame.shoot_reason);
  tools::logger()->trace("{}", fmt::string_view(buffer.data(), buffer.size()));
}
}  // namespace auto_aim
