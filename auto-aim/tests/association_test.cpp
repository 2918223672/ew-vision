#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <list>
#include <stdexcept>
#include <string>

#include "src/aim_frame_log.hpp"
#include "src/tracking_guard.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace
{
using namespace auto_aim;
using namespace std::chrono_literals;

void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

// 四板半径均为 20 cm。只模拟角点，不需要相机或串口。
Armor plate(const Solver & solver, double degrees, float shear = 0, double cx = 3, double z = 0)
{
  const double yaw = degrees * CV_PI / 180;
  const Eigen::Vector3d xyz{cx - 0.2 * std::cos(yaw), -0.2 * std::sin(yaw), z};
  auto points = solver.reproject_armor(xyz, yaw, small, three);
  for (int i = 0; i < 4; ++i) points[i].x += i < 2 ? shear : -shear;
  Armor armor(10, 1.f, cv::boundingRect(points), points);
  armor.center_norm = {armor.center.x / 1440.f, armor.center.y / 1080.f};
  armor.xyz_in_world = xyz;
  armor.ypd_in_world = tools::xyz2ypd(xyz);
  armor.ypr_in_world = {yaw, 15 * CV_PI / 180, 0};
  return armor;
}

void check_tracking(const YAML::Node & yaml, Solver & solver)
{
  const auto start = std::chrono::steady_clock::now();
  for (int direction : {-1, 1}) {
    Tracker tracker(yaml, solver);
    for (int i = 0; i <= 6; ++i) {
      const double yaw = direction * (i * 15 - (i >= 4 ? 90 : 0));
      std::list<Armor> frame{plate(solver, yaw)};
      const auto * target = tracker.track(frame, start + i * 41500us);
      check(
        target && target->ekf().recent_nis_failures.size() == static_cast<std::size_t>(i),
        "Clean observation lost");
      const int expected = i < 4 ? 0 : (direction > 0 ? 3 : 1);
      check(target->last_id == expected, "Incorrect plate during a real switch");
      const auto & matches = tracker.debug().matches;
      check(
        matches.size() == 1 && matches.front().id == expected &&
          matches.front().z_m == frame.front().xyz_in_world.z() &&
          matches.front().nis == (i ? target->ekf().last_nis : -1),
        "Frame diagnostics lost the associated plate or reused old measurements");
      if (i == 0) {
        const auto & P = target->ekf().P;
        check(
          P(8, 8) > 0 && P(8, 8) <= 0.01 && P(9, 9) > 0 && P(9, 9) <= 0.01,
          "Unexpected initial radius uncertainty");
      }
    }
  }

  // 同一块板的中间帧上下角点反向偏移，下一帧不能被错误关联到邻板。
  Tracker tracker(yaml, solver);
  std::list<Armor> first{plate(solver, 0)}, middle{plate(solver, 15, 4)}, last{plate(solver, 30)};
  check(tracker.track(first, start), "Initialization failed");
  check(tracker.track(middle, start + 41500us), "Middle frame lost");
  const auto * target = tracker.track(last, start + 83000us);
  check(
    target && tracker.state() == "tracking" && !target->jumped &&
      target->ekf().recent_nis_failures.size() == 2 && target->ekf_x()[7] > 0,
    "Corner error caused a false switch, reset or reversed spin");

  std::list<Armor> both{plate(solver, 45), plate(solver, -45), plate(solver, 45)};
  target = tracker.track(both, start + 124500us);
  check(
    target && target->jumped && target->ekf().recent_nis_failures.size() == 4,
    "Tracker must use two distinct plates exactly once");
  const auto & debug = tracker.debug();
  check(
    debug.detected == 3 && debug.candidates == 3 && debug.valid == 3 &&
      debug.matches.size() == 2 && debug.matches[0].id != debug.matches[1].id,
    "Frame diagnostics must preserve both plates and exclude the duplicate");
  std::list<Armor> empty;
  check(
    tracker.track(empty, start + 166000us) && tracker.state() == "temp_lost" &&
      debug.detected == 0 && debug.valid == 0 && debug.matches.empty(),
    "A frame without measurements inherited the previous plate IDs");
}

void check_spinning_plates(const YAML::Node & yaml, Solver & solver)
{
  const auto start = std::chrono::steady_clock::now();
  // 约 24 Hz、4.73 rad/s，四块同号装甲板高低交替。
  for (int direction : {-1, 1}) {
    Tracker tracker(yaml, solver);
    Aimer aimer(yaml);
    int last = -1, switches = 0;
    for (int i = 0; i < 128; ++i) {
      const auto t = start + i * 41500us;
      std::list<Armor> frame;
      for (int j = 0; j < 4; ++j) {
        const double yaw = std::remainder(direction * (i * 11.25 - j * 90.), 360.);
        if (std::abs(yaw) > 60) continue;
        frame.emplace_back(plate(solver, yaw, 0, 1.95, j % 2 ? -0.20 : -0.15));
      }
      const auto * target = tracker.track(frame, t);
      check(target && std::get<2>(target->identity()) == start && target->name == three &&
              tracker.state() == (i ? "tracking" : "detecting"),
            "Spin interrupted tracking or changed the track identity");
      const auto & matches = tracker.debug().matches;
      check(matches.size() == frame.size(), "Dropped a real observation at transition");
      if (!i) continue;
      const auto cmd = aimer.aim(target, t, 20, Eigen::Matrix3d::Identity(), false);
      const int id = aimer.debug_aim_point.armor_id;
      check(cmd.control && id >= 0, "Spin lost the aim command");
      if (last >= 0 && id != last) {
        check(id == (last + 4 - direction) % 4, "Reversed or skipped a plate during spin");
        ++switches;
      }
      last = id;
    }
    check(switches == 16, "Expected four complete rotations");
  }

  Tracker tracker(yaml, solver);
  std::list<Armor> first{plate(solver, 0)}, second{plate(solver, 0)}, third{plate(solver, 0)};
  third.front().name = four;
  tracker.track(first, start);
  tracker.track(second, start + 40ms);
  tracker.track(third, start + 80ms);
  check(tracker.state() == "temp_lost" && tracker.debug().matches.empty(),
        "Another vehicle number entered the same track");
}

void check_single_plate_yaw(const YAML::Node & yaml, Solver & solver)
{
  const auto start = std::chrono::steady_clock::now();
  for (int direction : {-1, 1}) {
    Tracker tracker(yaml, solver);
    const Target * track = nullptr;
    for (int i = 0; i < 8; ++i) {
      std::list<Armor> frame;
      for (double angle : {i * 11.25, i * 11.25 - 90})
        if (std::abs(angle) <= 60) frame.emplace_back(plate(solver, direction * angle));
      track = tracker.track(frame, start + i * 41500us);
      check(track, "Lost track while preparing the spin test");
    }
    check(track->jumped && direction * track->ekf_x()[7] > 3, "Spin was not established");
    auto predicted = *track;
    predicted.predict(0.0415);
    auto normal = predicted, robust = predicted;
    normal.set_single_plate_spin_threshold(0);
    auto ambiguous = plate(solver, 0);
    ambiguous.ypr_in_world[0] = -direction * 32 * CV_PI / 180;
    std::vector<PlateMatch> matches;
    check(normal.update(ambiguous) && robust.update_frame({ambiguous, ambiguous}, &matches) &&
            matches.size() == 1 && matches[0].face_variance_scale > 1 &&
            matches[0].face_variance_scale <= 4 && matches[0].nis == normal.ekf().last_nis,
          "Single-plate yaw outlier was not downweighted or changed nominal NIS");
    const double prior = predicted.ekf_x()[7];
    check(std::abs(robust.ekf_x()[7] - prior) < std::abs(normal.ekf_x()[7] - prior) &&
            robust.ekf_x()[7] != prior,
          "Yaw outlier was ignored entirely or still caused the full speed jump");
    auto clean = predicted;
    const auto front = plate(solver, 0);
    check(clean.update_frame({front}, &matches) && matches.size() == 1 &&
            matches[0].face_variance_scale == 1,
          "Normal observation was downweighted");

    // 真实减速后反转，连续有效观测必须能把角速度拉过零点。
    auto reversing = *track;
    for (double angle : {-3., 1., 2., 1., -3., -10., -20., -31., -42., -53.}) {
      reversing.predict(0.0415);
      check(reversing.update(plate(solver, direction * angle)) && !reversing.diverged(),
            "Real reversal lost the observed plate");
    }
    check(direction * reversing.ekf_x()[7] < -2, "Yaw weighting masked a real reversal");
  }
}

void check_frame_log(const YAML::Node & yaml)
{
  namespace fs = std::filesystem;
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  const auto dir = fs::temp_directory_path() /
    ("aim-log-test-" + std::to_string(start.time_since_epoch().count()));
  tools::configure_logger(dir.string());
  FrameProcessor processor(yaml);
  TrackingGuard guard(yaml);
  const Eigen::Vector3d gimbal(0, -CV_PI / 180, 0);
  FrameResult frame;
  for (int i = 0; i < 3; ++i) {
    frame.armors = {plate(processor.solver, 15 * i)};
    frame.target = processor.tracker.track(frame.armors, start + i * 41500us);
  }
  const auto t = start + 124500us;
  frame.armors = {plate(processor.solver, 45), plate(processor.solver, -45)};
  frame.target = processor.tracker.track(frame.armors, t);
  const auto & matches = processor.tracker.debug().matches;
  check(frame.target && matches.size() == 2, "Missing dual-plate frame");
  const auto ids = fmt::format("obs_ids={},{} ", matches[0].id, matches[1].id);
  io::Command prior{true, false, 0.25, 0};
  check(!guard.apply(prior, 0.25, 0, t - 1ms, start), "Invalid rate reference");
  const char * reason = nullptr;
  processor.decide(frame, t, 20, gimbal, false, [&](io::Command & command) {
    reason = guard.apply(command, gimbal[0], gimbal[1], t, start);
  });
  log_aim_frame(10, t, t + 12ms, processor, frame, frame.target, gimbal, reason,
                io::TrackingState::Tracking);
  const auto raw = fmt::format(
    "raw_control=1 raw_yaw_deg={:.4f} raw_pitch_deg={:.4f} out_control=1",
    frame.raw_command.yaw * 180 / CV_PI, frame.raw_command.pitch * 180 / CV_PI);

  frame = {};
  auto wrong_color = plate(processor.solver, 0);
  wrong_color.color = blue;
  auto station = plate(processor.solver, 0);
  station.name = outpost;
  auto both = station;
  both.color = extinguish;
  frame.armors = {wrong_color, station, both};
  const auto * coast = processor.tracker.track(frame.armors, t + 40ms);
  processor.decide(frame, t + 40ms, 20, gimbal, false);
  log_aim_frame(11, t + 40ms, t + 50ms, processor, frame, coast, gimbal, "temp_lost",
                io::TrackingState::Hold);
  processor.tracker.track(frame.armors, t + 80ms);
  check(processor.tracker.debug().detections.empty(), "Filter diagnostics leaked into next frame");
  tools::logger()->info("frame log test complete");
  std::ifstream log(fs::directory_iterator(dir)->path());
  std::string line, blocked, lost;
  while (std::getline(log, line)) {
    if (line.find("[AimFrame] frame=10 ") != std::string::npos) blocked = line;
    if (line.find("[AimFrame] frame=11 ") != std::string::npos) lost = line;
  }
  fs::remove_all(dir);
  check(
    blocked.find("send_delay_ms=12.00 state=tracking") != std::string::npos &&
      blocked.find(ids) != std::string::npos && blocked.find("obs_z_m=") != std::string::npos &&
      blocked.find("kept_labels=three-small,three-small") != std::string::npos &&
      blocked.find("obs_face_var_scale=1.0000,1.0000") != std::string::npos &&
      blocked.find("candidate_id=") != std::string::npos &&
      blocked.find("spin_retained=0") != std::string::npos &&
      blocked.find("pred_face_error_deg=") != std::string::npos &&
      blocked.find(" pre_id=") != std::string::npos && blocked.find(" pred_id=") != std::string::npos &&
      blocked.find(" pred_id=-1") == std::string::npos && blocked.find(raw) != std::string::npos &&
      blocked.find("gimbal_pitch_deg=-1.0000 reason=rate_limited tx_state=1 yaw_limited=1") !=
        std::string::npos && blocked.find("out_shoot=0 shoot_reason=limited") != std::string::npos,
    "Missing observation, prediction, feedback or limited command in log");
  check(
    lost.find("state=temp_lost") != std::string::npos &&
      lost.find("detected=3 kept=0 candidates=0 valid=0") != std::string::npos &&
      lost.find("raw_labels=blue-three-small/color,red-outpost-small/outpost,"
                "extinguish-outpost-small/color+outpost") != std::string::npos &&
      lost.find("obs_ids=- track_ns=") != std::string::npos &&
      lost.find("spin_retained=") == std::string::npos &&
      lost.find("obs_face_var_scale=") == std::string::npos &&
      lost.find("pre_id=-1 pred_id=-1 pred_valid=0 raw_control=0") != std::string::npos &&
      lost.find("reason=temp_lost tx_state=2 yaw_limited=0 pitch_limited=0 out_shoot=0 shoot_reason=no_target") !=
        std::string::npos,
    "Log retained an old plate or command during temporary loss");
}

void check_frame_matching(const Solver & solver)
{
  const auto front = plate(solver, 30);
  const auto side = plate(solver, -60);
  const auto duplicate = plate(solver, 15);
  auto invalid = front;
  invalid.ypr_in_world[0] = std::numeric_limits<double>::quiet_NaN();
  Target reference(front, {}, 0.2, 4, Eigen::VectorXd::Ones(11));
  reference.set_spatial_association(0.25, 0.15, 1.4);
  auto forward = reference, reverse = reference, repeated = reference;
  check(
    repeated.update_frame({duplicate, front}) && !repeated.jumped &&
      repeated.ekf().recent_nis_failures.size() == 1 &&
      repeated.ekf_x().isApprox(reference.ekf_x()),
    "Duplicate detection was assigned to a neighboring plate");
  check(
    reference.update_frame({front, side}) &&
      forward.update_frame({duplicate, invalid, side, front}) &&
      reverse.update_frame({front, side, invalid, duplicate}),
    "Valid pair rejected");
  for (const auto * t : {&forward, &reverse}) {
    check(
      t->ekf().recent_nis_failures.size() == 2 && t->jumped &&
        t->ekf_x().isApprox(reference.ekf_x()) && t->ekf().P.isApprox(reference.ekf().P),
      "Repeated plate or input order affected the posterior");
  }

  const auto zero = plate(solver, 0);
  Target gated(zero, {}, 0.2, 4, Eigen::VectorXd::Ones(11));
  gated.set_spatial_association(0.25, 0.15, 1.4);
  const auto prior = gated.ekf_x();
  auto reversed = zero;
  reversed.ypr_in_world[0] = CV_PI;
  check(!gated.update(reversed), "Impossible yaw accepted");
  auto offset = zero;
  offset.xyz_in_world.y() += 0.4;
  offset.ypd_in_world = tools::xyz2ypd(offset.xyz_in_world);
  check(
    !gated.update(offset) && gated.ekf_x() == prior && !gated.jumped &&
      gated.ekf().recent_nis_failures.empty(),
    "A lateral outlier entered the filter");
  offset.xyz_in_world = zero.xyz_in_world + Eigen::Vector3d(0.4, 0, 0);
  offset.ypd_in_world = tools::xyz2ypd(offset.xyz_in_world);
  check(gated.update(offset) && gated.last_id == 0, "Valid depth error rejected");
}
}  // namespace

int main()
{
  auto yaml = tools::load("configs/sentry_step1.yaml");
  yaml["enemy_color"] = "red";
  Solver solver(yaml);
  check_tracking(yaml, solver);
  check_spinning_plates(yaml, solver);
  check_single_plate_yaw(yaml, solver);
  check_frame_matching(solver);
  // 下方检查的迭代预测日志字段仅由逐板跟踪模式输出。
  yaml["spin_center_aim"] = false;
  check_frame_log(yaml);
}
