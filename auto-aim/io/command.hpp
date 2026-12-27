#ifndef IO__COMMAND_HPP
#define IO__COMMAND_HPP

#include <cmath>

namespace io
{
// MasterMachine 第 46 字节。发送失败仅用于本地日志，不上总线。
enum class TrackingState { SendFailed = -1, Lost = 0, Tracking = 1, Hold = 2 };

struct Command
{
  bool control;
  bool shoot;
  double yaw;
  double pitch;
  double yaw_vel = 0.0;
  double pitch_vel = 0.0;
  bool yaw_limited = false;
  bool pitch_limited = false;
  bool limited() const { return yaw_limited || pitch_limited; }
};

// 直连测试工具和 ROS 2 共用相同的三态和限幅规则。
inline TrackingState prepare_command(Command & command, bool confirmed_lost)
{
  if (!std::isfinite(static_cast<float>(command.yaw)) ||
      !std::isfinite(static_cast<float>(command.pitch))) {
    command = {};
    confirmed_lost = false;
  }
  if (!command.control) {
    command = {};
    return confirmed_lost ? TrackingState::Lost : TrackingState::Hold;
  }
  if (command.limited()) command.shoot = false;
  return TrackingState::Tracking;
}

}  // namespace io

#endif  // IO__COMMAND_HPP
