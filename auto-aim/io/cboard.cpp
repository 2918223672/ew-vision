#include "cboard.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
namespace
{
uint8_t master_crc8(const uint8_t * data, size_t size)
{
  uint8_t crc = 0xff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
  }
  return crc;
}

uint16_t master_crc16(const uint8_t * data, size_t size)
{
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0);
  }
  return crc;
}
}  // namespace

CBoard::CBoard(const std::string & config_path)
: CBoard(tools::load(config_path))
{
}

CBoard::CBoard(const YAML::Node & yaml)
{
  const auto configured = tools::read<std::string>(yaml, "serial_protocol", protocol);
  if (configured != protocol)
    throw std::invalid_argument("Unsupported serial_protocol '" + configured +
                                "'. This CBoard requires " + protocol);
  if (yaml["receive_frame_size"])
    throw std::invalid_argument("Remove receive_frame_size. MasterMachine uses fixed frame formats.");
  const auto port = tools::read<std::string>(yaml, "serial_port");
  const auto baudrate = tools::read<unsigned int>(yaml, "baudrate", 115200);
  bullet_speed = tools::read<double>(yaml, "bullet_speed", 23.0);
  if (!std::isfinite(bullet_speed) || bullet_speed <= 0)
    throw std::runtime_error("bullet_speed must be positive (m/s)");
  timeout_ = std::chrono::milliseconds(tools::read<int>(yaml, "serial_timeout_ms", 1000));
  if (timeout_.count() <= 0) throw std::runtime_error("serial_timeout_ms must be positive");
  max_imu_age_ = std::chrono::milliseconds(tools::read<int>(yaml, "max_imu_age_ms", 100));
  if (max_imu_age_.count() <= 0) throw std::runtime_error("max_imu_age_ms must be positive");

  serial_ = std::make_unique<serial::Serial>(
    port, baudrate, serial::Timeout::simpleTimeout(100));
  if (!serial_->isOpen()) throw std::runtime_error("Cannot open serial port: " + port);
  running_ = true;
  receive_thread_ = std::thread(&CBoard::receive_loop, this);

  std::unique_lock<std::mutex> lock(mutex_);
  if (!received_.wait_for(lock, timeout_, [this] {
        return samples_.size() >= 2 || !running_;
      }) || samples_.size() < 2) {
    lock.unlock();
    running_ = false;
    if (receive_thread_.joinable()) receive_thread_.join();
    throw std::runtime_error("CBoard IMU startup timeout: check device and frame format");
  }
  tools::logger()->info(
    "[CBoard] MasterMachine USB IMU ready on {}, bullet speed {} m/s", port, bullet_speed);
}

CBoard::~CBoard()
{
  running_ = false;
  received_.notify_all();
  if (receive_thread_.joinable()) receive_thread_.join();
  if (serial_ && serial_->isOpen()) serial_->close();
}

void CBoard::receive_loop()
{
  std::vector<uint8_t> buffer;
  buffer.reserve(2048);
  try {
    while (running_) {
      std::array<uint8_t, 1024> incoming{};
      const auto count = std::min(serial_->available(), incoming.size());
      if (count == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      const auto n = serial_->read(incoming.data(), count);
      buffer.insert(buffer.end(), incoming.begin(), incoming.begin() + n);
      const auto timestamp = std::chrono::steady_clock::now();

      size_t i = 0;
      while (i + 4 <= buffer.size()) {
        if (buffer[i] != 0x5a) {
          ++i;
          continue;
        }
        if (master_crc8(buffer.data() + i, 3) != buffer[i + 3]) {
          ++i;
          continue;
        }
        const size_t frame_size = static_cast<size_t>(buffer[i + 1]) + 6;
        if (frame_size < 10 || frame_size > 64) {
          ++i;
          continue;
        }
        if (i + frame_size > buffer.size()) break;
        const uint16_t expected_crc = static_cast<uint16_t>(buffer[i + frame_size - 2]) |
                                      (static_cast<uint16_t>(buffer[i + frame_size - 1]) << 8);
        if (master_crc16(buffer.data() + i, frame_size - 2) != expected_crc) {
          ++i;
          continue;
        }

        // ID 0x02: yaw, pitch, roll, wyaw, wpitch, wroll; all are little-endian rad/rad/s.
        if (buffer[i + 2] == 0x02 && frame_size == 34) {
          std::array<float, 6> ypr_w{};
          std::memcpy(ypr_w.data(), buffer.data() + i + 8, sizeof(ypr_w));
          if (std::all_of(ypr_w.begin(), ypr_w.end(), [](float value) {
                return std::isfinite(value);
              })) {
            const Eigen::Quaterniond q =
              Eigen::AngleAxisd(ypr_w[0], Eigen::Vector3d::UnitZ()) *
              Eigen::AngleAxisd(ypr_w[1], Eigen::Vector3d::UnitY()) *
              Eigen::AngleAxisd(ypr_w[2], Eigen::Vector3d::UnitX());
            {
              std::lock_guard<std::mutex> lock(mutex_);
              if (!samples_.empty() && samples_.back().timestamp == timestamp)
                samples_.back().q = q;
              else
                samples_.push_back({q, timestamp});
              while (samples_.size() > 5000) samples_.pop_front();
            }
            received_.notify_all();
          }
        }
        i += frame_size;
      }
      buffer.erase(buffer.begin(), buffer.begin() + i);
    }
  } catch (const std::exception & e) {
    tools::logger()->error("[CBoard] IMU receive failed: {}", e.what());
  }
  running_ = false;
  received_.notify_all();
}

Eigen::Quaterniond CBoard::imu_at(
  std::chrono::steady_clock::time_point timestamp,
  std::chrono::steady_clock::time_point * latest_received)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!received_.wait_for(lock, timeout_, [this, timestamp] {
        return !running_ || (!samples_.empty() && samples_.back().timestamp >= timestamp);
      })) {
    throw std::runtime_error("CBoard IMU timeout");
  }
  if (!running_) throw std::runtime_error("CBoard receive thread stopped");
  if (std::chrono::steady_clock::now() - samples_.back().timestamp > max_imu_age_)
    throw std::runtime_error("CBoard IMU data is stale");
  if (latest_received) *latest_received = samples_.back().timestamp;
  while (samples_.size() > 2 && samples_[1].timestamp <= timestamp)
    samples_.pop_front();
  if (timestamp <= samples_.front().timestamp) return samples_.front().q;
  const auto & a = samples_[0];
  const auto & b = samples_[1];
  const auto span = std::chrono::duration<double>(b.timestamp - a.timestamp).count();
  const auto offset = std::chrono::duration<double>(timestamp - a.timestamp).count();
  const auto k = std::clamp(offset / span, 0.0, 1.0);
  return a.q.slerp(k, b.q).normalized();
}

std::deque<CBoard::IMUData> CBoard::take_imu_samples()
{
  std::deque<IMUData> result;
  std::lock_guard<std::mutex> lock(mutex_);
  result.swap(samples_);
  return result;
}

TrackingState CBoard::send(Command command, bool confirmed_lost) const
{
  if (!serial_ || !serial_->isOpen()) return TrackingState::SendFailed;
  const auto state = prepare_command(command, confirmed_lost);
  const float yaw = static_cast<float>(command.yaw);
  const float pitch = static_cast<float>(command.pitch);
  std::array<uint8_t, 49> packet{};
  packet[0] = 0x5a;
  packet[1] = packet.size() - 6;  // 时间戳和业务载荷，长度不含帧头和 CRC16
  packet[2] = 0x01;
  packet[3] = master_crc8(packet.data(), 3);
  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
  const uint32_t tick = static_cast<uint32_t>(now_ms);
  std::memcpy(packet.data() + 4, &tick, sizeof(tick));
  // 与电控 ID 0x01 对齐。未使用的底盘字段及独立摩擦轮请求保持为零。
  std::memcpy(packet.data() + 36, &pitch, sizeof(pitch));
  std::memcpy(packet.data() + 40, &yaw, sizeof(yaw));
  packet[44] = command.control && command.shoot ? 1 : 0;
  packet[46] = static_cast<uint8_t>(state);
  const uint16_t crc = master_crc16(packet.data(), packet.size() - 2);
  packet[47] = static_cast<uint8_t>(crc);
  packet[48] = static_cast<uint8_t>(crc >> 8);
  try {
    size_t sent = 0;
    while (sent < packet.size()) {
      const auto n = serial_->write(packet.data() + sent, packet.size() - sent);
      if (!n) throw std::runtime_error("MasterMachine USB write timeout");
      sent += n;
    }
  } catch (const std::exception & e) {
    tools::logger()->warn("[CBoard] MasterMachine USB send failed: {}", e.what());
    return TrackingState::SendFailed;
  }
  return state;
}
}  // namespace io
