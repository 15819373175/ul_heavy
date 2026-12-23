#include "ul_bcp_bridge/bcp_codec.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ul_bcp
{
namespace
{

void append_i32_le(std::vector<std::uint8_t> & bytes, std::int32_t value)
{
  const auto raw = static_cast<std::uint32_t>(value);
  bytes.push_back(static_cast<std::uint8_t>(raw & 0xFFU));
  bytes.push_back(static_cast<std::uint8_t>((raw >> 8U) & 0xFFU));
  bytes.push_back(static_cast<std::uint8_t>((raw >> 16U) & 0xFFU));
  bytes.push_back(static_cast<std::uint8_t>((raw >> 24U) & 0xFFU));
}

void append_u32_le(std::vector<std::uint8_t> & bytes, std::uint32_t value)
{
  bytes.push_back(static_cast<std::uint8_t>(value & 0xFFU));
  bytes.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
  bytes.push_back(static_cast<std::uint8_t>((value >> 16U) & 0xFFU));
  bytes.push_back(static_cast<std::uint8_t>((value >> 24U) & 0xFFU));
}

void append_u16_le(std::vector<std::uint8_t> & bytes, std::uint16_t value)
{
  bytes.push_back(static_cast<std::uint8_t>(value & 0xFFU));
  bytes.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
}

void append_i16_le(std::vector<std::uint8_t> & bytes, std::int16_t value)
{
  append_u16_le(bytes, static_cast<std::uint16_t>(value));
}

std::int32_t read_i32_le(const std::vector<std::uint8_t> & bytes, std::size_t offset)
{
  const std::uint32_t raw =
    static_cast<std::uint32_t>(bytes.at(offset)) |
    (static_cast<std::uint32_t>(bytes.at(offset + 1U)) << 8U) |
    (static_cast<std::uint32_t>(bytes.at(offset + 2U)) << 16U) |
    (static_cast<std::uint32_t>(bytes.at(offset + 3U)) << 24U);
  return static_cast<std::int32_t>(raw);
}

std::uint32_t read_u32_le(const std::vector<std::uint8_t> & bytes, std::size_t offset)
{
  return
    static_cast<std::uint32_t>(bytes.at(offset)) |
    (static_cast<std::uint32_t>(bytes.at(offset + 1U)) << 8U) |
    (static_cast<std::uint32_t>(bytes.at(offset + 2U)) << 16U) |
    (static_cast<std::uint32_t>(bytes.at(offset + 3U)) << 24U);
}

std::uint16_t read_u16_le(const std::vector<std::uint8_t> & bytes, std::size_t offset)
{
  return static_cast<std::uint16_t>(bytes.at(offset)) |
         static_cast<std::uint16_t>(static_cast<std::uint16_t>(bytes.at(offset + 1U)) << 8U);
}

std::int16_t read_i16_le(const std::vector<std::uint8_t> & bytes, std::size_t offset)
{
  return static_cast<std::int16_t>(read_u16_le(bytes, offset));
}

std::int32_t scaled_truncating(double value, double scale)
{
  if (!std::isfinite(value)) {
    return 0;
  }
  const double scaled = value * scale;
  if (scaled >= static_cast<double>(std::numeric_limits<std::int32_t>::max())) {
    return std::numeric_limits<std::int32_t>::max();
  }
  if (scaled <= static_cast<double>(std::numeric_limits<std::int32_t>::min())) {
    return std::numeric_limits<std::int32_t>::min();
  }
  // static_cast intentionally matches Python int(): truncate toward zero.
  return static_cast<std::int32_t>(scaled);
}

std::pair<std::uint8_t, std::uint8_t> checksums(
  const std::uint8_t * data, std::size_t size)
{
  std::uint8_t sum_check = 0;
  std::uint8_t add_check = 0;
  for (std::size_t i = 0; i < size; ++i) {
    sum_check = static_cast<std::uint8_t>(sum_check + data[i]);
    add_check = static_cast<std::uint8_t>(add_check + sum_check);
  }
  return {sum_check, add_check};
}

}  // namespace

std::vector<std::uint8_t> Codec::encode_frame(
  std::uint8_t id, const std::vector<std::uint8_t> & payload,
  std::uint8_t destination)
{
  if (payload.size() > kMaxPayloadLength || payload.size() > 0xFFU) {
    throw std::length_error("BCP payload exceeds configured maximum");
  }

  std::vector<std::uint8_t> frame;
  frame.reserve(4U + payload.size() + 2U);
  frame.push_back(kHead);
  frame.push_back(destination);
  frame.push_back(id);
  frame.push_back(static_cast<std::uint8_t>(payload.size()));
  frame.insert(frame.end(), payload.begin(), payload.end());

  const auto [sum_check, add_check] = checksums(frame.data(), frame.size());
  frame.push_back(sum_check);
  frame.push_back(add_check);
  return frame;
}

std::vector<std::uint8_t> Codec::encode_chassis_command(const ChassisCommand & command)
{
  constexpr double kScale = 10000.0;
  std::vector<std::uint8_t> payload;
  payload.reserve(24U);
  append_i32_le(payload, scaled_truncating(command.linear_x, kScale));
  append_i32_le(payload, scaled_truncating(-command.linear_y, kScale));
  append_i32_le(payload, scaled_truncating(command.linear_z, kScale));
  append_i32_le(payload, scaled_truncating(command.angular_x, kScale));
  append_i32_le(payload, scaled_truncating(command.angular_y, kScale));
  append_i32_le(payload, scaled_truncating(-command.angular_z, kScale));
  return encode_frame(kIdChassisCommand, payload);
}

std::vector<std::uint8_t> Codec::encode_vision_command(const VisionCommand & command)
{
  std::vector<std::uint8_t> payload;
  payload.reserve(17U);
  const std::uint8_t vision_mode = static_cast<std::uint8_t>(command.mode) |
    (command.spin_target ? kVisionSpinTargetBit : 0U);
  payload.push_back(vision_mode);
  append_i32_le(payload, command.yaw_mdeg);
  append_i32_le(payload, command.yaw_velocity_mdeg_s);
  append_i32_le(payload, command.yaw_acceleration_mdeg_s2);
  append_i32_le(payload, command.pitch_mdeg);
  return encode_frame(kIdVisionCommand, payload);
}

std::vector<std::uint8_t> Codec::encode_chassis_odometry_provisional(
  const ChassisOdometryRaw & odometry)
{
  std::vector<std::uint8_t> payload;
  payload.reserve(24U);
  append_i32_le(payload, odometry.velocity_x);
  append_i32_le(payload, odometry.velocity_y);
  append_i32_le(payload, odometry.angular_velocity);
  append_i32_le(payload, odometry.position_x);
  append_i32_le(payload, odometry.position_y);
  append_i32_le(payload, odometry.yaw);
  return encode_frame(kIdChassisOdometry, payload);
}

std::vector<std::uint8_t> Codec::encode_chassis_imu(const ChassisImuRaw & imu)
{
  std::vector<std::uint8_t> payload;
  payload.reserve(36U);
  append_i32_le(payload, imu.yaw_deg_scaled);
  append_i32_le(payload, imu.pitch_deg_scaled);
  append_i32_le(payload, imu.roll_deg_scaled);
  append_i32_le(payload, imu.gyro_x_scaled);
  append_i32_le(payload, imu.gyro_y_scaled);
  append_i32_le(payload, imu.gyro_z_scaled);
  append_i32_le(payload, imu.accel_x_scaled);
  append_i32_le(payload, imu.accel_y_scaled);
  append_i32_le(payload, imu.accel_z_scaled);
  return encode_frame(kIdChassisImu, payload);
}

std::vector<std::uint8_t> Codec::encode_generic_imu(const GenericImuRaw & imu)
{
  std::vector<std::uint8_t> payload;
  append_i32_le(payload, imu.yaw);
  append_i32_le(payload, imu.pitch);
  append_i32_le(payload, imu.roll);
  return encode_frame(kIdGenericImu, payload);
}

std::vector<std::uint8_t> Codec::encode_chassis_command_feedback(
  const ChassisCommandFeedbackRaw & feedback)
{
  std::vector<std::uint8_t> payload;
  append_i32_le(payload, feedback.velocity_x);
  append_i32_le(payload, feedback.velocity_y);
  append_i32_le(payload, feedback.angular_velocity);
  return encode_frame(kIdChassisCommandFeedback, payload);
}

std::vector<std::uint8_t> Codec::encode_keyboard_data(const KeyboardData & data)
{
  std::vector<std::uint8_t> payload;
  append_u16_le(payload, data.bits);
  return encode_frame(kIdKeyboardData, payload);
}

std::vector<std::uint8_t> Codec::encode_robot_command(const RobotCommandRaw & command)
{
  std::vector<std::uint8_t> payload;
  append_i32_le(payload, command.target_x);
  append_i32_le(payload, command.target_y);
  append_i32_le(payload, command.target_z);
  payload.push_back(command.keyboard_command);
  append_u16_le(payload, command.target_robot_id);
  return encode_frame(kIdRobotCommand, payload);
}

std::vector<std::uint8_t> Codec::encode_client_map_command(
  const ClientMapCommandRaw & command)
{
  std::vector<std::uint8_t> payload;
  append_u16_le(payload, command.target_robot_id);
  append_u32_le(payload, command.target_x);
  append_u32_le(payload, command.target_y);
  return encode_frame(kIdClientMapCommand, payload);
}

std::vector<std::uint8_t> Codec::encode_voice_control(const VoiceControlRaw & command)
{
  std::vector<std::uint8_t> payload;
  append_i32_le(payload, command.velocity_x);
  append_i32_le(payload, command.velocity_y);
  append_i32_le(payload, command.angular_velocity);
  return encode_frame(kIdVoiceControl, payload);
}

std::vector<std::uint8_t> Codec::encode_legacy_shooter(const LegacyShooterRaw & shooter)
{
  std::vector<std::uint8_t> payload;
  payload.push_back(shooter.is_shoot);
  append_i32_le(payload, shooter.bullet_velocity);
  append_i16_le(payload, shooter.remaining_bullets);
  return encode_frame(kIdLegacyShooter, payload);
}

std::vector<std::uint8_t> Codec::encode_manifold_control(std::uint8_t mode)
{
  return encode_frame(kIdManifoldControl, {mode});
}

std::vector<std::uint8_t> Codec::encode_control_mode(std::uint8_t mode)
{
  return encode_frame(kIdControlMode, {mode});
}

std::vector<std::uint8_t> Codec::encode_device_error(const DeviceErrorRaw & error)
{
  return encode_frame(kIdDeviceError, {error.level, error.module, error.code});
}

std::vector<std::uint8_t> Codec::encode_heartbeat(std::uint8_t value)
{
  return encode_frame(kIdHeartbeat, {value});
}

std::vector<std::uint8_t> Codec::encode_gimbal_feedback(const GimbalFeedback & feedback)
{
  std::vector<std::uint8_t> payload;
  payload.reserve(25U);
  payload.push_back(feedback.gimbal_mode);
  append_i32_le(payload, feedback.yaw_mdeg);
  append_i32_le(payload, feedback.pitch_mdeg);
  payload.insert(payload.end(), 8U, 0U);  // Reserved by protocol; no business meaning.
  append_i32_le(payload, feedback.yaw_velocity_mdeg_s);
  append_i32_le(payload, feedback.yaw_acceleration_mdeg_s2);
  return encode_frame(kIdGimbalFeedback, payload);
}

std::vector<std::uint8_t> Codec::encode_shoot_status_provisional(const ShootStatus & status)
{
  std::vector<std::uint8_t> payload;
  payload.reserve(7U);
  payload.push_back(status.can_fire ? 1U : 0U);
  payload.push_back(status.reject_reason);
  append_u32_le(payload, status.bullet_speed_mmps);
  payload.push_back(static_cast<std::uint8_t>(status.launcher_state));
  return encode_frame(kIdShootStatus, payload);
}

std::optional<VisionCommand> Codec::decode_vision_command(const Frame & frame)
{
  if (frame.id != kIdVisionCommand || frame.payload.size() != 17U) {
    return std::nullopt;
  }
  constexpr std::uint8_t kModeMask = 0x7FU;
  const std::uint8_t wire_mode = frame.payload[0];
  const std::uint8_t raw_mode = wire_mode & kModeMask;
  if (
    raw_mode != static_cast<std::uint8_t>(VisionMode::kIdle) &&
    raw_mode != static_cast<std::uint8_t>(VisionMode::kAim) &&
    raw_mode != static_cast<std::uint8_t>(VisionMode::kAimAndRequestFire))
  {
    return std::nullopt;
  }
  VisionCommand command;
  command.mode = static_cast<VisionMode>(raw_mode);
  command.spin_target = (wire_mode & kVisionSpinTargetBit) != 0U;
  command.yaw_mdeg = read_i32_le(frame.payload, 1U);
  command.yaw_velocity_mdeg_s = read_i32_le(frame.payload, 5U);
  command.yaw_acceleration_mdeg_s2 = read_i32_le(frame.payload, 9U);
  command.pitch_mdeg = read_i32_le(frame.payload, 13U);
  return command;
}

std::optional<Frame> Codec::decode_raw_frame(const std::vector<std::uint8_t> & bytes)
{
  // 0xFF | destination | id | length | payload... | sum | add
  constexpr std::size_t kHeaderSize = 4U;
  constexpr std::size_t kChecksumSize = 2U;
  if (bytes.size() < kHeaderSize + kChecksumSize) return std::nullopt;
  if (bytes[0] != kHead) return std::nullopt;
  const std::size_t payload_length = bytes[3];
  if (bytes.size() != kHeaderSize + payload_length + kChecksumSize) return std::nullopt;

  const std::vector<std::uint8_t> body(bytes.begin(), bytes.end() - kChecksumSize);
  const auto [sum_check, add_check] = checksums(body.data(), body.size());
  if (
    bytes[body.size()] != sum_check || bytes[body.size() + 1U] != add_check)
  {
    return std::nullopt;
  }

  Frame frame;
  frame.destination = bytes[1];
  frame.id = bytes[2];
  frame.payload.assign(bytes.begin() + kHeaderSize, bytes.end() - kChecksumSize);
  return frame;
}

std::optional<GimbalFeedback> Codec::decode_gimbal_feedback(const Frame & frame)
{
  if (frame.id != kIdGimbalFeedback || frame.payload.size() != 25U) {
    return std::nullopt;
  }
  GimbalFeedback feedback;
  feedback.gimbal_mode = frame.payload[0];
  feedback.yaw_mdeg = read_i32_le(frame.payload, 1U);
  feedback.pitch_mdeg = read_i32_le(frame.payload, 5U);
  feedback.yaw_velocity_mdeg_s = read_i32_le(frame.payload, 17U);
  feedback.yaw_acceleration_mdeg_s2 = read_i32_le(frame.payload, 21U);
  return feedback;
}

std::optional<ShootStatus> Codec::decode_shoot_status_provisional(const Frame & frame)
{
  if (frame.id != kIdShootStatus || frame.payload.size() != 7U) {
    return std::nullopt;
  }
  // can_fire 只接受协议确认的 0 / 1 编码。
  // 2、255 等异常数值一律视为**解码失败**：不能被解释成 true，
  // 也不能刷新 can_fire 的有效期（上层只在解码成功时才刷新窗口）。
  if (frame.payload[0] > 1U) {
    return std::nullopt;
  }
  // launcher_state 只接受本协议声明的枚举值；其余视为非法帧。
  // 该字段在当前设计中仅作诊断，但非法编码说明帧内容不可信，按 fail-closed 丢弃。
  const std::uint8_t launcher_raw = frame.payload[6];
  if (launcher_raw > 3U && launcher_raw != 255U) {
    return std::nullopt;
  }
  // reject_reason 的语义尚未由电控确认，这里不做任何强制关系校验
  // （不要求 reject_reason==0 必须等价于 can_fire=true），只原样透传。
  ShootStatus status;
  status.can_fire = frame.payload[0] == 1U;
  status.reject_reason = frame.payload[1];
  status.bullet_speed_mmps = read_u32_le(frame.payload, 2U);
  status.launcher_state = static_cast<LauncherState>(launcher_raw);
  return status;
}

std::optional<ChassisOdometryRaw> Codec::decode_chassis_odometry_provisional(
  const Frame & frame)
{
  if (frame.id != kIdChassisOdometry || frame.payload.size() != 24U) {
    return std::nullopt;
  }
  ChassisOdometryRaw odometry;
  odometry.velocity_x = read_i32_le(frame.payload, 0U);
  odometry.velocity_y = read_i32_le(frame.payload, 4U);
  odometry.angular_velocity = read_i32_le(frame.payload, 8U);
  odometry.position_x = read_i32_le(frame.payload, 12U);
  odometry.position_y = read_i32_le(frame.payload, 16U);
  odometry.yaw = read_i32_le(frame.payload, 20U);
  return odometry;
}

std::optional<ChassisImuRaw> Codec::decode_chassis_imu(const Frame & frame)
{
  if (frame.id != kIdChassisImu || frame.payload.size() != 36U) {
    return std::nullopt;
  }
  ChassisImuRaw imu;
  imu.yaw_deg_scaled = read_i32_le(frame.payload, 0U);
  imu.pitch_deg_scaled = read_i32_le(frame.payload, 4U);
  imu.roll_deg_scaled = read_i32_le(frame.payload, 8U);
  imu.gyro_x_scaled = read_i32_le(frame.payload, 12U);
  imu.gyro_y_scaled = read_i32_le(frame.payload, 16U);
  imu.gyro_z_scaled = read_i32_le(frame.payload, 20U);
  imu.accel_x_scaled = read_i32_le(frame.payload, 24U);
  imu.accel_y_scaled = read_i32_le(frame.payload, 28U);
  imu.accel_z_scaled = read_i32_le(frame.payload, 32U);
  return imu;
}

std::optional<GenericImuRaw> Codec::decode_generic_imu(const Frame & frame)
{
  if (frame.id != kIdGenericImu || frame.payload.size() != 12U) return std::nullopt;
  return GenericImuRaw{
    read_i32_le(frame.payload, 0U), read_i32_le(frame.payload, 4U),
    read_i32_le(frame.payload, 8U)};
}

std::optional<ChassisCommandFeedbackRaw> Codec::decode_chassis_command_feedback(
  const Frame & frame)
{
  if (frame.id != kIdChassisCommandFeedback || frame.payload.size() != 12U) {
    return std::nullopt;
  }
  return ChassisCommandFeedbackRaw{
    read_i32_le(frame.payload, 0U), read_i32_le(frame.payload, 4U),
    read_i32_le(frame.payload, 8U)};
}

std::optional<KeyboardData> Codec::decode_keyboard_data(const Frame & frame)
{
  if (frame.id != kIdKeyboardData || frame.payload.size() != 2U) return std::nullopt;
  return KeyboardData{read_u16_le(frame.payload, 0U)};
}

std::optional<RobotCommandRaw> Codec::decode_robot_command(const Frame & frame)
{
  if (frame.id != kIdRobotCommand || frame.payload.size() != 15U) return std::nullopt;
  return RobotCommandRaw{
    read_i32_le(frame.payload, 0U), read_i32_le(frame.payload, 4U),
    read_i32_le(frame.payload, 8U), frame.payload[12U], read_u16_le(frame.payload, 13U)};
}

std::optional<ClientMapCommandRaw> Codec::decode_client_map_command(const Frame & frame)
{
  if (frame.id != kIdClientMapCommand || frame.payload.size() != 10U) return std::nullopt;
  return ClientMapCommandRaw{
    read_u16_le(frame.payload, 0U), read_u32_le(frame.payload, 2U),
    read_u32_le(frame.payload, 6U)};
}

std::optional<VoiceControlRaw> Codec::decode_voice_control(const Frame & frame)
{
  if (frame.id != kIdVoiceControl || frame.payload.size() != 12U) return std::nullopt;
  return VoiceControlRaw{
    read_i32_le(frame.payload, 0U), read_i32_le(frame.payload, 4U),
    read_i32_le(frame.payload, 8U)};
}

std::optional<LegacyShooterRaw> Codec::decode_legacy_shooter(const Frame & frame)
{
  if (frame.id != kIdLegacyShooter || frame.payload.size() != 7U) return std::nullopt;
  return LegacyShooterRaw{
    frame.payload[0U], read_i32_le(frame.payload, 1U), read_i16_le(frame.payload, 5U)};
}

std::optional<std::uint8_t> Codec::decode_manifold_control(const Frame & frame)
{
  if (frame.id != kIdManifoldControl || frame.payload.size() != 1U) return std::nullopt;
  return frame.payload[0U];
}

std::optional<std::uint8_t> Codec::decode_control_mode(const Frame & frame)
{
  if (frame.id != kIdControlMode || frame.payload.size() != 1U) return std::nullopt;
  return frame.payload[0U];
}

std::optional<DeviceErrorRaw> Codec::decode_device_error(const Frame & frame)
{
  if (frame.id != kIdDeviceError || frame.payload.size() != 3U) return std::nullopt;
  return DeviceErrorRaw{frame.payload[0U], frame.payload[1U], frame.payload[2U]};
}

std::optional<std::uint8_t> Codec::decode_heartbeat(const Frame & frame)
{
  if (frame.id != kIdHeartbeat || frame.payload.size() != 1U) return std::nullopt;
  return frame.payload[0U];
}

std::int32_t Codec::radians_to_millidegrees(double radians)
{
  constexpr double kRadiansToMillidegrees = 180000.0 / 3.14159265358979323846;
  return scaled_truncating(radians, kRadiansToMillidegrees);
}

double Codec::millidegrees_to_radians(std::int32_t millidegrees)
{
  constexpr double kMillidegreesToRadians = 3.14159265358979323846 / 180000.0;
  return static_cast<double>(millidegrees) * kMillidegreesToRadians;
}

StreamParser::StreamParser(std::uint8_t expected_destination)
: expected_destination_(expected_destination)
{
  buffer_.reserve(256U);
}

std::vector<Frame> StreamParser::feed(const std::uint8_t * data, std::size_t size)
{
  if (data != nullptr && size > 0U) {
    buffer_.insert(buffer_.end(), data, data + size);
  }

  std::vector<Frame> frames;
  while (true) {
    const auto head = std::find(buffer_.begin(), buffer_.end(), kHead);
    if (head == buffer_.end()) {
      stats_.discarded_bytes += buffer_.size();
      buffer_.clear();
      break;
    }
    if (head != buffer_.begin()) {
      const auto discarded = static_cast<std::size_t>(std::distance(buffer_.begin(), head));
      stats_.discarded_bytes += discarded;
      buffer_.erase(buffer_.begin(), head);
    }
    if (buffer_.size() < 4U) {
      break;
    }
    if (buffer_[1] != expected_destination_) {
      ++stats_.address_errors;
      ++stats_.discarded_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }

    const std::size_t payload_length = buffer_[3];
    if (payload_length > kMaxPayloadLength) {
      ++stats_.length_errors;
      ++stats_.discarded_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }
    const std::size_t frame_length = 4U + payload_length + 2U;
    if (buffer_.size() < frame_length) {
      break;
    }

    const auto [sum_check, add_check] = checksums(buffer_.data(), 4U + payload_length);
    if (buffer_[4U + payload_length] != sum_check ||
      buffer_[5U + payload_length] != add_check)
    {
      ++stats_.checksum_errors;
      ++stats_.discarded_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }

    Frame frame;
    frame.destination = buffer_[1];
    frame.id = buffer_[2];
    frame.payload.assign(buffer_.begin() + 4, buffer_.begin() + 4 + payload_length);
    frames.push_back(std::move(frame));
    ++stats_.frames;
    buffer_.erase(buffer_.begin(), buffer_.begin() + frame_length);
  }
  return frames;
}

std::vector<Frame> StreamParser::feed(const std::vector<std::uint8_t> & data)
{
  return feed(data.data(), data.size());
}

void StreamParser::reset()
{
  buffer_.clear();
  stats_ = {};
}

const ParserStats & StreamParser::stats() const noexcept
{
  return stats_;
}

}  // namespace ul_bcp
