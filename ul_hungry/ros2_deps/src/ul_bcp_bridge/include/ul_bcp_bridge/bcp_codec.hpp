#ifndef UL_BCP_BRIDGE__BCP_CODEC_HPP_
#define UL_BCP_BRIDGE__BCP_CODEC_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace ul_bcp
{

constexpr std::uint8_t kHead = 0xFF;
constexpr std::uint8_t kEngineerAddress = 0x05;
constexpr std::uint8_t kIdGenericImu = 0x01;
constexpr std::uint8_t kIdChassisCommandFeedback = 0x10;
constexpr std::uint8_t kIdChassisCommand = 0x12;
constexpr std::uint8_t kIdChassisOdometry = 0x11;
constexpr std::uint8_t kIdChassisImu = 0x13;
constexpr std::uint8_t kIdKeyboardData = 0x14;
constexpr std::uint8_t kIdVisionCommand = 0x22;
constexpr std::uint8_t kIdGimbalFeedback = 0x23;
constexpr std::uint8_t kIdShootStatus = 0x24;
constexpr std::uint8_t kIdRobotCommand = 0x34;
constexpr std::uint8_t kIdClientMapCommand = 0x35;
constexpr std::uint8_t kIdVoiceControl = 0x38;
constexpr std::uint8_t kIdLegacyShooter = 0x40;
constexpr std::uint8_t kIdManifoldControl = 0x50;
constexpr std::uint8_t kIdControlMode = 0x60;
constexpr std::uint8_t kIdDeviceError = 0xE0;
constexpr std::uint8_t kIdHeartbeat = 0xF0;
constexpr std::size_t kMaxPayloadLength = 64;

// vision_mode bit7 is an additive rotating-target flag on the 0x22 wire byte.
constexpr std::uint8_t kVisionSpinTargetBit = 0x80U;

enum class VisionMode : std::uint8_t
{
  kIdle = 0,
  kAim = 1,
  kAimAndRequestFire = 2,
};

enum class LauncherState : std::uint8_t
{
  kNotInstalled = 0,
  kInstalledUnlocked = 1,
  kLockedFirstShotUnconfirmed = 2,
  kValidFirstShotConfirmed = 3,
  kUnknownOrFault = 255,
};

struct Frame
{
  std::uint8_t destination{kEngineerAddress};
  std::uint8_t id{0};
  std::vector<std::uint8_t> payload;
};

struct ChassisCommand
{
  double linear_x{0.0};
  double linear_y{0.0};
  double linear_z{0.0};
  double angular_x{0.0};
  double angular_y{0.0};
  double angular_z{0.0};
};

struct GenericImuRaw {std::int32_t yaw{0}; std::int32_t pitch{0}; std::int32_t roll{0};};
struct ChassisCommandFeedbackRaw
{
  std::int32_t velocity_x{0};
  std::int32_t velocity_y{0};
  std::int32_t angular_velocity{0};
};
struct KeyboardData {std::uint16_t bits{0};};
struct RobotCommandRaw
{
  std::int32_t target_x{0};
  std::int32_t target_y{0};
  std::int32_t target_z{0};
  std::uint8_t keyboard_command{0};
  std::uint16_t target_robot_id{0};
};
struct ClientMapCommandRaw
{
  std::uint16_t target_robot_id{0};
  std::uint32_t target_x{0};
  std::uint32_t target_y{0};
};
struct VoiceControlRaw
{
  std::int32_t velocity_x{0};
  std::int32_t velocity_y{0};
  std::int32_t angular_velocity{0};
};
struct LegacyShooterRaw
{
  std::uint8_t is_shoot{0};
  std::int32_t bullet_velocity{0};
  std::int16_t remaining_bullets{0};
};
struct DeviceErrorRaw
{
  std::uint8_t level{0};
  std::uint8_t module{0};
  std::uint8_t code{0};
};

// Provisional legacy Python 0x11 layout, all fields scaled by 10000.
struct ChassisOdometryRaw
{
  std::int32_t velocity_x{0};
  std::int32_t velocity_y{0};
  std::int32_t angular_velocity{0};
  std::int32_t position_x{0};
  std::int32_t position_y{0};
  std::int32_t yaw{0};
};

// Existing H723 0x13 candidate layout. Euler fields are degree*10000;
// gyro is rad/s*10000 and acceleration is m/s^2*10000.
struct ChassisImuRaw
{
  std::int32_t yaw_deg_scaled{0};
  std::int32_t pitch_deg_scaled{0};
  std::int32_t roll_deg_scaled{0};
  std::int32_t gyro_x_scaled{0};
  std::int32_t gyro_y_scaled{0};
  std::int32_t gyro_z_scaled{0};
  std::int32_t accel_x_scaled{0};
  std::int32_t accel_y_scaled{0};
  std::int32_t accel_z_scaled{0};
};

// Raw protocol values. Angular quantities use degree * 1000.
// spin_target is serialized into bit7 of the 0x22 vision_mode byte.
struct VisionCommand
{
  VisionMode mode{VisionMode::kIdle};
  std::int32_t yaw_mdeg{0};
  std::int32_t yaw_velocity_mdeg_s{0};
  std::int32_t yaw_acceleration_mdeg_s2{0};
  std::int32_t pitch_mdeg{0};
  bool spin_target{false};
};

// Raw 0x23 values. Coordinate/sign adaptation intentionally lives outside the codec.
struct GimbalFeedback
{
  std::uint8_t gimbal_mode{0};
  std::int32_t yaw_mdeg{0};
  std::int32_t pitch_mdeg{0};
  std::int32_t yaw_velocity_mdeg_s{0};
  std::int32_t yaw_acceleration_mdeg_s2{0};
};

// Provisional 0x24 layout: can_fire, reject_reason, bullet_speed_mmps, launcher_state.
struct ShootStatus
{
  bool can_fire{false};
  std::uint8_t reject_reason{0};
  std::uint32_t bullet_speed_mmps{0};
  LauncherState launcher_state{LauncherState::kUnknownOrFault};
};

struct ParserStats
{
  std::uint64_t frames{0};
  std::uint64_t checksum_errors{0};
  std::uint64_t length_errors{0};
  std::uint64_t address_errors{0};
  std::uint64_t discarded_bytes{0};
};

class Codec
{
public:
  static std::vector<std::uint8_t> encode_frame(
    std::uint8_t id, const std::vector<std::uint8_t> & payload,
    std::uint8_t destination = kEngineerAddress);

  // Matches the original Python /cmd_vel adapter: x, -y, z, wx, wy, -wz; scale 10000.
  static std::vector<std::uint8_t> encode_chassis_command(const ChassisCommand & command);
  static std::vector<std::uint8_t> encode_vision_command(const VisionCommand & command);
  static std::vector<std::uint8_t> encode_chassis_odometry_provisional(
    const ChassisOdometryRaw & odometry);
  static std::vector<std::uint8_t> encode_chassis_imu(const ChassisImuRaw & imu);
  static std::vector<std::uint8_t> encode_generic_imu(const GenericImuRaw & imu);
  static std::vector<std::uint8_t> encode_chassis_command_feedback(
    const ChassisCommandFeedbackRaw & feedback);
  // Legacy 0x14/0x38 codecs exist for compatibility tests only. UL runtime
  // deliberately has no direct transmit path for either ID.
  static std::vector<std::uint8_t> encode_keyboard_data(const KeyboardData & data);
  static std::vector<std::uint8_t> encode_robot_command(const RobotCommandRaw & command);
  static std::vector<std::uint8_t> encode_client_map_command(
    const ClientMapCommandRaw & command);
  static std::vector<std::uint8_t> encode_voice_control(const VoiceControlRaw & command);
  static std::vector<std::uint8_t> encode_legacy_shooter(const LegacyShooterRaw & shooter);
  static std::vector<std::uint8_t> encode_manifold_control(std::uint8_t mode);
  static std::vector<std::uint8_t> encode_control_mode(std::uint8_t mode);
  static std::vector<std::uint8_t> encode_device_error(const DeviceErrorRaw & error);
  static std::vector<std::uint8_t> encode_heartbeat(std::uint8_t value);

  // Helpers used by the virtual H723 and tests.
  static std::vector<std::uint8_t> encode_gimbal_feedback(const GimbalFeedback & feedback);
  static std::vector<std::uint8_t> encode_shoot_status_provisional(const ShootStatus & status);

  static std::optional<GimbalFeedback> decode_gimbal_feedback(const Frame & frame);
  static std::optional<VisionCommand> decode_vision_command(const Frame & frame);
  // 把一条已经编码好的原始字节流还原成 Frame（校验头、长度、两种校验和）。
  // 仅用于上位机在真正写串口前对**自己刚排队的帧**做最后一次复核。
  static std::optional<Frame> decode_raw_frame(const std::vector<std::uint8_t> & bytes);
  static std::optional<ShootStatus> decode_shoot_status_provisional(const Frame & frame);
  static std::optional<ChassisOdometryRaw> decode_chassis_odometry_provisional(
    const Frame & frame);
  static std::optional<ChassisImuRaw> decode_chassis_imu(const Frame & frame);
  static std::optional<GenericImuRaw> decode_generic_imu(const Frame & frame);
  static std::optional<ChassisCommandFeedbackRaw> decode_chassis_command_feedback(
    const Frame & frame);
  static std::optional<KeyboardData> decode_keyboard_data(const Frame & frame);
  static std::optional<RobotCommandRaw> decode_robot_command(const Frame & frame);
  static std::optional<ClientMapCommandRaw> decode_client_map_command(const Frame & frame);
  static std::optional<VoiceControlRaw> decode_voice_control(const Frame & frame);
  static std::optional<LegacyShooterRaw> decode_legacy_shooter(const Frame & frame);
  static std::optional<std::uint8_t> decode_manifold_control(const Frame & frame);
  static std::optional<std::uint8_t> decode_control_mode(const Frame & frame);
  static std::optional<DeviceErrorRaw> decode_device_error(const Frame & frame);
  static std::optional<std::uint8_t> decode_heartbeat(const Frame & frame);

  static std::int32_t radians_to_millidegrees(double radians);
  static double millidegrees_to_radians(std::int32_t millidegrees);
};

class StreamParser
{
public:
  explicit StreamParser(std::uint8_t expected_destination = kEngineerAddress);

  std::vector<Frame> feed(const std::uint8_t * data, std::size_t size);
  std::vector<Frame> feed(const std::vector<std::uint8_t> & data);
  void reset();
  const ParserStats & stats() const noexcept;

private:
  std::uint8_t expected_destination_;
  std::vector<std::uint8_t> buffer_;
  ParserStats stats_;
};

}  // namespace ul_bcp

#endif  // UL_BCP_BRIDGE__BCP_CODEC_HPP_
