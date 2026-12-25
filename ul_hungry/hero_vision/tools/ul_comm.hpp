#ifndef TOOLS__UL_COMM_HPP
#define TOOLS__UL_COMM_HPP

#include <cstdint>
#include <functional>

namespace tools
{
namespace ul
{

// 0x22 vision_mode 原始编码（与 ul_bcp_msgs::GimbalCommand 一致）
inline const char * vision_mode_name(std::uint8_t mode) noexcept
{
  switch (mode) {
    case 0: return "IDLE";
    case 1: return "AIM";
    case 2: return "AIM_AND_REQUEST_FIRE";
    default: return "UNKNOWN";
  }
}

// 0x23 gimbal_mode 原始编码
inline const char * gimbal_mode_name(std::uint8_t mode) noexcept
{
  switch (mode) {
    case 0: return "IDLE";
    case 1: return "AUTO_AIM";
    case 2: return "SMALL_BUFF";
    case 3: return "BIG_BUFF";
    default: return "UNKNOWN";
  }
}

// 0x24 reject_reason 原始编码。编码定义来自电控 0x24 协议文档；
// 这里只用于日志可读名称，不参与任何门控判定。
inline const char * reject_reason_name(std::uint8_t reason) noexcept
{
  switch (reason) {
    case 0: return "NONE";
    case 1: return "FRICTION_NOT_READY";
    case 2: return "HEAT_LIMIT";
    case 3: return "TRIGGER_NOT_READY";
    case 4: return "TRIGGER_FAULT";
    case 5: return "RC_OFFLINE";
    case 6: return "REFEREE_NOT_READY";
    case 7: return "SYSTEM_FAULT";
    case 8: return "NO_AMMO";
    case 9: return "LAUNCHER_NOT_INSTALLED";
    case 10: return "VISION_NOT_ACTIVE";
    case 255: return "UNKNOWN";
    default: return "UNKNOWN";
  }
}

inline const char * launcher_state_name(std::uint8_t state) noexcept
{
  switch (state) {
    case 0: return "LAUNCHER_NOT_INSTALLED";
    case 1: return "LAUNCHER_INSTALLED_UNLOCKED";
    case 2: return "LAUNCHER_LOCKED_FIRST_SHOT_UNCONFIRMED";
    case 3: return "LAUNCHER_VALID_FIRST_SHOT_CONFIRMED";
    case 255: return "LAUNCHER_UNKNOWN_OR_FAULT";
    default: return "UNKNOWN";
  }
}

// 视觉侧实际发出的一帧 0x22（ROS2 GimbalCommand，经客户端门控后的最终字段）。
// 时间戳为同一台机器上的 std::chrono::steady_clock（Linux 上为 CLOCK_MONOTONIC）。
struct CommandTxSample
{
  std::int64_t mono_ns{0};
  std::uint64_t seq{0};
  double interval_ms{-1.0};  // 距上一帧实际写出；首帧为 -1

  std::uint8_t vision_mode{0};
  bool spin_target{false};

  double yaw_rad{0.0};
  double yaw_velocity_rad_s{0.0};
  double yaw_acceleration_rad_s2{0.0};
  double pitch_rad{0.0};

  bool control_requested{false};
  bool fire_requested{false};
  bool can_fire_permitted{false};
  bool launcher_installed{false};

  std::uint64_t frame_id{0};  // 产生本帧控制的相机帧号；0 表示未取到
};

// 从 Bridge 收到的 0x23 云台反馈（ROS2 GimbalFeedback）。
struct FeedbackRxSample
{
  std::int64_t ros_stamp_ns{0},ros_received_ns{0};
  std::int64_t mono_ns{0};
  std::uint64_t seq{0};
  double interval_ms{-1.0};

  bool accepted{false};  // 是否通过客户端反馈有效性/连续性检查
  bool online{false};    // ROS2 消息 online 字段
  std::uint8_t gimbal_mode{0};

  double yaw_rad{0.0};
  double pitch_rad{0.0};
  double yaw_velocity_rad_s{0.0};
  double yaw_acceleration_rad_s2{0.0};

  std::uint64_t frame_id{0};
};

// 从 Bridge 收到的 0x24 发射许可状态（ROS2 ShootStatus）。
struct ShootStatusRxSample
{
  std::int64_t mono_ns{0};
  std::uint64_t seq{0};
  double interval_ms{-1.0};

  bool trusted{false};
  bool can_fire{false};
  std::uint8_t reject_reason{0};
  std::uint32_t bullet_speed_mmps{0};
  std::uint8_t launcher_state{255};

  std::uint64_t frame_id{0};
};

// 实时 PlotJuggler/日志快照：只读，不参与控制与火控判定。
struct CommSnapshot
{
  bool has_tx_0x22{false};
  double tx_0x22_interval_ms{-1.0};
  std::uint8_t tx_0x22_mode{0};
  std::uint64_t tx_0x22_count{0};

  bool has_rx_0x23{false};
  double rx_0x23_interval_ms{-1.0};
  std::uint8_t gimbal_mode_raw{0};
  std::uint64_t rx_0x23_count{0};

  bool has_rx_0x24{false};
  double rx_0x24_interval_ms{-1.0};
  bool shoot_trusted{false};
  bool shoot_can_fire{false};
  std::uint8_t shoot_reject_reason{0};
  std::uint32_t shoot_bullet_speed_mmps{0};
  std::uint8_t shoot_launcher_state{255};
  std::uint64_t rx_0x24_count{0};

  std::uint64_t vision_mode_changes{0};
  std::uint64_t gimbal_mode_changes{0};
  std::uint64_t reject_reason_changes{0};
  std::uint64_t can_fire_changes{0};
};

struct CommCallbacks
{
  std::function<void(const CommandTxSample &)> on_command_tx;
  std::function<void(const FeedbackRxSample &)> on_feedback_rx;
  std::function<void(const ShootStatusRxSample &)> on_shoot_status_rx;
};

}  // namespace ul
}  // namespace tools

#endif  // TOOLS__UL_COMM_HPP
