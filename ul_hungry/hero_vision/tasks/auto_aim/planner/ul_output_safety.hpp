#ifndef AUTO_AIM__UL_OUTPUT_SAFETY_HPP
#define AUTO_AIM__UL_OUTPUT_SAFETY_HPP

#include <chrono>
#include <optional>
#include <string>

#include "tasks/auto_aim/planner/planner.hpp"

namespace auto_aim
{
namespace ul
{

// =============================================================================
// UL 自瞄输出最小安全检查
//
// 目标（按验收要求逐条对应）：
//   1. MPC 正常收敛且输出合法  -> 原样放行，**不改任何一个数值**；
//   2. MPC 未收敛（降级到参考轨迹）-> 只当作候选指令，合法则允许继续降级跟踪，
//      但强制 fire=false；
//   3. 任何一项检查失败 -> 拒绝，调用方必须走既有的无效控制 / IDLE 通道，
//      不允许下发异常角度、速度或加速度。
//
// 限值来源：
//   全部复用 configs/ul_bridge_client.yaml 中 ul_bcp_bridge 已经在用的那几个键
//   （max_abs_pitch_deg / max_abs_yaw_velocity_deg_s /
//     max_abs_yaw_acceleration_deg_s2 / max_yaw_jump_margin_deg /
//     continuity_check_max_gap_s），
//   **不新增第二套独立限值，也不提供任何可调参数。**
//
// 本模块是纯函数 + 纯状态，不依赖 ROS2、不依赖 tinyMPC，可直接单元测试。
// UL 主程序（standard_mpc_ul）与 ul_offline_link_test 调用同一份实现。
// =============================================================================

struct SafetyLimits
{
  double max_abs_pitch_rad{0.0};
  double max_abs_yaw_velocity_rad_s{0.0};
  double max_abs_yaw_acceleration_rad_s2{0.0};
  double max_yaw_jump_margin_rad{0.0};
  double continuity_check_max_gap_s{0.0};

  bool valid() const noexcept;

  // 直接读取 GimbalBridgeClient 使用的同一份 UL 配置。
  // 缺失或非法时抛 std::runtime_error，不做静默兜底。
  static SafetyLimits from_yaml(const std::string & ul_config_path);
};

enum class RejectReason : int
{
  kNone = 0,
  kNoPlan = 1,                    // plan.control == false（无目标 / 弹道不可解）
  kNonFinite = 2,                 // yaw / yaw_vel / yaw_acc / pitch 含 NaN / Inf
  kYawVelocityOutOfRange = 3,     // |yaw_vel| > max_abs_yaw_velocity
  kYawAccelerationOutOfRange = 4, // |yaw_acc| > max_abs_yaw_acceleration
  kPitchOutOfRange = 5,           // |pitch|   > max_abs_pitch
  kYawDiscontinuity = 6,          // 相邻有效指令的角度跳变超出可达范围
  kYawVelocityJump = 7,           // 相邻有效指令的速度变化超出加速度可达范围
  kFeedbackInvalid = 8,           // 云台反馈无效 / 过期
};

const char * to_string(RejectReason reason) noexcept;

// 跨帧状态：只记录**已被放行**的那条指令。被拒绝的指令不会写入这里，
// 因此不会污染下一条合法指令的连续性判据。
struct SafetyState
{
  bool has_last_accepted{false};
  double last_yaw_continuous{0.0};
  double last_yaw_velocity{0.0};
  std::chrono::steady_clock::time_point last_accepted_time{};

  // 上一次因“角度跳变”被拒绝的候选指令。
  //
  // 为什么需要它：目标重捕获 / 装甲切换会让参考轨迹在一帧内跳几十度，
  // 该帧必须拒绝；但若下一帧与它自己续接（每步都在可达范围内），
  // 说明系统已经稳定跟随了新目标，此时应立刻恢复控制，而不是等到
  // continuity_check_max_gap_s 超时才恢复。否则一次跳变会造成约 0.2 s 断控。
  // 注意：只有“角度跳变”这一种拒绝会留下待续接候选，超限 / 非有限值
  // 等垃圾输出不会成为续接基准。
  bool has_pending{false};
  double pending_yaw_continuous{0.0};
  double pending_yaw_velocity{0.0};
  std::chrono::steady_clock::time_point pending_time{};

  void reset() noexcept;
};

struct SafetyInput
{
  const Plan * plan{nullptr};
  bool target_valid{false};         // 本帧 Tracker 是否给出有效目标
  bool feedback_valid{false};       // 0x23 反馈在线且未过期
  double anchor_yaw{0.0};           // 当前云台 yaw（闭环反馈，可能已跨 ±π）
  std::chrono::steady_clock::time_point now{};
};

struct SafetyOutput
{
  bool allow_control{false};
  bool allow_fire{false};
  bool degraded_tracking{false};    // 走了 fallback 但仍允许跟踪
  RejectReason reason{RejectReason::kNone};

  // 只有 allow_control == true 时才有意义；此时数值与 Plan 完全一致。
  double yaw{0.0};
  double yaw_velocity{0.0};
  double yaw_acceleration{0.0};
  double pitch{0.0};

  // 诊断量（始终填写）
  double yaw_continuous{0.0};       // ±π 展开后的连续 yaw
  double elapsed_s{0.0};            // 距上一条获准指令的实际间隔
  bool continuity_checked{false};   // 本帧是否真正做了连续性比对
};

// 纯函数，除 state 外无副作用。同一组输入永远得到同一组输出。
SafetyOutput evaluate(const SafetyInput & input, const SafetyLimits & limits, SafetyState & state);

}  // namespace ul
}  // namespace auto_aim

#endif  // AUTO_AIM__UL_OUTPUT_SAFETY_HPP
