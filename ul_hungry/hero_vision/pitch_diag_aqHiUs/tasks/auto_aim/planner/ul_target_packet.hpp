#ifndef AUTO_AIM__UL_TARGET_PACKET_HPP
#define AUTO_AIM__UL_TARGET_PACKET_HPP

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>

#include "tasks/auto_aim/target.hpp"

namespace auto_aim
{
namespace ul
{

// =============================================================================
// 相机线程 -> 规划线程 的**单次完整目标快照**
//
// 修复的问题：
//   此前标准程序把 `std::optional<Target>` 放进队列，又用两个独立的
//   atomic<bool>/atomic<double> 传递“真实观测状态与年龄”。相机线程与规划线程
//   并行运行时，规划线程可能读到“第 N 帧 Target + 第 N+1 帧观测状态”，
//   或在 MPC 求解期间使用早已过期的年龄快照。
//
// 现在：相机线程在 tracker.track() 之后一次性构造本结构并**只 push 一次**；
//       规划线程只 front() 一次取得完整快照，然后在 MPC 与输出安全检查结束后
//       用 target_observation_age_s() 以当前 steady_clock 重新计算真实年龄。
//
// 本结构不做任何门控，只保证数据一致性；“新鲜/过期”判定仍由
// auto_aim::ul::evaluate() 用 target_stale_s 统一完成。
// =============================================================================
struct TargetPacket
{
  std::optional<auto_aim::Target> target;
  bool has_observation{false};

  std::chrono::steady_clock::time_point
    last_observation_time{};

  std::chrono::steady_clock::time_point
    frame_time{};

  // 产生本快照的相机帧号（HikRobot stFrameInfo.nFrameNum）。
  // 只用于日志关联；0 表示没有帧号信息，不参与任何判定。
  std::uint64_t frame_id{0};
};

// 以当前时刻重新计算真实观测年龄。
// 无观测、无目标、时间戳缺失（epoch）、时间倒退（观测晚于帧 / 晚于 now）
// 一律返回 +inf —— fail-closed，禁止开火。
inline double target_observation_age_s(
  const TargetPacket & packet, std::chrono::steady_clock::time_point now) noexcept
{
  if (!packet.has_observation || !packet.target.has_value()) {
    return std::numeric_limits<double>::infinity();
  }
  if (
    packet.last_observation_time == std::chrono::steady_clock::time_point{} ||
    packet.frame_time == std::chrono::steady_clock::time_point{})
  {
    return std::numeric_limits<double>::infinity();
  }
  if (packet.last_observation_time > packet.frame_time || packet.last_observation_time > now) {
    return std::numeric_limits<double>::infinity();
  }
  return std::chrono::duration<double>(now - packet.last_observation_time).count();
}

// 模式切换 / 初始化用的“空快照”：无目标、无观测、无时间戳
inline TargetPacket empty_target_packet() noexcept
{
  return TargetPacket{};
}

}  // namespace ul
}  // namespace auto_aim

#endif  // AUTO_AIM__UL_TARGET_PACKET_HPP
