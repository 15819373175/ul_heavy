#ifndef IO__GIMBAL__UL_BULLET_SPEED_CACHE_HPP
#define IO__GIMBAL__UL_BULLET_SPEED_CACHE_HPP

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>

namespace io
{
namespace ul
{

// =============================================================================
// 0x24 实测弹速缓存（纯逻辑，不依赖 ROS2 / 串口，可单元测试）
//
// 修复的问题：
//   此前 GimbalBridgeClient 把“最近一次 0x24 状态帧时间”和“最近一次弹速测量
//   时间”混用同一个 last_shoot_status_time_：
//     * 收到 bullet_speed_mmps=0 的帧也会刷新它；
//     * 只要还收得到状态帧，旧的非零测量就被无限续期；
//   于是“状态帧新鲜”被误当成“弹速测量新鲜”，进而授予开火许可。
//
// 现在的语义：
//   1. 只有 **trusted && bullet_speed_mmps > 0** 的 0x24 才刷新测量时间戳；
//   2. bullet_speed_mmps == 0 既不刷新时间戳，也不删除已有测量：
//      协议对 0 的语义（未标定 / 无弹 / 传感器失效）尚未由电控确认，
//      因此按“本帧没有提供可用测量”处理，旧测量按自身时间自然过期；
//   3. 状态帧不可信（0x24 过期、Bridge 未启用 0x24、串口断开后 Bridge 发布的
//      trusted=false 状态、重连）时清空缓存 —— 绝不沿用上一段链路的值；
//   4. 有效期只由测量时间 + 显式 timeout 决定，时钟回退视为永不过期即“无效”
//      （age 返回 +inf）。
//
// 注意：本类不做任何“可信”判定，也不保存 fixed / fallback 弹速；
// 三态优先级仍在 auto_aim::ul::resolve_bullet_speed() 里统一实现。
// =============================================================================
class BulletSpeedCache
{
public:
  using Clock = std::chrono::steady_clock;
  using time_point = Clock::time_point;

  // 收到一帧**已通过协议校验**的 0x24
  void on_status_frame(bool trusted, std::uint32_t bullet_speed_mmps, time_point now) noexcept
  {
    if (!trusted) {
      // 状态帧本身不可信：整段链路的测量缓存一并作废（断开 / 过期 / 重连）
      reset();
      return;
    }
    if (bullet_speed_mmps == 0U) {
      // 0 = 本帧没有可用测量；不刷新测量时间，旧测量按自身时间过期
      return;
    }
    if (!std::isfinite(static_cast<double>(bullet_speed_mmps))) {
      return;  // 整数帧不会出现非有限值，保留此判断以防上层误用
    }
    measured_mps_ = static_cast<double>(bullet_speed_mmps) / 1000.0;
    last_measurement_time_ = now;
    has_measurement_ = true;
  }

  void reset() noexcept
  {
    has_measurement_ = false;
    measured_mps_ = 0.0;
    last_measurement_time_ = time_point{};
  }

  bool has_measurement() const noexcept { return has_measurement_; }
  double measured_mps() const noexcept { return measured_mps_; }
  time_point last_measurement_time() const noexcept { return last_measurement_time_; }

  // 距最近一次合法非零测量的时长；无测量 / 时间戳缺失 / 时钟回退 -> +inf
  double age_s(time_point now) const noexcept
  {
    if (!has_measurement_) return std::numeric_limits<double>::infinity();
    if (last_measurement_time_ == time_point{}) return std::numeric_limits<double>::infinity();
    if (now < last_measurement_time_) return std::numeric_limits<double>::infinity();
    return std::chrono::duration<double>(now - last_measurement_time_).count();
  }

  bool fresh(time_point now, double timeout_s) const noexcept
  {
    if (!std::isfinite(timeout_s) || timeout_s <= 0.0) return false;
    return age_s(now) <= timeout_s;
  }

private:
  bool has_measurement_{false};
  double measured_mps_{0.0};
  time_point last_measurement_time_{};
};

}  // namespace ul
}  // namespace io

#endif  // IO__GIMBAL__UL_BULLET_SPEED_CACHE_HPP
