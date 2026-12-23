#include "ul_bcp_bridge/fire_gate.hpp"

namespace ul_bcp
{

FireGateDecision evaluate_fire_gate(const FireGateInput & input) noexcept
{
  if (!input.auto_fire_enabled) {
    return {false, FireRejectReason::kHostFireDisabled};
  }
  if (!input.serial_online) {
    return {false, FireRejectReason::kSerialOffline};
  }
  if (!input.status_trusted) {
    return {false, FireRejectReason::kStatusUntrusted};
  }
  if (!input.status_fresh) {
    return {false, FireRejectReason::kStatusStale};
  }
  if (!input.mcu_can_fire) {
    return {false, FireRejectReason::kMcuRejected};
  }

  // launcher_state / 摩擦轮 / 热量 / 第一发确认一律不在这里判断：
  // H723 生成 can_fire 时已经综合处理。这里再做一层只会造成双重门控，
  // 并且会让“锁定但未确认首发”永远无法请求（死锁）。
  return {true, FireRejectReason::kAllowed};
}

void CanFireHoldWindow::on_valid_status(std::chrono::steady_clock::time_point now) noexcept
{
  has_status_ = true;
  last_valid_ = now;
}

void CanFireHoldWindow::invalidate() noexcept
{
  has_status_ = false;
  last_valid_ = std::chrono::steady_clock::time_point{};
}

bool CanFireHoldWindow::fresh(
  std::chrono::steady_clock::time_point now, std::chrono::milliseconds hold) const noexcept
{
  if (!has_status_) return false;
  if (hold.count() <= 0) return false;
  const auto age = now - last_valid_;
  // 时钟回退（负 age）同样视为不可信，拒绝开火。
  if (age < std::chrono::steady_clock::duration::zero()) return false;
  return age <= hold;
}

FireWriteAction recheck_fire_before_write(
  std::vector<std::uint8_t> & frame, bool allow_request)
{
  const auto decoded = Codec::decode_raw_frame(frame);
  if (!decoded || decoded->id != kIdVisionCommand) {
    // 不是视觉指令帧（底盘 0x12、心跳 0xF0 等）：本函数不介入。
    return FireWriteAction::kPassThrough;
  }

  const auto command = Codec::decode_vision_command(*decoded);
  if (!command) {
    // 自己队列里的 0x22 负载不合法：不能只降级开火模式，必须走 IDLE 拒绝路径。
    frame = Codec::encode_vision_command(VisionCommand{});
    return FireWriteAction::kReplacedByIdle;
  }

  if (command->mode != VisionMode::kAimAndRequestFire) {
    return FireWriteAction::kPassThrough;
  }

  if (allow_request) {
    return FireWriteAction::kPassThrough;
  }

  VisionCommand downgraded = *command;
  downgraded.mode = VisionMode::kAim;
  frame = Codec::encode_vision_command(downgraded);
  return FireWriteAction::kDowngradedToAim;
}

bool frame_is_fire_request(const std::vector<std::uint8_t> & frame)
{
  const auto decoded = Codec::decode_raw_frame(frame);
  if (!decoded || decoded->id != kIdVisionCommand) {
    return false;
  }
  const auto command = Codec::decode_vision_command(*decoded);
  return command && command->mode == VisionMode::kAimAndRequestFire;
}

AutoFireParamDecision resolve_auto_fire_authorization(
  const AutoFireParamInput & input) noexcept
{
  AutoFireParamDecision decision{};

  if (!input.auto_fire_explicit) {
    // 新参数未被显式设置：旧参数（如果显式设置）作为迁移别名生效。
    // 新旧都没显式设置 -> 默认关闭。
    if (input.legacy_explicit) {
      decision.enabled = input.legacy_param;
      decision.legacy_migrated = true;
    }
    return decision;
  }

  // 新参数被显式设置：它是唯一正式授权，旧参数不得覆盖关闭意图。
  decision.enabled = input.auto_fire_param;
  if (input.legacy_explicit) {
    if (input.legacy_param != input.auto_fire_param) {
      // 显式冲突：fail-closed，关闭自动开火并交给上层告警
      decision.conflict = true;
      decision.enabled = false;
    } else {
      // 同值冗余：允许继续运行，但提示旧参数可以删除
      decision.legacy_migrated = true;
    }
  }
  return decision;
}

}  // namespace ul_bcp
