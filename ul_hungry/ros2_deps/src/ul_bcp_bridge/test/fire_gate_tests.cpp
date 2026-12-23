#include "ul_bcp_bridge/fire_gate.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>

namespace
{
int failures = 0;

void expect(bool value, const char * name)
{
  if (value) {
    std::cout << "[PASS] " << name << '\n';
  } else {
    std::cerr << "[FAIL] " << name << '\n';
    ++failures;
  }
}

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

std::vector<std::uint8_t> make_vision_frame(
  ul_bcp::VisionMode mode, bool spin_target = false)
{
  ul_bcp::VisionCommand command;
  command.mode = mode;
  command.spin_target = spin_target;
  command.yaw_mdeg = 12345;
  command.yaw_velocity_mdeg_s = -6789;
  command.yaw_acceleration_mdeg_s2 = 111;
  command.pitch_mdeg = -2222;
  return ul_bcp::Codec::encode_vision_command(command);
}

bool decoded_mode_is(const std::vector<std::uint8_t> & frame, ul_bcp::VisionMode mode)
{
  const auto decoded = ul_bcp::Codec::decode_raw_frame(frame);
  if (!decoded) return false;
  const auto command = ul_bcp::Codec::decode_vision_command(*decoded);
  return command && command->mode == mode;
}

bool decoded_spin_target_is(const std::vector<std::uint8_t> & frame, bool spin_target)
{
  const auto decoded = ul_bcp::Codec::decode_raw_frame(frame);
  if (!decoded) return false;
  const auto command = ul_bcp::Codec::decode_vision_command(*decoded);
  return command && command->spin_target == spin_target;
}

bool payload_preserved(const std::vector<std::uint8_t> & frame)
{
  const auto decoded = ul_bcp::Codec::decode_raw_frame(frame);
  if (!decoded) return false;
  const auto command = ul_bcp::Codec::decode_vision_command(*decoded);
  return command && command->yaw_mdeg == 12345 && command->yaw_velocity_mdeg_s == -6789 &&
         command->yaw_acceleration_mdeg_s2 == 111 && command->pitch_mdeg == -2222;
}
}  // namespace

int main()
{
  // ── 基础许可逻辑（不再包含 launcher_state 门控）──
  ul_bcp::FireGateInput input;
  input.auto_fire_enabled = true;
  input.serial_online = true;
  input.status_trusted = true;
  input.status_fresh = true;
  input.mcu_can_fire = true;

  auto decision = ul_bcp::evaluate_fire_gate(input);
  expect(decision.allow_request, "all conditions satisfied allows request");
  expect(decision.reason == ul_bcp::FireRejectReason::kAllowed, "allowed reason reported");

  input.status_fresh = false;
  decision = ul_bcp::evaluate_fire_gate(input);
  expect(!decision.allow_request && decision.reason == ul_bcp::FireRejectReason::kStatusStale,
    "stale status denies request");

  input.status_fresh = true;
  input.status_trusted = false;
  expect(!ul_bcp::evaluate_fire_gate(input).allow_request, "untrusted status denies request");

  input.status_trusted = true;
  input.mcu_can_fire = false;
  decision = ul_bcp::evaluate_fire_gate(input);
  expect(!decision.allow_request && decision.reason == ul_bcp::FireRejectReason::kMcuRejected,
    "mcu can_fire=false denies request");

  input.mcu_can_fire = true;
  input.auto_fire_enabled = false;
  decision = ul_bcp::evaluate_fire_gate(input);
  expect(
    !decision.allow_request && decision.reason == ul_bcp::FireRejectReason::kHostFireDisabled,
    "auto_fire_enabled=false (default) denies request");

  input.auto_fire_enabled = true;
  input.serial_online = false;
  expect(!ul_bcp::evaluate_fire_gate(input).allow_request, "serial offline denies request");

  // ── can_fire 有效期窗口 ──
  const auto t0 = Clock::now();
  ul_bcp::CanFireHoldWindow window;
  expect(!window.fresh(t0, 250ms), "first connection without 0x24 denies fire by default");
  expect(!window.has_status(), "no status recorded before first 0x24");

  window.on_valid_status(t0);
  expect(window.fresh(t0 + 100ms, 250ms), "within hold window keeps permission (drop tolerance)");
  expect(window.fresh(t0 + 249ms, 250ms), "just inside hold window still permitted");
  expect(!window.fresh(t0 + 300ms, 250ms), "beyond hold window revokes permission");

  window.on_valid_status(t0 + 300ms);
  expect(window.fresh(t0 + 350ms, 250ms), "refresh by a new legal 0x24 restores window");

  window.invalidate();
  expect(!window.fresh(t0 + 350ms, 250ms), "disconnect/H723 restart clears old permission");

  // ── 写串口前的许可复核（mode=2 已入队，写出前许可被撤销）──
  auto queued = make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire);
  auto action = ul_bcp::recheck_fire_before_write(queued, false);
  expect(
    action == ul_bcp::FireWriteAction::kDowngradedToAim,
    "queued mode=2 downgraded when permission revoked before write");
  expect(decoded_mode_is(queued, ul_bcp::VisionMode::kAim), "downgraded frame is mode=1");
  expect(payload_preserved(queued), "downgrade keeps yaw/velocity/acc/pitch payload untouched");

  auto queued_spin = make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire, true);
  action = ul_bcp::recheck_fire_before_write(queued_spin, false);
  expect(
    action == ul_bcp::FireWriteAction::kDowngradedToAim,
    "queued mode=2 with spin target downgraded when permission revoked before write");
  expect(
    decoded_mode_is(queued_spin, ul_bcp::VisionMode::kAim) &&
      decoded_spin_target_is(queued_spin, true),
    "downgrade clears fire mode while preserving bit7 spin_target");
  expect(
    payload_preserved(queued_spin),
    "downgrade with spin target keeps angular payload untouched");

  auto still_allowed = make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire);
  action = ul_bcp::recheck_fire_before_write(still_allowed, true);
  expect(
    action == ul_bcp::FireWriteAction::kPassThrough &&
      decoded_mode_is(still_allowed, ul_bcp::VisionMode::kAimAndRequestFire),
    "mode=2 passes through while permission is still valid");

  auto aim_only = make_vision_frame(ul_bcp::VisionMode::kAim);
  action = ul_bcp::recheck_fire_before_write(aim_only, false);
  expect(
    action == ul_bcp::FireWriteAction::kPassThrough &&
      decoded_mode_is(aim_only, ul_bcp::VisionMode::kAim),
    "mode=1 never downgraded");

  // 负载不合法（校验和正确，但 mode 不在已确认枚举内）-> 走 IDLE
  std::vector<std::uint8_t> bad_payload(17U, 0U);
  bad_payload[0] = 9U;  // 非法 mode
  auto broken = ul_bcp::Codec::encode_frame(ul_bcp::kIdVisionCommand, bad_payload);
  action = ul_bcp::recheck_fire_before_write(broken, true);
  expect(
    action == ul_bcp::FireWriteAction::kReplacedByIdle,
    "invalid queued payload replaced by IDLE instead of only downgrading");
  expect(decoded_mode_is(broken, ul_bcp::VisionMode::kIdle), "replacement frame is IDLE");

  // 非 0x22 帧（底盘 0x12）不受影响
  ul_bcp::ChassisCommand chassis;
  chassis.linear_x = 0.3;
  auto chassis_frame = ul_bcp::Codec::encode_chassis_command(chassis);
  const auto chassis_before = chassis_frame;
  action = ul_bcp::recheck_fire_before_write(chassis_frame, false);
  expect(
    action == ul_bcp::FireWriteAction::kPassThrough && chassis_frame == chassis_before,
    "chassis 0x12 frame is never touched by the fire recheck");

  // ── 0x24 协议字段校验：can_fire 只接受 0/1 ──
  auto make_shoot_status = [](std::uint8_t can_fire, std::uint8_t reject_reason,
                              std::uint32_t mmps, std::uint8_t launcher) {
    std::vector<std::uint8_t> payload(7U, 0U);
    payload[0] = can_fire;
    payload[1] = reject_reason;
    payload[2] = static_cast<std::uint8_t>(mmps & 0xFFU);
    payload[3] = static_cast<std::uint8_t>((mmps >> 8) & 0xFFU);
    payload[4] = static_cast<std::uint8_t>((mmps >> 16) & 0xFFU);
    payload[5] = static_cast<std::uint8_t>((mmps >> 24) & 0xFFU);
    payload[6] = launcher;
    return ul_bcp::Codec::encode_frame(ul_bcp::kIdShootStatus, payload);
  };

  auto decode_status = [](const std::vector<std::uint8_t> & bytes) {
    const auto frame = ul_bcp::Codec::decode_raw_frame(bytes);
    if (!frame) return std::optional<ul_bcp::ShootStatus>{};
    return ul_bcp::Codec::decode_shoot_status_provisional(*frame);
  };

  {
    const auto valid = decode_status(make_shoot_status(1U, 0U, 24500U, 3U));
    expect(valid.has_value() && valid->can_fire, "can_fire=1 decodes to true");
    expect(valid.has_value() && valid->bullet_speed_mmps == 24500U, "bullet speed decoded as u32");

    const auto zero = decode_status(make_shoot_status(0U, 4U, 0U, 0U));
    expect(zero.has_value() && !zero->can_fire, "can_fire=0 decodes to false");

    // 2 / 255 等异常编码：不能解释成 true，必须解码失败
    expect(
      !decode_status(make_shoot_status(2U, 0U, 24500U, 3U)).has_value(),
      "can_fire=2 is rejected (decode failure, never treated as true)");
    expect(
      !decode_status(make_shoot_status(255U, 0U, 24500U, 3U)).has_value(),
      "can_fire=255 is rejected (decode failure, never treated as true)");

    // 非法 launcher_state 枚举：整帧丢弃
    expect(
      !decode_status(make_shoot_status(1U, 0U, 24500U, 7U)).has_value(),
      "illegal launcher_state enum is rejected");
    expect(
      decode_status(make_shoot_status(1U, 0U, 24500U, 255U)).has_value(),
      "launcher_state=255 (unknown/fault) is still a legal enum");

    // reject_reason 语义未确认：不强制 reject_reason==0 <-> can_fire=true
    const auto odd_reason = decode_status(make_shoot_status(1U, 9U, 24500U, 3U));
    expect(
      odd_reason.has_value() && odd_reason->can_fire,
      "unknown reject_reason is passed through without imposing a relation on can_fire");

    // 非法帧不得刷新 can_fire 有效期
    ul_bcp::CanFireHoldWindow window;
    window.on_valid_status(t0);
    const auto illegal = make_shoot_status(2U, 0U, 24500U, 3U);
    if (decode_status(illegal).has_value()) {
      window.on_valid_status(t0 + 100ms);  // Bridge 只在解码成功时刷新
    }
    expect(
      !window.fresh(t0 + 300ms, 250ms),
      "illegal 0x24 never refreshes the can_fire validity window");
  }

  // ── 写串口计数口径：只有最终仍是 mode=2 且写成功才计数 ──
  {
    auto fire_frame = make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire);
    auto aim_frame = make_vision_frame(ul_bcp::VisionMode::kAim);
    expect(ul_bcp::frame_is_fire_request(fire_frame), "mode=2 frame counted as fire request");
    expect(!ul_bcp::frame_is_fire_request(aim_frame), "mode=1 frame is not a fire request");
    expect(
      ul_bcp::frame_is_fire_request(
        make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire, true)),
      "mode=2 frame with spin target is still counted as fire request");
    expect(
      !ul_bcp::frame_is_fire_request(make_vision_frame(ul_bcp::VisionMode::kAim, true)),
      "mode=1 frame with spin target is not a fire request");

    // 模拟 io_tick：recheck -> write -> account
    auto simulate = [](std::vector<std::uint8_t> frame, bool allow, bool write_ok) {
      (void)ul_bcp::recheck_fire_before_write(frame, allow);
      if (!write_ok) return false;  // 写失败 -> 不计数
      return ul_bcp::frame_is_fire_request(frame);
    };
    expect(
      simulate(make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire), true, true),
      "allowed mode=2 written successfully is counted once");
    expect(
      !simulate(make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire), true, false),
      "serial write failure never increments the forwarded counter");
    expect(
      !simulate(make_vision_frame(ul_bcp::VisionMode::kAimAndRequestFire), false, true),
      "permission revoked before write -> downgraded to mode=1, not counted");
    expect(
      !simulate(make_vision_frame(ul_bcp::VisionMode::kAim), true, true),
      "mode=1 written successfully is not a fire request");
  }

  // ── 新旧自动开火参数兼容 ──
  {
    ul_bcp::AutoFireParamInput input;
    expect(
      !ul_bcp::resolve_auto_fire_authorization(input).enabled,
      "no parameter set -> auto fire disabled by default");

    input = {};
    input.legacy_explicit = true;
    input.legacy_param = true;
    auto decision_params = ul_bcp::resolve_auto_fire_authorization(input);
    expect(
      decision_params.enabled && decision_params.legacy_migrated && !decision_params.conflict,
      "legacy allow_fire_requests=true is migrated when auto_fire_enabled is not set");

    // 新参数显式 false + 旧参数 true -> 冲突 -> 关闭
    input = {};
    input.auto_fire_explicit = true;
    input.auto_fire_param = false;
    input.legacy_explicit = true;
    input.legacy_param = true;
    decision_params = ul_bcp::resolve_auto_fire_authorization(input);
    expect(
      !decision_params.enabled && decision_params.conflict,
      "explicit auto_fire_enabled=false wins over legacy allow_fire_requests=true (fail-closed)");

    // 新参数显式 true + 旧参数 false -> 同样冲突 -> 关闭
    input = {};
    input.auto_fire_explicit = true;
    input.auto_fire_param = true;
    input.legacy_explicit = true;
    input.legacy_param = false;
    decision_params = ul_bcp::resolve_auto_fire_authorization(input);
    expect(
      !decision_params.enabled && decision_params.conflict,
      "conflicting values are always fail-closed");

    // 两者同值 true -> 允许（旧参数冗余）
    input = {};
    input.auto_fire_explicit = true;
    input.auto_fire_param = true;
    input.legacy_explicit = true;
    input.legacy_param = true;
    decision_params = ul_bcp::resolve_auto_fire_authorization(input);
    expect(
      decision_params.enabled && decision_params.legacy_migrated && !decision_params.conflict,
      "identical true values enable auto fire with a migration warning");

    // 新参数显式 false 且没有旧参数 -> 保持关闭
    input = {};
    input.auto_fire_explicit = true;
    input.auto_fire_param = false;
    expect(
      !ul_bcp::resolve_auto_fire_authorization(input).enabled,
      "explicit auto_fire_enabled=false stays disabled");
  }

  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

