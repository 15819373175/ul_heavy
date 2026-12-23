// UL 火控判定单元测试（纯逻辑，不依赖 ROS2 / TinyMPC 求解）
//
// 覆盖第 十二 节中可以在“纯逻辑层”验证的专项：
//   1  无发射机构
//   2  视觉侧未授权（UL 输出安全层否决）
//   8  目标真实观测超时
//   9  弹速仅使用默认回退值
//   10 任一 MPC 轴未收敛
//   11 实际 Yaw 未到位
//   12 实际 Pitch 未到位
//   13 合法运动跟踪时，非零角速度不额外禁止开火
//   15 非法 / 非有限的规划输出
//   16 视觉 mode=0/1 不含任何开火请求（由 client_fire_request 单一出口保证）
//
// Bridge 侧（0x24 时效、写前撤销、串口断线重连）见 ul_bcp_bridge/test/fire_gate_tests.cpp

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

#include "tasks/auto_aim/planner/ul_fire_control.hpp"

namespace
{
int failures = 0;

void expect(bool value, const std::string & name)
{
  if (value) {
    std::cout << "[PASS] " << name << '\n';
  } else {
    std::cerr << "[FAIL] " << name << '\n';
    ++failures;
  }
}

constexpr double kDeg = 0.017453292519943295;

// 造一个“所有门控都通过”的 Plan，然后按用例逐项破坏。
auto_aim::Plan good_plan()
{
  auto_aim::Plan plan;
  plan.control = true;
  plan.solver_invoked = true;
  plan.mpc_yaw_ok = true;
  plan.mpc_pitch_ok = true;
  plan.mpc_tracking_error = 0.0005F;
  plan.gate_mpc_tracking_ok = true;
  plan.plan_shoot_error = 0.0004F;
  plan.gate_plan_shoot_ok = true;
  plan.gimbal_shoot_error = 0.001F;
  plan.gimbal_yaw_error = 0.001F;
  plan.gate_gimbal_yaw_ok = true;
  plan.gimbal_pitch_error = 0.001F;
  plan.gate_gimbal_pitch_ok = true;
  plan.gimbal_pitch_gate_enabled = true;
  plan.fire = true;
  plan.fire_before_safety_gate = true;
  plan.fire_after_safety_gate = true;
  plan.yaw = 0.1F;
  plan.yaw_vel = 0.0F;
  plan.yaw_acc = 0.0F;
  plan.pitch = 0.05F;
  plan.target_yaw = 0.1F;
  plan.target_pitch = 0.05F;
  return plan;
}

auto_aim::ul::FireControlConfig good_config()
{
  auto_aim::ul::FireControlConfig config;
  config.target_stale_s = 0.100;
  config.launcher_installed = true;
  config.require_bullet_speed_trusted = true;
  config.fallback_bullet_speed_mps = 25.0;
  config.fixed_bullet_speed_mps = 0.0;
  config.fixed_bullet_speed_trusted = false;
  config.fire_yaw_error_rad = 3.0 * kDeg;
  config.fire_pitch_error_rad = 3.0 * kDeg;
  return config;
}

auto_aim::ul::FireControlInput good_input(const auto_aim::Plan & plan)
{
  auto_aim::ul::FireControlInput input;
  input.plan = &plan;
  input.target_valid = true;
  input.has_target_observation = true;
  input.target_observation_age_s = 0.020;
  input.feedback_valid = true;
  input.bullet_speed_trusted = true;
  input.bullet_speed_source = auto_aim::ul::BulletSpeedSource::kMeasured;
  input.output_safety_allow_control = true;
  input.output_safety_allow_fire = true;
  return input;
}
}  // namespace

int main()
{
  using auto_aim::ul::BulletSpeedObservation;
  using auto_aim::ul::BulletSpeedSource;
  using auto_aim::ul::FireRejectReason;

  const auto config = good_config();

  // ── 0. 全条件满足：视觉想开火且发出请求 ──
  {
    const auto plan = good_plan();
    const auto input = good_input(plan);
    const auto decision = auto_aim::ul::evaluate(input, config);
    expect(decision.vision_wants_fire, "baseline: vision wants fire");
    expect(decision.client_fire_request, "baseline: client requests fire");
    expect(decision.reason == FireRejectReason::kNone, "baseline: reason=allowed");
    expect(decision.mpc_tracking_ok && decision.plan_shoot_ok, "baseline: planner gates pass");
  }

  // ── 1. 无发射机构：照常自瞄，但视觉不发 mode=2 ──
  {
    const auto plan = good_plan();
    const auto input = good_input(plan);
    auto no_launcher = config;
    no_launcher.launcher_installed = false;
    const auto decision = auto_aim::ul::evaluate(input, no_launcher);
    expect(decision.vision_wants_fire, "no launcher: still wants fire (aiming continues)");
    expect(!decision.client_fire_request, "no launcher: no client fire request");
    expect(
      decision.reason == FireRejectReason::kLauncherNotInstalled,
      "no launcher: reason=launcher_not_installed");
  }

  // ── 2. UL 输出安全层否决（视觉侧未授权）──
  {
    const auto plan = good_plan();
    auto input = good_input(plan);
    input.output_safety_allow_fire = false;
    const auto decision = auto_aim::ul::evaluate(input, config);
    expect(!decision.vision_wants_fire, "safety veto: no fire");
    expect(
      decision.reason == FireRejectReason::kOutputSafetyRejected,
      "safety veto: reason=output_safety_rejected");
  }

  // ── 8. 目标真实观测超时（预测仍在，但观测过期）──
  {
    const auto plan = good_plan();
    auto input = good_input(plan);
    input.target_observation_age_s = 0.150;  // > target_stale_ms=100
    auto decision = auto_aim::ul::evaluate(input, config);
    expect(!decision.vision_wants_fire && !decision.target_fresh, "stale observation: no fire");
    expect(
      decision.reason == FireRejectReason::kTargetStale, "stale observation: reason=target_stale");

    // 从未有过真实观测（只有预测）
    input.target_observation_age_s = std::numeric_limits<double>::infinity();
    input.has_target_observation = false;
    decision = auto_aim::ul::evaluate(input, config);
    expect(
      decision.reason == FireRejectReason::kTargetStale,
      "never observed (predict only): reason=target_stale");

    // 边界：恰好 100 ms 仍然允许
    input.has_target_observation = true;
    input.target_observation_age_s = 0.100;
    expect(auto_aim::ul::evaluate(input, config).vision_wants_fire, "observation at 100ms boundary ok");
  }

  // ── 9. 弹速可信度三态 ──
  {
    BulletSpeedObservation observation;
    observation.fallback_mps = 25.0;

    auto resolution = auto_aim::ul::resolve_bullet_speed(observation);
    expect(
      !resolution.trusted && resolution.source == BulletSpeedSource::kFallback &&
        resolution.mps > 0.0,
      "fallback speed is usable for planning but NOT trusted");

    observation.fixed_mps = 24.0;
    observation.fixed_trusted = true;
    resolution = auto_aim::ul::resolve_bullet_speed(observation);
    expect(
      resolution.trusted && resolution.source == BulletSpeedSource::kFixed,
      "explicitly accepted fixed speed is trusted");

    observation.fixed_trusted = false;
    resolution = auto_aim::ul::resolve_bullet_speed(observation);
    expect(
      !resolution.trusted, "fixed speed is not trusted until explicitly accepted");

    observation.measured_mps = 27.5;
    observation.measured_fresh = true;
    resolution = auto_aim::ul::resolve_bullet_speed(observation);
    expect(
      resolution.trusted && resolution.source == BulletSpeedSource::kMeasured &&
        std::abs(resolution.mps - 27.5) < 1e-9,
      "fresh measured speed takes priority over fixed/fallback");

    observation.measured_fresh = false;  // 0x24 过期
    resolution = auto_aim::ul::resolve_bullet_speed(observation);
    expect(
      !resolution.trusted && resolution.source == BulletSpeedSource::kFallback,
      "expired measured speed falls back to untrusted fallback value");
  }

  // 回退弹速在 UL 层被拒绝开火
  {
    const auto plan = good_plan();
    auto input = good_input(plan);
    input.bullet_speed_trusted = false;
    input.bullet_speed_source = BulletSpeedSource::kFallback;
    const auto decision = auto_aim::ul::evaluate(input, config);
    expect(!decision.vision_wants_fire, "untrusted bullet speed: no fire");
    expect(
      decision.reason == FireRejectReason::kBulletSpeedUntrusted,
      "untrusted bullet speed: reason=bullet_speed_untrusted");

    // 显式允许“不要求可信弹速”时（仅离线评估）不再拦截
    auto relaxed = config;
    relaxed.require_bullet_speed_trusted = false;
    expect(
      auto_aim::ul::evaluate(input, relaxed).vision_wants_fire,
      "require_bullet_speed_trusted=false keeps planning-only permission");
  }

  // ── 10. 任一 MPC 轴未收敛 ──
  {
    auto plan = good_plan();
    plan.mpc_yaw_ok = false;
    plan.yaw_used_fallback = true;
    auto decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      !decision.vision_wants_fire && decision.reason == FireRejectReason::kYawMpcNotConverged,
      "yaw MPC not converged: reason=yaw_mpc_not_converged");

    plan = good_plan();
    plan.mpc_pitch_ok = false;
    plan.pitch_used_fallback = true;
    decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      !decision.vision_wants_fire && decision.reason == FireRejectReason::kPitchMpcNotConverged,
      "pitch MPC not converged: reason=pitch_mpc_not_converged");

    // 未进入求解器（无目标帧 / 弹道不可解）不得沿用上一帧状态
    plan = good_plan();
    plan.solver_invoked = false;
    decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(!decision.vision_wants_fire, "solver not invoked: no fire");

    // MPC 跟踪误差超限
    plan = good_plan();
    plan.gate_mpc_tracking_ok = false;
    plan.fire = false;
    decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      decision.reason == FireRejectReason::kMpcTrackingError,
      "MPC tracking error over threshold: reason=mpc_tracking_error");
  }

  // ── 11/12. 实际云台 Yaw / Pitch 未到位 ──
  {
    auto plan = good_plan();
    plan.gate_gimbal_yaw_ok = false;
    plan.gimbal_shoot_error = 5.0F * static_cast<float>(kDeg);
    auto decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      !decision.vision_wants_fire && decision.reason == FireRejectReason::kGimbalYawError,
      "gimbal yaw not in place: reason=gimbal_yaw_not_in_place");

    plan = good_plan();
    plan.gate_gimbal_pitch_ok = false;
    plan.gimbal_pitch_error = 5.0F * static_cast<float>(kDeg);
    decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      !decision.vision_wants_fire && decision.reason == FireRejectReason::kGimbalPitchError,
      "gimbal pitch not in place: reason=gimbal_pitch_not_in_place");

    // Pitch 门控必须真的被启用（fail-closed）：未启用时不能默认放行
    plan = good_plan();
    plan.gimbal_pitch_gate_enabled = false;
    decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      !decision.vision_wants_fire && decision.reason == FireRejectReason::kGimbalPitchError,
      "pitch gate not enabled: fail-closed (no fire)");

    // 规划角误差（另一时间点门控）被拒绝
    plan = good_plan();
    plan.gate_plan_shoot_ok = false;
    decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      decision.reason == FireRejectReason::kPlanShootError,
      "plan shoot error over threshold: reason=plan_shoot_error");
  }

  // ── 13. 合法运动跟踪时，非零角速度不得额外禁止开火 ──
  {
    auto plan = good_plan();
    plan.yaw_vel = 3.5F;   // 明显在运动
    plan.yaw_acc = 40.0F;
    plan.pitch_vel = 0.8F;
    const auto decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      decision.vision_wants_fire && decision.client_fire_request,
      "moving gimbal with all gates passing still allows fire (no velocity gate)");
  }

  // ── 15. 非法 / 非有限的规划输出 ──
  {
    auto plan = good_plan();
    plan.yaw = std::numeric_limits<float>::quiet_NaN();
    plan.gate_plan_shoot_ok = false;
    auto decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(!decision.vision_wants_fire, "non-finite plan output: no fire");

    plan = good_plan();
    plan.control = false;  // 弹道无解 / 计划无效
    decision = auto_aim::ul::evaluate(good_input(plan), config);
    expect(
      decision.reason == FireRejectReason::kBallisticInvalid,
      "invalid plan: reason=ballistic_invalid");

    // 空计划指针
    auto input = good_input(plan);
    input.plan = nullptr;
    decision = auto_aim::ul::evaluate(input, config);
    expect(
      decision.reason == FireRejectReason::kNoTarget,
      "null plan: fail-closed with no_target");
  }

  // ── 16. 视觉 mode=0/1 不含开火请求 ──
  {
    // 只要 vision_wants_fire 为 false，client_fire_request 必然为 false；
    // 客户端只在 client_fire_request==true 时编码 mode=2。
    const auto plan = good_plan();
    auto input = good_input(plan);
    input.feedback_valid = false;
    const auto decision = auto_aim::ul::evaluate(input, config);
    expect(
      !decision.vision_wants_fire && !decision.client_fire_request &&
        decision.reason == FireRejectReason::kFeedbackInvalid,
      "no vision fire -> no client request (mode stays 0/1, manual fire unaffected)");
  }

  std::cout << (failures == 0 ? "All UL fire-control tests passed\n" : "UL fire-control tests FAILED\n");
  return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
