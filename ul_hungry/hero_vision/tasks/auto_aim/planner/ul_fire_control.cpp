#include "tasks/auto_aim/planner/ul_fire_control.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace auto_aim
{
namespace ul
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
double deg_to_rad(double deg) { return deg * kPi / 180.0; }

bool finite_positive(double value) { return std::isfinite(value) && value > 0.0; }

}  // namespace

const char * to_string(FireRejectReason reason) noexcept
{
  switch (reason) {
    case FireRejectReason::kNone: return "allowed";
    case FireRejectReason::kNoTarget: return "no_target";
    case FireRejectReason::kTargetStale: return "target_observation_stale";
    case FireRejectReason::kBallisticInvalid: return "ballistic_invalid";
    case FireRejectReason::kBulletSpeedUntrusted: return "bullet_speed_untrusted";
    case FireRejectReason::kYawMpcNotConverged: return "yaw_mpc_not_converged";
    case FireRejectReason::kPitchMpcNotConverged: return "pitch_mpc_not_converged";
    case FireRejectReason::kMpcTrackingError: return "mpc_tracking_error";
    case FireRejectReason::kPlanShootError: return "plan_shoot_error";
    case FireRejectReason::kGimbalYawError: return "gimbal_yaw_not_in_place";
    case FireRejectReason::kGimbalPitchError: return "gimbal_pitch_not_in_place";
    case FireRejectReason::kFeedbackInvalid: return "gimbal_feedback_invalid";
    case FireRejectReason::kOutputSafetyRejected: return "output_safety_rejected";
    case FireRejectReason::kLauncherNotInstalled: return "launcher_not_installed";
    case FireRejectReason::kSpinWindowClosed: return "spin_window_closed";
    default: return "unknown";
  }
}

const char * to_string(BulletSpeedSource source) noexcept
{
  switch (source) {
    case BulletSpeedSource::kNone: return "none";
    case BulletSpeedSource::kMeasured: return "measured";
    case BulletSpeedSource::kFixed: return "fixed";
    case BulletSpeedSource::kFallback: return "fallback";
    default: return "unknown";
  }
}

BulletSpeedResolution resolve_bullet_speed(const BulletSpeedObservation & observation) noexcept
{
  BulletSpeedResolution resolution;
  // 1) 实测且新鲜：唯一可以直接作为“可信弹速”的来源
  if (observation.measured_fresh && finite_positive(observation.measured_mps)) {
    resolution.mps = observation.measured_mps;
    resolution.trusted = true;
    resolution.source = BulletSpeedSource::kMeasured;
    return resolution;
  }
  // 2) 明确验收的固定弹速
  if (
    observation.fixed_trusted && finite_positive(observation.fixed_mps)) {
    resolution.mps = observation.fixed_mps;
    resolution.trusted = true;
    resolution.source = BulletSpeedSource::kFixed;
    return resolution;
  }
  // 3) 仅规划用的默认回退值：可以算弹道，但**不可信**，不得单独授予开火许可
  resolution.mps = finite_positive(observation.fallback_mps) ? observation.fallback_mps : 0.0;
  resolution.trusted = false;
  resolution.source =
    finite_positive(observation.fallback_mps) ? BulletSpeedSource::kFallback
                                             : BulletSpeedSource::kNone;
  return resolution;
}

bool evidence_still_valid(
  const BulletSpeedEvidence & start, const BulletSpeedEvidence & end) noexcept
{
  // 1) 规划开始时就没有可信证据：本帧不得开火
  if (!start.trusted || !finite_positive(start.mps)) return false;
  // 2) 规划结束时证据已失效（实测过期、链路断开、固定值撤销）
  if (!end.trusted || !finite_positive(end.mps)) return false;
  // 3) 来源改变：不能用另一份证据给旧轨迹背书
  if (start.source != end.source) return false;
  // 4) 数值改变：弹速变了，旧轨迹的弹道不成立
  constexpr double kSpeedEpsilonMps = 1e-6;
  if (std::fabs(start.mps - end.mps) > kSpeedEpsilonMps) return false;
  // 5) 实测来源必须仍然新鲜（trusted 已隐含，这里显式复核一次）
  if (start.source == BulletSpeedSource::kMeasured && !end.measured_fresh) return false;
  return true;
}

bool FireControlConfig::valid() const noexcept
{
  return std::isfinite(target_stale_s) && target_stale_s > 0.0 &&
         std::isfinite(fallback_bullet_speed_mps) && fallback_bullet_speed_mps > 0.0 &&
         std::isfinite(fixed_bullet_speed_mps) && fixed_bullet_speed_mps >= 0.0 &&
         finite_positive(fire_yaw_error_rad) && finite_positive(fire_pitch_error_rad);
}

FireControlConfig FireControlConfig::from_yaml(const std::string & ul_config_path)
{
  YAML::Node yaml;
  try {
    yaml = YAML::LoadFile(ul_config_path);
  } catch (const std::exception & e) {
    throw std::runtime_error(
      "ul_fire_control: cannot load '" + ul_config_path + "': " + e.what());
  }

  FireControlConfig config;
  if (yaml["target_stale_ms"]) {
    const double ms = yaml["target_stale_ms"].as<double>();
    if (finite_positive(ms)) config.target_stale_s = ms / 1000.0;
  }
  if (yaml["launcher_installed"]) {
    config.launcher_installed = yaml["launcher_installed"].as<bool>();
  }
  if (yaml["require_bullet_speed_trusted"]) {
    config.require_bullet_speed_trusted = yaml["require_bullet_speed_trusted"].as<bool>();
  }
  if (yaml["default_bullet_speed_mps"]) {
    config.fallback_bullet_speed_mps = yaml["default_bullet_speed_mps"].as<double>();
  }
  if (yaml["fixed_bullet_speed_mps"]) {
    config.fixed_bullet_speed_mps = yaml["fixed_bullet_speed_mps"].as<double>();
  }
  if (yaml["fixed_bullet_speed_trusted"]) {
    config.fixed_bullet_speed_trusted = yaml["fixed_bullet_speed_trusted"].as<bool>();
  }
  if (yaml["fire_yaw_error_deg"]) {
    config.fire_yaw_error_rad = deg_to_rad(yaml["fire_yaw_error_deg"].as<double>());
  }
  if (yaml["fire_pitch_error_deg"]) {
    config.fire_pitch_error_rad = deg_to_rad(yaml["fire_pitch_error_deg"].as<double>());
  }

  if (!config.valid()) {
    throw std::runtime_error(
      "ul_fire_control: invalid fire-control parameters in '" + ul_config_path + "'");
  }
  return config;
}

FireControlDecision evaluate(
  const FireControlInput & input, const FireControlConfig & config) noexcept
{
  FireControlDecision decision;
  decision.launcher_installed = config.launcher_installed;

  const Plan * plan = input.plan;

  // ── 第 1 层：目标有效 ──
  decision.target_valid = input.target_valid && plan != nullptr;
  // ── 第 2 层：真实观测时效（EKF 单独预测不能刷新） ──
  decision.target_fresh =
    input.target_valid && input.has_target_observation &&
    std::isfinite(input.target_observation_age_s) &&
    input.target_observation_age_s >= 0.0 &&
    input.target_observation_age_s <= config.target_stale_s;

  if (plan != nullptr) {
    // ── 第 3 层：弹道解 / 控制计划有效 ──
    decision.ballistic_valid = plan->control;
    decision.bullet_speed_trusted = input.bullet_speed_trusted;
    decision.bullet_speed_source = input.bullet_speed_source;

    decision.solver_invoked = plan->solver_invoked;
    decision.yaw_mpc_ok = plan->mpc_yaw_ok;
    decision.pitch_mpc_ok = plan->mpc_pitch_ok;
    decision.mpc_tracking_ok = plan->gate_mpc_tracking_ok;
    decision.plan_shoot_ok = plan->gate_plan_shoot_ok;
    // 旋转靶命中时序窗口：普通自瞄路径 Plan::gate_spin_ok 恒为 true，不受影响。
    decision.spin_window_ok = plan->gate_spin_ok;
    // 实际云台到位：Yaw 用 Planner 已算好的误差 + 本模块阈值复核（阈值由
    // set_fire_tolerances 下发给 Planner，两者是同一个数，取更严格者）。
    decision.gimbal_yaw_ok =
      plan->gate_gimbal_yaw_ok &&
      std::isfinite(plan->gimbal_shoot_error) &&
      plan->gimbal_shoot_error <= config.fire_yaw_error_rad;
    // Pitch：必须确认 Planner 的 Pitch 门控真的被启用，否则 fail-closed。
    decision.gimbal_pitch_ok =
      plan->gimbal_pitch_gate_enabled && plan->gate_gimbal_pitch_ok &&
      std::isfinite(plan->gimbal_pitch_error) &&
      plan->gimbal_pitch_error <= config.fire_pitch_error_rad;

    decision.mpc_tracking_error = plan->mpc_tracking_error;
    decision.plan_shoot_error = plan->plan_shoot_error;
    decision.gimbal_yaw_error = plan->gimbal_shoot_error;
    decision.gimbal_pitch_error = plan->gimbal_pitch_error;
  }

  // ── 第 7 层：云台反馈时效 ──
  decision.feedback_fresh = input.feedback_valid;
  // ── 第 8 层：UL 输出安全层 ──
  decision.output_safety_ok =
    input.output_safety_allow_control && input.output_safety_allow_fire;

  // ── 逐层短路：第一个失败层即拒绝原因 ──
  auto reject = [&decision](bool ok, FireRejectReason reason) {
    if (ok) return false;
    decision.reason = reason;
    return true;
  };

  if (reject(decision.target_valid, FireRejectReason::kNoTarget)) return decision;
  if (reject(decision.target_fresh, FireRejectReason::kTargetStale)) return decision;
  if (reject(decision.ballistic_valid, FireRejectReason::kBallisticInvalid)) return decision;
  if (
    config.require_bullet_speed_trusted &&
    reject(decision.bullet_speed_trusted, FireRejectReason::kBulletSpeedUntrusted))
  {
    return decision;
  }
  if (reject(decision.solver_invoked, FireRejectReason::kBallisticInvalid)) return decision;
  if (reject(decision.yaw_mpc_ok, FireRejectReason::kYawMpcNotConverged)) return decision;
  if (reject(decision.pitch_mpc_ok, FireRejectReason::kPitchMpcNotConverged)) return decision;
  if (reject(decision.mpc_tracking_ok, FireRejectReason::kMpcTrackingError)) return decision;
  if (reject(decision.plan_shoot_ok, FireRejectReason::kPlanShootError)) return decision;
  if (reject(decision.gimbal_yaw_ok, FireRejectReason::kGimbalYawError)) return decision;
  if (reject(decision.gimbal_pitch_ok, FireRejectReason::kGimbalPitchError)) return decision;
  // 旋转靶模式：云台已在位但预测命中窗口未打开（等待装甲板转到正前方）时明确拒绝。
  // 放在输出安全层之前，避免被更早的 output_safety_rejected 掩盖真正原因。
  if (reject(decision.spin_window_ok, FireRejectReason::kSpinWindowClosed)) return decision;
  if (reject(decision.feedback_fresh, FireRejectReason::kFeedbackInvalid)) return decision;
  if (reject(decision.output_safety_ok, FireRejectReason::kOutputSafetyRejected))
    return decision;

  decision.vision_wants_fire = true;
  // 视觉客户端请求 = 视觉想开火 && 发射机构已安装（UL 客户端只负责这一项）
  decision.client_fire_request = config.launcher_installed;
  decision.reason =
    config.launcher_installed ? FireRejectReason::kNone : FireRejectReason::kLauncherNotInstalled;
  return decision;
}

}  // namespace ul
}  // namespace auto_aim
