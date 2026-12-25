#include "tasks/auto_aim/planner/ul_output_safety.hpp"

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

constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kPi = 3.14159265358979323846;

// 与 auto_aim::DT 保持一致：MPC 输出定义在 10ms 网格上，两帧间隔短于一个
// 规划步长时按一个规划步长评估，避免高速播放导致误判。
constexpr double kPlannerDt = DT;

double deg_to_rad(double deg) { return deg * kPi / 180.0; }

double read_positive_deg(const YAML::Node & yaml, const char * key)
{
  if (!yaml[key]) {
    throw std::runtime_error(std::string("ul_output_safety: missing key '") + key + "'");
  }
  const double value = yaml[key].as<double>();
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::runtime_error(std::string("ul_output_safety: invalid key '") + key + "'");
  }
  return deg_to_rad(value);
}

}  // namespace

bool SafetyLimits::valid() const noexcept
{
  return std::isfinite(max_abs_pitch_rad) && max_abs_pitch_rad > 0.0 &&
         std::isfinite(max_abs_yaw_velocity_rad_s) && max_abs_yaw_velocity_rad_s > 0.0 &&
         std::isfinite(max_abs_yaw_acceleration_rad_s2) &&
         max_abs_yaw_acceleration_rad_s2 > 0.0 &&
         std::isfinite(max_yaw_jump_margin_rad) && max_yaw_jump_margin_rad >= 0.0 &&
         std::isfinite(continuity_check_max_gap_s) && continuity_check_max_gap_s > 0.0;
}

SafetyLimits SafetyLimits::from_yaml(const std::string & ul_config_path)
{
  YAML::Node yaml;
  try {
    yaml = YAML::LoadFile(ul_config_path);
  } catch (const std::exception & e) {
    throw std::runtime_error(
      "ul_output_safety: cannot load '" + ul_config_path + "': " + e.what());
  }

  SafetyLimits limits;
  limits.max_abs_pitch_rad = read_positive_deg(yaml, "max_abs_pitch_deg");
  limits.max_abs_yaw_velocity_rad_s = read_positive_deg(yaml, "max_abs_yaw_velocity_deg_s");
  limits.max_abs_yaw_acceleration_rad_s2 =
    read_positive_deg(yaml, "max_abs_yaw_acceleration_deg_s2");

  if (!yaml["max_yaw_jump_margin_deg"]) {
    throw std::runtime_error("ul_output_safety: missing key 'max_yaw_jump_margin_deg'");
  }
  limits.max_yaw_jump_margin_rad = deg_to_rad(yaml["max_yaw_jump_margin_deg"].as<double>());
  if (!std::isfinite(limits.max_yaw_jump_margin_rad) || limits.max_yaw_jump_margin_rad < 0.0) {
    throw std::runtime_error("ul_output_safety: invalid key 'max_yaw_jump_margin_deg'");
  }

  if (!yaml["continuity_check_max_gap_s"]) {
    throw std::runtime_error("ul_output_safety: missing key 'continuity_check_max_gap_s'");
  }
  limits.continuity_check_max_gap_s = yaml["continuity_check_max_gap_s"].as<double>();

  if (!limits.valid()) {
    throw std::runtime_error(
      "ul_output_safety: invalid safety limits in '" + ul_config_path + "'");
  }
  return limits;
}

const char * to_string(RejectReason reason) noexcept
{
  switch (reason) {
    case RejectReason::kNone: return "none";
    case RejectReason::kNoPlan: return "no_plan";
    case RejectReason::kNonFinite: return "non_finite";
    case RejectReason::kYawVelocityOutOfRange: return "yaw_velocity_out_of_range";
    case RejectReason::kYawAccelerationOutOfRange: return "yaw_acceleration_out_of_range";
    case RejectReason::kPitchOutOfRange: return "pitch_out_of_range";
    case RejectReason::kYawDiscontinuity: return "yaw_discontinuity";
    case RejectReason::kYawVelocityJump: return "yaw_velocity_jump";
    case RejectReason::kFeedbackInvalid: return "feedback_invalid";
    default: return "unknown";
  }
}

void SafetyState::reset() noexcept
{
  has_last_accepted = false;
  last_yaw_continuous = 0.0;
  last_yaw_velocity = 0.0;
  last_accepted_time = std::chrono::steady_clock::time_point{};
  has_pending = false;
  pending_yaw_continuous = 0.0;
  pending_yaw_velocity = 0.0;
  pending_time = std::chrono::steady_clock::time_point{};
}

SafetyOutput evaluate(const SafetyInput & input, const SafetyLimits & limits, SafetyState & state)
{
  SafetyOutput out;

  if (!input.plan || !input.plan->control || !input.target_valid) {
    // 无目标 / 无规划：不产生任何自动控制指令，调用方走既有 IDLE 通道。
    out.reason = RejectReason::kNoPlan;
    return out;
  }

  const Plan & plan = *input.plan;

  // 云台反馈无效或过期时，既无法复位姿态锚点，也无法做连续性判断，
  // 因此一律拒绝自动控制（宁可断开跟踪，也不下发无法验证的指令）。
  if (!input.feedback_valid || !std::isfinite(input.anchor_yaw)) {
    state.reset();
    out.reason = RejectReason::kFeedbackInvalid;
    return out;
  }

  // ── 1. 有限性 ──
  if (
    !std::isfinite(plan.yaw) || !std::isfinite(plan.yaw_vel) ||
    !std::isfinite(plan.yaw_acc) || !std::isfinite(plan.pitch)) {
    out.reason = RejectReason::kNonFinite;
    return out;
  }

  // ── 2. 幅值（全部复用 bridge 已在用的同一组限值）──
  if (std::abs(plan.pitch) > limits.max_abs_pitch_rad) {
    out.reason = RejectReason::kPitchOutOfRange;
    return out;
  }
  if (std::abs(plan.yaw_vel) > limits.max_abs_yaw_velocity_rad_s) {
    out.reason = RejectReason::kYawVelocityOutOfRange;
    return out;
  }
  if (std::abs(plan.yaw_acc) > limits.max_abs_yaw_acceleration_rad_s2) {
    out.reason = RejectReason::kYawAccelerationOutOfRange;
    return out;
  }

  // 选择连续性基准：优先使用“更新的”那一个（待续接候选 或 最后获准指令）。
  const bool use_pending =
    state.has_pending && (!state.has_last_accepted || state.pending_time >= state.last_accepted_time);
  const bool has_reference = use_pending || state.has_last_accepted;
  const double ref_yaw_continuous =
    use_pending ? state.pending_yaw_continuous : state.last_yaw_continuous;
  const double ref_yaw_velocity =
    use_pending ? state.pending_yaw_velocity : state.last_yaw_velocity;
  const auto ref_time = use_pending ? state.pending_time : state.last_accepted_time;

  // ── 3. ±π 展开 ──
  // 先把当前云台 yaw 映射到基准所在的连续分支，再展开本帧目标角。
  // 这样正常的 ±π 跨界只表现为很小的角度增量，不会被误判成 360° 跳变；
  // 展开结果与 ul_bcp::GimbalAngleAdapter::nearest_equivalent_angle 同余，
  // 因此与 GimbalBridgeClient 实际发出的 0x22 数值物理等价。
  const double anchor_yaw =
    has_reference ?
      ref_yaw_continuous + std::remainder(input.anchor_yaw - ref_yaw_continuous, kTwoPi) :
      input.anchor_yaw;
  const double yaw_continuous = anchor_yaw + std::remainder(plan.yaw - anchor_yaw, kTwoPi);
  out.yaw_continuous = yaw_continuous;

  // ── 4. 与基准指令的连续性 ──
  if (has_reference) {
    const double elapsed = std::chrono::duration<double>(input.now - ref_time).count();
    out.elapsed_s = elapsed;
    if (elapsed > 0.0 && elapsed <= limits.continuity_check_max_gap_s) {
      out.continuity_checked = true;
      const double elapsed_effective = std::max(elapsed, kPlannerDt);

      // 角度：在 elapsed 内以最大角速度能转过的角度 + 既有跳变余量
      const double step = std::abs(yaw_continuous - ref_yaw_continuous);
      const double allowed_step =
        limits.max_abs_yaw_velocity_rad_s * elapsed_effective + limits.max_yaw_jump_margin_rad;
      if (step > allowed_step) {
        // 记下这一帧候选，允许下一帧与它续接：单次跳变只断控一帧。
        state.has_pending = true;
        state.pending_yaw_continuous = yaw_continuous;
        state.pending_yaw_velocity = plan.yaw_vel;
        state.pending_time = input.now;
        out.reason = RejectReason::kYawDiscontinuity;
        return out;
      }

      // 速度：在 elapsed 内以最大角加速度能改变的角速度
      const double velocity_step = std::abs(plan.yaw_vel - ref_yaw_velocity);
      const double allowed_velocity_step =
        limits.max_abs_yaw_acceleration_rad_s2 * elapsed_effective;
      if (velocity_step > allowed_velocity_step) {
        out.reason = RejectReason::kYawVelocityJump;
        return out;
      }
    }
    // elapsed 超过 continuity_check_max_gap_s 时不做连续性比对：
    // 这是既有约束的语义（长时间中断后重新捕获），但幅值检查依然生效。
  }

  // ── 5. 放行 ──
  // MPC 任一轴不收敛即为降级跟踪：允许继续跟，但绝不允许开火。
  out.degraded_tracking = plan.solver_invoked && (!plan.mpc_yaw_ok || !plan.mpc_pitch_ok);
  out.allow_control = true;
  out.allow_fire = !out.degraded_tracking && plan.fire;
  // 数值原样透传，不做任何 clamp，保证角度 / 速度 / 加速度彼此一致。
  out.yaw = plan.yaw;
  out.yaw_velocity = plan.yaw_vel;
  out.yaw_acceleration = plan.yaw_acc;
  out.pitch = plan.pitch;
  out.reason = RejectReason::kNone;

  state.has_last_accepted = true;
  state.last_yaw_continuous = yaw_continuous;
  state.last_yaw_velocity = plan.yaw_vel;
  state.last_accepted_time = input.now;
  state.has_pending = false;
  return out;
}

}  // namespace ul
}  // namespace auto_aim
