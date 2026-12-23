// =============================================================================
// UL 最小安全输出检查 —— 单元测试
//
// 只测纯逻辑 auto_aim::ul::evaluate()，不依赖 ROS2 / tinyMPC / 摄像头。
// 限值来自真实配置 configs/ul_bridge_client.yaml，因此同时验证了
// “不新增第二套独立限值” 这一约束。
// =============================================================================

#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "tasks/auto_aim/planner/ul_output_safety.hpp"

namespace ul = auto_aim::ul;
using Clock = std::chrono::steady_clock;

namespace
{

int g_checks = 0;
int g_failures = 0;

void check(bool ok, const std::string & name, const std::string & detail = "")
{
  ++g_checks;
  if (!ok) ++g_failures;
  std::printf("  [%s] %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(),
              detail.empty() ? "" : "  -- ", detail.c_str());
}

Clock::time_point t_ms(long long ms)
{
  return Clock::time_point{} + std::chrono::milliseconds(ms);
}

// 构造一条 MPC 输出。yaw_ok/pitch_ok 决定该轴走收敛分支还是降级分支。
auto_aim::Plan make_plan(
  bool yaw_ok, bool pitch_ok, float yaw, float yaw_vel, float yaw_acc, float pitch, bool fire)
{
  auto_aim::Plan plan;
  plan.control = true;
  plan.trajectory_planner_type = 0;
  plan.solver_invoked = true;
  plan.mpc_yaw_ok = yaw_ok;
  plan.mpc_pitch_ok = pitch_ok;
  plan.yaw_used_fallback = !yaw_ok;
  plan.pitch_used_fallback = !pitch_ok;
  plan.yaw = yaw;
  plan.yaw_vel = yaw_vel;
  plan.yaw_acc = yaw_acc;
  plan.pitch = pitch;
  plan.target_yaw = yaw;
  plan.target_pitch = pitch;
  plan.fire = fire;
  plan.fire_before_safety_gate = fire;
  return plan;
}

ul::SafetyInput make_input(
  const auto_aim::Plan & plan, double anchor_yaw, long long now_ms,
  bool feedback_valid = true, bool target_valid = true)
{
  ul::SafetyInput input;
  input.plan = &plan;
  input.target_valid = target_valid;
  input.feedback_valid = feedback_valid;
  input.anchor_yaw = anchor_yaw;
  input.now = t_ms(now_ms);
  return input;
}

}  // namespace
int main(int argc, char * argv[])
{
  const std::string config_path =
    argc > 1 ? argv[1] : std::string("configs/ul_bridge_client.yaml");

  std::printf("==============================================================\n");
  std::printf("UL 最小安全输出检查 单元测试\n");
  std::printf("==============================================================\n");
  std::printf("  限值来源 : %s\n", config_path.c_str());

  ul::SafetyLimits limits;
  try {
    limits = ul::SafetyLimits::from_yaml(config_path);
  } catch (const std::exception & e) {
    std::printf("  [FAIL] 无法读取限值: %s\n", e.what());
    return 2;
  }
  std::printf(
    "  |yaw_vel|<=%.4f rad/s  |yaw_acc|<=%.1f rad/s^2  |pitch|<=%.4f rad\n",
    limits.max_abs_yaw_velocity_rad_s, limits.max_abs_yaw_acceleration_rad_s2,
    limits.max_abs_pitch_rad);
  std::printf(
    "  jump_margin=%.4f rad  continuity_gap=%.3f s\n\n",
    limits.max_yaw_jump_margin_rad, limits.continuity_check_max_gap_s);

  // ── 用例 1：MPC 正常收敛且合法 -> 原样通过，数值逐位不变 ──
  {
    std::printf("[用例1] MPC 正常收敛且输出合法\n");
    ul::SafetyState state;
    const auto plan = make_plan(true, true, 0.500F, 1.250F, 6.000F, 0.050F, true);
    const auto out = ul::evaluate(make_input(plan, 0.300, 1000), limits, state);
    check(out.allow_control, "允许下发");
    check(out.allow_fire, "允许开火（双轴收敛且 plan.fire=true）");
    check(!out.degraded_tracking, "不标记为降级跟踪");
    check(out.reason == ul::RejectReason::kNone, "无拒绝原因");
    check(out.yaw == plan.yaw, "yaw 数值未被改动");
    check(out.yaw_velocity == plan.yaw_vel, "yaw_vel 数值未被改动");
    check(out.yaw_acceleration == plan.yaw_acc, "yaw_acc 数值未被改动");
    check(out.pitch == plan.pitch, "pitch 数值未被改动");
  }
  // ── 用例 2：MPC 未收敛，fallback 合法且连续 -> 允许跟踪但强制禁火 ──
  {
    std::printf("[用例2] MPC 未收敛，fallback 合法且连续\n");
    ul::SafetyState state;
    // 先给一条合法的收敛指令，建立连续性基准
    const auto first = make_plan(true, true, 0.500F, 1.000F, 5.000F, 0.050F, true);
    const auto out0 = ul::evaluate(make_input(first, 0.400, 1000), limits, state);
    check(out0.allow_control, "基准帧被接受");

    // 下一帧 yaw 轴未收敛，降级到参考轨迹；yaw 加速度被清零（不允许用未收敛的加速度）
    const auto fb = make_plan(false, true, 0.530F, 1.000F, 0.000F, 0.052F, false);
    const auto out = ul::evaluate(make_input(fb, 0.410, 1033), limits, state);
    check(out.allow_control, "允许继续降级跟踪");
    check(!out.allow_fire, "强制禁火（降级跟踪不得开火）");
    check(out.degraded_tracking, "标记为降级跟踪");
    check(out.reason == ul::RejectReason::kNone, "无拒绝原因");
    check(out.yaw_velocity == fb.yaw_vel, "yaw_vel 数值未被改动");
    check(out.yaw_acceleration == 0.0F, "yaw_acc 保持 fallback 的 0");

    // fallback 下即使 plan.fire 被置为 true，也必须被强制关掉
    auto sneaky = make_plan(false, false, 0.540F, 1.000F, 0.000F, 0.052F, true);
    const auto out2 = ul::evaluate(make_input(sneaky, 0.420, 1066), limits, state);
    check(out2.allow_control, "fallback 仍允许跟踪");
    check(!out2.allow_fire, "fallback + plan.fire=true 仍必须禁火");
  }
  // ── 用例 3：fallback 速度超过 720°/s 上限 -> 拒绝 ──
  {
    std::printf("[用例3] fallback 候选速度超过 720 deg/s\n");
    ul::SafetyState state;
    const auto first = make_plan(true, true, 0.500F, 1.000F, 5.000F, 0.050F, true);
    ul::evaluate(make_input(first, 0.400, 1000), limits, state);

    // 复现基线 frame 93 的真实数值：参考轨迹差分给出 -38.077 rad/s
    const auto bad = make_plan(false, false, 0.520F, -38.077F, 0.000F, 0.050F, false);
    const auto out = ul::evaluate(make_input(bad, 0.405, 1033), limits, state);
    check(!out.allow_control, "拒绝下发");
    check(!out.allow_fire, "禁止开火");
    check(
      out.reason == ul::RejectReason::kYawVelocityOutOfRange,
      std::string("拒绝原因 = yaw_velocity_out_of_range，实际 ") + ul::to_string(out.reason));
    check(out.yaw == 0.0 && out.yaw_velocity == 0.0 && out.pitch == 0.0, "不输出任何异常数值");

    // 边界：最大可达 float 值应放行，下一个 float 应拒绝
    // 注意 double 上限转 float 会向上取整，因此用 nextafter 取真正不超限的 float。
    ul::SafetyState s2;
    const float vel_at_limit =
      std::nextafter(static_cast<float>(limits.max_abs_yaw_velocity_rad_s), 0.0F);
    check(
      static_cast<double>(vel_at_limit) <= limits.max_abs_yaw_velocity_rad_s,
      "边界采样值不超过限值");
    auto edge = make_plan(true, true, 0.500F, vel_at_limit, 1.0F, 0.05F, false);
    check(
      ul::evaluate(make_input(edge, 0.400, 2000), limits, s2).allow_control,
      "恰好等于上限时放行");

    ul::SafetyState s3;
    const float vel_over_limit = std::nextafter(vel_at_limit, 1e9F);
    auto over = make_plan(true, true, 0.500F, vel_over_limit, 1.0F, 0.05F, false);
    check(
      !ul::evaluate(make_input(over, 0.400, 3000), limits, s3).allow_control,
      "刚超过上限时拒绝");
  }
  // ── 用例 4：正常收敛但输出超限 -> 拒绝 ──
  {
    std::printf("[用例4] MPC 正常收敛但输出超限\n");
    ul::SafetyState state;
    const auto first = make_plan(true, true, 0.500F, 1.000F, 5.000F, 0.050F, true);
    ul::evaluate(make_input(first, 0.400, 1000), limits, state);

    // 4a. yaw 加速度超限（基线中曾出现 +50 rad/s^2 的收敛输出，此处用明显超限量）
    const auto acc_over = make_plan(true, true, 0.520F, 1.000F, 900.0F, 0.050F, true);
    const auto out_acc = ul::evaluate(make_input(acc_over, 0.405, 1033), limits, state);
    check(!out_acc.allow_control, "yaw 加速度超限 -> 拒绝下发");
    check(!out_acc.allow_fire, "yaw 加速度超限 -> 禁止开火");
    check(
      out_acc.reason == ul::RejectReason::kYawAccelerationOutOfRange,
      std::string("拒绝原因 = yaw_acceleration_out_of_range，实际 ") +
        ul::to_string(out_acc.reason));

    // 4b. pitch 超限（超过 60 deg）
    const auto pitch_over = make_plan(true, true, 0.520F, 1.000F, 1.0F, 1.500F, true);
    const auto out_pitch = ul::evaluate(make_input(pitch_over, 0.405, 1066), limits, state);
    check(!out_pitch.allow_control, "pitch 超限 -> 拒绝下发");
    check(
      out_pitch.reason == ul::RejectReason::kPitchOutOfRange,
      std::string("拒绝原因 = pitch_out_of_range，实际 ") + ul::to_string(out_pitch.reason));
  }
  // ── 用例 5：NaN / Inf -> 拒绝 ──
  {
    std::printf("[用例5] NaN / Inf\n");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    struct Case
    {
      const char * name;
      float yaw, yaw_vel, yaw_acc, pitch;
    };
    const Case cases[] = {
      {"yaw = NaN", static_cast<float>(nan), 1.0F, 1.0F, 0.05F},
      {"yaw_vel = Inf", 0.5F, static_cast<float>(inf), 1.0F, 0.05F},
      {"yaw_acc = NaN", 0.5F, 1.0F, static_cast<float>(nan), 0.05F},
      {"pitch = Inf", 0.5F, 1.0F, 1.0F, static_cast<float>(inf)},
    };
    for (const auto & c : cases) {
      ul::SafetyState state;
      const auto plan = make_plan(true, true, c.yaw, c.yaw_vel, c.yaw_acc, c.pitch, true);
      const auto out = ul::evaluate(make_input(plan, 0.4, 1000), limits, state);
      check(
        !out.allow_control && !out.allow_fire &&
          out.reason == ul::RejectReason::kNonFinite,
        std::string(c.name) + " -> 拒绝");
    }
  }

  // ── 用例 6：Yaw 正常跨越 ±π 不得被误判为 360° 跳变 ──
  {
    std::printf("[用例6] Yaw 正常跨越 +-pi\n");
    ul::SafetyState state;
    // 云台在 +3.10 rad 附近，指令也接近 +3.10
    const auto p1 = make_plan(true, true, 3.100F, 1.0F, 1.0F, 0.02F, false);
    const auto o1 = ul::evaluate(make_input(p1, 3.090, 1000), limits, state);
    check(o1.allow_control, "跨越前的指令被接受");

    // 下一帧云台已过 +pi，反馈回绕为 -3.10；MPC 目标角也回绕为 -3.130
    // 真实连续角只前进了 0.03 rad，必须放行
    const auto p2 = make_plan(true, true, -3.130F, 1.0F, 1.0F, 0.02F, false);
    const auto o2 = ul::evaluate(make_input(p2, -3.100, 1033), limits, state);
    check(o2.allow_control, "跨越 +-pi 后仍被接受（未误判为跳变）");
    check(
      o2.yaw_continuous > 3.0, "连续角已展开到 pi 之外",
      std::string("yaw_continuous=") + std::to_string(o2.yaw_continuous));

    // 反方向再跨回来
    const auto p3 = make_plan(true, true, 3.100F, 1.0F, 1.0F, 0.02F, false);
    const auto o3 = ul::evaluate(make_input(p3, 3.140, 1066), limits, state);
    check(o3.allow_control, "反向跨越 +-pi 仍被接受");
  }
  // ── 用例 7：不合理角度跳变 -> 拒绝 ──
  {
    std::printf("[用例7] 突然发生不合理角度跳变\n");
    ul::SafetyState state;
    const auto first = make_plan(true, true, 0.500F, 1.0F, 1.0F, 0.050F, false);
    ul::evaluate(make_input(first, 0.490, 1000), limits, state);

    // 30fps 下两帧间隔 33ms：最大可达角度 = 12.566*0.033 + 0.087 = 0.50 rad
    // 这里目标角一步跳 1.20 rad，物理上不可能，必须拒绝
    const auto jump = make_plan(true, true, 1.700F, 1.0F, 1.0F, 0.050F, false);
    const auto out = ul::evaluate(make_input(jump, 0.500, 1033), limits, state);
    check(!out.allow_control, "角度跳变 -> 拒绝下发");
    check(
      out.reason == ul::RejectReason::kYawDiscontinuity,
      std::string("拒绝原因 = yaw_discontinuity，实际 ") + ul::to_string(out.reason));

    // 速度突变同样不允许（超过 max_yaw_acc * dt 的可达范围）
    ul::SafetyState s2;
    const auto slow = make_plan(true, true, 0.500F, -2.0F, 1.0F, 0.050F, false);
    ul::evaluate(make_input(slow, 0.500, 2000), limits, s2);
    const auto fast = make_plan(true, true, 0.505F, 11.0F, 1.0F, 0.050F, false);
    const auto out_v = ul::evaluate(make_input(fast, 0.500, 2033), limits, s2);
    check(!out_v.allow_control, "速度突变 -> 拒绝下发");
    check(
      out_v.reason == ul::RejectReason::kYawVelocityJump,
      std::string("拒绝原因 = yaw_velocity_jump，实际 ") + ul::to_string(out_v.reason));
  }
  // ── 用例 8：反馈超时 / 目标丢失 -> 禁火并走无效控制路径 ──
  {
    std::printf("[用例8] 反馈超时 / 目标丢失\n");
    ul::SafetyState state;
    const auto first = make_plan(true, true, 0.500F, 1.0F, 1.0F, 0.050F, true);
    check(ul::evaluate(make_input(first, 0.490, 1000), limits, state).allow_control, "正常帧被接受");

    // 8a. 0x23 反馈超时（feedback_valid = false）
    const auto next = make_plan(true, true, 0.510F, 1.0F, 1.0F, 0.050F, true);
    const auto out_fb = ul::evaluate(make_input(next, 0.500, 1033, false, true), limits, state);
    check(!out_fb.allow_control, "反馈无效 -> 不下发控制");
    check(!out_fb.allow_fire, "反馈无效 -> 禁止开火");
    check(
      out_fb.reason == ul::RejectReason::kFeedbackInvalid,
      std::string("拒绝原因 = feedback_invalid，实际 ") + ul::to_string(out_fb.reason));
    check(!state.has_last_accepted, "反馈无效后连续性状态被清空");

    // 8b. 目标丢失（target_valid = false，planner 侧同样会给 control=false）
    const auto out_tg = ul::evaluate(make_input(next, 0.500, 1066, true, false), limits, state);
    check(!out_tg.allow_control, "目标丢失 -> 不下发控制");
    check(
      out_tg.reason == ul::RejectReason::kNoPlan,
      std::string("拒绝原因 = no_plan，实际 ") + ul::to_string(out_tg.reason));

    // 8c. planner 本身给出 control=false（无目标帧的默认 Plan）
    auto empty = auto_aim::Plan{};
    const auto out_ctrl = ul::evaluate(make_input(empty, 0.500, 1099, true, true), limits, state);
    check(!out_ctrl.allow_control, "plan.control=false -> 不下发控制");
    check(!out_ctrl.allow_fire, "plan.control=false -> 禁止开火");
  }
  // ── 用例 9：恢复正常后重新接受合法规划，不继承陈旧指令状态 ──
  {
    std::printf("[用例9] 拒绝后恢复正常\n");
    ul::SafetyState state;
    const auto good1 = make_plan(true, true, 0.500F, 1.0F, 1.0F, 0.050F, false);
    check(ul::evaluate(make_input(good1, 0.490, 1000), limits, state).allow_control, "正常帧被接受");

    // 连续 3 帧被拒绝（以超限为例）
    for (int i = 1; i <= 3; ++i) {
      const auto bad = make_plan(false, false, 0.500F, -38.077F, 0.0F, 0.050F, false);
      const auto out = ul::evaluate(make_input(bad, 0.500, 1000 + 33 * i), limits, state);
      check(!out.allow_control, std::string("第 ") + std::to_string(i) + " 帧拒绝");
    }

    // 拒绝期间 state 仍保留最后一条“已获准”指令（未被污染）
    check(state.has_last_accepted, "连续性状态仍指向最后一条获准指令");
    check(state.last_yaw_velocity == 1.0, "last_yaw_velocity 未被拒绝帧污染");

    // 恢复：一条合法且与最后获准指令连续的规划必须被重新接受
    const auto good2 = make_plan(true, true, 0.520F, 1.0F, 1.0F, 0.052F, true);
    const auto out = ul::evaluate(make_input(good2, 0.510, 1130), limits, state);
    check(out.allow_control, "恢复正常后重新接受合法规划");
    check(out.allow_fire, "恢复后允许开火（收敛且合法）");
    check(!out.degraded_tracking, "恢复后不再标记降级");
    check(out.reason == ul::RejectReason::kNone, "恢复后无拒绝原因");
  }

  // ── 用例 10：长时间中断后（超过 continuity_check_max_gap_s）不做连续性比对，
  //            但幅值检查仍然生效 ──
  {
    std::printf("[用例10] 长时间中断后重新捕获\n");
    ul::SafetyState state;
    const auto first = make_plan(true, true, 0.500F, 1.0F, 1.0F, 0.050F, false);
    ul::evaluate(make_input(first, 0.490, 1000), limits, state);

    // 间隔 1 s（> 0.2 s），角度变化大但仍在幅值限内 -> 允许重新捕获
    const auto far = make_plan(true, true, 2.000F, 1.0F, 1.0F, 0.050F, false);
    const auto out_far = ul::evaluate(make_input(far, 1.900, 2000), limits, state);
    check(out_far.allow_control, "中断超时后允许重新捕获");
    check(!out_far.continuity_checked, "本帧未做连续性比对");

    // 但超限指令依然必须拒绝
    const auto bad = make_plan(true, true, 2.010F, 30.0F, 1.0F, 0.050F, false);
    const auto out_bad = ul::evaluate(make_input(bad, 1.950, 2033), limits, state);
    check(!out_bad.allow_control, "中断后超限指令仍被拒绝");
  }

  // ── 用例 11：一次角度跳变只断控一帧，下一帧与候选续接后立即恢复 ──
  {
    std::printf("[用例11] 跳变后快速恢复（续接待续接候选）\n");
    ul::SafetyState state;
    const auto first = make_plan(true, true, 0.500F, 1.0F, 1.0F, 0.050F, true);
    ul::evaluate(make_input(first, 0.490, 1000), limits, state);

    // 目标重捕获：一帧内跳 1.2 rad，必须拒绝
    const auto jump = make_plan(true, true, 1.700F, 1.0F, 1.0F, 0.050F, true);
    const auto o1 = ul::evaluate(make_input(jump, 0.500, 1033), limits, state);
    check(!o1.allow_control, "跳变帧被拒绝");
    check(
      o1.reason == ul::RejectReason::kYawDiscontinuity, "拒绝原因 = yaw_discontinuity");

    // 下一帧与上一条候选续接（步长很小）-> 立即恢复控制，不用等 0.2 s
    const auto next = make_plan(true, true, 1.720F, 1.0F, 1.0F, 0.050F, true);
    const auto o2 = ul::evaluate(make_input(next, 0.600, 1066), limits, state);
    check(o2.allow_control, "与候选续接后立即恢复控制（不等 0.2 s）");
    check(o2.allow_fire, "恢复后收敛且合法 -> 允许开火");

    // 但连续第二次同样幅度的大跳仍然拒绝，续接机制不会变成连续放行
    ul::SafetyState s2;
    const auto a = make_plan(true, true, 0.500F, 1.0F, 1.0F, 0.050F, true);
    ul::evaluate(make_input(a, 0.490, 2000), limits, s2);
    const auto b = make_plan(true, true, 1.700F, 1.0F, 1.0F, 0.050F, true);
    check(!ul::evaluate(make_input(b, 0.500, 2033), limits, s2).allow_control, "第一次跳变拒绝");
    const auto c = make_plan(true, true, 3.200F, 1.0F, 1.0F, 0.050F, true);
    check(
      !ul::evaluate(make_input(c, 0.600, 2066), limits, s2).allow_control,
      "第二次同等幅度跳变仍拒绝（不因续接而连放）");
  }

  std::printf("\n==============================================================\n");
  std::printf("结果: %d 项检查, %d 项失败\n", g_checks, g_failures);
  std::printf("==============================================================\n");
  return g_failures == 0 ? 0 : 1;
}








