#ifndef AUTO_AIM__UL_FIRE_CONTROL_HPP
#define AUTO_AIM__UL_FIRE_CONTROL_HPP

#include <limits>
#include <string>

#include "tasks/auto_aim/planner/planner.hpp"

namespace auto_aim
{
namespace ul
{

// =============================================================================
// UL 普通自瞄火控判定（视觉侧唯一实现）
//
// 职责边界：
//   Planner 负责“弹道 + MPC + 规划/实际云台角度”这一层的数值门控，
//   结果体现在 Plan::fire / gate_* 字段；
//   本模块负责把**视觉侧还能自己判断的事情**补齐并按层给出拒绝原因：
//     目标有效、真实观测时效、弹道有效性、弹速可信度、云台反馈时效、
//     UL 输出安全层是否放行、发射机构是否安装。
//
// 为什么单独成模块：
//   1. UL 主程序（standard_mpc_ul）与 ul_offline_link_test 必须使用同一份
//      判定逻辑，不能各写一套（此前“主程序能开火、测试不能开火”的隐患来源）；
//   2. 原英雄 / UC 走 planner.cpp 的既有接口，不引用本模块，行为完全不变；
//   3. 纯函数 + 纯结构，不依赖 ROS2 / tinyMPC，可单元测试。
//
// 安全原则：fail-closed。所有输入默认 false / 无穷大龄期，
// 任何一项缺失（无目标、无观测时间、弹速不可信、反馈无效）都禁止开火，
// 不存在靠默认值 true 绕过的路径。
//
// 本模块**不判断** H723 是否真的击发：那需要真实下位机执行反馈，
// 上位机任何计数都不能推断为 actual_fire。
// =============================================================================

enum class FireRejectReason : int
{
  kNone = 0,
  kNoTarget = 1,                 // Tracker 没有有效目标
  kTargetStale = 2,              // 最近一次真实装甲板观测超时（EKF 预测不算）
  kBallisticInvalid = 3,         // 无弹道解 / plan.control == false
  kBulletSpeedUntrusted = 4,     // 弹速只有默认回退值，没有可信依据
  kYawMpcNotConverged = 5,       // Yaw 轴 MPC 未收敛
  kPitchMpcNotConverged = 6,     // Pitch 轴 MPC 未收敛
  kMpcTrackingError = 7,         // MPC 轨迹 vs 射击参考轨迹误差超限
  kPlanShootError = 8,           // 规划角 vs 射击目标角误差超限
  kGimbalYawError = 9,           // 实际云台 Yaw 未到位
  kGimbalPitchError = 10,        // 实际云台 Pitch 未到位
  kFeedbackInvalid = 11,         // 0x23 云台反馈无效 / 过期
  kOutputSafetyRejected = 12,    // UL 输出安全层否决
  kLauncherNotInstalled = 13,    // 发射机构未安装（视觉只做瞄准）
  kSpinWindowClosed = 14,        // 旋转靶模式：预测弹丸到达时装甲板未进入正前方命中窗口
};

const char * to_string(FireRejectReason reason) noexcept;

// ── 弹速可信度 ──────────────────────────────────────────────────────────────
//
// 三类来源必须严格区分，禁止把 bullet_speed_mmps > 0 直接当成“可信弹速”：
//   kMeasured : H723 0x24 上报的实测弹速，且状态新鲜
//   kFixed    : 配置里明确验收过、允许使用的固定弹速
//   kFallback : 仅为离线规划准备的默认回退值，**不得单独授予开火许可**
enum class BulletSpeedSource : int
{
  kNone = 0,
  kMeasured = 1,
  kFixed = 2,
  kFallback = 3,
};

const char * to_string(BulletSpeedSource source) noexcept;

struct BulletSpeedObservation
{
  bool measured_fresh{false};   // 0x24 可信 && 新鲜
  double measured_mps{0.0};     // 实测弹速（m/s）
  double fixed_mps{0.0};        // 明确验收的固定弹速，<=0 表示未配置
  bool fixed_trusted{false};    // 该固定值是否已被明确验收
  double fallback_mps{0.0};     // 规划回退值
};

struct BulletSpeedResolution
{
  double mps{0.0};
  bool trusted{false};
  BulletSpeedSource source{BulletSpeedSource::kNone};
};

// 纯函数：同样的输入永远得到同样的输出。优先级 measured > fixed > fallback。
BulletSpeedResolution resolve_bullet_speed(const BulletSpeedObservation & observation) noexcept;

// ── 规划期与开火期的弹速证据一致性 ──────────────────────────────────────────
//
// UL 每轮规划开始时取得**一次** BulletSpeedStatus，规划（弹道求解）与火控
// （可信度判定）共用同一份快照，避免“用 25 m/s 回退值算轨迹、却用另一份
// 可信弹速授予开火许可”。
//
// 规划结束时（MPC 与输出安全检查完成后）必须再取一次状态复核：
// 如果期间实测弹速过期、来源改变或数值变化，则这一帧禁止开火 ——
// 不能用**新的**弹速许可为**旧的**轨迹背书。
struct BulletSpeedEvidence
{
  double mps{0.0};
  bool trusted{false};
  BulletSpeedSource source{BulletSpeedSource::kNone};
  bool measured_fresh{false};
};

// 纯函数：证据在规划期间是否仍然成立。
// 任一条件不满足即返回 false（fail-closed）：
//   1. 规划开始时就没有可信证据；
//   2. 结束时已不可信（实测过期 / 链路失效 / 固定值被撤销）；
//   3. 来源发生变化（不能拿另一份证据给旧轨迹背书）；
//   4. 数值发生变化（弹速变了，旧轨迹的弹道就不再成立）；
//   5. 实测来源在结束时不再新鲜。
bool evidence_still_valid(
  const BulletSpeedEvidence & start, const BulletSpeedEvidence & end) noexcept;

// ── 配置（全部来自 UL 专用 yaml：configs/ul_bridge_client*.yaml）────────────
struct FireControlConfig
{
  double target_stale_s{0.100};              // target_stale_ms = 100
  bool launcher_installed{false};            // 发射机构是否安装（默认未安装）
  bool require_bullet_speed_trusted{true};   // 是否要求弹速可信
  double fallback_bullet_speed_mps{25.0};    // 仅规划用
  double fixed_bullet_speed_mps{0.0};        // 0 = 未配置
  bool fixed_bullet_speed_trusted{false};
  double fire_yaw_error_rad{0.05235987755982989};    // 3.0 deg
  double fire_pitch_error_rad{0.05235987755982989};  // 3.0 deg

  bool valid() const noexcept;
  static FireControlConfig from_yaml(const std::string & ul_config_path);
};

// ── 输入 ────────────────────────────────────────────────────────────────────
struct FireControlInput
{
  const Plan * plan{nullptr};                // 本帧 Planner 输出，nullptr = 无计划

  bool target_valid{false};                  // Tracker 本帧是否给出目标
  bool has_target_observation{false};        // 是否曾经有过真实装甲板观测
  double target_observation_age_s{std::numeric_limits<double>::infinity()};

  bool feedback_valid{false};                // 0x23 反馈在线且未超时
  bool bullet_speed_trusted{false};
  BulletSpeedSource bullet_speed_source{BulletSpeedSource::kNone};

  bool output_safety_allow_control{false};   // UL 输出安全层：允许控制
  bool output_safety_allow_fire{false};      // UL 输出安全层：允许开火
};

// ── 输出：逐层诊断 + 两级结论 ───────────────────────────────────────────────
struct FireControlDecision
{
  // 两级结论
  bool vision_wants_fire{false};    // 视觉认为满足射击条件
  bool client_fire_request{false};  // 视觉客户端提出自动开火请求（含发射机构安装）
  FireRejectReason reason{FireRejectReason::kNoTarget};

  // 逐层展开（全部只读诊断，不参与控制量计算）
  bool target_valid{false};
  bool target_fresh{false};
  bool ballistic_valid{false};
  bool bullet_speed_trusted{false};
  BulletSpeedSource bullet_speed_source{BulletSpeedSource::kNone};

  bool solver_invoked{false};
  bool yaw_mpc_ok{false};
  bool pitch_mpc_ok{false};
  bool mpc_tracking_ok{false};
  bool plan_shoot_ok{false};
  bool gimbal_yaw_ok{false};
  bool gimbal_pitch_ok{false};

  double mpc_tracking_error{std::numeric_limits<double>::quiet_NaN()};
  double plan_shoot_error{std::numeric_limits<double>::quiet_NaN()};
  double gimbal_yaw_error{std::numeric_limits<double>::quiet_NaN()};
  double gimbal_pitch_error{std::numeric_limits<double>::quiet_NaN()};

  bool feedback_fresh{false};
  bool output_safety_ok{false};
  bool launcher_installed{false};
  // 旋转靶模式命中时序窗口（Plan::gate_spin_ok）。普通自瞄路径恒为 true。
  bool spin_window_ok{true};
};

// 纯函数：按固定顺序逐层判定，返回第一个失败层作为 reason。
// 顺序即“排障顺序”：目标 -> 时效 -> 弹道 -> 弹速 -> MPC -> 到位 -> 反馈 -> 安全层 -> 机构。
FireControlDecision evaluate(
  const FireControlInput & input, const FireControlConfig & config) noexcept;

}  // namespace ul
}  // namespace auto_aim

#endif  // AUTO_AIM__UL_FIRE_CONTROL_HPP
