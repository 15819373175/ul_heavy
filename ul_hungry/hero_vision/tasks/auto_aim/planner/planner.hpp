#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <cstdint>
#include <list>
#include <optional>
#include <string>
#include <vector>

#include "quintic_trajectory.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

enum class TrajectoryPlannerType
{
  MPC,
  QUINTIC
};

// ─────────────────────────────────────────────────────────────────────────
// Stage-1 离线诊断结构（只读）
//
// 这些结构只在 Planner::set_diagnostics(true) 时被填写，供离线测试落盘。
// 它们 **不参与任何控制量计算**：plan() 的数值路径在开关打开/关闭时完全一致。
// 与 Plan 里的 float 版诊断字段并存：Plan 字段保持原有类型与语义不变，
// 这里额外给出 double 精度残差、完整终止判据和未收敛候选解。
// ─────────────────────────────────────────────────────────────────────────
struct MpcAxisDiag
{
  bool invoked = false;      // 本帧该轴是否真的调用了 tiny_solve
  int return_code = 0;       // tiny_solve 返回值
  int work_status = 0;       // work->status（1 = TINY_SOLVED，11 = TINY_UNSOLVED）
  int solution_solved = 0;   // solution->solved
  int iter = 0;              // 实际迭代次数
  int max_iter = 0;          // 本次求解使用的 max_iter
  double pri_state = 0.0;    // primal_residual_state
  double pri_input = 0.0;    // primal_residual_input
  double dua_state = 0.0;    // dual_residual_state
  double dua_input = 0.0;    // dual_residual_input
  double abs_pri_tol = 0.0;
  double abs_dua_tol = 0.0;
  double rho = 0.0;          // cache->rho（自适应 rho 关闭时为常数）
  double solve_us = 0.0;     // 本轴计入的求解耗时（双轴合计，见 plan_impl）
  bool pass_pri_state = false;
  bool pass_pri_input = false;
  bool pass_dua_state = false;
  bool pass_dua_input = false;
  bool used_fallback = false;

  // 未收敛候选解：来自 solution->x / solution->u。
  // solve() 在正常收敛和迭代耗尽两条路径上都会写入 solution，
  // 因此这里记录的是求解器实际的最后候选，而不是 Plan 默认值 0。
  bool candidate_valid = false;
  double cand_x = 0.0;       // 中心点状态（±π 展开后的绝对角 = + yaw0）
  double cand_xvel = 0.0;    // 中心点速度
  double cand_u = 0.0;       // 中心点输入（加速度）
  int cand_cols = 0;         // solution->x 列数（应等于 HORIZON）

  // ── 求解前快照（仅在 snapshot_requested 时填写）──
  // 用于离线复现：x0 / Xref / Uref 是本次求解的输入，
  // warm_* 是 tiny_solve 进入前的迭代状态（warm start）。
  // 只保存 x0 + 参考轨迹不足以复现带 warm start 的原始结果，故一并保存。
  bool warm_valid = false;
  Eigen::MatrixXd pre_x0;
  Eigen::MatrixXd pre_Xref;
  Eigen::MatrixXd pre_Uref;
  Eigen::MatrixXd warm_x;
  Eigen::MatrixXd warm_u;
  Eigen::MatrixXd warm_v;
  Eigen::MatrixXd warm_vnew;
  Eigen::MatrixXd warm_z;
  Eigen::MatrixXd warm_znew;
  Eigen::MatrixXd warm_g;
  Eigen::MatrixXd warm_y;
};

/// 一次 calculate_aim() 采样的完整证据（中心差分需要的三个邻点都在这里）
struct AimSampleDiag
{
  int step = 0;              // 相对标称窗口中心的前瞻步数（单位 DT）
  double t_rel = 0.0;        // step * DT
  int armor_index = -1;      // 该步实际选中的装甲板索引
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
  double yaw = 0.0;          // 绝对瞄准角
  double yaw_rel = 0.0;      // limit_rad(yaw - yaw0)，即写进 traj 的同一量
  double pitch = 0.0;
};

struct PlanDiag
{
  bool enabled = false;
  bool snapshot_requested = false;  // 调用方本帧请求求解前快照（离线指定窗口）
  MpcAxisDiag yaw;
  MpcAxisDiag pitch;

  bool trajectory_valid = false;
  Eigen::Matrix<double, 4, HORIZON> trajectory = Eigen::Matrix<double, 4, HORIZON>::Zero();
  std::vector<AimSampleDiag> aims;  // step = -51 .. +49

  int model_armors = 0;      // 模型内 armor 数 = armor_xyza_list().size()
  int detected_armors = 0;   // 本帧检测数（由调用方在 plan() 前后填写）
};

// ─────────────────────────────────────────────────────────────────────────
// 火控门控计数（只读诊断）
//
// Planner 内部对“开火”共三层判定，每层都可能单独拒绝。这里分别累计各层
// 的拒绝次数，用于回答“到底卡在哪一层”，而不是只有一个总 fire=false。
//
//   mpc_tracking_rejects : MPC 求解轨迹 vs 参考轨迹（HORIZON/2 + 2 步）误差
//                          超过 fire_thresh —— 对应 plan_impl 里的第一个门控
//   plan_shoot_rejects   : 规划角 vs 目标角（plan_shoot_error）
//   gimbal_yaw_rejects   : 实际云台 Yaw vs 射击目标 Yaw
//   gimbal_pitch_rejects : 实际云台 Pitch vs 射击目标 Pitch（UL 专用，默认关闭）
//
// 只有“本帧本来可以开火（fire_before_safety_gate == true）”的帧才会被计数，
// 因此这些数字直接等于“该层单独否决了多少次”。
// ─────────────────────────────────────────────────────────────────────────
struct FireGateStats
{
  std::uint64_t mpc_tracking_rejects{0};
  std::uint64_t plan_shoot_rejects{0};
  std::uint64_t gimbal_yaw_rejects{0};
  std::uint64_t gimbal_pitch_rejects{0};
  // 旋转靶跟随+开火模式专用：命中时序窗口（plan.gate_spin_ok）未打开的帧数
  std::uint64_t spin_window_rejects{0};
  std::uint64_t fire_true_frames{0};

  void reset() noexcept
  {
    mpc_tracking_rejects = 0;
    plan_shoot_rejects = 0;
    gimbal_yaw_rejects = 0;
    gimbal_pitch_rejects = 0;
    spin_window_rejects = 0;
    fire_true_frames = 0;
  }
};

struct Plan
{
  bool control = false;
  bool fire = false;
  float target_yaw = 0.0F;
  float target_pitch = 0.0F;
  float yaw = 0.0F;
  float yaw_vel = 0.0F;
  float yaw_acc = 0.0F;
  float pitch = 0.0F;
  float pitch_vel = 0.0F;
  float pitch_acc = 0.0F;
  float current_yaw = 0.0F;
  float current_pitch = 0.0F;

  float plan_shoot_error = 0.0F;
  float gimbal_plan_error = 0.0F;
  float gimbal_shoot_error = 0.0F;
  bool quintic_active = false;
  float quintic_duration = 0.0F;
  int trajectory_planner_type = 0;
  bool fire_before_safety_gate = false;
  bool fire_after_safety_gate = false;

  // ───────────────────────────────────────────────────────────────────────
  // UL 只读诊断扩展
  //
  // 以下字段只用于离线定位和 UL 输出安全检查，**不参与任何控制量计算**，
  // 也不会改变上面任何一个既有字段的取值。原英雄车调用方（standard_mpc 等）
  // 可以完全忽略它们。
  //
  // solver_invoked 是本组字段的关键：无目标帧、弹道不可解帧都不会进入求解器，
  // 此时 solver_invoked == false，调用方不得把 mpc_yaw_ok/mpc_pitch_ok 或
  // Planner::last_solve_ok() 当作本帧结果，否则等于沿用上一帧的陈旧状态。
  // ───────────────────────────────────────────────────────────────────────
  bool solver_invoked = false;       // 本帧是否真的调用了 MPC 求解器
  bool mpc_yaw_ok = false;           // 本帧 Yaw 轴求解器返回收敛
  bool mpc_pitch_ok = false;         // 本帧 Pitch 轴求解器返回收敛
  bool yaw_used_fallback = false;    // Yaw 轴退回参考轨迹
  bool pitch_used_fallback = false;  // Pitch 轴退回参考轨迹
  int mpc_yaw_status = 0;            // tiny_solve 返回码
  int mpc_pitch_status = 0;
  int mpc_yaw_iter = 0;              // 求解器实际迭代次数
  int mpc_pitch_iter = 0;
  float mpc_yaw_primal = 0.0F;       // 原始残差（收敛判据用）
  float mpc_pitch_primal = 0.0F;
  float mpc_yaw_dual = 0.0F;         // 对偶残差
  float mpc_pitch_dual = 0.0F;
  float mpc_yaw_vel = 0.0F;          // 求解器原始 Yaw 速度（仅收敛时有效）
  float ref_yaw_vel = 0.0F;          // 参考轨迹在 HALF_HORIZON 的 Yaw 速度
  float ref_yaw_acc = 0.0F;          // 参考轨迹中心差分 Yaw 加速度（仅诊断）
  bool fire_gate_suppressed = false;  // apply_fire_safety 把 fire 关掉的标记

  // ───────────────────────────────────────────────────────────────────────
  // 火控逐层诊断（只读，不改变任何控制量 / 不改 fire 的数值判定路径）
  //
  // 这些字段把“为什么不能开火”拆到具体门控上：
  //   gate_mpc_tracking_ok : MPC 跟踪误差（HORIZON/2 + 2 步）< fire_thresh
  //   gate_plan_shoot_ok   : |规划角 - 目标角| <= max_plan_shoot_error
  //   gate_gimbal_yaw_ok   : |实际 Yaw - 目标 Yaw| <= max_gimbal_shoot_error
  //   gate_gimbal_pitch_ok : |实际 Pitch - 目标 Pitch| <= max_gimbal_pitch_error
  //                          （默认不启用，启用前恒为 true，原英雄行为不变）
  // ───────────────────────────────────────────────────────────────────────
  float mpc_tracking_error = 0.0F;   // hypot(yaw_err, pitch_err)
  float gimbal_yaw_error = 0.0F;     // |limit_rad(feedback[0] - target_yaw)|
  float gimbal_pitch_error = 0.0F;   // |feedback[2] - target_pitch|
  bool gate_mpc_tracking_ok = false;
  bool gate_plan_shoot_ok = false;
  bool gate_gimbal_yaw_ok = false;
  bool gate_gimbal_pitch_ok = true;
  // 旋转靶跟随+开火模式专用：预测弹丸到达时是否有一块板进入正前方命中窗口。
  // 普通自瞄路径恒为 true（不参与判定，原有行为不变）。
  bool gate_spin_ok = true;
  bool gimbal_pitch_gate_enabled = false;  // 本帧是否启用了 Pitch 到位门控
};


class Planner
{
public:
  Eigen::Vector4d debug_xyza;
  int debug_armor_id = -1;
  Planner(const std::string & config_path);

  Plan plan(Target target, double bullet_speed);
  Plan plan(std::optional<Target> target, double bullet_speed);
  Plan plan(
    Target target, double bullet_speed, float current_yaw, float current_yaw_vel,
    float current_pitch);
  Plan plan(
    std::optional<Target> target, double bullet_speed, float current_yaw, float current_yaw_vel,
    float current_pitch);
  Plan plan(Target target, double bullet_speed, float current_yaw, float current_pitch);
  Plan plan(std::optional<Target> target, double bullet_speed, float current_yaw, float current_pitch);

  // ─────────────────────────────────────────────────────────────────────
  // 旋转靶跟随+开火：瞄准静止的“正前方拦截点”（不再追随单块装甲板）
  //
  // aim_yaw / aim_pitch 为 spin::intercept() 给出的原始几何瞄准角（不含本类的
  // yaw_offset / pitch_offset，由本函数按原有标定补偿）。参考轨迹为常值，
  // 其余 MPC 求解、pitch 保护、MPC 跟踪误差门控、规划角/云台到位门控与
  // apply_fire_safety 全部复用原有实现。
  //
  // spin_window_ok = 预测弹丸到达时装甲板是否进入有效命中窗口（由 spin::intercept
  // 计算）。它作为额外一层门控与原有门控取与：任一原有门控失败或缺弹丸时序窗口
  // 都不会请求开火（plan.fire 与 plan.gate_spin_ok 同时反映）。
  // 仅跟随+开火模式调用；原英雄 / UC / standard3 路径不调用，行为不变。
  // ─────────────────────────────────────────────────────────────────────
  Plan plan_spin(
    double aim_yaw, double aim_pitch, ArmorName armor_name, bool spin_window_ok,
    float current_yaw, float current_yaw_vel, float current_pitch);

  // MPC 求解器健康查询
  bool last_solve_ok() const { return yaw_converged_ && pitch_converged_; }
  int64_t last_solve_time_us() const { return solve_time_us_; }
  TrajectoryPlannerType trajectory_planner_type() const { return trajectory_planner_type_; }

  // ─────────────────────────────────────────────────────────────────────
  // UL 火控接口（可选、向后兼容；不调用则原英雄/UC 行为完全不变）
  //
  // set_fire_tolerances(yaw_rad, pitch_rad)：
  //   覆盖“实际云台到位”门控的两个阈值，并**同时启用 Pitch 到位门控**。
  //   未启用时 gate_gimbal_pitch_ok 恒为 true，plan.fire 的判定与改动前逐位一致。
  //   阈值只作用于“实际云台 vs 射击目标”这一层，不触碰 MPC Q/R、HORIZON、
  //   参考轨迹、fire_thresh 与 max_plan_shoot_error。
  // ─────────────────────────────────────────────────────────────────────
  void set_fire_tolerances(double yaw_error_rad, double pitch_error_rad);
  bool gimbal_pitch_gate_enabled() const { return gimbal_pitch_gate_enabled_; }
  double gimbal_yaw_tolerance() const { return max_gimbal_shoot_error_; }
  double gimbal_pitch_tolerance() const { return max_gimbal_pitch_error_; }
  const FireGateStats & fire_gate_stats() const { return fire_gate_stats_; }
  void reset_fire_gate_stats() { fire_gate_stats_.reset(); }


  // ─────────────────────────────────────────────────────────────────────
  // Stage-1 离线诊断 / 分段回放接口（生产调用完全不使用）
  //
  // 1) set_diagnostics(true)：开始记录只读诊断（求解器残差、参考轨迹、
  //    每步选板）。仅影响 diag_ 内容，不影响 plan() 返回的任何数值。
  // 2) set_debug_now()：把"当前时间"注入预测路径，使 Tracker 与 Planner
  //    使用同一套逻辑时间。生产默认（未设置）仍使用 steady_clock::now()。
  // 3) reset_solver_state()：重建 TinyMPC 工作区（清空 warm start / dual /
  //    slack），Q/R/rho/max_iter/边界等参数保持完全不变。用于分段回放时
  //    不跨断档沿用上一片段的求解状态。
  // ─────────────────────────────────────────────────────────────────────
  void set_diagnostics(bool enabled);
  bool diagnostics_enabled() const { return diag_enabled_; }
  const PlanDiag & last_diag() const { return diag_; }
  PlanDiag & mutable_diag() { return diag_; }

  void set_debug_now(std::optional<std::chrono::steady_clock::time_point> now) { debug_now_ = now; }
  void clear_debug_now() { debug_now_.reset(); }
  bool has_debug_now() const { return debug_now_.has_value(); }

  void reset_solver_state();

  // 把某一轴的求解前输入 / 设置 / warm-start 工作区写成可复现文本快照。
  // 返回 false 表示该轴尚未求解过（未调用求解器），不会生成伪造数据。
  bool dump_axis_snapshot(const char * axis, const std::string & path, int frame_index) const;

private:
  struct AimResult
  {
    Eigen::Vector2d yaw_pitch;
    int armor_index;
    Eigen::Vector4d xyza;
  };

  struct ShootTrajectoryState
  {
    TrajectoryState yaw;
    double pitch = 0.0;
    double pitch_vel = 0.0;
    double pitch_acc = 0.0;
    int armor_index = -1;
    Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
  };

  double yaw_offset_;
  double pitch_offset_;
  double fire_thresh_;
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;
  double max_yaw_acc_;
  double max_pitch_acc_;

  TrajectoryPlannerType trajectory_planner_type_ = TrajectoryPlannerType::MPC;
  double quintic_min_duration_ = 0.020;
  double quintic_max_duration_ = 0.150;
  double quintic_duration_step_ = 0.005;
  double quintic_sample_dt_ = 0.001;
  double quintic_max_yaw_vel_ = 0.0;
  double quintic_switch_yaw_threshold_ = 5.0 / 57.3;
  double max_plan_shoot_error_;
  double max_gimbal_shoot_error_;
  // 实际 Pitch 到位门控（UL 专用；默认关闭 -> 原英雄行为不变）
  bool gimbal_pitch_gate_enabled_ = false;
  double max_gimbal_pitch_error_ = 0.0;

  // 火控逐层拒绝计数（只读诊断）
  FireGateStats fire_gate_stats_;

  TinySolver * yaw_solver_;
  TinySolver * pitch_solver_;

  QuinticTrajectoryPlanner quintic_planner_;
  std::chrono::steady_clock::time_point quintic_start_time_;
  TrajectoryState quintic_end_state_;
  int quintic_end_armor_index_ = -1;
  bool quintic_fallback_ = false;
  std::chrono::steady_clock::time_point last_quintic_warning_time_;

  bool had_target_ = false;
  bool last_plan_state_valid_ = false;
  TrajectoryState last_plan_state_;
  std::optional<ArmorName> last_target_name_;
  int last_selected_armor_index_ = -1;
  double last_shoot_yaw_ = 0.0;

  // ── MPC 选板滞回（防止等距处两块装甲板帧间反复切换）──
  int last_mpc_armor_index_ = -1;
  std::optional<ArmorName> last_mpc_target_name_;
  std::chrono::steady_clock::time_point last_mpc_armor_time_{};
  int pending_armor_index_ = -1;
  std::chrono::steady_clock::time_point pending_armor_time_{};

  // ── Pitch 视觉目标保护：单帧跳变剔除 + 限速 ──
  // 根因仍是 EKF/坐标变换/选板；这里只防止异常帧直接打到下位机。
  bool pitch_guard_valid_ = false;
  std::chrono::steady_clock::time_point pitch_guard_time_{};
  double pitch_guard_pitch_ = 0.0;
  double pitch_guard_target_pitch_ = 0.0;
  int pitch_guard_jump_count_ = 0;
  bool pitch_guard_has_rejected_ = false;
  double pitch_guard_rejected_pitch_ = 0.0;
  double pitch_guard_rejected_target_pitch_ = 0.0;
  std::optional<ArmorName> pitch_guard_target_name_;

  // MPC 收敛诊断（每次 plan() 更新）
  bool yaw_converged_ = true;
  bool pitch_converged_ = true;
  int64_t solve_time_us_ = 0;

  // ── Stage-1 离线诊断状态（默认全部关闭，不影响控制）──
  std::string config_path_;   // reset_solver_state() 需要重新读取同一份 yaml
  PlanDiag diag_;
  bool diag_enabled_ = false;
  std::optional<std::chrono::steady_clock::time_point> debug_now_;

  std::chrono::steady_clock::time_point now_or_real() const
  {
    return debug_now_.has_value() ? debug_now_.value() : std::chrono::steady_clock::now();
  }

  void fill_axis_diag(MpcAxisDiag & out, TinySolver * solver, int return_code) const;
  void capture_axis_pre(MpcAxisDiag & out, TinySolver * solver) const;
  void push_aim_sample(int step, const AimResult & aim, double yaw0);

  Plan plan_impl(
    Target target, double bullet_speed, const std::optional<Eigen::Vector3d> & gimbal_feedback);
  // 由参考轨迹出发完成 MPC 求解、Plan 组装、pitch 保护与全部门控（plan_impl /
  // plan_spin 共用）。spin_window_ok 仅 plan_spin 传入 false/true；plan_impl 恒为
  // true，从而原有路径逐位不变。
  Plan solve_and_assemble(
    const Trajectory & traj, double yaw0, ArmorName armor_name, bool spin_window_ok,
    const std::optional<Eigen::Vector3d> & gimbal_feedback, const Target * diag_target);
  Plan plan_quintic(
    Target target, double bullet_speed, const std::optional<Eigen::Vector3d> & gimbal_feedback);

  void setup_yaw_solver(const std::string & config_path);
  void setup_pitch_solver(const std::string & config_path);

  AimResult calculate_aim(
    const Target & target, double bullet_speed, std::optional<int> armor_index = std::nullopt);
  Eigen::Matrix<double, 2, 1> aim(const Target & target, double bullet_speed);
  int select_armor_index(const Target & target);
  void apply_pitch_target_guard(Plan & plan, ArmorName target_name);
  void reset_pitch_guard();
  Trajectory get_trajectory(
    Target & target, double yaw0, double bullet_speed,
    std::optional<int> armor_index = std::nullopt);
  ShootTrajectoryState get_shoot_state(Target target, double bullet_speed, double dt);
  bool generate_quintic_transition(
    Target target, double bullet_speed, const TrajectoryState & start);
  void apply_fire_safety(
    Plan & plan, bool target_valid, const std::optional<Eigen::Vector3d> & gimbal_feedback);
  void reset_quintic_tracking();
};

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP
