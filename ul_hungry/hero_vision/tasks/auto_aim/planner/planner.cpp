#include "planner.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
// 选板滞回：新板必须比当前板在水平距离上近超过该值才切换，避免等距点抖动。
constexpr double kArmorSwitchDistanceMargin = 0.03;  // m
// Pitch 目标保护：单帧跳变超过 10° 先拒一帧；连续出现时再按 4 rad/s 限速跟随。
constexpr double kPitchTargetJumpLimit = 10.0 * kPi / 180.0;  // rad
constexpr double kPitchTargetMaxRate = 4.0;  // rad/s
constexpr double kPitchGuardStaleTime = 0.15;  // s
}  // namespace

Planner::Planner(const std::string & config_path)
{
  config_path_ = config_path;
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  max_yaw_acc_ = tools::read<double>(yaml, "max_yaw_acc");
  max_pitch_acc_ = tools::read<double>(yaml, "max_pitch_acc");

  max_plan_shoot_error_ = fire_thresh_;
  max_gimbal_shoot_error_ =
    yaml["first_tolerance"] ? yaml["first_tolerance"].as<double>() / 57.3 : fire_thresh_;

  const auto planner_yaml = yaml["planner"];
  if (planner_yaml) {
    auto trajectory_type =
      planner_yaml["trajectory_type"] ? planner_yaml["trajectory_type"].as<std::string>() : "mpc";
    std::transform(
      trajectory_type.begin(), trajectory_type.end(), trajectory_type.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    if (trajectory_type == "quintic") {
      trajectory_planner_type_ = TrajectoryPlannerType::QUINTIC;
    } else {
      if (trajectory_type != "mpc") {
        tools::logger()->warn(
          "[Planner] Unknown trajectory_type '{}', falling back to MPC", trajectory_type);
      }
      trajectory_planner_type_ = TrajectoryPlannerType::MPC;
    }

    const auto quintic_yaml = planner_yaml["quintic"];
    if (quintic_yaml) {
      if (quintic_yaml["min_duration"])
        quintic_min_duration_ = quintic_yaml["min_duration"].as<double>();
      if (quintic_yaml["max_duration"])
        quintic_max_duration_ = quintic_yaml["max_duration"].as<double>();
      if (quintic_yaml["duration_step"])
        quintic_duration_step_ = quintic_yaml["duration_step"].as<double>();
      if (quintic_yaml["sample_dt"])
        quintic_sample_dt_ = quintic_yaml["sample_dt"].as<double>();
      if (quintic_yaml["max_yaw_vel"])
        quintic_max_yaw_vel_ = quintic_yaml["max_yaw_vel"].as<double>();
      if (quintic_yaml["max_yaw_acc"])
        max_yaw_acc_ = quintic_yaml["max_yaw_acc"].as<double>();
      if (quintic_yaml["switch_yaw_threshold"])
        quintic_switch_yaw_threshold_ = quintic_yaml["switch_yaw_threshold"].as<double>();
    }

    const auto fire_yaml = planner_yaml["fire"];
    if (fire_yaml) {
      if (fire_yaml["max_plan_shoot_error"])
        max_plan_shoot_error_ = fire_yaml["max_plan_shoot_error"].as<double>();
      if (fire_yaml["max_gimbal_shoot_error"])
        max_gimbal_shoot_error_ = fire_yaml["max_gimbal_shoot_error"].as<double>();
    }
  }

  if (quintic_max_yaw_vel_ <= 0.0 || !std::isfinite(quintic_max_yaw_vel_)) {
    // The project had no calibrated yaw velocity limit. 2*pi rad/s is the only existing
    // candidate limit (previously commented in buff_aimer.cpp) and must be calibrated on-robot.
    quintic_max_yaw_vel_ = 2.0 * M_PI;
    if (trajectory_planner_type_ == TrajectoryPlannerType::QUINTIC) {
      tools::logger()->warn(
        "[Planner] planner.quintic.max_yaw_vel missing/invalid; using uncalibrated 2*pi rad/s");
    }
  }

  const bool quintic_config_valid =
    std::isfinite(quintic_min_duration_) && std::isfinite(quintic_max_duration_) &&
    std::isfinite(quintic_duration_step_) && std::isfinite(quintic_sample_dt_) &&
    quintic_min_duration_ > 1e-6 && quintic_max_duration_ >= quintic_min_duration_ &&
    quintic_duration_step_ > 0.0 && quintic_sample_dt_ > 0.0 &&
    std::isfinite(max_yaw_acc_) && max_yaw_acc_ > 0.0 &&
    std::isfinite(quintic_switch_yaw_threshold_) && quintic_switch_yaw_threshold_ > 0.0;
  if (!quintic_config_valid) {
    tools::logger()->warn("[Planner] Invalid quintic configuration; falling back to MPC");
    trajectory_planner_type_ = TrajectoryPlannerType::MPC;
  }

  if (
    !std::isfinite(max_plan_shoot_error_) || max_plan_shoot_error_ <= 0.0 ||
    !std::isfinite(max_gimbal_shoot_error_) || max_gimbal_shoot_error_ <= 0.0) {
    tools::logger()->warn("[Planner] Invalid fire safety thresholds; using legacy thresholds");
    max_plan_shoot_error_ = fire_thresh_;
    max_gimbal_shoot_error_ =
      yaml["first_tolerance"] ? yaml["first_tolerance"].as<double>() / 57.3 : fire_thresh_;
  }

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);

  tools::logger()->info(
    "[Planner] trajectory planner: {}",
    trajectory_planner_type_ == TrajectoryPlannerType::MPC ? "mpc" : "quintic");
}

// 旋转靶跟随+开火：瞄准静止的正前方拦截点（不再追随单块装甲板）。
// 参考轨迹为常值（yaw 相对 yaw0 恒为 0，pitch 恒为 aim_pitch + pitch_offset，速度恒为 0）；
// 其余 MPC 求解 / pitch 保护 / 门控与 plan_impl 共用 solve_and_assemble，原路径行为不变。
Plan Planner::plan_spin(
  double aim_yaw, double aim_pitch, ArmorName armor_name, bool spin_window_ok,
  float current_yaw, float current_yaw_vel, float current_pitch)
{
  debug_armor_id = -1;
  const bool want_snapshot = diag_enabled_ && diag_.snapshot_requested;
  if (diag_enabled_) {
    diag_ = PlanDiag{};
    diag_.enabled = true;
    diag_.snapshot_requested = want_snapshot;
  }
  const double yaw0 = tools::limit_rad(aim_yaw + yaw_offset_);
  const double pitch_ref = aim_pitch + pitch_offset_;
  if (!std::isfinite(yaw0) || !std::isfinite(pitch_ref)) {
    // 非有限瞄准角：返回无效计划（control=false），调用方走既有 IDLE 通道。
    return Plan{};
  }
  Trajectory traj;
  traj.row(0).setZero();
  traj.row(1).setZero();
  traj.row(2).setConstant(pitch_ref);
  traj.row(3).setZero();
  if (diag_enabled_) {
    diag_.trajectory_valid = true;
    diag_.trajectory = traj;
    diag_.model_armors = 0;  // 静态拦截点没有 Target 模型
  }
  const std::optional<Eigen::Vector3d> feedback(
    Eigen::Vector3d(current_yaw, current_yaw_vel, current_pitch));
  return solve_and_assemble(traj, yaw0, armor_name, spin_window_ok, feedback, nullptr);
}

// 由参考轨迹出发完成 MPC 求解、Plan 组装、pitch 保护与全部门控（plan_impl / plan_spin 共用）。
Plan Planner::solve_and_assemble(
  const Trajectory & traj, double yaw0, ArmorName armor_name, bool spin_window_ok,
  const std::optional<Eigen::Vector3d> & gimbal_feedback, const Target * diag_target)
{
  // ── 计时 ──
  auto t0 = std::chrono::steady_clock::now();

  // 3. Solve yaw
  // TinyMPC remains an open-loop trajectory planner: x0 is the first reference state.
  // Gimbal feedback is reserved for quintic initialization and the final fire safety gate.
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  // 只读诊断：在 tiny_solve 之前抓取 warm start 与输入（求解后会被覆盖）
  const bool want_snapshot = diag_enabled_ && diag_.snapshot_requested;
  if (want_snapshot) capture_axis_pre(diag_.yaw, yaw_solver_);
  int yaw_status = tiny_solve(yaw_solver_);
  bool yaw_ok = (yaw_status == 0) && (yaw_solver_->solution->solved == 1);

  // 4. Solve pitch from the first reference state as well.
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  if (want_snapshot) capture_axis_pre(diag_.pitch, pitch_solver_);
  int pitch_status = tiny_solve(pitch_solver_);
  bool pitch_ok = (pitch_status == 0) && (pitch_solver_->solution->solved == 1);

  auto t1 = std::chrono::steady_clock::now();
  solve_time_us_ = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();

  // ── 只读诊断：double 精度残差 / 终止判据 / 未收敛候选解 ──
  if (diag_enabled_) {
    fill_axis_diag(diag_.yaw, yaw_solver_, yaw_status);
    fill_axis_diag(diag_.pitch, pitch_solver_, pitch_status);
    diag_.yaw.solve_us = static_cast<double>(solve_time_us_);
    diag_.pitch.solve_us = static_cast<double>(solve_time_us_);
    diag_.trajectory_valid = true;
    diag_.trajectory = traj;
    diag_.model_armors =
      diag_target ? static_cast<int>(diag_target->armor_xyza_list().size()) : 0;
  }

  // ── 只在状态翻转时打日志（避免刷屏）──
  if (!yaw_ok && yaw_converged_) {
    tools::logger()->warn(
      "[Planner] Yaw MPC diverged (status={} iter={} pri={:.4f} dua={:.4f})",
      yaw_status, yaw_solver_->work->iter,
      yaw_solver_->work->primal_residual_state, yaw_solver_->work->dual_residual_state);
  } else if (yaw_ok && !yaw_converged_) {
    tools::logger()->info("[Planner] Yaw MPC recovered (iter={})", yaw_solver_->work->iter);
  }

  if (!pitch_ok && pitch_converged_) {
    tools::logger()->warn(
      "[Planner] Pitch MPC diverged (status={} iter={} pri={:.4f} dua={:.4f})",
      pitch_status, pitch_solver_->work->iter,
      pitch_solver_->work->primal_residual_state, pitch_solver_->work->dual_residual_state);
  } else if (pitch_ok && !pitch_converged_) {
    tools::logger()->info("[Planner] Pitch MPC recovered (iter={})", pitch_solver_->work->iter);
  }

  yaw_converged_ = yaw_ok;
  pitch_converged_ = pitch_ok;

  // 超时告警（>5ms 可能影响 10ms 控制周期）
  if (solve_time_us_ > 5000) {
    tools::logger()->warn("[Planner] MPC solve took {} us (>5ms)", solve_time_us_);
  }

  // ── 组装 Plan（收敛 / 降级）──
  Plan plan;
  plan.control = true;
  plan.trajectory_planner_type = 0;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  // ── 只读诊断：本帧求解器原始结果（不参与下面的任何控制量计算）──
  plan.solver_invoked = true;
  plan.mpc_yaw_ok = yaw_ok;
  plan.mpc_pitch_ok = pitch_ok;
  plan.mpc_yaw_status = yaw_status;
  plan.mpc_pitch_status = pitch_status;
  plan.mpc_yaw_iter = yaw_solver_->work->iter;
  plan.mpc_pitch_iter = pitch_solver_->work->iter;
  plan.mpc_yaw_primal = static_cast<float>(yaw_solver_->work->primal_residual_state);
  plan.mpc_pitch_primal = static_cast<float>(pitch_solver_->work->primal_residual_state);
  plan.mpc_yaw_dual = static_cast<float>(yaw_solver_->work->dual_residual_state);
  plan.mpc_pitch_dual = static_cast<float>(pitch_solver_->work->dual_residual_state);
  plan.ref_yaw_vel = static_cast<float>(traj(1, HALF_HORIZON));
  plan.ref_yaw_acc = static_cast<float>(
    (traj(1, HALF_HORIZON + 1) - traj(1, HALF_HORIZON - 1)) / (2 * DT));
  plan.yaw_used_fallback = !yaw_ok;
  plan.pitch_used_fallback = !pitch_ok;

  if (yaw_ok) {
    plan.yaw     = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
    plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
    plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);
    plan.mpc_yaw_vel = static_cast<float>(plan.yaw_vel);
  } else {
    // 降级：退回参考轨迹，丢弃 MPC 加速度前馈
    plan.yaw     = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
    plan.yaw_vel = traj(1, HALF_HORIZON);
    plan.yaw_acc = 0;
  }

  if (pitch_ok) {
    plan.pitch     = pitch_solver_->work->x(0, HALF_HORIZON);
    plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
    plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);
  } else {
    // 降级：退回参考轨迹，丢弃 MPC 加速度前馈
    plan.pitch     = traj(2, HALF_HORIZON);
    plan.pitch_vel = traj(3, HALF_HORIZON);
    plan.pitch_acc = 0;
  }

  // 根因修复之外的保护层：剔除单帧 pitch 异常点，并对持续跳变限速。
  apply_pitch_target_guard(plan, armor_name);

  // ── 射击判定：MPC 优化轨迹 vs 参考轨迹的跟踪误差 ──
  constexpr int shoot_offset = 2;
  double yaw_err = 0;
  double pitch_err = 0;
  if (yaw_ok) {
    yaw_err = traj(0, HALF_HORIZON + shoot_offset) -
              yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset);
  }
  if (pitch_ok) {
    pitch_err = traj(2, HALF_HORIZON + shoot_offset) -
                pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset);
  }
  // A fallback trajectory may still be sent for control, but an unsolved MPC result must
  // never be interpreted as zero tracking error and allowed to fire.
  plan.mpc_tracking_error = static_cast<float>(std::hypot(yaw_err, pitch_err));
  plan.gate_mpc_tracking_ok = yaw_ok && pitch_ok && plan.mpc_tracking_error < fire_thresh_;
  // 门控 1 的拒绝计数：只在“两轴都收敛、纯粹因为跟踪误差”时计一票。
  if (yaw_ok && pitch_ok && !plan.gate_mpc_tracking_ok) ++fire_gate_stats_.mpc_tracking_rejects;

  // 旋转靶命中时序窗口：只作为额外门控与原有门控取与（普通自瞄路径恒为 true）。
  plan.gate_spin_ok = spin_window_ok;
  if (plan.gate_mpc_tracking_ok && !spin_window_ok) ++fire_gate_stats_.spin_window_rejects;
  plan.fire = plan.gate_mpc_tracking_ok && spin_window_ok;
  plan.fire_before_safety_gate = plan.fire;
  apply_fire_safety(plan, true, gimbal_feedback);
  plan.fire_gate_suppressed = plan.fire_before_safety_gate && !plan.fire;
  if (plan.fire) ++fire_gate_stats_.fire_true_frames;

  return plan;
}


Plan Planner::plan(Target target, double bullet_speed)
{
  return plan_impl(target, bullet_speed, std::nullopt);
}

Plan Planner::plan_impl(
  Target target, double bullet_speed, const std::optional<Eigen::Vector3d> & gimbal_feedback)
{
  debug_armor_id = -1;
  // ── 只读诊断：每帧重置，仅保留调用方本帧请求的快照标志 ──
  const bool want_snapshot = diag_enabled_ && diag_.snapshot_requested;
  if (diag_enabled_) {
    diag_ = PlanDiag{};
    diag_.enabled = true;
    diag_.snapshot_requested = want_snapshot;
  }



  // 0. Check bullet speed
  if (bullet_speed < 10 || bullet_speed > 25) {
    bullet_speed = 22;
  }

  // 1. Predict fly_time
  Eigen::Vector3d xyz;
  auto min_dist = 1e10;
  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
    }
  }
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) {
    tools::logger()->debug("[Planner] Initial bullet trajectory is unsolvable");
    Plan invalid_plan;
    invalid_plan.trajectory_planner_type =
      trajectory_planner_type_ == TrajectoryPlannerType::MPC ? 0 : 1;
    return invalid_plan;
  }
  target.predict(bullet_traj.fly_time);

  if (trajectory_planner_type_ == TrajectoryPlannerType::QUINTIC) {
    try {
      return plan_quintic(target, bullet_speed, gimbal_feedback);
    } catch (const std::exception & e) {
      tools::logger()->debug("[Planner] Quintic target is unsolvable: {}", e.what());
      Plan invalid_plan;
      invalid_plan.trajectory_planner_type = 1;
      return invalid_plan;
    }
  }

  // 2. Get trajectory
  // 选板只在当前帧做一次，并在整个预测时域内锁定；否则每个预测步独立按
  // “距离最近”选板会在时域中间换板，在 pitch/yaw 参考上留下阶跃。
  double yaw0;
  Trajectory traj;
  try {
    const int armor_index = select_armor_index(target);
    const auto center_aim = calculate_aim(target, bullet_speed, armor_index);
    debug_xyza = center_aim.xyza;
    debug_armor_id = center_aim.armor_index;
    yaw0 = center_aim.yaw_pitch(0);
    traj = get_trajectory(target, yaw0, bullet_speed, armor_index);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  return solve_and_assemble(traj, yaw0, target.name, true, gimbal_feedback, &target);
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) {
    reset_quintic_tracking();
    Plan plan;
    plan.trajectory_planner_type =
      trajectory_planner_type_ == TrajectoryPlannerType::MPC ? 0 : 1;
    return plan;
  }

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  // 逻辑时间可注入（离线分段回放）；生产默认仍是 steady_clock::now()
  auto future = now_or_real() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

Plan Planner::plan(
  Target target, double bullet_speed, float current_yaw, float current_yaw_vel,
  float current_pitch)
{
  const Eigen::Vector3d gimbal_feedback(current_yaw, current_yaw_vel, current_pitch);
  return plan_impl(target, bullet_speed, gimbal_feedback);
}

Plan Planner::plan(
  std::optional<Target> target, double bullet_speed, float current_yaw, float current_yaw_vel,
  float current_pitch)
{
  if (!target.has_value()) {
    reset_quintic_tracking();
    Plan plan;
    plan.trajectory_planner_type =
      trajectory_planner_type_ == TrajectoryPlannerType::MPC ? 0 : 1;
    return plan;
  }

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  // 逻辑时间可注入（离线分段回放）；生产默认仍是 steady_clock::now()
  auto future = now_or_real() + std::chrono::microseconds(int(delay_time * 1e6));
  target->predict(future);

  return plan(*target, bullet_speed, current_yaw, current_yaw_vel, current_pitch);
}

Plan Planner::plan(Target target, double bullet_speed, float current_yaw, float current_pitch)
{
  Plan plan;
  if (trajectory_planner_type_ == TrajectoryPlannerType::QUINTIC) {
    const Eigen::Vector3d gimbal_feedback(current_yaw, 0.0, current_pitch);
    plan = plan_impl(target, bullet_speed, gimbal_feedback);
  } else {
    plan = this->plan(target, bullet_speed);
  }
  if (!plan.control) return plan;

  plan.current_yaw = current_yaw;
  plan.current_pitch = current_pitch;

  plan.yaw = tools::limit_rad(plan.yaw - current_yaw);
  plan.target_yaw = tools::limit_rad(plan.target_yaw - current_yaw);
  plan.pitch = plan.pitch - current_pitch;
  plan.target_pitch = plan.target_pitch - current_pitch;

  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed, float current_yaw, float current_pitch)
{
  if (!target.has_value()) {
    reset_quintic_tracking();
    Plan plan;
    plan.trajectory_planner_type =
      trajectory_planner_type_ == TrajectoryPlannerType::MPC ? 0 : 1;
    return plan;
  }

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  // 逻辑时间可注入（离线分段回放）；生产默认仍是 steady_clock::now()
  auto future = now_or_real() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed, current_yaw, current_pitch);
}

Plan Planner::plan_quintic(
  Target target, double bullet_speed, const std::optional<Eigen::Vector3d> & gimbal_feedback)
{
  const auto now = std::chrono::steady_clock::now();
  const auto shoot = get_shoot_state(target, bullet_speed, 0.0);

  const bool reacquired = !had_target_;
  const bool target_changed =
    last_target_name_.has_value() && last_target_name_.value() != target.name;
  const bool armor_switched =
    had_target_ && last_selected_armor_index_ >= 0 &&
    shoot.armor_index != last_selected_armor_index_;
  const bool yaw_discontinuous =
    had_target_ &&
    std::abs(tools::limit_rad(shoot.yaw.yaw - last_shoot_yaw_)) >
      quintic_switch_yaw_threshold_;

  double elapsed = 0.0;
  if (quintic_planner_.active()) {
    elapsed = tools::delta_time(now, quintic_start_time_);
    if (quintic_planner_.finished(elapsed)) {
      quintic_planner_.reset();
      quintic_fallback_ = false;
      elapsed = 0.0;
    }
  }

  bool endpoint_invalid = false;
  if (quintic_planner_.active()) {
    const double remaining = std::max(0.0, quintic_planner_.duration() - elapsed);
    const auto updated_end = get_shoot_state(target, bullet_speed, remaining);
    endpoint_invalid =
      updated_end.armor_index != quintic_end_armor_index_ ||
      std::abs(tools::limit_rad(updated_end.yaw.yaw - quintic_end_state_.yaw)) >
        quintic_switch_yaw_threshold_;
  }

  const bool should_generate =
    reacquired || target_changed || armor_switched || yaw_discontinuous || endpoint_invalid;

  if (should_generate) {
    TrajectoryState start;
    if (last_plan_state_valid_) {
      start = last_plan_state_;
    } else if (
      gimbal_feedback.has_value() && std::isfinite((*gimbal_feedback)[0]) &&
      std::isfinite((*gimbal_feedback)[1])) {
      start = {(*gimbal_feedback)[0], (*gimbal_feedback)[1], 0.0};
    } else {
      start = shoot.yaw;
    }

    if (!generate_quintic_transition(target, bullet_speed, start)) {
      quintic_planner_.reset();
      quintic_fallback_ = false;
    }
    elapsed = 0.0;
  }

  Plan plan;
  plan.control = true;
  plan.trajectory_planner_type = 1;
  plan.target_yaw = static_cast<float>(shoot.yaw.yaw);
  plan.target_pitch = static_cast<float>(shoot.pitch);

  if (quintic_planner_.active()) {
    auto planned = quintic_planner_.sample(
      tools::delta_time(std::chrono::steady_clock::now(), quintic_start_time_));
    if (quintic_fallback_) {
      planned.yaw_vel =
        std::clamp(planned.yaw_vel, -quintic_max_yaw_vel_, quintic_max_yaw_vel_);
      planned.yaw_acc = std::clamp(planned.yaw_acc, -max_yaw_acc_, max_yaw_acc_);
    }

    plan.yaw = static_cast<float>(tools::limit_rad(planned.yaw));
    plan.yaw_vel = static_cast<float>(planned.yaw_vel);
    plan.yaw_acc = static_cast<float>(planned.yaw_acc);
    plan.quintic_active = true;
    plan.quintic_duration = static_cast<float>(quintic_planner_.duration());
  } else {
    plan.yaw = static_cast<float>(shoot.yaw.yaw);
    plan.yaw_vel = static_cast<float>(shoot.yaw.yaw_vel);
    plan.yaw_acc = static_cast<float>(shoot.yaw.yaw_acc);
  }

  // Quintic currently plans yaw. Pitch remains the current moving shooting trajectory state.
  plan.pitch = static_cast<float>(shoot.pitch);
  plan.pitch_vel = static_cast<float>(shoot.pitch_vel);
  plan.pitch_acc = static_cast<float>(shoot.pitch_acc);
  apply_pitch_target_guard(plan, target.name);

  // In quintic mode the legacy planner condition is "a valid shooting trajectory exists";
  // the final gate below decides whether the planned and measured yaw are safe to fire.
  plan.fire = true;
  plan.fire_before_safety_gate = true;
  plan.gate_mpc_tracking_ok = true;  // quintic 路径没有 MPC 跟踪误差门控
  plan.mpc_tracking_error = 0.0F;
  apply_fire_safety(plan, !reacquired, gimbal_feedback);
  if (plan.fire) ++fire_gate_stats_.fire_true_frames;

  const bool finite_plan =
    std::isfinite(plan.yaw) && std::isfinite(plan.yaw_vel) && std::isfinite(plan.yaw_acc);
  if (finite_plan) {
    last_plan_state_ = {plan.yaw, plan.yaw_vel, plan.yaw_acc};
    last_plan_state_valid_ = true;
  } else {
    plan.control = false;
    plan.fire = false;
    plan.fire_after_safety_gate = false;
    last_plan_state_valid_ = false;
  }

  had_target_ = true;
  last_target_name_ = target.name;
  last_selected_armor_index_ = shoot.armor_index;
  last_shoot_yaw_ = shoot.yaw.yaw;
  debug_xyza = shoot.xyza;
  debug_armor_id = shoot.armor_index;
  return plan;
}

Planner::ShootTrajectoryState Planner::get_shoot_state(
  Target target, double bullet_speed, double dt)
{
  if (!std::isfinite(dt)) throw std::runtime_error("Non-finite shoot trajectory time");

  target.predict(dt);
  const auto current = calculate_aim(target, bullet_speed);
  debug_xyza = current.xyza;
  debug_armor_id = current.armor_index;

  const double derivative_dt = std::max(quintic_sample_dt_, 1e-4);
  auto previous_target = target;
  auto next_target = target;
  previous_target.predict(-derivative_dt);
  next_target.predict(derivative_dt);

  const auto previous = calculate_aim(previous_target, bullet_speed, current.armor_index);
  const auto next = calculate_aim(next_target, bullet_speed, current.armor_index);

  ShootTrajectoryState state;
  state.armor_index = current.armor_index;
  state.xyza = current.xyza;
  state.yaw.yaw = current.yaw_pitch[0];
  state.yaw.yaw_vel =
    tools::limit_rad(next.yaw_pitch[0] - previous.yaw_pitch[0]) / (2.0 * derivative_dt);
  state.yaw.yaw_acc =
    (tools::limit_rad(next.yaw_pitch[0] - current.yaw_pitch[0]) -
     tools::limit_rad(current.yaw_pitch[0] - previous.yaw_pitch[0])) /
    (derivative_dt * derivative_dt);

  state.pitch = current.yaw_pitch[1];
  state.pitch_vel = (next.yaw_pitch[1] - previous.yaw_pitch[1]) / (2.0 * derivative_dt);
  state.pitch_acc =
    (next.yaw_pitch[1] - 2.0 * current.yaw_pitch[1] + previous.yaw_pitch[1]) /
    (derivative_dt * derivative_dt);

  if (
    !std::isfinite(state.yaw.yaw) || !std::isfinite(state.yaw.yaw_vel) ||
    !std::isfinite(state.yaw.yaw_acc) || !std::isfinite(state.pitch) ||
    !std::isfinite(state.pitch_vel) || !std::isfinite(state.pitch_acc)) {
    throw std::runtime_error("Non-finite shooting trajectory state");
  }

  state.yaw.yaw_vel =
    std::clamp(state.yaw.yaw_vel, -quintic_max_yaw_vel_, quintic_max_yaw_vel_);
  state.yaw.yaw_acc = std::clamp(state.yaw.yaw_acc, -max_yaw_acc_, max_yaw_acc_);
  state.pitch_acc = std::clamp(state.pitch_acc, -max_pitch_acc_, max_pitch_acc_);
  return state;
}

bool Planner::generate_quintic_transition(
  Target target, double bullet_speed, const TrajectoryState & start)
{
  QuinticTrajectoryPlanner candidate;
  ShootTrajectoryState selected_end;
  bool found = false;

  double duration = quintic_min_duration_;
  while (true) {
    const double tested_duration = std::min(duration, quintic_max_duration_);
    const auto end = get_shoot_state(target, bullet_speed, tested_duration);
    if (
      candidate.generate(start, end.yaw, tested_duration) &&
      candidate.satisfies_limits(
        quintic_sample_dt_, quintic_max_yaw_vel_, max_yaw_acc_)) {
      selected_end = end;
      found = true;
      break;
    }
    if (tested_duration >= quintic_max_duration_) break;
    duration = std::min(duration + quintic_duration_step_, quintic_max_duration_);
  }

  quintic_fallback_ = !found;
  if (!found) {
    selected_end = get_shoot_state(target, bullet_speed, quintic_max_duration_);
    if (!candidate.generate(start, selected_end.yaw, quintic_max_duration_)) return false;

    const auto now = std::chrono::steady_clock::now();
    if (tools::delta_time(now, last_quintic_warning_time_) > 1.0) {
      tools::logger()->warn(
        "[Planner] No quintic duration satisfies yaw limits; using {:.3f}s with output clamp",
        quintic_max_duration_);
      last_quintic_warning_time_ = now;
    }
  }

  quintic_planner_ = candidate;
  quintic_start_time_ = std::chrono::steady_clock::now();
  quintic_end_state_ = selected_end.yaw;
  quintic_end_armor_index_ = selected_end.armor_index;
  return true;
}

void Planner::set_fire_tolerances(double yaw_error_rad, double pitch_error_rad)
{
  if (
    !std::isfinite(yaw_error_rad) || yaw_error_rad <= 0.0 || !std::isfinite(pitch_error_rad) ||
    pitch_error_rad <= 0.0)
  {
    tools::logger()->warn(
      "[Planner] set_fire_tolerances({}, {}) 非法，保持原门控不变", yaw_error_rad,
      pitch_error_rad);
    return;
  }
  max_gimbal_shoot_error_ = yaw_error_rad;
  max_gimbal_pitch_error_ = pitch_error_rad;
  gimbal_pitch_gate_enabled_ = true;
  tools::logger()->info(
    "[Planner] UL 云台到位门控已启用：|yaw_err|<={:.4f} rad, |pitch_err|<={:.4f} rad",
    max_gimbal_shoot_error_, max_gimbal_pitch_error_);
}

void Planner::apply_fire_safety(
  Plan & plan, bool target_valid, const std::optional<Eigen::Vector3d> & gimbal_feedback)
{
  const bool finite_plan =
    std::isfinite(plan.yaw) && std::isfinite(plan.yaw_vel) && std::isfinite(plan.yaw_acc) &&
    std::isfinite(plan.target_yaw);

  plan.plan_shoot_error =
    finite_plan ? static_cast<float>(
                    std::abs(tools::limit_rad(plan.yaw - plan.target_yaw)))
                : std::numeric_limits<float>::max();

  bool finite_gimbal = false;
  bool finite_gimbal_pitch = false;
  if (gimbal_feedback.has_value()) {
    finite_gimbal =
      std::isfinite((*gimbal_feedback)[0]) && std::isfinite((*gimbal_feedback)[1]);
    finite_gimbal_pitch = finite_gimbal && std::isfinite((*gimbal_feedback)[2]);
    if (finite_gimbal) {
      plan.gimbal_plan_error = static_cast<float>(
        std::abs(tools::limit_rad((*gimbal_feedback)[0] - plan.yaw)));
      plan.gimbal_shoot_error = static_cast<float>(
        std::abs(tools::limit_rad((*gimbal_feedback)[0] - plan.target_yaw)));
      plan.gimbal_yaw_error = plan.gimbal_shoot_error;
    }
    if (finite_gimbal_pitch) {
      // Pitch 不走 ±π 折算：俯仰角是绝对量，直接做差。
      plan.gimbal_pitch_error =
        static_cast<float>(std::abs((*gimbal_feedback)[2] - plan.target_pitch));
    }
  }

  if (!finite_gimbal) {
    plan.gimbal_plan_error = std::numeric_limits<float>::max();
    plan.gimbal_shoot_error = std::numeric_limits<float>::max();
    plan.gimbal_yaw_error = std::numeric_limits<float>::max();
  }
  if (!finite_gimbal_pitch) {
    plan.gimbal_pitch_error = std::numeric_limits<float>::max();
  }

  // ── 门控 2a/2b/2c：规划角与实际云台到位 ──
  plan.gate_plan_shoot_ok =
    finite_plan && plan.plan_shoot_error <= max_plan_shoot_error_;
  plan.gate_gimbal_yaw_ok =
    finite_gimbal && plan.gimbal_shoot_error <= max_gimbal_shoot_error_;
  plan.gimbal_pitch_gate_enabled = gimbal_pitch_gate_enabled_;
  // 未启用 Pitch 门控时恒为 true：原英雄 / UC 的 fire 判定与改动前完全一致。
  plan.gate_gimbal_pitch_ok =
    !gimbal_pitch_gate_enabled_ ||
    (finite_gimbal_pitch && plan.gimbal_pitch_error <= max_gimbal_pitch_error_);

  // 逐层计数：只有“本来可以开火”的帧才记一票，避免把无目标帧算成拒绝。
  if (plan.fire_before_safety_gate) {
    if (!plan.gate_plan_shoot_ok) ++fire_gate_stats_.plan_shoot_rejects;
    if (!plan.gate_gimbal_yaw_ok) ++fire_gate_stats_.gimbal_yaw_rejects;
    if (!plan.gate_gimbal_pitch_ok) ++fire_gate_stats_.gimbal_pitch_rejects;
  }

  const bool safe =
    plan.fire_before_safety_gate && target_valid && finite_plan && finite_gimbal &&
    plan.gate_plan_shoot_ok && plan.gate_gimbal_yaw_ok && plan.gate_gimbal_pitch_ok;

  plan.fire = safe;
  plan.fire_after_safety_gate = safe;
}


void Planner::reset_quintic_tracking()
{
  quintic_planner_.reset();
  quintic_fallback_ = false;
  had_target_ = false;
  last_plan_state_valid_ = false;
  last_target_name_.reset();
  last_selected_armor_index_ = -1;
  last_shoot_yaw_ = 0.0;
  last_mpc_armor_index_ = -1;
  last_mpc_target_name_.reset();
  last_mpc_armor_time_ = {};
  pending_armor_index_ = -1;
  pending_armor_time_ = {};
  reset_pitch_guard();
  debug_armor_id = -1;
}

void Planner::reset_pitch_guard()
{
  pitch_guard_valid_ = false;
  pitch_guard_time_ = {};
  pitch_guard_pitch_ = 0.0;
  pitch_guard_target_pitch_ = 0.0;
  pitch_guard_jump_count_ = 0;
  pitch_guard_has_rejected_ = false;
  pitch_guard_rejected_pitch_ = 0.0;
  pitch_guard_rejected_target_pitch_ = 0.0;
  pitch_guard_target_name_.reset();
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto max_yaw_vel = yaml["max_yaw_vel"] ? yaml["max_yaw_vel"].as<double>() : 3.5;
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A(2, 2);
  A << 1, DT, 0, 1;
  Eigen::MatrixXd B(2, 1);
  B << 0, DT;
  Eigen::VectorXd f(2);
  f << 0, 0;
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  if (max_yaw_vel > 0.0) {
    for (int i = 0; i < HORIZON; ++i) {
      x_min(1, i) = -max_yaw_vel;
      x_max(1, i) = max_yaw_vel;
    }
  }
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  // 默认 1000 太大，10 太小可能不收敛；30 在实时性和收敛性间取平衡
  yaw_solver_->settings->max_iter = 30;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A(2, 2);
  A << 1, DT, 0, 1;
  Eigen::MatrixXd B(2, 1);
  B << 0, DT;
  Eigen::VectorXd f(2);
  f << 0, 0;
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 30;
}

int Planner::select_armor_index(const Target & target)
{
  const auto armor_xyza_list = target.armor_xyza_list();
  if (armor_xyza_list.empty()) return -1;

  // 按几何最近 + 小滞回选板（不直接跟随 matched_id，避免匹配抖动放大到规划 yaw）
  int best_index = 0;
  double best_dist = std::numeric_limits<double>::max();
  for (int i = 0; i < static_cast<int>(armor_xyza_list.size()); ++i) {
    const double dist = armor_xyza_list[i].head<2>().norm();
    if (dist < best_dist) {
      best_dist = dist;
      best_index = i;
    }
  }

  const auto now = now_or_real();
  const double elapsed = tools::delta_time(now, last_mpc_armor_time_);
  const bool has_previous =
    last_mpc_armor_index_ >= 0 &&
    last_mpc_armor_index_ < static_cast<int>(armor_xyza_list.size()) &&
    last_mpc_target_name_.has_value() && last_mpc_target_name_.value() == target.name &&
    elapsed >= 0.0 && elapsed <= 0.2;

  int selected = best_index;
  if (has_previous && best_index != last_mpc_armor_index_) {
    const double previous_dist =
      armor_xyza_list[last_mpc_armor_index_].head<2>().norm();
    if (previous_dist - best_dist <= kArmorSwitchDistanceMargin) {
      selected = last_mpc_armor_index_;
    }
  }

  last_mpc_armor_index_ = selected;
  last_mpc_target_name_ = target.name;
  last_mpc_armor_time_ = now;
  return selected;
}

void Planner::apply_pitch_target_guard(Plan & plan, ArmorName target_name)
{
  const auto now = now_or_real();
  if (
    !pitch_guard_target_name_.has_value() ||
    pitch_guard_target_name_.value() != target_name) {
    reset_pitch_guard();
    pitch_guard_target_name_ = target_name;
  }

  const double raw_pitch = static_cast<double>(plan.pitch);
  const double raw_target_pitch = static_cast<double>(plan.target_pitch);
  if (!std::isfinite(raw_pitch) || !std::isfinite(raw_target_pitch)) {
    pitch_guard_valid_ = false;
    return;
  }

  if (!pitch_guard_valid_) {
    pitch_guard_valid_ = true;
    pitch_guard_time_ = now;
    pitch_guard_pitch_ = raw_pitch;
    pitch_guard_target_pitch_ = raw_target_pitch;
    pitch_guard_jump_count_ = 0;
    pitch_guard_has_rejected_ = false;
    return;
  }

  const double elapsed = tools::delta_time(now, pitch_guard_time_);
  if (elapsed <= 0.0 || elapsed > kPitchGuardStaleTime) {
    pitch_guard_time_ = now;
    pitch_guard_pitch_ = raw_pitch;
    pitch_guard_target_pitch_ = raw_target_pitch;
    pitch_guard_jump_count_ = 0;
    pitch_guard_has_rejected_ = false;
    return;
  }

  const double pitch_delta = raw_pitch - pitch_guard_pitch_;
  const double target_delta = raw_target_pitch - pitch_guard_target_pitch_;
  const bool spike =
    std::abs(pitch_delta) > kPitchTargetJumpLimit ||
    std::abs(target_delta) > kPitchTargetJumpLimit;

  // 单帧孤立跳变：第一次见到的新候选值先拒绝；只有同一候选值连续出现第二帧，
  // 才认为是真实切换并开始限速跟随。这样两块板之间来回切换（候选值每帧都变）
  // 会一直被拒绝，而不会把第二块异常值当成“持续有效”。
  if (spike) {
    const bool same_candidate =
      pitch_guard_has_rejected_ &&
      std::abs(raw_pitch - pitch_guard_rejected_pitch_) < kPitchTargetJumpLimit &&
      std::abs(raw_target_pitch - pitch_guard_rejected_target_pitch_) <
        kPitchTargetJumpLimit;
    if (!same_candidate) {
      pitch_guard_has_rejected_ = true;
      pitch_guard_rejected_pitch_ = raw_pitch;
      pitch_guard_rejected_target_pitch_ = raw_target_pitch;
      pitch_guard_jump_count_ = 1;
      pitch_guard_time_ = now;
      plan.pitch = static_cast<float>(pitch_guard_pitch_);
      plan.target_pitch = static_cast<float>(pitch_guard_target_pitch_);
      tools::logger()->debug(
        "[Planner] Pitch target spike rejected: {:.2f} -> {:.2f} deg",
        pitch_guard_pitch_ * 57.3, raw_pitch * 57.3);
      return;
    }
    ++pitch_guard_jump_count_;
  } else {
    pitch_guard_jump_count_ = 0;
    pitch_guard_has_rejected_ = false;
  }

  const double max_step = kPitchTargetMaxRate * elapsed;
  pitch_guard_pitch_ += std::clamp(pitch_delta, -max_step, max_step);
  pitch_guard_target_pitch_ += std::clamp(target_delta, -max_step, max_step);
  pitch_guard_time_ = now;
  plan.pitch = static_cast<float>(pitch_guard_pitch_);
  plan.target_pitch = static_cast<float>(pitch_guard_target_pitch_);
}

Planner::AimResult Planner::calculate_aim(
  const Target & target, double bullet_speed, std::optional<int> armor_index)
{
  const auto armor_xyza_list = target.armor_xyza_list();
  if (armor_xyza_list.empty()) throw std::runtime_error("Target has no armor");

  int selected_index = -1;
  if (
    armor_index.has_value() && armor_index.value() >= 0 &&
    armor_index.value() < static_cast<int>(armor_xyza_list.size())) {
    selected_index = armor_index.value();
  } else {
    double min_dist = std::numeric_limits<double>::max();
    for (int i = 0; i < static_cast<int>(armor_xyza_list.size()); ++i) {
      const double dist = armor_xyza_list[i].head<2>().norm();
      if (dist < min_dist) {
        min_dist = dist;
        selected_index = i;
      }
    }
  }

  if (selected_index < 0) throw std::runtime_error("Unable to select armor");

  const Eigen::Vector4d xyza = armor_xyza_list[selected_index];
  const Eigen::Vector3d xyz = xyza.head<3>();
  const double horizontal_distance = xyz.head<2>().norm();

  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, horizontal_distance, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {
    {tools::limit_rad(azim + yaw_offset_), bullet_traj.pitch + pitch_offset_},
    selected_index,
    xyza};
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  const auto result = calculate_aim(target, bullet_speed);
  debug_xyza = result.xyza;
  debug_armor_id = result.armor_index;
  return result.yaw_pitch;
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed, std::optional<int> armor_index)
{
  Trajectory traj;

  // 只读诊断：清空本帧采样列表（不影响下面的任何计算）
  if (diag_enabled_) {
    diag_.aims.clear();
    diag_.aims.reserve(static_cast<std::size_t>(HORIZON) + 2);
  }

  target.predict(-DT * (HALF_HORIZON + 1));
  const auto aim_last = calculate_aim(target, bullet_speed, armor_index);
  auto yaw_pitch_last = aim_last.yaw_pitch;
  if (diag_enabled_) push_aim_sample(-(HALF_HORIZON + 1), aim_last, yaw0);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  const auto aim_cur = calculate_aim(target, bullet_speed, armor_index);
  auto yaw_pitch = aim_cur.yaw_pitch;
  if (diag_enabled_) push_aim_sample(-HALF_HORIZON, aim_cur, yaw0);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    const auto aim_next = calculate_aim(target, bullet_speed, armor_index);
    auto yaw_pitch_next = aim_next.yaw_pitch;
    if (diag_enabled_) push_aim_sample(-HALF_HORIZON + i + 1, aim_next, yaw0);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}

// =============================================================================
// Stage-1 离线诊断实现
//
// 所有函数只读求解器/工作区，唯一写入目标是 diag_（调用方显式开启时才写入），
// 不改变 plan() 的任何数值输出。
// =============================================================================

void Planner::set_diagnostics(bool enabled)
{
  diag_enabled_ = enabled;
  diag_ = PlanDiag{};
  diag_.enabled = enabled;
}

void Planner::push_aim_sample(int step, const AimResult & aim, double yaw0)
{
  AimSampleDiag sample;
  sample.step = step;
  sample.t_rel = static_cast<double>(step) * DT;
  sample.armor_index = aim.armor_index;
  sample.xyza = aim.xyza;
  sample.yaw = aim.yaw_pitch(0);
  sample.yaw_rel = tools::limit_rad(aim.yaw_pitch(0) - yaw0);
  sample.pitch = aim.yaw_pitch(1);
  diag_.aims.push_back(sample);
}

namespace
{
/// 把工作区矩阵写成 "name rows cols" 头 + 行主序数值，double 全精度。
template <typename Derived>
void emit_matrix(
  std::ostream & os, const char * name, const Eigen::MatrixBase<Derived> & m)
{
  os << "[MATRIX] " << name << ' ' << m.rows() << ' ' << m.cols() << '\n';
  os << std::setprecision(17);
  for (Eigen::Index r = 0; r < m.rows(); ++r) {
    for (Eigen::Index c = 0; c < m.cols(); ++c) {
      if (c) os << ' ';
      os << m(r, c);
    }
    os << '\n';
  }
  os << "[END]\n";
}

/// 释放 tiny_setup 分配的 5 个对象（仅用于分段重置，避免重复 setup 泄漏）。
void destroy_solver(TinySolver *& solver)
{
  if (!solver) return;
  delete solver->solution;
  delete solver->settings;
  delete solver->cache;
  delete solver->work;
  delete solver;
  solver = nullptr;
}
}  // namespace


void Planner::capture_axis_pre(MpcAxisDiag & out, TinySolver * solver) const
{
  if (!solver || !solver->work) return;
  const auto * work = solver->work;
  out.pre_x0 = work->x.leftCols(1);
  out.pre_Xref = work->Xref;
  out.pre_Uref = work->Uref;
  out.warm_x = work->x;
  out.warm_u = work->u;
  out.warm_v = work->v;
  out.warm_vnew = work->vnew;
  out.warm_z = work->z;
  out.warm_znew = work->znew;
  out.warm_g = work->g;
  out.warm_y = work->y;
  out.warm_valid = true;
}

void Planner::fill_axis_diag(MpcAxisDiag & out, TinySolver * solver, int return_code) const
{
  // ★ capture_axis_pre() 抓到的求解前快照必须先搬出来：下面的 out = MpcAxisDiag{}
  //   会把它清空，而 tiny_solve 已经覆盖了 work->x/u/...，事后无法再抓一次。
  MpcAxisDiag pre;
  const bool had_pre = out.warm_valid;
  if (had_pre) {
    pre.pre_x0 = std::move(out.pre_x0);
    pre.pre_Xref = std::move(out.pre_Xref);
    pre.pre_Uref = std::move(out.pre_Uref);
    pre.warm_x = std::move(out.warm_x);
    pre.warm_u = std::move(out.warm_u);
    pre.warm_v = std::move(out.warm_v);
    pre.warm_vnew = std::move(out.warm_vnew);
    pre.warm_z = std::move(out.warm_z);
    pre.warm_znew = std::move(out.warm_znew);
    pre.warm_g = std::move(out.warm_g);
    pre.warm_y = std::move(out.warm_y);
  }

  out = MpcAxisDiag{};
  if (!solver || !solver->work || !solver->settings || !solver->solution || !solver->cache) return;

  if (had_pre) {
    out.pre_x0 = std::move(pre.pre_x0);
    out.pre_Xref = std::move(pre.pre_Xref);
    out.pre_Uref = std::move(pre.pre_Uref);
    out.warm_x = std::move(pre.warm_x);
    out.warm_u = std::move(pre.warm_u);
    out.warm_v = std::move(pre.warm_v);
    out.warm_vnew = std::move(pre.warm_vnew);
    out.warm_z = std::move(pre.warm_z);
    out.warm_znew = std::move(pre.warm_znew);
    out.warm_g = std::move(pre.warm_g);
    out.warm_y = std::move(pre.warm_y);
    out.warm_valid = true;
  }

  const auto * work = solver->work;
  const auto * settings = solver->settings;

  out.invoked = true;
  out.return_code = return_code;
  out.work_status = work->status;
  out.solution_solved = solver->solution->solved;
  out.iter = work->iter;
  out.max_iter = settings->max_iter;
  out.pri_state = work->primal_residual_state;
  out.pri_input = work->primal_residual_input;
  out.dua_state = work->dual_residual_state;
  out.dua_input = work->dual_residual_input;
  out.abs_pri_tol = settings->abs_pri_tol;
  out.abs_dua_tol = settings->abs_dua_tol;
  out.rho = solver->cache->rho;

  // 与 admm.cpp::termination_condition() 的四项判据逐一对应
  out.pass_pri_state = out.pri_state < out.abs_pri_tol;
  out.pass_pri_input = out.pri_input < out.abs_pri_tol;
  out.pass_dua_state = out.dua_state < out.abs_dua_tol;
  out.pass_dua_input = out.dua_input < out.abs_dua_tol;
  out.used_fallback = !(return_code == 0 && out.solution_solved == 1);

  // 候选解：solution->x / u 在收敛与迭代耗尽两条路径上都会被写入
  const auto & sx = solver->solution->x;
  const auto & su = solver->solution->u;
  const bool has_x = sx.rows() >= 2 && sx.cols() > HALF_HORIZON;
  if (has_x) {
    out.candidate_valid = true;
    out.cand_x = sx(0, HALF_HORIZON);
    out.cand_xvel = sx(1, HALF_HORIZON);
    out.cand_u = (su.rows() >= 1 && su.cols() > HALF_HORIZON) ? su(0, HALF_HORIZON) : 0.0;
    out.cand_cols = static_cast<int>(sx.cols());
  }
}

void Planner::reset_solver_state()
{
  // 参数（Q/R、rho、max_iter、边界、DT、HORIZON）全部不变：只是重新 tiny_setup，
  // 从而清空 warm start（x/u/v/vnew/z/znew/g/y）与双轴收敛标志。
  destroy_solver(yaw_solver_);
  destroy_solver(pitch_solver_);
  setup_yaw_solver(config_path_);
  setup_pitch_solver(config_path_);

  reset_quintic_tracking();
  yaw_converged_ = true;
  pitch_converged_ = true;
  solve_time_us_ = 0;
  diag_ = PlanDiag{};
  diag_.enabled = diag_enabled_;
}

bool Planner::dump_axis_snapshot(
  const char * axis, const std::string & path, int frame_index) const
{
  const std::string axis_name(axis);
  const bool is_yaw = (axis_name == "yaw");
  const TinySolver * solver = is_yaw ? yaw_solver_ : pitch_solver_;
  const MpcAxisDiag & diag = is_yaw ? diag_.yaw : diag_.pitch;
  if (!solver || !solver->work || !solver->settings || !solver->cache) return false;
  if (!diag.invoked) return false;  // 未调用求解器：不生成伪造快照

  const auto * work = solver->work;
  const auto * settings = solver->settings;
  const auto * cache = solver->cache;

  std::ofstream os(path);
  if (!os.is_open()) return false;

  os << "# UL_MPC_STAGE1_SNAPSHOT v1\n";
  os << "# 格式: 每个矩阵以 [MATRIX] name rows cols 开头，行主序，[END] 结束；double %.17g\n";
  os << "# 时间语义: pre_* / warm_* 均为 tiny_solve 进入前的状态（求解后会被覆盖）\n";
  os << "frame=" << frame_index << '\n';
  os << "axis=" << axis_name << '\n';
  os << "nx=" << work->nx << '\n';
  os << "nu=" << work->nu << '\n';
  os << "N=" << work->N << '\n';
  os << "DT_seconds=" << DT << '\n';
  os << std::setprecision(17);
  os << "rho=" << cache->rho << '\n';
  os << "abs_pri_tol=" << settings->abs_pri_tol << '\n';
  os << "abs_dua_tol=" << settings->abs_dua_tol << '\n';
  os << "max_iter=" << settings->max_iter << '\n';
  os << "check_termination=" << settings->check_termination << '\n';
  os << "en_state_bound=" << settings->en_state_bound << '\n';
  os << "en_input_bound=" << settings->en_input_bound << '\n';
  os << "adaptive_rho=" << settings->adaptive_rho << '\n';
  os << "warm_start_valid=" << (diag.warm_valid ? 1 : 0) << '\n';
  os << "snapshot_requested=" << (diag_.snapshot_requested ? 1 : 0) << '\n';
  os << "diag_enabled=" << (diag_enabled_ ? 1 : 0) << '\n';
  os << "return_code=" << diag.return_code << '\n';
  os << "work_status=" << diag.work_status << '\n';
  os << "solution_solved=" << diag.solution_solved << '\n';
  os << "iter=" << diag.iter << '\n';
  os << "pri_state=" << diag.pri_state << '\n';
  os << "pri_input=" << diag.pri_input << '\n';
  os << "dua_state=" << diag.dua_state << '\n';
  os << "dua_input=" << diag.dua_input << '\n';
  os << "pass_pri_state=" << (diag.pass_pri_state ? 1 : 0) << '\n';
  os << "pass_pri_input=" << (diag.pass_pri_input ? 1 : 0) << '\n';
  os << "pass_dua_state=" << (diag.pass_dua_state ? 1 : 0) << '\n';
  os << "pass_dua_input=" << (diag.pass_dua_input ? 1 : 0) << '\n';

  // 求解输入（x0 / 参考 / 模型 / 代价 / 边界）
  emit_matrix(os, "pre_x0", diag.pre_x0);
  emit_matrix(os, "pre_Xref", diag.pre_Xref);
  emit_matrix(os, "pre_Uref", diag.pre_Uref);
  emit_matrix(os, "A", work->Adyn);
  emit_matrix(os, "B", work->Bdyn);
  emit_matrix(os, "f", work->fdyn);
  emit_matrix(os, "Q_diag", work->Q);
  emit_matrix(os, "R_diag", work->R);
  emit_matrix(os, "x_min", work->x_min);
  emit_matrix(os, "x_max", work->x_max);
  emit_matrix(os, "u_min", work->u_min);
  emit_matrix(os, "u_max", work->u_max);

  // warm start（tiny_solve 进入前）
  emit_matrix(os, "warm_x", diag.warm_x);
  emit_matrix(os, "warm_u", diag.warm_u);
  emit_matrix(os, "warm_v", diag.warm_v);
  emit_matrix(os, "warm_vnew", diag.warm_vnew);
  emit_matrix(os, "warm_z", diag.warm_z);
  emit_matrix(os, "warm_znew", diag.warm_znew);
  emit_matrix(os, "warm_g", diag.warm_g);
  emit_matrix(os, "warm_y", diag.warm_y);

  // 求解器缓存（Riccati 预计算，仅用于核对参数未被改动）
  emit_matrix(os, "cache_Kinf", cache->Kinf);
  emit_matrix(os, "cache_Pinf", cache->Pinf);
  emit_matrix(os, "cache_Quu_inv", cache->Quu_inv);
  emit_matrix(os, "cache_AmBKt", cache->AmBKt);
  emit_matrix(os, "cache_APf", cache->APf);
  emit_matrix(os, "cache_BPf", cache->BPf);

  // 求解后（用于核对快照确实对应本帧）
  emit_matrix(os, "post_x", work->x);
  emit_matrix(os, "post_u", work->u);
  emit_matrix(os, "solution_x", solver->solution->x);
  emit_matrix(os, "solution_u", solver->solution->u);

  return true;
}

}  // namespace auto_aim

