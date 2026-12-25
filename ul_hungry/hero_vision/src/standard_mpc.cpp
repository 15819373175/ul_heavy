#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <list>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <fmt/core.h>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "tasks/auto_aim/spin_target/spin_target_config.hpp"
#include "io/dm_imu/dm_imu.hpp"
#ifdef SP_VISION_UL_ROS2
#include "io/gimbal/gimbal_bridge_client.hpp"
#include "tasks/auto_aim/planner/ul_fire_control.hpp"
#include "tasks/auto_aim/planner/ul_output_safety.hpp"
#include "tasks/auto_aim/planner/ul_target_packet.hpp"
#include "tasks/auto_aim/planner/ul_loss_hold.hpp"
#include "tools/ul_run_logger.hpp"
#include "tools/vision_sink.hpp"
#include "tasks/auto_aim/spin_target/spin_target.hpp"
#else
#include "io/gimbal/gimbal.hpp"
#endif
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/multithread/commandgener.hpp"
#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_buff/buff_aimer.hpp"
#include "tasks/auto_buff/buff_detector.hpp"
#include "tasks/auto_buff/buff_solver.hpp"
#include "tasks/auto_buff/buff_target.hpp"
#include "tasks/auto_buff/buff_type.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | | yaml配置文件路径 }"
  "{ul-config      |configs/ul_bridge_client.yaml| UL ROS2通信配置文件路径 }"
#ifdef SP_VISION_UL_ROS2
  "{record r       |true| Record unannotated video }"
#else
  "{record r       |false| Record video }"
#endif
  "{runs-dir       |runs| 每次运行独立目录的根目录 }";

using namespace std::chrono_literals;

namespace
{

constexpr double kRadToDeg = 57.29577951308232;

// 相机线程与规划线程共享的只读调试快照，仅用于画框/HUD/PlotJuggler，
// 不参与控制与开火判定。
struct DebugHud
{
  std::atomic<int> armor_id{-1};
  std::atomic<int> armor_count{0};
  std::atomic<bool> has_target{false};
  std::atomic<bool> gimbal_alive{false};
  std::atomic<bool> plan_control{false};
  std::atomic<bool> plan_fire{false};
  std::atomic<bool> vision_wants_fire{false};
  std::atomic<bool> client_fire_request{false};
  std::atomic<int> fire_reason{0};
  std::atomic<int> safety_reason{0};
  std::atomic<bool> safety_allow_control{false};
  std::atomic<float> plan_yaw{0.0F};
  std::atomic<float> plan_pitch{0.0F};
  std::atomic<float> target_yaw{0.0F};
  std::atomic<float> target_pitch{0.0F};
  std::atomic<float> gimbal_yaw_error{0.0F};
  std::atomic<float> gimbal_pitch_error{0.0F};
  std::atomic<float> bullet_speed{0.0F};
  std::atomic<int> bullet_speed_source{0};
  std::atomic<bool> bullet_speed_trusted{false};
  // 旋转靶跟随+开火（仅 spin_aim）：正前方命中窗口等待状态
  std::atomic<bool> spin_aim_mode{false};
  std::atomic<bool> spin_window_open{false};
  std::atomic<int> spin_best_plate{-1};
  std::atomic<float> spin_best_error_deg{0.0F};
  std::atomic<float> spin_time_to_window{0.0F};
};

cv::Rect armor_box(const auto_aim::Armor & armor)
{
  // YOLO+ROI 构造函数只把 offset 加到 points，不修正 box；统一以 points 为准。
  if (!armor.points.empty()) return cv::boundingRect(armor.points);
  if (armor.box.width > 0 && armor.box.height > 0) return armor.box;
  return {};
}

double overlap_ratio(const cv::Rect & a, const cv::Rect & b)
{
  const auto intersection = a & b;
  const int inter_area = intersection.width * intersection.height;
  if (inter_area <= 0) return 0.0;
  const int min_area = std::max(1, std::min(a.width * a.height, b.width * b.height));
  return static_cast<double>(inter_area) / static_cast<double>(min_area);
}

int choose_target_armor_index(
  const std::vector<cv::Rect> & target_boxes, const std::vector<cv::Rect> & detected_boxes,
  const cv::Size & image_size)
{
  if (target_boxes.empty()) return -1;

  int best_index = 0;
  double best_score = -1.0;
  for (std::size_t i = 0; i < target_boxes.size(); ++i) {
    double score = 0.0;
    for (const auto & detected : detected_boxes) {
      score = std::max(score, overlap_ratio(target_boxes[i], detected));
    }
    if (score <= 0.0) {
      const cv::Point center(
        target_boxes[i].x + target_boxes[i].width / 2,
        target_boxes[i].y + target_boxes[i].height / 2);
      const double dx = center.x - image_size.width / 2.0;
      const double dy = center.y - image_size.height / 2.0;
      score = -std::hypot(dx, dy);
    }
    if (score > best_score) {
      best_score = score;
      best_index = static_cast<int>(i);
    }
  }
  return best_index;
}

// SHOW=1 时在调试窗口上用鼠标拖拽框选 ROI。
// 回调只在主线程的 cv::waitKey()/imshow 事件循环中触发，与检测同线程。
struct RoiSelectionUi
{
  bool dragging{false};
  bool has_selection{false};
  cv::Point start{0, 0};
  cv::Rect selection{};
  bool apply_pending{false};
  bool disable_pending{false};
  cv::Rect pending_roi{};
  cv::Size image_size{};
  double display_scale{1.0};

  cv::Point to_image(const cv::Point & p) const
  {
    if (image_size.width <= 0 || image_size.height <= 0) return p;
    const double inv = display_scale > 1e-6 ? 1.0 / display_scale : 1.0;
    const int x = std::clamp(static_cast<int>(std::lround(p.x * inv)), 0, image_size.width - 1);
    const int y = std::clamp(static_cast<int>(std::lround(p.y * inv)), 0, image_size.height - 1);
    return {x, y};
  }

  void update_selection(const cv::Point & current)
  {
    const int x0 = std::min(start.x, current.x);
    const int y0 = std::min(start.y, current.y);
    const int x1 = std::max(start.x, current.x);
    const int y1 = std::max(start.y, current.y);
    selection = cv::Rect(x0, y0, x1 - x0 + 1, y1 - y0 + 1);
    if (image_size.width > 0 && image_size.height > 0) {
      selection &= cv::Rect(0, 0, image_size.width, image_size.height);
    }
  }
};

void on_roi_mouse(int event, int x, int y, int /*flags*/, void * userdata)
{
  auto * ui = static_cast<RoiSelectionUi *>(userdata);
  if (!ui) return;
  const cv::Point current = ui->to_image({x, y});
  switch (event) {
    case cv::EVENT_LBUTTONDOWN:
      ui->dragging = true;
      ui->has_selection = true;
      ui->start = current;
      ui->selection = cv::Rect(current.x, current.y, 1, 1);
      break;
    case cv::EVENT_MOUSEMOVE:
      if (ui->dragging) ui->update_selection(current);
      break;
    case cv::EVENT_LBUTTONUP:
      if (!ui->dragging) break;
      ui->dragging = false;
      ui->update_selection(current);
      if (ui->selection.width >= 20 && ui->selection.height >= 20) {
        ui->pending_roi = ui->selection;
        ui->apply_pending = true;
      }
      ui->has_selection = false;
      break;
    case cv::EVENT_RBUTTONDOWN:
      ui->dragging = false;
      ui->has_selection = false;
      ui->disable_pending = true;
      break;
    default:
      break;
  }
}

}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  auto_aim::spin::Config spin_cfg;
  try {
    spin_cfg = auto_aim::spin::Config::load(config_path);
  } catch (const std::exception & e) {
    tools::logger()->error("[spin_target] {}", e.what());
    return 2;
  }
  const bool spin_only = spin_cfg.enabled && spin_cfg.diagnostics_only;
  // ── 新增的旋转靶跟随+开火模式 ──────────────────────────────────────────
  // spin_target.enabled=true 且 diagnostics_only=false：
  // 与 standard3.yaml 完全相同的 UL 自瞄/火控链路（TargetPacket / Planner MPC /
  // LossHold / 输出安全 / 火控门控 / 0x22），仅额外做三件事：
  //   1) 下发的 0x22 mode 字节置 spin_target(bit7) 标志（下位机切换旋转靶 PID）；
  //   2) 保留旋转靶诊断快照 / telemetry / 叠加层；
  //   3) 模型仍是同一份 4 板等高等外法线 EKF，不改动任何跟踪或规划参数。
  // diagnostics_only=true（configs/spin_target.yaml）与 spin_target 未启用
  // （configs/standard3.yaml）两条原路径的行为完全不变。
  [[maybe_unused]] const bool spin_aim = spin_cfg.enabled && !spin_cfg.diagnostics_only;
  // 旋转靶正前方拦截 / 提前开火参数（诊断模式与跟随+开火模式共用同一套几何定义）
  [[maybe_unused]] const auto spin_intercept_cfg = spin_cfg.intercept_config();
#ifndef SP_VISION_UL_ROS2
  if (spin_cfg.enabled) {
    tools::logger()->error("spin_target requires standard_mpc_ul");
    return 2;
  }
#endif
  tools::Exiter exiter;
  tools::Plotter plotter;

#ifdef SP_VISION_UL_ROS2
  const auto ul_config_path = cli.get<std::string>("ul-config");
  const bool record_video = cli.get<bool>("record");

  std::ostringstream invocation;
  for (int i = 0; i < argc; ++i) {
    if (i > 0) invocation << ' ';
    invocation << argv[i];
  }
  tools::RunOptions run_options;
  run_options.output_root = cli.get<std::string>("runs-dir");
  run_options.config_path = config_path;
  run_options.ul_config_path = ul_config_path;
  run_options.layout_path =
    std::filesystem::exists("ul_debug_layout.xml") ? "ul_debug_layout.xml" : "mpc_layout.xml";
  run_options.invocation = invocation.str();
  run_options.record_video = record_video;
  tools::RunLogger run_log(run_options);
  pd::VisionSink vision_sink(run_log.run_dir(),record_video);
  long long diag_seq=0;
  pd::active=true;

  auto_aim::spin::Diagnostics spin(spin_cfg);
  auto_aim::spin::Snapshot spin_frame;
  auto_aim::spin::InterceptResult spin_intercept;
  if (spin_only) tools::logger()->info("[spin_target] DIAGNOSTICS ONLY; no command publisher");
  if (spin_aim)
    tools::logger()->info(
      "[spin_target] FOLLOW+FIRE：复用 standard3 的 UL 自瞄/火控链路，0x22 mode 置 spin_target(bit7)");
  io::GimbalBridgeClient gimbal(ul_config_path, spin_only);
  gimbal.set_comm_callbacks({
    [&run_log](const tools::ul::CommandTxSample & sample) {
      run_log.log_command_tx(sample);
    },
    [&run_log](const tools::ul::FeedbackRxSample & sample) {
      run_log.log_feedback_rx(sample);
    },
    [&run_log](const tools::ul::ShootStatusRxSample & sample) {
      run_log.log_shoot_status_rx(sample);
    },
  });
  tools::logger()->info(
    "[Run] 输出目录={}  video={} config={} ul_config={}",
    run_log.run_dir().string(), record_video ? "ON" : "OFF", config_path, ul_config_path);
#else
  tools::Recorder recorder;
  io::Gimbal gimbal(config_path);
#endif
  io::Camera camera(config_path);

  // 统一由本文件绘制带框画面；YOLO 内部不再重复创建 detection 窗口。
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

#ifdef SP_VISION_UL_ROS2
  // ── UL：跨线程目标快照 ────────────────────────────────────────────────
  // 相机线程在 tracker.track() 之后一次性构造完整 TargetPacket 并只 push 一次；
  // 规划线程一次 front() 取得同一帧的目标 + 观测状态 + 观测时间 + 帧时间。
  // 不再用两个独立 atomic 传递观测状态（会与 Target 错帧）。
  tools::ThreadSafeQueue<auto_aim::ul::TargetPacket, true> target_queue(1);
  target_queue.push(auto_aim::ul::empty_target_packet());
#else
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);
#endif

#ifndef SP_VISION_UL_ROS2
  // ── 打符对象只在原英雄 / UC 版本中构造 ────────────────────────────────
  // standard_mpc_ul 仅执行普通装甲板自瞄，编译期隔离打符入口：
  // 不构造 Buff_Detector / Buff_Solver / Buff_Target / Aimer，
  // 因而不可能执行 buff_aimer，也不可能产生打符开火请求。
  // auto_buff 源码与 CMake 依赖结构均不改动。
  auto_buff::Buff_Detector buff_detector(config_path);
  auto_buff::Solver buff_solver(config_path);
  auto_buff::SmallTarget buff_small_target;
  auto_buff::BigTarget buff_big_target;
  auto_buff::Aimer buff_aimer(config_path);
#endif
  cv::Mat img;
  Eigen::Quaterniond q;
  std::chrono::steady_clock::time_point t;

  std::atomic<bool> quit = false;

  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};
  DebugHud hud;

#ifdef SP_VISION_UL_ROS2
  // ── UL 火控配置（全部来自 UL 专用 yaml）──
  auto_aim::ul::FireControlConfig fire_config;
  try {
    fire_config = auto_aim::ul::FireControlConfig::from_yaml(ul_config_path);
  } catch (const std::exception & e) {
    tools::logger()->error("[UL-Fire] 无法读取火控配置 {}: {}", ul_config_path, e.what());
    return 3;
  }
  // 把 UL 的“云台到位容差”下发给 Planner（同时启用 Pitch 到位门控）。
  // 原英雄 / UC 不调用这个接口，行为完全不变。
  planner.set_fire_tolerances(fire_config.fire_yaw_error_rad, fire_config.fire_pitch_error_rad);

  tools::logger()->info(
    "[UL-Fire] launcher_installed={} target_stale={:.0f}ms require_trusted_speed={} "
    "yaw_tol={:.2f}deg pitch_tol={:.2f}deg",
    fire_config.launcher_installed ? "true" : "false", fire_config.target_stale_s * 1000.0,
    fire_config.require_bullet_speed_trusted ? "true" : "false",
    fire_config.fire_yaw_error_rad * 57.3, fire_config.fire_pitch_error_rad * 57.3);
  // 打符模式被 UL 拒绝的一次性告警（UL 只做普通自瞄）
  bool ul_buff_mode_rejected_logged = false;
#endif

  auto plan_thread = std::thread([&]() {
    if (spin_only) return;  // no planner loop, hold or control path in diagnostics
    auto t0 = std::chrono::steady_clock::now();
    uint16_t last_bullet_count = 0;

#ifdef SP_VISION_UL_ROS2
    // ── UL 最小安全输出检查 ──────────────────────────────────────────────
    // 与 ul_offline_link_test 共用同一份 auto_aim::ul::evaluate()。
    // 限值直接读取 configs/ul_bridge_client.yaml，不新增第二套独立限值。
    const auto ul_limits = auto_aim::ul::SafetyLimits::from_yaml(ul_config_path);
    auto_aim::ul::SafetyState ul_state;
    auto_aim::ul::LossHold loss_hold;
    using HoldOutput = auto_aim::ul::LossHold::Output;
    tools::logger()->info(
      "[UL-Safety] |yaw_vel|<={:.3f} rad/s, |yaw_acc|<={:.1f} rad/s^2, "
      "|pitch|<={:.3f} rad, jump_margin={:.3f} rad, continuity_gap={:.3f} s",
      ul_limits.max_abs_yaw_velocity_rad_s, ul_limits.max_abs_yaw_acceleration_rad_s2,
      ul_limits.max_abs_pitch_rad, ul_limits.max_yaw_jump_margin_rad,
      ul_limits.continuity_check_max_gap_s);
    uint64_t ul_reject_count = 0;
    auto_aim::ul::RejectReason ul_last_reject = auto_aim::ul::RejectReason::kNone;
    auto ul_last_reject_log = std::chrono::steady_clock::now();
    // 火控统计（视觉侧四态的前两态）
    uint64_t ul_vision_wants_fire = 0;
    uint64_t ul_client_fire_requests = 0;
    // 规划结束时弹速证据失效（实测过期 / 换源 / 变值）导致本帧禁止开火的次数
    uint64_t ul_speed_evidence_invalidations = 0;
    std::array<uint64_t, 15> ul_fire_reject_reason_count{};
    auto ul_last_fire_log = std::chrono::steady_clock::now();
#endif

    while (!quit) {
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
#ifdef SP_VISION_UL_ROS2
        // ── 一次 front() 取完整快照（队列长度保持 1，满时覆盖旧数据）──
        // 相机线程期间可能 push 下一帧，但本帧已持有完整拷贝，不受影响。
        const auto packet = target_queue.front();
        const auto target = packet.target;
        auto gs = gimbal.state();
        // ── 规划与火控共用同一份弹速快照 ──
        // 规划用这份快照的 mps 算弹道，火控用同一份的 trusted/source 判定可信度，
        // 杜绝“规划用 25 m/s 回退值、火控却按另一份可信弹速授权”。
        const auto speed_snapshot = gimbal.bullet_speed_status();
        auto_aim::ul::BulletSpeedEvidence speed_evidence_start;
        speed_evidence_start.mps = speed_snapshot.mps;
        speed_evidence_start.trusted = speed_snapshot.trusted;
        speed_evidence_start.source =
          static_cast<auto_aim::ul::BulletSpeedSource>(speed_snapshot.source);
        speed_evidence_start.measured_fresh = speed_snapshot.measured_fresh;
        // 实际云台状态只用于安全开火门控；MPC 本身保持开环中心点轨迹规划。
        // ── 旋转靶跟随+开火（spin_aim 且设了 target）────────────────────────────
        // 不追随单块装甲板：用同一份 4 板 EKF 状态求“旋转中心方向 / 圆周正前方拦截点”，
        // 云台稳定瞄准该点（静止参考轨迹），并按预测弹丸到达时装甲板是否进入正前方
        // 命中窗口决定是否提前请求开火。门控、MPC、输出安全、0x22 链路全部复用原有实现。
        auto_aim::spin::InterceptResult intercept;
        auto plan = [&]() {
          if (!spin_aim) {
            return planner.plan(target, speed_snapshot.mps, gs.yaw, gs.yaw_vel, gs.pitch);
          }
          if (!target.has_value()) return auto_aim::Plan{};
          const double state_age_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - packet.frame_time).count();
          auto_aim::spin::InterceptInput spin_input;
          spin_input.x = target->ekf_x();
          spin_input.armor_count = target->armor_count();
          spin_input.converged = target->convergence_latched();
          spin_input.diverged = target->diverged();
          spin_input.bullet_speed = speed_snapshot.mps;
          spin_input.state_age_s = state_age_s;
          intercept = auto_aim::spin::intercept(spin_input, spin_intercept_cfg);
          if (!intercept.valid) {
            planner.debug_armor_id = -1;
            return auto_aim::Plan{};  // fail-closed：无有效拦截点 -> 无控制（IDLE）
          }
          return planner.plan_spin(
            intercept.front_yaw, intercept.front_pitch, target->name, intercept.in_window,
            gs.yaw, gs.yaw_vel, gs.pitch);
        }();
        hud.spin_aim_mode.store(spin_aim);
        hud.spin_window_open.store(spin_aim && intercept.in_window);
        hud.spin_best_plate.store(intercept.best_plate);
        hud.spin_best_error_deg.store(static_cast<float>(intercept.best_angular_error * kRadToDeg));
        hud.spin_time_to_window.store(
          spin_aim && std::isfinite(intercept.time_to_window_s)
            ? static_cast<float>(intercept.time_to_window_s)
            : -1.0F);
#else
        auto target = target_queue.front();
        auto gs = gimbal.state();
        // 实际云台状态只用于安全开火门控；MPC 本身保持开环中心点轨迹规划。
        auto plan = planner.plan(target, gs.bullet_speed, gs.yaw, gs.yaw_vel, gs.pitch);
#endif

#ifdef SP_VISION_UL_ROS2
        // Keep the EKF running for diagnostics. Only fresh measurements may drive motion.
        const auto predicted_pitch = plan.pitch;
        const auto predicted_yaw = plan.yaw;
        const auto feedback = gimbal.state();
        const auto hold_now = std::chrono::steady_clock::now();
        const auto output = loss_hold.apply(
          plan, hold_now, packet.frame_time, packet.last_observation_time,
          packet.has_observation, target.has_value(),
          gimbal.is_gimbal_alive() && gimbal.mode() == io::GimbalMode::AUTO_AIM,
          feedback.yaw, feedback.pitch, fire_config.target_stale_s);
        const bool holding = output == HoldOutput::Hold;
        auto_aim::ul::SafetyOutput safety_output;
        auto_aim::ul::FireControlDecision fire_output;
        fire_output.reason = auto_aim::ul::FireRejectReason::kNone;
#endif

        // 下位机离线时强制停止控制
        if (!gimbal.is_gimbal_alive()) {
#ifdef SP_VISION_UL_ROS2
          loss_hold.reset();
          gimbal.send(false, false, 0, 0, 0, 0, spin_aim, packet.frame_id);
#else
          gimbal.send(false, false, 0, 0, 0, 0);
#endif
        } else {
#ifdef SP_VISION_UL_ROS2
          auto_aim::ul::SafetyInput safety_input;
          safety_input.plan = &plan;
          safety_input.target_valid = target.has_value();
          // 已由 is_gimbal_alive() 保证 0x23 反馈在线且未过期。
          safety_input.feedback_valid = true;
          safety_input.anchor_yaw = gs.yaw;
          safety_input.now = std::chrono::steady_clock::now();
          safety_output = auto_aim::ul::evaluate(safety_input, ul_limits, ul_state);
          const auto & decision = safety_output;

          if (decision.allow_control && holding) {
            // Position hold is always non-firing, including the first missed frame.
            fire_output.reason = auto_aim::ul::FireRejectReason::kTargetStale;
            gimbal.send(true, false, static_cast<float>(decision.yaw), 0, 0,
                        static_cast<float>(decision.pitch), spin_aim, packet.frame_id);
          } else if (decision.allow_control && output == HoldOutput::Live) {
            // ── 视觉侧火控判定（与 ul_offline_link_test 共用同一实现）──
            // 1) MPC 与输出安全检查完成后，按当前 steady_clock 重新计算真实观测年龄
            const auto obs_now = std::chrono::steady_clock::now();
            const double observation_age_s =
              auto_aim::ul::target_observation_age_s(packet, obs_now);
            // 2) 规划结束时复核弹速证据仍然成立（过期/换源/变值 -> 本帧禁止开火）
            auto_aim::ul::BulletSpeedEvidence speed_evidence_end;
            {
              const auto speed_now = gimbal.bullet_speed_status();
              speed_evidence_end.mps = speed_now.mps;
              speed_evidence_end.trusted = speed_now.trusted;
              speed_evidence_end.source =
                static_cast<auto_aim::ul::BulletSpeedSource>(speed_now.source);
              speed_evidence_end.measured_fresh = speed_now.measured_fresh;
            }
            const bool speed_evidence_ok =
              auto_aim::ul::evidence_still_valid(speed_evidence_start, speed_evidence_end);
            if (!speed_evidence_ok) ++ul_speed_evidence_invalidations;

            auto_aim::ul::FireControlInput fire_input;
            fire_input.plan = &plan;
            fire_input.target_valid = target.has_value();
            fire_input.has_target_observation = packet.has_observation;
            fire_input.target_observation_age_s = observation_age_s;
            fire_input.feedback_valid = true;  // is_gimbal_alive() 已保证
            fire_input.bullet_speed_trusted = speed_evidence_start.trusted && speed_evidence_ok;
            fire_input.bullet_speed_source = speed_evidence_start.source;
            fire_input.output_safety_allow_control = decision.allow_control;
            fire_input.output_safety_allow_fire = decision.allow_fire;
            fire_output = auto_aim::ul::evaluate(fire_input, fire_config);
            const auto & fire = fire_output;

            if (fire.vision_wants_fire) ++ul_vision_wants_fire;
            if (fire.client_fire_request) ++ul_client_fire_requests;
            if (fire.reason != auto_aim::ul::FireRejectReason::kNone) {
              // 只统计“视觉想开火但被下层拒绝”和逐层原因的首次/限频日志
              ++ul_fire_reject_reason_count[static_cast<int>(fire.reason)];
            }
            const auto now = std::chrono::steady_clock::now();
            if (tools::delta_time(now, ul_last_fire_log) > 1.0) {
              tools::logger()->info(
                "[UL-Fire] target={}/{} ballistic={} speed={}({}) mpc={}/{} track={:.4f} "
                "plan={:.4f} yaw={:.4f} pitch={:.4f} fb={} safety={} launcher={} "
                "=> wants={} request={} reason={}",
                fire.target_valid ? 1 : 0, fire.target_fresh ? 1 : 0, fire.ballistic_valid ? 1 : 0,
                auto_aim::ul::to_string(fire.bullet_speed_source), fire.bullet_speed_trusted ? 1 : 0,
                fire.yaw_mpc_ok ? 1 : 0, fire.pitch_mpc_ok ? 1 : 0, fire.mpc_tracking_error,
                fire.plan_shoot_error, fire.gimbal_yaw_error, fire.gimbal_pitch_error,
                fire.feedback_fresh ? 1 : 0, fire.output_safety_ok ? 1 : 0,
                fire.launcher_installed ? 1 : 0, fire.vision_wants_fire ? 1 : 0,
                fire.client_fire_request ? 1 : 0, auto_aim::ul::to_string(fire.reason));
              ul_last_fire_log = now;
            }

            // gimbal.send 的 fire 参数语义 = vision_wants_fire；
            // 客户端还会检查 launcher_installed 与可信新鲜的 0x24 can_fire，
            // 不满足时自动降级为 mode=1（继续跟踪，不请求开火）。
            // spin_aim 模式下最后一个标志位置 1（0x22 mode bit7 = spin_target），
            // standard3 路径保持 false，行为不变。
            gimbal.send(
              true, fire.vision_wants_fire, static_cast<float>(decision.yaw),
              static_cast<float>(decision.yaw_velocity),
              static_cast<float>(decision.yaw_acceleration), static_cast<float>(decision.pitch),
              spin_aim, packet.frame_id);
          } else {
            // 现有无效控制 / IDLE 通道：不下发异常角度、速度或加速度。
            gimbal.send(false, false, 0, 0, 0, 0, spin_aim, packet.frame_id);
            if (decision.reason != auto_aim::ul::RejectReason::kNoPlan) {
              ++ul_reject_count;
              ul_last_reject = decision.reason;
              const auto now = std::chrono::steady_clock::now();
              if (ul_reject_count == 1 || tools::delta_time(now, ul_last_reject_log) > 1.0) {
                tools::logger()->warn(
                  "[UL-Safety] 拒绝自动控制 #{}: reason={}（已改发 IDLE）", ul_reject_count,
                  auto_aim::ul::to_string(decision.reason));
                ul_last_reject_log = now;
              }
            }
          }
#else
          gimbal.send(
            plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch);
#endif
        }

        // ── 调试快照：相机窗口 HUD 与 PlotJuggler（UDP 9870）──
        // 只读 plan / fire 结果，不改变任何控制或火控判定。
        const bool shared_alive = gimbal.is_gimbal_alive();
        hud.has_target.store(target.has_value());
        hud.gimbal_alive.store(shared_alive);
        hud.plan_control.store(plan.control);
        hud.plan_fire.store(plan.fire);
        hud.armor_id.store(planner.debug_armor_id);
        hud.plan_yaw.store(plan.yaw);
        hud.plan_pitch.store(plan.pitch);
        hud.target_yaw.store(plan.target_yaw);
        hud.target_pitch.store(plan.target_pitch);
        hud.gimbal_yaw_error.store(plan.gimbal_yaw_error);
        hud.gimbal_pitch_error.store(plan.gimbal_pitch_error);
#ifdef SP_VISION_UL_ROS2
        hud.vision_wants_fire.store(fire_output.vision_wants_fire);
        hud.client_fire_request.store(fire_output.client_fire_request);
        hud.fire_reason.store(static_cast<int>(fire_output.reason));
        hud.safety_reason.store(static_cast<int>(safety_output.reason));
        hud.safety_allow_control.store(safety_output.allow_control);
        hud.bullet_speed.store(static_cast<float>(speed_snapshot.mps));
        hud.bullet_speed_source.store(speed_snapshot.source);
        hud.bullet_speed_trusted.store(speed_snapshot.trusted);
#else
        hud.bullet_speed.store(gs.bullet_speed);
        hud.bullet_speed_source.store(0);
        hud.bullet_speed_trusted.store(true);
#endif

        nlohmann::json data;
        const auto plot_now = std::chrono::steady_clock::now();
        data["t"] = tools::delta_time(plot_now, t0);
        data["t_mono_ns"] = std::chrono::duration_cast<std::chrono::nanoseconds>(
          plot_now.time_since_epoch()).count();
#ifdef SP_VISION_UL_ROS2
        data["camera_frame_id"] = packet.frame_id;
        data["loss_hold"] = holding;
        data["loss_hold_allowed"] = holding && safety_output.allow_control;
        data["motion_idle"] = output == HoldOutput::Idle;
        data["pre_hold_pitch"] = predicted_pitch;
        data["pre_hold_yaw"] = predicted_yaw;
        data["observed_this_frame"] = packet.has_observation &&
          packet.last_observation_time == packet.frame_time;
#endif
        data["mode"] = static_cast<int>(mode.load());
        data["gimbal_mode"] = static_cast<int>(gimbal.mode());
        data["alive"] = shared_alive ? 1 : 0;
        data["has_target"] = target.has_value() ? 1 : 0;
        data["armor_count"] = hud.armor_count.load();
        data["armor_id"] = planner.debug_armor_id;

        data["gimbal_yaw"] = gs.yaw;
        data["gimbal_yaw_vel"] = gs.yaw_vel;
        data["gimbal_yaw_acc"] = gs.yaw_acc;
        data["gimbal_pitch"] = gs.pitch;
        data["gimbal_pitch_vel"] = gs.pitch_vel;

        data["target_yaw"] = plan.target_yaw;
        data["target_pitch"] = plan.target_pitch;
        data["plan_yaw"] = plan.yaw;
        data["plan_yaw_vel"] = plan.yaw_vel;
        data["plan_yaw_acc"] = plan.yaw_acc;
        data["plan_pitch"] = plan.pitch;
        data["plan_pitch_vel"] = plan.pitch_vel;
        data["plan_pitch_acc"] = plan.pitch_acc;
        data["control"] = plan.control ? 1 : 0;
        data["fire"] = plan.fire ? 1 : 0;
        data["fire_before_safety_gate"] = plan.fire_before_safety_gate ? 1 : 0;
        data["fire_after_safety_gate"] = plan.fire_after_safety_gate ? 1 : 0;
        data["fire_gate_suppressed"] = plan.fire_gate_suppressed ? 1 : 0;
        data["solver_invoked"] = plan.solver_invoked ? 1 : 0;
        data["mpc_yaw_ok"] = plan.mpc_yaw_ok ? 1 : 0;
        data["mpc_pitch_ok"] = plan.mpc_pitch_ok ? 1 : 0;
        data["mpc_tracking_ok"] = plan.gate_mpc_tracking_ok ? 1 : 0;
        data["plan_shoot_ok"] = plan.gate_plan_shoot_ok ? 1 : 0;
        data["gimbal_yaw_ok"] = plan.gate_gimbal_yaw_ok ? 1 : 0;
        data["gimbal_pitch_ok"] = plan.gate_gimbal_pitch_ok ? 1 : 0;

        data["plan_shoot_error"] = plan.plan_shoot_error;
        data["gimbal_plan_error"] = plan.gimbal_plan_error;
        data["gimbal_shoot_error"] = plan.gimbal_shoot_error;
        data["mpc_tracking_error"] = plan.mpc_tracking_error;
        data["gimbal_yaw_error"] = plan.gimbal_yaw_error;
        data["gimbal_pitch_error"] = plan.gimbal_pitch_error;
        data["quintic_active"] = plan.quintic_active ? 1 : 0;
        data["quintic_duration"] = plan.quintic_duration;
        data["trajectory_planner_type"] = plan.trajectory_planner_type;
        const auto & gate_stats = planner.fire_gate_stats();
        data["gate_mpc_tracking_rejects"] = gate_stats.mpc_tracking_rejects;
        data["gate_plan_shoot_rejects"] = gate_stats.plan_shoot_rejects;
        data["gate_gimbal_yaw_rejects"] = gate_stats.gimbal_yaw_rejects;
        data["gate_gimbal_pitch_rejects"] = gate_stats.gimbal_pitch_rejects;
        data["gate_fire_true_frames"] = gate_stats.fire_true_frames;

        if (target.has_value()) {
          const auto x = target->ekf_x();
          if (x.size() >= 11) {
            data["ekf_z"] = x[4];
            data["ekf_vz"] = x[5];
            data["ekf_yaw"] = x[6];
            data["ekf_w"] = x[7];
            data["ekf_r"] = x[8];
            data["ekf_l"] = x[9];
            data["ekf_h"] = x[10];
          }
          data["target_last_id"] = target->last_id;
        }

#ifdef SP_VISION_UL_ROS2
        data["bullet_speed"] = speed_snapshot.mps;
        data["bullet_speed_trusted"] = speed_snapshot.trusted ? 1 : 0;
        data["bullet_speed_source"] = speed_snapshot.source;
        data["measured_fresh"] = speed_snapshot.measured_fresh ? 1 : 0;
        data["safety_allow_control"] = safety_output.allow_control ? 1 : 0;
        data["safety_allow_fire"] = safety_output.allow_fire ? 1 : 0;
        data["safety_reason"] = static_cast<int>(safety_output.reason);
        data["vision_wants_fire"] = fire_output.vision_wants_fire ? 1 : 0;
        data["client_fire_request"] = fire_output.client_fire_request ? 1 : 0;
        data["fire_reason"] = static_cast<int>(fire_output.reason);
        data["launcher_installed"] = fire_output.launcher_installed ? 1 : 0;

        // ── 旋转靶跟随+开火：本帧规划实际使用的拦截点 / 命中窗口 / 时序门控 ──
        // （相机线程的 spin_aim_* 是帧时刻预测，这里 spin_plan_* 是规划线程当帧控制判定）
        data["spin_aim_mode"] = spin_aim ? 1 : 0;
        if (spin_aim) {
          data["spin_gate_spin_ok"] = plan.gate_spin_ok ? 1 : 0;
          data["spin_plan_valid"] = intercept.valid ? 1 : 0;
          data["spin_plan_status"] = intercept.status;
          data["spin_plan_window_open"] = intercept.in_window ? 1 : 0;
          data["spin_plan_best_plate"] = intercept.best_plate;
          data["spin_plan_best_error_deg"] = intercept.best_angular_error * kRadToDeg;
          data["spin_plan_hit_angle_deg"] = intercept.hit_angle * kRadToDeg;
          data["spin_plan_window_duration_s"] =
            std::isfinite(intercept.window_duration_s) ? intercept.window_duration_s : -1.0;
          data["spin_plan_time_to_window_s"] =
            std::isfinite(intercept.time_to_window_s) ? intercept.time_to_window_s : -1.0;
          data["spin_plan_front_x_m"] = intercept.front_point.x();
          data["spin_plan_front_y_m"] = intercept.front_point.y();
          data["spin_plan_front_z_m"] = intercept.front_point.z();
          data["spin_plan_flight_time_s"] = intercept.flight_time_s;
          data["spin_plan_meet_delay_s"] = intercept.meet_delay_s;
          data["spin_plan_state_age_s"] = intercept.state_age_s;
        }

        const auto comm = gimbal.comm_telemetry();
        data["tx_0x22_interval_ms"] = comm.has_tx_0x22 ? comm.tx_0x22_interval_ms : -1.0;
        data["tx_0x22_mode"] = static_cast<int>(comm.tx_0x22_mode);
        data["rx_0x23_interval_ms"] = comm.has_rx_0x23 ? comm.rx_0x23_interval_ms : -1.0;
        data["gimbal_mode_raw"] = static_cast<int>(comm.gimbal_mode_raw);
        data["rx_0x24_interval_ms"] = comm.has_rx_0x24 ? comm.rx_0x24_interval_ms : -1.0;
        data["shoot_trusted"] = comm.shoot_trusted ? 1 : 0;
        data["shoot_can_fire"] = comm.shoot_can_fire ? 1 : 0;
        data["shoot_reject_reason"] = static_cast<int>(comm.shoot_reject_reason);
        data["shoot_bullet_speed_mmps"] = comm.shoot_bullet_speed_mmps;
        data["shoot_launcher_state"] = static_cast<int>(comm.shoot_launcher_state);
        data["vision_mode_changes"] = comm.vision_mode_changes;
        data["gimbal_mode_changes"] = comm.gimbal_mode_changes;
        data["reject_reason_changes"] = comm.reject_reason_changes;
        data["can_fire_changes"] = comm.can_fire_changes;
#else
        data["bullet_speed"] = gs.bullet_speed;
#endif
        plotter.plot(data);
#ifdef SP_VISION_UL_ROS2
        run_log.log_telemetry(data);
#endif

        std::this_thread::sleep_for(10ms);
      } else {
#ifdef SP_VISION_UL_ROS2
        loss_hold.reset();
#endif
        std::this_thread::sleep_for(200ms);
      }
    }

#ifdef SP_VISION_UL_ROS2
    tools::logger()->info(
      "[UL-Safety] 运行结束：累计拒绝 {} 次，最后一次原因={}", ul_reject_count,
      auto_aim::ul::to_string(ul_last_reject));
    tools::logger()->info(
      "[UL-Fire] 运行结束：vision_wants_fire={} client_fire_request={} "
      "speed_evidence_invalidated={} "
      "Planner 门控拒绝(MPC跟踪/规划角/云台Yaw/云台Pitch)={}/{}/{}/{}",
      ul_vision_wants_fire, ul_client_fire_requests, ul_speed_evidence_invalidations,
      planner.fire_gate_stats().mpc_tracking_rejects,
      planner.fire_gate_stats().plan_shoot_rejects,
      planner.fire_gate_stats().gimbal_yaw_rejects,
      planner.fire_gate_stats().gimbal_pitch_rejects);
    for (std::size_t i = 0; i < ul_fire_reject_reason_count.size(); ++i) {
      if (ul_fire_reject_reason_count[i] == 0) continue;
      tools::logger()->info(
        "[UL-Fire] 拒绝原因 {} -> {} 次",
        auto_aim::ul::to_string(static_cast<auto_aim::ul::FireRejectReason>(i)),
        ul_fire_reject_reason_count[i]);
    }
#endif
  });

  auto last_stats_time = std::chrono::steady_clock::now();
  bool last_alive = false;
  uint64_t frame_count = 0;
  // 仅在显式 SHOW=1 时打开相机调试窗口，避免无显示环境（launch/部署）创建窗口失败。
  const bool show_debug = []() {
    const char * show = std::getenv("SHOW");
    return show != nullptr && std::string(show) == "1";
  }();
  RoiSelectionUi roi_ui;
  if (show_debug) {
    cv::namedWindow("standard_mpc", cv::WINDOW_AUTOSIZE);
    cv::setMouseCallback("standard_mpc", on_roi_mouse, &roi_ui);
    tools::logger()->info("[ROI] SHOW=1：鼠标左键拖拽框选 ROI，右键恢复全图检测");
  }
  auto last_debug_time = std::chrono::steady_clock::now();
  double debug_fps = 0.0;

  while (!exiter.exit()) {
    mode = gimbal.mode();
    if (mode.load() != io::GimbalMode::AUTO_AIM) {
      hud.armor_count.store(0);
      // 非 AUTO_AIM 时不再显示旋转靶等待中的命中窗口（避免沿用上一帧状态）
      hud.spin_aim_mode.store(false);
      hud.spin_window_open.store(false);
    }

    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
#ifdef SP_VISION_UL_ROS2
      // ── 模式切换：作废旧模式遗留的目标快照 ──
      // 从 AUTO_AIM 切出（或重新进入）时，队列里的 packet 属于上一个模式，
      // 不能直接当作新的有效开火目标：先清空并放入“无目标/无观测”空快照。
      // 下一帧相机线程 push 的真实快照才会重新参与火控判定。
      target_queue.clear();
      target_queue.push(auto_aim::ul::empty_target_packet());
#endif
    }

    // ── 通信健康监控 ──
    bool alive = gimbal.is_gimbal_alive();
    if (alive != last_alive) {
      if (!alive)
        tools::logger()->error("[Main] Gimbal OFFLINE — no data from lower computer for >100ms");
      else
        tools::logger()->info("[Main] Gimbal ONLINE — communication restored");
      last_alive = alive;
    }

    // 每约 1 秒打印一次通信统计
    frame_count++;
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_stats_time).count() >= 1000) {
      auto s = gimbal.stats();
      tools::logger()->info(
        "[Stats] TX:{} err:{} drop:{} | RX:{} chkerr:{} | alive:{}",
        s.tx_frames.load(), s.tx_errors.load(), s.tx_dropped.load(),
        s.rx_frames.load(), s.rx_checksum_err.load(),
        alive ? "YES" : "NO");
      last_stats_time = now;
    }

    std::uint64_t frame_id = 0;
#ifdef SP_VISION_UL_ROS2
    auto& diag=pd::row;
    diag={{"seq",diag_seq++},{"detections",pd::J::array()},{"pnp",pd::J::array()},
          {"updates",pd::J::array()},{"diverged",false},{"q_source","identity"}};
#endif
    camera.read(img, t, &frame_id);
    if (show_debug) {
      if (roi_ui.apply_pending) {
        const cv::Rect clipped = roi_ui.pending_roi & cv::Rect(0, 0, img.cols, img.rows);
        if (clipped.width >= 20 && clipped.height >= 20) {
          yolo.set_roi(clipped, true);
          tools::logger()->info(
            "[ROI] 更新为 x={} y={} width={} height={} (可同步写入 yaml 的 roi 字段)",
            clipped.x, clipped.y, clipped.width, clipped.height);
        }
        roi_ui.apply_pending = false;
      }
      if (roi_ui.disable_pending) {
        yolo.set_roi({}, false);
        tools::logger()->info("[ROI] 已关闭，恢复全图检测");
        roi_ui.disable_pending = false;
      }
    }
#ifdef SP_VISION_UL_ROS2
    diag["read_ns"]=pd::ns();
    diag["camera_frame_id"]=frame_id;diag["t_mono_ns"]=pd::ns(t);
    gimbal.set_current_frame_id(frame_id);
#endif
    auto q = gimbal.q(t);
#ifdef SP_VISION_UL_ROS2
    diag["q_done_ns"]=pd::ns();
    diag["q_wxyz"]={q.w(),q.x(),q.y(),q.z()};
    diag["online"]=alive;diag["mode"]=int(mode.load());
    auto latest_rx=pd::latest.load();
    if(latest_rx){diag["latest_rx_ns"]=latest_rx;diag["image_minus_rx_ms"]=(pd::ns(t)-latest_rx)*1e-6;}
    cv::Mat unmarked;
#endif
    // UL 版本不使用打符云台状态（打符分支已编译移除）；原英雄 / UC 仍在使用。
    [[maybe_unused]] auto gs = gimbal.state();
    solver.set_R_gimbal2world(q);

    /// 自瞄
    if (spin_only || mode.load() == io::GimbalMode::AUTO_AIM) {
      // 框选 ROI 期间暂停检测并向 Planner 送入空目标，避免误控制/误击发。
      const bool roi_dragging = show_debug && roi_ui.dragging;
      auto armors = roi_dragging ? std::list<auto_aim::Armor>{} : yolo.detect(img);
#ifdef SP_VISION_UL_ROS2
      diag["detect_done_ns"]=pd::ns();
      for(const auto& a:armors)diag["detections"].push_back(pd::det(a));
#endif
      auto targets = roi_dragging ? std::list<auto_aim::Target>{} : tracker.track(armors, t);
#ifdef SP_VISION_UL_ROS2
      diag["track_done_ns"]=pd::ns();
      diag["state"]=tracker.state();
      if(!targets.empty())diag["track_x"]=pd::vec(targets.front().ekf_x());
      // 诊断模式与跟随+开火模式都生成旋转靶快照（跟随模式用于叠加层与 telemetry）。
      if (spin_cfg.enabled) {
        const bool pose = alive && diag.value("q_source", std::string{}) != "identity";
        spin_frame = spin.capture(tracker, frame_id, t, roi_dragging, pose);
        // 正前方拦截点 / 到达时刻预测板位 / 命中窗口：与规划线程共用同一份纯函数
        // （这里按帧时刻 state_age=0 计算，仅用于叠加层与 telemetry，不参与控制/火控）。
        spin_intercept = auto_aim::spin::InterceptResult{};
        if (spin_frame.x.size() == 11) {
          auto_aim::spin::InterceptInput spin_input;
          spin_input.x = spin_frame.x;
          spin_input.armor_count = spin_frame.count;
          spin_input.converged = spin_frame.converged;
          spin_input.diverged = spin_frame.diverged;
          spin_input.bullet_speed = gimbal.bullet_speed_status().mps;
          spin_input.state_age_s = 0.0;
          spin_intercept = auto_aim::spin::intercept(spin_input, spin_intercept_cfg);
        }
        hud.has_target.store(!targets.empty());
        if (spin_cfg.enable_diagnostics_log || spin_cfg.enable_plotjuggler) {
          auto sample = spin_frame.telemetry();
          sample.update(spin_intercept.telemetry());
          if (spin_cfg.enable_diagnostics_log) run_log.log_telemetry(sample);
          if (spin_cfg.enable_plotjuggler) plotter.plot(sample);
        }
      }
      if(record_video)unmarked=img.clone();
#endif

      hud.armor_count.store(static_cast<int>(armors.size()));

      // 绿色框：本帧所有 YOLO 检测到的装甲板
      std::vector<cv::Rect> detected_boxes;
      detected_boxes.reserve(armors.size());
      for (const auto & armor : armors) {
        const auto box = armor_box(armor);
        if (box.width <= 0 || box.height <= 0) continue;
        detected_boxes.push_back(box);
        cv::rectangle(img, box, cv::Scalar(0, 255, 0), 2);
        tools::draw_text(
          img,
          fmt::format(
            "{:.2f} {} {}", armor.confidence, auto_aim::COLORS[armor.color],
            auto_aim::ARMOR_NAMES[armor.name]),
          box.tl() + cv::Point(2, -4), cv::Scalar(0, 255, 0), 0.5, 1);
      }

      // 红色框：Tracker 模型重投影出的装甲板；粗框为 Planner 当前选中的瞄准板
      if (!targets.empty()) {
        const auto & target = targets.front();
        const auto xyza_list = target.armor_xyza_list();
        std::vector<cv::Rect> target_boxes;
        target_boxes.reserve(xyza_list.size());
        for (const auto & xyza : xyza_list) {
          auto points =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          if (points.empty()) {
            target_boxes.emplace_back();
            continue;
          }
          const auto box = cv::boundingRect(points);
          target_boxes.push_back(box);
          if (box.width > 0 && box.height > 0) {
            cv::rectangle(img, box, cv::Scalar(0, 0, 255), 1);
          }
        }

        int armor_id = hud.armor_id.load();
        if (armor_id < 0 || armor_id >= static_cast<int>(target_boxes.size())) {
          armor_id = choose_target_armor_index(target_boxes, detected_boxes, img.size());
        }
        if (armor_id >= 0 && armor_id < static_cast<int>(target_boxes.size())) {
          const auto & box = target_boxes[armor_id];
          if (box.width > 0 && box.height > 0) {
            cv::rectangle(img, box, cv::Scalar(0, 0, 255), 3);
            tools::draw_text(
              img, fmt::format("TARGET {}", armor_id), box.tl() + cv::Point(2, -6),
              cv::Scalar(0, 0, 255), 0.6, 2);
            const cv::Point center(box.x + box.width / 2, box.y + box.height / 2);
            cv::drawMarker(img, center, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 18, 2);
          }
        }
      }
#ifdef SP_VISION_UL_ROS2
      // ── 一次构造完整快照，只 push 一次 ──
      // 目标、真实观测状态、观测时间戳、本帧采集时间必须来自同一次 track()：
      // 目标与观测状态分两次传递会出现“第 N 帧目标 + 第 N+1 帧观测”。
      auto_aim::ul::TargetPacket packet;
      if (!targets.empty()) packet.target = targets.front();
      packet.has_observation = !roi_dragging && tracker.has_observation();
      packet.last_observation_time = roi_dragging ? decltype(tracker.last_observation_time()){}
                                                  : tracker.last_observation_time();
      packet.frame_time = t;
      packet.frame_id = frame_id;
      if (!spin_only) target_queue.push(packet);
#else
      if (!targets.empty())
        target_queue.push(targets.front());
      else
        target_queue.push(std::nullopt);
#endif
    }

#ifndef SP_VISION_UL_ROS2
    /// 打符（原英雄 / UC 保留：小符 / 大符）
    else if (mode.load() == io::GimbalMode::SMALL_BUFF || mode.load() == io::GimbalMode::BIG_BUFF) {
      buff_solver.set_R_gimbal2world(q);

      auto power_runes = buff_detector.detect(img);

      buff_solver.solve(power_runes);

      auto_aim::Plan buff_plan;
      if (mode.load() == io::GimbalMode::SMALL_BUFF) {
        buff_small_target.get_target(power_runes, t);
        auto target_copy = buff_small_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      } else if (mode.load() == io::GimbalMode::BIG_BUFF) {
        buff_big_target.get_target(power_runes, t);
        auto target_copy = buff_big_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      }
      gimbal.send(
        buff_plan.control, buff_plan.fire, buff_plan.yaw, buff_plan.yaw_vel, buff_plan.yaw_acc,
        buff_plan.pitch, true);

    }
#else
    /// UL 只执行普通装甲板自瞄：SMALL_BUFF / BIG_BUFF 一律走安全 IDLE
    else if (mode.load() == io::GimbalMode::SMALL_BUFF || mode.load() == io::GimbalMode::BIG_BUFF) {
      // 打符分支已在编译期移除（不构造 Detector/Aimer），这里显式禁止控制与开火。
      gimbal.send(false, false, 0, 0, 0, 0);
      if (!ul_buff_mode_rejected_logged) {
        tools::logger()->warn(
          "[UL-Scope] 收到打符模式（{}）：UL 普通自瞄不支持打符，已强制 IDLE 且不产生开火请求",
          gimbal.str(mode.load()));
        ul_buff_mode_rejected_logged = true;
      }
    }
#endif
    else
      gimbal.send(false, false, 0, 0, 0, 0);

#ifdef SP_VISION_UL_ROS2
    if(record_video&&unmarked.empty())unmarked=img.clone();
    diag["enqueue_ns"]=pd::ns();
    vision_sink.push(std::move(diag),std::move(unmarked));
#endif
    if (show_debug) {
      const auto debug_now = std::chrono::steady_clock::now();
      const double debug_dt = tools::delta_time(debug_now, last_debug_time);
      last_debug_time = debug_now;
      if (debug_dt > 1e-6) {
        const double instant_fps = 1.0 / debug_dt;
        debug_fps = debug_fps <= 0.0 ? instant_fps : 0.9 * debug_fps + 0.1 * instant_fps;
      }

      const bool alive_now = gimbal.is_gimbal_alive();
      const auto current_mode = mode.load();
      const auto gimbal_mode = gimbal.mode();
      const auto state = tracker.state();
      const int y = 28;
      const auto ok_color = alive_now ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);

      tools::draw_text(
        img,
        fmt::format(
          "MODE:{}  GIMBAL:{}  LINK:{}  FPS:{:.1f}", gimbal.str(current_mode),
          gimbal.str(gimbal_mode), alive_now ? "ONLINE" : "OFFLINE", debug_fps),
        {10, y}, ok_color, 0.9, 2);
      tools::draw_text(
        img,
        fmt::format(
          "TARGET:{}  ARMORS:{}  STATE:{}  OBS:{}  ID:{}",
          hud.has_target.load() ? "YES" : "NO", hud.armor_count.load(), state,
          tracker.has_observation() ? "YES" : "NO", hud.armor_id.load()),
        {10, y + 32}, ok_color, 0.7, 2);
      tools::draw_text(
        img,
        fmt::format(
          "YAW  g:{:.1f}  p:{:.1f}  t:{:.1f}  err:{:.1f} deg", gs.yaw * kRadToDeg,
          hud.plan_yaw.load() * kRadToDeg, hud.target_yaw.load() * kRadToDeg,
          hud.gimbal_yaw_error.load() * kRadToDeg),
        {10, y + 64}, cv::Scalar(255, 255, 255), 0.65, 2);
      tools::draw_text(
        img,
        fmt::format(
          "PIT  g:{:.1f}  p:{:.1f}  t:{:.1f}  err:{:.1f} deg", gs.pitch * kRadToDeg,
          hud.plan_pitch.load() * kRadToDeg, hud.target_pitch.load() * kRadToDeg,
          hud.gimbal_pitch_error.load() * kRadToDeg),
        {10, y + 94}, cv::Scalar(255, 255, 255), 0.65, 2);
#ifdef SP_VISION_UL_ROS2
      const auto fire_color = hud.client_fire_request.load()
                                ? cv::Scalar(0, 0, 255)
                                : (hud.vision_wants_fire.load() ? cv::Scalar(0, 165, 255)
                                                                : cv::Scalar(200, 200, 200));
      tools::draw_text(
        img,
        fmt::format(
          "FIRE  vision:{}  client:{}  reason:{}  safety:{}  speed:{:.1f}({}){}",
          hud.vision_wants_fire.load() ? "YES" : "NO",
          hud.client_fire_request.load() ? "YES" : "NO",
          auto_aim::ul::to_string(
            static_cast<auto_aim::ul::FireRejectReason>(hud.fire_reason.load())),
          auto_aim::ul::to_string(
            static_cast<auto_aim::ul::RejectReason>(hud.safety_reason.load())),
          hud.bullet_speed.load(),
          auto_aim::ul::to_string(
            static_cast<auto_aim::ul::BulletSpeedSource>(hud.bullet_speed_source.load())),
          hud.bullet_speed_trusted.load() ? "" : " UNTRUSTED"),
        {10, y + 124}, fire_color, 0.55, 1);
      const auto comm = gimbal.comm_telemetry();
      tools::draw_text(
        img,
        fmt::format(
          "COMM  tx0x22:{:.1f}ms  rx0x23:{:.1f}ms  rx0x24:{:.1f}ms  CAN:{}  REJ:{}",
          comm.has_tx_0x22 ? comm.tx_0x22_interval_ms : -1.0,
          comm.has_rx_0x23 ? comm.rx_0x23_interval_ms : -1.0,
          comm.has_rx_0x24 ? comm.rx_0x24_interval_ms : -1.0,
          comm.shoot_can_fire ? "1" : "0",
          tools::ul::reject_reason_name(comm.shoot_reject_reason)),
        {10, y + 150}, cv::Scalar(200, 200, 200), 0.5, 1);
      if (hud.spin_aim_mode.load()) {
        const bool spin_open = hud.spin_window_open.load();
        const float wait = hud.spin_time_to_window.load();
        const std::string wait_text =
          wait >= 0.0F ? fmt::format("{:.2f} s", wait) : std::string("--");
        tools::draw_text(
          img,
          fmt::format(
            "SPIN  window:{}  plate:{}  err:{:.1f} deg  wait:{}",
            spin_open ? "OPEN" : "CLOSED", hud.spin_best_plate.load(),
            hud.spin_best_error_deg.load(), wait_text),
          {10, y + 176}, spin_open ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255), 0.55, 1);
      }
#else
      tools::draw_text(
        img,
        fmt::format(
          "PLAN  control:{}  fire:{}  speed:{:.1f}", hud.plan_control.load() ? "YES" : "NO",
          hud.plan_fire.load() ? "YES" : "NO", hud.bullet_speed.load()),
        {10, y + 124}, cv::Scalar(200, 200, 200), 0.55, 1);
#endif
      cv::drawMarker(
        img, cv::Point(img.cols / 2, img.rows / 2), cv::Scalar(255, 255, 0), cv::MARKER_CROSS,
        24, 2);

      // ROI 边界与框选预览
      const auto current_roi = yolo.roi();
      if (yolo.use_roi() && current_roi.width > 0 && current_roi.height > 0) {
        cv::rectangle(img, current_roi, cv::Scalar(0, 255, 255), 2);
        tools::draw_text(
          img, fmt::format("ROI {}x{}", current_roi.x, current_roi.y),
          current_roi.tl() + cv::Point(3, 18), cv::Scalar(0, 255, 255), 0.55, 1);
      }
      if (roi_ui.has_selection && roi_ui.selection.width > 0 && roi_ui.selection.height > 0) {
        cv::rectangle(img, roi_ui.selection, cv::Scalar(255, 255, 0), 2);
        tools::draw_text(
          img, fmt::format("{}x{}", roi_ui.selection.width, roi_ui.selection.height),
          roi_ui.selection.tl() + cv::Point(3, 18), cv::Scalar(255, 255, 0), 0.55, 1);
      }
      tools::draw_text(
        img,
        fmt::format(
          "ROI:{}  x={} y={} w={} h={} | mouse drag=select  right-click=full image",
          yolo.use_roi() ? "ON" : "OFF", current_roi.x, current_roi.y, current_roi.width,
          current_roi.height),
        {10, img.rows - 14}, cv::Scalar(200, 200, 200), 0.5, 1);

#ifndef SP_VISION_UL_ROS2
      recorder.record(img, q, t);
#endif

      cv::Mat display = img;
      if (display.cols > 1400) cv::resize(display, display, {}, 0.5, 0.5);
      roi_ui.image_size = img.size();
      roi_ui.display_scale =
        img.cols > 0 ? static_cast<double>(display.cols) / static_cast<double>(img.cols) : 1.0;
#ifdef SP_VISION_UL_ROS2
      if (spin_cfg.enabled)
        spin.overlay(display, spin_frame, solver, roi_ui.display_scale, &spin_intercept);
#endif
      cv::imshow("standard_mpc", display);
      const int key = cv::waitKey(1);
      if (key == 'q' || key == 27) break;
    } else {
#ifndef SP_VISION_UL_ROS2
      recorder.record(img, q, t);
#endif
    }
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  if (!spin_only) gimbal.send(false, false, 0, 0, 0, 0);

  return 0;
}
