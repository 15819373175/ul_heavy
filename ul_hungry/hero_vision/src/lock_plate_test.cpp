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
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "io/dm_imu/dm_imu.hpp"
#ifdef SP_VISION_UL_ROS2
#include "io/gimbal/gimbal_bridge_client.hpp"
#include "tasks/auto_aim/planner/ul_fire_control.hpp"
#include "tasks/auto_aim/planner/ul_output_safety.hpp"
#include "tasks/auto_aim/planner/ul_target_packet.hpp"
#include "tasks/auto_aim/planner/ul_loss_hold.hpp"
#include "tools/ul_run_logger.hpp"
#include "tools/vision_sink.hpp"
#else
#include "io/gimbal/gimbal.hpp"
#endif
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/multithread/commandgener.hpp"
#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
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

// ─────────────────────────────────────────────────────────────────────────────
// 单板锁定跟踪器
//
// 与标准 Tracker 的差异：
//   1. 只锁定一块物理装甲板，不按车体半径生成多块虚拟板，也不会触发
//      Target::update() 里的 id 匹配 / is_switch_ 切板；
//   2. 不运行 11 维车体 EKF 的量测更新。这里仅对锁定板的 PnP 位姿做一个
//      轻量的 alpha-beta 平滑（位置 + yaw），然后把单板位姿装入
//      Target(..., armor_num=1) 交给原有 Planner；
//   3. 丢失目标超过 max_temp_lost_count 帧后重新进入 lost，绝不自动切到
//      其他装甲板；重新出现后从 lost 重新捕获当前最靠近画面中心的板。
// ─────────────────────────────────────────────────────────────────────────────
class SinglePlateTracker
{
public:
  using Time = std::chrono::steady_clock::time_point;

  SinglePlateTracker(const std::string & config_path, auto_aim::Solver & solver)
  : solver_{solver}
  {
    auto yaml = YAML::LoadFile(config_path);
    enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? auto_aim::Color::red
                                                                    : auto_aim::Color::blue;
    if (yaml["max_temp_lost_count"]) {
      max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
    }
    tools::logger()->info(
      "[LockTracker] 单板锁定模式：enemy_color={} max_temp_lost_count={}",
      auto_aim::COLORS[static_cast<int>(enemy_color_)], max_temp_lost_count_);
  }

  std::string state() const { return state_; }

  bool has_observation() const { return has_observation_; }

  Time last_observation_time() const { return last_observation_time_; }

  std::list<auto_aim::Target> track(
    std::list<auto_aim::Armor> & armors, Time t, bool use_enemy_color = true)
  {
    armors.remove_if([&](const auto_aim::Armor & a) {
      return a.color == auto_aim::Color::extinguish ||
             (use_enemy_color && a.color != enemy_color_);
    });

    double dt = 0.0;
    if (locked_ && last_update_time_ != Time{}) {
      dt = tools::delta_time(t, last_update_time_);
      if (!std::isfinite(dt) || dt < 0.0) dt = 0.0;
      // 与标准 Tracker 一致：相机断流超过 0.1s 视为旧锁定失效。
      if (dt > 0.1) {
        reset();
        dt = 0.0;
      }
    }

    bool found = false;
    std::optional<auto_aim::Armor> observed;

    if (!locked_) {
      if (!armors.empty()) {
        // 首次捕获：优先高优先级，其次靠近画面中心。之后不再因为出现更高
        // 优先级目标而换板。
        const cv::Point2f img_center(1440.0F / 2.0F, 1080.0F / 2.0F);
        auto best_it = armors.begin();
        double best_score = std::numeric_limits<double>::max();
        for (auto it = armors.begin(); it != armors.end(); ++it) {
          const double score = 1e6 * static_cast<int>(it->priority) +
                               cv::norm(it->center - img_center);
          if (score < best_score) {
            best_score = score;
            best_it = it;
          }
        }
        observed = *best_it;
        solver_.solve(*observed);
        found = true;
      }
    } else {
      // 锁定后只允许同一 name/type 的检测参与关联，并取离预测位置最近的
      // 一块；不会因为其他板优先级更高而切换。
      const Eigen::Vector3d predicted_pos = pos_ + vel_ * dt;
      double best_dist = std::numeric_limits<double>::max();
      for (auto & armor : armors) {
        if (armor.name != name_ || armor.type != armor_type_) continue;
        solver_.solve(armor);
        const double dist = (armor.xyz_in_world - predicted_pos).norm();
        if (dist < best_dist) {
          best_dist = dist;
          observed = armor;
          found = true;
        }
      }
    }

    if (!found) {
      if (!locked_) {
        state_ = "lost";
        return {};
      }

      ++miss_count_;
      if (miss_count_ > max_temp_lost_count_) {
        reset();
        return {};
      }

      // 短时丢检测：只做常数速度外推，不刷新 has_observation /
      // last_observation_time，UL LossHold 会据此保持上一帧安全输出。
      if (last_update_time_ != Time{}) {
        double pred_dt = tools::delta_time(t, last_update_time_);
        if (!std::isfinite(pred_dt) || pred_dt < 0.0) pred_dt = 0.0;
        pos_ += vel_ * pred_dt;
        yaw_ = tools::limit_rad(yaw_ + yaw_vel_ * pred_dt);
        last_update_time_ = t;
      }
      state_ = "temp_lost";
      if (!last_armor_.has_value()) {
        reset();
        return {};
      }
      return {make_target(*last_armor_, t)};
    }

    if (!locked_) {
      pos_ = observed->xyz_in_world;
      vel_.setZero();
      yaw_ = observed->ypr_in_world[0];
      yaw_vel_ = 0.0;
      name_ = observed->name;
      armor_type_ = observed->type;
      locked_ = true;
      last_update_time_ = t;
      miss_count_ = 0;
    } else {
      const Eigen::Vector3d predicted_pos = pos_ + vel_ * dt;
      const double predicted_yaw = tools::limit_rad(yaw_ + yaw_vel_ * dt);
      const Eigen::Vector3d residual = observed->xyz_in_world - predicted_pos;
      const double yaw_residual =
        tools::limit_rad(observed->ypr_in_world[0] - predicted_yaw);

      constexpr double kAlphaPos = 0.45;
      constexpr double kBetaPos = 0.02;
      constexpr double kAlphaYaw = 0.50;
      constexpr double kBetaYaw = 0.01;

      pos_ = predicted_pos + kAlphaPos * residual;
      if (dt > 1e-4) vel_ += (kBetaPos / dt) * residual;
      yaw_ = tools::limit_rad(predicted_yaw + kAlphaYaw * yaw_residual);
      if (dt > 1e-4) yaw_vel_ += (kBetaYaw / dt) * yaw_residual;

      // 手持板速度有限，限制状态防止坏 PnP 拉飞。
      vel_ = vel_.cwiseMax(Eigen::Vector3d(-5.0, -5.0, -5.0))
               .cwiseMin(Eigen::Vector3d(5.0, 5.0, 5.0));
      yaw_vel_ = std::clamp(yaw_vel_, -20.0, 20.0);

      last_update_time_ = t;
      miss_count_ = 0;
    }

    last_armor_ = observed;
    has_observation_ = true;
    last_observation_time_ = t;
    state_ = "tracking";
    return {make_target(*last_armor_, t)};
  }

private:
  auto_aim::Target make_target(const auto_aim::Armor & armor, Time t) const
  {
    auto filtered = armor;
    filtered.xyz_in_world = pos_;
    filtered.ypr_in_world[0] = yaw_;
    filtered.ypd_in_world = tools::xyz2ypd(filtered.xyz_in_world);

    // 仅用于构造“单板” Target：armor_num=1，Planner 看到的就是这一块板。
    // 这里不调用 Target::update()，因此不会产生多板模型匹配或切板。
    Eigen::VectorXd P0_dig(11);
    P0_dig << 1, 64, 1, 64, 1, 64, 0.4, 100, 0.01, 0.01, 0.01;
    auto_aim::Target target(filtered, t, 0.2, 1, P0_dig);
    target.isinit = true;
    target.jumped = false;
    target.last_id = 0;
    target.priority = armor.priority;
    return target;
  }

  void reset()
  {
    locked_ = false;
    has_observation_ = false;
    last_observation_time_ = Time{};
    last_update_time_ = Time{};
    pos_.setZero();
    vel_.setZero();
    yaw_ = 0.0;
    yaw_vel_ = 0.0;
    miss_count_ = 0;
    state_ = "lost";
  }

  auto_aim::Solver & solver_;
  auto_aim::Color enemy_color_{auto_aim::Color::blue};
  int max_temp_lost_count_{15};

  bool locked_{false};
  bool has_observation_{false};
  int miss_count_{0};
  std::string state_{"lost"};

  Time last_observation_time_{};
  Time last_update_time_{};

  auto_aim::ArmorName name_{auto_aim::ArmorName::one};
  auto_aim::ArmorType armor_type_{auto_aim::ArmorType::small};
  std::optional<auto_aim::Armor> last_armor_;

  Eigen::Vector3d pos_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d vel_{Eigen::Vector3d::Zero()};
  double yaw_{0.0};
  double yaw_vel_{0.0};
};

}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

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

  io::GimbalBridgeClient gimbal(ul_config_path);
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
  SinglePlateTracker tracker(config_path, solver);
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
    std::array<uint64_t, 14> ul_fire_reject_reason_count{};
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
        auto plan = planner.plan(target, speed_snapshot.mps, gs.yaw, gs.yaw_vel, gs.pitch);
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
          gimbal.send(false, false, 0, 0, 0, 0, false, packet.frame_id);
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
                        static_cast<float>(decision.pitch), false, packet.frame_id);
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
            gimbal.send(
              true, fire.vision_wants_fire, static_cast<float>(decision.yaw),
              static_cast<float>(decision.yaw_velocity),
              static_cast<float>(decision.yaw_acceleration), static_cast<float>(decision.pitch),
              false, packet.frame_id);
          } else {
            // 现有无效控制 / IDLE 通道：不下发异常角度、速度或加速度。
            gimbal.send(false, false, 0, 0, 0, 0, false, packet.frame_id);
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
  auto last_debug_time = std::chrono::steady_clock::now();
  double debug_fps = 0.0;

  while (!exiter.exit()) {
    mode = gimbal.mode();
    if (mode.load() != io::GimbalMode::AUTO_AIM) hud.armor_count.store(0);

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
    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      auto armors = yolo.detect(img);
#ifdef SP_VISION_UL_ROS2
      diag["detect_done_ns"]=pd::ns();
      for(const auto& a:armors)diag["detections"].push_back(pd::det(a));
#endif
      auto targets = tracker.track(armors, t);
#ifdef SP_VISION_UL_ROS2
      diag["track_done_ns"]=pd::ns();
      diag["state"]=tracker.state();
      if(!targets.empty())diag["track_x"]=pd::vec(targets.front().ekf_x());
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
      packet.has_observation = tracker.has_observation();
      packet.last_observation_time = tracker.last_observation_time();
      packet.frame_time = t;
      packet.frame_id = frame_id;
      target_queue.push(packet);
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

#ifndef SP_VISION_UL_ROS2
      recorder.record(img, q, t);
#endif

      cv::Mat display = img;
      if (display.cols > 1400) cv::resize(display, display, {}, 0.5, 0.5);
      cv::imshow("lock_plate_test", display);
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
  gimbal.send(false, false, 0, 0, 0, 0);

  return 0;
}
