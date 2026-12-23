// =============================================================================
// UL 自瞄完整链路离线集成测试
//
// 真实视频 -> YOLO -> Solver -> Tracker -> Planner(MPC) -> GimbalBridgeClient
//   -> /ul/gimbal/command -> ul_bcp_bridge -> BCP 0x22 -> 虚拟 H723
//   -> BCP 0x23 -> /ul/gimbal/feedback -> 本测试
//
// 三条硬性约束：
//   1. 必须是真实算法输出。MPC 的 yaw/pitch 全部来自 auto_aim::Planner，
//      禁止用预设角度冒充。
//   2. 两种姿态严格分离，不混用：
//        - demo.txt 的四元数  = 录制视频时的云台姿态，只喂给 Solver 解算
//        - 虚拟 H723 的 0x23  = 当前仿真云台状态，只喂给 Planner 的起点
//                                和安全门控，绝不当作录像时的真实姿态
//   3. 全程禁火。即使 planner 算出 fire=true，也只记录、不转发。
//
// 本程序不声明"视觉闭环"或"命中率"结论，只验证链路是否真实往返。
// =============================================================================

#include <fmt/core.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "rclcpp/rclcpp.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "ul_bcp_msgs/msg/gimbal_feedback.hpp"

#include "io/gimbal/gimbal_bridge_client.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/planner/ul_fire_control.hpp"
#include "tasks/auto_aim/planner/ul_output_safety.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

#include "diag/ul_stage1_diag.hpp"

namespace
{

using Clock = std::chrono::steady_clock;

/// 独立于 GimbalBridgeClient 的原始 0x23 计数。
/// GimbalBridgeClient 内部会丢弃非法/跳变反馈，这里统计的是"到达本机的原始帧"，
/// 两者相减即可得到被安全门过滤掉的帧数。
class RawFeedbackMonitor
{
public:
  RawFeedbackMonitor()
  {
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);

    rclcpp::NodeOptions node_options;
    node_options.context(context_);
    node_ = std::make_shared<rclcpp::Node>("ul_offline_raw_feedback", node_options);

    subscription_ = node_->create_subscription<ul_bcp_msgs::msg::GimbalFeedback>(
      "/ul/gimbal/feedback", rclcpp::QoS(50),
      [this](ul_bcp_msgs::msg::GimbalFeedback::ConstSharedPtr message) {
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (count_ == 0) first_time_ = now;
        last_time_ = now;
        ++count_;
        last_yaw_ = message->yaw;
        last_pitch_ = message->pitch;
        last_mode_ = message->gimbal_mode;
        last_online_ = message->online;
        if (!std::isfinite(message->yaw) || !std::isfinite(message->pitch)) ++non_finite_;
        if (message->online) ++online_true_;
        yaw_min_ = std::min(yaw_min_, message->yaw);
        yaw_max_ = std::max(yaw_max_, message->yaw);
      });

    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
    thread_ = std::thread([this]() { executor_->spin(); });
  }

  ~RawFeedbackMonitor()
  {
    executor_->cancel();
    if (thread_.joinable()) thread_.join();
    executor_->remove_node(node_);
    node_.reset();
    executor_.reset();
    if (context_ && context_->is_valid()) context_->shutdown("RawFeedbackMonitor destroyed");
    context_.reset();
  }

  RawFeedbackMonitor(const RawFeedbackMonitor &) = delete;
  RawFeedbackMonitor & operator=(const RawFeedbackMonitor &) = delete;

  struct Snapshot
  {
    std::uint64_t count{0};
    std::uint64_t non_finite{0};
    std::uint64_t online_true{0};
    std::uint64_t mode_last{0};
    double yaw_last{0.0};
    double pitch_last{0.0};
    bool online_last{false};
    double yaw_min{1e18};
    double yaw_max{-1e18};
    double rate_hz{0.0};
  };

  Snapshot snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Snapshot s;
    s.count = count_;
    s.non_finite = non_finite_;
    s.online_true = online_true_;
    s.mode_last = last_mode_;
    s.yaw_last = last_yaw_;
    s.pitch_last = last_pitch_;
    s.online_last = last_online_;
    s.yaw_min = (count_ > 0) ? yaw_min_ : 0.0;
    s.yaw_max = (count_ > 0) ? yaw_max_ : 0.0;
    if (count_ > 1) {
      const double span =
        std::chrono::duration<double>(last_time_ - first_time_).count();
      if (span > 1e-6) s.rate_hz = static_cast<double>(count_ - 1) / span;
    }
    return s;
  }

private:
  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<ul_bcp_msgs::msg::GimbalFeedback>::SharedPtr subscription_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;

  mutable std::mutex mutex_;
  Clock::time_point first_time_{};
  Clock::time_point last_time_{};
  std::uint64_t count_{0};
  std::uint64_t non_finite_{0};
  std::uint64_t online_true_{0};
  std::uint8_t last_mode_{0};
  double last_yaw_{0.0};
  double last_pitch_{0.0};
  bool last_online_{false};
  double yaw_min_{1e18};
  double yaw_max_{-1e18};
};

/// Bridge 自身的真实诊断计数（/ul/bcp/diagnostics，1 Hz 发布）。
///
/// 用途：按原因分类统计 Bridge 对 0x22 指令的拒绝，直接读上游真实计数器，
/// 而不是去数可能被 RCLCPP_WARN_THROTTLE 限流的日志行。
class BridgeDiagnosticsMonitor
{
public:
  struct Snapshot
  {
    std::uint64_t samples{0};
    std::uint64_t vision_command_rejections{0};
    std::uint64_t vision_stale_rejections{0};
    std::uint64_t fire_requests_forwarded{0};
    std::uint64_t fire_requests_rejected{0};
    std::uint64_t rx_gimbal_frames{0};
    std::uint64_t gimbal_feedback_anomalies{0};
    std::uint64_t fire_gate_reason{0};
    std::uint64_t reject_by_reason[8]{};
    // UL 火控逐层计数（第 十 节）
    std::uint64_t vision_fire_requests_received{0};
    std::uint64_t vision_fire_blocked_by_can_fire{0};
    std::uint64_t vision_fire_blocked_by_stale_status{0};
    std::uint64_t vision_fire_blocked_by_invalid_command{0};
    std::uint64_t vision_fire_blocked_at_write{0};
    std::uint64_t wire_fire_requests{0};
    std::uint64_t can_fire_received{0};
    std::uint64_t can_fire_fresh{0};
    std::uint64_t mcu_can_fire{0};
    std::uint64_t auto_fire_enabled{0};
    std::string level;
    std::string message;
  };

  BridgeDiagnosticsMonitor()
  {
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);

    rclcpp::NodeOptions node_options;
    node_options.context(context_);
    node_ = std::make_shared<rclcpp::Node>("ul_offline_bridge_diagnostics", node_options);

    subscription_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/ul/bcp/diagnostics", rclcpp::QoS(10),
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++samples_;
        for (const auto & status : message->status) {
          level_ = static_cast<int>(status.level) == 0 ? "OK"
                   : static_cast<int>(status.level) == 1 ? "WARN"
                                                         : "ERROR";
          message_ = status.message;
          for (const auto & item : status.values) {
            const auto value = to_u64(item.value);
            if (item.key == "vision_command_rejections") vision_command_rejections_ = value;
            else if (item.key == "vision_stale_rejections") vision_stale_rejections_ = value;
            else if (item.key == "fire_requests_forwarded") fire_requests_forwarded_ = value;
            else if (item.key == "fire_requests_rejected") fire_requests_rejected_ = value;
            else if (item.key == "rx_gimbal_frames") rx_gimbal_frames_ = value;
            else if (item.key == "gimbal_feedback_anomalies") gimbal_feedback_anomalies_ = value;
            else if (item.key == "fire_gate_reason") fire_gate_reason_ = value;
            else if (item.key == "vision_reject_non_finite") reject_by_reason_[2] = value;
            else if (item.key == "vision_reject_invalid_mode") reject_by_reason_[3] = value;
            else if (item.key == "vision_reject_pitch_out_of_range") reject_by_reason_[4] = value;
            else if (item.key == "vision_reject_yaw_velocity_out_of_range")
              reject_by_reason_[5] = value;
            else if (item.key == "vision_reject_yaw_acceleration_out_of_range")
              reject_by_reason_[6] = value;
            else if (item.key == "vision_reject_yaw_discontinuity") reject_by_reason_[7] = value;
            else if (item.key == "vision_fire_requests_received") vision_fire_received_ = value;
            else if (item.key == "vision_fire_requests_blocked_by_can_fire") fire_blocked_can_fire_ = value;
            else if (item.key == "vision_fire_requests_blocked_by_stale_status")
              fire_blocked_stale_ = value;
            else if (item.key == "vision_fire_requests_blocked_by_invalid_command")
              fire_blocked_invalid_cmd_ = value;
            else if (item.key == "vision_fire_requests_blocked_at_write") fire_blocked_at_write_ = value;
            else if (item.key == "wire_fire_requests") wire_fire_requests_ = value;
            else if (item.key == "can_fire_received") can_fire_received_ = value;
            else if (item.key == "can_fire_fresh") can_fire_fresh_ = value;
            else if (item.key == "mcu_can_fire") mcu_can_fire_ = value;
            else if (item.key == "auto_fire_enabled") auto_fire_enabled_ = value;
          }
        }
      });

    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
    thread_ = std::thread([this]() { executor_->spin(); });
  }

  ~BridgeDiagnosticsMonitor()
  {
    executor_->cancel();
    if (thread_.joinable()) thread_.join();
    executor_->remove_node(node_);
    node_.reset();
    executor_.reset();
    if (context_ && context_->is_valid()) context_->shutdown("BridgeDiagnosticsMonitor destroyed");
    context_.reset();
  }

  BridgeDiagnosticsMonitor(const BridgeDiagnosticsMonitor &) = delete;
  BridgeDiagnosticsMonitor & operator=(const BridgeDiagnosticsMonitor &) = delete;

  Snapshot snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Snapshot s;
    s.samples = samples_;
    s.vision_command_rejections = vision_command_rejections_;
    s.vision_stale_rejections = vision_stale_rejections_;
    s.fire_requests_forwarded = fire_requests_forwarded_;
    s.fire_requests_rejected = fire_requests_rejected_;
    s.rx_gimbal_frames = rx_gimbal_frames_;
    s.gimbal_feedback_anomalies = gimbal_feedback_anomalies_;
    s.fire_gate_reason = fire_gate_reason_;
    for (std::size_t i = 0; i < 8; ++i) s.reject_by_reason[i] = reject_by_reason_[i];
    s.vision_fire_requests_received = vision_fire_received_;
    s.vision_fire_blocked_by_can_fire = fire_blocked_can_fire_;
    s.vision_fire_blocked_by_stale_status = fire_blocked_stale_;
    s.vision_fire_blocked_by_invalid_command = fire_blocked_invalid_cmd_;
    s.vision_fire_blocked_at_write = fire_blocked_at_write_;
    s.wire_fire_requests = wire_fire_requests_;
    s.can_fire_received = can_fire_received_;
    s.can_fire_fresh = can_fire_fresh_;
    s.mcu_can_fire = mcu_can_fire_;
    s.auto_fire_enabled = auto_fire_enabled_;
    s.level = level_;
    s.message = message_;
    return s;
  }

private:
  static std::uint64_t to_u64(const std::string & text)
  {
    try {
      return static_cast<std::uint64_t>(std::stoull(text));
    } catch (...) {
      return 0;
    }
  }

  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr subscription_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread thread_;

  mutable std::mutex mutex_;
  std::uint64_t samples_{0};
  std::uint64_t vision_command_rejections_{0};
  std::uint64_t vision_stale_rejections_{0};
  std::uint64_t fire_requests_forwarded_{0};
  std::uint64_t fire_requests_rejected_{0};
  std::uint64_t rx_gimbal_frames_{0};
  std::uint64_t gimbal_feedback_anomalies_{0};
  std::uint64_t fire_gate_reason_{0};
  std::uint64_t reject_by_reason_[8]{};
  std::uint64_t vision_fire_received_{0};
  std::uint64_t fire_blocked_can_fire_{0};
  std::uint64_t fire_blocked_stale_{0};
  std::uint64_t fire_blocked_invalid_cmd_{0};
  std::uint64_t fire_blocked_at_write_{0};
  std::uint64_t wire_fire_requests_{0};
  std::uint64_t can_fire_received_{0};
  std::uint64_t can_fire_fresh_{0};
  std::uint64_t mcu_can_fire_{0};
  std::uint64_t auto_fire_enabled_{0};
  std::string level_;
  std::string message_;
};

/// 一帧的完整记录，既用于统计也用于可选 CSV 落盘。
struct FrameRecord
{
  int frame_index{0};
  double recorded_t{0.0};        // demo.txt 中的原始录制时间戳
  double recorded_q_w{0.0};      // demo.txt 四元数（录像时真实姿态）
  double recorded_q_x{0.0};
  double recorded_q_y{0.0};
  double recorded_q_z{0.0};
  double wall_t{0.0};            // 相对测试起点的真实耗时
  std::size_t armor_count{0};
  bool has_target{false};
  bool plan_control{false};
  bool mpc_ok{false};
  int64_t mpc_solve_us{0};
  double fb_yaw{0.0};            // 虚拟 H723 反馈（仿真云台当前状态）
  double fb_pitch{0.0};
  double cmd_yaw{0.0};           // MPC 输出（弧度）
  double cmd_yaw_vel{0.0};
  double cmd_yaw_acc{0.0};
  double cmd_pitch{0.0};
  double target_yaw{0.0};
  double target_pitch{0.0};
  bool plan_fire{false};
  bool fire_suppressed{false};
  bool command_sent{false};

  // ── 新增：MPC 求解 / 分支诊断（用于定位上一轮 38.45 rad/s 与 90 次未收敛）──
  bool solver_invoked{false};   // 本帧是否真的调用了求解器
  bool yaw_ok{false};           // 本帧 Yaw 轴收敛
  bool pitch_ok{false};         // 本帧 Pitch 轴收敛
  int yaw_status{0};            // 求解器退出码
  int pitch_status{0};
  int yaw_iter{0};
  int pitch_iter{0};
  double yaw_primal{0.0};       // 原始残差
  double pitch_primal{0.0};
  double ref_yaw_vel{0.0};      // 参考轨迹 Yaw 速度
  double mpc_yaw_vel{0.0};      // 求解器原始 Yaw 速度（仅收敛时有效）
  bool over_720{false};         // 候选 |yaw_vel| 是否超过 Bridge 上限

  // ── 新增：UL 安全门 ──
  bool safety_allow_control{false};
  bool safety_allow_fire{false};
  bool safety_degraded{false};
  bool safety_continuity_checked{false};
  int safety_reason{0};
  std::string safety_reason_name{"none"};

  // ── 新增：安全门是否改动了数值（必须恒为 false）──
  double sent_yaw{0.0};
  double sent_yaw_vel{0.0};
  double sent_yaw_acc{0.0};
  double sent_pitch{0.0};
  bool value_preserved{false};

  // ── 新增：UL 火控逐层判定（视觉侧，只读诊断 + 可选的虚拟开火转发）──
  bool target_observed{false};
  double target_observation_age_s{0.0};
  bool target_fresh{false};
  bool ballistic_valid{false};
  bool bullet_speed_trusted{false};
  int bullet_speed_source{0};
  bool gate_mpc_tracking_ok{false};
  bool gate_plan_shoot_ok{false};
  bool gate_gimbal_yaw_ok{false};
  bool gate_gimbal_pitch_ok{false};
  double mpc_tracking_error{0.0};
  double gimbal_yaw_error{0.0};
  double gimbal_pitch_error{0.0};
  bool vision_wants_fire{false};
  bool client_fire_request{false};
  int fire_reject_reason{0};
  std::string fire_reject_reason_name{"none"};
};

struct RangeStats
{
  double min{1e18};
  double max{-1e18};
  double sum{0.0};
  double abs_max{0.0};
  std::size_t n{0};

  void add(double v)
  {
    min = std::min(min, v);
    max = std::max(max, v);
    sum += v;
    abs_max = std::max(abs_max, std::abs(v));
    ++n;
  }

  double mean() const { return n > 0 ? sum / static_cast<double>(n) : 0.0; }
  double span() const { return n > 0 ? max - min : 0.0; }
};

const char * kKeys =
  "{help h usage ? |                   | 输出命令行参数说明                 }"
  "{config-path c  | configs/demo.yaml | 视觉/规划 yaml配置路径             }"
  "{ul-config u    | configs/ul_bridge_client.yaml | UL ROS2 通信配置路径    }"
  "{start-index s  | 0                 | 视频起始帧下标                     }"
  "{end-index e    | 0                 | 视频结束帧下标（0=到末尾）         }"
  "{max-frames n   | 0                 | 最多处理帧数（0=不限）             }"
  "{playback-rate r | 1.0              | 视频播放倍速（1.0=实时）           }"
  "{wait-link w    | 8.0               | 启动时等待 0x23 反馈的最长秒数     }"
  "{csv o          |                   | 逐帧记录写入该 CSV 路径            }"
  "{report-json j  |                   | 机器可读报告写入该 JSON 路径       }"
  "{mode m         | legacy            | legacy=原样实时回放 / segmented=分段逻辑时间回放 }"
  "{gap-threshold g | 0.2              | 分段阈值（s）：recorded_t 间隔超过即切段 }"
  "{diag-dir d     |                   | Stage-1 诊断输出目录（空=关闭）    }"
  "{diag-windows   | 35-65,75-100,218-228,531-560 | 逐帧轨迹/选板/快照窗口（全局帧号） }"
  "{diag-trajectory | 1                | 1=输出 100 点参考轨迹与选板采样    }"
  "{diag-snapshot  | 0                 | 1=输出求解前快照（x0/Xref/warm start） }"
  "{diag-extra-frames | 153,513        | 额外输出轨迹的断档边界帧          }"
  "{fire-eval      | 1                 | 1=每帧执行 UL 火控判定并记录（默认仅记录） }"
  "{forward-fire   | 0                 | 1=允许把视觉开火请求转发给 Bridge（仅限隔离虚拟 H723） }"
  "{@input-path    | assets/demo/demo  | avi和txt文件的路径（不带扩展名）   }";

/// 角度误差必须按 ±π 归一化，否则反馈跨过 ±π 时会出现虚假的巨大误差。
double wrap_error(double fb, double cmd)
{
  return tools::limit_rad(fb - cmd);
}

/// 采样一段窗口内的跟随误差均值，用来判断"反馈是否真的跟着指令走"。
double mean_abs_error(
  const std::vector<FrameRecord> & records, std::size_t tail_count, bool yaw)
{
  if (records.empty()) return 0.0;
  const std::size_t begin = records.size() > tail_count ? records.size() - tail_count : 0;
  double sum = 0.0;
  std::size_t n = 0;
  for (std::size_t i = begin; i < records.size(); ++i) {
    if (!records[i].command_sent) continue;
    const double fb = yaw ? records[i].fb_yaw : records[i].fb_pitch;
    const double cmd = yaw ? records[i].cmd_yaw : records[i].cmd_pitch;
    sum += std::abs(yaw ? wrap_error(fb, cmd) : (fb - cmd));
    ++n;
  }
  return n > 0 ? sum / static_cast<double>(n) : 0.0;
}

/// 全程曾达到过的最小跟随误差：用来证明仿真云台确实追过指令。
double min_abs_error(const std::vector<FrameRecord> & records, bool yaw)
{
  double best = 1e18;
  std::size_t n = 0;
  for (const auto & r : records) {
    if (!r.command_sent) continue;
    const double fb = yaw ? r.fb_yaw : r.fb_pitch;
    const double cmd = yaw ? r.cmd_yaw : r.cmd_pitch;
    best = std::min(best, std::abs(yaw ? wrap_error(fb, cmd) : (fb - cmd)));
    ++n;
  }
  return n > 0 ? best : 0.0;
}

}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, kKeys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto input_path = cli.get<std::string>(0);
  const auto config_path = cli.get<std::string>("config-path");
  const auto ul_config_path = cli.get<std::string>("ul-config");
  const int start_index = std::max(0, cli.get<int>("start-index"));
  const int end_index = cli.get<int>("end-index");
  const int max_frames = std::max(0, cli.get<int>("max-frames"));
  const double requested_rate = cli.get<double>("playback-rate");
  const double playback_rate = requested_rate > 0.0 ? requested_rate : 1.0;
  const double wait_link_s = std::max(0.0, cli.get<double>("wait-link"));
  const auto csv_path = cli.get<std::string>("csv");
  const auto report_json_path = cli.get<std::string>("report-json");

  // ── Stage-1 诊断 / 分段回放参数（默认关闭，生产行为不变）──
  const auto mode = cli.get<std::string>("mode");
  const bool use_segmented = (mode == "segmented");
  if (!use_segmented && mode != "legacy") {
    fmt::print(stderr, "[FATAL] 未知 --mode '{}'（只能是 legacy 或 segmented）\n", mode);
    return 2;
  }
  double gap_threshold = cli.get<double>("gap-threshold");
  if (!(gap_threshold > 0.0) || !std::isfinite(gap_threshold)) gap_threshold = 0.2;
  const auto diag_dir = cli.get<std::string>("diag-dir");
  const bool diag_enabled = !diag_dir.empty();
  const auto diag_windows = ul_stage1::parse_windows(cli.get<std::string>("diag-windows"));
  const bool diag_trajectory = cli.get<int>("diag-trajectory") != 0;
  const bool diag_snapshot = cli.get<int>("diag-snapshot") != 0;
  const auto diag_extra_frames =
    ul_stage1::parse_windows(cli.get<std::string>("diag-extra-frames"));

  // 算法自身的 debug 日志非常密集，测试报告走自己的输出通道。
  tools::logger()->set_level(spdlog::level::warn);

  const auto video_path = fmt::format("{}.avi", input_path);
  const auto text_path = fmt::format("{}.txt", input_path);

  cv::VideoCapture video(video_path);
  if (!video.isOpened()) {
    fmt::print(stderr, "[FATAL] 无法打开视频: {}\n", video_path);
    return 2;
  }
  std::ifstream text(text_path);
  if (!text.is_open()) {
    fmt::print(stderr, "[FATAL] 无法打开姿态文件: {}\n", text_path);
    return 2;
  }

  double video_fps = video.get(cv::CAP_PROP_FPS);
  if (!std::isfinite(video_fps) || video_fps < 1.0 || video_fps > 240.0) video_fps = 30.0;

  fmt::print("==============================================================\n");
  fmt::print("UL 自瞄完整链路离线集成测试\n");
  fmt::print("==============================================================\n");
  fmt::print("  视频      : {}\n", video_path);
  fmt::print("  姿态      : {}（录制时云台姿态，仅用于 Solver）\n", text_path);
  fmt::print("  视觉配置  : {}\n", config_path);
  fmt::print("  UL 配置   : {}\n", ul_config_path);
  fmt::print("  视频帧率  : {:.2f} fps，播放倍速 {:.2f}\n", video_fps, playback_rate);
  fmt::print("  帧范围    : start={} end={} max={}\n", start_index, end_index, max_frames);
  fmt::print(
    "  逐帧 CSV  : {}\n", csv_path.empty() ? std::string("(未启用)") : csv_path);
  fmt::print(
    "  JSON 报告 : {}\n",
    report_json_path.empty() ? std::string("(未启用)") : report_json_path);
  fmt::print("  禁火      : planner 的 fire 只记录，恒不转发\n\n");

  /// ── 算法模块（真实实现，非桩）──
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  // Tracker 用 optional 承载：分段回放时每个片段独立重建（不跨断档沿用跟踪状态）
  std::optional<auto_aim::Tracker> tracker;
  tracker.emplace(config_path, solver);
  auto_aim::Planner planner(config_path);
  // 只读诊断：不改变任何控制量，只在 plan() 内填写 diag_
  planner.set_diagnostics(diag_enabled);

  const bool is_mpc =
    planner.trajectory_planner_type() == auto_aim::TrajectoryPlannerType::MPC;
  fmt::print("[Planner] trajectory_type = {}\n", is_mpc ? "mpc" : "quintic");
  if (!is_mpc) {
    fmt::print(stderr, "[FATAL] 本测试要求 planner.trajectory_type == \"mpc\"\n");
    return 3;
  }

  /// ── 通信层（正式接口，不绕过 bridge）──
  io::GimbalBridgeClient gimbal(ul_config_path);
  RawFeedbackMonitor monitor;
  BridgeDiagnosticsMonitor bridge_diag;

  /// ── UL 最小安全输出检查（与 standard_mpc_ul 共用同一份实现）──
  auto_aim::ul::SafetyLimits safety_limits;
  try {
    safety_limits = auto_aim::ul::SafetyLimits::from_yaml(ul_config_path);
  } catch (const std::exception & e) {
    fmt::print(stderr, "[FATAL] 无法从 {} 读取安全限值: {}\n", ul_config_path, e.what());
    return 3;
  }
  auto_aim::ul::SafetyState safety_state;
  int fire_gate_allowed = 0;

  /// ── UL 火控配置（与 standard_mpc_ul 共用同一份 UL 专用 yaml）──
  auto_aim::ul::FireControlConfig fire_config;
  try {
    fire_config = auto_aim::ul::FireControlConfig::from_yaml(ul_config_path);
  } catch (const std::exception & e) {
    fmt::print(stderr, "[FATAL] 无法从 {} 读取火控配置: {}\\n", ul_config_path, e.what());
    return 3;
  }
  // 与主程序一致：把 UL 的云台到位容差下发给 Planner（同时启用 Pitch 门控）
  planner.set_fire_tolerances(fire_config.fire_yaw_error_rad, fire_config.fire_pitch_error_rad);
  const bool fire_eval_enabled = cli.get<int>("fire-eval") != 0;
  const bool forward_fire = cli.get<int>("forward-fire") != 0;
  fmt::print(
    "[火控] launcher_installed={} target_stale={:.0f}ms require_trusted_speed={} "
    "yaw_tol={:.2f}deg pitch_tol={:.2f}deg | fire_eval={} forward_fire={}\\n",
    fire_config.launcher_installed ? "true" : "false", fire_config.target_stale_s * 1000.0,
    fire_config.require_bullet_speed_trusted ? "true" : "false",
    fire_config.fire_yaw_error_rad * 57.3, fire_config.fire_pitch_error_rad * 57.3,
    fire_eval_enabled ? 1 : 0, forward_fire ? 1 : 0);
  if (forward_fire) {
    fmt::print(
      stderr,
      "[WARN] forward-fire=1：视觉开火请求将被转发。只允许在隔离虚拟 H723 环境使用，"
      "真实发射机构禁止连接。\\n");
  }
  fmt::print(
    "[Safety] 限值全部来自 {}：|yaw_vel|<={:.4f} rad/s |yaw_acc|<={:.1f} rad/s^2 "
    "|pitch|<={:.4f} rad jump_margin={:.4f} rad gap={:.3f} s\n",
    ul_config_path, safety_limits.max_abs_yaw_velocity_rad_s,
    safety_limits.max_abs_yaw_acceleration_rad_s2, safety_limits.max_abs_pitch_rad,
    safety_limits.max_yaw_jump_margin_rad, safety_limits.continuity_check_max_gap_s);

  fmt::print("\n[等待] 0x23 反馈上线（最长 {:.1f} s）...\n", wait_link_s);
  const auto wait_begin = Clock::now();
  bool link_online = false;
  while (std::chrono::duration<double>(Clock::now() - wait_begin).count() < wait_link_s) {
    if (monitor.snapshot().count > 0 && gimbal.is_gimbal_alive()) {
      link_online = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!link_online) {
    const double waited = std::chrono::duration<double>(Clock::now() - wait_begin).count();
    fmt::print(
      stderr,
      "[FATAL] {:.1f} s 内未收到有效 0x23 反馈。请先启动虚拟 H723 与 ul_bcp_bridge。\n",
      waited);
    return 4;
  }
  {
    const auto s = monitor.snapshot();
    fmt::print(
      "[就绪] 反馈 {} 帧 / {:.1f} Hz，online={} mode={} yaw={:.4f} rad pitch={:.4f} rad\n\n",
      s.count, s.rate_hz, s.online_last ? "true" : "false",
      static_cast<unsigned>(s.mode_last), s.yaw_last, s.pitch_last);
  }

  /// ── 视频/姿态对齐（先把整份姿态文件读进来，用于分段与逻辑时间）──
  std::vector<ul_stage1::PoseRow> poses;
  {
    ul_stage1::PoseRow row;
    while (text >> row.t >> row.qw >> row.qx >> row.qy >> row.qz) poses.push_back(row);
  }
  const auto time_index = ul_stage1::build_time_index(poses, gap_threshold);
  video.set(cv::CAP_PROP_POS_FRAMES, start_index);

  if (poses.empty()) {
    fmt::print(stderr, "[FATAL] 姿态文件没有可用行: {}\n", text_path);
    return 3;
  }
  {
    fmt::print("[时间轴] 姿态行数 {}，分段 {} 个，断档 {} 处（gap_threshold={:.3f} s）\n",
               poses.size(), time_index.segment_count, time_index.gap_count, gap_threshold);
    fmt::print("[时间轴] 段内标称 dt 中位数 {:.6f} s；模式 {}\n",
               time_index.nominal_dt, use_segmented ? "segmented（逻辑时间）" : "legacy（真实时间）");
    for (int s = 0; s < time_index.segment_count; ++s) {
      const auto first = time_index.segment_first_frame[static_cast<std::size_t>(s)];
      const auto last = (s + 1 < time_index.segment_count)
                          ? time_index.segment_first_frame[static_cast<std::size_t>(s + 1)] - 1
                          : static_cast<int>(poses.size()) - 1;
      fmt::print(
        "  段 {:2d}: 帧 [{:5d}, {:5d}]  recorded_t [{:.3f}, {:.3f}]  跨段Δt={:.3f} s\n", s,
        first, last, time_index.segment_first_recorded_t[static_cast<std::size_t>(s)],
        time_index.segment_last_recorded_t[static_cast<std::size_t>(s)],
        s > 0 ? time_index.frames[static_cast<std::size_t>(first)].dt_algo : 0.0);
    }
    fmt::print("\n");
  }

  /// ── Stage-1 诊断输出（默认关闭）──
  ul_stage1::CsvWriter frames_diag_csv;
  ul_stage1::CsvWriter traj_csv;
  ul_stage1::CsvWriter aim_csv;
  if (diag_enabled) {
    std::string mkdir_cmd = "mkdir -p " + diag_dir + "/snapshots";
    if (std::system(mkdir_cmd.c_str()) != 0) {
      fmt::print(stderr, "[WARN] 无法创建诊断目录 {}\n", diag_dir);
    }
    frames_diag_csv.open(
      diag_dir + "/frames_diag.csv",
      "frame,segment_id,frame_in_segment,algo_t,wall_t,recorded_t,raw_dt,dt_algo,segment_start,"
      "gap,armors,model_armors,has_target,planner_state,target_name,last_id,"
      "ekf_x,ekf_vx,ekf_y,ekf_vy,ekf_z,ekf_vz,ekf_yaw,ekf_vyaw,ekf_r,ekf_dr,ekf_dh,"
      "solver_invoked,"
      "yaw_rc,yaw_work_status,yaw_solved,yaw_iter,yaw_max_iter,yaw_pri_state,yaw_pri_input,"
      "yaw_dua_state,yaw_dua_input,yaw_pri_tol,yaw_dua_tol,yaw_rho,yaw_solve_us,"
      "yaw_pass_pri_state,yaw_pass_pri_input,yaw_pass_dua_state,yaw_pass_dua_input,"
      "yaw_fallback,yaw_cand_x,yaw_cand_xvel,yaw_cand_u,"
      "pitch_rc,pitch_work_status,pitch_solved,pitch_iter,pitch_max_iter,pitch_pri_state,"
      "pitch_pri_input,pitch_dua_state,pitch_dua_input,pitch_pri_tol,pitch_dua_tol,pitch_rho,"
      "pitch_pass_pri_state,pitch_pass_pri_input,pitch_pass_dua_state,pitch_pass_dua_input,"
      "pitch_fallback,pitch_cand_x,pitch_cand_xvel,pitch_cand_u,"
      "mpc_ok,"
      "cand_yaw,cand_yaw_vel,cand_yaw_acc,cand_pitch,cand_target_yaw,cand_target_pitch,"
      "gate_allow,gate_fire,gate_degraded,gate_continuity,gate_reason,gate_yaw_cont,gate_elapsed,"
      "sent_yaw,sent_yaw_vel,sent_yaw_acc,sent_pitch,command_sent,"
      "last_acc_yaw_cont,d_yaw_vs_last_accepted,dyaw_vel_vs_last_accepted,d_yaw_since_prev_frame,"
      "plan_fire,fire_suppressed,fb_yaw,fb_pitch,fb_yaw_vel,"
      "target_observed,target_obs_age_s,target_fresh,ballistic_valid,bullet_speed_trusted,"
      "bullet_speed_source,gate_mpc_tracking_ok,gate_plan_shoot_ok,gate_gimbal_yaw_ok,"
      "gate_gimbal_pitch_ok,mpc_tracking_error,gimbal_yaw_error,gimbal_pitch_error,"
      "vision_wants_fire,client_fire_request,fire_reject_reason");
    if (diag_trajectory) {
      traj_csv.open(
        diag_dir + "/trajectory.csv",
        "frame,segment_id,algo_t,col,step,t_rel,yaw_rel,yaw_vel,pitch,pitch_vel,armor_at_center");
      aim_csv.open(
        diag_dir + "/aim_samples.csv",
        "frame,segment_id,algo_t,step,t_rel,armor_index,x,y,z,angle,yaw,yaw_rel,pitch,"
        "is_center,is_left_neighbor,is_right_neighbor");
    }
    fmt::print("[诊断] 输出目录 {}（轨迹={} 快照={} 窗口={} 额外帧={}）\n\n", diag_dir,
               diag_trajectory ? 1 : 0, diag_snapshot ? 1 : 0, diag_windows.size(),
               diag_extra_frames.size());
  }

  std::vector<FrameRecord> records;
  records.reserve(1024);

  const auto test_begin = Clock::now();
  const auto frame_period = std::chrono::duration<double>(1.0 / (video_fps * playback_rate));

  // 统计量
  int frames_read = 0;
  int frames_with_armor = 0;
  int frames_with_target = 0;
  int plans_valid = 0;
  int plans_mpc_ok = 0;
  int commands_sent = 0;
  int fire_plans = 0;
  int fire_suppressed = 0;
  // UL 火控统计（视觉四态的前三态）
  int vision_wants_fire_frames = 0;
  int client_fire_requests = 0;
  int fire_forwarded_frames = 0;
  std::array<int, 14> fire_reject_reason_count{};
  int non_finite_outputs = 0;

  // ── 新增：MPC 收敛分类 / 分支统计 ──
  int solver_calls = 0;         // 真正调用了求解器的帧数
  int conv_both = 0;            // 双轴收敛
  int conv_yaw_only_fail = 0;   // 仅 Yaw 未收敛
  int conv_pitch_only_fail = 0; // 仅 Pitch 未收敛
  int conv_both_fail = 0;       // 两轴同时未收敛
  int yaw_fail_total = 0;
  int pitch_fail_total = 0;
  int yaw_fail_run = 0, yaw_fail_run_max = 0;
  int pitch_fail_run = 0, pitch_fail_run_max = 0;
  int both_fail_run = 0, both_fail_run_max = 0;
  int over_720_frames = 0;      // 候选 |yaw_vel| 超 720deg/s 的帧
  int fallback_frames = 0;      // 任一轴走降级的帧

  // ── 新增：安全门统计 ──
  int safety_rejects = 0;
  int safety_allows = 0;
  int safety_reason_count[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  int value_changed_frames = 0;  // 安全门改动过的数值帧数（必须为 0）
  RangeStats allowed_yaw_vel;   // 实际获准下发的 yaw 速度
  RangeStats candidate_yaw_vel; // 全部候选（含被拒）yaw 速度

  const auto diag_begin = bridge_diag.snapshot();

  RangeStats yaw_cmd, yaw_vel_cmd, yaw_acc_cmd, pitch_cmd;
  RangeStats target_yaw_stats, target_pitch_stats;
  RangeStats mpc_solve_us_stats;

  cv::Mat img;
  int frame_count = start_index;
  auto logical_deadline = Clock::now();
  int segment_resets = 0;
  double last_accepted_yaw_cont = 0.0;
  double last_accepted_yaw_vel = 0.0;
  bool has_last_accepted_yaw = false;
  double prev_frame_cmd_yaw = 0.0;
  bool has_prev_frame_cmd = false;

  for (;; ++frame_count) {
    if (end_index > 0 && frame_count > end_index) break;
    if (max_frames > 0 && frames_read >= max_frames) break;
    if (frame_count < 0 || static_cast<std::size_t>(frame_count) >= poses.size()) break;

    const auto & pose_row = poses[static_cast<std::size_t>(frame_count)];
    const auto & tinfo = time_index.frames[static_cast<std::size_t>(frame_count)];

    auto frame_dt = frame_period;
    if (use_segmented) {
      // 分段诊断模式：只等待本帧的逻辑时间增量（跨段被 clamp 到 gap_threshold），
      // 绝不把录像断档变成几十秒的真实等待。
      double dt = (frames_read == 0) ? time_index.nominal_dt : tinfo.dt_algo;
      if (!(dt > 0.0) || dt > gap_threshold) dt = time_index.nominal_dt;
      if (!(dt > 0.0)) dt = 1.0 / video_fps;
      frame_dt = std::chrono::duration<double>(dt);
      logical_deadline += std::chrono::duration_cast<Clock::duration>(frame_dt);
      const auto now_wall = Clock::now();
      if (logical_deadline > now_wall) {
        std::this_thread::sleep_until(logical_deadline);
      } else {
        logical_deadline = now_wall;  // 落后时不追赶
      }
    } else {
      // 按视频帧率铺开时间轴，让 tracker/MPC 看到接近实机的帧间隔（原有行为）。
      const auto deadline = test_begin + std::chrono::duration_cast<Clock::duration>(
                                          frame_period * static_cast<double>(frames_read));
      const auto before = Clock::now();
      if (deadline > before) std::this_thread::sleep_until(deadline);
    }

    if (!video.read(img) || img.empty()) break;

    const double recorded_t = pose_row.t;
    const double qw = pose_row.qw, qx = pose_row.qx, qy = pose_row.qy, qz = pose_row.qz;
    ++frames_read;

    // 逻辑时间可注入：Tracker 与 Planner 使用同一个 stamp，避免两套时基
    const auto stamp = use_segmented
                         ? Clock::time_point(std::chrono::duration_cast<Clock::duration>(
                             std::chrono::duration<double>(tinfo.algo_t)))
                         : Clock::now();
    const double wall_t = std::chrono::duration<double>(Clock::now() - test_begin).count();

    // ── 分段：新片段独立初始化 Tracker / TinyMPC 工作区 / 安全门状态 ──
    if (use_segmented && tinfo.segment_start && frames_read > 1) {
      tracker.reset();
      tracker.emplace(config_path, solver);
      planner.reset_solver_state();
      safety_state.reset();
      has_last_accepted_yaw = false;
      has_prev_frame_cmd = false;
      last_accepted_yaw_vel = 0.0;
      ++segment_resets;
    }
    planner.set_debug_now(use_segmented ? std::optional<Clock::time_point>(stamp) : std::nullopt);

    FrameRecord record;
    record.frame_index = frame_count;
    record.recorded_t = recorded_t;
    record.recorded_q_w = qw;
    record.recorded_q_x = qx;
    record.recorded_q_y = qy;
    record.recorded_q_z = qz;
    record.wall_t = wall_t;

    /// ① Solver 使用录像时的真实云台姿态（来源：demo.txt）
    solver.set_R_gimbal2world({qw, qx, qy, qz});

    /// ② 真实 YOLO 检测
    auto armors = yolo.detect(img, frame_count);
    record.armor_count = armors.size();
    if (!armors.empty()) ++frames_with_armor;

    /// ③ 真实 Tracker
    auto targets = tracker->track(armors, stamp);
    record.has_target = !targets.empty();
    if (record.has_target) ++frames_with_target;

    /// ④ 虚拟 H723 反馈：仅代表"仿真云台当前状态"，不是录像姿态
    const auto gs = gimbal.state();
    record.fb_yaw = gs.yaw;
    record.fb_pitch = gs.pitch;

    /// ⑤ 真实 Planner / MPC
    std::optional<auto_aim::Target> target_opt;
    if (record.has_target) target_opt = targets.front();

    /// ⑤a 弹速快照：本帧规划与火控共用同一份（与 standard_mpc_ul 一致）
    const auto speed_snapshot = gimbal.bullet_speed_status();

    // 求解前快照只在诊断模式 + 指定窗口 + 本帧确实有目标时请求
    const bool frame_wanted = ul_stage1::in_windows(diag_windows, frame_count) ||
                              ul_stage1::in_windows(diag_extra_frames, frame_count);
    const bool snapshot_this_frame =
      diag_enabled && diag_snapshot && frame_wanted && target_opt.has_value();
    if (snapshot_this_frame) planner.mutable_diag().snapshot_requested = true;

    const auto plan =
      planner.plan(target_opt, speed_snapshot.mps, gs.yaw, gs.yaw_vel, gs.pitch);

    record.plan_control = plan.control;
    // ★ 关键修正：只有在“本帧真的调用了求解器”时才记录本帧 MPC 状态。
    //   无目标帧 / 弹道不可解帧 planner 根本不算，沿用 last_solve_ok() 等于
    //   把上一帧的收敛状态冒充成本帧结果（上一轮 478 vs 527 的差异正来源于此）。
    record.solver_invoked = plan.solver_invoked;
    record.yaw_ok = plan.mpc_yaw_ok;
    record.pitch_ok = plan.mpc_pitch_ok;
    record.mpc_ok = plan.solver_invoked && plan.mpc_yaw_ok && plan.mpc_pitch_ok;
    record.yaw_status = plan.mpc_yaw_status;
    record.pitch_status = plan.mpc_pitch_status;
    record.yaw_iter = plan.mpc_yaw_iter;
    record.pitch_iter = plan.mpc_pitch_iter;
    record.yaw_primal = plan.mpc_yaw_primal;
    record.pitch_primal = plan.mpc_pitch_primal;
    record.ref_yaw_vel = plan.ref_yaw_vel;
    record.mpc_yaw_vel = plan.mpc_yaw_vel;
    record.mpc_solve_us = plan.solver_invoked ? planner.last_solve_time_us() : 0;
    record.cmd_yaw = plan.yaw;
    record.cmd_yaw_vel = plan.yaw_vel;
    record.cmd_yaw_acc = plan.yaw_acc;
    record.cmd_pitch = plan.pitch;
    record.target_yaw = plan.target_yaw;
    record.target_pitch = plan.target_pitch;
    record.plan_fire = plan.fire;

    const bool finite = std::isfinite(plan.yaw) && std::isfinite(plan.yaw_vel) &&
                        std::isfinite(plan.yaw_acc) && std::isfinite(plan.pitch);
    if (!finite) ++non_finite_outputs;

    // ── 收敛分类（只在真正求解的帧上统计）──
    if (plan.solver_invoked) {
      ++solver_calls;
      const bool yaw_ok = plan.mpc_yaw_ok;
      const bool pitch_ok = plan.mpc_pitch_ok;
      if (yaw_ok && pitch_ok) ++conv_both;
      else if (!yaw_ok && pitch_ok) ++conv_yaw_only_fail;
      else if (yaw_ok && !pitch_ok) ++conv_pitch_only_fail;
      else ++conv_both_fail;

      if (!yaw_ok) {
        ++yaw_fail_total;
        ++yaw_fail_run;
        yaw_fail_run_max = std::max(yaw_fail_run_max, yaw_fail_run);
      } else {
        yaw_fail_run = 0;
      }
      if (!pitch_ok) {
        ++pitch_fail_total;
        ++pitch_fail_run;
        pitch_fail_run_max = std::max(pitch_fail_run_max, pitch_fail_run);
      } else {
        pitch_fail_run = 0;
      }
      if (!yaw_ok && !pitch_ok) {
        ++both_fail_run;
        both_fail_run_max = std::max(both_fail_run_max, both_fail_run);
      } else {
        both_fail_run = 0;
      }
      if (!yaw_ok || !pitch_ok) ++fallback_frames;
    } else {
      // 未进入求解器的帧不参与连续性统计
      yaw_fail_run = 0;
      pitch_fail_run = 0;
      both_fail_run = 0;
    }

    if (plan.control) {
      ++plans_valid;
      if (record.mpc_ok) ++plans_mpc_ok;
      if (plan.solver_invoked) {
        mpc_solve_us_stats.add(static_cast<double>(planner.last_solve_time_us()));
      }
    }
    if (plan.fire) ++fire_plans;

    // 候选速度是否越过 Bridge 的 720deg/s 上限（无论是否被拦）
    if (finite) {
      candidate_yaw_vel.add(plan.yaw_vel);
      if (std::abs(plan.yaw_vel) > safety_limits.max_abs_yaw_velocity_rad_s) {
        record.over_720 = true;
        ++over_720_frames;
      }
    }

    /// ⑥ UL 最小安全输出检查（与 standard_mpc_ul 调用同一份实现）
    auto_aim::ul::SafetyInput safety_input;
    safety_input.plan = &plan;
    safety_input.target_valid = record.has_target;
    safety_input.feedback_valid = gimbal.is_gimbal_alive();
    safety_input.anchor_yaw = gs.yaw;
    safety_input.now = stamp;
    const auto decision = auto_aim::ul::evaluate(safety_input, safety_limits, safety_state);

    record.safety_allow_control = decision.allow_control;
    record.safety_allow_fire = decision.allow_fire;
    record.safety_degraded = decision.degraded_tracking;
    record.safety_continuity_checked = decision.continuity_checked;
    record.safety_reason = static_cast<int>(decision.reason);
    record.safety_reason_name = auto_aim::ul::to_string(decision.reason);

    /// ⑥b UL 火控逐层判定（与 standard_mpc_ul 共用同一份实现）
    auto_aim::ul::FireControlDecision fire_decision;
    if (fire_eval_enabled) {
      const auto observation = tracker->observation_status(stamp, fire_config.target_stale_s);
      // 规划结束后复核弹速证据：过期 / 换源 / 变值 -> 本帧不允许用旧轨迹开火
      auto_aim::ul::BulletSpeedEvidence evidence_start;
      evidence_start.mps = speed_snapshot.mps;
      evidence_start.trusted = speed_snapshot.trusted;
      evidence_start.source =
        static_cast<auto_aim::ul::BulletSpeedSource>(speed_snapshot.source);
      evidence_start.measured_fresh = speed_snapshot.measured_fresh;
      const auto speed_end = gimbal.bullet_speed_status();
      auto_aim::ul::BulletSpeedEvidence evidence_end;
      evidence_end.mps = speed_end.mps;
      evidence_end.trusted = speed_end.trusted;
      evidence_end.source = static_cast<auto_aim::ul::BulletSpeedSource>(speed_end.source);
      evidence_end.measured_fresh = speed_end.measured_fresh;
      const bool speed_evidence_ok =
        auto_aim::ul::evidence_still_valid(evidence_start, evidence_end);

      auto_aim::ul::FireControlInput fire_input;
      fire_input.plan = &plan;
      fire_input.target_valid = record.has_target;
      fire_input.has_target_observation = observation.has_observation;
      fire_input.target_observation_age_s = observation.age_s;
      fire_input.feedback_valid = gimbal.is_gimbal_alive();
      fire_input.bullet_speed_trusted = evidence_start.trusted && speed_evidence_ok;
      fire_input.bullet_speed_source = evidence_start.source;
      fire_input.output_safety_allow_control = decision.allow_control;
      fire_input.output_safety_allow_fire = decision.allow_fire;
      fire_decision = auto_aim::ul::evaluate(fire_input, fire_config);

      record.target_observed = observation.has_observation;
      record.target_observation_age_s = observation.age_s;
      record.target_fresh = fire_decision.target_fresh;
      record.ballistic_valid = fire_decision.ballistic_valid;
      record.bullet_speed_trusted = fire_decision.bullet_speed_trusted;
      record.bullet_speed_source = static_cast<int>(fire_decision.bullet_speed_source);
      record.gate_mpc_tracking_ok = plan.gate_mpc_tracking_ok;
      record.gate_plan_shoot_ok = plan.gate_plan_shoot_ok;
      record.gate_gimbal_yaw_ok = plan.gate_gimbal_yaw_ok;
      record.gate_gimbal_pitch_ok = plan.gate_gimbal_pitch_ok;
      record.mpc_tracking_error = plan.mpc_tracking_error;
      record.gimbal_yaw_error = plan.gimbal_shoot_error;
      record.gimbal_pitch_error = plan.gimbal_pitch_error;
      record.vision_wants_fire = fire_decision.vision_wants_fire;
      record.client_fire_request = fire_decision.client_fire_request;
      record.fire_reject_reason = static_cast<int>(fire_decision.reason);
      record.fire_reject_reason_name = auto_aim::ul::to_string(fire_decision.reason);
    }

    const int reason_index = static_cast<int>(decision.reason);
    if (reason_index >= 0 && reason_index <= 8) ++safety_reason_count[reason_index];

    // 安全门之前的候选 vs 之后的发送判定，以及"与上一条获准控制"的角度变化
    const double d_yaw_vs_last_accepted =
      has_last_accepted_yaw ? tools::limit_rad(decision.yaw_continuous - last_accepted_yaw_cont)
                            : 0.0;
    const double d_yawvel_vs_last_accepted =
      has_last_accepted_yaw ? (decision.yaw_velocity - last_accepted_yaw_vel) : 0.0;
    const double d_yaw_vs_prev_frame =
      has_prev_frame_cmd ? tools::limit_rad(decision.yaw_continuous - prev_frame_cmd_yaw) : 0.0;

    /// ⑦ 下发：fire 恒为 false（禁火硬约束，测试程序不转发任何开火请求）
    if (decision.allow_control) {
      ++safety_allows;
      if (decision.allow_fire) ++fire_gate_allowed;
      // 数值来自 decision，等于 plan 的原值（安全门只放行不改值）
      record.sent_yaw = decision.yaw;
      record.sent_yaw_vel = decision.yaw_velocity;
      record.sent_yaw_acc = decision.yaw_acceleration;
      record.sent_pitch = decision.pitch;
      record.value_preserved = decision.yaw == plan.yaw &&
                               decision.yaw_velocity == plan.yaw_vel &&
                               decision.yaw_acceleration == plan.yaw_acc &&
                               decision.pitch == plan.pitch;
      if (!record.value_preserved) ++value_changed_frames;
      /// ⑦ 下发
      // 默认硬禁火：即使火控判定 vision_wants_fire=true，也写 false。
      // 只有显式 --forward-fire=1（隔离虚拟 H723 专项测试）才转发 client_fire_request。
      const bool send_fire = forward_fire && record.client_fire_request;
      if (record.client_fire_request) ++client_fire_requests;
      if (record.vision_wants_fire) ++vision_wants_fire_frames;
      if (record.fire_reject_reason >= 0 && record.fire_reject_reason < 14) {
        ++fire_reject_reason_count[static_cast<std::size_t>(record.fire_reject_reason)];
      }
      if (record.vision_wants_fire && !send_fire) {
        ++fire_suppressed;
        record.fire_suppressed = true;
      }
      if (send_fire) ++fire_forwarded_frames;
      gimbal.send(
        true, send_fire, static_cast<float>(decision.yaw),
        static_cast<float>(decision.yaw_velocity), static_cast<float>(decision.yaw_acceleration),
        static_cast<float>(decision.pitch));
      record.command_sent = true;
      ++commands_sent;

      allowed_yaw_vel.add(decision.yaw_velocity);
      yaw_cmd.add(decision.yaw);
      yaw_vel_cmd.add(decision.yaw_velocity);
      yaw_acc_cmd.add(decision.yaw_acceleration);
      pitch_cmd.add(decision.pitch);
      target_yaw_stats.add(plan.target_yaw);
      target_pitch_stats.add(plan.target_pitch);
    } else {
      // 拒绝 / 无目标：走既有无效控制通道，让下位机看到明确的停止意图。
      if (decision.reason != auto_aim::ul::RejectReason::kNoPlan) ++safety_rejects;
      gimbal.send(false, false, 0.0F, 0.0F, 0.0F, 0.0F);
    }

    // ── Stage-1 诊断落盘（默认关闭；只读，不影响任何控制量）──
    if (diag_enabled) {
      const auto & pd = planner.last_diag();

      double ekf[11] = {0.0};
      bool ekf_ok = false;
      int model_armors = 0;
      int target_name = -1;
      int target_last_id = -1;
      if (target_opt.has_value()) {
        const auto ex = target_opt->ekf_x();
        if (ex.size() >= 11) {
          for (int k = 0; k < 11; ++k) ekf[k] = ex[k];
          ekf_ok = true;
        }
        model_armors = static_cast<int>(target_opt->armor_xyza_list().size());
        target_name = static_cast<int>(target_opt->name);
        target_last_id = target_opt->last_id;
      }

      std::string line;
      auto add = [&line](const std::string & v) {
        if (!line.empty()) line += ',';
        line += v;
      };
      auto add_num = [&add](double v) { add(ul_stage1::num(v)); };
      auto add_int = [&add](long long v) { add(std::to_string(v)); };
      auto add_bool = [&add](bool v) { add(v ? "1" : "0"); };

      add_int(frame_count);
      add_int(tinfo.segment_id);
      add_int(tinfo.frame_in_segment);
      add_num(tinfo.algo_t);
      add_num(wall_t);
      add_num(recorded_t);
      add_num(tinfo.raw_dt);
      add_num(tinfo.dt_algo);
      add_bool(tinfo.segment_start);
      add_bool(tinfo.gap);
      add_int(static_cast<long long>(record.armor_count));
      add_int(model_armors);
      add_bool(record.has_target);
      add(tracker->state());
      add_int(target_name);
      add_int(target_last_id);
      for (int k = 0; k < 11; ++k) add_num(ekf_ok ? ekf[k] : std::nan(""));
      add_bool(plan.solver_invoked);

      auto write_axis = [&](const auto_aim::MpcAxisDiag & d) {
        add_int(d.return_code);
        add_int(d.work_status);
        add_int(d.solution_solved);
        add_int(d.iter);
        add_int(d.max_iter);
        add_num(d.pri_state);
        add_num(d.pri_input);
        add_num(d.dua_state);
        add_num(d.dua_input);
        add_num(d.abs_pri_tol);
        add_num(d.abs_dua_tol);
        add_num(d.rho);
        add_num(d.solve_us);
        add_bool(d.pass_pri_state);
        add_bool(d.pass_pri_input);
        add_bool(d.pass_dua_state);
        add_bool(d.pass_dua_input);
        add_bool(d.used_fallback);
        add_num(d.cand_x);
        add_num(d.cand_xvel);
        add_num(d.cand_u);
      };
      write_axis(pd.yaw);
      write_axis(pd.pitch);

      add_bool(record.mpc_ok);
      add_num(plan.yaw);
      add_num(plan.yaw_vel);
      add_num(plan.yaw_acc);
      add_num(plan.pitch);
      add_num(plan.target_yaw);
      add_num(plan.target_pitch);
      add_bool(decision.allow_control);
      add_bool(decision.allow_fire);
      add_bool(decision.degraded_tracking);
      add_bool(decision.continuity_checked);
      add_int(reason_index);
      add_num(decision.yaw_continuous);
      add_num(decision.elapsed_s);
      add_num(record.sent_yaw);
      add_num(record.sent_yaw_vel);
      add_num(record.sent_yaw_acc);
      add_num(record.sent_pitch);
      add_bool(record.command_sent);
      add_num(has_last_accepted_yaw ? last_accepted_yaw_cont : std::nan(""));
      add_num(d_yaw_vs_last_accepted);
      add_num(d_yawvel_vs_last_accepted);
      add_num(d_yaw_vs_prev_frame);
      add_bool(plan.fire);
      add_bool(record.fire_suppressed);
      add_num(gs.yaw);
      add_num(gs.pitch);
      add_num(gs.yaw_vel);
      // ── UL 火控逐层诊断 ──
      add_bool(record.target_observed);
      add_num(record.target_observation_age_s);
      add_bool(record.target_fresh);
      add_bool(record.ballistic_valid);
      add_bool(record.bullet_speed_trusted);
      add_int(record.bullet_speed_source);
      add_bool(record.gate_mpc_tracking_ok);
      add_bool(record.gate_plan_shoot_ok);
      add_bool(record.gate_gimbal_yaw_ok);
      add_bool(record.gate_gimbal_pitch_ok);
      add_num(record.mpc_tracking_error);
      add_num(record.gimbal_yaw_error);
      add_num(record.gimbal_pitch_error);
      add_bool(record.vision_wants_fire);
      add_bool(record.client_fire_request);
      add_int(record.fire_reject_reason);
      frames_diag_csv.write(line);

      // 参考轨迹 + 每步选板（仅重点窗口）
      if (diag_trajectory && frame_wanted && pd.trajectory_valid) {
        int center_armor = -1;
        for (const auto & sample : pd.aims) {
          if (sample.step == 0) center_armor = sample.armor_index;
        }
        for (int col = 0; col < auto_aim::HORIZON; ++col) {
          const int step = col - auto_aim::HALF_HORIZON;
          traj_csv.write(
            std::to_string(frame_count) + "," + std::to_string(tinfo.segment_id) + "," +
            ul_stage1::num(tinfo.algo_t) + "," + std::to_string(col) + "," +
            std::to_string(step) + "," + ul_stage1::num(step * auto_aim::DT) + "," +
            ul_stage1::num(pd.trajectory(0, col)) + "," + ul_stage1::num(pd.trajectory(1, col)) +
            "," + ul_stage1::num(pd.trajectory(2, col)) + "," +
            ul_stage1::num(pd.trajectory(3, col)) + "," + std::to_string(center_armor));
        }
        for (const auto & sample : pd.aims) {
          aim_csv.write(
            std::to_string(frame_count) + "," + std::to_string(tinfo.segment_id) + "," +
            ul_stage1::num(tinfo.algo_t) + "," + std::to_string(sample.step) + "," +
            ul_stage1::num(sample.t_rel) + "," + std::to_string(sample.armor_index) + "," +
            ul_stage1::num(sample.xyza(0)) + "," + ul_stage1::num(sample.xyza(1)) + "," +
            ul_stage1::num(sample.xyza(2)) + "," + ul_stage1::num(sample.xyza(3)) + "," +
            ul_stage1::num(sample.yaw) + "," + ul_stage1::num(sample.yaw_rel) + "," +
            ul_stage1::num(sample.pitch) + "," + (sample.step == 0 ? "1" : "0") + "," +
            (sample.step == -1 ? "1" : "0") + "," + (sample.step == 1 ? "1" : "0"));
        }
      }

      // 求解前快照（x0 / Xref / Uref / A B f / Q R / 边界 / warm start / cache）
      if (snapshot_this_frame && plan.solver_invoked) {
        char name[512];
        std::snprintf(name, sizeof(name), "%s/snapshots/f%06d_yaw.txt", diag_dir.c_str(),
                      frame_count);
        planner.dump_axis_snapshot("yaw", name, frame_count);
        std::snprintf(name, sizeof(name), "%s/snapshots/f%06d_pitch.txt", diag_dir.c_str(),
                      frame_count);
        planner.dump_axis_snapshot("pitch", name, frame_count);
      }

      if (decision.allow_control) {
        last_accepted_yaw_cont = decision.yaw_continuous;
        last_accepted_yaw_vel = decision.yaw_velocity;
        has_last_accepted_yaw = true;
      }
      prev_frame_cmd_yaw = decision.yaw_continuous;
      has_prev_frame_cmd = true;
    }

    records.push_back(record);

    if (frames_read % 30 == 0) {
      fmt::print(
        "[{:5d}] t={:6.2f}s armor={} target={} plan={} mpc={} yaw={:+.4f} pitch={:+.4f} "
        "fb_yaw={:+.4f} fire={} (已抑制) gate={}\n",
        frame_count, wall_t, record.armor_count, record.has_target ? 1 : 0,
        record.plan_control ? 1 : 0, record.mpc_ok ? 1 : 0, record.cmd_yaw,
        record.cmd_pitch, record.fb_yaw, record.plan_fire ? 1 : 0,
        record.safety_reason_name);
    }
  }

  const double test_duration =
    std::chrono::duration<double>(Clock::now() - test_begin).count();

  // 收尾：确保下位机看到 idle
  gimbal.send(false, false, 0.0F, 0.0F, 0.0F, 0.0F);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));

  const auto fb = monitor.snapshot();
  const auto diag_end = bridge_diag.snapshot();
  const auto gimbal_stats = gimbal.stats();
  const double fb_yaw_span = fb.yaw_max - fb.yaw_min;
  const double tail_yaw_err = mean_abs_error(records, 30, true);
  const double tail_pitch_err = mean_abs_error(records, 30, false);
  const double best_yaw_err = min_abs_error(records, true);
  const double best_pitch_err = min_abs_error(records, false);

  /// ── 可选逐帧 CSV（便于离线复盘，不影响判定）──
  if (!csv_path.empty()) {
    std::ofstream csv(csv_path);
    if (csv.is_open()) {
      csv << "frame,wall_t,recorded_t,qw,qx,qy,qz,armors,has_target,plan_control,mpc_ok,"
             "mpc_solve_us,fb_yaw,fb_pitch,cmd_yaw,cmd_yaw_vel,cmd_yaw_acc,cmd_pitch,"
             "target_yaw,target_pitch,plan_fire,fire_suppressed,command_sent,"
             "solver_invoked,yaw_ok,pitch_ok,yaw_status,pitch_status,yaw_iter,pitch_iter,"
             "yaw_primal,pitch_primal,ref_yaw_vel,mpc_yaw_vel,over_720,"
             "gate_allow,gate_fire,gate_degraded,gate_continuity,gate_reason,gate_reason_name\n";
      for (const auto & r : records) {
        csv << r.frame_index << ',' << r.wall_t << ',' << r.recorded_t << ','
            << r.recorded_q_w << ',' << r.recorded_q_x << ',' << r.recorded_q_y << ','
            << r.recorded_q_z << ',' << r.armor_count << ','
            << (r.has_target ? 1 : 0) << ',' << (r.plan_control ? 1 : 0) << ','
            << (r.mpc_ok ? 1 : 0) << ',' << r.mpc_solve_us << ',' << r.fb_yaw << ','
            << r.fb_pitch << ',' << r.cmd_yaw << ',' << r.cmd_yaw_vel << ','
            << r.cmd_yaw_acc << ',' << r.cmd_pitch << ',' << r.target_yaw << ','
            << r.target_pitch << ',' << (r.plan_fire ? 1 : 0) << ','
            << (r.fire_suppressed ? 1 : 0) << ',' << (r.command_sent ? 1 : 0) << ','
            << (r.solver_invoked ? 1 : 0) << ',' << (r.yaw_ok ? 1 : 0) << ','
            << (r.pitch_ok ? 1 : 0) << ',' << r.yaw_status << ',' << r.pitch_status << ','
            << r.yaw_iter << ',' << r.pitch_iter << ',' << r.yaw_primal << ','
            << r.pitch_primal << ',' << r.ref_yaw_vel << ',' << r.mpc_yaw_vel << ','
            << (r.over_720 ? 1 : 0) << ',' << (r.safety_allow_control ? 1 : 0) << ','
            << (r.safety_allow_fire ? 1 : 0) << ',' << (r.safety_degraded ? 1 : 0) << ','
            << (r.safety_continuity_checked ? 1 : 0) << ',' << r.safety_reason << ','
            << r.safety_reason_name << '\n';
      }
      fmt::print("\n[CSV] 逐帧记录已写入 {}（{} 帧）\n", csv_path, records.size());
    } else {
      fmt::print(stderr, "[WARN] 无法写入 CSV: {}\n", csv_path);
    }
  }

  /// ── 验收判据 ──
  if (diag_enabled) {
    frames_diag_csv.flush();
    traj_csv.flush();
    aim_csv.flush();
    fmt::print("[诊断] 已写入 {}/frames_diag.csv（{} 帧）\n", diag_dir, records.size());
  }

  // ── 每段统计（分段回放的核心口径：段内独立初始化，段间不共享状态）──
  struct SegmentStats
  {
    int frames = 0;
    int solver_calls = 0;
    int fail = 0;
    int armors = 0;
    int has_target = 0;
    int sends = 0;
  };
  std::vector<SegmentStats> seg_stats(static_cast<std::size_t>(time_index.segment_count));
  for (const auto & r : records) {
    if (static_cast<std::size_t>(r.frame_index) >= time_index.frames.size()) continue;
    const int sid = time_index.frames[static_cast<std::size_t>(r.frame_index)].segment_id;
    if (sid < 0 || static_cast<std::size_t>(sid) >= seg_stats.size()) continue;
    auto & s = seg_stats[static_cast<std::size_t>(sid)];
    ++s.frames;
    if (r.armor_count > 0) ++s.armors;
    if (r.has_target) ++s.has_target;
    if (r.command_sent) ++s.sends;
    if (r.solver_invoked) {
      ++s.solver_calls;
      if (!(r.yaw_ok && r.pitch_ok)) ++s.fail;
    }
  }

  // 1. 算法通过：真实视频确实产生了装甲板观测、有效 Target 和 MPC 输出
  const bool algorithm_pass = frames_read > 0 && frames_with_armor > 0 &&
                              frames_with_target > 0 && plans_valid > 0 && plans_mpc_ok > 0;
  // 2. 通信通过：指令真的发出去，反馈真的回来了，且频率合理
  const bool link_pass = commands_sent > 0 && fb.count > 0 && fb.rate_hz > 20.0 &&
                         fb.rate_hz < 200.0 && fb.online_true > 0;
  // 3. 响应通过：仿真云台的 yaw 确实被指令推动过（不是静止不动）
  const bool response_pass = fb_yaw_span > 1e-3;
  // 4. 集成通过：三项同时成立
  const bool integration_pass = algorithm_pass && link_pass && response_pass;

  fmt::print("\n==============================================================\n");
  fmt::print("一、数据集 / 模型 / 配置\n");
  fmt::print("==============================================================\n");
  fmt::print("  视频              : {}\n", video_path);
  fmt::print("  姿态              : {}\n", text_path);
  fmt::print("  视觉配置          : {}\n", config_path);
  fmt::print("  UL 通信配置       : {}\n", ul_config_path);
  fmt::print(
    "  规划器            : {}\n", is_mpc ? "MPC (tinyMPC, HORIZON=100, DT=0.01)" : "quintic");

  fmt::print("\n==============================================================\n");
  fmt::print("二、算法统计（真实 YOLO / Tracker / MPC）\n");
  fmt::print("==============================================================\n");
  fmt::print("  读取帧数          : {}\n", frames_read);
  fmt::print("  测试时长          : {:.2f} s\n", test_duration);
  fmt::print(
    "  检测到装甲板帧数  : {} ({:.1f}%)\n", frames_with_armor,
    frames_read > 0 ? 100.0 * frames_with_armor / frames_read : 0.0);
  fmt::print(
    "  Tracker 有效目标帧: {} ({:.1f}%)\n", frames_with_target,
    frames_read > 0 ? 100.0 * frames_with_target / frames_read : 0.0);
  fmt::print(
    "  Planner 有效规划数: {} ({:.1f}%)\n", plans_valid,
    frames_read > 0 ? 100.0 * plans_valid / frames_read : 0.0);
  fmt::print(
    "  MPC 收敛规划数    : {} ({:.1f}% of valid)\n", plans_mpc_ok,
    plans_valid > 0 ? 100.0 * plans_mpc_ok / plans_valid : 0.0);
  fmt::print(
    "  MPC 求解耗时      : mean {:.0f} us, max {:.0f} us\n", mpc_solve_us_stats.mean(),
    mpc_solve_us_stats.n > 0 ? mpc_solve_us_stats.max : 0.0);
  fmt::print("  非有限输出次数    : {}\n", non_finite_outputs);

  fmt::print("\n  MPC 输出范围（仅在有效规划帧上统计，单位 rad / rad·s⁻¹ / rad·s⁻²）：\n");
  auto print_range = [](const char * name, const RangeStats & r) {
    if (r.n == 0) {
      fmt::print("    {:<14} : 无数据\n", name);
      return;
    }
    fmt::print(
      "    {:<14} : [{:+.4f}, {:+.4f}] mean {:+.4f} |max| {:.4f}\n", name, r.min, r.max,
      r.mean(), r.abs_max);
  };
  print_range("yaw", yaw_cmd);
  print_range("yaw_velocity", yaw_vel_cmd);
  print_range("yaw_acc", yaw_acc_cmd);
  print_range("pitch", pitch_cmd);

  fmt::print("\n  规划目标范围（MPC 参考轨迹）：\n");
  print_range("target_yaw", target_yaw_stats);
  print_range("target_pitch", target_pitch_stats);

  // ══════════════════════════════════════════════════════════════════════
  // 三、MPC 收敛分类 + 分支定位（新增，对应任务书二）
  // ══════════════════════════════════════════════════════════════════════
  fmt::print("\n==============================================================\n");
  fmt::print("三、MPC 收敛分类（只统计真正调用求解器的帧）\n");
  fmt::print("==============================================================\n");
  fmt::print("  实际调用求解器帧数      : {}\n", solver_calls);
  fmt::print("  双轴收敛                : {} ({:.1f}%)\n", conv_both,
             solver_calls > 0 ? 100.0 * conv_both / solver_calls : 0.0);
  fmt::print("  仅 Yaw 未收敛           : {}\n", conv_yaw_only_fail);
  fmt::print("  仅 Pitch 未收敛         : {}\n", conv_pitch_only_fail);
  fmt::print("  两轴同时未收敛          : {}\n", conv_both_fail);
  fmt::print("  Yaw   失败总次数        : {}，最长连续 {} 帧\n", yaw_fail_total, yaw_fail_run_max);
  fmt::print(
    "  Pitch 失败总次数        : {}，最长连续 {} 帧\n", pitch_fail_total, pitch_fail_run_max);
  fmt::print("  两轴同时失败最长连续    : {} 帧\n", both_fail_run_max);
  fmt::print("  走降级分支的帧数        : {}\n", fallback_frames);
  fmt::print("  无目标/未求解帧         : {}\n", frames_read - solver_calls);

  // ── 分段统计（段内独立初始化；段间不共享 Tracker / MPC warm start）──
  fmt::print("\n  分段统计（模式 {}，gap_threshold={:.3f} s，重置次数 {}）：\n",
             use_segmented ? "segmented" : "legacy", gap_threshold, segment_resets);
  fmt::print("    段  帧范围         帧数  求解  未收敛  目标  下发  跨段Δt(s)\n");
  for (int s = 0; s < time_index.segment_count; ++s) {
    const std::size_t i = static_cast<std::size_t>(s);
    const int first = time_index.segment_first_frame[i];
    const int last = (s + 1 < time_index.segment_count)
                       ? time_index.segment_first_frame[i + 1] - 1
                       : static_cast<int>(poses.size()) - 1;
    const bool touched = first >= start_index && (end_index == 0 || first <= end_index);
    const auto & st = (i < seg_stats.size()) ? seg_stats[i] : SegmentStats{};
    fmt::print("    {:2d}  [{:5d},{:5d}]  {:5d} {:5d} {:7d} {:5d} {:5d}  {:+.4f}{}\n", s, first,
               last, st.frames, st.solver_calls, st.fail, st.has_target, st.sends,
               s > 0 ? time_index.frames[i].raw_dt : 0.0, touched ? "" : "   (本次未跑)");
  }

  if (solver_calls > 0) {
    fmt::print("\n  未收敛帧的时间分布（按 100 帧分桶）：\n");
    const std::size_t bucket = 100;
    for (std::size_t i = 0; i < records.size(); i += bucket) {
      const std::size_t end = std::min(records.size(), i + bucket);
      int fail = 0;
      for (std::size_t k = i; k < end; ++k) {
        if (records[k].solver_invoked && !(records[k].yaw_ok && records[k].pitch_ok)) ++fail;
      }
      fmt::print(
        "    帧 [{}, {}) : 未收敛 {} 帧\n", records[i].frame_index,
        records[end - 1].frame_index + 1, fail);
    }
  }

  // ── 峰值定位：|yaw_vel| 最大的 10 帧 + 前后各 5 帧 ──
  if (!records.empty()) {
    std::vector<std::size_t> order(records.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    const std::size_t top_n = std::min<std::size_t>(10, order.size());
    std::partial_sort(
      order.begin(), order.begin() + static_cast<std::ptrdiff_t>(top_n), order.end(),
      [&records](std::size_t a, std::size_t b) {
        return std::abs(records[a].cmd_yaw_vel) > std::abs(records[b].cmd_yaw_vel);
      });

    fmt::print("\n  |候选 yaw_vel| 最大的 {} 帧：\n", top_n);
    fmt::print("    帧号   分支      yaw_vel   ref_yaw   mpc_yaw   yaw_acc  超限  安全门\n");
    for (std::size_t i = 0; i < top_n; ++i) {
      const auto & r = records[order[i]];
      const char * branch = r.solver_invoked ? (r.yaw_ok ? "mpc     " : "fallback") : "no-solve";
      fmt::print(
        "    {:5d}  {}  {:+8.3f}  {:+8.3f}  {:+8.3f}  {:+8.3f}  {}   {}\n", r.frame_index,
        branch, r.cmd_yaw_vel, r.ref_yaw_vel, r.mpc_yaw_vel, r.cmd_yaw_acc,
        r.over_720 ? "YES" : "no ", r.safety_reason_name);
    }

    const std::size_t windows = std::min<std::size_t>(3, top_n);
    for (std::size_t t = 0; t < windows; ++t) {
      const auto peak = order[t];
      const std::size_t lo = peak > 4 ? peak - 5 : 0;
      const std::size_t hi = std::min(records.size(), peak + 6);
      fmt::print("\n  峰值帧 {} 前后各 5 帧：\n", records[peak].frame_index);
      fmt::print("    帧号  目标 装甲 求解   yaw_vel   ref_yaw   cmd_yaw    fb_yaw\n");
      for (std::size_t k = lo; k < hi; ++k) {
        const auto & r = records[k];
        fmt::print(
          "    {:5d}   {}   {}   {}  {:+8.3f}  {:+8.3f}  {:+8.3f}  {:+8.3f}{}\n",
          r.frame_index, r.has_target ? 1 : 0, r.armor_count, r.solver_invoked ? 1 : 0,
          r.cmd_yaw_vel, r.ref_yaw_vel, r.cmd_yaw, r.fb_yaw, k == peak ? "   <<<" : "");
      }
    }
  }

  fmt::print("\n==============================================================\n");
  fmt::print("三之二、ROS2 / BCP 通信统计\n");

  fmt::print("==============================================================\n");
  fmt::print("  ROS2 指令发送次数 : {}\n", commands_sent);
  fmt::print(
    "  上位机收到 0x23 帧: {}（Bridge 发布的 0x23 解码反馈，非物理串口原始帧）\n", fb.count);
  fmt::print("  反馈频率          : {:.1f} Hz\n", fb.rate_hz);
  fmt::print("  online=true 帧数  : {}\n", fb.online_true);
  fmt::print("  gimbal_mode(末帧) : {}\n", static_cast<unsigned>(fb.mode_last));
  fmt::print(
    "  反馈 yaw 范围     : [{:+.4f}, {:+.4f}] rad（跨度 {:.4f}）\n", fb.yaw_min, fb.yaw_max,
    fb_yaw_span);
  fmt::print(
    "  GimbalBridgeClient: tx={} rx={} chkerr={} drop={}\n",
    gimbal_stats.tx_frames.load(), gimbal_stats.rx_frames.load(),
    gimbal_stats.rx_checksum_err.load(), gimbal_stats.tx_dropped.load());
  fmt::print("  反馈非有限值帧数  : {}\n", fb.non_finite);
  fmt::print(
    "  末 1s 平均误差    : yaw {:.4f} rad / pitch {:.4f} rad\n", tail_yaw_err,
    tail_pitch_err);
  fmt::print(
    "  全程最小误差      : yaw {:.4f} rad / pitch {:.4f} rad（曾跟进到的最小偏差）\n",
    best_yaw_err, best_pitch_err);
  fmt::print(
    "  说明：虚拟 H723 只按 0x22 的 yaw_velocity 积分，没有位置闭环和限位，\n"
    "        因此稳态跟随误差偏大属于仿真模型限制，不代表真实云台表现。\n");

  fmt::print("\n==============================================================\n");
  fmt::print("三之三、UL 最小安全输出检查\n");
  fmt::print("==============================================================\n");
  fmt::print("  允许下发帧数              : {}\n", safety_allows);
  fmt::print("  被拒绝帧数（不含无目标）  : {}\n", safety_rejects);
  fmt::print("  候选 |yaw_vel| 最大值     : {:.4f} rad/s\n", candidate_yaw_vel.abs_max);
  fmt::print(
    "  实际获准 |yaw_vel| 最大值 : {:.4f} rad/s（Bridge 上限 {:.4f}）\n",
    allowed_yaw_vel.abs_max, safety_limits.max_abs_yaw_velocity_rad_s);
  fmt::print("  候选超 720deg/s 的帧数    : {}\n", over_720_frames);
  fmt::print("\n  安全门判定分类：\n");
  for (int i = 0; i <= 8; ++i) {
    if (safety_reason_count[i] == 0) continue;
    fmt::print(
      "    {:<32s} : {}\n",
      auto_aim::ul::to_string(static_cast<auto_aim::ul::RejectReason>(i)),
      safety_reason_count[i]);
  }
  fmt::print(
    "\n  安全门是否改变了合法 MPC 数值：{}（被改动帧数 {}，必须为 0）\n",
    value_changed_frames == 0 ? "否" : "是", value_changed_frames);

  fmt::print("\n==============================================================\n");
  fmt::print("三之四、Bridge 真实诊断计数（/ul/bcp/diagnostics）\n");
  fmt::print("==============================================================\n");
  if (diag_end.samples == 0) {
    fmt::print("  [WARN] 未收到任何诊断消息，无法确认 Bridge 侧拒绝原因\n");
  } else {
    auto delta = [](std::uint64_t after, std::uint64_t before) {
      return after >= before ? after - before : 0ULL;
    };
    fmt::print(
      "  诊断样本数                    : {}（起始样本 {}）\n", diag_end.samples,
      diag_begin.samples);
    fmt::print("  Bridge 状态                   : {} / {}\n", diag_end.level, diag_end.message);
    fmt::print(
      "  vision_command_rejections 增量: {}\n",
      delta(diag_end.vision_command_rejections, diag_begin.vision_command_rejections));
    fmt::print(
      "  其中 stale / missing          : {}\n",
      delta(diag_end.vision_stale_rejections, diag_begin.vision_stale_rejections));
    fmt::print("  按 adapter error 分类（增量）：\n");
    for (std::size_t i = 0; i < 8; ++i) {
      const auto d = delta(diag_end.reject_by_reason[i], diag_begin.reject_by_reason[i]);
      if (d == 0) continue;
      fmt::print("    adapter_error={} : {}\n", i, d);
    }
    fmt::print(
      "  fire_requests_forwarded 增量  : {}\n",
      delta(diag_end.fire_requests_forwarded, diag_begin.fire_requests_forwarded));
    fmt::print(
      "  fire_requests_rejected 增量   : {}\n",
      delta(diag_end.fire_requests_rejected, diag_begin.fire_requests_rejected));
    fmt::print("  fire_gate_reason（末次）      : {}\n", diag_end.fire_gate_reason);
    fmt::print(
      "  rx_gimbal_frames 增量         : {}\n",
      delta(diag_end.rx_gimbal_frames, diag_begin.rx_gimbal_frames));
    fmt::print(
      "  gimbal_feedback_anomalies 增量: {}\n",
      delta(diag_end.gimbal_feedback_anomalies, diag_begin.gimbal_feedback_anomalies));
    fmt::print("  ── 火控逐层（Bridge 侧，增量）──\n");
    fmt::print("    auto_fire_enabled（末次）      : {}\n", diag_end.auto_fire_enabled);
    fmt::print("    can_fire_received（末次）      : {}\n", diag_end.can_fire_received);
    fmt::print("    can_fire_fresh（末次）         : {}\n", diag_end.can_fire_fresh);
    fmt::print("    mcu_can_fire（末次）           : {}\n", diag_end.mcu_can_fire);
    fmt::print(
      "    vision_fire_requests_received  : {}\n",
      delta(diag_end.vision_fire_requests_received, diag_begin.vision_fire_requests_received));
    fmt::print(
      "    blocked_by_can_fire            : {}\n",
      delta(diag_end.vision_fire_blocked_by_can_fire, diag_begin.vision_fire_blocked_by_can_fire));
    fmt::print(
      "    blocked_by_stale_status        : {}\n",
      delta(
        diag_end.vision_fire_blocked_by_stale_status,
        diag_begin.vision_fire_blocked_by_stale_status));
    fmt::print(
      "    blocked_by_invalid_command     : {}\n",
      delta(
        diag_end.vision_fire_blocked_by_invalid_command,
        diag_begin.vision_fire_blocked_by_invalid_command));
    fmt::print(
      "    blocked_at_write（mode2→1）    : {}\n",
      delta(diag_end.vision_fire_blocked_at_write, diag_begin.vision_fire_blocked_at_write));
    fmt::print(
      "    wire_fire_requests（真正写出） : {}\n",
      delta(diag_end.wire_fire_requests, diag_begin.wire_fire_requests));
  }

  fmt::print("\n==============================================================\n");
  fmt::print("四、姿态来源分离声明\n");

  fmt::print("==============================================================\n");
  fmt::print("  Solver 解算姿态   : demo.txt 四元数（录制视频时的真实云台姿态）\n");
  fmt::print("  Planner 起点姿态  : 虚拟 H723 的 0x23 反馈（仿真云台当前状态）\n");
  fmt::print("  两者未混用：虚拟 H723 姿态从未被当作录像时的真实姿态使用，\n");
  fmt::print("  本测试也不构成视觉闭环或命中率验证。\n");

  fmt::print("\n==============================================================\n");
  fmt::print("五、禁火确认\n");
  fmt::print("==============================================================\n");
  fmt::print("  planner 判定 fire=true 的帧数 : {}\n", fire_plans);
  fmt::print("  被强制抑制（未转发）的次数    : {}\n", fire_suppressed);
  fmt::print("  安全门放行 fire=true 的次数   : {}\n", fire_gate_allowed);
  fmt::print(
    "  实际下发的 fire=true 次数     : {}（forward_fire={}，默认 0=恒写 false）\n",
    fire_forwarded_frames, forward_fire ? 1 : 0);
  fmt::print("  Bridge 侧 fire_requests_forwarded 增量 : {}\n",
             diag_end.fire_requests_forwarded >= diag_begin.fire_requests_forwarded
               ? diag_end.fire_requests_forwarded - diag_begin.fire_requests_forwarded : 0ULL);
  fmt::print("  真实 H723 连接               : 无（仅虚拟 PTY）\n");

  fmt::print("\n==============================================================\n");
  fmt::print("五之二、UL 火控逐层判定（视觉四态）\n");
  fmt::print("==============================================================\n");
  fmt::print("  vision_wants_fire 帧数        : {}\n", vision_wants_fire_frames);
  fmt::print("  client_fire_request 帧数      : {}\n", client_fire_requests);
  fmt::print(
    "  本程序实际转发 fire 的帧数    : {}（forward_fire={}）\n", fire_forwarded_frames,
    forward_fire ? 1 : 0);
  fmt::print("  视觉侧拒绝原因分布：\n");
  for (std::size_t i = 0; i < fire_reject_reason_count.size(); ++i) {
    if (fire_reject_reason_count[i] == 0) continue;
    fmt::print(
      "    {:<34s} : {}\n",
      auto_aim::ul::to_string(static_cast<auto_aim::ul::FireRejectReason>(i)),
      fire_reject_reason_count[i]);
  }
  fmt::print(
    "  Planner 门控拒绝计数（MPC跟踪/规划角/云台Yaw/云台Pitch）: {}/{}/{}/{}\n",
    planner.fire_gate_stats().mpc_tracking_rejects, planner.fire_gate_stats().plan_shoot_rejects,
    planner.fire_gate_stats().gimbal_yaw_rejects, planner.fire_gate_stats().gimbal_pitch_rejects);
  fmt::print(
    "  虚拟 H723 侧 mode=2 计数见 virtual_h723.log；actual_fire 不可由上位机推断。\n");

  fmt::print("\n==============================================================\n");
  fmt::print("六、判定\n");
  fmt::print("==============================================================\n");
  auto verdict = [](const char * name, bool ok, const char * detail) {
    fmt::print("  [{}] {:<18} {}\n", ok ? "PASS" : "FAIL", name, detail);
  };
  verdict(
    "算法通过", algorithm_pass, "真实视频产生有效 Target 与 MPC 输出");
  verdict("通信通过", link_pass, "MPC 指令经 Bridge 到虚拟 H723 并返回有效反馈");
  verdict("响应通过", response_pass, "仿真云台 yaw 被指令实际推动");
  verdict("整体集成通过", integration_pass, "算法与通信在同一次运行中同时成立");
  fmt::print("==============================================================\n");

  /// ── 机器可读报告 ──
  if (!report_json_path.empty()) {
    nlohmann::json j;
    j["input_video"] = video_path;
    j["input_pose"] = text_path;
    j["config"] = config_path;
    j["ul_config"] = ul_config_path;
    j["planner"] = is_mpc ? "mpc" : "quintic";
    j["duration_s"] = test_duration;
    j["playback_rate"] = playback_rate;
    j["video_fps"] = video_fps;

    j["algorithm"]["frames_read"] = frames_read;
    j["algorithm"]["frames_with_armor"] = frames_with_armor;
    j["algorithm"]["frames_with_target"] = frames_with_target;
    j["algorithm"]["plans_valid"] = plans_valid;
    j["algorithm"]["plans_mpc_ok"] = plans_mpc_ok;
    j["algorithm"]["mpc_solve_us_mean"] = mpc_solve_us_stats.mean();
    j["algorithm"]["mpc_solve_us_max"] =
      mpc_solve_us_stats.n > 0 ? mpc_solve_us_stats.max : 0.0;
    j["algorithm"]["non_finite_outputs"] = non_finite_outputs;

    // ── Stage-1：模式 / 分段口径（原始运行与分段运行属于不同实验口径）──
    j["mode"] = use_segmented ? "segmented" : "legacy";
    j["gap_threshold_s"] = gap_threshold;
    j["time_base"] = use_segmented ? "recorded_t_logical" : "wall_clock";
    j["segments"]["count"] = time_index.segment_count;
    j["segments"]["gaps"] = time_index.gap_count;
    j["segments"]["nominal_dt_s"] = time_index.nominal_dt;
    j["segments"]["resets"] = segment_resets;
    for (int s = 0; s < time_index.segment_count; ++s) {
      nlohmann::json seg;
      const std::size_t i = static_cast<std::size_t>(s);
      const int first = time_index.segment_first_frame[i];
      const int last = (s + 1 < time_index.segment_count)
                         ? time_index.segment_first_frame[i + 1] - 1
                         : static_cast<int>(poses.size()) - 1;
      seg["segment_id"] = s;
      seg["first_frame"] = first;
      seg["last_frame"] = last;
      seg["first_recorded_t"] = time_index.segment_first_recorded_t[i];
      seg["last_recorded_t"] = time_index.segment_last_recorded_t[i];
      seg["entry_gap_s"] = time_index.frames[i].raw_dt;
      seg["entry_dt_algo_s"] = time_index.frames[i].dt_algo;
      if (i < seg_stats.size()) {
        seg["frames"] = seg_stats[i].frames;
        seg["solver_calls"] = seg_stats[i].solver_calls;
        seg["solver_fail"] = seg_stats[i].fail;
        seg["commands_sent"] = seg_stats[i].sends;
        seg["frames_with_armor"] = seg_stats[i].armors;
        seg["frames_with_target"] = seg_stats[i].has_target;
      }
      j["segments"]["list"].push_back(seg);
    }

    auto put = [&j](const char * key, const RangeStats & r) {
      j["mpc_output"][key]["min"] = r.n > 0 ? r.min : 0.0;
      j["mpc_output"][key]["max"] = r.n > 0 ? r.max : 0.0;
      j["mpc_output"][key]["mean"] = r.mean();
      j["mpc_output"][key]["abs_max"] = r.abs_max;
      j["mpc_output"][key]["samples"] = r.n;
    };
    put("yaw", yaw_cmd);
    put("yaw_velocity", yaw_vel_cmd);
    put("yaw_acc", yaw_acc_cmd);
    put("pitch", pitch_cmd);
    put("target_yaw", target_yaw_stats);
    put("target_pitch", target_pitch_stats);

    j["link"]["commands_sent"] = commands_sent;
    j["link"]["feedback_frames_raw"] = fb.count;
    j["link"]["feedback_rate_hz"] = fb.rate_hz;
    j["link"]["feedback_online_true"] = fb.online_true;
    j["link"]["feedback_non_finite"] = fb.non_finite;
    j["link"]["feedback_yaw_min"] = fb.yaw_min;
    j["link"]["feedback_yaw_max"] = fb.yaw_max;
    j["link"]["feedback_yaw_span"] = fb_yaw_span;
    j["link"]["feedback_mode_last"] = fb.mode_last;
    j["link"]["client_tx"] = gimbal_stats.tx_frames.load();
    j["link"]["client_rx"] = gimbal_stats.rx_frames.load();
    j["link"]["client_checksum_errors"] = gimbal_stats.rx_checksum_err.load();
    j["link"]["client_tx_dropped"] = gimbal_stats.tx_dropped.load();
    j["link"]["tail_yaw_error_rad"] = tail_yaw_err;
    j["link"]["tail_pitch_error_rad"] = tail_pitch_err;
    j["link"]["best_yaw_error_rad"] = best_yaw_err;
    j["link"]["best_pitch_error_rad"] = best_pitch_err;

    j["safety"]["planner_fire_frames"] = fire_plans;
    j["safety"]["fire_suppressed"] = fire_suppressed;
    j["safety"]["fire_sent"] = 0;
    j["safety"]["real_hardware_connected"] = false;

    // ── 新增：MPC 收敛分类 ──
    j["convergence"]["solver_calls"] = solver_calls;
    j["convergence"]["both_ok"] = conv_both;
    j["convergence"]["yaw_only_fail"] = conv_yaw_only_fail;
    j["convergence"]["pitch_only_fail"] = conv_pitch_only_fail;
    j["convergence"]["both_fail"] = conv_both_fail;
    j["convergence"]["yaw_fail_total"] = yaw_fail_total;
    j["convergence"]["pitch_fail_total"] = pitch_fail_total;
    j["convergence"]["yaw_fail_run_max"] = yaw_fail_run_max;
    j["convergence"]["pitch_fail_run_max"] = pitch_fail_run_max;
    j["convergence"]["both_fail_run_max"] = both_fail_run_max;
    j["convergence"]["fallback_frames"] = fallback_frames;

    // ── 新增：安全输出检查 ──
    j["ul_output_safety"]["allows"] = safety_allows;
    j["ul_output_safety"]["rejects"] = safety_rejects;
    j["ul_output_safety"]["fire_gate_allowed"] = fire_gate_allowed;
    j["ul_output_safety"]["candidate_yaw_vel_abs_max"] = candidate_yaw_vel.abs_max;
    j["ul_output_safety"]["allowed_yaw_vel_abs_max"] = allowed_yaw_vel.abs_max;
    j["ul_output_safety"]["over_720_frames"] = over_720_frames;
    j["ul_output_safety"]["value_changed_frames"] = value_changed_frames;
    j["ul_output_safety"]["yaw_velocity_limit"] = safety_limits.max_abs_yaw_velocity_rad_s;
    j["ul_output_safety"]["yaw_acceleration_limit"] =
      safety_limits.max_abs_yaw_acceleration_rad_s2;
    j["ul_output_safety"]["pitch_limit"] = safety_limits.max_abs_pitch_rad;
    for (int i = 0; i <= 8; ++i) {
      if (safety_reason_count[i] == 0) continue;
      j["ul_output_safety"]["reason_counts"][auto_aim::ul::to_string(
        static_cast<auto_aim::ul::RejectReason>(i))] = safety_reason_count[i];
    }

    // ── 新增：Bridge 真实诊断计数（按原因分类） ──
    const auto d = [](std::uint64_t after, std::uint64_t before) {
      return after >= before ? after - before : 0ULL;
    };
    j["bridge_diagnostics"]["samples"] = diag_end.samples;
    j["bridge_diagnostics"]["vision_command_rejections"] =
      d(diag_end.vision_command_rejections, diag_begin.vision_command_rejections);
    j["bridge_diagnostics"]["vision_stale_rejections"] =
      d(diag_end.vision_stale_rejections, diag_begin.vision_stale_rejections);
    j["bridge_diagnostics"]["fire_requests_forwarded"] =
      d(diag_end.fire_requests_forwarded, diag_begin.fire_requests_forwarded);
    j["bridge_diagnostics"]["fire_requests_rejected"] =
      d(diag_end.fire_requests_rejected, diag_begin.fire_requests_rejected);
    j["bridge_diagnostics"]["fire_gate_reason"] = diag_end.fire_gate_reason;
    j["bridge_diagnostics"]["rx_gimbal_frames"] =
      d(diag_end.rx_gimbal_frames, diag_begin.rx_gimbal_frames);
    for (std::size_t i = 0; i < 8; ++i) {
      const auto count = d(diag_end.reject_by_reason[i], diag_begin.reject_by_reason[i]);
      if (count == 0) continue;
      j["bridge_diagnostics"]["reject_by_adapter_error"][std::to_string(i)] = count;
    }

    j["verdict"]["algorithm_pass"] = algorithm_pass;
    j["verdict"]["link_pass"] = link_pass;
    j["verdict"]["response_pass"] = response_pass;
    j["verdict"]["integration_pass"] = integration_pass;

    std::ofstream out(report_json_path);
    if (out.is_open()) {
      out << j.dump(2) << std::endl;
      fmt::print("[JSON] 报告已写入 {}\n", report_json_path);
    } else {
      fmt::print(stderr, "[WARN] 无法写入 JSON 报告: {}\n", report_json_path);
    }
  }

  return integration_pass ? 0 : 1;
}
