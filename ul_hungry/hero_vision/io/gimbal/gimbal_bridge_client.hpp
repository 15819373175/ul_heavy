#ifndef IO__GIMBAL_BRIDGE_CLIENT_HPP
#define IO__GIMBAL_BRIDGE_CLIENT_HPP

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "rclcpp/rclcpp.hpp"
#include "ul_bcp_msgs/msg/gimbal_command.hpp"
#include "ul_bcp_msgs/msg/gimbal_feedback.hpp"
#include "ul_bcp_msgs/msg/shoot_status.hpp"
#include "ul_bcp_bridge/gimbal_angle_adapter.hpp"

#include "io/gimbal/gimbal.hpp"
#include "io/gimbal/ul_bullet_speed_cache.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/ul_comm.hpp"

namespace io
{

// UL 客户端侧可观测的弹速 / 火控诊断（只读快照）
struct BulletSpeedStatus
{
  double mps{0.0};                  // 实际交给规划器的弹速
  bool trusted{false};              // 是否可作为“可信弹速”授予开火许可
  int source{3};                    // 0=none 1=measured 2=fixed 3=fallback
  bool measured_fresh{false};       // 0x24 实测弹速当前是否新鲜可用
  double measured_age_s{0.0};       // 距最近一次合法 0x24 的时长
};

struct ClientFireDiagnostics
{
  bool launcher_installed{false};
  bool require_can_fire{true};        // 实车必须 true；false 仅隔离台架：不等 0x24 can_fire 就请求 mode=2
  std::uint64_t client_fire_requests{0};              // 真正按 mode=2 发出的帧数
  std::uint64_t blocked_launcher_not_installed{0};    // 因未安装被降级为 mode=1 的帧数
  std::uint64_t blocked_can_fire{0};                  // 因 can_fire=0/状态不可信或超时降级为 mode=1 的帧数
  bool shoot_status_trusted{false};   // 最近一次 0x24 是否可信
  bool shoot_status_fresh{false};     // 最近一次 0x24 是否在有效期内
  bool can_fire{false};               // 当前是否允许客户端请求 mode=2（实车 require_can_fire=true）
  std::uint8_t launcher_state{255};   // 仅诊断
  double shoot_status_age_s{0.0};
};

// ROS2 transport adapter with the same application-facing semantics as Gimbal.
// It never opens a serial device; ul_bcp_bridge is the only serial owner.
class GimbalBridgeClient
{
public:
  explicit GimbalBridgeClient(const std::string & ul_config_path, bool receive_only = false);
  ~GimbalBridgeClient();

  GimbalBridgeClient(const GimbalBridgeClient &) = delete;
  GimbalBridgeClient & operator=(const GimbalBridgeClient &) = delete;

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);
  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch,
    bool spin_target = false, std::uint64_t frame_id = 0);
  GimbalStats stats() const;
  bool is_gimbal_alive() const;

  // 弹速三态：实测 / 明确验收的固定值 / 仅规划用的回退值
  BulletSpeedStatus bullet_speed_status() const;
  bool launcher_installed() const;
  ClientFireDiagnostics fire_diagnostics() const;

  // ── 只读通信日志 / 调试钩子（不参与控制与火控判定）──
  void set_comm_callbacks(tools::ul::CommCallbacks callbacks);
  void set_current_frame_id(std::uint64_t frame_id);
  tools::ul::CommSnapshot comm_telemetry() const;

private:
  void on_feedback(const ul_bcp_msgs::msg::GimbalFeedback & message);
  void on_shoot_status(const ul_bcp_msgs::msg::ShootStatus & message);
  bool feedback_fresh_locked(std::chrono::steady_clock::time_point now) const;
  bool can_fire_permitted_locked(std::chrono::steady_clock::time_point now) const;
  BulletSpeedStatus bullet_speed_status_locked(std::chrono::steady_clock::time_point now) const;
  static std::int64_t now_us();


  // Keep this adapter isolated from any other ROS2 users in the same process.
  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::atomic<bool> quit_{false};

  rclcpp::Publisher<ul_bcp_msgs::msg::GimbalCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<ul_bcp_msgs::msg::GimbalFeedback>::SharedPtr feedback_sub_;
  rclcpp::Subscription<ul_bcp_msgs::msg::ShootStatus>::SharedPtr shoot_status_sub_;

  mutable std::mutex mutex_;
  GimbalMode mode_{GimbalMode::IDLE};
  GimbalState state_{};
  bool feedback_online_{false};
  bool shoot_status_trusted_{false};
  bool shoot_can_fire_{false};
  std::uint8_t launcher_state_{ul_bcp_msgs::msg::ShootStatus::LAUNCHER_UNKNOWN_OR_FAULT};
  std::chrono::steady_clock::time_point last_feedback_time_{};
  std::chrono::steady_clock::time_point last_shoot_status_time_{};
  std::chrono::milliseconds feedback_timeout_{150};
  std::chrono::milliseconds shoot_status_timeout_{200};
  double max_abs_pitch_rad_{0.0};
  double max_abs_yaw_velocity_rad_s_{0.0};
  double max_abs_yaw_acceleration_rad_s2_{0.0};
  double max_yaw_jump_margin_rad_{0.0};
  double continuity_check_max_gap_s_{0.2};
  std::size_t feedback_recovery_samples_{2};
  std::size_t valid_feedback_samples_{0};
  bool has_accepted_yaw_{false};
  double last_accepted_yaw_{0.0};
  double default_bullet_speed_mps_{0.0};
  // ── 弹速三态 ──
  double fixed_bullet_speed_mps_{0.0};
  bool fixed_bullet_speed_trusted_{false};
  // 0x24 实测弹速缓存：独立于“状态帧时间”的测量时间戳（见头文件注释）
  ul::BulletSpeedCache bullet_speed_cache_{};
  std::chrono::milliseconds bullet_measurement_timeout_{200};
  // ── UL 客户端火控条件：本车发射机构已安装 + 0x24 can_fire 可信且新鲜（实车必须）──
  bool launcher_installed_{false};
  bool require_can_fire_{true};
  std::uint64_t client_fire_requests_{0};
  std::uint64_t blocked_launcher_not_installed_{0};
  std::uint64_t blocked_can_fire_{0};

  // ── 通信日志（旁路）──
  tools::ul::CommCallbacks callbacks_;
  std::atomic<std::uint64_t> current_frame_id_{0};
  tools::ul::CommSnapshot comm_snapshot_{};
  std::uint64_t tx_seq_{0};
  std::uint64_t rx23_seq_{0};
  std::uint64_t rx24_seq_{0};
  bool has_tx_sample_{false};
  bool has_rx23_sample_{false};
  bool has_rx24_sample_{false};
  std::chrono::steady_clock::time_point last_tx_sample_time_{};
  std::chrono::steady_clock::time_point last_rx23_sample_time_{};
  std::chrono::steady_clock::time_point last_rx24_sample_time_{};
  bool has_last_vision_mode_{false};
  std::uint8_t last_vision_mode_{0};
  bool has_last_gimbal_mode_sample_{false};
  std::uint8_t last_gimbal_mode_sample_{0};
  bool has_last_reject_reason_{false};
  std::uint8_t last_reject_reason_{0};
  bool has_last_can_fire_{false};
  bool last_can_fire_{false};

  GimbalStats stats_;
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    orientation_queue_{1000};
};

}  // namespace io

#endif  // IO__GIMBAL_BRIDGE_CLIENT_HPP
