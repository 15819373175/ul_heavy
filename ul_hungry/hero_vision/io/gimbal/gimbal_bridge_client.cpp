#include "tools/pitch_diag.hpp"
#include "io/gimbal/gimbal_bridge_client.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "tasks/auto_aim/planner/ul_fire_control.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double degrees_to_radians(double degrees)
{
  return degrees * kPi / 180.0;
}
}

std::int64_t GimbalBridgeClient::now_us()
{
  const auto duration = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
}

GimbalBridgeClient::GimbalBridgeClient(const std::string & ul_config_path, bool receive_only)
{
  const auto yaml = tools::load(ul_config_path);
  default_bullet_speed_mps_ = tools::read<double>(yaml, "default_bullet_speed_mps");
  if (!std::isfinite(default_bullet_speed_mps_) || default_bullet_speed_mps_ <= 0.0) {
    throw std::runtime_error("default_bullet_speed_mps must be explicitly configured and positive");
  }
  feedback_timeout_ = std::chrono::milliseconds(
    tools::read<int>(yaml, "feedback_timeout_ms"));
  shoot_status_timeout_ = std::chrono::milliseconds(
    tools::read<int>(yaml, "shoot_status_timeout_ms"));
  max_abs_pitch_rad_ = degrees_to_radians(tools::read<double>(yaml, "max_abs_pitch_deg"));
  max_abs_yaw_velocity_rad_s_ = degrees_to_radians(
    tools::read<double>(yaml, "max_abs_yaw_velocity_deg_s"));
  max_abs_yaw_acceleration_rad_s2_ = degrees_to_radians(
    tools::read<double>(yaml, "max_abs_yaw_acceleration_deg_s2"));
  max_yaw_jump_margin_rad_ = degrees_to_radians(
    tools::read<double>(yaml, "max_yaw_jump_margin_deg"));
  continuity_check_max_gap_s_ = tools::read<double>(yaml, "continuity_check_max_gap_s");
  feedback_recovery_samples_ = static_cast<std::size_t>(std::max(
    1, tools::read<int>(yaml, "feedback_recovery_samples")));
  if (!std::isfinite(max_abs_pitch_rad_) || max_abs_pitch_rad_ <= 0.0 ||
    !std::isfinite(max_abs_yaw_velocity_rad_s_) || max_abs_yaw_velocity_rad_s_ <= 0.0 ||
    !std::isfinite(max_abs_yaw_acceleration_rad_s2_) ||
    max_abs_yaw_acceleration_rad_s2_ <= 0.0 ||
    !std::isfinite(max_yaw_jump_margin_rad_) || max_yaw_jump_margin_rad_ < 0.0 ||
    !std::isfinite(continuity_check_max_gap_s_) || continuity_check_max_gap_s_ <= 0.0)
  {
    throw std::runtime_error("invalid UL gimbal feedback safety limits");
  }
  // ── 火控相关配置（UL 专用）──
  // 客户端本地判定：
  //   1. 本车发射机构已安装（launcher_installed）；
  //   2. 最近一次 0x24 can_fire 可信、新鲜且为 1（require_can_fire，默认 true）。
  // can_fire==0 / 不可信 / 过期时，保持发送目标角但把 mode 从 2 降为 1
  // （继续跟踪、不请求开火），不要发 mode=0；最终是否击发仍由 H723 决定。
  // 摩擦轮转速、热量、第一发确认等具体判据不在这里重复实现。
  launcher_installed_ =
    yaml["launcher_installed"] ? yaml["launcher_installed"].as<bool>() : false;
  require_can_fire_ =
    yaml["require_can_fire"] ? yaml["require_can_fire"].as<bool>() : true;
  if (yaml["fixed_bullet_speed_mps"]) {
    const double fixed = yaml["fixed_bullet_speed_mps"].as<double>();
    if (std::isfinite(fixed) && fixed > 0.0) fixed_bullet_speed_mps_ = fixed;
  }
  fixed_bullet_speed_trusted_ =
    yaml["fixed_bullet_speed_trusted"] ? yaml["fixed_bullet_speed_trusted"].as<bool>() : false;
  if (fixed_bullet_speed_trusted_ && fixed_bullet_speed_mps_ <= 0.0) {
    throw std::runtime_error(
      "fixed_bullet_speed_trusted=true requires a positive fixed_bullet_speed_mps");
  }
  // 实测弹速有效期：优先使用专用键；缺省时沿用 0x24 状态超时。
  // 两者都是显式时间窗，绝不允许“收到零弹速/无关注状态帧就给旧测量续期”。
  if (yaml["bullet_speed_measurement_timeout_ms"]) {
    bullet_measurement_timeout_ = std::chrono::milliseconds(
      tools::read<int>(yaml, "bullet_speed_measurement_timeout_ms"));
  } else {
    bullet_measurement_timeout_ = shoot_status_timeout_;
  }
  if (bullet_measurement_timeout_.count() <= 0) {
    throw std::runtime_error("bullet_speed_measurement_timeout_ms must be positive");
  }
  const auto command_topic = tools::read<std::string>(yaml, "command_topic");
  const auto feedback_topic = tools::read<std::string>(yaml, "feedback_topic");
  const auto shoot_status_topic = tools::read<std::string>(yaml, "shoot_status_topic");

  context_ = std::make_shared<rclcpp::Context>();
  context_->init(0, nullptr);
  rclcpp::NodeOptions node_options;
  node_options.context(context_);
  node_ = std::make_shared<rclcpp::Node>("hero_ul_gimbal_bridge_client", node_options);

  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context_;
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  // A diagnostic client never advertises a command topic, even during shutdown.
  if (!receive_only) {
    command_pub_ = node_->create_publisher<ul_bcp_msgs::msg::GimbalCommand>(
      command_topic, rclcpp::QoS(20));
  }
  feedback_sub_ = node_->create_subscription<ul_bcp_msgs::msg::GimbalFeedback>(
    feedback_topic, rclcpp::QoS(20),
    [this](ul_bcp_msgs::msg::GimbalFeedback::ConstSharedPtr message) {
      on_feedback(*message);
    });
  shoot_status_sub_ = node_->create_subscription<ul_bcp_msgs::msg::ShootStatus>(
    shoot_status_topic, rclcpp::QoS(20),
    [this](ul_bcp_msgs::msg::ShootStatus::ConstSharedPtr message) {
      on_shoot_status(*message);
    });

  state_ = {0.0F, 0.0F, 0.0F, 0.0F, 0.0F,
    static_cast<float>(default_bullet_speed_mps_), 0};
  const auto now = std::chrono::steady_clock::now();
  last_feedback_time_ = now - feedback_timeout_ * 2;
  last_shoot_status_time_ = now - shoot_status_timeout_ * 2;
  orientation_queue_.push({Eigen::Quaterniond::Identity(), now});

  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() {executor_->spin();});
  tools::logger()->info(
    "[GimbalBridgeClient] ROS2 transport active; fallback bullet speed={:.3f} m/s, "
    "launcher_installed={}, require_can_fire={}",
    default_bullet_speed_mps_, launcher_installed_ ? "true" : "false",
    require_can_fire_ ? "true" : "false");
}

GimbalBridgeClient::~GimbalBridgeClient()
{
  send(false, false, 0.0F, 0.0F, 0.0F, 0.0F);
  quit_ = true;
  executor_->cancel();
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  if (node_) {
    executor_->remove_node(node_);
    node_.reset();
  }
  executor_.reset();
  if (context_ && context_->is_valid()) {
    context_->shutdown("GimbalBridgeClient destroyed");
  }
  context_.reset();
}

GimbalMode GimbalBridgeClient::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!feedback_fresh_locked(std::chrono::steady_clock::now())) {
    return GimbalMode::IDLE;
  }
  return mode_;
}

GimbalState GimbalBridgeClient::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string GimbalBridgeClient::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE: return "IDLE";
    case GimbalMode::AUTO_AIM: return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF: return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF: return "BIG_BUFF";
    default: return "INVALID";
  }
}

Eigen::Quaterniond GimbalBridgeClient::q(std::chrono::steady_clock::time_point t)
{
  while (true) {
    if (orientation_queue_.empty()) {
      return Eigen::Quaterniond::Identity();
    }
    const auto [q_a, t_a] = orientation_queue_.pop();
    if(pd::active) pd::row["rx_a_ns"]=pd::ns(t_a);
    if(pd::active) pd::row["rx_b_ns"]=nullptr;
    if(pd::active) pd::row["q_source"]="single";
    if (orientation_queue_.empty()) {
      return q_a;
    }
    const auto [q_b, t_b] = orientation_queue_.front();
    if(pd::active) pd::row["rx_b_ns"]=pd::ns(t_b);
    if (t <= t_a) {
      if(pd::active) pd::row["q_source"]="before";
      return q_a;
    }
    if (t <= t_b) {
      // This branch ensures t_a < t <= t_b. Use forward steady-clock durations.
      const double interval = std::chrono::duration<double>(t_b - t_a).count();
      const double elapsed = std::chrono::duration<double>(t - t_a).count();
      const double ratio = std::clamp(elapsed / interval, 0.0, 1.0);
      if(pd::active) pd::row["q_source"]="bracket";
      if(pd::active) pd::row["ratio_used"]=ratio;
      if(pd::active) pd::row["ratio_time"]=t_b>t_a ? double(pd::ns(t)-pd::ns(t_a))/(pd::ns(t_b)-pd::ns(t_a)) : 0.;
      return q_a.slerp(ratio, q_b).normalized();
    }
  }
}

void GimbalBridgeClient::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch,
  bool spin_target, std::uint64_t frame_id)
{
  if (!command_pub_) {
    return;
  }
  ul_bcp_msgs::msg::GimbalCommand message;
  message.stamp = node_->now();
  bool feedback_fresh = false;
  bool can_fire_permitted = false;
  bool launcher_installed = false;
  double current_continuous_yaw = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    feedback_fresh = feedback_fresh_locked(now);
    can_fire_permitted = can_fire_permitted_locked(now);
    launcher_installed = launcher_installed_;
    current_continuous_yaw = state_.yaw;
  }
  const auto continuous_target = ul_bcp::GimbalAngleAdapter::nearest_equivalent_angle(
    yaw, current_continuous_yaw);
  message.spin_target = false;
  if (!control || !feedback_fresh || !continuous_target) {
    message.vision_mode = ul_bcp_msgs::msg::GimbalCommand::MODE_IDLE;
    message.yaw = 0.0;
    message.yaw_velocity = 0.0;
    message.yaw_acceleration = 0.0;
    message.pitch = 0.0;
  } else if (fire) {
    // 视觉侧约定：有有效目标且 can_fire==1（实车 require_can_fire=true）才发 mode=2；
    // can_fire==0/状态不可信或过期时保持目标角并把 mode 降为 1（继续跟踪、不请求开火），
    // 不要发 mode=0。最终是否击发由 H723 决定。
    if (!launcher_installed_) {
      message.vision_mode = ul_bcp_msgs::msg::GimbalCommand::MODE_AIM;
      std::lock_guard<std::mutex> lock(mutex_);
      ++blocked_launcher_not_installed_;
    } else if (can_fire_permitted || !require_can_fire_) {
      message.vision_mode = ul_bcp_msgs::msg::GimbalCommand::MODE_AIM_AND_REQUEST_FIRE;
      std::lock_guard<std::mutex> lock(mutex_);
      ++client_fire_requests_;
    } else {
      message.vision_mode = ul_bcp_msgs::msg::GimbalCommand::MODE_AIM;
      std::lock_guard<std::mutex> lock(mutex_);
      ++blocked_can_fire_;
    }
  } else {
    message.vision_mode = ul_bcp_msgs::msg::GimbalCommand::MODE_AIM;
  }
  if (message.vision_mode != ul_bcp_msgs::msg::GimbalCommand::MODE_IDLE) {
    message.spin_target = spin_target;
    message.yaw = *continuous_target;
    message.yaw_velocity = yaw_vel;
    message.yaw_acceleration = yaw_acc;
    message.pitch = pitch;
  }

  command_pub_->publish(message);
  const auto tx_time = std::chrono::steady_clock::now();
  const auto tx_mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    tx_time.time_since_epoch()).count();

  tools::ul::CommandTxSample sample;
  std::function<void(const tools::ul::CommandTxSample &)> callback;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.tx_frames++;
    stats_.last_tx_time_us = now_us();

    sample.mono_ns = tx_mono_ns;
    sample.seq = ++tx_seq_;
    if (has_tx_sample_) {
      sample.interval_ms = std::chrono::duration<double, std::milli>(
        tx_time - last_tx_sample_time_).count();
    }
    last_tx_sample_time_ = tx_time;
    has_tx_sample_ = true;
    sample.vision_mode = message.vision_mode;
    sample.spin_target = message.spin_target;
    sample.yaw_rad = message.yaw;
    sample.yaw_velocity_rad_s = message.yaw_velocity;
    sample.yaw_acceleration_rad_s2 = message.yaw_acceleration;
    sample.pitch_rad = message.pitch;
    sample.control_requested = control;
    sample.fire_requested = fire;
    sample.can_fire_permitted = can_fire_permitted;
    sample.launcher_installed = launcher_installed;
    sample.frame_id = frame_id != 0 ? frame_id : current_frame_id_.load();

    if (has_last_vision_mode_ && last_vision_mode_ != sample.vision_mode) {
      ++comm_snapshot_.vision_mode_changes;
    }
    has_last_vision_mode_ = true;
    last_vision_mode_ = sample.vision_mode;

    comm_snapshot_.has_tx_0x22 = true;
    comm_snapshot_.tx_0x22_interval_ms = sample.interval_ms;
    comm_snapshot_.tx_0x22_mode = sample.vision_mode;
    comm_snapshot_.tx_0x22_count = sample.seq;
    callback = callbacks_.on_command_tx;
  }
  if (callback) callback(sample);
}

GimbalStats GimbalBridgeClient::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

void GimbalBridgeClient::set_comm_callbacks(tools::ul::CommCallbacks callbacks)
{
  std::lock_guard<std::mutex> lock(mutex_);
  callbacks_ = std::move(callbacks);
}

void GimbalBridgeClient::set_current_frame_id(std::uint64_t frame_id)
{
  current_frame_id_.store(frame_id, std::memory_order_relaxed);
}

tools::ul::CommSnapshot GimbalBridgeClient::comm_telemetry() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return comm_snapshot_;
}

bool GimbalBridgeClient::is_gimbal_alive() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return feedback_fresh_locked(std::chrono::steady_clock::now());
}

void GimbalBridgeClient::on_feedback(const ul_bcp_msgs::msg::GimbalFeedback & message)
{
  const auto receive_time = std::chrono::steady_clock::now();
  const auto mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    receive_time.time_since_epoch()).count();

  auto emit = [&](bool accepted, bool online, bool update_interval) {
    tools::ul::FeedbackRxSample sample;
    std::function<void(const tools::ul::FeedbackRxSample &)> callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sample.mono_ns = mono_ns;
      sample.ros_stamp_ns=rclcpp::Time(message.stamp).nanoseconds();
      sample.ros_received_ns=node_->now().nanoseconds();
      sample.seq = ++rx23_seq_;
      double interval_ms = -1.0;
      if (update_interval && has_rx23_sample_) {
        interval_ms = std::chrono::duration<double, std::milli>(
          receive_time - last_rx23_sample_time_).count();
      }
      if (update_interval) {
        last_rx23_sample_time_ = receive_time;
        has_rx23_sample_ = true;
      }
      sample.interval_ms = interval_ms;
      sample.accepted = accepted;
      sample.online = online;
      sample.gimbal_mode = message.gimbal_mode;
      sample.yaw_rad = message.yaw;
      sample.pitch_rad = message.pitch;
      sample.yaw_velocity_rad_s = message.yaw_velocity;
      sample.yaw_acceleration_rad_s2 = message.yaw_acceleration;
      sample.frame_id = current_frame_id_.load(std::memory_order_relaxed);

      if (accepted) {
        if (has_last_gimbal_mode_sample_ &&
          last_gimbal_mode_sample_ != sample.gimbal_mode)
        {
          ++comm_snapshot_.gimbal_mode_changes;
        }
        has_last_gimbal_mode_sample_ = true;
        last_gimbal_mode_sample_ = sample.gimbal_mode;

        comm_snapshot_.has_rx_0x23 = true;
        comm_snapshot_.rx_0x23_interval_ms = interval_ms;
        comm_snapshot_.gimbal_mode_raw = sample.gimbal_mode;
        comm_snapshot_.rx_0x23_count = sample.seq;
      }
      callback = callbacks_.on_feedback_rx;
    }
    if (callback) callback(sample);
  };

  if (!message.online) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      feedback_online_ = false;
      valid_feedback_samples_ = 0;
      mode_ = GimbalMode::IDLE;
    }
    emit(false, false, false);
    return;
  }
  const auto stamp_age = node_->now() - rclcpp::Time(message.stamp);
  const bool finite = std::isfinite(message.yaw) && std::isfinite(message.pitch) &&
    std::isfinite(message.yaw_velocity) && std::isfinite(message.yaw_acceleration);
  if (!finite || stamp_age.nanoseconds() < -50000000LL ||
    stamp_age.nanoseconds() >
    std::chrono::duration_cast<std::chrono::nanoseconds>(feedback_timeout_).count() ||
    std::abs(message.pitch) > max_abs_pitch_rad_ ||
    std::abs(message.yaw_velocity) > max_abs_yaw_velocity_rad_s_ ||
    std::abs(message.yaw_acceleration) > max_abs_yaw_acceleration_rad_s2_)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      valid_feedback_samples_ = 0;
    }
    emit(false, true, false);
    return;
  }

  // (continuity check moved below)
  bool continuity_rejected = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double elapsed = has_accepted_yaw_ ?
      std::chrono::duration<double>(receive_time - last_feedback_time_).count() : 0.0;
    if (has_accepted_yaw_ && elapsed > 0.0 && elapsed <= continuity_check_max_gap_s_ &&
      std::abs(message.yaw - last_accepted_yaw_) >
      max_abs_yaw_velocity_rad_s_ * elapsed + max_yaw_jump_margin_rad_)
    {
      valid_feedback_samples_ = 0;
      continuity_rejected = true;
    } else {
      last_accepted_yaw_ = message.yaw;
      has_accepted_yaw_ = true;
    }
  }
  if (continuity_rejected) {
    emit(false, true, false);
    return;
  }

  // 逻辑 pitch 抬头为正，但本工程 Solver / tools::rotation_matrix 中 +Y 旋转会使
  // 云台前向轴向下转；因此“世界<-云台”四元数必须用 -pitch。历史 CBoard / Gimbal
  // 都在此处对反馈 pitch 取负。命令方向仍按抬头正下发，反馈方向只影响坐标变换，
  // 两者不能共用同一个符号。
  Eigen::AngleAxisd pitch_angle(-message.pitch, Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd yaw_angle(message.yaw, Eigen::Vector3d::UnitZ());
  pd::latest.store(pd::ns(receive_time));
  orientation_queue_.push({(yaw_angle * pitch_angle).normalized(), receive_time});

  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++valid_feedback_samples_;
    feedback_online_ = valid_feedback_samples_ >= feedback_recovery_samples_;
    last_feedback_time_ = receive_time;
    state_.yaw = static_cast<float>(message.yaw);
    state_.pitch = static_cast<float>(message.pitch);
    state_.yaw_vel = static_cast<float>(message.yaw_velocity);
    state_.yaw_acc = static_cast<float>(message.yaw_acceleration);
    state_.pitch_vel = 0.0F;
    switch (message.gimbal_mode) {
      case ul_bcp_msgs::msg::GimbalFeedback::MODE_AUTO_AIM:
        mode_ = GimbalMode::AUTO_AIM;
        break;
      case ul_bcp_msgs::msg::GimbalFeedback::MODE_SMALL_BUFF:
        mode_ = GimbalMode::SMALL_BUFF;
        break;
      case ul_bcp_msgs::msg::GimbalFeedback::MODE_BIG_BUFF:
        mode_ = GimbalMode::BIG_BUFF;
        break;
      default:
        mode_ = GimbalMode::IDLE;
        break;
    }
    stats_.rx_frames++;
    stats_.last_rx_time_us = now_us();
  }
  emit(true, true, true);
}

void GimbalBridgeClient::on_shoot_status(const ul_bcp_msgs::msg::ShootStatus & message)
{
  const auto now = std::chrono::steady_clock::now();
  const auto mono_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    now.time_since_epoch()).count();

  tools::ul::ShootStatusRxSample sample;
  std::function<void(const tools::ul::ShootStatusRxSample &)> callback;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // 状态帧时间：同时用于 can_fire 有效期判定和诊断
    last_shoot_status_time_ = now;
    shoot_status_trusted_ = message.trusted;
    shoot_can_fire_ = message.can_fire;
    launcher_state_ = message.launcher_state;
    // 测量时间戳与状态帧时间戳**完全分离**：
    //   * 只有 trusted && mmps>0 才刷新测量有效期；
    //   * mmps==0 不刷新（旧测量按自身时间自然过期）；
    //   * trusted==false（0x24 过期 / 串口断开 / 重连 / 未启用 0x24）清空缓存。
    bullet_speed_cache_.on_status_frame(message.trusted, message.bullet_speed_mmps, now);
    state_.bullet_speed = static_cast<float>(bullet_speed_status_locked(now).mps);

    sample.mono_ns = mono_ns;
    sample.seq = ++rx24_seq_;
    if (has_rx24_sample_) {
      sample.interval_ms = std::chrono::duration<double, std::milli>(
        now - last_rx24_sample_time_).count();
    }
    last_rx24_sample_time_ = now;
    has_rx24_sample_ = true;
    sample.trusted = message.trusted;
    sample.can_fire = message.can_fire;
    sample.reject_reason = message.reject_reason;
    sample.bullet_speed_mmps = message.bullet_speed_mmps;
    sample.launcher_state = message.launcher_state;
    sample.frame_id = current_frame_id_.load(std::memory_order_relaxed);

    if (has_last_reject_reason_ && last_reject_reason_ != sample.reject_reason) {
      ++comm_snapshot_.reject_reason_changes;
    }
    has_last_reject_reason_ = true;
    last_reject_reason_ = sample.reject_reason;

    if (has_last_can_fire_ && last_can_fire_ != sample.can_fire) {
      ++comm_snapshot_.can_fire_changes;
    }
    has_last_can_fire_ = true;
    last_can_fire_ = sample.can_fire;

    comm_snapshot_.has_rx_0x24 = true;
    comm_snapshot_.rx_0x24_interval_ms = sample.interval_ms;
    comm_snapshot_.shoot_trusted = sample.trusted;
    comm_snapshot_.shoot_can_fire = sample.can_fire;
    comm_snapshot_.shoot_reject_reason = sample.reject_reason;
    comm_snapshot_.shoot_bullet_speed_mmps = sample.bullet_speed_mmps;
    comm_snapshot_.shoot_launcher_state = sample.launcher_state;
    comm_snapshot_.rx_0x24_count = sample.seq;
    callback = callbacks_.on_shoot_status_rx;
  }
  if (callback) callback(sample);
}

BulletSpeedStatus GimbalBridgeClient::bullet_speed_status_locked(
  std::chrono::steady_clock::time_point now) const
{
  const double age = bullet_speed_cache_.age_s(now);
  const bool measured_fresh = shoot_status_trusted_ && bullet_speed_cache_.has_measurement() &&
    bullet_speed_cache_.fresh(
      now, std::chrono::duration<double>(bullet_measurement_timeout_).count());

  auto_aim::ul::BulletSpeedObservation observation;
  observation.measured_fresh = measured_fresh;
  observation.measured_mps = bullet_speed_cache_.measured_mps();
  observation.fixed_mps = fixed_bullet_speed_mps_;
  observation.fixed_trusted = fixed_bullet_speed_trusted_;
  observation.fallback_mps = default_bullet_speed_mps_;
  const auto resolution = auto_aim::ul::resolve_bullet_speed(observation);

  BulletSpeedStatus status;
  status.mps = resolution.mps;
  status.trusted = resolution.trusted;
  status.source = static_cast<int>(resolution.source);
  status.measured_fresh = measured_fresh;
  status.measured_age_s = age;
  return status;
}

BulletSpeedStatus GimbalBridgeClient::bullet_speed_status() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return bullet_speed_status_locked(std::chrono::steady_clock::now());
}

bool GimbalBridgeClient::launcher_installed() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return launcher_installed_;
}

ClientFireDiagnostics GimbalBridgeClient::fire_diagnostics() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = std::chrono::steady_clock::now();
  ClientFireDiagnostics diagnostics;
  diagnostics.launcher_installed = launcher_installed_;
  diagnostics.require_can_fire = require_can_fire_;
  diagnostics.client_fire_requests = client_fire_requests_;
  diagnostics.blocked_launcher_not_installed = blocked_launcher_not_installed_;
  diagnostics.blocked_can_fire = blocked_can_fire_;
  diagnostics.shoot_status_trusted = shoot_status_trusted_;
  diagnostics.shoot_status_age_s = std::chrono::duration<double>(
    now - last_shoot_status_time_).count();
  diagnostics.shoot_status_fresh =
    shoot_status_trusted_ && diagnostics.shoot_status_age_s >= 0.0 &&
    diagnostics.shoot_status_age_s <= std::chrono::duration<double>(shoot_status_timeout_).count();
  diagnostics.can_fire = can_fire_permitted_locked(now);
  diagnostics.launcher_state = launcher_state_;
  return diagnostics;
}

bool GimbalBridgeClient::can_fire_permitted_locked(
  std::chrono::steady_clock::time_point now) const
{
  if (!require_can_fire_) {
    return true;
  }
  if (!shoot_status_trusted_ || !shoot_can_fire_) {
    return false;
  }
  const auto age = now - last_shoot_status_time_;
  if (age < std::chrono::steady_clock::duration::zero() || age > shoot_status_timeout_) {
    return false;
  }
  return true;
}

bool GimbalBridgeClient::feedback_fresh_locked(
  std::chrono::steady_clock::time_point now) const
{
  return feedback_online_ && now - last_feedback_time_ <= feedback_timeout_;
}

}  // namespace io
