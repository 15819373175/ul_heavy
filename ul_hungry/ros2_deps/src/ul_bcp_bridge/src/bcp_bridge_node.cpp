#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "ul_bcp_msgs/msg/gimbal_command.hpp"
#include "ul_bcp_msgs/msg/gimbal_feedback.hpp"
#include "ul_bcp_msgs/msg/shoot_status.hpp"

#include "ul_bcp_bridge/bcp_codec.hpp"
#include "ul_bcp_bridge/chassis_control_mux.hpp"
#include "ul_bcp_bridge/chassis_data_adapter.hpp"
#include "ul_bcp_bridge/fire_gate.hpp"
#include "ul_bcp_bridge/gimbal_angle_adapter.hpp"
#include "ul_bcp_bridge/realtime_command_slots.hpp"
#include "ul_bcp_bridge/serial_port.hpp"

namespace ul_bcp
{

using namespace std::chrono_literals;

class BcpBridgeNode final : public rclcpp::Node
{
public:
  BcpBridgeNode()
  : Node("ul_bcp_bridge"), parser_(kEngineerAddress)
  {
    serial_device_ = declare_parameter<std::string>("serial_port", "/dev/ttyACM0");
    baud_rate_ = declare_parameter<int>("baud_rate", 115200);
    queue_capacity_ = static_cast<std::size_t>(
      std::max<int64_t>(1, declare_parameter<int64_t>("send_queue_capacity", 64)));
    const int legacy_chassis_timeout_ms =
      std::max<int64_t>(1, declare_parameter<int64_t>("chassis_timeout_ms", 200));
    vision_timeout_ = std::chrono::milliseconds(
      std::max<int64_t>(1, declare_parameter<int64_t>("vision_timeout_ms", 150)));
    shoot_status_timeout_ = std::chrono::milliseconds(
      std::max<int64_t>(1, declare_parameter<int64_t>("shoot_status_timeout_ms", 200)));
    gimbal_feedback_timeout_ = std::chrono::milliseconds(
      std::max<int64_t>(1, declare_parameter<int64_t>("gimbal_feedback_timeout_ms", 150)));
    vision_command_max_age_ = std::chrono::milliseconds(
      std::max<int64_t>(1, declare_parameter<int64_t>("vision_command_max_age_ms", 100)));
    reconnect_interval_ = std::chrono::milliseconds(
      std::max<int64_t>(100, declare_parameter<int64_t>("reconnect_interval_ms", 1000)));
    heartbeat_enabled_ = declare_parameter<bool>("heartbeat.enabled", false);
    heartbeat_period_ = std::chrono::milliseconds(
      std::max<int64_t>(20, declare_parameter<int64_t>("heartbeat.period_ms", 100)));

    ChassisMuxConfig mux_config;
    mux_config.navigation.enabled = declare_parameter<bool>("mux.navigation.enabled", true);
    mux_config.navigation.priority = declare_parameter<int>("mux.navigation.priority", 10);
    mux_config.navigation.timeout_s = declare_parameter<int>(
      "mux.navigation.timeout_ms", legacy_chassis_timeout_ms) / 1000.0;
    mux_config.voice.enabled = declare_parameter<bool>("mux.voice.enabled", true);
    mux_config.voice.priority = declare_parameter<int>("mux.voice.priority", 20);
    mux_config.voice.timeout_s = declare_parameter<int>("mux.voice.timeout_ms", 300) / 1000.0;
    mux_config.keyboard.enabled = declare_parameter<bool>("mux.keyboard.enabled", true);
    mux_config.keyboard.priority = declare_parameter<int>("mux.keyboard.priority", 30);
    mux_config.keyboard.timeout_s =
      declare_parameter<int>("mux.keyboard.timeout_ms", 200) / 1000.0;
    mux_config.switch_debounce_s =
      declare_parameter<int>("mux.switch_debounce_ms", 40) / 1000.0;
    mux_config.switch_stop_cycles = static_cast<std::size_t>(
      std::max<int64_t>(1, declare_parameter<int64_t>("mux.switch_stop_cycles", 1)));
    mux_config.max_abs_linear_x = declare_parameter<double>("mux.max_abs_linear_x", 2.0);
    mux_config.max_abs_linear_y = declare_parameter<double>("mux.max_abs_linear_y", 2.0);
    mux_config.max_abs_linear_z = declare_parameter<double>("mux.max_abs_linear_z", 0.0);
    mux_config.max_abs_angular_x = declare_parameter<double>("mux.max_abs_angular_x", 0.0);
    mux_config.max_abs_angular_y = declare_parameter<double>("mux.max_abs_angular_y", 0.0);
    mux_config.max_abs_angular_z = declare_parameter<double>("mux.max_abs_angular_z", 4.0);
    chassis_output_rate_hz_ = std::clamp(
      declare_parameter<double>("chassis_output_rate_hz", 50.0), 1.0, 200.0);
    chassis_mux_ = ChassisControlMux(mux_config);
    if (!chassis_mux_.valid_configuration()) {
      throw std::invalid_argument("invalid chassis mux timeout/limit parameters");
    }

    ChassisDataAdapterConfig chassis_data_config;
    chassis_data_config.odom_x_sign = declare_parameter<double>("odom.x_sign", 1.0);
    chassis_data_config.odom_y_sign = declare_parameter<double>("odom.y_sign", 1.0);
    chassis_data_config.odom_yaw_sign = declare_parameter<double>("odom.yaw_sign", 1.0);
    chassis_data_config.imu_roll_sign = declare_parameter<double>("imu.roll_sign", 1.0);
    chassis_data_config.imu_pitch_sign = declare_parameter<double>("imu.pitch_sign", 1.0);
    chassis_data_config.imu_yaw_sign = declare_parameter<double>("imu.yaw_sign", 1.0);
    chassis_data_config.imu_gyro_x_sign = declare_parameter<double>("imu.gyro_x_sign", 1.0);
    chassis_data_config.imu_gyro_y_sign = declare_parameter<double>("imu.gyro_y_sign", 1.0);
    chassis_data_config.imu_gyro_z_sign = declare_parameter<double>("imu.gyro_z_sign", 1.0);
    chassis_data_config.imu_accel_x_sign = declare_parameter<double>("imu.accel_x_sign", 1.0);
    chassis_data_config.imu_accel_y_sign = declare_parameter<double>("imu.accel_y_sign", 1.0);
    chassis_data_config.imu_accel_z_sign = declare_parameter<double>("imu.accel_z_sign", 1.0);
    chassis_data_config.max_abs_odom_linear_velocity =
      declare_parameter<double>("odom.max_abs_linear_velocity", 10.0);
    chassis_data_config.max_abs_odom_angular_velocity =
      declare_parameter<double>("odom.max_abs_angular_velocity", 20.0);
    chassis_data_config.max_abs_gyro_rad_s =
      declare_parameter<double>("imu.max_abs_gyro_rad_s", 40.0);
    chassis_data_config.max_abs_accel_mps2 =
      declare_parameter<double>("imu.max_abs_accel_mps2", 200.0);
    chassis_data_adapter_ = ChassisDataAdapter(chassis_data_config);
    if (!chassis_data_adapter_.valid_configuration()) {
      throw std::invalid_argument("invalid chassis odometry/IMU adapter parameters");
    }
    odom_frame_id_ = declare_parameter<std::string>("odom.frame_id", "ul_odom_provisional");
    base_frame_id_ = declare_parameter<std::string>("odom.child_frame_id", "base_footprint");
    imu_frame_id_ = declare_parameter<std::string>("imu.frame_id", "base_imu_link");
    publish_odom_tf_ = declare_parameter<bool>("odom.publish_tf", false);

    // ── 上位机自动开火总授权：**唯一**总闸，默认关闭 ──
    // auto_fire_enabled 是唯一正式授权；旧参数名 allow_fire_requests 只在
    // 新参数**未被显式设置**时作为迁移别名生效。
    // 若新参数被显式设为 false 而旧参数为 true（或反之），视为冲突 ->
    // fail-closed（保持关闭）并输出明确 ERROR 告警，绝不允许旧配置把关闭意图覆盖掉。
    const auto parameter_overrides =
      this->get_node_parameters_interface()->get_parameter_overrides();
    ul_bcp::AutoFireParamInput auto_fire_params;
    auto_fire_params.auto_fire_explicit = parameter_overrides.count("auto_fire_enabled") > 0;
    auto_fire_params.legacy_explicit = parameter_overrides.count("allow_fire_requests") > 0;
    auto_fire_params.auto_fire_param = declare_parameter<bool>("auto_fire_enabled", false);
    auto_fire_params.legacy_param = declare_parameter<bool>("allow_fire_requests", false);
    const auto auto_fire_decision =
      ul_bcp::resolve_auto_fire_authorization(auto_fire_params);
    auto_fire_enabled_ = auto_fire_decision.enabled;
    // 默认透明转发：0x22 的 vision_mode 由视觉按 0x24 can_fire 与自身开火门限调配，
    // Bridge 不再二次拒绝或降级 mode=2（否则会与下位机 can_fire 状态产生竞态）。
    // 设为 true 才恢复旧版 Bridge 本地 FireGate 复核，用于离线安全测试。
    bridge_fire_gate_enforced_ =
      declare_parameter<bool>("bridge_fire_gate_enforced", false);
    if (auto_fire_decision.conflict) {
      RCLCPP_ERROR(
        get_logger(),
        "Parameter conflict: auto_fire_enabled=%s but allow_fire_requests=%s. "
        "auto_fire_enabled is the single authoritative switch; host auto-fire is forced OFF "
        "(fail-closed). Remove the deprecated allow_fire_requests parameter.",
        auto_fire_params.auto_fire_param ? "true" : "false",
        auto_fire_params.legacy_param ? "true" : "false");
    } else if (auto_fire_decision.legacy_migrated) {
      RCLCPP_WARN(
        get_logger(),
        "allow_fire_requests is deprecated and is only used as a migration alias; "
        "effective auto_fire_enabled=%s. Please migrate to auto_fire_enabled.",
        auto_fire_enabled_ ? "true" : "false");
    }
    can_fire_hold_ = std::chrono::milliseconds(
      std::max<int64_t>(1, declare_parameter<int64_t>("can_fire_hold_ms", 250)));
    provisional_shoot_status_enabled_ =
      declare_parameter<bool>("provisional_0x24_enabled", false);
    const bool arm_protocol_enabled = declare_parameter<bool>("enable_arm_protocol", false);
    GimbalAdapterConfig gimbal_config;
    gimbal_config.yaw_sign = declare_parameter<double>("yaw_sign", 1.0);
    gimbal_config.pitch_sign = declare_parameter<double>("pitch_sign", -1.0);
    gimbal_config.yaw_zero_offset_rad = degrees_to_radians(
      declare_parameter<double>("yaw_zero_offset_deg", 0.0));
    gimbal_config.pitch_zero_offset_rad = degrees_to_radians(
      declare_parameter<double>("pitch_zero_offset_deg", 0.0));
    gimbal_config.max_abs_pitch_rad = degrees_to_radians(
      declare_parameter<double>("max_abs_pitch_deg", 60.0));
    gimbal_config.max_abs_yaw_velocity_rad_s = degrees_to_radians(
      declare_parameter<double>("max_abs_yaw_velocity_deg_s", 720.0));
    gimbal_config.max_abs_yaw_acceleration_rad_s2 = degrees_to_radians(
      declare_parameter<double>("max_abs_yaw_acceleration_deg_s2", 20000.0));
    gimbal_config.max_yaw_jump_margin_rad = degrees_to_radians(
      declare_parameter<double>("max_yaw_jump_margin_deg", 5.0));
    gimbal_config.continuity_check_max_gap_s =
      declare_parameter<double>("continuity_check_max_gap_s", 0.2);
    gimbal_feedback_recovery_samples_ = static_cast<std::size_t>(
      std::max<int64_t>(1, declare_parameter<int64_t>("gimbal_feedback_recovery_samples", 2)));
    gimbal_adapter_ = GimbalAngleAdapter(gimbal_config);
    if (!gimbal_adapter_.valid_configuration()) {
      throw std::invalid_argument("invalid gimbal coordinate/safety adapter parameters");
    }

    if (arm_protocol_enabled) {
      RCLCPP_WARN(
        get_logger(),
        "enable_arm_protocol was requested, but UC 0x20/0x21 adaptation is intentionally reserved only; "
        "no arm subscriptions will be created in UL mode");
    }
    if (!provisional_shoot_status_enabled_) {
      RCLCPP_WARN(
        get_logger(),
        "Provisional 0x24 decoding is disabled. Fire requests will remain denied until an entity "
        "firmware contract is explicitly enabled.");
    }
    if (!auto_fire_enabled_) {
      RCLCPP_INFO(
        get_logger(), "Host auto-fire master switch auto_fire_enabled is OFF (safe default)");
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Host auto-fire master switch is ON: 0x22 mode=2 will be forwarded while 0x24 can_fire "
        "stays valid (hold=%lld ms)",
        static_cast<long long>(can_fire_hold_.count()));
    }
    if (bridge_fire_gate_enforced_) {
      RCLCPP_WARN(
        get_logger(),
        "Bridge fire gate is ENFORCED for this run: mode=2 may be downgraded to mode=1 by the "
        "local gate. lower-board 0x24 can_fire is still the final firing authority.");
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Bridge fire gate is TRANSPARENT: 0x22 vision_mode (including mode=2) is forwarded to "
        "H723 unchanged; vision switches mode using 0x24 can_fire and H723 executes firing. "
        "auto_fire_enabled=%s is diagnostic only unless bridge_fire_gate_enforced:=true.",
        auto_fire_enabled_ ? "true" : "false");
    }
    RCLCPP_WARN(
      get_logger(),
      "BCP 0x11 is a provisional 24-byte contract. /ul/chassis/odometry is isolated and "
      "must not be used as measured/global navigation odometry before MCU confirmation.");
    if (publish_odom_tf_) {
      RCLCPP_WARN(
        get_logger(),
        "Provisional odometry TF publication is explicitly enabled; verify Point-LIO does not "
        "already own odom->base_footprint before use.");
    }

    gimbal_feedback_pub_ = create_publisher<ul_bcp_msgs::msg::GimbalFeedback>(
      "/ul/gimbal/feedback", rclcpp::QoS(20));
    shoot_status_pub_ = create_publisher<ul_bcp_msgs::msg::ShootStatus>(
      "/ul/shoot/status", rclcpp::QoS(20));
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/ul/bcp/diagnostics", rclcpp::QoS(10));
    odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      "/ul/chassis/odometry", rclcpp::QoS(20));
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
      "/ul/chassis/imu", rclcpp::QoS(50));
    chassis_command_feedback_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      "/ul/chassis/mcu_velocity_command", rclcpp::QoS(20));
    if (publish_odom_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    navigation_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(20),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        on_chassis_command(ChassisControlSource::kNavigation, *message);
      });
    voice_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/ul/chassis/voice_cmd_vel", rclcpp::QoS(20),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        on_chassis_command(ChassisControlSource::kVoice, *message);
      });
    keyboard_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/ul/chassis/keyboard_cmd_vel", rclcpp::QoS(20),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        on_chassis_command(ChassisControlSource::kKeyboard, *message);
      });
    gimbal_command_sub_ = create_subscription<ul_bcp_msgs::msg::GimbalCommand>(
      "/ul/gimbal/command", rclcpp::QoS(20),
      [this](ul_bcp_msgs::msg::GimbalCommand::ConstSharedPtr message) {
        on_gimbal_command(*message);
      });

    const auto now = std::chrono::steady_clock::now();
    last_connect_attempt_ = now - reconnect_interval_;
    last_vision_command_ = now;
    last_shoot_status_steady_ = now - shoot_status_timeout_ * 2;
    last_gimbal_feedback_steady_ = now - gimbal_feedback_timeout_ * 2;

    io_timer_ = create_wall_timer(2ms, [this]() {io_tick();});
    const auto chassis_period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(1.0 / chassis_output_rate_hz_));
    chassis_timer_ = create_wall_timer(
      std::max(1ms, chassis_period), [this]() {chassis_output_tick();});
    if (heartbeat_enabled_) {
      heartbeat_timer_ = create_wall_timer(heartbeat_period_, [this]() {
          heartbeat_value_ ^= 1U;
          enqueue(Codec::encode_heartbeat(heartbeat_value_));
          ++heartbeats_queued_;
        });
      RCLCPP_WARN(
        get_logger(),
        "BCP 0xF0 transmit is enabled; successful writes are NOT treated as MCU online proof");
    }
    diagnostics_timer_ = create_wall_timer(1s, [this]() {publish_diagnostics();});
  }

  ~BcpBridgeNode() override
  {
    // Best effort only. The MCU must retain its own timeout and final interlock.
    if (serial_.is_open()) {
      serial_.write_all(Codec::encode_chassis_command(ChassisCommand{}));
      serial_.write_all(Codec::encode_vision_command(VisionCommand{}));
    }
  }

private:
  static double degrees_to_radians(double degrees)
  {
    return degrees * 3.14159265358979323846 / 180.0;
  }

  static double steady_seconds(std::chrono::steady_clock::time_point time)
  {
    return std::chrono::duration<double>(time.time_since_epoch()).count();
  }

  void on_chassis_command(
    ChassisControlSource source, const geometry_msgs::msg::Twist & message)
  {
    ChassisCommand command;
    command.linear_x = message.linear.x;
    command.linear_y = message.linear.y;
    command.linear_z = message.linear.z;
    command.angular_x = message.angular.x;
    command.angular_y = message.angular.y;
    command.angular_z = message.angular.z;
    if (!chassis_mux_.update(source, command, steady_seconds(std::chrono::steady_clock::now()))) {
      ++chassis_command_rejections_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected non-finite or disabled chassis input");
    }
  }

  void chassis_output_tick()
  {
    const auto decision = chassis_mux_.select(
      steady_seconds(std::chrono::steady_clock::now()));
    if (decision.owner != last_chassis_owner_) {
      ++chassis_owner_switches_;
      last_chassis_owner_ = decision.owner;
    }
    if (decision.input_was_limited) ++chassis_limited_commands_;
    if (!decision.valid_source && chassis_source_was_valid_) ++chassis_timeouts_;
    chassis_source_was_valid_ = decision.valid_source;

    // Every cycle produces a 0x12. With no valid owner this is an explicit
    // zero-speed safety command, not silence. It also replaces any unsent old value.
    set_chassis_latest(
      Codec::encode_chassis_command(decision.command), !decision.valid_source);
  }

  void on_gimbal_command(const ul_bcp_msgs::msg::GimbalCommand & message)
  {
    const rclcpp::Time command_stamp(message.stamp);
    const auto command_age = now() - command_stamp;
    if (command_stamp.nanoseconds() <= 0 ||
      command_age.nanoseconds() >
      std::chrono::duration_cast<std::chrono::nanoseconds>(vision_command_max_age_).count())
    {
      ++vision_command_rejections_;
      ++vision_stale_rejections_;
      set_vision_latest(Codec::encode_vision_command(VisionCommand{}), true);
      vision_idle_sent_ = true;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "Rejected missing/stale ROS2 gimbal command");
      return;
    }

    VisionMode requested_mode = VisionMode::kIdle;
    if (message.vision_mode == ul_bcp_msgs::msg::GimbalCommand::MODE_AIM) {
      requested_mode = VisionMode::kAim;
    } else if (
      message.vision_mode == ul_bcp_msgs::msg::GimbalCommand::MODE_AIM_AND_REQUEST_FIRE)
    {
      requested_mode = VisionMode::kAimAndRequestFire;
      ++vision_fire_requests_received_;
      if (bridge_fire_gate_enforced_) {
        const auto decision = current_fire_decision();
        if (!decision.allow_request) {
          requested_mode = VisionMode::kAim;
          ++fire_requests_rejected_;
          last_fire_reject_reason_ = decision.reason;
          switch (decision.reason) {
            case FireRejectReason::kHostFireDisabled:
            case FireRejectReason::kMcuRejected:
              ++vision_fire_blocked_by_can_fire_;
              break;
            case FireRejectReason::kStatusStale:
            case FireRejectReason::kStatusUntrusted:
            case FireRejectReason::kSerialOffline:
              ++vision_fire_blocked_by_stale_status_;
              break;
            default:
              ++vision_fire_blocked_by_can_fire_;
              break;
          }
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Fire request downgraded to aim-only; host gate reason=%u",
            static_cast<unsigned>(decision.reason));
        }
      }
    }

    LogicalGimbalCommand logical;
    logical.mode = requested_mode;
    logical.yaw = message.yaw;
    logical.yaw_velocity = message.yaw_velocity;
    logical.yaw_acceleration = message.yaw_acceleration;
    logical.pitch = message.pitch;
    logical.spin_target = message.spin_target && requested_mode != VisionMode::kIdle;
    const auto adapted = gimbal_adapter_.command_to_protocol(logical);
    if (!adapted.value) {
      ++vision_command_rejections_;
      ++vision_reject_by_reason_[static_cast<std::size_t>(adapted.error)];
      last_gimbal_adapter_error_ = adapted.error;
      if (requested_mode == VisionMode::kAimAndRequestFire) {
        // 运动控制数据本身不合法：不能只降级开火模式，必须走 IDLE 拒绝路径。
        ++vision_fire_blocked_by_invalid_command_;
      }
      set_vision_latest(Codec::encode_vision_command(VisionCommand{}), true);
      vision_idle_sent_ = true;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Rejected unsafe gimbal command; adapter error=%u",
        static_cast<unsigned>(adapted.error));
      return;
    }
    set_vision_latest(Codec::encode_vision_command(*adapted.value), false);
    last_vision_command_ = std::chrono::steady_clock::now();
    vision_idle_sent_ = false;
  }

  void enqueue(std::vector<std::uint8_t> frame)
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (send_queue_.size() >= queue_capacity_) {
      send_queue_.pop_front();
      ++tx_dropped_;
    }
    send_queue_.push_back(std::move(frame));
  }

  void set_chassis_latest(std::vector<std::uint8_t> frame, bool safety)
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (realtime_slots_.set(RealtimeChannel::kChassis, std::move(frame), safety) && safety) {
      ++safety_commands_queued_;
    }
  }

  void set_vision_latest(std::vector<std::uint8_t> frame, bool safety)
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (realtime_slots_.set(RealtimeChannel::kVision, std::move(frame), safety) && safety) {
      ++safety_commands_queued_;
    }
  }

  bool pop_frame(std::vector<std::uint8_t> & frame)
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (auto realtime = realtime_slots_.pop()) {
      frame = std::move(*realtime);
      return true;
    }
    if (send_queue_.empty()) {
      return false;
    }
    frame = std::move(send_queue_.front());
    send_queue_.pop_front();
    return true;
  }

  void clear_send_queue()
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    send_queue_.clear();
    realtime_slots_.clear();
  }

  void io_tick()
  {
    const auto now = std::chrono::steady_clock::now();
    if (!serial_.is_open()) {
      if (now - last_connect_attempt_ >= reconnect_interval_) {
        last_connect_attempt_ = now;
        if (serial_.open(serial_device_, baud_rate_)) {
          RCLCPP_INFO(get_logger(), "Exclusively opened BCP serial port %s", serial_device_.c_str());
          parser_.reset();
          previous_gimbal_feedback_.reset();
          valid_gimbal_feedback_samples_ = 0;
          shoot_status_received_ = false;
          shoot_status_stale_published_ = true;
          shoot_status_hold_.invalidate();  // 重连/新开串口：旧 can_fire 一律作废
          publish_shoot_status(false);
          clear_send_queue();
          vision_idle_sent_ = false;
          set_chassis_latest(Codec::encode_chassis_command(ChassisCommand{}), true);
          set_vision_latest(Codec::encode_vision_command(VisionCommand{}), true);
        } else {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 3000, "Serial open failed: %s",
            serial_.last_error().c_str());
        }
      }
      publish_offline_if_needed(now);
      return;
    }

    const auto bytes = serial_.read_available();
    if (!serial_.is_open()) {
      ++disconnects_;
      previous_gimbal_feedback_.reset();
      valid_gimbal_feedback_samples_ = 0;
      shoot_status_received_ = false;
      shoot_status_stale_published_ = true;
      shoot_status_hold_.invalidate();  // 串口断开：旧 can_fire 一律作废
      publish_shoot_status(false);
      clear_send_queue();
      publish_offline_if_needed(now);
      return;
    }
    if (!bytes.empty()) {
      for (const auto & frame : parser_.feed(bytes)) {
        handle_frame(frame, now);
      }
    }

    if (!vision_idle_sent_ && now - last_vision_command_ > vision_timeout_) {
      set_vision_latest(Codec::encode_vision_command(VisionCommand{}), true);
      vision_idle_sent_ = true;
      ++vision_timeouts_;
    }
    publish_untrusted_shoot_status_if_needed(now);
    publish_offline_if_needed(now);

    std::vector<std::uint8_t> frame;
    for (int sent = 0; sent < 8 && pop_frame(frame); ++sent) {
      // ── 写串口前最后一次许可复核 ──
      // 排队期间 H723 可能已经撤销 can_fire，或 0x24 已经超时。
      // 只有在**真正写出** mode=2 时才计入 forwarded / wire_fire_request。
      const auto fire_now = current_fire_decision();
      const bool allow_write_fire =
        !bridge_fire_gate_enforced_ || fire_now.allow_request;
      const auto action = recheck_fire_before_write(frame, allow_write_fire);
      switch (action) {
        case FireWriteAction::kReplacedByIdle:
          ++fire_write_idle_replacements_;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Queued 0x22 payload was invalid at write time; replaced with IDLE");
          break;
        case FireWriteAction::kDowngradedToAim:
          ++vision_fire_blocked_at_write_;
          last_fire_reject_reason_ = fire_now.reason;
          RCLCPP_DEBUG(
            get_logger(),
            "Queued mode=2 downgraded to mode=1 at write time; reason=%u",
            static_cast<unsigned>(fire_now.reason));
          break;
        case FireWriteAction::kPassThrough:
        default:
          // 这里不做任何计数：能否计入“成功转发”只由下方 write_all + 最终帧内容决定。
          break;
      }

      if (!serial_.write_all(frame)) {
        ++tx_errors_;
        ++disconnects_;
        shoot_status_hold_.invalidate();  // 写失败 -> 链接不可信，许可作废
        clear_send_queue();
        RCLCPP_ERROR(get_logger(), "Serial write failed: %s", serial_.last_error().c_str());
        break;
      }
      // ── 唯一权威计数 ──
      // 条件：通过写前 FireGate 复核（未被降级/替换）+ write_all 成功
      //       + 最终写出的帧仍然是 0x22 mode=2。
      // 写失败、被降级成 mode=1、被替换成 IDLE 的帧都不计入。
      // 注意：这只说明上位机成功写出了开火请求，绝不等于 H723 已经击发。
      if (ul_bcp::frame_is_fire_request(frame)) {
        ++wire_fire_requests_;
      }
      ++tx_frames_;
    }
  }

  void handle_frame(const Frame & frame, std::chrono::steady_clock::time_point now)
  {
    if (frame.id == kIdChassisCommandFeedback) {
      const auto value = Codec::decode_chassis_command_feedback(frame);
      if (!value) {
        ++payload_errors_;
        return;
      }
      geometry_msgs::msg::TwistStamped message;
      message.header.stamp = this->now();
      message.header.frame_id = base_frame_id_;
      message.twist.linear.x = value->velocity_x / 10000.0;
      message.twist.linear.y = value->velocity_y / 10000.0;
      message.twist.angular.z = value->angular_velocity / 10000.0;
      // This topic reports MCU-side command information. It is deliberately
      // not published as measured velocity or odometry.
      chassis_command_feedback_pub_->publish(message);
      ++rx_chassis_command_feedback_frames_;
      return;
    }

    if (frame.id == kIdDeviceError) {
      const auto error = Codec::decode_device_error(frame);
      if (!error) {
        ++payload_errors_;
        return;
      }
      last_device_error_ = *error;
      ++rx_device_error_frames_;
      return;
    }

    if (frame.id == kIdHeartbeat) {
      const auto heartbeat = Codec::decode_heartbeat(frame);
      if (!heartbeat) {
        ++payload_errors_;
        return;
      }
      last_heartbeat_value_ = *heartbeat;
      last_heartbeat_steady_ = now;
      heartbeat_received_ = true;
      ++rx_heartbeat_frames_;
      return;
    }

    if (frame.id == kIdChassisOdometry) {
      const auto raw = Codec::decode_chassis_odometry_provisional(frame);
      if (!raw) {
        ++payload_errors_;
        return;
      }
      const auto value = chassis_data_adapter_.odometry(*raw);
      if (!value) {
        ++payload_errors_;
        ++chassis_data_anomalies_;
        return;
      }
      const auto stamp = this->now();
      nav_msgs::msg::Odometry message;
      message.header.stamp = stamp;
      message.header.frame_id = odom_frame_id_;
      message.child_frame_id = base_frame_id_;
      message.pose.pose.position.x = value->position_x;
      message.pose.pose.position.y = value->position_y;
      message.pose.pose.orientation.x = value->orientation.x;
      message.pose.pose.orientation.y = value->orientation.y;
      message.pose.pose.orientation.z = value->orientation.z;
      message.pose.pose.orientation.w = value->orientation.w;
      message.twist.twist.linear.x = value->velocity_x;
      message.twist.twist.linear.y = value->velocity_y;
      message.twist.twist.angular.z = value->angular_velocity;
      // Covariance remains all-zero: the provisional MCU contract supplies no
      // defensible covariance. Do not invent precision.
      odometry_pub_->publish(message);
      if (tf_broadcaster_) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = odom_frame_id_;
        transform.child_frame_id = base_frame_id_;
        transform.transform.translation.x = value->position_x;
        transform.transform.translation.y = value->position_y;
        transform.transform.rotation = message.pose.pose.orientation;
        tf_broadcaster_->sendTransform(transform);
      }
      ++rx_odometry_frames_;
      last_odometry_steady_ = now;
      return;
    }

    if (frame.id == kIdChassisImu) {
      const auto raw = Codec::decode_chassis_imu(frame);
      if (!raw) {
        ++payload_errors_;
        return;
      }
      const auto value = chassis_data_adapter_.imu(*raw);
      if (!value) {
        ++payload_errors_;
        ++chassis_data_anomalies_;
        return;
      }
      sensor_msgs::msg::Imu message;
      message.header.stamp = this->now();
      message.header.frame_id = imu_frame_id_;
      message.orientation.x = value->orientation.x;
      message.orientation.y = value->orientation.y;
      message.orientation.z = value->orientation.z;
      message.orientation.w = value->orientation.w;
      // 0x13 gyroscope values are already rad/s after /10000 scaling.
      message.angular_velocity.x = value->gyro_x;
      message.angular_velocity.y = value->gyro_y;
      message.angular_velocity.z = value->gyro_z;
      message.linear_acceleration.x = value->accel_x;
      message.linear_acceleration.y = value->accel_y;
      message.linear_acceleration.z = value->accel_z;
      // All covariance arrays remain zero, which sensor_msgs/Imu defines as
      // covariance unknown. No fabricated accuracy is published.
      imu_pub_->publish(message);
      ++rx_imu_frames_;
      last_imu_steady_ = now;
      return;
    }

    if (frame.id == kIdGimbalFeedback) {
      const auto feedback = Codec::decode_gimbal_feedback(frame);
      if (!feedback) {
        ++payload_errors_;
        return;
      }
      const double elapsed_seconds = previous_gimbal_feedback_ ?
        std::chrono::duration<double>(now - last_gimbal_feedback_steady_).count() : 0.0;
      const auto adapted = gimbal_adapter_.feedback_from_protocol(
        *feedback, previous_gimbal_feedback_, elapsed_seconds);
      if (!adapted.value) {
        ++gimbal_feedback_anomalies_;
        valid_gimbal_feedback_samples_ = 0;
        last_gimbal_adapter_error_ = adapted.error;
        return;
      }
      previous_gimbal_feedback_ = *adapted.value;
      ++valid_gimbal_feedback_samples_;

      ul_bcp_msgs::msg::GimbalFeedback message;
      message.stamp = this->now();
      message.gimbal_mode = adapted.value->gimbal_mode;
      message.yaw = adapted.value->yaw;
      message.pitch = adapted.value->pitch;
      message.yaw_velocity = adapted.value->yaw_velocity;
      message.yaw_acceleration = adapted.value->yaw_acceleration;
      message.online = valid_gimbal_feedback_samples_ >= gimbal_feedback_recovery_samples_;
      gimbal_feedback_pub_->publish(message);
      last_feedback_message_ = message;
      last_gimbal_feedback_steady_ = now;
      feedback_offline_published_ = !message.online;
      ++rx_gimbal_frames_;
      return;
    }

    if (frame.id == kIdShootStatus) {
      if (!provisional_shoot_status_enabled_) {
        ++provisional_frames_ignored_;
        return;
      }
      const auto status = Codec::decode_shoot_status_provisional(frame);
      if (!status) {
        // 帧长错误 / can_fire 非法编码（非 0/1）/ launcher_state 非法枚举：
        // 一律按解码失败处理，不更新 last_shoot_status_，也不刷新 can_fire 有效期。
        ++payload_errors_;
        ++shoot_status_decode_rejections_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Rejected illegal 0x24 provisional payload; can_fire validity not refreshed");
        return;
      }
      last_shoot_status_ = *status;
      shoot_status_received_ = true;
      shoot_status_stale_published_ = false;
      last_shoot_status_steady_ = now;
      // 合法 0x24 才刷新 can_fire 有效期窗口
      shoot_status_hold_.on_valid_status(now);
      publish_shoot_status(true);
      ++rx_shoot_frames_;
      return;
    }

    if (frame.id == kIdGenericImu || frame.id == kIdKeyboardData ||
      frame.id == kIdRobotCommand || frame.id == kIdClientMapCommand ||
      frame.id == kIdVoiceControl || frame.id == kIdLegacyShooter ||
      frame.id == kIdManifoldControl || frame.id == kIdControlMode)
    {
      // Codec coverage is retained, but UL intentionally creates no business
      // callbacks for legacy keyboard/voice, shooter, manifold, referee or arm paths.
      ++compatibility_frames_ignored_;
      return;
    }

    // 0x20/0x21 remain reserved for a future UC adapter. UL deliberately has
    // no arm, gripper, MoveIt or Commander business callbacks here.
    ++unknown_id_frames_;
  }

  FireGateDecision current_fire_decision() const
  {
    const auto now = std::chrono::steady_clock::now();
    FireGateInput input;
    input.auto_fire_enabled = auto_fire_enabled_;
    input.serial_online = serial_.is_open();
    input.status_trusted = provisional_shoot_status_enabled_ && shoot_status_hold_.has_status();
    input.status_fresh = input.status_trusted && shoot_status_hold_.fresh(now, can_fire_hold_);
    input.mcu_can_fire = last_shoot_status_.can_fire;
    return evaluate_fire_gate(input);
  }

  void publish_shoot_status(bool trusted)
  {
    ul_bcp_msgs::msg::ShootStatus message;
    message.stamp = now();
    message.trusted = trusted;
    message.can_fire = trusted && last_shoot_status_.can_fire;
    message.reject_reason = last_shoot_status_.reject_reason;
    message.bullet_speed_mmps = last_shoot_status_.bullet_speed_mmps;
    message.launcher_state = static_cast<std::uint8_t>(last_shoot_status_.launcher_state);
    message.provisional_protocol = true;
    shoot_status_pub_->publish(message);
  }

  void publish_untrusted_shoot_status_if_needed(std::chrono::steady_clock::time_point now_steady)
  {
    if (shoot_status_received_ && !shoot_status_stale_published_ &&
      now_steady - last_shoot_status_steady_ > shoot_status_timeout_)
    {
      publish_shoot_status(false);
      shoot_status_stale_published_ = true;
    }
  }

  void publish_offline_if_needed(std::chrono::steady_clock::time_point now_steady)
  {
    if (!feedback_offline_published_ &&
      now_steady - last_gimbal_feedback_steady_ > gimbal_feedback_timeout_)
    {
      auto message = last_feedback_message_;
      message.stamp = now();
      message.online = false;
      gimbal_feedback_pub_->publish(message);
      feedback_offline_published_ = true;
    }
  }

  void publish_diagnostics()
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "UL unified BCP bridge";
    status.hardware_id = serial_device_;
    const auto fire = current_fire_decision();
    const bool feedback_fresh =
      std::chrono::steady_clock::now() - last_gimbal_feedback_steady_ <=
      gimbal_feedback_timeout_;
    if (!serial_.is_open()) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "serial disconnected";
    } else if (!feedback_fresh) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "serial open, gimbal feedback stale";
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "online";
    }

    auto add = [&status](const std::string & key, const auto & value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = key;
      item.value = std::to_string(value);
      status.values.push_back(std::move(item));
    };
    add("tx_frames", tx_frames_);
    add("tx_errors", tx_errors_);
    add("tx_dropped", tx_dropped_);
    add("rx_gimbal_frames", rx_gimbal_frames_);
    add("rx_shoot_frames", rx_shoot_frames_);
    add("rx_odometry_frames_provisional", rx_odometry_frames_);
    add("rx_imu_frames", rx_imu_frames_);
    add("rx_chassis_command_feedback_frames", rx_chassis_command_feedback_frames_);
    add("rx_device_error_frames", rx_device_error_frames_);
    add("rx_heartbeat_frames", rx_heartbeat_frames_);
    add("rx_checksum_errors", parser_.stats().checksum_errors);
    add("rx_length_errors", parser_.stats().length_errors);
    add("payload_errors", payload_errors_);
    add("disconnects", disconnects_);
    add("chassis_timeouts", chassis_timeouts_);
    add("chassis_command_rejections", chassis_command_rejections_);
    add("chassis_owner_switches", chassis_owner_switches_);
    add("chassis_limited_commands", chassis_limited_commands_);
    add("chassis_data_anomalies", chassis_data_anomalies_);
    add("chassis_mux_owner", static_cast<unsigned>(last_chassis_owner_));
    add("safety_commands_queued", safety_commands_queued_);
    add("vision_timeouts", vision_timeouts_);
    add("vision_command_rejections", vision_command_rejections_);
    add("vision_stale_rejections", vision_stale_rejections_);
    // 按 GimbalAdapterError 分类的真实计数（命令下发路径，不含反馈路径）
    add("vision_reject_none", vision_reject_by_reason_[0]);
    add("vision_reject_invalid_configuration", vision_reject_by_reason_[1]);
    add("vision_reject_non_finite", vision_reject_by_reason_[2]);
    add("vision_reject_invalid_mode", vision_reject_by_reason_[3]);
    add("vision_reject_pitch_out_of_range", vision_reject_by_reason_[4]);
    add("vision_reject_yaw_velocity_out_of_range", vision_reject_by_reason_[5]);
    add("vision_reject_yaw_acceleration_out_of_range", vision_reject_by_reason_[6]);
    add("vision_reject_yaw_discontinuity", vision_reject_by_reason_[7]);
    add("gimbal_feedback_anomalies", gimbal_feedback_anomalies_);
    add("gimbal_adapter_error", static_cast<unsigned>(last_gimbal_adapter_error_));
    add("fire_requests_forwarded", wire_fire_requests_);
    add("fire_requests_rejected", fire_requests_rejected_);
    // ── 逐层火控诊断（ROS2 请求 -> 串口写出）──
    add("vision_fire_requests_received", vision_fire_requests_received_);
    // 三个历史字段名统一映射到同一份“真实成功写出 mode=2”的计数。
    add("vision_fire_requests_forwarded", wire_fire_requests_);
    add("vision_fire_requests_blocked_by_can_fire", vision_fire_blocked_by_can_fire_);
    add("vision_fire_requests_blocked_by_stale_status", vision_fire_blocked_by_stale_status_);
    add("vision_fire_requests_blocked_by_invalid_command", vision_fire_blocked_by_invalid_command_);
    add("vision_fire_requests_blocked_at_write", vision_fire_blocked_at_write_);
    add("fire_write_idle_replacements", fire_write_idle_replacements_);
    add("wire_fire_requests", wire_fire_requests_);
    add("shoot_status_decode_rejections", shoot_status_decode_rejections_);
    add("auto_fire_enabled", auto_fire_enabled_ ? 1 : 0);
    add("can_fire_hold_ms", can_fire_hold_.count());
    add("can_fire_received", shoot_status_hold_.has_status() ? 1 : 0);
    add(
      "can_fire_fresh",
      shoot_status_hold_.fresh(std::chrono::steady_clock::now(), can_fire_hold_) ? 1 : 0);
    add("mcu_can_fire", last_shoot_status_.can_fire ? 1 : 0);
    add("launcher_state_diagnostic_only", static_cast<unsigned>(last_shoot_status_.launcher_state));
    add("fire_gate_reason", static_cast<unsigned>(fire.reason));
    add("bridge_fire_gate_enforced", bridge_fire_gate_enforced_ ? 1 : 0);
    add("bridge_fire_gate_transparent", bridge_fire_gate_enforced_ ? 0 : 1);
    add("provisional_0x24_enabled", provisional_shoot_status_enabled_ ? 1 : 0);
    add("provisional_0x11", 1);
    add("publish_odom_tf", publish_odom_tf_ ? 1 : 0);
    add("heartbeat_enabled", heartbeat_enabled_ ? 1 : 0);
    add("heartbeat_received", heartbeat_received_ ? 1 : 0);
    add("heartbeat_tx_does_not_imply_online", 1);
    add("heartbeats_queued", heartbeats_queued_);
    add("last_heartbeat_value", last_heartbeat_value_);
    add("last_device_error_level", last_device_error_.level);
    add("last_device_error_module", last_device_error_.module);
    add("last_device_error_code", last_device_error_.code);
    add("provisional_frames_ignored", provisional_frames_ignored_);
    add("compatibility_frames_ignored", compatibility_frames_ignored_);
    add("unknown_id_frames", unknown_id_frames_);
    array.status.push_back(std::move(status));
    diagnostics_pub_->publish(array);
  }

  SerialPort serial_;
  StreamParser parser_;
  std::string serial_device_;
  int baud_rate_{115200};
  std::size_t queue_capacity_{64};
  double chassis_output_rate_hz_{50.0};
  std::chrono::milliseconds vision_timeout_{150};
  std::chrono::milliseconds shoot_status_timeout_{200};
  std::chrono::milliseconds can_fire_hold_{250};
  std::chrono::milliseconds gimbal_feedback_timeout_{150};
  std::chrono::milliseconds vision_command_max_age_{100};
  std::chrono::milliseconds reconnect_interval_{1000};
  std::chrono::milliseconds heartbeat_period_{100};
  bool auto_fire_enabled_{false};
  bool bridge_fire_gate_enforced_{false};
  bool provisional_shoot_status_enabled_{false};
  bool heartbeat_enabled_{false};
  bool publish_odom_tf_{false};
  std::string odom_frame_id_{"ul_odom_provisional"};
  std::string base_frame_id_{"base_footprint"};
  std::string imu_frame_id_{"base_imu_link"};
  ChassisControlMux chassis_mux_{};
  ChassisDataAdapter chassis_data_adapter_{};
  ChassisControlSource last_chassis_owner_{ChassisControlSource::kNone};
  bool chassis_source_was_valid_{false};
  GimbalAngleAdapter gimbal_adapter_{};
  std::size_t gimbal_feedback_recovery_samples_{2};
  std::size_t valid_gimbal_feedback_samples_{0};
  std::optional<LogicalGimbalFeedback> previous_gimbal_feedback_;
  GimbalAdapterError last_gimbal_adapter_error_{GimbalAdapterError::kNone};

  std::mutex queue_mutex_;
  std::deque<std::vector<std::uint8_t>> send_queue_;
  RealtimeCommandSlots realtime_slots_;
  std::chrono::steady_clock::time_point last_connect_attempt_;
  std::chrono::steady_clock::time_point last_vision_command_;
  std::chrono::steady_clock::time_point last_shoot_status_steady_;
  std::chrono::steady_clock::time_point last_gimbal_feedback_steady_;
  std::chrono::steady_clock::time_point last_odometry_steady_;
  std::chrono::steady_clock::time_point last_imu_steady_;
  std::chrono::steady_clock::time_point last_heartbeat_steady_;
  bool vision_idle_sent_{false};
  bool feedback_offline_published_{false};
  bool shoot_status_received_{false};
  bool shoot_status_stale_published_{false};
  ShootStatus last_shoot_status_{};
  CanFireHoldWindow shoot_status_hold_{};
  ul_bcp_msgs::msg::GimbalFeedback last_feedback_message_{};
  FireRejectReason last_fire_reject_reason_{FireRejectReason::kStatusUntrusted};
  DeviceErrorRaw last_device_error_{};
  std::uint8_t heartbeat_value_{0};
  std::uint8_t last_heartbeat_value_{0};
  bool heartbeat_received_{false};

  std::uint64_t tx_frames_{0};
  std::uint64_t tx_errors_{0};
  std::uint64_t tx_dropped_{0};
  std::uint64_t rx_gimbal_frames_{0};
  std::uint64_t rx_shoot_frames_{0};
  std::uint64_t rx_odometry_frames_{0};
  std::uint64_t rx_imu_frames_{0};
  std::uint64_t rx_chassis_command_feedback_frames_{0};
  std::uint64_t rx_device_error_frames_{0};
  std::uint64_t rx_heartbeat_frames_{0};
  std::uint64_t payload_errors_{0};
  std::uint64_t disconnects_{0};
  std::uint64_t chassis_timeouts_{0};
  std::uint64_t chassis_command_rejections_{0};
  std::uint64_t chassis_owner_switches_{0};
  std::uint64_t chassis_limited_commands_{0};
  std::uint64_t chassis_data_anomalies_{0};
  std::uint64_t safety_commands_queued_{0};
  std::uint64_t heartbeats_queued_{0};
  std::uint64_t vision_timeouts_{0};
  std::uint64_t vision_command_rejections_{0};
  std::uint64_t vision_stale_rejections_{0};
  // 按 GimbalAdapterError 分类的命令拒绝计数（0=kNone ... 7=kYawDiscontinuity）
  std::array<std::uint64_t, 8> vision_reject_by_reason_{};
  std::uint64_t gimbal_feedback_anomalies_{0};
  std::uint64_t fire_requests_rejected_{0};    // 回调层拒绝（降级为 mode=1）
  // 逐层火控诊断（第 十 节要求）
  std::uint64_t vision_fire_requests_received_{0};        // ROS2 收到 mode=2
  std::uint64_t vision_fire_blocked_by_can_fire_{0};      // auto_fire 关闭 / can_fire=false
  std::uint64_t vision_fire_blocked_by_stale_status_{0};  // 0x24 未收到 / 过期 / 串口离线
  std::uint64_t vision_fire_blocked_by_invalid_command_{0};  // 运动控制数据不合法
  std::uint64_t vision_fire_blocked_at_write_{0};         // 入队后、写出前许可被撤销
  std::uint64_t fire_write_idle_replacements_{0};         // 队列帧不合法 -> IDLE
  // 唯一权威计数：通过写前复核 + write_all 成功 + 最终帧仍为 0x22 mode=2。
  // 旧字段 fire_requests_forwarded / vision_fire_requests_forwarded 只是它的别名。
  std::uint64_t wire_fire_requests_{0};
  std::uint64_t shoot_status_decode_rejections_{0};  // 0x24 非法编码/非法枚举被丢弃
  std::uint64_t provisional_frames_ignored_{0};
  std::uint64_t compatibility_frames_ignored_{0};
  std::uint64_t unknown_id_frames_{0};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr navigation_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr voice_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr keyboard_sub_;
  rclcpp::Subscription<ul_bcp_msgs::msg::GimbalCommand>::SharedPtr gimbal_command_sub_;
  rclcpp::Publisher<ul_bcp_msgs::msg::GimbalFeedback>::SharedPtr gimbal_feedback_pub_;
  rclcpp::Publisher<ul_bcp_msgs::msg::ShootStatus>::SharedPtr shoot_status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr
    chassis_command_feedback_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr io_timer_;
  rclcpp::TimerBase::SharedPtr chassis_timer_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace ul_bcp

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ul_bcp::BcpBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
