from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/tmp/ul_h723"),
        DeclareLaunchArgument("auto_fire_enabled", default_value="false"),
        DeclareLaunchArgument("can_fire_hold_ms", default_value="250"),
        Node(
            package="ul_bcp_bridge",
            executable="ul_bcp_bridge_node",
            name="ul_bcp_bridge",
            output="screen",
            parameters=[{
                "serial_port": LaunchConfiguration("serial_port"),
                "baud_rate": 115200,
                "provisional_0x24_enabled": True,
                "auto_fire_enabled": LaunchConfiguration("auto_fire_enabled"),
                "can_fire_hold_ms": LaunchConfiguration("can_fire_hold_ms"),
                "enable_arm_protocol": False,
                "send_queue_capacity": 64,
                "chassis_timeout_ms": 200,
                "chassis_output_rate_hz": 50.0,
                "mux.navigation.enabled": True,
                "mux.navigation.priority": 10,
                "mux.navigation.timeout_ms": 200,
                "mux.voice.enabled": True,
                "mux.voice.priority": 20,
                "mux.voice.timeout_ms": 300,
                "mux.keyboard.enabled": True,
                "mux.keyboard.priority": 30,
                "mux.keyboard.timeout_ms": 200,
                "mux.switch_debounce_ms": 40,
                "mux.switch_stop_cycles": 1,
                "mux.max_abs_linear_x": 2.0,
                "mux.max_abs_linear_y": 2.0,
                "mux.max_abs_angular_z": 4.0,
                "odom.frame_id": "ul_odom_provisional",
                "odom.child_frame_id": "base_footprint",
                "odom.publish_tf": False,
                "imu.frame_id": "base_imu_link",
                "heartbeat.enabled": True,
                "heartbeat.period_ms": 100,
                "vision_timeout_ms": 150,
                "shoot_status_timeout_ms": 200,
                "gimbal_feedback_timeout_ms": 150,
                "vision_command_max_age_ms": 100,
                # 与硬件 launch 保持一致：逻辑 yaw/pitch 与协议方向相反。
                "yaw_sign": -1.0,
                "pitch_sign": 1.0,
                "yaw_zero_offset_deg": 0.0,
                "pitch_zero_offset_deg": 0.0,
                "max_abs_pitch_deg": 60.0,
                "max_abs_yaw_velocity_deg_s": 720.0,
                "max_abs_yaw_acceleration_deg_s2": 20000.0,
                "max_yaw_jump_margin_deg": 5.0,
                "continuity_check_max_gap_s": 0.2,
                "gimbal_feedback_recovery_samples": 2,
            }],
        ),
    ])
