from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    workspace = PathJoinSubstitution([EnvironmentVariable("HOME"), "sp_heavy_ul"])
    hero_root = PathJoinSubstitution([workspace, "hero_vision"])

    serial_port = LaunchConfiguration("serial_port")
    hero_executable = LaunchConfiguration("hero_executable")
    hero_config = LaunchConfiguration("hero_config")
    hero_ul_config = LaunchConfiguration("hero_ul_config")
    start_hero = LaunchConfiguration("start_hero")

    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("start_hero", default_value="true"),
        # Host auto-fire master switch. Default false; only pass true after the
        # full live-fire safety checklist has been completed.
        DeclareLaunchArgument(
            "auto_fire_enabled",
            default_value="false",
            description="Host auto-fire master switch (default false)",
        ),
        DeclareLaunchArgument(
            "can_fire_hold_ms",
            default_value="250",
            description="Validity window for a received 0x24 can_fire=1 (ms)",
        ),
        DeclareLaunchArgument(
            "provisional_0x24_enabled",
            default_value="true",
            description="Decode the 7-byte 0x24 status frame from H723",
        ),
        DeclareLaunchArgument(
            "bridge_fire_gate_enforced",
            default_value="false",
            description="Re-enable legacy Bridge-side FireGate downgrade (default: transparent mode=2 pass-through)",
        ),
        DeclareLaunchArgument(
            "hero_executable",
            default_value=PathJoinSubstitution([hero_root, "build", "standard_mpc_ul"]),
        ),
        DeclareLaunchArgument(
            "hero_config",
            default_value=PathJoinSubstitution([hero_root, "configs", "standard7.yaml"]),
        ),
        DeclareLaunchArgument(
            "hero_ul_config",
            default_value=PathJoinSubstitution([hero_root, "configs", "ul_bridge_client.yaml"]),
        ),
        Node(
            package="ul_bcp_bridge",
            executable="ul_bcp_bridge_node",
            name="ul_bcp_bridge",
            output="screen",
            parameters=[{
                "serial_port": serial_port,
                "baud_rate": 115200,
                # Decode MCU status by default; this does not enable fire forwarding.
                "provisional_0x24_enabled": ParameterValue(
                    LaunchConfiguration("provisional_0x24_enabled"), value_type=bool
                ),
                "auto_fire_enabled": ParameterValue(
                    LaunchConfiguration("auto_fire_enabled"), value_type=bool
                ),
                "can_fire_hold_ms": ParameterValue(
                    LaunchConfiguration("can_fire_hold_ms"), value_type=int
                ),
                "bridge_fire_gate_enforced": ParameterValue(
                    LaunchConfiguration("bridge_fire_gate_enforced"), value_type=bool
                ),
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
                "heartbeat.enabled": False,
                "heartbeat.period_ms": 100,
                "vision_timeout_ms": 150,
                "shoot_status_timeout_ms": 200,
                "gimbal_feedback_timeout_ms": 150,
                "vision_command_max_age_ms": 100,
                # 上位机逻辑 yaw/pitch 方向与下位机协议相反：下发与反馈解码
                # 统一翻转，保证闭环一致。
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
        ExecuteProcess(
            condition=IfCondition(start_hero),
            cmd=[
                hero_executable,
                hero_config,
                PythonExpression(["'--ul-config=' + r'", hero_ul_config, "'"]),
            ],
            output="screen",
        ),
    ])
