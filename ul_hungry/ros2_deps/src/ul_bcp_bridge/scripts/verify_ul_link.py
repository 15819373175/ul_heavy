#!/usr/bin/env python3
"""UL 通信层闭环验证（无需硬件，配合 virtual_h723.py 使用）。

验证链路：
  GimbalCommand(/ul/gimbal/command) -> 0x22 -> 虚拟 H723 -> 0x23
      -> GimbalFeedback(/ul/gimbal/feedback)          [角度闭环]
  Twist(/cmd_vel) -> 0x12 -> 虚拟 H723 -> 0x10
      -> TwistStamped(/ul/chassis/mcu_velocity_command) [底盘闭环回显]

单位约定（最容易踩的坑）：
  GimbalCommand / GimbalFeedback 的 yaw、pitch、yaw_velocity、yaw_acceleration
  全部是【弧度】；协议帧上的单位才是毫度（degree*1000）。

安全门（故意保留，用于证明链路不是裸穿）：
  - stamp 必须 > 0 且不超过 vision_command_max_age_ms，否则报
    "Rejected missing/stale ROS2 gimbal command"。
  - 相邻命令 yaw 跳变不得超过 max_abs_yaw_velocity*dt + max_yaw_jump_margin_deg，
    否则报 "Rejected unsafe gimbal command; adapter error=7"（kYawDiscontinuity）。
  - |pitch| 超过 max_abs_pitch_deg 时报 adapter error=4（kPitchOutOfRange）。

退出码 0 表示全部通过，非 0 表示有检查项失败。
"""
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from ul_bcp_msgs.msg import GimbalCommand, GimbalFeedback

TARGET_YAW_RAD = 0.1745    # 10°
TARGET_PITCH_RAD = 0.0873  # 5°
TARGET_LIN_X = 0.5
YAW_RAMP_RAD_S = 0.0436    # 2.5°/s，单步跳变远小于 5° 判据
PITCH_RAMP_RAD_S = 0.0218  # 1.25°/s
RAMP_SECONDS = 4.0
HOLD_SECONDS = 3.0
ANGLE_TOL = 0.02           # ≈1.1°，覆盖虚拟 MCU 的一阶跟随滞后
LIN_TOL = 0.01


class VerifyLink(Node):
    def __init__(self):
        super().__init__("verify_ul_link")
        self.pub_gimbal = self.create_publisher(GimbalCommand, "/ul/gimbal/command", 20)
        self.pub_vel = self.create_publisher(Twist, "/cmd_vel", 20)
        self.create_subscription(GimbalFeedback, "/ul/gimbal/feedback", self.on_fb, 20)
        self.create_subscription(
            TwistStamped, "/ul/chassis/mcu_velocity_command", self.on_mcu, 20)
        self.fb_yaw = None
        self.fb_pitch = None
        self.fb_mode = None
        self.fb_online = None
        self.fb_count = 0
        self.mcu_lin_x = None
        self.mcu_count = 0
        self.last_target = (0.0, 0.0)
        self.t0 = time.time()

    def on_fb(self, m):
        self.fb_yaw, self.fb_pitch = m.yaw, m.pitch
        self.fb_mode, self.fb_online = m.gimbal_mode, m.online
        self.fb_count += 1

    def on_mcu(self, m):
        self.mcu_lin_x = m.twist.linear.x
        self.mcu_count += 1

    def tick(self):
        elapsed = time.time() - self.t0
        target_yaw = min(TARGET_YAW_RAD, elapsed * YAW_RAMP_RAD_S)
        target_pitch = min(TARGET_PITCH_RAD, elapsed * PITCH_RAMP_RAD_S)
        if elapsed > RAMP_SECONDS:
            target_yaw, target_pitch = TARGET_YAW_RAD, TARGET_PITCH_RAD
        g = GimbalCommand()
        g.stamp = self.get_clock().now().to_msg()
        g.vision_mode = GimbalCommand.MODE_AIM
        g.yaw = target_yaw
        g.yaw_velocity = 0.0
        g.yaw_acceleration = 0.0
        g.pitch = target_pitch
        self.pub_gimbal.publish(g)

        t = Twist()
        t.linear.x = TARGET_LIN_X
        self.pub_vel.publish(t)
        self.last_target = (target_yaw, target_pitch)


def main():
    rclpy.init()
    node = VerifyLink()
    period = 0.02
    end = node.t0 + RAMP_SECONDS + HOLD_SECONDS
    next_tick = node.t0
    try:
        while time.time() < end:
            now = time.time()
            if now >= next_tick:
                node.tick()
                next_tick += period
            rclpy.spin_once(node, timeout_sec=0.005)
    except KeyboardInterrupt:
        pass

    checks = []
    if node.fb_count == 0:
        checks.append(("0x23 反馈到达", False, "未收到 /ul/gimbal/feedback"))
    else:
        checks.append(("0x23 反馈到达", True, f"{node.fb_count} 帧"))
        dy = abs(node.fb_yaw - TARGET_YAW_RAD)
        dp = abs(node.fb_pitch - TARGET_PITCH_RAD)
        checks.append(("0x22->0x23 yaw 闭环", dy < ANGLE_TOL,
                       f"反馈 {node.fb_yaw:.3f} rad / 目标 {TARGET_YAW_RAD:.3f} "
                       f"rad, 误差 {dy:.3f}"))
        checks.append(("0x22->0x23 pitch 闭环", dp < ANGLE_TOL,
                       f"反馈 {node.fb_pitch:.3f} rad / 目标 {TARGET_PITCH_RAD:.3f} "
                       f"rad, 误差 {dp:.3f}"))
        checks.append(("0x23 在线标志", bool(node.fb_online),
                       f"online={node.fb_online} gimbal_mode={node.fb_mode}"))
    if node.mcu_count == 0:
        checks.append(("0x10 命令回显到达", False,
                       "未收到 /ul/chassis/mcu_velocity_command"))
    else:
        dx = abs(node.mcu_lin_x - TARGET_LIN_X)
        checks.append(("0x12->0x10 底盘回显", dx < LIN_TOL,
                       f"回显 {node.mcu_lin_x:.3f} / 命令 {TARGET_LIN_X}, "
                       f"误差 {dx:.3f}"))

    print()
    print("=" * 62)
    print("UL 通信层闭环验证结果")
    print("=" * 62)
    ok = True
    for name, passed, detail in checks:
        print(f"  [{'PASS' if passed else 'FAIL'}] {name:<22} {detail}")
        ok = ok and passed
    print("=" * 62)
    print(f"总计: {'全部通过' if ok else '存在失败项'}")

    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
