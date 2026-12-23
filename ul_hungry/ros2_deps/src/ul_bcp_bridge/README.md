# RoboMaster 2027 UL unified BCP bridge

`ul_bcp_bridge` is the only process allowed to own the H723 USB CDC device in UL mode.
The legacy Python `bcp_core` must not run at the same time.

## Data paths

- `/cmd_vel`, `/ul/chassis/voice_cmd_vel` and `/ul/chassis/keyboard_cmd_vel` -> control
  mux -> BCP `0x12` (original engineer field order, scale and signs). Legacy `0x14` and
  `0x38` are codec/test-only and are never sent by the UL bridge.
- provisional BCP `0x11` -> `/ul/chassis/odometry` (not `/odom`).
- BCP `0x13` -> `/ul/chassis/imu`; gyro fields are already rad/s after `/10000`.
- BCP `0x10` -> `/ul/chassis/mcu_velocity_command`; this is MCU command information,
  not measured chassis velocity.
- `/ul/gimbal/command` -> BCP `0x22`.
- BCP `0x23` -> `/ul/gimbal/feedback`.
- provisional BCP `0x24` -> `/ul/shoot/status`.
- bridge health -> `/ul/bcp/diagnostics`.

The codec and coordinate adapter are intentionally separate. `yaw_sign`, `pitch_sign`,
`yaw_zero_offset_deg` and `pitch_zero_offset_deg` belong to the ROS2 bridge adapter.
Continuous accumulated yaw is never wrapped or rejected at 360 degrees.

## Safety defaults

- `auto_fire_enabled=false`（旧名 `allow_fire_requests` 仍作为别名接受，二者取“或”，
  只存在一个有效总闸）。
- `can_fire_hold_ms=250`：0x24 合法状态的有效期，超窗即撤销许可；串口断开 / 重连 /
  写失败会立即清除旧许可。`can_fire=0`、状态不可信或过期时，Bridge 只把 `mode=2`
  降级为 `mode=1` 并保留目标角，不会停发 0x22 或改发 mode=0。
- hardware/system launch: `provisional_0x24_enabled=true`; this only enables status decoding.
  `auto_fire_enabled=false` remains the independent safe default.
- stale or missing 0x24 always denies mode=2.
- `launcher_state` / 摩擦轮 / 热量 / 第一发确认 **不再** 在 Bridge 重复判断：
  这些应由 H723 在生成 `can_fire` 时综合处理。
- mode=2 在真正写串口前会再做一次许可复核；若此时许可已撤销，帧降级为 mode=1。
- the chassis mux has per-source enable, priority and timeout plus limiting, debounce and
  a zero-speed switch cycle. With no valid source it continuously sends zero 0x12 frames.
- 0x12/0x22 use latest-value slots; safety zero/idle frames preempt unsent normal values.
- vision timeout sends mode=0.
- provisional 0x11 publishes only on `/ul/chassis/odometry`; `odom.publish_tf=false` by
  default, so it cannot contend with Point-LIO for `/odom` or `odom -> base_footprint`.
- heartbeat TX is disabled by default. A successful 0xF0 write is never treated as proof
  that the MCU is online.
- the virtual H723 cannot actuate hardware and reports `can_fire=false` unless explicitly
  launched with `--allow-fire-permit`.

## Ubuntu 22.04 / ROS2 Humble build

```bash
cd ~/sp_heavy_ul/engineer_up
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select ul_bcp_msgs ul_bcp_bridge
source install/setup.bash

cd ~/sp_heavy_ul/hero_vision
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target standard_mpc standard_mpc_ul -j"$(nproc)"
```

The hero build must be configured after sourcing `engineer_up/install/setup.bash`, otherwise
`ul_bcp_msgs` is not discoverable and only the original serial `standard_mpc` is built.

## Environment-independent codec tests

```bash
cmake -S engineer_up/src/rm_communication/ul_bcp_bridge \
  -B engineer_up/src/rm_communication/ul_bcp_bridge/build_codec \
  -DUL_BCP_BUILD_ROS2=OFF -DUL_BCP_BUILD_TESTS=ON
cmake --build engineer_up/src/rm_communication/ul_bcp_bridge/build_codec -j"$(nproc)"
ctest --test-dir engineer_up/src/rm_communication/ul_bcp_bridge/build_codec \
  --output-on-failure
```

## One-command link self-check (no hardware)

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/sp_heavy_ul/engineer_up/install/setup.bash
ros2 run ul_bcp_bridge verify_ul_link.sh
```

It brings up the virtual H723 on a private PTY (`/tmp/ul_h723_verify`) plus the
bridge, then asserts a full round trip through the real codec:

| check | proves |
| --- | --- |
| `0x23` feedback arrives | serial RX -> frame parse -> `/ul/gimbal/feedback` |
| `0x22 -> 0x23` yaw closed loop | command encode -> MCU -> feedback decode -> adapter |
| `0x22 -> 0x23` pitch closed loop | pitch sign/offset path |
| `0x23` online flag | `GimbalFeedback.online` mapping |
| `0x12 -> 0x10` chassis echo | chassis mux -> `0x12` -> MCU -> `0x10` -> `mcu_velocity_command` |

Exit code `0` means every row passed. The script also reports how many commands
were rejected by the safety gates; a healthy run shows `0/0/0`.

Fault injection is passed straight through to the virtual MCU:

```bash
ros2 run ul_bcp_bridge verify_ul_link.sh --corrupt-rate 0.05
ros2 run ul_bcp_bridge verify_ul_link.sh --drop-rate 0.1
ros2 run ul_bcp_bridge verify_ul_link.sh --silence-every 5 --silence-duration 1
```

After a fault-injection run the gate counters are expected to move; the closed
loop rows should still pass because the bridge must recover.

### Units and gates that a client must respect

- `GimbalCommand` and `GimbalFeedback` carry **radians** (`yaw`, `pitch`,
  `yaw_velocity`, `yaw_acceleration`). Only the wire frames use millidegrees.
  Sending degrees produces `adapter error=4` (`kPitchOutOfRange`).
- The ROS2 client requests `vision_mode=2` only while `launcher_installed` is true
  and the latest `ShootStatus` is trusted, fresh, and reports `can_fire=true`.
  When `can_fire=false` (or status is stale/untrusted) it keeps sending the target
  with `vision_mode=1`; the bridge still performs the final gate and write-time
  recheck before any `mode=2` reaches the serial port.
- `GimbalCommand.stamp` must be non-zero and younger than
  `vision_command_max_age_ms`, otherwise the bridge logs
  `Rejected missing/stale ROS2 gimbal command`. `ros2 topic pub --once` leaves
  `stamp=0` and is therefore always rejected; use a real node or set the stamp.
- Adjacent `yaw` targets must not jump more than
  `max_abs_yaw_velocity * dt + max_yaw_jump_margin_deg`; a step larger than the
  margin yields `adapter error=7` (`kYawDiscontinuity`). Ramp instead of stepping.
- `/ul/chassis/mcu_velocity_command` is `geometry_msgs/TwistStamped`, not `Twist`.

## Virtual H723 integration

Terminal 1:

```bash
cd ~/sp_heavy_ul/engineer_up
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run ul_bcp_bridge virtual_h723.py \
  --symlink /tmp/ul_h723 --feedback-rate 100 --gimbal-mode 1
```

Terminal 2:

```bash
cd ~/sp_heavy_ul/engineer_up
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ul_bcp_bridge ul_virtual_bridge.launch.py serial_port:=/tmp/ul_h723
```

Terminal 3:

```bash
cd ~/sp_heavy_ul/hero_vision
source /opt/ros/humble/setup.bash
source ../engineer_up/install/setup.bash
./build/standard_mpc_ul configs/standard7.yaml \
  --ul-config=configs/ul_bridge_client.yaml
```

To test the mode=2 request path without hardware, all three explicit virtual-only switches
must be enabled:

```bash
# Terminal 1 adds: --allow-fire-permit
# Terminal 2 adds: auto_fire_enabled:=true
# Terminal 3 uses: --ul-config=configs/ul_bridge_client_virtual_fire.yaml --forward-fire=1
```

No physical firing device may be connected during that test. The virtual H723 merely
counts mode=2 frames; `actual_fire` is unknown without a real MCU execution report.

Fault injection examples:

```bash
ros2 run ul_bcp_bridge virtual_h723.py --symlink /tmp/ul_h723 \
  --drop-rate 0.1 --corrupt-rate 0.05

ros2 run ul_bcp_bridge virtual_h723.py --symlink /tmp/ul_h723 \
  --silence-every 5 --silence-duration 1
```

## Entity UL start (safe, no fire request)

```bash
cd ~/sp_heavy_ul/engineer_up
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ul_bcp_bridge ul_system.launch.py serial_port:=/dev/ttyACM0
```

This launch does not start MoveIt, Commander, arm or gripper nodes, and does not start the
legacy `bcp_core`. Entity 0x24 and fire forwarding remain disabled until the firmware
contract and vehicle safety acceptance are complete.

The same restriction applies to provisional entity producers for 0x10/0x11/0x13. Virtual
feedback proves software plumbing only. The current MCU behavior of adding internal remote
control to host 0x12 and the missing USB-command watchdog remain firmware/electrical TODOs;
the upper computer cannot claim to solve those MCU-side hazards.

## Future UC mode

Keep `ul_bcp_bridge` as the single serial owner. Add a UC adapter inside this package that
maps existing `rmctrl_msgs` arm state/control messages to preserved BCP IDs `0x20/0x21`,
then create a separate UC launch with `enable_arm_protocol=true` plus the existing MoveIt,
arm, gripper and Commander nodes. Never restore the old Python serial owner alongside the
new bridge.
