# standard_mpc_ul 调试可视化使用说明

`standard_mpc_ul` 在原有自瞄/火控逻辑之外，增加了**只读调试可视化**：

- 相机窗口：绿色框 = 本帧 YOLO 检测到的所有装甲板；红色细框 = Tracker 模型重投影的全部装甲板；
  红色粗框 + 十字 = Planner 当前选中的瞄准板；HUD 显示模式、链路、Tracker 状态、yaw/pitch 与火控状态。
- PlotJuggler（UDP `9870`）：每 10 ms 发送一帧 JSON，包含云台反馈、目标角、规划角/速度/加速度、
  火控门控与拒绝原因等曲线。

调试可视化不改变任何控制量或开火判定；不开窗口时 `SHOW` 不设置即可，程序仍会正常发送 PlotJuggler 数据。

## 1. 编译

```bash
cd /home/robomaster/ul_heavy/ul_hungry/ul_hungry
SKIP_COLCON=1 TARGET=standard_mpc_ul bash scripts/build_all.sh
```

生成 `hero_vision/build_ul/standard_mpc_ul`。

## 2. 运行（建议空弹/`auto_fire_enabled:=false`）

> 相机亮度参数在 `hero_vision/configs/standard3.yaml` 中：
> `exposure_ms`（曝光时间）与 `gain`（增益，MV-CA020-10UC 实测上限约 23.98 dB，24 会报参数超范围）。
> 30 fps 下曝光建议不超过约 33 ms；当前调试值 `30 ms / gain 23.9`，实测平均灰度约 80、墙面约 156，基本无过曝。如实弹发现运动模糊可再回调曝光。

> 模型路径 `assets/yolov5.xml`、`assets/tiny_resnet.onnx` 是相对路径，必须从 `hero_vision/` 目录运行。
> 使用 `ul_system.launch.py` 时也建议先 `cd $ROOT/hero_vision`，或显式传入绝对路径。

分终端启动：

```bash
cd /home/robomaster/ul_heavy/ul_hungry/ul_hungry
source scripts/env.sh

# 终端 1：Bridge（唯一串口所有者；调试阶段保持 auto_fire_enabled=false）
ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py \
  serial_port:=/dev/ttyACM0 auto_fire_enabled:=false

# 终端 2：视觉（SHOW=1 打开相机调试窗口；不设置则无窗口，仅发 PlotJuggler）
cd hero_vision
SHOW=1 ./build_ul/standard_mpc_ul configs/standard3.yaml \
  --ul-config=configs/ul_bridge_client.yaml
```

一键方式（等价，需已按现场情况调整路径/串口）：

```bash
source /home/robomaster/ul_heavy/ul_hungry/ul_hungry/scripts/env.sh
cd /home/robomaster/ul_heavy/ul_hungry/ul_hungry/hero_vision
SHOW=1 ros2 launch ul_bcp_bridge ul_system.launch.py \
  hero_executable:=/home/robomaster/ul_heavy/ul_hungry/ul_hungry/hero_vision/build_ul/standard_mpc_ul \
  hero_config:=/home/robomaster/ul_heavy/ul_hungry/ul_hungry/hero_vision/configs/standard3.yaml \
  hero_ul_config:=/home/robomaster/ul_heavy/ul_hungry/ul_hungry/hero_vision/configs/ul_bridge_client.yaml \
  auto_fire_enabled:=false
```

> `ul_system.launch.py` 的 `ExecuteProcess` 未设置 `cwd`，会继承启动终端的工作目录；
> 因此请先 `cd .../hero_vision`，否则相对模型路径 `assets/...` 会找不到。
> `SHOW=1` 会通过环境变量继承传递给视觉进程。

## 3. PlotJuggler 看曲线

```bash
ros2 run plotjuggler plotjuggler
```

选择 `Streaming` → `UDP Server`，地址 `127.0.0.1`，端口 `9870`，点击 Start。常用字段：

| 字段 | 含义 |
| --- | --- |
| `/gimbal_yaw` `/gimbal_yaw_vel` `/gimbal_yaw_acc` | 0x23 云台反馈 |
| `/gimbal_pitch` `/gimbal_pitch_vel` | 0x23 云台俯仰反馈 |
| `/target_yaw` `/target_pitch` | 当前目标瞄准角（rad） |
| `/plan_yaw` `/plan_yaw_vel` `/plan_yaw_acc` | MPC 规划下发角（rad, rad/s, rad/s²） |
| `/plan_pitch` `/plan_pitch_vel` `/plan_pitch_acc` | MPC 规划下发 pitch |
| `/plan_shoot_error` `/gimbal_plan_error` `/gimbal_shoot_error` | Planner 各层射击误差 |
| `/mpc_tracking_error` `/gimbal_yaw_error` `/gimbal_pitch_error` | MPC 跟踪 / 云台到位误差 |
| `/mpc_tracking_ok` `/plan_shoot_ok` `/gimbal_yaw_ok` `/gimbal_pitch_ok` | Planner 四层门控布尔值 |
| `/safety_allow_control` `/safety_allow_fire` `/safety_reason` | UL 输出安全层 |
| `/vision_wants_fire` `/client_fire_request` `/fire_reason` | 视觉侧火控判定与拒绝原因 |
| `/bullet_speed` `/bullet_speed_trusted` `/bullet_speed_source` | 规划/火控共用的弹速快照 |
| `/gate_*_rejects` `/gate_fire_true_frames` | Planner 累计门控拒绝次数 |
| `/has_target` `/armor_count` `/armor_id` `/mode` `/alive` | 目标与运行状态 |
| `/ekf_z` `/ekf_vz` `/ekf_yaw` `/ekf_w` `/ekf_r` `/ekf_l` `/ekf_h` | Tracker EKF 状态 |

角度单位均为 **rad**（`gimbal_*` 来自 0x23；`plan_*` 为下发给 0x22 的绝对角）。

## 4. 相机窗口（`SHOW=1`）

| 颜色 | 含义 |
| --- | --- |
| 绿色矩形 + 文字 | 本帧 YOLO 检测到的装甲板（置信度 / 颜色 / 编号） |
| 红色细框 | Tracker 模型重投影出的所有装甲板 |
| 红色粗框 + 红色十字 | Planner 当前选中的瞄准板（`armor_id`） |
| 青色十字 | 画面中心准星 |

窗口按键：`Q` / `ESC` 退出（程序随后发送 IDLE 并安全退出）。

HUD 行包括：`MODE / GIMBAL / LINK / FPS`、`TARGET / ARMORS / STATE / OBS / ID`、
`YAW`、`PIT`、`FIRE`（`vision_wants_fire`、`client_fire_request`、拒绝原因、安全层、弹速及可信度）。
