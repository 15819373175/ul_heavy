# UL 英雄实弹自瞄调参与启动手册

> 适用范围：`ul_hungry/ul_hungry` 下的 UL 视觉（`standard_mpc_ul`）+ `ul_bcp_bridge` + H723 固件（`H7_heavy_rtos`）实车链路。
> 关联文档：`UL_FIRE_CONTROL_FREEZE_REPORT.md`（15 层门控与离线测试）、`UL_AUTO_FIRE_REFACTOR_REPORT.md`（自动开火重构）、
> `H7_heavy_rtos/docs/0x24_reject_reason.md`（0x24 拒绝原因）、`docs/H723通信测量手册.md`（串口协议）。

---

## 0. 结论（先读）

开启自瞄后的完整链路如下（**跟随 → 握手许可 → 请求开火 → 电控决定并调度**）：

1. 视觉进入自瞄后，持续下发 `0x22`，先以 `vision_mode=1`（AIM，跟随目标）+ 计算出的 yaw / pitch / 角速度；
2. 视觉自身条件满足（目标有效、观测新鲜、弹道有效、弹速可信、MPC/跟踪/到位/反馈/输出安全层通过），
   且最近一次 `0x24 can_fire=1` 可信、新鲜（`require_can_fire: true`；视觉客户端
   `shoot_status_timeout_ms=200 ms`，Bridge `can_fire_hold_ms=250 ms`）时，
   才把 `0x22` 的 `vision_mode` 切到 `2`（AIM_AND_REQUEST_FIRE，跟随 + 请求开火）；
3. **`can_fire=0`（或状态不可信/过期）优先级最高**：保持发送 `0x22` 目标角，但把 `vision_mode` 从 `2`
   切回 `1`（继续跟踪、不请求开火）；**不要停发 `0x22`，也不要发 `mode=0`**，否则 150 ms 后云台会丢失目标；
4. 无目标/不控制时发 `mode=0`；收到 `can_fire` 恢复为 `1` 且目标仍有效时，再切回 `mode=2`；
5. **是否真的开火由电控（H723）决定**：电控按既有逻辑综合判断裁判系统、摩擦轮、热量、武装、拨盘等条件，
   并自行调度模式 / 击发节拍（`READY → WAIT_TRIGGER → 400 ms BUFFER → READY`、`LOCKED` 恢复等都由电控管理）；
   视觉的 `mode=2` 只是「请求」，不是强制击发命令。

弹速**先使用固定值**：`configs/ul_bridge_client_live.yaml` 里原来就有的
`fixed_bullet_speed_mps: 25.0` + `fixed_bullet_speed_trusted: true`，不阻塞首次实弹；
以后有实测弹速直接替换该值即可（见 §4.1）。

### 0.1 已经打通的链路（本次工作）

1. 视觉侧实弹配置：[`configs/ul_bridge_client_live.yaml`](../configs/ul_bridge_client_live.yaml)
   （`launcher_installed: true` + `require_can_fire: true` + `require_bullet_speed_trusted: true` + 显式验收的固定弹速）。
2. Bridge 改为默认透明转发 `0x22 vision_mode`：`bridge_fire_gate_enforced` 默认 `false`，
   不再用第二轮 FireGate 拒绝或把 `mode=2` 降级；仅在显式传
   `bridge_fire_gate_enforced:=true` 时恢复旧版本地上位机门控（`auto_fire_enabled` 仍在旧门控下有效）。
   视觉侧仍严格以 `0x24 can_fire` 为发 `mode=2` 前提，最终击发由 H723 决定。
3. 已实测验证（ROS_DOMAIN_ID=99、串口指向不存在的设备，纯上位机验证）：
   - `ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py --show-args` 列出
     `auto_fire_enabled` / `bridge_fire_gate_enforced` / `can_fire_hold_ms` /
     `provisional_0x24_enabled`；
   - 默认启动时打印透明转发日志：
     `Bridge fire gate is TRANSPARENT: 0x22 vision_mode is forwarded as received (bridge_fire_gate_enforced=false)`；
   - 视觉启动会创建 `hero_vision/runs/<timestamp>/`，并在其中生成 `manifest.json`、
     `logs/*.jsonl`、`logs/system.log`；停止后用 `scripts/ul_replay.py` 生成 `plotjuggler.csv`。

### 0.2 必须知道的结论

**实弹链路必须满足 `can_fire` 握手**（详见 §2）：

1. 视觉 `ul_bridge_client_live.yaml`：`launcher_installed=true`、`require_can_fire=true`、弹速可信（固定值）；
2. Bridge 默认透明转发 `0x22 vision_mode`（含 `mode=2`）：`bridge_fire_gate_enforced=false`，
   不再二次拒绝/降级视觉请求；`auto_fire_enabled` 仅在显式设置 `bridge_fire_gate_enforced:=true`
   时才参与旧版本地 FireGate 复核。视觉仍以 `0x24 can_fire` 为开火请求前提；
3. 视觉侧与 Bridge 侧都以 `0x24 can_fire` 为准：`can_fire=1` 且可信、新鲜（Bridge 有效期
   `can_fire_hold_ms=250 ms`）时才允许 `mode=2`；`can_fire=0` / 不可信 / 过期时保持发送目标角并把
   `mode=2` 降为 `mode=1`（继续跟踪、不请求开火），不会停发 `0x22` 或改发 `mode=0`；
4. H723 收到 `mode=2` 后仍按自己的逻辑判断是否击发。`wire_fire_requests` 增加仅代表
   「上位机成功写出了 mode=2 帧」，**不代表 H723 已经击发**。

> 视觉自身的目标/观测/弹道/弹速/MPC/到位/反馈/输出安全条件仍然保留：它们用于判断
> 「目标是否有效、自瞄是否已经瞄准」，不能删除；`can_fire` 只决定是否允许发出开火请求。

---

## 1. H723 侧接口约定与核对要点

### 1.1 0x22 的 mode 语义（视觉 → 电控）

| `vision_mode` | 数值 | 含义 | 视觉什么时候发 |
|---|---|---|---|
| `IDLE` | 0 | 不控制（无有效目标 / 反馈超时 / 控制无效） | 刚启动、无目标/不控制、反馈断 |
| `AIM` | 1 | 跟随目标（只给角度，不请求开火） | 有有效目标但视觉自身条件未满足，或 `can_fire=0` / 不可信 / 过期；保持目标角连续下发 |
| `AIM_AND_REQUEST_FIRE` | 2 | 跟随目标 + 请求开火 | 有有效目标 + 视觉自身到位/弹速/安全门通过 + `0x24 can_fire=1` 且可信、新鲜 |

- 开启自瞄后首先是 `mode=1` 跟随（对应 `gimbal_bridge_client.cpp:226-256`）；
- 有有效目标且 `can_fire==1` 时才升到 `mode=2`；`can_fire==0`（或不可信/过期）时从 `2` 降回 `1`，
  **保持发送目标角，不停发、不发 `mode=0`**；`can_fire` 恢复为 `1` 且目标仍有效时再切回 `2`；
- 无目标/不控制才发 `mode=0`；
- **开不开火由电控决定**：电控收到 `mode=2` 后按自己的 `shoot_task` 状态机调度拨盘/触发模式
  （`READY → WAIT_TRIGGER → 400 ms BUFFER → READY`，异常进 `LOCKED`），并回传 `0x24 can_fire / reject_reason`；
- 视觉侧 `mode=2` 只是请求，**不是**击发命令。

### 1.2 联调时必须知道的接口事实

以下来自当前仓库固件（`H7_heavy_rtos(1)/H7_heavy_rtos`）源码与 `0x24_reject_reason.md`：

| 项 | 说明 | 对测试的影响 |
|---|---|---|
| `0x23` 角度反馈 | `GIM_USE_IMU_FEEDBACK=0`：yaw/pitch 来自电机编码器（相对底盘） | 底盘旋转时上位机世界系估计会失真；**实弹初测保持底盘静止** |
| `0x23` 模式上报 | `TRANS_GIMBAL_MODE_REPORT=1U` 写死，`gimbal_mode` 恒报 1（AUTO_AIM） | 不能用这个字段判断真实模式；规划线程默认放行 |
| `0x24` 弹速 | `bullet_speed_mmps` 恒为 0（暂无测速源） | 视觉使用 `fixed_bullet_speed_mps: 25.0`（§4.1） |
| 裁判系统 | `ENABLE_REFEREE=1`：裁判系统未在线时 H723 `can_fire` 被拒绝（reject 6） | 未接裁判系统时 `can_fire=0`，视觉只会保持 `mode=1`（继续跟踪、不请求开火）；要验证 `mode=2`/击发必须先让 `can_fire=1` |
| 摩擦轮 | `ENABLE_FRICTION_BY_SW1=1`：sw1 上拨按 `FRIC_BENCH_OUT_RPM=300 rpm` 启转，`FRIC_SPINUP_MS=8000` 后才 ready | 要实弹击发时武装后等 ≥8 s 再判断 `can_fire`；`can_fire=0` 时视觉保持 `mode=1` |
| 手动 / 对接层优先 | ch4 拨动或 sw2 进入对接层 → 手动优先、自动拒绝（reject 3），`can_fire=0` | 测试前确认 ch4 回中、sw2 中档、不在对接层 |
| 自动开火节拍 / 锁死 | 由电控调度；超热/堵转/超时等进入 `LOCKED`，直到视觉释放 `mode=2` 才解除 | 视觉必须能继续发 `mode=1`/`IDLE` 才能解锁；急停后先撤目标/关总闸再排查 |

> **与仓库快照的差异提醒**：`H7_heavy_rtos(1)/H7_heavy_rtos` 的 `gimbal_task.c` 中暂未看到
> `trans_get_vision()` 调用（`0x22` 只被 `shoot_task.c` 用于火控许可），`sw1 != MID` 时 yaw 锁头、
> pitch 为开环拨轮。若**实车烧录的是支持 `0x22` 跟随的固件版本**，按 §0 的 `mode=1 → mode=2` 流程即可；
> 如果实车出现「视觉在发 mode=1 但云台不跟随 / 武装档 yaw 不动 / pitch 不动」，先核对实车固件版本，
> 再按 §9 的核对清单处理。不要因为仓库源码快照就先否定硬件能力。

---

## 2. 上位机请求链路与开关

```
┌─ 视觉 standard_mpc_ul ──────────────────────────────┐
│ ul_fire_control.hpp 15 层门控（自瞄/弹道/到位）      │
│  第 10 层 launcher_installed (live yaml = true)     │
│  → gimbal_bridge_client 发 /ul/gimbal/command       │
│    require_can_fire=true：0x24 可信、新鲜且 can_fire=1│
│    才发 mode=2；否则 mode=1 保留目标角（不停发）     │
│    mode = IDLE / AIM / AIM_AND_REQUEST_FIRE(mode=2) │
└──────────────────────┬──────────────────────────────┘
                       │ ROS2 /ul/gimbal/command
┌──────────────────────▼──────────────────────────────┐
│ ul_bcp_bridge（唯一串口持有者）                     │
│  默认透明转发：bridge_fire_gate_enforced=false       │
│   视觉发来的 mode=1/2 原样写出；不再二次拒绝/降级   │
│  可选旧版门控（bridge_fire_gate_enforced=true）：    │
│   回调层 auto_fire_enabled && serial_online && ...  │
│   不满足时把 mode=2 降为 mode=1；坏帧 → IDLE        │
│  写成功且最终帧为 mode=2 → wire_fire_requests++     │
└──────────────────────┬──────────────────────────────┘
                       │ BCP 0x22（串口 115200）
┌──────────────────────▼──────────────────────────────┐
│ H723：裁判/摩擦轮/热量/机构/手动仲裁 → 0x24 can_fire │
│       收到 mode=2 后仍按自己的逻辑决定是否击发       │
│       0x24 每 100 ms 回传                            │
└─────────────────────────────────────────────────────┘
```

| 开关 / 字段 | 位置 | 默认值 | 实弹取值 |
|---|---|---|---|
| 视觉允许请求 | `launcher_installed` | `configs/ul_bridge_client.yaml`（与 live 等价） | **true**（台架干跑临时改 false） |
| 视觉是否等待 H723 许可 | `require_can_fire` | 同上 | **true**（代码默认 true；`false` 仅隔离台架） |
| 弹速可信 | `require_bullet_speed_trusted` + `fixed_bullet_speed_mps` + `fixed_bullet_speed_trusted` | 同上 | **true / 25.0（先用固定值） / true**（有实测后替换；接入 0x24 测速源后改 false） |
| 到位容差 | `fire_yaw_error_deg` / `fire_pitch_error_deg` | 同上 | 先沿用 3.0 / 3.0，按 §4.2 复核 |
| Bridge 转发模式 | `bridge_fire_gate_enforced` | Bridge launch 参数 | **false（默认透明转发）** |
| 旧版上位机总闸 | `auto_fire_enabled` | Bridge launch 参数 | 仅 `bridge_fire_gate_enforced:=true` 时生效；默认仍 false |
| H723 许可窗口 | `can_fire_hold_ms` | Bridge 参数 | 仅旧版门控使用；默认 250 ms |

> `can_fire=0`（或不可信/过期）时，视觉客户端只把 `mode=2` 降级为 `mode=1`，
> **保留目标角继续发送 0x22**；不会停发，也不会改发 `mode=0`。
> 默认透明模式下 Bridge 不检查 `auto_fire_enabled`，只写串口/记录请求；最终是否击发由 H723 判断。
> 客户端 yaml 里不存在第二个总闸（`allow_fire_requests` 已删除）。

### 2.1 本次新增 / 修改的文件

| 文件 | 改动 |
|---|---|
| `hero_vision/configs/ul_bridge_client.yaml` / `ul_bridge_client_live.yaml` | 实弹配置：`launcher_installed: true`、`require_can_fire: true`、弹速先用固定值 25.0、容差先 3°/3° |
| `hero_vision/io/gimbal/gimbal_bridge_client.{hpp,cpp}` | `require_can_fire`（默认 true）；`can_fire=0`/不可信/过期时保持目标角并降级 mode=1 |
| `hero_vision/configs/standard3.yaml` | 更新相机外参 `R_camera2gimbal` / `t_camera2gimbal`（见 §3.1） |
| `hero_vision/src/standard_mpc.cpp` + `tools/ul_run_logger.{hpp,cpp}` | 每次运行独立目录：收发/事件/telemetry 原始日志、manifest、配置与布局副本 |
| `hero_vision/scripts/ul_replay.py` | 把运行目录转换为 PlotJuggler CSV / events.csv，可选 UDP 重放 |
| `hero_vision/ul_debug_layout.xml` | PlotJuggler 调试布局（MPC/反馈/火控/安全/通信） |
| `ros2_deps/src/ul_bcp_bridge/include/ul_bcp_bridge/fire_gate.hpp` + `src/fire_gate.cpp` | 新增 `bridge_fire_gate_enforced`（默认 false 透明转发）；保留旧版门控供显式开启 |
| `ros2_deps/src/ul_bcp_bridge/src/bcp_bridge_node.cpp` | 默认透明转发，诊断新增 `bridge_fire_gate_enforced` / `bridge_fire_gate_transparent` |
| `ros2_deps/src/ul_bcp_bridge/launch/ul_hardware_bridge.launch.py` | 声明 `auto_fire_enabled` / `bridge_fire_gate_enforced` / `can_fire_hold_ms` / `provisional_0x24_enabled` |
| `ros2_deps/src/ul_bcp_bridge/launch/ul_system.launch.py` | 同上；其余行为未变 |
| `hero_vision/docs/UL实弹自瞄调参与启动手册.md` | 本手册 |

> `ul_bridge_client_virtual_fire.yaml` 只用于虚拟 H723 离线链路，**禁止**与实车 Bridge / 实车 H723 混用。
> `ul_bridge_client.yaml` 与 `ul_bridge_client_live.yaml` 当前均为实弹配置；台架空车请临时改
> `launcher_installed: false`，并配合遥控器撤武装。

---

## 3. 开火前配置检查

视觉实际启动时读**两份** yaml，两者都要检查：

1. 视觉主配置（`configs/standard3.yaml` 等）：相机、检测、EKF、MPC、规划门控；
2. UL 火控配置（`configs/ul_bridge_client_live.yaml`）：ROS2 话题、反馈超时、安全限值、开火授权与到位容差。

### 3.1 主配置 `standard*.yaml`（选一份，不要混用）

| 字段 | standard3 | standard7 | standard9 | 说明 / 实弹注意 |
|---|---|---|---|---|
| `enemy_color` | **blue**（现场测试已改蓝，原部署为 red） | blue | blue | 必须与实际对抗方颜色一致；若打红方装甲需先改回 red |
| `use_traditional` | true | false | false | 传统灯条 vs 神经网络；先确认当前环境检测稳定 |
| `yaw_offset` (deg) | 3.5 | 9.178 | 5.9 | 相机安装角补偿，换相机/支架后必须重新标定 |
| `pitch_offset` (deg) | 14.4 | 0.0 | 13.90 | 同上；这两个值直接决定弹道落点 |
| `exposure_ms` / `gain` | 5.0 / 22 | 10 / 22 | 5 / 22 | 场地灯光下过曝/拖影时调整，调完重新确认检测率 |
| `camera_name` | hikrobot | hikrobot | hikrobot | 与板载实际相机一致 |
| `yolo_name` | yolov5 | yolov5 | yolov5 | standard3 第 7 行 `yox lo11_model_path` 是历史拼写错误，不影响 yolov5 |
| `fire_thresh` | 0.0035 rad | 同 | 同 | `planner.fire.max_plan_shoot_error` 存在时以该值为准（0.0035 rad ≈ 0.2°） |
| `planner.fire.max_plan_shoot_error` | 0.0035 rad | 同 | 同 | 轨迹/规划角误差门限（第 6 层） |
| `R_camera2gimbal` / `t_camera2gimbal` | **已更新**（见下） | 旧值 | 旧值 | 相机相对 pitch 中心的外参；换相机/支架后必须重新标定 |
| `planner.fire.max_gimbal_shoot_error` | 0.05236 rad | 同 | 同 | 会被 `ul_bridge_client_live.yaml` 的 `fire_yaw_error_deg` 覆盖（`set_fire_tolerances`） |
| `first_tolerance` / `second_tolerance` / `judge_distance` | 3 / 2 / 2 | 同 | 同 | 旧 `Shooter` 逻辑使用；UL 火控不经过 `Shooter`，**对 UL 开火不生效**，不要在这里调 |
| `gimbal.pitch` 限位 / MPC 权重 | 各自一致 | — | — | 仅影响规划，不改安全门控 |

**选择建议**：
- 实弹测试优先用与实际目标色一致、且最近一次 `armor_detect_test` 验证过检测稳定的配置；
- 当前部署文档 `README_板载机部署.md` 用的是 `standard3.yaml`（当前配置蓝方、传统灯条；原部署为红方）；
- 不要在看目标颜色与 `enemy_color` 不一致时测试击发——视觉根本不会产生目标，自然也不会请求开火；
- 修改 `yaw_offset` / `pitch_offset` 后必须重新做静态瞄准/弹着点标定（§4.2），否则打偏。

**相机外参（本次已写入 `standard3.yaml`）**：相机相对 pitch 中心为前 23.44 mm、右 65.23 mm、上 80.27 mm：

```yaml
R_camera2gimbal: [0, 0, 1, -1, 0, 0, 0, -1, 0]
t_camera2gimbal: [0.02344, -0.06523, 0.08027]
```

`R` 按行主序（3×3 旋转矩阵），`t` 单位为米；`standard7.yaml` / `standard9.yaml` 仍是旧外参，
若改用其他主配置，需要同步更新外参，不能混用。

### 3.2 火控配置 `ul_bridge_client_live.yaml` 逐项

| 字段 | 当前值 | 实弹前必须确认 |
|---|---|---|
| `launcher_installed` | `true` | 确认发射机构已装、弹道安全 |
| `require_can_fire` | `true` | 必须 true；`can_fire=0`/不可信/过期时保持目标角并降级 mode=1 |
| `target_stale_ms` | 100 | 真实装甲板观测最大年龄；不要放大来“骗开火” |
| `require_bullet_speed_trusted` | `true` | 保持 true |
| `fixed_bullet_speed_mps` | **25.0（先用固定值）** | 有实测后替换（§4.1）；换弹/换摩擦轮转速需复核 |
| `fixed_bullet_speed_trusted` | **true** | 先用固定值；接入 0x24 测速源后改 false |
| `fire_yaw_error_deg` | **3.0** | 先沿用，按 §4.2 用实测残差复核 |
| `fire_pitch_error_deg` | **3.0** | 同上 |
| `feedback_timeout_ms` | 150 | 与 Bridge `gimbal_feedback_timeout_ms` 一致，不建议改大 |
| `shoot_status_timeout_ms` | 200 | 与 Bridge `shoot_status_timeout_ms` 一致，不建议改大 |
| `bullet_speed_measurement_timeout_ms` | 200 | 实测弹速过期时间；当前无测速源，改为固定值后不依赖它 |
| `default_bullet_speed_mps` | 25.0 | 仅规划回退，**永不授予开火**；与 fixed 值保持一致避免规划/火控用不同弹速 |
| `max_abs_pitch_deg` / yaw vel / acc / jump / continuity | 60 / 720 / 20000 / 5 / 0.2 | 与 Bridge 同名参数一致，调大前先确认机械限位 |

---

## 4. 标定顺序：弹速 → 到位容差 → 检测/相机

### 4.1 固定弹速（先用 25.0，不阻塞首次实弹）

当前 H723 `0x24` 的 `bullet_speed_mmps` 恒为 0，视觉使用配置里的固定弹速：

```yaml
fixed_bullet_speed_mps: 25.0
fixed_bullet_speed_trusted: true
default_bullet_speed_mps: 25.0
```

`resolve_bullet_speed()` 的优先级：**实测（0x24 且新鲜）> 固定且 trusted > fallback（规划专用、不可信）**。
上面三个值已经配好，可以直接用于首次实弹验证。

以后拿到实测弹速时（可选，不阻塞现在）：

1. 测实际初速（任选其一，记录环境/弹种/摩擦轮转速）：
   - 测速仪（chronograph）或高速相机：枪口到靶/靶纸距离 2.0 m，按 120/240 fps 逐帧数弹丸过两点的帧数，
     `v = d / (帧数差 / fps)`；重复 5 发取均值；
   - 或使用裁判系统/弹道测试提供的实测弹速。
2. 替换 `configs/ul_bridge_client_live.yaml`：
   - `fixed_bullet_speed_mps: <实测均值>`；
   - `default_bullet_speed_mps: <同一个值>`（回退规划与火控用同一弹速，避免规划/放行口径不一致）；
   - `fixed_bullet_speed_trusted: true`。
3. 启动后看视觉日志出现 `[UL-Fire] ... speed=fixed(1) ...`，且不出现 `bullet_speed_untrusted`。
4. 以后 H723 接入测速源、`0x24 bullet_speed_mmps > 0` 且 `trusted=true` 时，
   把 `fixed_bullet_speed_trusted` 改回 `false`（实测来源会自动优先）。

> `fixed_bullet_speed_mps` 填错不会绕过任何安全门，但弹道解算会系统性偏差（打高/打低）；
> 改变弹种、摩擦轮转速（当前固定 300 rpm 台架值）、电池电压后如发现弹着点变化再复测即可。

### 4.2 到位容差 `fire_yaw_error_deg` / `fire_pitch_error_deg`（先沿用 3.0°）

这两个值同时作用于两处（取更严格者，二者用同一数值即可）：

- `Planner::set_fire_tolerances()` 下发给 Planner 的 `gate_gimbal_yaw_ok` / `gate_gimbal_pitch_ok`；
- `ul::evaluate()` 第 7 层再用 `FireControlConfig` 里的同一阈值复核。

标定方法：

1. 目标静止、底盘静止（§1：0x23 角度是编码器，底盘旋转会让世界系失真）。
2. 启动视觉（可先用 `ul_bridge_client.yaml` 安全配置，只观察不击发），
   人工把枪口对到目标中心，连续观察 1 Hz 的 `[UL-Fire]` 日志：
   ```
   [UL-Fire] target=1/1 ballistic=1 speed=fixed(1) mpc=1/1 track=... plan=...
             yaw=0.0123 pitch=0.0087 fb=1 safety=1 launcher=0 => wants=0 request=0 reason=...
   ```
   `yaw=` / `pitch=` 为弧度误差（3.0° ≈ 0.0524 rad）。
3. 记录操作手认为「已对准」时 `yaw` / `pitch` 残差的分布（多次取 P95/最大值）。
4. 设置 `fire_yaw_error_deg` / `fire_pitch_error_deg` = 残差 P95 + 0.5°~1° 余量，
   建议上限 3°~4°；**不要为了“能开火”把容差放到 6° 以上**，那等于盲射。
5. 修改后改为 `ul_bridge_client_live.yaml`，确认日志 `[UL-Fire] launcher_installed=true ... yaw_tol=... pitch_tol=...`。

> 注意：容差只是放行门控；按 §0 链路，开启自瞄后云台由视觉 `mode=1` 跟随，进入容差后才允许 `mode=2`。
> 若实车出现「视觉在发 `mode=1` 但云台不跟随」，先核对实车固件版本（§1.2），不是靠放大容差解决。
> 另一个独立门限 `planner.fire.max_plan_shoot_error`（0.0035 rad ≈ 0.2°）来自主配置 `standard*.yaml`，
> 不由 `ul_bridge_client_live.yaml` 控制；它限制规划轨迹误差，通常不要放宽。

### 4.3 检测 / 相机参数（先于火控调参）

1. 用 `armor_detect_test`（或实机视觉日志）确认 `enemy_color`、`exposure_ms`、`gain`、`use_traditional` 下
   目标稳定检出（无闪烁丢帧、无过曝灯条）。
2. 相机偏移 `yaw_offset` / `pitch_offset` 用静态靶标校准：将靶标放在已知方位，读视觉解算角度与实机角度差，
   改 offset 后重测。三个 standard 配置的 offset 各不相同（3.5/14.4、9.178/0.0、5.9/13.90），**换配置等于换标定**。
3. 最后才调 MPC / EKF 参数；一次只改一项，并保留改动前后日志。
4. 实车速度可用 `ros2 topic echo /ul/gimbal/feedback` 观察 0x23 的 yaw/pitch 是否随操作手变化，
   确认反馈链路正常（`online: true`，约 100 Hz）。

---

## 5. 启动与验证流程（分阶段，先空弹后实弹）

以下 `ROOT` 指本包根目录（例如 `/home/robomaster/ul_heavy/ul_hungry/ul_hungry`）。
**每个终端都必须先 `source scripts/env.sh`**，否则 ROS2 / 相机 SDK 运行时库不可见。

### 5.1 编译（改过 launch / 代码时）

```bash
cd $ROOT
bash scripts/build_all.sh
# 产物：ros2_deps/install（--symlink-install）+ hero_vision/build_ul/standard_mpc_ul
```

> 只改 launch 文件时，因 `colcon --symlink-install` 通常已即时生效（本次 `--show-args` 即直接看到新参数）；
> 仍建议改完后重新 `build_all.sh` 一次，避免部署机安装目录不是符号链接。
> 注意 `ul_system.launch.py` 默认找 `hero_vision/build/standard_mpc_ul`（不是 `build_ul/`），见 §8。

### 5.2 上电前（机械与遥控器）

1. **弹仓清空**、枪口指向安全区/挡弹墙、无关人员撤离、摩擦轮护罩到位。
2. 遥控器：`sw1` 中档（先不转摩擦轮/不武装）、`sw2` 上档（失能）、`ch4` 回中。
3. 接通 H7、串口线；打开遥控器并确认遥控在线。裁判系统未接时 H723 `can_fire=0`，
   视觉只会保持 `mode=1`（继续跟踪、不请求开火）；要验证 `mode=2`/击发需接通裁判系统并满足 `can_fire=1`。

### 5.3 阶段 1：Bridge 安全启动（默认透明转发）

终端 A：
```bash
cd $ROOT
source scripts/env.sh
ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py serial_port:=/dev/ttyACM0
```
确认出现透明转发日志（不是 `Host auto-fire master switch is ON`）：
```
Bridge fire gate is TRANSPARENT: 0x22 vision_mode is forwarded as received (bridge_fire_gate_enforced=false)
```

终端 B：
```bash
cd $ROOT && source scripts/env.sh
ros2 topic hz /ul/gimbal/feedback        # 期望 ~100 Hz（0x23）
ros2 topic hz /ul/shoot/status           # 期望 ~10 Hz（0x24 每 100 ms）
ros2 topic echo /ul/shoot/status --once
ros2 topic echo /ul/bcp/diagnostics --once
```

未武装时的期望值（0x24 字段）：

| 字段 | 期望 | 含义 |
|---|---|---|
| `trusted` | `true` | 收到过合法 0x24（7 字节帧校验通过） |
| `can_fire` | `false` | 未武装/摩擦轮未就绪等 |
| `reject_reason` | 非 0（见 §7 表） | 拒绝原因编码 |
| `bullet_speed_mmps` | `0` | 当前无测速源，正常（已知限制） |
| `launcher_state` | `255` | 无发射器状态传感器，正常（已知限制） |
| `provisional_protocol` | `true` | 0x24 暂定协议标记 |

`/ul/bcp/diagnostics` 关键字段：`bridge_fire_gate_enforced: 0`、`bridge_fire_gate_transparent: 1`、
`can_fire_received: 1`（已收到过 0x24）、`mcu_can_fire: 0`、`provisional_0x24_enabled: 1`；
默认透明模式下 `vision_fire_requests_received` 与 `wire_fire_requests` 都不再因 Bridge 本地总闸被拦。

### 5.4 阶段 2：H7 武装与 0x24 状态确认（视觉仍未启动）

视觉侧与 Bridge 都要求 `0x24 can_fire=1` 且可信、新鲜才会允许 `mode=2`；若只做跟随/链路测试，
可以暂不武装，此时视觉只会保持 `mode=1`（属正常）。要验证 `mode=2` 请求和实弹击发，必须先完成本阶段。

1. 终端 B 持续观察：`ros2 topic echo /ul/shoot/status`。
2. 遥控器：`sw2` 中档（正常行驶）、`sw1` 上拨（摩擦轮启动 + 自瞄武装）、`ch4` 不动、不进入对接层。
3. 等待 ≥ 8 s（`FRIC_SPINUP_MS=8000`，摩擦轮目标 300 rpm）。
4. 期望 0x24：`can_fire: true`、`reject_reason: 0`、`trusted: true`。
   若仍为 false，按 §7 的 reject_reason 表逐项排查；`can_fire=0` 时视觉不会发 `mode=2`。
5. 急停演练：把 `sw1` 拨离上档（或 `sw2` 上档）→ 0x24 应很快变为 `can_fire: false`（reject 7），
   视觉随之把 `mode` 降回 `1`（保持发送目标角），摩擦轮停转。

### 5.5 阶段 3：视觉安全配置干跑（仍不武装、不装弹）

当前仓库的 `configs/ul_bridge_client.yaml` 与 `configs/ul_bridge_client_live.yaml` 都是
`launcher_installed: true` 的实弹配置；阶段 3 只在 `/tmp` 生成一份 `launcher_installed: false`
的临时配置做安全干跑，**不修改仓库内实弹配置**：

```bash
cd $ROOT && source scripts/env.sh
cd hero_vision
sed 's/^launcher_installed: true/launcher_installed: false/' \
    configs/ul_bridge_client.yaml > /tmp/ul_bridge_client_dry.yaml
./build_ul/standard_mpc_ul configs/standard3.yaml \
    --ul-config=/tmp/ul_bridge_client_dry.yaml
```
（`standard3.yaml` 换成 §3 选定的主配置。）

期望日志：
```
[GimbalBridgeClient] ROS2 transport active; fallback bullet speed=25.000 m/s, launcher_installed=false, require_can_fire=true
[UL-Fire] launcher_installed=false target_stale=100ms require_trusted_speed=true yaw_tol=3.00deg pitch_tol=3.00deg
[UL-Fire] target=1/1 ballistic=1 speed=fixed(1) mpc=1/1 ... launcher=0 => wants=1 request=0 reason=launcher_not_installed
```
`wants=1 request=0` 且 `reason=launcher_not_installed` 说明前 9 层（目标/时效/弹道/弹速/MPC/误差/到位/反馈/安全层）
都已通过，只差 `launcher_installed`——这正是阶段 3 要验证的。
若 `reason` 停在更前面的层，按 §7 排查（此时与开火授权无关，属于瞄准/检测问题）。

### 5.6 阶段 4：实弹配置运行，但**弹仓仍为空**

1. Bridge 保持阶段 1 的默认透明启动即可，**不需要重启，也不需传 `auto_fire_enabled:=true`**。
   确认 Bridge 日志中有 `Bridge fire gate is TRANSPARENT`，且 `/ul/bcp/diagnostics` 中
   `bridge_fire_gate_enforced: 0`、`bridge_fire_gate_transparent: 1`。
2. 终端 B 持续观察 `/ul/shoot/status`；要看到视觉发出 `mode=2`，必须先满足 `can_fire: true`、
   `trusted: true`、`reject_reason: 0`。`can_fire: false` / `reject_reason` 非 0 时视觉会保持
   `mode=1` 继续跟踪，这属于正常握手行为。
3. 终端 C 换用实弹配置启动视觉（两个实弹配置等价，任选其一）：
   ```bash
   cd $ROOT && source scripts/env.sh
   cd hero_vision
   ./build_ul/standard_mpc_ul configs/standard3.yaml --ul-config=configs/ul_bridge_client.yaml
   ```
   期望日志：
   ```
   [Run] 输出目录=<...>/hero_vision/runs/<timestamp>  video=OFF config=configs/standard3.yaml ul_config=configs/ul_bridge_client.yaml
   [GimbalBridgeClient] ROS2 transport active; fallback bullet speed=<fixed值> m/s, launcher_installed=true, require_can_fire=true
   [UL-Fire] launcher_installed=true target_stale=100ms require_trusted_speed=true yaw_tol=<标定值>deg pitch_tol=<标定值>deg
   ```
4. 终端 B 观察 `/ul/bcp/diagnostics`（1 Hz）与 `/ul/shoot/status`：

| 诊断字段 | 期望（对准目标且 `can_fire=1` 时） |
|---|---|
| `bridge_fire_gate_enforced` | `0`（默认透明） |
| `bridge_fire_gate_transparent` | `1` |
| `can_fire_received` | `1`（收到过合法 0x24） |
| `can_fire_fresh` | `1`（未超 250 ms；超窗时视觉优先降级 mode=1） |
| `mcu_can_fire` | `1`（H723 允许请求；为 0 时视觉保持 mode=1） |
| `vision_fire_requests_received` | 随视觉发出 `mode=2` 请求增长 |
| `wire_fire_requests` | 随成功写出增长（与 received 接近） |
| `fire_requests_rejected` | `0`（透明模式下不因 Bridge 本地门控拒绝） |
| `vision_fire_requests_blocked_by_can_fire` | `0`（`can_fire=1` 且客户端正常降级时不应增长；>0 检查 0x24/串口） |
| `vision_fire_requests_blocked_by_stale_status` | `0`（>0：0x24 丢帧/超窗或串口阻塞） |
| `vision_fire_requests_blocked_at_write` | `0`（>0：写串口前许可被撤销/排队过久） |
| `fire_write_idle_replacements` | `0` |

5. **空弹验证**：以上满足（含 `mcu_can_fire=1`、`can_fire_fresh=1`）后，视觉日志应为
   `wants=1 request=1 reason=allowed`，且 `/ul/bcp/diagnostics` 的 `wire_fire_requests`
   随目标持续增长。若 `can_fire=0`，视觉日志会显示请求被 `can_fire` 门控拒绝、只发 `mode=1`
   保持跟踪，此时 `wire_fire_requests` 不增长是正常的。
   H723 是否驱动拨盘取决于它自己的条件（裁判/摩擦轮/热量/武装等）；
   若 H7 条件也满足，则会按 `READY → WAIT_TRIGGER → 400 ms BUFFER → READY` 节拍驱动拨盘，
   `0x24 reject_reason` 在 `0` 与 `3`(~拨盘动作) 间变化、`can_fire` 可能短暂为 false（正常）。
   **拨盘动作导致 `can_fire` 短暂为 false 时，视觉会暂时把 `mode` 从 2 降回 1 并保持目标角，
   `can_fire` 恢复后自动回到 `mode=2`——这是正常的握手降级，不是链路故障。**
6. 停止视觉（Ctrl-C）时终端会打印汇总，重点看：
   ```
   [UL-Fire] 运行结束：vision_wants_fire=... client_fire_request=... speed_evidence_invalidated=...
             Planner 门控拒绝(MPC跟踪/规划角/云台Yaw/云台Pitch)=.../.../.../...
   [UL-Fire] 拒绝原因 <name> -> <次数>
   ```

### 5.7 阶段 5：实弹（首次只装 1 发）

1. 保持底盘静止（§1：编码器反馈非 IMU，旋转底盘会让世界系估计失真）。
2. 确认枪口方向安全、人员撤离；装入 **1 发** 弹丸。
3. 确认当前视觉 `[UL-Fire]` 日志在目标上为 `wants=1 request=1 reason=allowed`，
   `diagnostics` 的 `wire_fire_requests` 在增长（空弹阶段已验证）。
4. H723 将按节拍击发 1 发；随后弹仓空，`NO_AMMO` 诊断出现但 `can_fire` 仍可能为 1（不会影响后续空转）。
5. 结束后立即：`sw1` 拨离上档（停摩擦轮、撤销武装）→ Ctrl-C 视觉 → Ctrl-C Bridge。
6. 若出现异常（连发/偏移/云台异常），立即按 §6 急停，再排查。

> 预期提示：本阶段验证端到端链路：`mode=1` 跟随 → 进入容差 → `mode=2` 请求开火 →
> 电控按既有逻辑调度并决定击发。首次实弹不追求命中率，先确认时序与安全门正确。

### 5.8 运行日志与 PlotJuggler 回放

每次启动 `standard_mpc_ul` 都会创建 `hero_vision/runs/<YYYYMMDD_HHMMSS_mmm>/`，
目录内容：

- `manifest.json`：启动参数、配置路径、文件清单；
- `configs/`：本次使用的 `standard*.yaml` 与 `ul_bridge_client*.yaml` 副本；
- `plotjuggler_layout.xml`：本次 PlotJuggler 布局副本；
- `logs/0x22_tx.jsonl` / `logs/0x23_rx.jsonl` / `logs/0x24_rx.jsonl`：原始收发数据；
- `logs/events.jsonl`：vision_mode / reject_reason / can_fire 变化事件；
- `logs/telemetry.jsonl`：视觉调试 telemetry；
- `logs/system.log`：spdlog 文本日志（含 `[UL-Fire]` 等）。

停止视觉后生成 PlotJuggler 输入（CSV 可直接双击打开，也可用 UDP 按原始时间轴回放）：

```bash
cd $ROOT/hero_vision

# 1) 转换最新一次运行（或指定 run_dir）为 plotjuggler.csv + events.csv
python3 scripts/ul_replay.py --latest
# 等价于：
# python3 scripts/ul_replay.py runs/<YYYYMMDD_HHMMSS_mmm>

# 2) 用 PlotJuggler 打开该次运行的布局与 CSV（离线）
cd runs/<YYYYMMDD_HHMMSS_mmm>
plotjuggler --layout plotjuggler_layout.xml --datafile plotjuggler.csv

# 3) 或者按原始时间轴 UDP 重放给 PlotJuggler：
#    先在 PlotJuggler 选择 Streaming -> UDP Server（默认端口 9870），再执行：
cd $ROOT/hero_vision
python3 scripts/ul_replay.py runs/<YYYYMMDD_HHMMSS_mmm> --udp --speed 1.0
```

> 原始 `logs/*.jsonl` 永久保留；`plotjuggler.csv` / `events.csv` 只是派生文件，
> 随时可重新生成。回放默认倍速，`--speed 0.5` 可慢放观察抖振/模式切换。

---

## 6. 安全与急停

优先级从高到低（任何一步都能立即停止击发）：

1. **遥控器 `sw1` 拨离上档**（或 `sw2` 拨到上档）：H7 撤销武装/停摩擦轮，0x24 变 `can_fire=0`（reject 7）；
2. **遥控器 ch4 拨动**：手动优先，自动暂停（reject 3），`can_fire=0`；
3. **Ctrl-C 视觉**：`0x22` 停止更新，Bridge 按 `vision_timeout_ms=150` 降级到 IDLE/安全帧；
4. **Ctrl-C Bridge**：停止串口输出（注意：此时 H7 收不到新指令，需同时用遥控器停武装）；
5. 物理断开电池/急停开关（最后手段）。

发弹前必须满足：
- 弹仓空（阶段 1~4）或仅 1 发（阶段 5）；枪口朝挡弹墙；人员不在弹道线上；
- `/ul/shoot/status` `trusted=true` 且随 sw1 切换能立刻变 `can_fire=false`；
- `/ul/bcp/diagnostics` 里 `bridge_fire_gate_transparent=1`、`can_fire_fresh=1`、`mcu_can_fire` 与预期一致；
- 视觉日志 `reason` 与预期一致，不是靠放大容差/绕过 0x24 `can_fire` 之外的“绕过”手段通过。

异常处理：
- 出现连发、拨盘不复位、摩擦轮异常 → 先 `sw1` 拨离上档，再 Ctrl-C 视觉/Bridge；
- H723 进入 `LOCKED`（超热/堵转/超时）：需要视觉释放 `mode=2`（让目标丢失或关总闸/Ctrl-C 视觉）才能恢复；
- 串口断开/重连：Bridge 会 `invalidate()` 旧许可，必须重新等合法 0x24 才能再次放行（设计如此，不要绕过）。

---

## 7. 故障排查

### 7.1 视觉侧 `reason=`（`ul::to_string`）

| `reason` | 含义 | 排查 |
|---|---|---|
| `allowed` | 全部门控通过 | 若仍不击发，查 Bridge/H723（§7.2、§7.3） |
| `no_target` | 无目标/无 plan | 检查 `enemy_color`、曝光、目标是否在视野、EKF 是否初始化 |
| `target_observation_stale` | 真实观测超过 `target_stale_ms` | 检测掉帧、遮挡；不要靠放大 `target_stale_ms` 解决 |
| `ballistic_invalid` | 弹道解/控制计划无效 | 检查弹速、pitch 限位、距离是否可解 |
| `bullet_speed_untrusted` | 弹速不可信 | 检查 `fixed_bullet_speed_trusted` 与 `fixed_bullet_speed_mps`；0x24 实测为 0 时只能靠固定值 |
| `yaw_mpc_not_converged` / `pitch_mpc_not_converged` | MPC 未收敛 | 目标是否静止/可预测、MPC 配置、反馈是否抖动 |
| `mpc_tracking_error` / `plan_shoot_error` | 跟踪/规划误差超门限 | 检查 `planner.fire.max_*`、云台-视觉延迟、底盘静止 |
| `gimbal_yaw_not_in_place` / `gimbal_pitch_not_in_place` | 到位误差超容差 | 看日志 `yaw=`/`pitch=`；确认 0x23 反馈与机械限位；按 §4.2 标定 |
| `gimbal_feedback_invalid` | 0x23 反馈超时/不合法 | `ros2 topic hz /ul/gimbal/feedback`；串口；Bridge 连续性检查（`max_yaw_jump_margin_deg` 等） |
| `output_safety_rejected` | UL 输出安全层拒绝 | 检查输出限幅/安全配置（见 `ul_output_safety.hpp`） |
| `launcher_not_installed` | 安全配置干跑的预期结果 | 实弹阶段换 `ul_bridge_client_live.yaml` |

### 7.2 Bridge 侧 `fire_gate_reason`（`fire_gate.hpp`）

| 值 | 名称 | 含义 / 排查 |
|---|---|---|
| 0 | `kAllowed` | 允许转发 mode=2 |
| 1 | `kHostFireDisabled` | `auto_fire_enabled=false`；确认 launch 传参并看到 ON 日志 |
| 2 | `kSerialOffline` | 串口未打开/掉线；检查 `serial_port` 与设备权限 |
| 3 | `kStatusUntrusted` | 从未收到合法 0x24；检查 `provisional_0x24_enabled`、串口协议、H7 是否发 0x24 |
| 4 | `kStatusStale` | 最近合法 0x24 超过 `can_fire_hold_ms(250ms)`；检查 0x24 是否 100 ms 周期稳定、串口是否阻塞 |
| 5 | `kMcuRejected` | H723 当前 `can_fire=false`；看 `/ul/shoot/status reject_reason`（§7.3） |
| 6 | `kLauncherNotReady` | 保留枚举，当前不再产生 |

> 默认透明模式下（`bridge_fire_gate_enforced=false`）Bridge 不再用 `fire_gate_reason` 拒绝视觉请求，
> 该字段保持旧版兼容含义；此时视觉客户端自身仍要求 0x24 可信、新鲜且 `can_fire=1` 才发 `mode=2`。
> 若显式开启旧门控（`bridge_fire_gate_enforced:=true`），`fire_gate_reason` 为 3~5 时会把 `mode=2`
> 降级为 `mode=1`；为 1~2 时检查 `auto_fire_enabled` 与串口。

同时看诊断计数：`vision_fire_requests_blocked_by_can_fire`、`vision_fire_requests_blocked_by_stale_status`、
`vision_fire_requests_blocked_at_write`、`fire_write_idle_replacements`；若 `fire_write_idle_replacements>0`
说明收到过非法 0x22 负载并被替换为 IDLE（检查视觉/Bridge 版本或消息定义是否一致）。

### 7.3 H723 侧 `0x24 reject_reason`（`0x24_reject_reason.md`）

| 编码 | 含义 | 排查 |
|---|---|---|
| 0 | NONE | 许可通过 |
| 1 | FRICTION_NOT_READY | `sw1` 是否上拨、等待 ≥8 s、摩擦轮是否卡滞/离线 |
| 2 | HEAT_LIMIT | 热量上限/冷却；裁判系统数据是否正常 |
| 3 | TRIGGER_NOT_READY | 手动 ch4/对接层接管，或拨盘 WAIT_TRIGGER/400 ms 缓冲/LOCKED |
| 4 | TRIGGER_FAULT | 拨盘堵转/离线/状态异常 |
| 5 | RC_OFFLINE | 遥控器未开机/失联 |
| 6 | REFEREE_NOT_READY | 裁判系统未接或未收到热量上限数据 |
| 7 | SYSTEM_FAULT | 未武装（`sw1!=UP` 或 `sw2!=MID` 或对接层）、摩擦轮/电机故障等 |
| 8 | NO_AMMO | 仅诊断，不阻止 `can_fire` |
| 9 | LAUNCHER_NOT_INSTALLED | 仅诊断 |
| 10 | VISION_NOT_ACTIVE | 仅诊断（视觉未处于自瞄模式） |
| 255 | UNKNOWN | 原因未知 |

判定顺序：裁判 → 遥控 → 手动 → 摩擦轮 → 热量 → 故障 → 武装 → 拨盘 → 通过
（完整顺序见 `H7_heavy_rtos/docs/0x24_reject_reason.md`）。

> `0x24` 是状态上报，不是击发命令；`can_fire=1` 只表示「允许视觉请求」，最终击发仍由 H723 `shoot_task` 的节拍决定。

---

## 8. 部署差异与已知脚本坑

1. **`ul_system.launch.py` 的默认工作区是 `$HOME/sp_heavy_ul`**：
   - `hero_executable` 默认 `$HOME/sp_heavy_ul/hero_vision/build/standard_mpc_ul`（注意是 `build/`，而
     `scripts/build_all.sh` 默认产物在 `hero_vision/build_ul/standard_mpc_ul`）；
   - `hero_config` 默认 `standard7.yaml`（README 用 `standard3.yaml`，且两者相机 offset 不同）；
   - `hero_ul_config` 默认 `ul_bridge_client.yaml`（当前含实弹参数，上弹前务必确认）。
   使用前要么把仓库放到 `~/sp_heavy_ul`，要么显式传参（也可直接按 §5 分两个终端分别启动）：
   ```bash
   ros2 launch ul_bcp_bridge ul_system.launch.py \
       hero_executable:=$ROOT/hero_vision/build_ul/standard_mpc_ul \
       hero_config:=$ROOT/hero_vision/configs/standard3.yaml \
       hero_ul_config:=$ROOT/hero_vision/configs/ul_bridge_client.yaml \
       serial_port:=/dev/ttyACM0
   ```
   > 默认 Bridge 透明转发，无需再传 `auto_fire_enabled:=true`。
   > `ul_system.launch.py` 同时启动视觉时，视觉日志与 Bridge 日志混在同一终端；
   > 首次调试仍建议 §5 分开启动，便于分辨哪一侧拒绝。
2. **默认配置选择**：
   - Bridge 默认透明转发（`bridge_fire_gate_enforced=false`）；
   - 实弹：显式传 `standard3.yaml`（红方/传统，与当前部署文档一致）或现场实测稳定的配置 +
     `ul_bridge_client.yaml` / `ul_bridge_client_live.yaml`；视觉仍只在 0x24 `can_fire=1` 时发 `mode=2`；
   - 台架空车：临时把 `launcher_installed` 改为 false，或用遥控器撤武装；
   - 不要“只改 `hero_config` 不改 offset 标定”就上弹（§3.1）。
3. **`--show-args` 验证启动参数**：
   ```bash
   source scripts/env.sh
   ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py --show-args
   ros2 launch ul_bcp_bridge ul_system.launch.py --show-args
   ```
   两者都应列出 `auto_fire_enabled`、`bridge_fire_gate_enforced`、`can_fire_hold_ms`、`provisional_0x24_enabled`。
4. **纯上位机验证（不接 H7）**：可用 `ROS_DOMAIN_ID` 隔离并指向不存在的串口，确认透明转发日志和参数类型；
   这类测试只验证参数接线，不能替代 §5 的实机 0x24/0x23 检查。

---

## 9. H723 侧核对清单（实车出现不跟随 / 不开火时再看）

本手册按**电控调度模式、电控决定是否开火**的链路编写（§0/§1.1）：开启自瞄后视觉先以 `mode=1` 跟随，
满足条件后发 `mode=2` 请求，H723 按既有 `shoot_task` 逻辑调度击发。
如果实车现象与预期不符，按下面顺序核对（均针对 `H7_heavy_rtos(1)/H7_heavy_rtos` 源码快照，本次未改动）：

1. **先核对实车烧录版本**：仓库快照的 `gimbal_task.c` 没有调用 `trans_get_vision()` 消费 `0x22` yaw/pitch，
   `sw1 != MID` 时 yaw 锁头、pitch 为拨轮开环。若实车固件已支持 `0x22` 跟随，应直接按 §0 工作；
   若实车「发 `mode=1` 但云台不动」，先确认烧录的是哪个固件版本。
2. **若确实需要补 `0x22` 跟随**：在 `gimbal_task.c` 引入 `trans_get_vision()`（与 `shoot_task.c:428` 的
   火控用法协调），仅当 `vision mode==1/2` 且 `0x22` 未超时时，用其 yaw/pitch/yaw_vel 驱动云台；
   `mode==0` 或超时回退手动。
3. **武装档与 yaw 出力**：`ENABLE_GIMBAL_BY_SW1=1` 要求 `sw1==MID` 才给 yaw 出力，而武装/摩擦轮要求
   `sw1==UP`；若实车武装后 yaw 不动，需要按电控设计调整档位语义（武装后允许 yaw 闭环，或独立武装开关）。
4. **Pitch**：`ENABLE_PITCH_OPENLOOP=1` 下为拨轮开环；若实车 pitch 不跟视觉，确认是否已切位置闭环。
5. **反馈/上报**：`GIM_USE_IMU_FEEDBACK=0`（编码器反馈，底盘需静止）；`0x23 gimbal_mode` 恒报 1 是
   已知现象，不影响按 `0x22` 请求开火链路。
6. **0x24 / 击发节拍**：`can_fire` 判定由 H723 独立负责；视觉与 Bridge 都以 `0x24 can_fire=1`
   且可信、新鲜作为发 `mode=2` 的前提。若 H723 仍不击发，先看 0x24 的 `reject_reason` 与
   `can_fire`，不要先怀疑视觉；若拨盘不动但 `wire_fire_requests` 增长，说明请求已到 H723，
   问题在 H7 侧条件。
7. **弹速/测速（可选改进）**：后续接入 `bullet_speed_mmps` 测速源后，把视觉
   `fixed_bullet_speed_trusted` 改回 `false`。

---

## 10. 回退

- **视觉回退到安全配置**：把 `ul_bridge_client.yaml`（或临时副本）的 `launcher_installed` 改为 `false`，
  视觉不会再请求 `mode=2`。
- **Bridge 回退**：保持默认透明转发也可通过遥控器撤武装使 0x24 `can_fire=0`，视觉自动降级为 `mode=1`；
  如需恢复旧版本地门控，传 `bridge_fire_gate_enforced:=true` 且不传 `auto_fire_enabled`（默认 false），
  此时即使视觉请求也会被降级为 `mode=1`。
- **配置回退**：`ul_bridge_client.yaml` / `ul_bridge_client_live.yaml` 已配好固定弹速 25.0 m/s、容差 3°/3°、
  `require_can_fire: true`；保留 `require_can_fire: true` 才能保持“等 H7 许可才发 mode=2”。
  修改任何参数前先备份，改动后按 §4 复核。
- **H7 固件**：本次未修改，无需回退；`0x24` 的 `can_fire` 仍由固件独立判定。
- 更多背景：`hero_vision/docs/UL_FIRE_CONTROL_FREEZE_REPORT.md`、`UL_AUTO_FIRE_REFACTOR_REPORT.md`。
