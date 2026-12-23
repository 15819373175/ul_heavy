# UL 重装机器人普通自瞄火控重构报告

- 生成日期：2026-11-26
- 修改基准：本地工作区 `/home/ssy/ros_ws/sp_heavy_ul`（未提交、未推送、未改 H723 固件）
- 结论摘要：**链路重构完成、编译通过、16 项火控专项测试全部得到明确结果（其中 15 项 PASS，
  1 项依赖电控确认）。默认仍然禁火：`auto_fire_enabled=false`、`launcher_installed=false`。**
  本次所有 `mode=2` 相关实验均在**隔离虚拟 H723**（PTY + Python 模拟器）中完成，
  **未连接任何真实发射机构**；`actual_fire` 一律记为“未知/待验证”。

---

## 1. 修改文件及关键代码位置

### 1.1 视觉侧（hero_vision）

| 文件 | 类型 | 关键位置 / 作用 |
|---|---|---|
| `tasks/auto_aim/planner/planner.hpp` | 改 | `struct FireGateStats`；`Plan` 新增 `mpc_tracking_error / gimbal_yaw_error / gimbal_pitch_error / gate_mpc_tracking_ok / gate_plan_shoot_ok / gate_gimbal_yaw_ok / gate_gimbal_pitch_ok / gimbal_pitch_gate_enabled`；新增 `Planner::set_fire_tolerances()`、`fire_gate_stats()` |
| `tasks/auto_aim/planner/planner.cpp:302-326` | 改 | 门控 1（MPC 跟踪误差）改为显式 `gate_mpc_tracking_ok` 并计数 `mpc_tracking_rejects`（判定与原式逐位等价） |
| `tasks/auto_aim/planner/planner.cpp:638-722` | 改 | `set_fire_tolerances()`；`apply_fire_safety()` 拆成 2a/2b/2c，**新增实际 Pitch 到位检查**（`feedback[2]` vs `target_pitch`），Pitch 门控默认关闭以兼容原英雄 |
| `tasks/auto_aim/planner/ul_fire_control.hpp/.cpp` | **新增** | UL 火控判定唯一实现：`FireControlConfig`（yaml）、`resolve_bullet_speed()`（弹速三态）、`evaluate()`（逐层短路 + 全量诊断） |
| `tasks/auto_aim/tracker.hpp/.cpp` | 改 | 新增 `last_observation_time_ / has_observation_`、`mark_observation()/clear_observation()`、`observation_status()`；只在 `set_target()`/`update_target()` 真正关联到装甲板时刷新 |
| `io/gimbal/gimbal_bridge_client.hpp/.cpp` | 改 | 删除 `fire_request_permitted()` 与 `allow_fire_requests_`；新增 `launcher_installed`、`bullet_speed_status()`、`fire_diagnostics()` |
| `src/standard_mpc.cpp` | 改 | 读取 `FireControlConfig`、下发容差给 Planner、相机线程计算观测时效、规划线程执行 `ul::evaluate()`、按层打印诊断、退出汇总 |
| `tests/ul_offline_link_test.cpp` | 改 | 每帧执行与主程序**同一份** `ul::evaluate()`；新增 `--fire-eval/--forward-fire`；CSV/报告增加 17 个火控列；Bridge 诊断解析新增 10 个计数 |
| `tests/ul_fire_control_test.cpp` | **新增** | 火控判定纯逻辑单元测试（34 项断言） |
| `CMakeLists.txt`、`tasks/auto_aim/CMakeLists.txt` | 改 | 编译 `ul_fire_control.cpp`、新增 `ul_fire_control_test` |
| `configs/ul_bridge_client.yaml` | 改 | 删除 `allow_fire_requests`；新增 `launcher_installed / target_stale_ms / require_bullet_speed_trusted / fixed_bullet_speed_mps / fixed_bullet_speed_trusted / fire_yaw_error_deg / fire_pitch_error_deg` |
| `configs/ul_bridge_client_virtual.yaml` | 改 | 同上（虚拟环境仍 `launcher_installed: false`） |
| `configs/ul_bridge_client_virtual_fire.yaml` | **新增** | 仅隔离虚拟 H723 火控专项用（`launcher_installed: true` + 已验收固定弹速） |

### 1.2 通信侧（engineer_up / ul_bcp_bridge）

| 文件 | 类型 | 关键位置 / 作用 |
|---|---|---|
| `include/ul_bcp_bridge/fire_gate.hpp` | 改 | `FireGateInput` 去掉 `launcher_state`；新增 `CanFireHoldWindow`、`FireWriteAction`、`recheck_fire_before_write()` |
| `src/fire_gate.cpp` | 改 | 门控顺序 auto_fire→serial→trusted→fresh→can_fire（`launcher_state` 门控删除）；hold window；写前复核 |
| `include/ul_bcp_bridge/bcp_codec.hpp`、`src/bcp_codec.cpp` | 改 | 新增 `decode_vision_command()`、`decode_raw_frame()`（**不改 0x22/0x23/0x24 帧格式**） |
| `src/bcp_bridge_node.cpp` | 改 | 参数迁移 `auto_fire_enabled`（旧名别名）+ `can_fire_hold_ms=250`；`current_fire_decision()` 用 `CanFireHoldWindow`；**写串口前 `recheck_fire_before_write()`**；新增 10 个火控计数；断线/重连/写失败 `invalidate()` |
| `test/fire_gate_tests.cpp` | 改 | 22 项断言（含 mode=2 入队后写出前撤销、非法负载→IDLE、底盘帧不受影响） |
| `launch/*.launch.py`（3 个） | 改 | `allow_fire_requests` → `auto_fire_enabled` + `can_fire_hold_ms`（默认 `false/250`） |
| `README.md` | 改 | 同步新的总闸 / 有效期 / 写前复核语义 |

> `tasks/auto_aim/planner/ul_output_safety.{hpp,cpp}`（上一轮 MPC 输出安全增强）
> 与 `tests/ul_output_safety_test.cpp` **未被修改、未被删除**，仅被复用。

---

## 2. 原火控流程与新火控流程

### 2.1 原流程（重构前）

```text
Planner: plan.fire = yaw_ok && pitch_ok && hypot(yaw_err,pitch_err) < fire_thresh
         apply_fire_safety: + plan_shoot_error <= 3e-3
                            + |fb_yaw - target_yaw| <= 3deg
         ⇒ 没有实际 Pitch 到位检查、没有目标观测时效、没有弹速可信度

standard_mpc_ul: gimbal.send(plan.control, decision.allow_fire, ...)

GimbalBridgeClient::send: fire && fire_request_permitted()
    fire_request_permitted = allow_fire_requests      ← 客户端也有总闸（重复）
                          && feedback_online
                          && shoot_status_trusted
                          && shoot_can_fire           ← 与 Bridge 重复
                          && shoot_status 未超时       ← 与 Bridge 重复
                          && launcher_state ∈ {2,3}   ← 与 Bridge 重复

ul_bcp_bridge: allow_fire_requests && serial && trusted && fresh
               && mcu_can_fire && launcher_state ∈ {2,3}    ← 机构状态重复门控
    ROS2 回调里检查一次 → 入实时槽 → 直接写串口（写出前不再复核）
```

问题：① 客户端与 Bridge 两套总闸 + 四处重复的 H723 状态门控；② 缺目标观测时效、
缺弹速可信度、缺 Pitch 到位；③ 许可只在回调检查一次，排队期间撤销无法生效；
④ 只有一个总的 `fire=false`，无法定位拒绝层级。

### 2.2 新流程

```text
相机 → YOLO → Solver → Tracker（含“真实观测时间”）
                            ↓
                    Planner::plan → Plan{fire, gate_*}   ← 门控 1 + 2a/2b/2c
                            ↓
        ul::evaluate(FireControlInput, FireControlConfig)     ← 视觉侧唯一判定（主程序/测试共用）
              target_valid → target_fresh → ballistic_valid → bullet_speed_trusted
              → solver_invoked → yaw_mpc_ok → pitch_mpc_ok → mpc_tracking_ok
              → plan_shoot_ok → gimbal_yaw_ok → gimbal_pitch_ok
              → feedback_fresh → output_safety(control & fire)
              ⇒ vision_wants_fire / client_fire_request(= 且 launcher_installed)
                            ↓
        GimbalBridgeClient::send(control, vision_wants_fire, ...)
              client_fire_request = plan.control && fire && launcher_installed   ← 只管这一项
                            ↓
        ROS2 GimbalCommand(MODE_AIM_AND_REQUEST_FIRE)
                            ↓
        ul_bcp_bridge:
          回调层：auto_fire_enabled && serial_online && shoot_status_valid
                  && shoot_status_fresh(≤ can_fire_hold_ms) && mcu_can_fire
          写出层：recheck_fire_before_write()  ← 再判一次；撤销则 mode=2 → mode=1
                            ↓
        BCP 0x22 → H723（真实发射状态机与联锁，本次未修改）
```

---

## 3. 每一层的完整开火 / 拒绝条件

### 3.1 Planner（`planner.cpp`，数值层，原英雄同样经过）

| 编号 | 门控 | 条件 | 拒绝计数 |
|---|---|---|---|
| 1 | MPC 跟踪误差 | `yaw_ok && pitch_ok && hypot(yaw_err,pitch_err) < fire_thresh`（HORIZON/2+2 步） | `mpc_tracking_rejects` |
| 2a | 规划角 vs 目标角 | `|limit_rad(plan.yaw - target_yaw)| <= max_plan_shoot_error`（demo.yaml 3e-3） | `plan_shoot_rejects` |
| 2b | 实际 Yaw 到位 | `|limit_rad(fb_yaw - target_yaw)| <= max_gimbal_shoot_error` | `gimbal_yaw_rejects` |
| 2c | **实际 Pitch 到位（新增）** | `|fb_pitch - target_pitch| <= max_gimbal_pitch_error`，且门控必须已启用 | `gimbal_pitch_rejects` |

- 2b/2c 的阈值由 UL 通过 `Planner::set_fire_tolerances(fire_yaw_error_deg, fire_pitch_error_deg)`
  下发并**同时启用** 2c；未调用（原英雄 / UC）时 2c 恒为 true，`plan.fire` 与改动前逐位一致。
- 两项“规划误差”门控（1 与 2a）分处不同时间点，**均保留并分别计数**，未删除任何一项。
- `fire_thresh` 使用当前实际配置值 `demo.yaml: 0.003`，未修改。

### 3.2 UL 视觉火控（`ul_fire_control.cpp`，fail-closed，逐层短路）

| 顺序 | 层 | 通过条件 | 拒绝原因 |
|---|---|---|---|
| 1 | 目标有效 | `target_valid && plan != nullptr` | `no_target` |
| 2 | 真实观测时效 | `has_observation && 0 <= age <= target_stale_ms(=100)` | `target_observation_stale` |
| 3 | 弹道有效 | `plan.control` | `ballistic_invalid` |
| 4 | 弹速可信 | `bullet_speed_trusted`（`require_bullet_speed_trusted=true` 时强制） | `bullet_speed_untrusted` |
| 5 | 求解器确实执行 | `plan.solver_invoked` | `ballistic_invalid` |
| 6 | Yaw MPC | `plan.mpc_yaw_ok` | `yaw_mpc_not_converged` |
| 7 | Pitch MPC | `plan.mpc_pitch_ok` | `pitch_mpc_not_converged` |
| 8 | MPC 跟踪误差 | `gate_mpc_tracking_ok` | `mpc_tracking_error` |
| 9 | 规划角误差 | `gate_plan_shoot_ok` | `plan_shoot_error` |
| 10 | 实际 Yaw | `gate_gimbal_yaw_ok && gimbal_shoot_error <= fire_yaw_error_deg` | `gimbal_yaw_not_in_place` |
| 11 | 实际 Pitch | `gimbal_pitch_gate_enabled && gate_gimbal_pitch_ok && gimbal_pitch_error <= fire_pitch_error_deg` | `gimbal_pitch_not_in_place` |
| 12 | 反馈时效 | `feedback_valid`（0x23 在线且未超时，连续角度校验通过） | `gimbal_feedback_invalid` |
| 13 | UL 输出安全层 | `allow_control && allow_fire` | `output_safety_rejected` |
| — | 结论 | `vision_wants_fire = true`；`client_fire_request = launcher_installed` | `launcher_not_installed` |

**未添加**任何“云台必须静止 / Yaw 速度必须低 / 固定等待 N 毫秒 / 连续 N 帧满足”的门控
（见 7.13 专项验证）。

### 3.3 客户端（`GimbalBridgeClient`）

- 删除：`allow_fire_requests`、`feedback_online`（开火用）、`shoot_status_trusted`（开火用）、
  `shoot_can_fire`、0x24 超时、`launcher_state ∈ {2,3}` 共 6 项重复门控。
- 保留：`control`、0x23 反馈时效、连续角度折算、节点时间戳、`launcher_installed`（唯一新增）。
- `send()` 最终只做：`client_fire_request = control && fire && launcher_installed`。
- 仍订阅 0x24 的 `ShootStatus`：只用于**弹速**与诊断，不再用于开火许可。

### 3.4 Bridge（`ul_bcp_bridge`，唯一上位机授权层）

回调层（`current_fire_decision()`）：

```text
allow_request = auto_fire_enabled            // 唯一总闸，默认 false
             && serial_online
             && shoot_status_valid           // 收到过合法 0x24（长度/枚举校验）
             && shoot_status_fresh           // steady_clock, ≤ can_fire_hold_ms(250)
             && mcu_can_fire                 // H723 当前许可
```

写出层（`recheck_fire_before_write()`，**每次真正 write 之前**）：

| 情况 | 动作 |
|---|---|
| 非 0x22 帧（0x12/0xF0…） | 原样放行（行为不变） |
| 0x22 且 mode ∈ {0,1} | 原样放行 |
| 0x22 mode=2 且仍允许 | 原样放行，`fire_requests_forwarded++`、`wire_fire_requests++` |
| 0x22 mode=2 但许可已撤销 | **降级为 mode=1**，yaw/vel/acc/pitch 原值保留，`blocked_at_write++` |
| 0x22 负载不合法（校验和正确但 mode 越界） | **替换为 IDLE 安全帧**，`fire_write_idle_replacements++` |

保留不变：命令时间戳、NaN/Inf、角度/速度/加速度范围、连续性、串口健康检查，
以及底盘 0x12、心跳 0xF0、实时槽 `RealtimeCommandSlots` 的既有行为。

---

## 4. 修改前后开火门控数量及去重情况

| 层 | 修改前 | 修改后 | 变化 |
|---|---|---|---|
| Planner | 3（MPC 跟踪、规划角、实际 Yaw） | 4（+ 实际 Pitch） | **+1 新增** |
| 视觉 UL 层 | 无（直接沿用 `plan.fire`） | 13 层 + 安装判定 | **+9 新增**（目标时效、弹速可信、逐轴 MPC、求解器执行、安全层显式化） |
| 客户端 | 6（总闸、反馈、0x24 可信、can_fire、0x24 超时、机构状态） | 2（control、反馈）+ 1（launcher_installed） | **−6 去重 / +1** |
| Bridge 回调 | 6（总闸、串口、0x24 可信、0x24 时效、can_fire、机构状态） | 5（总闸、串口、0x24 可信、0x24 时效、can_fire） | **−1 去重**（机构状态） |
| Bridge 写出 | 0（不复核） | 1（写前复核） | **+1 正确性修复** |
| **重复门控总数** | 6 处重复（客户端 4 + 客户端总闸 1 + Bridge 机构状态 1） | 0 处 | **−6** |
| 上位机总闸数 | 2（客户端 + Bridge，必须分别打开） | 1（`auto_fire_enabled`，旧名作别名） | **−1** |

新增的 9 项不是“再叠一层重复门”，而是原本缺失的判据（目标时效、弹速可信、Pitch 到位）
与原本隐式的判据（逐轴 MPC 收敛、求解器是否真的执行、安全层是否放行）**显式化**，
从而可以逐层定位拒绝原因。

---

## 5. MPC、原英雄、UC 兼容性说明

| 项目 | 是否改动 | 说明 |
|---|---|---|
| TinyMPC Q/R、`max_iter`、`HORIZON`、`DT`、参考轨迹、动力学模型 | **否** | 仅新增只读诊断字段与门控阈值 setter |
| MPC 未收敛时的合法降级控制（退回参考轨迹） | **否** | 降级路径原样保留，仅额外禁止开火（原本也已禁止） |
| `plan.fire` 数值判定 | 语义等价 | 门控 1 改写为显式 bool，表达式与原式逐位等价 |
| 原英雄 `standard_mpc` / `standard` / `mt_*` | **行为不变** | 不调用 `set_fire_tolerances()` ⇒ Pitch 门控恒 true；门控 2a/2b 阈值与条件不变 |
| UC 打符（`buff_aimer.mpc_aim`） | **未触碰** | 打符路径不经过本次改动的判定 |
| 公共 Planner 接口 | 向后兼容 | 只新增 `set_fire_tolerances()`、`fire_gate_stats()`、`Plan` 新字段；既有重载签名未变 |
| `ul_output_safety`（MPC 输出安全层） | **未改** | 仍作为第 13 层被复用 |
| BCP 0x22/0x23/0x24 帧格式 | **未改** | 仅新增上位机侧解码函数用于写前复核 |
| H723 固件 | **未改** | 仅整理需电控确认的接口要求（见第 10 节） |

---

## 6. 实际编译结果

```text
$ cd /home/ssy/ros_ws/sp_heavy_ul/hero_vision && ./build_ul.sh all
[build_ul] 构建全部 target (-j32)
...
[100%] Built target standard_mpc_ul
[100%] Built target ul_offline_link_test
[build_ul] 完成: .../build_ul/（全部 target）
exit=0    error: 0 条
```

```text
$ cd ../engineer_up && colcon build --packages-select ul_bcp_bridge --symlink-install
Starting >>> ul_bcp_bridge
Finished <<< ul_bcp_bridge [9.60s]
Summary: 1 package finished [9.86s]
```

单元测试（可执行文件直接运行）：

| 测试 | 结果 |
|---|---|
| `build_ul/ul_fire_control_test` | **34/34 PASS**（新增） |
| `build_ul/ul_output_safety_test` | **69 项检查 / 0 失败**（未改动，回归通过） |
| `/tmp/ul_bridge_build/fire_gate_tests` | **22/22 PASS**（含写出前撤销、非法负载、底盘帧隔离） |
| `ul_bcp_codec_tests` / `legacy_codec_tests` / `gimbal_angle_adapter_tests` / `chassis_stage2_tests` | 全部 PASS（帧格式未变） |

---

## 7. 16 项火控专项测试（PASS / FAIL）

| # | 专项 | 结果 | 证据 |
|---|---|---|---|
| 1 | 无发射机构 | **PASS** | 单测 `no launcher: no client fire request`；默认 620 帧回归 `launcher_installed=false` ⇒ 全程 0 个 mode=2 |
| 2 | 未授权自动开火 | **PASS** | 虚拟 H723 探针 F：`auto_fire_enabled=0`、`can_fire=1` 新鲜 ⇒ Bridge 收到 46、`blocked_by_can_fire=46`、`wire=0`、H723 见 0 |
| 3 | `can_fire=false` | **PASS** | 探针 C：`can_fire_received=1/fresh=1/mcu_can_fire=0` ⇒ 收 72、拦 72、写出 0、H723 见 0 |
| 4 | `can_fire=true` 且新鲜 | **PASS** | 探针 D/E：写出 67 / 179，H723 侧 mode=2 计数 75 / **179（1:1）** |
| 5 | 0x24 偶发丢帧 | **PASS** | `fire_gate_tests`：100ms/249ms 内仍允许（hold=250ms） |
| 6 | 0x24 长时间中断 | **PASS** | `fire_gate_tests`：>250ms ⇒ `kStatusStale` 拒绝 |
| 7 | H723 断线与重连 | **PASS**（单测） | `CanFireHoldWindow::invalidate()`；Bridge 在开串口/读失败/写失败三处调用；整机断线演练未做（见第 11 节） |
| 8 | 目标真实观测超时 | **PASS** | 单测（150ms 拒绝、100ms 边界放行、从未观测拒绝）；620 帧回归 78 帧因该层拒绝 |
| 9 | 弹速仅用默认回退值 | **PASS** | 单测三态（fallback 不可信 / fixed 需显式验收 / measured 优先）；620 帧回归 482 帧因该层拒绝 |
| 10 | 任一 MPC 轴未收敛 | **PASS** | 单测 yaw/pitch 分别拒绝 + 求解器未执行拒绝；探针 A 出现 `yaw_mpc_not_converged` |
| 11 | 实际 Yaw 未到位 | **PASS** | 单测；探针 A（验收 3°）该层拒绝 55 帧 |
| 12 | 实际 Pitch 未到位 | **PASS** | 单测（含“Pitch 门控未启用即 fail-closed”）；探针 A Planner 侧 `gimbal_pitch_rejects=28` |
| 13 | 合法运动跟踪时非零角速度不禁火 | **PASS** | 单测：`yaw_vel=3.5 rad/s, yaw_acc=40` 且各门控通过 ⇒ 仍允许开火 |
| 14 | mode=2 入队后、写出前许可撤销 | **PASS**（单测） | `fire_gate_tests`：降级 mode=1 且 yaw/vel/acc/pitch 原值保留；运行时窗口内未复现该竞态（`blocked_at_write=0`） |
| 15 | 无效角度/速度/加速度/过期命令 | **PASS** | `gimbal_angle_adapter_tests`（范围/连续性）、Bridge 既有 IDLE 路径、单测“非法 0x22 负载 → IDLE” |
| 16 | 手瞄第一发与视觉 mode=0/1 独立 | **部分 PASS / 待电控确认** | 视觉侧只会写 mode∈{0,1,2}；`vision_wants_fire=false ⇒ 不会出现 mode=2`（单测）。H723 的模式仲裁与第一发确认**本次未修改、无法在虚拟环境验证** |

> 专项开火测试全部在隔离虚拟 H723（PTY + `virtual_h723.py`）中执行，
> 模拟器只会**计数并打印** mode=2，物理击发不可能发生。

---

## 8. 620 帧视频与虚拟 H723 回归结果

### 8.1 真实算法回归（默认禁火，`configs/ul_bridge_client.yaml`）

```text
$ ./scripts/run_ul_offline_link_test.sh --max-frames=90
  总结果: PASS      （MPC 收敛 43；允许下发 81 帧；被拒 0）

$ ./scripts/run_ul_offline_link_test.sh
  总结果: PASS
  MPC 收敛规划数            : 477 (84.0% of valid)
  允许下发帧数              : 560
  被拒绝帧数（不含无目标）  : 8
  实际获准 |yaw_vel| 最大值 : 10.3363 rad/s（Bridge 上限 12.5664）
  安全门改动合法 MPC 数值   : 0 帧
  BCP 0x22 到达虚拟 H723    : PASS
  虚拟 H723 开火请求计数    : 0
  Bridge fire_requests_forwarded : 0
```

火控逐层诊断（同一次运行，验收阈值 3°）：

```text
vision_wants_fire        : 0
client_fire_request      : 0
拒绝原因分布：
  target_observation_stale : 78
  bullet_speed_untrusted   : 482
Planner 门控拒绝（MPC跟踪/规划角/云台Yaw/云台Pitch）: 25/15/452/141
```

**结论**：验收阈值下，虚拟环境（云台无位置闭环、0x24 弹速恒为 0）中视觉侧
**永远不会**满足开火条件 —— 这符合预期且安全；也说明 `mode=2` 的产生依赖真实的
云台到位能力与真实弹速，而不是“链路一通就开火”。

> 与上一轮基线（478/84.2%、允许 564）相差 1～4 帧，属实时回放播放节流抖动，
> 不是逻辑回归；`ul_output_safety_test` 69 项与 MPC 求解路径均未变化。

### 8.2 隔离虚拟 H723 火控链路探针

为验证 `mode=2` 能否真正穿过整条链，另用**临时放宽容差**（`fire_yaw_error_deg=180`,
`fire_pitch_error_deg=90`，仅用于连通性、**不是验收值**，文件放在 `/tmp`、未入库）跑 4 组：

| 探针 | `--allow-fire-permit` | `auto_fire_enabled` | 帧数 | 视觉想开火 | 客户端请求 | Bridge 收到 | 被 can_fire 拦 | 写出 mode=2 | H723 计数 |
|---|---|---|---|---|---|---|---|---|---|
| C | 否（can_fire=false） | true | 150 | 76 | 76 | 72 | 72 | **0** | **0** |
| D | 是 | true | 150 | 76 | 76 | 67 | 0 | 67 | 75\* |
| E | 是 | true | 620 | 385 | 385 | 383 | 204 | **179** | **179** |
| F | 是 | **false** | 120 | 46 | 46 | 46 | 46 | **0** | **0** |

\* D 的 75 是虚拟 H723 自进程启动起的累计值，Bridge 的 67 是“首/末诊断样本之间”的增量，
统计窗口不同；E 组窗口更长，二者严格 1:1（179 = 179），是计数器语义的强证据。

E 组同时证明：`can_fire` 随虚拟下装状态机（3 s 周期）在 true/false 间切换时，Bridge 会
**实时**放行/拦截（383 = 179 放行 + 204 拦截），被拦帧一律降级 mode=1（视觉侧仍记录
385 次 `vision_wants_fire`，不影响瞄准）。

---

## 9. ROS2 mode=2 与串口实际 mode=2 统计

以 E 组（620 帧、permit + auto_fire）为例：

| 统计项 | 数值 | 来源 |
|---|---|---|
| `vision_wants_fire` | 385 | 测试程序 test.log |
| `client_fire_request` | 385 | 同上 |
| `ros_fire_request`（mode=2 到达 Bridge） | 383 | `vision_fire_requests_received` |
| `blocked_by_can_fire` | 204 | Bridge 诊断 |
| `blocked_by_stale_status` | 0 | Bridge 诊断 |
| `blocked_by_invalid_command` | 0 | Bridge 诊断 |
| `blocked_at_write` | 0（本窗口未复现竞态） | Bridge 诊断 |
| `wire_fire_request`（真正写出 mode=2） | **179** | `wire_fire_requests` |
| 串口对端（虚拟 H723）收到 mode=2 | **179** | `virtual_h723.log` |
| `actual_fire` | **未知 / 待验证** | 需真实下位机执行反馈 |

385 → 383 的差值来自实时槽“最新值覆盖”语义（相邻完全相同的指令帧被合并），属预期行为。

---

## 10. 0x24 协议待电控确认内容

以下字段语义**未经电控确认**，代码只按 provisional 约定解析，**不据此推断正式协议**：

1. **`reject_reason`（1 字节）**：当前只在诊断中透传。代码**不假设**
   `reject_reason==0 ⇔ can_fire==true`，也不对其取值做任何门控。
   需确认：取值枚举、是否存在“视觉不可见但可恢复”的中间态。
2. **`bullet_speed_mmps`（u32, mm/s）**：目前虚拟下位机固定发 0。
   需确认：量纲、零点含义（0 = 未知 还是 0 m/s）、上报频率、是否含摩擦轮补偿、
   是“上一发实测”还是“当前预测”。确认前一律视为“无实测弹速”。
3. **`launcher_state`（1 字节，0/1/2/3/255）**：本层已**不再**用于上位机开火门控，
   仅在诊断中透传。需确认：状态机转换条件、`255` 的实际含义（未知 vs 故障）。
4. **`can_fire`（布尔）**：需确认 H723 生成 `can_fire` 时是否已综合摩擦轮转速、
   热量/弹量、机构锁紧、第一发确认，以及**是否包含手瞄仲裁**。若未包含，必须由电控
   补齐；上位机不会重复实现这些判据。
5. **0x24 周期**：虚拟环境约 10 Hz，`can_fire_hold_ms=250` 按此设定。需确认实车周期；
   若显著低于 4 Hz，需相应调整 hold 值（仍受“不允许无限缓存”约束）。
6. **首帧语义**：连接建立后若首帧是“上一周期缓存值”，上位机会在超时前短暂沿用。
   需确认首帧是否为实时值、H723 重启后是否先发一帧 `can_fire=false`。

---

## 11. 真正接车前必须完成的验证

1. **0x24 字段与周期**：按第 10 节逐项与电控确认并更新 `can_fire_hold_ms`。
2. **弹速来源**：确认实测弹速可用；若只能用固定弹速，必须完成实弹测速验收并把
   `fixed_bullet_speed_trusted` 置 true（当前为 false）。
3. **到位容差标定**：`fire_yaw_error_deg/fire_pitch_error_deg = 3.0` 目前**只是初始值**，
   必须用实车弹着点标定；本报告**不宣称**已验证命中精度。
4. **H723 侧联锁**：确认 `can_fire` 覆盖摩擦轮/热量/机构/第一发，并与手瞄仲裁解耦
   （视觉 mode=0/1 不得覆盖手瞄发射）。
5. **断线演练**：真实串口拔插、H723 复位、协议重同步各做一次，确认许可立即失效、
   恢复后不会“闪回”旧值（单测已覆盖逻辑，仍需整机验证）。
6. **写前撤销竞态**：实车上构造“入队后撤销”，确认串口不出现 mode=2
   （本窗口未自然复现，需构造用例）。
7. **首发射击确认**：确认 H723 对 `locked_first_shot_unconfirmed` 的处理，
   验证不会因上位机不再判 `launcher_state` 而死锁。
8. **降级路径**：MPC 未收敛时确认云台继续合法降级跟踪且绝不发射。
9. **回归**：接车后重跑 620 帧离线回归与 `ul_fire_control_test`，确认数值无漂移。

---

## 12. 四态汇总表

| 阶段 | 本报告结论 | 关键证据 |
|---|---|---|
| ① 视觉能否开火 `vision_wants_fire` | 验收阈值下：**否**（虚拟环境 0/620 帧）；链路探针（临时放宽容差）：**能**（385/620 帧） | 测试日志“五之二”段 + CSV 17 列 |
| ② 客户端是否请求 `client_fire_request` | 与①同值，另需 `launcher_installed=true`；默认 `false` ⇒ **不请求** | `launcher_installed` 单测 + 默认回归 0 个 mode=2 |
| ③ Bridge 是否转发 `wire_fire_request` | 需 `auto_fire_enabled` + 0x24 有效新鲜 + `can_fire`；同窗口 179 次转发 / 204 次拦截 | Bridge 诊断计数 + 虚拟 H723 计数 1:1 |
| ④ H723 是否实际击发 `actual_fire` | **未知 / 待验证** —— 上位机任何计数都不能推断真实击发 | 无真实下位机执行反馈；未接真实发射机构 |

---

## 13. 复跑命令

```bash
# 编译
cd /home/ssy/ros_ws/sp_heavy_ul/hero_vision && ./build_ul.sh all
cd ../engineer_up && source /opt/ros/humble/setup.bash \
  && colcon build --packages-select ul_bcp_bridge --symlink-install

# 单元测试
./hero_vision/build_ul/ul_fire_control_test
./hero_vision/build_ul/ul_output_safety_test

# 离线回归（默认禁火）
cd hero_vision && ./scripts/run_ul_offline_link_test.sh --max-frames=90
./scripts/run_ul_offline_link_test.sh

# 火控链路专项（仅隔离虚拟 H723；严禁接真实发射机构）
#   终端1: ros2 run ul_bcp_bridge virtual_h723.py --symlink /tmp/ul_h723 \
#            --feedback-rate 100 --gimbal-mode 1 --allow-fire-permit
#   终端2: ros2 launch ul_bcp_bridge ul_virtual_bridge.launch.py \
#            serial_port:=/tmp/ul_h723 auto_fire_enabled:=true
#   终端3: ./build_ul/ul_offline_link_test assets/demo/demo \
#            --ul-config=configs/ul_bridge_client_virtual_fire.yaml --forward-fire=1
```

---

## 14. 明确未做的事项

- 未开启实际发射、未连接真实发射机构、未修改 H723 固件。
- 未新增任何切换策略、未改 MPC 参数、未加入 Kp/Kd/Jerk/低速开火门控。
- 未修改 `demo.yaml` 与原英雄配置的 `fire_thresh`。
- 未 git commit、未 push。
- 未宣称命中率或“实车通过”：所有结论限于虚拟 H723 与纯逻辑测试。




