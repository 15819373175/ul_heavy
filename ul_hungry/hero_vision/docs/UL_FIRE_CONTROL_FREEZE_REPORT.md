# UL 重装英雄 · 普通自瞄火控 冻结验收报告

- 工程：`/home/ssy/ros_ws/sp_heavy_ul`
- 日期：2026-11-27
- 范围：UL 普通自瞄火控（视觉 → 客户端 → `ul_bcp_bridge` → H723 链路）的数据一致性、协议校验、模块隔离修复与冻结验收
- 本轮不提交 Git、不推送、不连接真实发射机构、不修改 H723 固件、不修改 MPC 算法与 BCP 帧结构
- 所有测试均在隔离虚拟 H723（PTY + `virtual_h723.py`）或纯逻辑单测中完成；**`actual_fire` 全程未知，上位机任何计数都不能推断为真实击发**

---

## 0. 结论

**PASS：上位机 UL 普通自瞄火控代码可以冻结。**

判定依据（全部有可复现命令与日志）：

| 门类 | 结果 |
|---|---|
| 七项缺陷是否全部修复 | 7/7 已修复并有专项测试 |
| Bridge 单元测试（ctest 6 项） | 6/6 PASS |
| 视觉侧 UL 单测（火控/安全/弹速/跨线程） | 4/4 PASS，148 项检查 0 失败 |
| 编译（原英雄 `standard_mpc`、`standard_mpc_ul`、`ul_offline_link_test`） | 全部成功，0 新增 warning |
| 620 帧真实 YOLO/Tracker/MPC 回归 | PASS，默认禁火（fire=0） |
| 虚拟 H723 mode=2 链路 | PASS，写出计数与下位机实收 **75 == 75** 严格一致 |
| 与原英雄 / UC 兼容性 | 原英雄打符逻辑保留；UL 打符分支编译期移除；`tasks/auto_buff/**` 本轮零修改 |

真实 H723 的 0x24 语义、手瞄仲裁、实际射击状态与弹着精度**尚未实车验收**，见 §10。

---

## 1. 修改前后文件清单与 diff 概述

### 1.1 本轮新增文件

| 文件 | 行数 | 作用 |
|---|---|---|
| `hero_vision/io/gimbal/ul_bullet_speed_cache.hpp` | 98 | 0x24 实测弹速缓存：独立测量时间戳、零值不续期、不可信即清空（纯逻辑、可单测） |
| `hero_vision/tasks/auto_aim/planner/ul_target_packet.hpp` | 73 | `TargetPacket` 目标帧快照 + `target_observation_age_s()` 纯函数（无效/倒退时间戳 → +inf） |
| `hero_vision/tests/ul_bullet_speed_cache_test.cpp` | 229 | 弹速三态与证据一致性专项测试（29 项断言） |
| `hero_vision/tests/ul_target_packet_test.cpp` | 289 | 真实双线程 + 同步屏障的跨线程快照测试（16 项断言） |

### 1.2 本轮修改文件

| 文件 | 本轮改动要点 |
|---|---|
| `hero_vision/io/gimbal/gimbal_bridge_client.hpp` | 删除 `measured_bullet_speed_mps_` / `has_measured_bullet_speed_`，改用 `ul::BulletSpeedCache`；新增 `bullet_measurement_timeout_` |
| `hero_vision/io/gimbal/gimbal_bridge_client.cpp` | `on_shoot_status()` 分离“状态帧时间”与“测量时间”；`bullet_speed_status_locked()` 用测量年龄判定新鲜；新增可选配置键 `bullet_speed_measurement_timeout_ms` |
| `hero_vision/tasks/auto_aim/planner/ul_fire_control.hpp` | 新增 `BulletSpeedEvidence` 与 `evidence_still_valid()` 声明 |
| `hero_vision/tasks/auto_aim/planner/ul_fire_control.cpp` | 实现 `evidence_still_valid()`（起始/结束可信、来源一致、数值一致、实测仍新鲜） |
| `hero_vision/src/standard_mpc.cpp` | UL：`TargetPacket` 队列、单次 `front()` 快照、规划期弹速快照 + 结束复核、MPC 后重算观测年龄、删除两个 atomic、模式切换清队列、打符分支编译期隔离 |
| `hero_vision/tests/ul_offline_link_test.cpp` | 与主程序对齐：规划使用同一份弹速快照 + 规划结束后 `evidence_still_valid()` 复核 |
| `hero_vision/CMakeLists.txt` | 新增 `ul_bullet_speed_cache_test`、`ul_target_packet_test` 两个测试目标（仅 +12 行） |
| `hero_vision/configs/ul_bridge_client.yaml` | 新增 `bullet_speed_measurement_timeout_ms: 200` 及说明 |
| `hero_vision/configs/ul_bridge_client_virtual_fire.yaml` | 同上（虚拟测试配置） |
| `engineer_up/.../ul_bcp_bridge/src/bcp_codec.cpp` | 0x24：`can_fire` 仅接受 0/1；`launcher_state` 仅接受已声明枚举；`reject_reason` 原样透传不加约束 |
| `engineer_up/.../ul_bcp_bridge/include/ul_bcp_bridge/fire_gate.hpp` | 新增 `frame_is_fire_request()`、`AutoFireParamInput/Decision`、`resolve_auto_fire_authorization()` |
| `engineer_up/.../ul_bcp_bridge/src/fire_gate.cpp` | 上述两函数实现 |
| `engineer_up/.../ul_bcp_bridge/src/bcp_bridge_node.cpp` | 参数冲突 fail-closed；开火计数改为写后唯一口径；非法 0x24 计数与告警；诊断字段统一映射 |
| `engineer_up/.../ul_bcp_bridge/test/fire_gate_tests.cpp` | 新增 21 项断言：非法 can_fire、非法枚举、写失败不计数、参数冲突 |

### 1.3 git diff 概述

- 全部改动 **未提交**（`HEAD = 89df513` 保持不动）。
- 相对 HEAD 的累计 diff（含前几轮工作，供打包对照）：

```
engineer_up/.../include/ul_bcp_bridge/fire_gate.hpp  103 +/  11 -
engineer_up/.../src/bcp_bridge_node.cpp              169 +/  25 -
engineer_up/.../src/bcp_codec.cpp                     63 +/   2 -
engineer_up/.../src/fire_gate.cpp                     97 +/   8 -
engineer_up/.../test/fire_gate_tests.cpp             258 +/  16 -
hero_vision/io/gimbal/gimbal_bridge_client.cpp       103 +/  22 -
hero_vision/io/gimbal/gimbal_bridge_client.hpp        40 +/   2 -
hero_vision/src/standard_mpc.cpp                     420 +/ 188 -
hero_vision/configs/ul_bridge_client.yaml             34 +/   5 -
```

  （`hero_vision/CMakeLists.txt` 在该仓库存在历史性的整文件换行差异，本轮实际只新增 2 个可执行目标；为免误读，不把它计入统计。）

- **未修改**：`tasks/auto_buff/**`（mtime 仍为 07-13）、`tasks/auto_aim/{tracker,ekf,solver,yolo}*`、`planner.cpp` 的 MPC 参数与 Q/R/HORIZON、`bcp_codec.hpp` 帧结构、`Engineering_Robot_H723_/` 固件。


---

## 2. 七项问题的根因、修改位置与验证证据

### 2.1 弹速时间戳混用

**根因**
`GimbalBridgeClient` 只有 `last_shoot_status_time_` 一个时间戳：

```cpp
// 修复前
last_shoot_status_time_ = steady_clock::now();          // 每收到 0x24 就刷新
if (trusted && bullet_speed_mmps > 0) { ... }           // 只有非零才更新数值
const double age = now - last_shoot_status_time_;       // 却用“状态帧时间”判新鲜
```

于是只要 0x24 不断到达（哪怕 `bullet_speed_mmps` 一直是 0，或下游只关心 `can_fire`），
旧的非零测量就被无限续期 → 用早已失效的弹速授予开火许可。

**修改位置**
- `hero_vision/io/gimbal/ul_bullet_speed_cache.hpp`（新）：`BulletSpeedCache`
  - `on_status_frame(trusted, mmps, now)`：只有 `trusted && mmps>0` 才写 `last_measurement_time_`；
  - `mmps==0` → **不刷新、不删除**（0 的语义未由电控确认，按“本帧无可用测量”处理，旧测量自然过期）；
  - `trusted==false`（0x24 过期 / 串口断开 / 重连 / 未启用 0x24）→ `reset()` 清空；
  - `age_s()`：无测量 / 时间戳缺失 / 时钟回退 → `+inf`；`fresh(now, timeout)` 用独立 `bullet_speed_measurement_timeout_ms`。
- `hero_vision/io/gimbal/gimbal_bridge_client.cpp`：`on_shoot_status()` 只把 `last_shoot_status_time_`
  用于“状态帧年龄诊断”；弹速新鲜度改由 `bullet_speed_cache_.fresh(...)` 判定。
- `measured / fixed / fallback` 三态优先级仍完全由 `auto_aim::ul::resolve_bullet_speed()` 唯一实现，未改弹道模型。

**验证证据**（`hero_vision/tests/ul_bullet_speed_cache_test.cpp`，29 项断言全 PASS）

- `bullet_speed_mmps=0 never refreshes measurement timestamp`（连续 10 帧 0 后时间戳仍等于首个非零帧）
- `old measurement expires after 1s even though 0x24 frames keep arriving`
- `measured speed becomes untrusted right after the 200 ms window`
- `untrusted status frame (disconnect/stale) clears the cache` / `zero speed after reconnect does not resurrect old value`
- `fallback speed is usable for planning but never trusted`
- `clock going backwards -> infinite age (fail-closed)`

### 2.2 规划弹速与火控可信度快照统一

**根因**
规划用 `gs.bullet_speed`（`GimbalState` 里的浮点快照），火控另调用 `gimbal.bullet_speed_status()`；
两者可能来自不同的时刻/来源（规划用 25 m/s 回退值算弹道，火控却用另一份“可信”弹速授权）。

**修改位置**
- `hero_vision/src/standard_mpc.cpp`（UL 分支）：规划线程每轮只取**一次**
  `const auto speed_snapshot = gimbal.bullet_speed_status();`
  - `planner.plan(target, speed_snapshot.mps, ...)`；
  - `FireControlInput.bullet_speed_trusted/source` 取自同一份快照；
  - MPC 与输出安全检查结束后，再取一次状态并调用
    `auto_aim::ul::evidence_still_valid(start, end)`：
    只要“规划开始时没有可信证据 / 结束时已失效 / 来源变化 / 数值变化 / 实测不再新鲜”，本帧禁止开火
    （计数 `speed_evidence_invalidated` 并在退出时打印）。
- `hero_vision/tasks/auto_aim/planner/ul_fire_control.{hpp,cpp}`：新增纯函数 `evidence_still_valid()`。
- `hero_vision/tests/ul_offline_link_test.cpp`：同一语义（离线链路程序与主程序行为一致）。
- 原英雄 / UC 分支保持 `planner.plan(target, gs.bullet_speed, ...)` **不变**。

**验证证据**
- `accepted fixed speed is trusted and used for planning`
- `unchanged fixed-speed evidence stays valid across one planning cycle`
- `revoked fixed speed invalidates the planning-time evidence`
- `source switch (fixed -> measured) invalidates the old trajectory evidence`
- `expired measured evidence cannot endorse the old trajectory`
- `fallback speed can never satisfy the fire evidence check`

### 2.3 跨线程目标快照

**根因**
`ThreadSafeQueue<std::optional<Target>, true>` 与两个 `atomic<bool>/atomic<double>` 分离传递观测状态：
相机线程与规划线程并行时会出现“第 N 帧 Target + 第 N+1 帧观测状态”，
或在 MPC 求解期间沿用旧年龄快照。

**修改位置**
- `hero_vision/tasks/auto_aim/planner/ul_target_packet.hpp`（新）：`TargetPacket{target, has_observation, last_observation_time, frame_time}`
  与 `target_observation_age_s(packet, now)`：
  无观测 / 无目标 / 时间戳为 epoch / 观测晚于帧 / 观测晚于 now → `+inf`。
- `hero_vision/src/standard_mpc.cpp`
  - 队列改为 `ThreadSafeQueue<auto_aim::ul::TargetPacket, true> target_queue(1);`（长度 1、满时覆盖旧值策略不变）；
  - 相机线程：`tracker.track()` 之后一次性构造 packet（`targets.front()`、`has_observation()`、
    `last_observation_time()`、`t`）并**只 push 一次**；
  - 规划线程：**一次** `front()` 取整包，保持 `front()`（不改 `pop()`）；
    MPC 与 `ul::evaluate()` 安全检查完成后，用当前 `steady_clock` 重算年龄再传入 `ul::evaluate()`；
  - 删除 `target_observed` / `target_observation_age_s` 两个 atomic；
  - 模式切换（`last_mode != mode`）时 `target_queue.clear()` + `push(empty_target_packet())`，
    从 AUTO_AIM 切出再进入不会复用旧目标。
- Tracker 的 `last_observation_time_` / 观测更新逻辑**未改**（EKF、数据关联、状态机零改动）。

**验证证据**（`hero_vision/tests/ul_target_packet_test.cpp`，16 项断言全 PASS，真实双线程 + 循环屏障）

- `N-th target never mixed with N+1-th observation timestamps`
- `queue length 1 overwrites old data with the newest complete packet`
- `30 ms old observation is still fresh (fire allowed)` / `age recomputed after MPC (110 ms) rejects fire with target_observation_stale`
- `target missing -> +inf` / `never observed -> +inf` / `unset observation timestamp -> +inf`
- `unset frame timestamp -> +inf` / `observation later than now (clock went backwards) -> +inf`
- `observation newer than its own frame -> +inf`
- `mode switch replaces the stale packet with an empty snapshot`

### 2.4 UL 不需要的打符入口隔离

**根因**
UL 与原英雄共用 `standard_mpc.cpp`，UL 仍保留 `SMALL_BUFF` / `BIG_BUFF` 分支，
会构造 `Buff_Detector/Buff_Solver/SmallTarget/BigTarget/Aimer` 并可能产生打符开火请求。

**修改位置**（`hero_vision/src/standard_mpc.cpp`）
- 打符对象构造整块包在 `#ifndef SP_VISION_UL_ROS2 ... #endif` 中 —— UL 版本根本没有这些对象；
- 打符处理分支同样编译期隔离：UL 侧只剩
  `SMALL_BUFF/BIG_BUFF → gimbal.send(false,false,0,0,0,0)` + 一次性告警
  `[UL-Scope] 收到打符模式(...)：UL 普通自瞄不支持打符，已强制 IDLE 且不产生开火请求`；
- `auto_buff` 源码、CMake 依赖结构均未改动。

**验证证据**（预处理级，非运行时推断）

```bash
# UL 版 TU（使用 build_ul 真实编译参数）
$ g++ -E -P <standard_mpc_ul 的 DEFINES/INCLUDES> src/standard_mpc.cpp | grep -c buff_aimer
0
$ ... | grep -c buff_small_target
0
$ ... | grep -c 'Buff_Detector'
2        # 仅头文件里的 class 声明，无任何实例化
# 原英雄 TU
$ g++ -E -P <standard_mpc 的 DEFINES/INCLUDES> src/standard_mpc.cpp | grep -c buff_aimer
3
```

即：UL 编译产物中不存在 `buff_aimer` 调用、不存在打符 target 实例；
原英雄仍保留 3 处 `buff_aimer` 调用（小符/大符逻辑不变）。

### 2.5 0x24 协议字段校验

**根因**
`status.can_fire = frame.payload[0] != 0U;` 会把 2、255 等非法编码解释为 `true`，
并且该帧仍会刷新 `can_fire` 有效期窗口。

**修改位置**（`engineer_up/.../ul_bcp_bridge/src/bcp_codec.cpp::decode_shoot_status_provisional`）

```cpp
if (frame.payload[0] > 1U) return std::nullopt;      // can_fire 只接受 0/1
const std::uint8_t launcher_raw = frame.payload[6];
if (launcher_raw > 3U && launcher_raw != 255U) return std::nullopt;   // 已声明枚举
status.can_fire = frame.payload[0] == 1U;
// reject_reason 语义未确认：原样透传，不强制 reject_reason==0 <-> can_fire=true
```

`bcp_bridge_node.cpp`：解码失败 → `++payload_errors_`、`++shoot_status_decode_rejections_`、
限频告警，**不更新** `last_shoot_status_`、**不刷新** `shoot_status_hold_`。
0x24 provisional 标识与“默认禁火”策略保留；0x22/0x23/0x24 帧结构未改动。

**验证证据**（`fire_gate_tests.cpp`，43 项断言全 PASS）

- `can_fire=2 is rejected (decode failure, never treated as true)`
- `can_fire=255 is rejected (decode failure, never treated as true)`
- `illegal launcher_state enum is rejected` / `launcher_state=255 (unknown/fault) is still a legal enum`
- `unknown reject_reason is passed through without imposing a relation on can_fire`
- `illegal 0x24 never refreshes the can_fire validity window`
- 原有 `0x24 超时撤销许可`（`beyond hold window revokes permission`）保持 PASS

### 2.6 Bridge 开火计数

**根因**
`io_tick()` 在 `serial_.write_all()` **之前**就执行
`if (had_fire_request && fire_now.allow_request) ++fire_requests_forwarded_;`，
写失败时也被计入；同时存在 `fire_requests_forwarded_` / `wire_fire_requests_` 两个口径，
日志与诊断可能互相矛盾。

**修改位置**（`bcp_bridge_node.cpp` + `fire_gate.{hpp,cpp}`）
- 新增纯函数 `bool frame_is_fire_request(const std::vector<std::uint8_t>&)`：
  “最终帧是否仍是 0x22 + mode=2”；
- `switch(action)` 的 `kPassThrough` 分支**不再计数**；
- 计数唯一入口：

```cpp
if (!serial_.write_all(frame)) { ...; break; }        // 写失败 -> 不计数
if (ul_bcp::frame_is_fire_request(frame)) {
  ++wire_fire_requests_;                              // 唯一权威计数
}
```

- 删除成员 `fire_requests_forwarded_`、`vision_fire_requests_forwarded_`；
  诊断里 `fire_requests_forwarded`、`vision_fire_requests_forwarded`、`wire_fire_requests`
  **三个历史字段名统一映射到 `wire_fire_requests_`**；
- 保留 `vision_fire_requests_received / fire_requests_rejected / blocked_by_can_fire /
  blocked_by_stale_status / blocked_by_invalid_command / blocked_at_write /
  fire_write_idle_replacements` 等分阶段计数；
- 保留 `recheck_fire_before_write()`、许可撤销降级（mode=2 → mode=1）、无效帧 IDLE、串口断线保护；
- 注释与文档明确：**成功写出 ≠ H723 已击发，`actual_fire` 未知**。

**验证证据**
- 单测：`mode=2 frame counted as fire request`、`mode=1 frame is not a fire request`、
  `serial write failure never increments the forwarded counter`、
  `permission revoked before write -> downgraded to mode=1, not counted`
- 虚拟 H723 实测（§8）：视觉转发 76 → Bridge 收到 76 → **成功写出 75** → 虚拟 H723 实收 **75**，
  三个诊断字段同为 75，`blocked_at_write=0`、`rejected=0`、`idle_replacements=0`。

- `no fire request right after re-entering AUTO_AIM`


### 2.7 Bridge 旧参数兼容

**根因**
`auto_fire_enabled_ = auto_fire_param || legacy_allow_param;`
当新参数被显式关闭（`auto_fire_enabled=false`）而旧 `allow_fire_requests=true` 时，
旧配置会把关闭意图重新打开。

**修改位置**
- `fire_gate.hpp/.cpp`：新增纯函数
  `resolve_auto_fire_authorization(AutoFireParamInput) -> {enabled, conflict, legacy_migrated}`；
- `bcp_bridge_node.cpp`：用
  `get_node_parameters_interface()->get_parameter_overrides()` 区分“显式设置”与“默认值”，规则：

| 新参数 | 旧参数 | 结果 |
|---|---|---|
| 未显式设置 | 未显式设置 | **关闭**（默认） |
| 未显式设置 | 显式 | 按旧值迁移 + deprecation WARN |
| 显式 | 未显式设置 | 按新值 |
| 显式 | 显式且同值 | 按新值 + 迁移提示 |
| 显式 | 显式且不同值 | **冲突 → 强制关闭 + ERROR 告警（fail-closed）** |

- 客户端不再有第二个自动开火总闸（`configs/ul_bridge_client*.yaml` 里已无 `allow_fire_requests`）；
- 全仓 `--include=*.py/*.yaml/*.sh` 检索：`allow_fire_requests` **仅存在于 Bridge 的兼容参数声明**，
  launch / yaml / 脚本无残留；
- 三个 launch 的 `auto_fire_enabled` 默认 `False`（`ul_virtual_bridge.launch.py` 由 launch 参数控制，默认 false）。

**验证证据**
- `no parameter set -> auto fire disabled by default`
- `legacy allow_fire_requests=true is migrated when auto_fire_enabled is not set`
- `explicit auto_fire_enabled=false wins over legacy allow_fire_requests=true (fail-closed)`
- `conflicting values are always fail-closed`
- `identical true values enable auto fire with a migration warning`
- 虚拟 H723 现场日志：`Host auto-fire master switch is ON ...` 只在显式 `auto_fire_enabled:=true` 时出现。

---

## 3. 当前完整火控流程图

```
┌──────────────────────── 相机线程（main） ────────────────────────┐
│ camera.read(img,t) → yolo.detect → tracker.track(armors,t)       │
│   构造 TargetPacket{ target, has_observation,                    │
│                      last_observation_time, frame_time }         │
│   target_queue.push(packet)            （长度1，满时覆盖）        │
│ 模式切换（任意方向）：queue.clear() + push(empty_packet)          │
└───────────────────────────────┬──────────────────────────────────┘
                                │ 单次 front()（完整快照）
┌───────────────────────────────▼──────────── 规划线程 ─────────────┐
│ speed_snapshot = gimbal.bullet_speed_status()   ← 规划/火控共用    │
│ plan = planner.plan(target, speed_snapshot.mps, yaw, yaw_vel,pitch)│
│                                                                    │
│ ① ul::evaluate(SafetyInput)   ← 输出安全层（限值/连续性/降级）      │
│    allow_control? ──否──► gimbal.send(IDLE)  → 结束本帧            │
│         │是                                                        │
│ ② 观测年龄 = now - packet.last_observation_time （现在重算）        │
│ ③ speed_end = gimbal.bullet_speed_status()                         │
│    evidence_still_valid(start,end)? 否 → 本帧 trusted=false        │
│ ④ ul::evaluate(FireControlInput) → vision_wants_fire / reason      │
│ ⑤ gimbal.send(control, vision_wants_fire, yaw, yaw_vel, yaw_acc,pitch)
└───────────────────────────────┬──────────────────────────────────┘
                                │ ROS2 /ul/gimbal/command
┌───────────────────────────────▼──── GimbalBridgeClient ───────────┐
│ mode = IDLE / AIM / AIM_AND_REQUEST_FIRE                          │
│  fire 请求仅在 launcher_installed=true 时置为 MODE_AIM_AND_REQUEST_FIRE │
│  弹速三态：measured(0x24 且新鲜) > fixed(明确验收) > fallback(仅规划) │
└───────────────────────────────┬──────────────────────────────────┘
                                │ ROS2 /ul/gimbal/command
┌───────────────────────────────▼──── ul_bcp_bridge ────────────────┐
│ 回调层：auto_fire_enabled && serial_online && 0x24 可信 && 未超时    │
│         && mcu_can_fire  → 否则 mode=2 降级 mode=1                 │
│ 实时槽（latest-value）→ io_tick(2ms)：写前再复核一次 FireGate       │
│         mode=2 且许可撤销 → 降为 mode=1；坏帧 → IDLE               │
│         write_all 成功 && 最终帧仍为 mode=2 → wire_fire_requests++  │
└───────────────────────────────┬──────────────────────────────────┘
                                │ BCP 0x22（唯一串口持有者）
┌───────────────────────────────▼────────────── H723 ───────────────┐
│ 最终击发权在 H723：摩擦轮/热量/机构/首发确认/手瞄仲裁               │
│ 回传 0x23 云台反馈、0x24 provisional 状态（can_fire / 弹速 / 状态） │
└────────────────────────────────────────────────────────────────────┘
```

---

## 4. 各层开火与拒绝条件

| 层 | 位置 | 开火/放行条件 | 拒绝表现 | 拒绝原因枚举 |
|---|---|---|---|---|
| 1 视觉目标 | `ul_fire_control` 第 1 层 | `plan != nullptr && target 有值` | 拒绝 | `no_target` |
| 2 观测时效 | 第 2 层 | `has_observation && 0 <= age <= target_stale_ms(100ms)` | 拒绝 | `target_observation_stale` |
| 3 弹道 | 第 3 层 | `plan.control == true` | 拒绝 | `ballistic_invalid` |
| 4 弹速可信 | 第 4 层 | 同一快照 `trusted==true` **且** 规划结束时 `evidence_still_valid()` | 拒绝 | `bullet_speed_untrusted` |
| 5 MPC 收敛 | Planner | `mpc_yaw_ok && mpc_pitch_ok`（Q/R/HORIZON 未改） | 拒绝 | `yaw_mpc_not_converged` / `pitch_mpc_not_converged` |
| 6 轨迹/规划角误差 | Planner | `gate_mpc_tracking_ok && gate_plan_shoot_ok` | 拒绝 | `mpc_tracking_error` / `plan_shoot_error` |
| 7 实际云台到位 | Planner + 本模块复核 | `|gimbal_shoot_error|<=3°`、`|gimbal_pitch_error|<=3°`（Pitch 门控必须已启用） | 拒绝 | `gimbal_yaw_not_in_place` / `gimbal_pitch_not_in_place` |
| 8 反馈时效 | 客户端 | 0x23 在线且未超时（150ms） | 拒绝（IDLE） | `gimbal_feedback_invalid` |
| 9 输出安全层 | `ul_output_safety` | 限值内、连续性通过、无降级 | 拒绝（IDLE） | `output_safety_rejected` |
| 10 发射机构 | 客户端配置 | `launcher_installed=true` | 只瞄准（mode=1） | `launcher_not_installed` |
| 11 上位机总闸 | Bridge 参数 | `auto_fire_enabled=true`（默认 false，冲突 fail-closed） | 降级 mode=1 | Bridge `kHostFireDisabled` |
| 12 0x24 可信/新鲜 | Bridge | 收到过合法 0x24 且未超 `can_fire_hold_ms(250)` | 降级 mode=1 | `kStatusUntrusted` / `kStatusStale` |
| 13 MCU 许可 | Bridge | `0x24.can_fire == 1`（2/255 等非法编码 → 解码失败，等同不可信） | 降级 mode=1 | `kMcuRejected` |
| 14 写前复核 | Bridge io_tick | 写出瞬间重新判 11–13 | 降级 mode=1 / 坏帧 IDLE | `kDowngradedToAim` / `kReplacedByIdle` |
| 15 串口 | Bridge | `write_all()` 成功 | 清队列、许可作废 | 计数不增加 |

---

## 5. 自动开火默认配置与授权方式

| 开关 | 位置 | 默认 | 说明 |
|---|---|---|---|
| `auto_fire_enabled` | Bridge 参数 | **false** | 上位机自动开火**唯一**总授权；显式与旧参数冲突时强制 false |
| `allow_fire_requests` | Bridge 参数 | 已弃用 | 仅当 `auto_fire_enabled` 未被显式设置时作为迁移别名 |
| `provisional_0x24_enabled` | Bridge 参数 | 硬件 launch **false** / 虚拟 launch true | 关闭时“无 0x24 → 永远禁火” |
| `can_fire_hold_ms` | Bridge 参数 | 250 | `can_fire` 暂定有效期 |
| `launcher_installed` | 客户端 yaml | **false** | 客户端唯一负责的开火条件 |
| `require_bullet_speed_trusted` | 客户端 yaml | **true** | 只允许 measured / 明确验收的 fixed |
| `fixed_bullet_speed_mps / _trusted` | 客户端 yaml | 0.0 / false | 未验收固定值 |
| `default_bullet_speed_mps` | 客户端 yaml | 25.0 | **仅规划**，永不授予开火 |
| `bullet_speed_measurement_timeout_ms` | 客户端 yaml | 200（新） | 实测弹速独立有效期 |
| `target_stale_ms` | 客户端 yaml | 100 | 真实装甲板观测最大年龄 |
| `fire_yaw_error_deg / fire_pitch_error_deg` | 客户端 yaml | 3.0 / 3.0（**待实车标定**） | 云台到位门控 |

**授权方式**：真实上车必须**同时**满足
① 客户端 `launcher_installed: true`（且弹速可信）→ 视觉发出 mode=2；
② Bridge `auto_fire_enabled:=true`；
③ H723 回 0x24 `can_fire=1` 且未超 250 ms。
三者缺一，mode=2 不会写出。默认配置文件下**不可能**出现 mode=2。

---

## 6. 全部编译及单元测试结果（本轮实际执行）

### 6.1 编译

| 命令 | 退出码 | 结果 |
|---|---|---|
| `colcon build --packages-select ul_bcp_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release` | 0 | `Finished <<< ul_bcp_bridge [12.2s]` |
| `cmake -S . -B build_ul -DCMAKE_BUILD_TYPE=Release -DCeres_DIR=/usr/lib/cmake/Ceres -DOpenVINO_DIR=/usr/lib/cmake/openvino2024.4.0` | 0 | `UL offline link test enabled`，配置完成 |
| `cmake --build build_ul --target ul_bullet_speed_cache_test ul_target_packet_test ul_fire_control_test ul_output_safety_test -j` | 0 | 4 个测试目标全部生成 |
| `cmake --build build_ul --target standard_mpc_ul -j` | 0 | UL 主程序生成（含新的 `gimbal_bridge_client.cpp`） |
| `cmake --build build_ul --target standard_mpc ul_offline_link_test -j` | 0 | **原英雄** `standard_mpc` 与离线链路程序生成 |
| 全量日志 `grep -c 'warning:'` | — | **0** |

### 6.2 Bridge 测试（`colcon` 工作区 ctest）

```bash
cd engineer_up/build/ul_bcp_bridge && ctest --output-on-failure
```

| 测试 | 结果 |
|---|---|
| `ul_bcp_codec_tests` | Passed（含 0x24 新增校验路径的回归） |
| `fire_gate_tests` | Passed（43 项断言，本轮新增 21 项） |
| `gimbal_angle_adapter_tests` | Passed |
| `chassis_stage2_tests` | Passed |
| `legacy_codec_tests` | Passed |
| `virtual_h723_tests` | Passed |
| 汇总 | **100% tests passed, 0 tests failed out of 6** |

### 6.3 视觉侧单元测试

| 可执行 | 结果 | 检查项 |
|---|---|---|
| `ul_fire_control_test` | PASS（exit 0） | 34 项 |
| `ul_output_safety_test` | PASS（exit 0） | 69 项检查，0 失败 |
| `ul_bullet_speed_cache_test`（新） | PASS（exit 0） | 29 项 |
| `ul_target_packet_test`（新） | PASS（exit 0） | 16 项 |
| `quintic_trajectory_test` | PASS（exit 0） | 轨迹拟合 |
| `planner_test_offline` | exit 0（无参数时打印用法，未触发断言） | — |

合计 **148 项**视觉侧断言 0 失败。

> 透明说明：`ul_target_packet_test` 首版把 `FireControlInput.target_valid` 硬编码为 `true`，
> 于是“无目标”用例实际命中的是 `target_observation_stale` 而非 `no_target`。
> 修正方式是让测试的取值方式与主程序一致（`target.has_value()`），
> **没有**放宽任何安全判定或改期望值；`ul_fire_control_test` / `ul_output_safety_test`
> 的既有断言与安全参数均未改动。

---

## 7. 620 帧真实算法回归与虚拟 H723 结果

### 7.1 620 帧全链路（默认禁火配置）

```bash
cd hero_vision && bash scripts/run_ul_offline_link_test.sh
# 退出码 0，总结果 PASS
```

| 指标 | 数值 |
|---|---|
| 读取帧数 | **620** |
| 检测到装甲板帧数 | 482（77.7%） |
| 有目标帧数 | 568 |
| 实际调用求解器帧数 | 478（`plans_mpc_ok`） |
| 输出安全层放行 / 拒绝 | 564 / 4（2 次 yaw 速度越界、2 次 yaw 跳变） |
| 安全层改动合法 MPC 数值的帧数 | **0** |
| `planner.fire=true` / 视觉 wants_fire / client_request | 0 / 0 / 0 |
| 实际转发 fire | **0** |
| Bridge `fire_requests_forwarded` | **0**（`fire_gate_reason=1` → `kHostFireDisabled`） |
| 虚拟 H723 收到 mode=2 | **0** |
| 链路 | client_tx 621 / client_rx 1969，feedback 93.5 Hz，0 校验错、0 非有限值 |

结论：真实算法（YOLO/Solver/Tracker/MPC）路径未变，默认配置下**结构性禁火**。

### 7.2 虚拟 H723 开火链路专项（隔离环境，放宽容差）

为了验证 mode=2 的完整链路与计数口径，使用 `/tmp/ul_probe_client.yaml`
（`launcher_installed=true`、`fixed_bullet_speed_mps=25 trusted`、到位容差 180°/90°、
`auto_fire_enabled:=true`、虚拟 H723 `--allow-fire-permit`）。**该配置只用于协议与计数验证，
不代表命中精度验收。**

```bash
FRAMES=150 bash /tmp/ul_fire_probe_round7.sh
```

| 环节 | 数值 |
|---|---|
| 读取帧数 | 150 |
| 视觉 `vision_wants_fire` / `client_fire_request` | 76 / 76 |
| 测试程序实际转发 fire | 76 |
| Bridge `vision_fire_requests_received` | 76 |
| Bridge **成功写出** mode=2（`wire_fire_requests`） | **75** |
| 虚拟 H723 实收 mode=2 | **75** |
| `fire_requests_rejected` / `blocked_at_write` / `idle_replacements` | 0 / 0 / 0 |
| `shoot_status_decode_rejections` | 0 |
| 诊断字段 `fire_requests_forwarded` / `vision_fire_requests_forwarded` / `wire_fire_requests` | 75 / 75 / 75（同一来源） |

76 → 75 的 1 帧差值来自测试结束瞬间实时槽被 IDLE 安全帧覆盖（latest-value 合并），
**不是**写失败或降级；因此“成功写出 75 == 下位机实收 75”严格 1:1。


---

## 8. 实际串口写出 mode=2 的统计口径

**唯一权威计数**：`wire_fire_requests_`（`bcp_bridge_node.cpp`）。

计数成立需**同时**满足：

1. 帧内容本身合法（`Codec::decode_raw_frame` 成功、`id == 0x22`）；
2. `recheck_fire_before_write()` 返回 `kPassThrough`（未被替换为 IDLE、未被降级为 mode=1）；
3. `serial_.write_all(frame)` 返回成功；
4. 写出后用 `frame_is_fire_request(frame)` 复核**最终帧**仍是 `0x22 + mode=2`。

不计数的情况：写失败、被降级为 mode=1、坏帧被替换为 IDLE、非 0x22 帧。

**字段映射**（兼容旧日志，但只有一份真值）：

| 诊断字段 | 取值 |
|---|---|
| `wire_fire_requests` | `wire_fire_requests_` |
| `fire_requests_forwarded` | `wire_fire_requests_`（旧名别名） |
| `vision_fire_requests_forwarded` | `wire_fire_requests_`（旧名别名） |

**分阶段独立计数**（互不混用）：`vision_fire_requests_received`、
`fire_requests_rejected`、`vision_fire_requests_blocked_by_can_fire`、
`..._blocked_by_stale_status`、`..._blocked_by_invalid_command`、
`..._blocked_at_write`、`fire_write_idle_replacements`。

**语义边界**：以上全部只描述“上位机成功写出了开火请求”。
H723 是否击发（`actual_fire`）**没有**任何上位机计数器可推断，
凡是宣称“已击发/已命中”的结论都必须来自下位机/实车证据。

---

## 9. 与原英雄、UC 的兼容性检查

| 项 | 检查方式 | 结果 |
|---|---|---|
| 原英雄 `standard_mpc` 编译 | `cmake --build build_ul --target standard_mpc` | 成功（exit 0） |
| 原英雄打符逻辑不变 | 预处理计数 `buff_aimer` = 3；小符/大符分支代码逐字未改 | 保留 |
| UL 不执行打符分支 | UL TU 预处理 `buff_aimer` = 0、`buff_small_target` = 0 | 编译期移除 |
| UL 打符模式行为 | `SMALL_BUFF/BIG_BUFF` → `send(false,false,0,0,0,0)` + 一次性告警 | 安全 IDLE，无开火请求 |
| `tasks/auto_buff/**` 未改动 | 文件 mtime 仍为 07-13；本轮未编辑 | 未改动 |
| UC 路径不受影响 | 本轮未触碰 `io/gimbal/gimbal.*`、`planner.cpp` MPC 参数、`auto_buff` | 不受影响 |
| 原英雄/UC 弹速获取方式 | `#else` 分支仍为 `planner.plan(target, gs.bullet_speed, ...)` | 不变 |
| BCP 帧结构 | 未修改 `bcp_codec.hpp` 任何帧定义 | 不变 |
| H723 固件 | 未修改 `Engineering_Robot_H723_/` | 不变 |

---

## 10. 真实 H723 仍需确认的事项（不属于本轮上位机冻结范围）

1. **0x24 `can_fire` 编码**：本上位机只接受 0/1；若电控使用其它编码需同步修改（否则永不放行）。
2. **0x24 `bullet_speed_mmps == 0` 语义**：无弹 / 未标定 / 传感器失效？当前按“本帧无可用测量”处理，
   需要电控书面确认后才能改为其它语义。
3. **0x24 `launcher_state` 枚举**：本上位机接受 0/1/2/3/255，其它值整帧丢弃；
   需确认 H723 实际取值集合，避免误丢合法状态。
4. **0x24 `reject_reason` 语义**：未确认，故不做任何强制关系；需电控给出取值定义后才能用于排障/门控。
5. **0x24 上报周期与首帧**：`can_fire_hold_ms=250` 的暂定值需按实际上报周期与抖动复核。
6. **手瞄/自动模式仲裁**：H723 侧拥有最终击发权，需实车确认切模式时不出现“自动残留一发”。
7. **真实射击状态回传**：`actual_fire` 目前无任何反馈通道，需协议新增或实测确认。
8. **云台动态跟踪与弹着精度**：3° 到位容差、Pitch 门控阈值均为待标定值，需实车打靶确认。
9. **断线重连演练**：拔串口 / H723 重启 / 视觉进程重启三种场景需实车演练一次（虚拟环境已覆盖逻辑）。

---

## 11. 尚未解决的问题及其严重程度

| # | 问题 | 严重程度 | 现状与处理 |
|---|---|---|---|
| 1 | 0x24 字段语义（`can_fire` 编码 / 0 弹速 / `launcher_state` / `reject_reason` / 周期） | **高（阻塞实车）** | 默认全部 fail-closed；需电控确认后仅改解码白名单，不动门控结构 |
| 2 | 无 `actual_fire` 反馈通道 | **高（阻塞验收结论）** | 报告与日志显式标注“不可推断”；需协议补充 |
| 3 | 3° 到位容差与 Pitch 阈值未标定 | 中 | 代码已就绪，待实车打靶；不改算法 |
| 4 | Bridge 诊断的 1 Hz 采样会让离线程序统计到“滞后值” | 低（仅诊断） | 本轮已用直连 `/ul/bcp/diagnostics` 抓最终帧核对（75 vs 73）；属观测方法差异，非计数错误 |
| 5 | 云端 `SMALL_BUFF/BIG_BUFF` 被 UL 忽略（H723 若强行要求打符则无响应） | 低（设计取舍） | UL 仅普通自瞄，按需求强制 IDLE；如需打符须另立版本 |
| 6 | 虚拟环境无位置环、0x24 弹速恒 0 | 低（环境限制） | 默认配置下 0/620 开火符合 fail-closed 设计；仅在放宽容差的 /tmp 配置下验证协议链路 |

---

## 12. 冻结结论

**PASS：上位机 UL 普通自瞄火控代码可以冻结。**

- 七项缺陷全部修复，且每项都有可复现的专项测试（而非复述历史 PASS）；
- 编译链（原英雄 / UL / 离线链路）与 6 项 Bridge 测试、148 项视觉侧断言全部通过；
- 620 帧真实算法回归保持原算法且默认禁火；
- 虚拟 H723 的开火链路计数“成功写出 == 下位机实收”，口径唯一且可核对；
- 未提交 Git、未推送、未部署真实发射机构、未修改 H723 固件与 BCP 帧结构。

**冻结后的变更纪律**：不再新增火控门控、状态机或控制调参项；
只有出现明确的实车故障证据、安全问题或正式协议变更时才允许改动，
并且必须重新跑完本报告 §6–§8 的全部检查。

### 12.1 本轮复现命令清单

```bash
# 1) Bridge 编译 + 测试
cd /home/ssy/ros_ws/sp_heavy_ul/engineer_up
source /opt/ros/humble/setup.bash
colcon build --packages-select ul_bcp_bridge --cmake-args -DCMAKE_BUILD_TYPE=Release
cd build/ul_bcp_bridge && ctest --output-on-failure

# 2) 视觉侧编译（UL + 原英雄 + 测试）
cd /home/ssy/ros_ws/sp_heavy_ul/hero_vision
source /opt/ros/humble/setup.bash && source ../engineer_up/install/setup.bash
cmake -S . -B build_ul -DCMAKE_BUILD_TYPE=Release \
      -DCeres_DIR=/usr/lib/cmake/Ceres -DOpenVINO_DIR=/usr/lib/cmake/openvino2024.4.0
cmake --build build_ul --target standard_mpc_ul standard_mpc ul_offline_link_test \
      ul_fire_control_test ul_output_safety_test ul_bullet_speed_cache_test ul_target_packet_test -j$(nproc)

# 3) 视觉侧单元测试
./build_ul/ul_fire_control_test && ./build_ul/ul_output_safety_test \
 && ./build_ul/ul_bullet_speed_cache_test && ./build_ul/ul_target_packet_test

# 4) 620 帧全链路（默认禁火）
bash scripts/run_ul_offline_link_test.sh

# 5) 虚拟 H723 开火链路（隔离环境，放宽容差）
FRAMES=150 bash /tmp/ul_fire_probe_round7.sh
```

### 12.2 关键日志位置

| 内容 | 路径 |
|---|---|
| 620 帧报告 / 逐帧 CSV / 三方日志 | `/tmp/ul_offline_link_logs/{report.json,frames.csv,ul_offline_link_test.log,bridge.log,virtual_h723.log}` |
| 虚拟 H723 开火专项 | `/tmp/ul_fire_probe_logs/{test.log,bridge.log,virtual_h723.log,diagnostics.log,diagnostics_final.json}` |
| Bridge ctest | `/home/ssy/ros_ws/sp_heavy_ul/engineer_up/build/ul_bcp_bridge/Testing/` |

| 16 最终击发 | H723 | H723 自身条件（**未上线确认**） | 上位机不可见 | `actual_fire` 未知 |
