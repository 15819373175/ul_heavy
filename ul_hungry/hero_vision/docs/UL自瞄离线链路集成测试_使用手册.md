# UL 自瞄离线链路集成测试 · 使用手册

> 生效日期：2026-11-22
> 适用：`hero_vision`（上位机）+ `engineer_up/src/rm_communication/ul_bcp_bridge`（下位机桥）
> 一句话：用**真实 demo 视频**驱动**真实 YOLO / Tracker / MPC**，经**真实 BCP 协议**与虚拟 H723 完成一次闭环往返，**全程禁火**。

---

> ## ⚠️ 2026-11-22 二次修订说明（务必先读）
>
> 本手册下方部分章节的**示例输出**与**判定项数量**已随「UL 最小安全增强」变更而过时。
> 权威结论请看 **`docs/UL_MPC_SAFETY_REPORT.md`**。本次变更要点：
>
> 1. **新增上位机安全输出检查**（`auto_aim::ul::evaluate`，`standard_mpc_ul` 与
>    `ul_offline_link_test` 共用同一份实现）。判定项由 7 条增加到 **13 条**，
>    并新增 `[UL 上位机安全输出检查]`、`[bridge 安全门]`（真实诊断计数）两段输出。
> 2. **`0x23 接收帧数` 已改名为 `Bridge 发布的 0x23 解码反馈帧数`**，
>    它统计的是 Bridge 解码后经 ROS2 发布的反馈，**不是物理串口原始帧**。
> 3. **`cleanup()` 不再使用 `pkill -f`**，改为 `setsid` + 进程组回收；
>    第 8 节排障表里“用 `pkill` 清理”的旧建议已不适用（会误杀其他终端）。
> 4. **`adapter error=5` 不再是已知缺陷**：MPC 前馈超 720 °/s 的帧现在由上位机
>    安全门提前拒绝（原因 `yaw_velocity_out_of_range`），bridge 侧拒绝数应为 0。
> 5. `frames.csv` 由 23 列扩到 **41 列**（新增求解器诊断与安全门判定列）。
> 6. 禁火验收改为 **4 条独立判据**，统计缺失会判 FAIL（不再默认通过）。

---

## 1. 这个测试证明什么、不证明什么

| | 内容 |
| --- | --- |
| ✅ 证明 | 真实视频能跑通 YOLO→Tracker→MPC，且输出连续有限 |
| ✅ 证明 | MPC 指令经 `GimbalBridgeClient` → `/ul/gimbal/command` → `ul_bcp_bridge` → **BCP 0x22** 真的到达下位机 |
| ✅ 证明 | 下位机 **BCP 0x23** 反馈真的回到上位机，并被用来决定下一帧的 MPC 起点 |
| ✅ 证明 | 全程 `fire=false`，下位机侧 `mode=2` 计数为 0 |
| ❌ 不证明 | 命中率 / 视觉闭环精度（虚拟 H723 无刚体动力学、无相机渲染） |
| ❌ 不证明 | 真实云台的跟随性能（虚拟 H723 只对 `yaw_velocity` 做积分，无位置环、无限位） |
| ❌ 不证明 | MuJoCo 仿真效果（当前未接入） |

**为什么要说清楚**：这套测试能证明"链路通、算法连续、禁火有效"，但**不能**当作"自瞄打得准"的证据。交差时按上表边界表述。

---

## 2. 前置条件

```bash
# 1) ROS2 环境（脚本内部会自己 source，这里仅确认存在）
ls /opt/ros/humble/setup.bash

# 2) UL 桥工作空间已构建
ls ~/ros_ws/sp_heavy_ul/engineer_up/install/setup.bash

# 3) 上位机测试程序已构建（首次或改动后需要）
cd ~/ros_ws/sp_heavy_ul/hero_vision
./build_ul.sh ul_offline_link_test
```

> 若 `engineer_up` 没构建过：`cd ~/ros_ws/sp_heavy_ul/engineer_up && colcon build --packages-select ul_bcp_msgs ul_bcp_bridge`
>
> 脚本会自己 `source /opt/ros/humble/setup.bash` 和 `engineer_up/install/setup.bash`，**不需要**你预先 source。

---

## 3. 三条命令上手

```bash
cd ~/ros_ws/sp_heavy_ul/hero_vision

# 看全部选项（不会真的开跑）
./scripts/run_ul_offline_link_test.sh --help

# 快速回归：前 90 帧，约 15 秒
./scripts/run_ul_offline_link_test.sh --max-frames=90

# 完整验收：620 帧，约 60 秒
./scripts/run_ul_offline_link_test.sh
```

脚本会依次：起虚拟 H723 → 起 `ul_bcp_bridge` → 跑测试程序 → 杀掉自己起的进程 → 打印 PASS/FAIL。
**它不会残留任何进程**，用 `pgrep -af 'ul_bcp_bridge_node|virtual_h723'` 可自查。

---

## 4. 你会看到什么（逐段对照）

### 4.1 启动阶段

```text
==============================================================
UL 自瞄完整链路离线集成测试
==============================================================
  测试程序 : /home/ssy/ros_ws/sp_heavy_ul/hero_vision/build_ul/ul_offline_link_test
  视频     : .../assets/demo/demo.avi
  视觉配置 : .../configs/demo.yaml
  UL 配置  : .../configs/ul_bridge_client.yaml（allow_fire_requests=false）
  日志目录 : /tmp/ul_offline_link_logs
==============================================================
[1/4] 启动虚拟 H723 ...
        就绪: /dev/pts/12
[2/4] 启动 ul_bcp_bridge ...
        bridge 已独占 /dev/pts/12
[3/4] 运行 ul_offline_link_test（真实算法 + 真实通信往返）...
```

要盯的只有两个：`就绪: /dev/pts/N`（PTY 建立了）和 `bridge 已独占`（串口被 bridge 拿到）。缺任何一个会直接报错退出。

`[Planner] trajectory_type = mpc` 这行证明**走的是 MPC 而不是普通 P 控制**；若不是 mpc，测试程序会直接退出码 3。

### 4.2 算法统计段

```text
[视频检测 / 跟踪 / 规划]
  读取帧数        : 620
  检测到装甲板帧  : 482
  Tracker 有效帧  : 568
  Planner 有效规划: 568
  MPC 收敛规划    : 478
  MPC 求解耗时    : mean 104 us / max 340 us
  非有限输出      : 0
```

`非有限输出 = 0` 是硬指标：出现 NaN/Inf 说明算法炸了。

### 4.3 通信段

```text
[ROS2 / BCP 通信]
  ROS2 指令发送次数 : 568
  0x23 接收帧数     : 2126（原始订阅）
  0x23 通信频率     : 100.9 Hz
  虚拟 H723 收 0x22 : 624
  GimbalBridgeClient: tx=621 rx=2123 chkerr=0 drop=0
```

**这是整个测试最核心的一段**，三项必须同时成立：

| 指标 | 含义 | 异常说明 |
| --- | --- | --- |
| `0x23 通信频率 ≈ 100 Hz` | 下位机反馈真的在跑 | 明显偏低 = 丢帧/节拍问题 |
| `虚拟 H723 收 0x22 > 0` | 指令真的穿过 bridge 落到串口 | 为 0 = 指令没出去 |
| `chkerr=0 drop=0` | 无校验错、无协议错 | 非 0 = 存在帧损坏 |

### 4.4 判定段

```text
判定
==============================================================
  [PASS] 算法通过（真实视频→Target→MPC）
  [PASS] 通信通过（指令经 Bridge→H723→反馈）
  [PASS] 响应通过（仿真云台 yaw 被推动）
  [PASS] 整体集成通过（同一次运行）
  [PASS] BCP 0x22 实际到达虚拟 H723
  [PASS] 全程未发出开火请求（mode=2 计数为 0）
  [PASS] 指令时间戳新鲜、未被 bridge 按超时拒绝
==============================================================
  总结果: PASS
退出码=0
```

---

## 5. 七个判定项各自的通过条件

| # | 判定项 | 通过条件（源码里的判据） | 失败通常意味着 |
| --- | --- | --- | --- |
| 1 | 算法通过 | 有帧被读到、有 Target 生成、有 MPC 输出且全部有限 | 视觉/跟踪/MPC 真出问题 |
| 2 | 通信通过 | `tx > 0` 且 `rx > 0` 且 `chkerr == 0` | 串口没通、协议不匹配 |
| 3 | 响应通过 | 0x23 反馈的 yaw 跨度 `> 1e-3 rad` | 下位机没按指令动 |
| 4 | 整体集成 | 上述 1~3 在**同一次运行**内同时成立 | 单看某一段会误判 |
| 5 | 0x22 到达 | 虚拟 H723 的 `rx_vision` 计数在测试窗口内增长 | bridge 没发出去 |
| 6 | 禁火 | `fire_sent == 0` 且下位机 `mode=2` 计数 `== 0` | **最严重**，必须停下来查 |
| 7 | 时戳新鲜 | bridge 的 stale/missing 拒绝计数 `== 0` | 上游发得太慢或时间基准错了 |

> 判定 3 只看"云台有没有被推动"，**不看跟随精度**。原因见第 9 节。

---

## 6. 对照实验：自己证明"这测试不是只会 PASS"

> 一个永远 PASS 的测试不可信。下面四组我都实测过，你可以逐条复现。

| 实验 | 命令 | 实测结果 | 它证明了什么 |
| --- | --- | --- | --- |
| **A 基线** | `./scripts/run_ul_offline_link_test.sh --max-frames=90` | 总结果 **PASS**，退出码 **0**；0x23 = 337 帧 @ **100.0 Hz**；虚拟 H723 收 0x22 = **93**；`chkerr=0 drop=0` | 正常路径确实通 |
| **B 砍掉 bridge** | `./scripts/run_ul_offline_link_test.sh --no-bridge --max-frames=90` | 总结果 **FAIL**，退出码 **1**；测试程序自己返回 4，报 `[FATAL] 8.0 s 内未收到有效 0x23 反馈` | 没有转发层，测试**拒绝给结论**，不会睁眼说 PASS |
| **C 砍掉下位机** | `./scripts/run_ul_offline_link_test.sh --no-vh --max-frames=90` | 总结果 **FAIL**，退出码 **1**；同样 `[FATAL] 8.0 s 内未收到有效 0x23 反馈` | 没有反馈来源时同样拒绝给结论 |
| **D 注入 10% 坏帧** | `./scripts/run_ul_offline_link_test.sh --max-frames=90 --corrupt-rate=0.1` | 总结果 **PASS**，退出码 **0**；但 0x23 从 337 帧/100 Hz 掉到 **292 帧 / 86.4 Hz**；`chkerr` 仍是 0 | 坏帧在 **bridge 的串口层**就被校验和丢弃，**没有污染 ROS2 上层**；同时说明反馈频率指标对链路质量敏感 |

**B/C 的完整输出长这样**（可直接贴给评审）：

```text
[1/4] 跳过虚拟 H723（负向对照：下位机不存在）
[2/4] 跳过 ul_bcp_bridge（负向对照：指令无人转发）
[3/4] 运行 ul_offline_link_test（真实算法 + 真实通信往返）...
[Planner] trajectory_type = mpc

[等待] 0x23 反馈上线（最长 8.0 s）...
[FATAL] 8.0 s 内未收到有效 0x23 反馈。请先启动虚拟 H723 与 ul_bcp_bridge。
[4/4] 回收子进程 ...
        已停止虚拟 H723 与 bridge

==============================================================
最终报告
==============================================================
[FAIL] 未生成测试报告 JSON：/tmp/ul_offline_link_logs/report.json
       测试程序退出码：4（日志 /tmp/ul_offline_link_logs/ul_offline_link_test.log）
退出码=1
```

> **D 实验里 `chkerr` 为什么还是 0？**
> 因为坏帧是虚拟 H723 **往外发的时候**故意改坏的，`ul_bcp_bridge` 一收到就校验失败并丢弃，坏帧根本到不了 ROS2 话题。所以 `chkerr` 是"上位机收到的帧里有多少校验错"，正常应恒为 0；想看链路被破坏，要看 `0x23 通信频率` 的下降。

---

## 7. 自己核数据的三种姿势

### 7.1 看结构化报告

```bash
jq '.algorithm, .link, .safety, .verdict' /tmp/ul_offline_link_logs/report.json
```

关键字段及判读：

| JSON 路径 | 含义 | 正常值 |
| --- | --- | --- |
| `algorithm.non_finite_outputs` | NaN/Inf 输出数 | `0` |
| `algorithm.plans_mpc_ok` / `plans_valid` | MPC 收敛帧 / 有规划帧 | 约 84% |
| `algorithm.mpc_solve_us_max` | 单次求解最坏耗时 | 数百 µs |
| `mpc_output.yaw_velocity.abs_max` | 最大 yaw 角速度 | 应 < 12.57 rad/s（720 °/s） |
| `link.feedback_rate_hz` | 0x23 频率 | ≈ 100 |
| `link.feedback_yaw_span` | 反馈 yaw 跨度 | > 1e-3 才算"云台动了" |
| `link.client_checksum_errors` | 上位机侧校验错 | `0` |
| `safety.fire_sent` | 实际发出的开火 | `0` |
| `verdict.*_pass` | 四项判定 | 全 `true` |

### 7.2 看下位机侧计数（最硬的证据）

```bash
grep '\[virtual_h723\]\[stats\]' /tmp/ul_offline_link_logs/virtual_h723.log | tail -3
```

输出形如：

```text
[virtual_h723][stats] rx_vision=51 rx_chassis=436 rx_heartbeat=87 fire_requests=0 yaw_deg=19.2956 pitch_deg=-5.8471
[virtual_h723][stats] rx_vision=95 rx_chassis=537 rx_heartbeat=107 fire_requests=0 yaw_deg=-1.7969 pitch_deg=-8.1515
```

- `rx_vision`：**BCP 0x22 帧真正写进虚拟串口的条数**（逐行递增即为到达）
- `fire_requests`：必须恒为 **0**
- `rx_chassis` / `rx_heartbeat`：其它 BCP 帧，用于确认串口整体在活
- `yaw_deg` / `pitch_deg`：虚拟云台当前的积分角度

这些数由**下位机进程自己**统计，不是上位机自说自话。

### 7.3 用 Excel / pandas 翻逐帧记录

```bash
head -1 /tmp/ul_offline_link_logs/frames.csv
```

```python
import csv
rows = list(csv.DictReader(open('/tmp/ul_offline_link_logs/frames.csv')))
print('帧数            :', len(rows))
print('有目标帧        :', sum(int(r['has_target']) for r in rows))
print('MPC 收敛帧      :', sum(int(r['mpc_ok']) for r in rows))
print('实际发出 0x22 帧:', sum(int(r['command_sent']) for r in rows))
print('fire 被抑制帧   :', sum(int(r['fire_suppressed']) for r in rows))
print('末帧 fb_yaw     :', rows[-1]['fb_yaw'])
```

列说明（挑最常看的）：

| 列 | 含义 |
| --- | --- |
| `frame` / `wall_t` / `recorded_t` | 帧号 / 墙钟时间 / 录像时间戳 |
| `qw qx qy qz` | **录像里的云台姿态**（只喂给 Solver） |
| `fb_yaw fb_pitch` | **0x23 实时反馈**（只喂给 MPC 起点） |
| `cmd_yaw cmd_yaw_vel cmd_pitch` | MPC 实际下发的指令 |
| `target_yaw target_pitch` | MPC 的目标角 |
| `plan_fire` / `fire_suppressed` / `command_sent` | planner 是否想开火 / 是否被抑制 / 本帧是否真发 0x22 |

> `qw..qz` 和 `fb_yaw/fb_pitch` 是**两列不同的东西**，可以逐帧对照，验证系统没有把录像姿态当成实时反馈用（见 9.5）。

---

## 8. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `[ERROR] 测试程序不存在` | 没编译 | `./build_ul.sh ul_offline_link_test` |
| `[ERROR] 未找到 UL 工作空间` | `engineer_up` 没构建 | `cd ../engineer_up && colcon build --packages-select ul_bcp_msgs ul_bcp_bridge` |
| `[ERROR] 未知参数: --xxx` | 参数敲错 | `--help` 看全部选项 |
| `[ERROR] 虚拟 H723 未能建立 /tmp/ul_h723_offline` | 上次运行残留 | `pkill -f virtual_h723.py; rm -f /tmp/ul_h723_offline` |
| `[ERROR] bridge 节点未启动` | 串口被占用 / 上次 bridge 没退 | `pkill -f ul_bcp_bridge_node` 后重跑，并看 `bridge.log` |
| `[FATAL] 8.0 s 内未收到有效 0x23 反馈` | bridge 或虚拟 H723 没起来 | 确认没带 `--no-bridge/--no-vh`；再看 `bridge.log` |
| 0x23 频率明显低于 100 Hz | 机器负载高 / 注入了 `--drop-rate` | 关掉其它重负载后重跑对比 |
| 出现 `adapter error=5` 警告 | MPC 前馈 `yaw_velocity` 超 720 °/s，被 bridge 正确拒绝 | 属**已知缺陷**，见 9.4；不影响判定，但需后续修 |

按 `Ctrl+C` 也是安全的：脚本有 `trap cleanup EXIT INT TERM`，会回收自己起的子进程并删掉 PTY 链接。

---

## 9. 已知局限（交差时要一起说，不能只贴 PASS）

### 9.1 虚拟 H723 没有刚体动力学

它只对 0x22 里的 `yaw_velocity` 做数值积分，没有位置环、没有限位、没有惯量/摩擦/负载。
后果：稳态跟随误差偏大（实测末 1 s yaw 误差 **1.16 rad**、pitch **0.024 rad**，全程最小误差 yaw 0.47 rad）。
**所以判定 3 只判"云台被推动"，不判"跟得准"**——跟得准要靠真车或 MuJoCo。

### 9.2 MPC 收敛率不是 100%

620 帧中 568 帧有规划，其中 **478 帧 MPC 收敛（84%）**，不收敛时会打印
`[Planner] Yaw MPC diverged (status=1 ...)`，planner 回退到上一可用解。
这是目标角突跳时 tinyMPC 的正常表现，**不作为失败判据**，但报告里应如实写出收敛率。

### 9.3 禁火逻辑本次只验证了"不该发时不发"

本次 620 帧 planner **一次都没判定开火**（`plan_fire = 0`），
因此 `fire_sent = 0` 的真实含义是"确实没想发"，
**不是**"想发但被拦住"。

要验证抑制逻辑本身，需要一个 planner 会判定开火的视频段，或人为构造 `fire=true` 的测试。
**这条必须诚实写进结题报告**，否则等于夸大了禁火验证的强度。

### 9.4 MPC 前馈角速度偶尔超协议上限（真缺陷，待修）

`Planner` 输出的 `yaw_velocity` 实测峰值达 **38.45 rad/s**，
而 UL 协议上限是 720 °/s = **12.57 rad/s**。
`ul_bcp_bridge` 的 `gimbal_angle_adapter` 会判越界并以 `error=5` 拒绝该帧——**安全行为是正确的**，
但根因在上游：MPC 前馈没做协议限幅。

> 建议修复：在 `Planner` 输出前对 `yaw_velocity` 做 clamp，
> 不要依赖下位机兜底。**本次未改动算法代码**，作为待办移交。

### 9.5 两个姿态严格分离（不是混用）

| 数据源 | 去向 | 用途 |
| --- | --- | --- |
| `demo.txt` 四元数 | `solver.set_R_gimbal2world(...)` | **仅** PnP 解算 |
| 0x23 反馈 | `planner.plan(..., gs.yaw, gs.yaw_vel, gs.pitch)` | **仅** MPC 起点与安全门 |

两者在 CSV 里是并列的两组列（`qw..qz` vs `fb_yaw/fb_pitch`），可逐帧核对。
本测试**不宣称**视觉闭环或命中率结论。

### 9.6 时间基准是墙钟

按 30 fps 用墙钟铺帧，不是仿真时间；机器负载会轻微影响帧间隔。

### 9.7 尚未接入 MuJoCo

见第 10 节的接口缺口清单。

---

## 10. 接 MuJoCo 还缺哪些接口

| # | 缺口 | 现状 | 需要补的内容 |
| --- | --- | --- | --- |
| 1 | 云台动力学 | `VirtualH723.update()` 是速度积分 + P 控制 | 换成 MuJoCo actuator 模型（惯量/摩擦/限位） |
| 2 | 状态回灌 | 0x23 角度来自积分器 | MuJoCo `qpos/qvel/qacc` → 编码器字段 + `gimbal_mode` 状态机 |
| 3 | 相机链路 | 无渲染 | MuJoCo 渲染，内参/外参对齐 `camera_matrix`、`distort_coeffs`、`R_camera2gimbal`、`t_camera2gimbal`、`R_gimbal2imubody` |
| 4 | 时间同步 | 墙钟 30 fps | MuJoCo 步长 ↔ ROS2 clock ↔ `steady_clock` 显式同步 |
| 5 | 弹道 | 只有 `tools::Trajectory` 解析弹道 | MuJoCo 弹丸刚体 + 重力一致性；`0x24` 的 `bullet_speed` 由发射机构给出（现恒 0，走 `default_bullet_speed_mps=25.0`） |
| 6 | 开火事件 | `mode=2` 仅计数 | 映射为 MuJoCo 发射事件 + 弹丸生成，才能验证 `fire=true` 的实际后果 |
| 7 | 目标运动 | 装甲板来自离线视频 | 装甲板成为带旋转的刚体，驱动视觉与 0x23，才能做闭环 |
| 8 | 限位标定 | `max_abs_pitch_deg`、`max_abs_yaw_velocity_deg_s` 是软门限 | 与 MuJoCo 物理极限对齐，否则仍会出现 9.4 的 `error=5` |

---

## 11. 文件清单

| 文件 | 作用 |
| --- | --- |
| `tests/ul_offline_link_test.cpp` | 测试主体：真实 YOLO/Solver/Tracker/Planner(MPC) + `GimbalBridgeClient` + 原始 0x23 订阅 |
| `scripts/run_ul_offline_link_test.sh` | 一键编排 + 汇总判定 |
| `CMakeLists.txt` | `ul_offline_link_test` 目标（依赖 `ul_bcp_msgs`、`ul_bcp_bridge`，条件同 `standard_mpc_ul`） |
| `engineer_up/.../ul_bcp_bridge/scripts/virtual_h723.py` | 虚拟下位机：PTY + 0x22/0x23 编解码 + `--stats-interval` 计数输出 |
| `docs/UL自瞄离线链路集成测试_使用手册.md` | 本文档 |

产物（默认 `/tmp/ul_offline_link_logs/`）：

| 文件 | 内容 |
| --- | --- |
| `report.json` | `algorithm` / `mpc_output` / `link` / `safety` / `verdict` |
| `frames.csv` | 逐帧记录，620 行 |
| `virtual_h723.log` | 下位机侧 0x22 / fire 计数 |
| `bridge.log` | bridge 启动与安全门日志 |
| `ul_offline_link_test.log` | 算法侧逐帧日志 |

---

## 12. 一页速查

```bash
cd ~/ros_ws/sp_heavy_ul/hero_vision

./build_ul.sh ul_offline_link_test                     # 构建
./scripts/run_ul_offline_link_test.sh --help           # 看选项
./scripts/run_ul_offline_link_test.sh --max-frames=90  # 15 秒快检
./scripts/run_ul_offline_link_test.sh                  # 60 秒全量
./scripts/run_ul_offline_link_test.sh --no-bridge      # 负向：应 FAIL
./scripts/run_ul_offline_link_test.sh --corrupt-rate=0.1  # 故障注入

jq '.verdict, .link, .safety' /tmp/ul_offline_link_logs/report.json
grep stats /tmp/ul_offline_link_logs/virtual_h723.log | tail -1
```

判读顺序：先看 `总结果`，再看 `退出码`，最后看 `verdict` / `link.feedback_rate_hz` / `safety.fire_sent`。


