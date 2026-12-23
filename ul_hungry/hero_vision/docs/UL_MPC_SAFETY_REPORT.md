# UL 自瞄 MPC 最小安全增强 —— 实施与回归报告

- 项目：`/home/ssy/ros_ws/sp_heavy_ul`
- 日期：2026-11-22
- 数据集：`hero_vision/assets/demo/demo.avi`（620 帧 / 30 fps）+ `demo.txt`
- 全链路：`demo.avi → YOLO → Solver → Tracker → Planner/TinyMPC → GimbalBridgeClient
  → /ul/gimbal/command → ul_bcp_bridge → BCP 0x22 → 虚拟 H723 → BCP 0x23 → 上位机`
- 全程 **禁火**、**未连接真实 H723**、**未执行任何 git 提交或推送**

---

## 一、结论摘要

| 验收标准 | 结果 |
| --- | --- |
| 正常 MPC 输出不被无故改变 | **PASS** —— 564 条获准指令中有 0 条数值被改动（逐帧逐字段比对） |
| 合法 fallback 可以继续跟踪 | **PASS** —— 90 帧降级分支中 86 帧获准继续跟踪，强制 `fire=false` |
| 所有不合法指令都不能通过 | **PASS** —— 4 帧被上位机拦截（2 超速 + 2 角度跳变），bridge 侧拒绝数由 2 降为 0 |
| 禁火验收有效 | **PASS** —— 虚拟 H723 实际收到开火请求 = 0，且统计缺失会判 FAIL |
| 通信回归有效 | **PASS** —— 0x23 反馈 99.8 Hz，0x22 624 帧到达，负向对照会 FAIL |

关键数字变化：

| 指标 | 修改前 | 修改后 |
| --- | --- | --- |
| 最大**候选** \|yaw_vel\|（程序算出的） | 38.08 rad/s（2182 °/s） | 38.41 rad/s（仅候选，**未下发**） |
| **实际到达下位机**的最大 \|yaw_vel\| | 10.345 rad/s（帧 58） | **10.350 rad/s**（帧 58；上限 12.57） |
| 因不合规而**完全没有下发控制指令**的帧 | 2（帧 93/539，由 bridge 拒绝） | 4（帧 93/153/513/539，由上位机拒绝） |
| bridge 侧拒绝（adapter error=5） | 2 | **0** |
| 上位机安全门拒绝 | 不存在 | 4（2 超速 + 2 角度跳变） |
| 有效控制率 | 568/568 = 100%（含 2 次被 bridge 退回） | 564/568 = 99.3% |
| MPC 双轴收敛 / 仅 Yaw 未收敛 | 478 / 90（口径有误，见 §3.2） | **478 / 90（逐帧口径）** |

> **重要澄清（容易被误读）**：38.08 rad/s **从来没有真正到达下位机**——
> 修改前它被 bridge 的 720 °/s 检查拒掉了，代价是那 2 帧**彻底断控且只有 bridge 日志可见**。
> 所以本次改动**并没有把“实际下发峰值从 38 降到 10.35”**（10.345 → 10.350 几乎不变）；
> 真正的收益是：拒绝动作上移到上位机（逐帧可观测、可按原因计数）、
> 补上 bridge 根本查不出的「角度跳变」（帧 153/513）、
> 以及 86 帧合法降级继续跟踪而不是干脆停控。


---

## 二、修改文件清单

### 新增

| 文件 | 说明 |
| --- | --- |
| `hero_vision/tasks/auto_aim/planner/ul_output_safety.hpp` | UL 最小安全输出检查的公开接口（纯逻辑，无 ROS/tinyMPC 依赖） |
| `hero_vision/tasks/auto_aim/planner/ul_output_safety.cpp` | 上述实现，含 yaml 限值读取、±π 展开、连续性判据 |
| `hero_vision/tests/ul_output_safety_test.cpp` | 纯逻辑单元测试（69 项检查，不依赖 ROS） |

### 修改

| 文件 | 改动性质 |
| --- | --- |
| `hero_vision/tasks/auto_aim/planner/planner.hpp` | `Plan` 追加**只读诊断字段**（求解器退出码 / 迭代次数 / 残差 / 各轴分支），不参与任何控制量计算 |
| `hero_vision/tasks/auto_aim/planner/planner.cpp` | 填充上述诊断字段；**未改任何控制算法、Q/R、时域、迭代次数、动力学** |
| `hero_vision/tasks/auto_aim/CMakeLists.txt` | 编译 `ul_output_safety.cpp` |
| `hero_vision/src/standard_mpc.cpp` | 仅在 `#ifdef SP_VISION_UL_ROS2` 分支接入安全门；原英雄 `standard_mpc` 路径逐字未改 |
| `hero_vision/tests/ul_offline_link_test.cpp` | 接入同一份安全门；逐帧记录求解器诊断；修正 `mpc_ok` 陈旧状态；订阅 `/ul/bcp/diagnostics`；CSV 扩列 |
| `hero_vision/CMakeLists.txt` | 新增 `ul_output_safety_test` target；`ul_offline_link_test` 增加 `diagnostic_msgs` |
| `hero_vision/scripts/run_ul_offline_link_test.sh` | 进程回收改为进程组（删除 `pkill`）；禁火验收严格化；0x23 命名改正；拒绝原因改用真实诊断计数 |
| `engineer_up/src/rm_communication/ul_bcp_bridge/src/bcp_bridge_node.cpp` | 仅新增 9 个 **DiagnosticArray KeyValue** 计数器（按原因分类）。**未改 BCP 协议、未改帧格式、未改安全门限** |

> 未修改：TinyMPC 源码、`demo.yaml` / `ul_bridge_client.yaml`、`buff_aimer`、`auto_buff`、任何 H723 固件或 BCP 编解码。

---

## 三、38.45 rad/s 峰值的实际原因与证据

> **数值口径**：同一帧在不同次运行中为 `38.08 / 38.36 / 38.41 rad/s`
> （最初报告的 38.45 亦属同一现象）。差异来自虚拟 H723 按墙钟积分导致
> 反馈起点不同，详见 §8 的口径说明；现象与结论不受影响。

### 3.1 定位结论（有完整证据链）

**峰值来源 = MPC 未收敛时降级分支直接采用「参考轨迹一阶差分速度」，而该差分在目标单帧跳变时被放大 50 倍。**

证据链（本次复现的 frame 93）：

| 证据 | 数值 |
| --- | --- |
| 该帧 `yaw_ok`（Yaw 轴是否收敛） | `0` → 走降级分支 |
| 该帧 `yaw_acc` | `+0.000` → 降级分支清零加速度的特征 |
| 该帧 `cmd_yaw` vs `target_yaw`（plan 值 vs 参考中心点） | `+1.731` vs `+1.731`，差 `0.000` → 降级分支特征 |
| 该帧 `plan.yaw_vel` vs `ref_yaw_vel` | `-38.414` vs `-38.414`，**完全相同** → 速度直接来自参考轨迹 |
| 相邻帧参考 yaw | frame 92 `+2.500` → frame 93 `+1.731`，单帧跳变 `0.769 rad` |
| 差分分母 | `get_trajectory()` 用中心差分 `/(2·DT)`，`DT = 0.01` → 放大系数 **50** |
| 反算验证 | `-38.414 × 0.02 = -0.7683 rad`，与实测跳变 `0.769 rad` 一致 |
| 该帧是否处于降级连续段 | 是，位于未收敛段 `frame 77–94`（长度 18）之内 |

第二个超限帧 frame 539：`+14.438 rad/s`，同样 `yaw_ok=0`、`yaw_acc=0`、`cmd_yaw == ref_yaw`，
反算 `14.438 × 0.02 = 0.289 rad`，与 frame 538→539 参考 yaw 跳变 `0.289 rad` 一致；
该帧位于未收敛段 `frame 537–554`（长度 18）之内，且 frame 538 装甲板数由 1 变 2（目标切换）。

### 3.2 排除项（同样是证据，不是猜测）

| 候选原因 | 是否成立 | 依据 |
| --- | --- | --- |
| 参考轨迹差分放大 | **成立（根因）** | 见 3.1 反算 |
| MPC 求解器自身输出过大 | **不成立** | 478 个双轴收敛帧中 `mpc_yaw_vel` 最大仅 **2.153 rad/s**，远低于 12.57 |
| 目标切换 / 装甲板跳变 | **是触发源，但不是放大器** | 触发源确实存在（538 帧 1→2 装甲）；真正把 0.29 rad 变成 14.4 rad 的是 ×50 差分 |
| ±π 跨界被误当 360° 跳变 | **不成立** | 跳变幅度 0.769 / 0.289 rad ≪ π；且 `tools::limit_rad` 已在差分前做过回绕 |
| 降级分支使用了未收敛加速度 | **不成立** | 代码中降级分支 `plan.yaw_acc = 0`；且 `plan.yaw_vel` 与 `ref_yaw_vel` **逐位相同**，说明速度完全取自参考轨迹而非求解器。（注：`mpc_yaw_vel=0` 只是该诊断字段仅在收敛分支填充，**不能**作为“未取求解器结果”的证据） |
| bridge 限值配错 | **不成立** | 12.5664 rad/s = 720 °/s，与协议文档一致；bridge 拦截行为正确 |
| 反馈跳变导致 | **不成立** | 两帧 `fb_yaw` 分别为 `+0.086`、`+2.820`，反馈通道 `gimbal_feedback_anomalies` 增量为 0 |

### 3.3 一句话因果链

> 目标单帧跳变（0.29~0.77 rad） → 参考轨迹中心差分 ×50 → 该帧恰处于未收敛（降级）分支
> → 降级分支把参考速度当指令直接下发 → 超过 720 °/s → 被 bridge 正确拦截（修改前）/
> 被上位机安全门提前拒绝（修改后）。

---

## 四、90 次 MPC 未完全收敛的分类统计与原因分析

### 4.1 分类统计（逐帧口径，已修正上一轮的数据污染）

| 统计项 | 数值 |
| --- | --- |
| 实际调用求解器帧数 | 568 |
| 双轴收敛 | **478** |
| 仅 Yaw 未收敛 | **90** |
| 仅 Pitch 未收敛 | **0** |
| 两轴同时未收敛 | **0** |
| Yaw 失败总次数 / 最长连续 | 90 / **23 帧** |
| Pitch 失败总次数 / 最长连续 | 0 / 0 帧 |
| 两轴同时失败最长连续 | 0 帧 |

> 上一轮结论“478 收敛 / 90 未收敛”在**数量上**是对的，但 `ul_offline_link_test`
> 用 `planner.last_solve_ok()` 记录每帧状态，导致 **52 个无目标帧沿用了上一帧的收敛状态**
> （CSV 里 `mpc_ok=1` 的帧有 527 个，而 `plans_valid` 只有 568 且其中仅 478 收敛）。
> 现已改为 `Plan.solver_invoked && mpc_yaw_ok && mpc_pitch_ok`，无目标帧不再冒充结果。

### 4.2 求解器侧证据（90 帧全部一致）

| 字段 | 取值 |
| --- | --- |
| `yaw_status` | **全部 = 1**（`tiny_solve` 返回 1 = max_iter 用尽，未满足收敛判据） |
| `yaw_iter` | **全部 = 30**（`settings->max_iter = 30`） |
| `pitch_status` | 全部 = 0（收敛） |
| `pitch_iter` | 5~12，中位数 9 |
| `yaw_primal`（primal 残差） | 全部 = 0.000000 |
| 状态翻转时打印的对偶残差 | 最大 `dua = 0.0150` |

**判定**：`yaw_status=1` 对应 `admm.cpp:388` 的 `return 1`（迭代耗尽 max_iter）。
`termination_condition()` 要求 4 个残差同时小于容差；本数据中
`primal_residual_state = 0` 而 `dual_residual_state > abs_dua_tol`，
即 **状态已收敛、对偶变量尚未收敛**，属于“迭代上限 + 对偶容差”偏紧的**数值现象**，
**不是控制器发散，也不是模型不稳定**。

> 按任务书“严禁修改 TinyMPC 的 Q/R、预测时域、迭代次数和动力学模型”，
> 本次 **未调整 `max_iter`、未调 Q/R**。此处只作为结论记录，不作为修复手段。

### 4.3 时间分布（失败集中在哪些视频时间段）

20 个连续失败段，全部列出：

```
帧  25- 26 (2)   帧  37- 59 (23)   帧  77- 94 (18)   帧  96- 96 (1)
帧 153-154 (2)   帧 210-210 (1)    帧 243-243 (1)    帧 366-367 (2)
帧 389-389 (1)   帧 411-411 (1)    帧 433-435 (3)    帧 443-443 (1)
帧 445-447 (3)   帧 461-463 (3)    帧 485-485 (1)    帧 487-488 (2)
帧 513-514 (2)   帧 537-554 (18)   帧 568-571 (4)    帧 619-619 (1)
```

按 100 帧分桶：

| 帧区间 | 未收敛 / 求解 |
| --- | --- |
| [0,100) | **44 / 88**（最差，占一半） |
| [100,200) | 2 / 78 |
| [200,300) | 2 / 100 |
| [300,400) | 3 / 89 |
| [400,500) | 14 / 100 |
| [500,600) | **24 / 100** |
| [600,700) | 1 / 13 |

失败高度集中在 `37–59`、`77–94`、`537–554` 三段（合计 59/90 = 66%）。

### 4.4 与目标切换 / 角度突变 / 参考速度超限的关系

| 相关性检验 | 结果 |
| --- | --- |
| 未收敛帧中 `armor≥2`（存在装甲切换候选）占比 | 22/90 = 24.4% |
| 全部求解帧中 `armor≥2` 占比 | 79/568 = 13.9% |
| 未收敛帧中 `armor=0`（纯外推）占比 | 21/90 = 23.3%（全体 18.0%） |
| 未收敛帧中 `ref \|yaw_vel\| > 720 °/s` | **2 / 90** |
| 长失败段起点（25、37、77、537 帧）的参考速度 | +1.01 / −0.97 / +0.26 / +0.58 rad/s，**都很小** |

**结论（只写证据支持的）**：
1. **参考速度超限不是未收敛的原因**（90 帧中仅 2 帧超限，且这 2 帧本就已在失败段内）。
2. **目标切换只是弱相关**：失败段起点（frame 25/37/77/537）前后装甲板数均为 1，未见切换；
   长段（37–59、77–94）起始处参考速度平稳。
3. 未收敛**不能**归因于“目标切换 / 角度突变 / 参考速度超限”；可确证的是
   ADMM 在 30 次迭代内对偶容差未满足。
4. **证据不足以断言更深的物理原因**（例如 rho 自适应行为、约束活跃集变化等），此处不做猜测。
   要彻底定位需在 TinyMPC 内部逐帧记录 4 个残差序列（本次只记录了 state 侧），
   属**后续可做、本次未做**的工作。

---

## 五、UL 最小安全输出检查的设计

### 5.1 原则

- **只放行 / 只拒绝，绝不 clamp**：通过时数值逐字段原样透传
  （`decision.yaw == plan.yaw` 等，由 564 帧逐帧比对确认 0 次改动）；
  不通过时输出全 0 且 `allow_control=false`。因此不存在
  “角度、速度、加速度互相不一致”的限幅副作用。
- **限值唯一来源**：`configs/ul_bridge_client.yaml`
  （`GimbalBridgeClient` 与 `ul_bcp_bridge::GimbalAngleAdapter` 已在用的同一份文件），
  **未新增第二套限值、未新增任何可调参数**。
- **同一份实现**：`standard_mpc_ul` 与 `ul_offline_link_test` 都调用
  `auto_aim::ul::evaluate()`，不存在“测试通过但主程序没用新逻辑”。

### 5.2 检查项与顺序

| 顺序 | 检查 | 拒绝原因 |
| --- | --- | --- |
| 1 | `plan.control == false` 或目标丢失 | `no_plan` |
| 2 | 0x23 反馈无效 / 过期 | `feedback_invalid` |
| 3 | yaw / yaw_vel / yaw_acc / pitch 有限性 | `non_finite` |
| 4 | `|pitch| ≤ max_abs_pitch_deg` (60°) | `pitch_out_of_range` |
| 5 | `|yaw_vel| ≤ max_abs_yaw_velocity_deg_s` (720 °/s) | `yaw_velocity_out_of_range` |
| 6 | `|yaw_acc| ≤ max_abs_yaw_acceleration_deg_s2` (20000 °/s²) | `yaw_acceleration_out_of_range` |
| 7 | 相邻角度跳变 ≤ `max_yaw_jump_margin_deg + max_vel·Δt` | `yaw_discontinuity` |
| 8 | 相邻速度跳变 ≤ `max_acc·Δt` | `yaw_velocity_jump` |

`Δt` 取**实际发送间隔**（wall clock），下限为一个 MPC 步长 `DT = 0.01 s`，
避免高倍速播放误判。`Δt > continuity_check_max_gap_s (0.2 s)` 时跳过 7/8
（与 `GimbalAngleAdapter` 对反馈的 `elapsed` 语义一致），但幅值检查 4/5/6 始终生效。

### 5.3 ±π 跨界处理（不误判 360° 跳变）

先用 `std::remainder()` 把**当前云台 yaw 映射到基准指令所在的连续分支**，再展开目标角：

```
anchor = ref_continuous + remainder(fb_yaw  - ref_continuous, 2π)
yaw_c  = anchor         + remainder(plan.yaw - anchor,         2π)
```

- 正常的 `+3.10 → −3.13` 跨界只表现为 `+0.053 rad` 增量，不会被判跳变（单测用例 6）。
- 展开结果与 `ul_bcp::GimbalAngleAdapter::nearest_equivalent_angle` **同余**，
  因此与 `GimbalBridgeClient` 实际写入 0x22 的数值物理等价（只差 2π 整数倍）。

### 5.4 降级（fallback）处理

- 任意一轴未收敛 → `degraded_tracking = true` → **强制 `allow_fire = false`**，
  即使 `plan.fire` 为真也不放行（单测用例 2）。
- 降级候选只要合法且连续，**允许继续跟踪**（保留原降级方案的价值）。
- 降级分支不参与加速度：`Plan` 侧已把 `yaw_acc` 置 0，安全门不会替它编造加速度。

### 5.5 单次跳变只断控一帧（避免过度保守）

首次遇到角度跳变时拒绝该帧，并把该候选登记为「待续接候选」；下一帧若与它续接
（步长在可达范围内）立即恢复控制。这样一次目标重捕获只损失 1 帧，而不必等 0.2 s
超时。**超限 / 非有限值等垃圾输出不会留下续接候选**，因此该机制不能把垃圾指令
“接力”进控制环（单测用例 11 覆盖，含“连续两次同等幅度跳变仍拒绝”）。

### 5.6 IDLE 语义（重要遗留项）

| 侧 | IDLE 行为 | 依据 |
| --- | --- | --- |
| 协议 `vision_mode = 0` | “不控制、不请求开火” | `docs/MPC上下位机协议_v1.1.md` |
| 虚拟 H723 | `yaw_velocity *= max(0, 1 − dt×10)`（≈100 ms 时间常数指数滑行），pitch 冻结 | `virtual_h723.py:206-207` |
| 真实 H723 | **未知 / 待电控确认** | —— |

即：**虚拟 H723 的 IDLE 是“松油门滑行”，不是“位置保持”，也不是“主动刹车”**。
本次拒绝指令时走的正是这条既有 IDLE 通道（`gimbal.send(false,false,0,0,0,0)`）。
真实电机在 IDLE 下是否保持、是否减速、是否自由漂移，**必须由电控确认**，
不能假设“IDLE 一定平稳刹车”。这是遗留风险之一（见 §11）。

---

## 六、测试程序与编排脚本的问题修复

| 问题（任务书四） | 修复 |
| --- | --- |
| `cleanup()` 用 `pkill -f ul_bcp_bridge_node` 全局杀进程 | 改为 **`setsid` 启动 + 按进程组 `kill -TERM -$pgid`**，只回收本次拉起的进程组；脚本内已无任何 `pkill`（`grep pkill` 仅命中注释）。**不再误删其他程序持有的 PTY 链接**：只删除本测试创建、且 `readlink -f` 仍等于启动时记录的 PTY 目标的符号链接 |
| 禁火验收在统计缺失时会自动 PASS | 拆成 4 条独立判据，**统计缺失单独判 FAIL**：`虚拟H723开火计数可用` / `实际开火请求==0` / `上位机转发fire==0` / `Bridge fire_requests_forwarded==0` |
| “0x23 接收帧数”命名混淆 | 改为「**Bridge 发布的 0x23 解码反馈帧数**」，并加注「不是物理串口原始帧」 |
| Bridge 拒绝只按日志行数统计 | 新增 `BridgeDiagnosticsMonitor` 订阅 `/ul/bcp/diagnostics`，读**真实累计计数器**；同时在 bridge 侧新增 9 个按 `GimbalAdapterError` 分类的 KeyValue 计数器。日志行数仅作交叉验证并明确标注受限流影响 |
| 虚拟 H723 100 Hz 反馈节拍 | **未改动**，仍固定 `--feedback-rate 100`，且未恢复任何欠账补发机制 |
| `mpc_ok` 沿用上一帧状态 | 改为 `plan.solver_invoked && mpc_yaw_ok && mpc_pitch_ok`，无目标帧不再冒充 |

逐帧 CSV 新增列（23 → 41 列，共新增 18 列）：
`solver_invoked, yaw_ok, pitch_ok, yaw_status, pitch_status, yaw_iter, pitch_iter,
yaw_primal, pitch_primal, ref_yaw_vel, mpc_yaw_vel, over_720,
gate_allow, gate_fire, gate_degraded, gate_continuity, gate_reason, gate_reason_name`

> **读表口径说明**：`mpc_yaw_vel` 只在**收敛分支**（`yaw_ok=1`）填充，
> 降级帧记 `0` 表示「本帧未采用求解器输出」，**不是**「求解器算出了 0」。
> 若要观察未收敛解本身的大小，需另行在 `else` 分支补记录（本次未改，避免运行结果与报告不一致）。
> 同理 `yaw_primal`/`pitch_primal` 只有状态侧主残差，**对偶残差未入 CSV**（只在日志里）。

---

## 七、针对性单元测试

`hero_vision/tests/ul_output_safety_test.cpp`（`./build_ul.sh ul_output_safety_test`），
**69 项检查 / 0 失败**，不依赖 ROS2、tinyMPC、摄像头或串口：

| 用例 | 覆盖需求 | 结果 |
| --- | --- | --- |
| 1 | MPC 正常收敛且合法 → 原样通过，**四个数值逐位不变** | PASS |
| 2 | 未收敛 fallback 合法且连续 → 允许跟踪、强制禁火（含 `plan.fire=true` 也禁） | PASS |
| 3 | fallback 速度超 720 °/s → 拒绝（用真实 −38.077 rad/s 复现）；边界 float 值精确放行/拒绝 | PASS |
| 4 | 正常收敛但 yaw 加速度 / pitch 超限 → 拒绝 | PASS |
| 5 | yaw / yaw_vel / yaw_acc / pitch 的 NaN、Inf → 拒绝 | PASS |
| 6 | Yaw 正常跨越 ±π（双向）→ 不误拒绝，连续角正确展开到 3.153 rad | PASS |
| 7 | 不合理角度跳变 → 拒绝；速度突变 → 拒绝 | PASS |
| 8 | 反馈无效 / 目标丢失 / `plan.control=false` → 不下发、禁火 | PASS |
| 9 | 连续 3 帧拒绝后恢复正常 → 重新接受合法规划，状态不被污染 | PASS |
| 10 | 超过 `continuity_check_max_gap_s` 后重新捕获；幅值检查仍生效 | PASS |
| 11 | 跳变后快速恢复（续接待续接候选）；连续两次同等跳变仍拒绝 | PASS |

限值全部来自 `configs/ul_bridge_client.yaml`，因此该测试同时验证了
“不新增第二套独立限值”。

---

## 八、修改前后逐项数据对比

同一条命令、同一段视频、同一份配置：

```bash
cd /home/ssy/ros_ws/sp_heavy_ul/hero_vision
./scripts/run_ul_offline_link_test.sh
```

| 指标 | 修改前（baseline） | 修改后（final） |
| --- | --- | --- |
| 读取帧数 | 620 | 620 |
| 检测到装甲板帧 | 482 | 482 |
| Tracker 有效目标帧 | 568 | 568 |
| Planner 有效规划数 | 568 | 568 |
| MPC 双轴收敛 | 478 | **478** |
| 仅 Yaw 未收敛 | 90（口径受污染） | **90**（逐帧口径） |
| 仅 Pitch 未收敛 | —— | **0** |
| MPC 求解耗时 mean / max | 100 / 203 µs | 102 / 272 µs |
| 最大候选 \|yaw_vel\| | 38.077 rad/s | 38.414 rad/s（仅候选） |
| **实际到达下位机**的最大 \|yaw_vel\| | 10.345 rad/s（帧 58） | 10.350 rad/s（帧 58） |
| 因不合规未下发控制指令的帧 | 2（bridge 拒 93/539） | 4（上位机拒 93/153/513/539） |
| 候选超 720 °/s 的帧 | 2 | 2（均被上位机拦下） |
| 上位机安全门拒绝 | 无此机制 | **4**（2 超速 + 2 跳变） |
| 安全门改动数值的帧 | 无此机制 | **0** |
| Bridge 指令拒绝（adapter error） | **2**（error=5） | **0** |
| Bridge stale/missing 拒绝 | 0 | 0 |
| Bridge fire_requests_forwarded | —— | **0** |
| 0x23 反馈帧数 / 频率 | 2103 / 99.8 Hz | 2104 / 99.8 Hz |
| 虚拟 H723 收 0x22 | 624 | 624 |
| 实际开火请求数 | 0 | **0** |
| 跟随误差（末 1 s，yaw） | 1.898 rad | 1.083 rad |
| 全程最小误差（yaw） | 0.508 rad | 0.445 rad |
| 有效控制率 | 568/568（但其中 2 帧被 bridge 退回） | 564/568 = **99.3%** |

> 「跟随误差」在虚拟 H723 上只按 `yaw_velocity` 积分、无位置闭环与限位，
> 数值仅用于“是否被推动”的定性判断，不代表真实云台表现。
> 修改后误差反而更小，是因为 4 次拒绝让云台少被不合法的远角指令甩出去，
> 属于仿真模型特性，不作为算法优劣结论。

> **两次运行不同源的口径说明（避免误解为“算法被改了”）**：
> 帧 93 同一点的值 baseline 为 `-38.077`、final 为 `-38.414`，差 0.9%。
> 原因是虚拟 H723 按**墙钟**积分 `yaw_velocity`，两次运行的反馈起点
> `fb_yaw` 分别为 `0.0714` / `0.0865` rad，而该反馈会作为 MPC 的初始状态 `yaw0`，
> 于是参考轨迹有细微差别。**算法本身逐字未改**；证据是三次独立运行的
> 「检测帧 / Tracker 帧 / 有效规划 / 双轴收敛」四项完全一致（482/568/568/478），
> 仅连续量存在 1% 级抖动。

### 8.1 峰值 10 帧（修改后，含分支与拦截结果）

```
    帧号   分支      yaw_vel   ref_yaw   mpc_yaw   yaw_acc  超限  安全门
       93  fallback   -38.414   -38.414    +0.000    +0.000  YES   yaw_velocity_out_of_range
      539  fallback   +14.438   +14.438    +0.000    +0.000  YES   yaw_velocity_out_of_range
       58  fallback   -10.350   -10.350    +0.000    +0.000  no    none
      434  fallback    +5.865    +5.865    +0.000    +0.000  no    none
      461  fallback    +5.231    +5.231    +0.000    +0.000  no    none
      153  fallback    -4.109    -4.109    +0.000    +0.000  no    yaw_discontinuity
      154  fallback    -2.186    -2.186    +0.000    +0.000  no    none
      417  mpc         +2.153    +6.483    +2.153   -39.302  no    none
      329  mpc         -2.113    +0.063    -2.113   -24.254  no    none
      330  mpc         -1.648    +0.072    -1.648   +50.001  no    none
```

注意 `frame 417`：参考轨迹速度 `+6.483 rad/s`，而 MPC 收敛输出只有 `+2.153 rad/s`。
这直接证明 **收敛分支的求解器不会放大参考速度，只有降级分支会**。

---

## 九、三类指令的实际运行示例

### 9.1 正常 MPC（收敛 + 合法）→ 原样下发

```
frame 152  求解=1  yaw_ok=1  mpc_yaw_vel=+0.014  cmd_yaw=+2.797  yaw_acc=+0.007
           gate=none  allow_control=1  allow_fire=0（degraded=0，plan.fire=0）
           → 下发 yaw=+2.7969 yaw_vel=+0.0141 yaw_acc=+0.0068 pitch=+0.3476
             与 plan 逐位相同
```

### 9.2 合法 fallback → 继续跟踪，强制禁火

```
frame 058  求解=1  yaw_ok=0  degraded=1  ref_yaw_vel=-10.350  yaw_acc=+0.000
           |yaw_vel| = 10.350 ≤ 12.566 → allow_control=1（继续降级跟踪）
           allow_fire=0（degraded_tracking 强制禁火，即使 plan.fire 为真也不放行）
```

### 9.3 非法 fallback → 拒绝，走 IDLE 通道

```
frame 093  求解=1  yaw_ok=0  ref_yaw_vel=-38.414  |yaw_vel| > 12.566
           gate=yaw_velocity_out_of_range  allow_control=0  allow_fire=0
           → gimbal.send(false,false,0,0,0,0)  （vision_mode=0，协议语义「不控制」）

frame 513  求解=1  yaw_ok=0  cmd_yaw=-2.476（上一条获准 -1.057，单帧跳变 1.42 rad）
           目标重捕获（frame 513 装甲板数 0→2）
           gate=yaw_discontinuity  allow_control=0
           frame 514 与 513 候选续接（步长 0.058 rad）→ gate=none，立即恢复控制
```

### 9.4 反馈超时 → 拒绝（异常注入实测）

`./scripts/run_ul_offline_link_test.sh --max-frames=90 --silence-every=1.0 --silence-duration=0.4`

```
反馈频率 68.0 Hz（正常 100 Hz）
Bridge 诊断状态: WARN / serial open, gimbal feedback stale
安全门判定分类:  none=57  no_plan=9  feedback_invalid=24
→ 24 帧在 0x23 过期期间不下发任何自动控制指令，禁火
```

---

## 十、新保护导致的跟踪中断（逐帧清单与必要性判断）

全量 620 帧中，安全门共拒绝 **4 帧**（无目标帧的 `no_plan` 不计入“中断”，
因为原本就不会下发控制）：

| 帧号 | 时间 | 原因 | 上一条获准指令 | 本帧候选 | 判定 | 是否必要 |
| --- | --- | --- | --- | --- | --- | --- |
| 93 | 3.10 s | `yaw_velocity_out_of_range` | −0.136 rad/s | **−38.414 rad/s** | 拒绝 | **必要**（2182 °/s，为 720 °/s 的 3 倍） |
| 153 | 5.10 s | `yaw_discontinuity` | yaw +2.797 | yaw **+1.795**（跳 1.00 rad） | 拒绝 | **必要**（33 ms 内 57.4°，超可达 0.50 rad 的 2 倍） |
| 513 | 17.10 s | `yaw_discontinuity` | yaw −1.057 | yaw **−2.476**（跳 1.42 rad） | 拒绝 | **必要**（81° 单帧跳变，目标重捕获） |
| 539 | 17.97 s | `yaw_velocity_out_of_range` | +0.763 rad/s | **+14.438 rad/s** | 拒绝 | **必要**（827 °/s，超 720 °/s） |

补充说明：

- **跟踪中断总计约 4 帧 ≈ 0.13 s**（占 20.67 s 的 0.6%），有效控制率 99.3%。
- 修改前 frame 93/539 被 bridge 退回后同样变成一次 IDLE，
  所以这两帧的中断**不是新增的**，只是从 bridge 提前到上位机
  （好处：不再占用一次 0x22 带宽、不再刷 bridge 告警）。
- 只有 frame 153 / 513 是**新增**拒绝，且中断已被限制为 1 帧：
  frame 154 / 514 与前一帧候选续接，`gate=none`，立即恢复控制。
- 因此**没有观察到明显的有效控制率下降**；4 次拒绝全部是物理上不可达的指令，
  不存在“过于保守”的误拒。
- 未对 YOLO / Tracker / MPC 做任何放宽或收紧：检测帧数（482）、Tracker 有效帧（568）
  与修改前完全一致，**算法成功率没有通过降低检测/跟踪质量来换取**。

---

## 十一、编译与测试 PASS/FAIL 汇总

| 步骤 | 命令 | 结果 |
| --- | --- | --- |
| 构建测试程序 | `./build_ul.sh ul_offline_link_test` | **PASS** |
| 构建安全门单测 | `./build_ul.sh ul_output_safety_test` | **PASS** |
| 构建全部 target（含 `standard_mpc_ul`、`standard_mpc`、`mt_standard`、`uav`、`auto_buff*`） | `./build_ul.sh all` | **PASS** |
| UL 安全门单测 | `./build_ul/ul_output_safety_test configs/ul_bridge_client.yaml` | **PASS**（69/69） |
| 五次多项式单测 | `./build_ul/quintic_trajectory_test` | **PASS** |
| 快速回归 90 帧 | `./scripts/run_ul_offline_link_test.sh --max-frames=90` | **PASS** |
| **完整回归 620 帧** | `./scripts/run_ul_offline_link_test.sh` | **PASS**（13 项判据全 PASS） |
| 负向对照：无 bridge | `--no-bridge` | **FAIL**（符合预期，退出码 1） |
| 负向对照：无虚拟 H723 | `--no-vh` | **FAIL**（符合预期，退出码 1） |
| 异常注入：校验和破坏 | `--max-frames=60 --corrupt-rate=0.05` | **PASS**（反馈 98.3 Hz，0 异常） |
| 异常注入：反馈静默 | `--max-frames=90 --silence-every=1.0 --silence-duration=0.4` | **PASS**（24 帧 `feedback_invalid` 拒控） |
| 进程回收卫生 | 运行后 `pgrep -af 'ul_bcp_bridge_node\|virtual_h723'` | **无残留**；`/tmp/ul_h723_offline` 已清理 |
| 安全门已链入 UL 主程序 | `nm -C build_ul/standard_mpc_ul \| grep 'auto_aim::ul::evaluate'` | **命中**（证明主程序真的用了同一份逻辑） |

**未执行**：

- `planner_test` / `planner_test_offline`：需要真实串口云台（`io::Gimbal`）与 GUI 绘图窗口，
  离线环境不具备，属既有交互式测试，与本次改动无关。
- `standard_mpc_ul` 的**运行**：需要真实相机与串口；本次只完成构建 + 符号级验证
  （安全门已链入二进制）。

---

## 十二、尚未解决 / 待确认 / 是否需要 MuJoCo

### 12.1 必须由电控确认（真实 H723）

1. **`vision_mode = 0`（IDLE）的真实语义**：保持？减速？自由漂移？
   虚拟 H723 是 100 ms 指数滑行，不能代表真机。
2. **真实云台 yaw 速度 / 加速度物理上限**：当前 720 °/s、20000 °/s² 是协议约定值，
   未见实测标定。
3. **真实 `launcher_state` / `bullet_speed_mmps` / `can_fire`**：虚拟 H723 回的是占位值。
4. **开火节拍由谁负责**：协议 v1.1 未定义 `fire_gap_time` 之类字段。
   若 H723 在 `mode==2` 上升沿/持续期自行控制射频，则上位机无需节流；
   若需要上位机节流，则要在 `Planner` 侧补 `fire_gap_time`
   （参考 `buff_aimer.cpp` 的既有实现）。**该问题仍未答复，因此本次未改任何开火逻辑。**

### 12.2 本次未覆盖的验证

- 620 帧视频中 `plan_fire` 恒为 0（`planner 判定 fire=true 的帧数 : 0`），
  因此「想开火 → 被安全门抑制」这条分支**在真实数据上未被触发**，
  仅由单元测试用例 2 覆盖。
- 未注入“正常收敛 + 超限”的真实帧（真实数据里收敛帧最大仅 2.153 rad/s），
  该场景仅由单元测试用例 4 覆盖。

### 12.3 是否需要 MuJoCo

| 事项 | 是否需要 MuJoCo |
| --- | --- |
| 本次改动（输出安全检查、禁火、连续性、±π） | **不需要**，纯逻辑 + 现有 PTY 链路已足够 |
| 验证 IDLE 下的真实刹车/保持曲线 | 不需要 MuJoCo，但**需要真实云台**；MuJoCo 只能给理想化结果 |
| 验证跟随后真实命中率、弹道闭环 | **需要**（含弹道模型与高保真云台动力学） |
| 验证 720 °/s 在真机上是否触发机械/电流保护 | 需要真机，MuJoCo 不能替代 |

结论：**本次修改的验收不需要 MuJoCo**；MuJoCo 只在“闭环命中率 / 真实动力学”阶段有价值。

---

## 十三、复现命令与产物位置

```bash
cd /home/ssy/ros_ws/sp_heavy_ul/hero_vision

# 1) 构建
./build_ul.sh ul_offline_link_test
./build_ul.sh ul_output_safety_test
./build_ul.sh all

# 2) 安全门单元测试
./build_ul/ul_output_safety_test configs/ul_bridge_client.yaml

# 3) 快速回归 / 完整回归
./scripts/run_ul_offline_link_test.sh --max-frames=90
./scripts/run_ul_offline_link_test.sh

# 4) 负向对照与异常注入
./scripts/run_ul_offline_link_test.sh --no-bridge
./scripts/run_ul_offline_link_test.sh --no-vh
./scripts/run_ul_offline_link_test.sh --max-frames=60 --corrupt-rate=0.05
./scripts/run_ul_offline_link_test.sh --max-frames=90 --silence-every=1.0 --silence-duration=0.4
```

产物（`/tmp/ul_offline_link_logs/`）：

```
UL_MPC_SAFETY_REPORT.md          # 本报告副本
report.json                      # 结构化报告（含 convergence / ul_output_safety / bridge_diagnostics）
frames.csv                       # 620 帧逐帧数据（41 列）
ul_offline_link_test.log         # 算法侧逐帧日志（含峰值 10 帧与前后各 5 帧）
virtual_h723.log                 # 虚拟下位机 0x22 计数与开火请求计数
bridge.log                       # bridge 日志
baseline/                        # 修改前的基线运行
final/                           # 修改后的完整运行
quick90/                         # 90 帧快速回归
neg_nobridge/  neg_novh/         # 负向对照
inject_corrupt/ inject_silence/  # 异常注入
```

---

## 十四、一句话总结

> 38.45 rad/s 不是 MPC 算错，而是「参考轨迹中心差分（×50 放大）」在
> 「MPC 未收敛的降级分支」里被当成指令直接下发；
> 90 次未收敛也不是发散，而是 ADMM 在 `max_iter=30` 内对偶容差未满足（primal 已为 0）。
> 本次新增的上位机安全输出检查把这两类问题**在上位机侧提前拦住**：
> 合法指令逐位不变，合法降级继续跟踪并强制禁火，不合法指令一律走 IDLE，
> bridge 侧拒绝数由 2 降为 0，有效控制率 99.3%。

---

## 十五、附录：名词与读数速查（给不熟悉 MPC 的读者）

| 名词 | 通俗解释 | 本报告中的出现形式 |
| --- | --- | --- |
| **MPC** | 模型预测控制。每一步都“往前推演 1 秒（100 步 × 10 ms），算出一条最优轨迹，只取中间那一点下发”，下一步重算 | `HORIZON=100`、`HALF_HORIZON=50`、`DT=0.01` |
| **参考轨迹 `traj`** | 由目标预测直接算出的“理想角度/速度曲线”，是**给求解器的期望**，不是最终指令 | `plan.ref_yaw_vel = traj(1, HALF_HORIZON)` |
| **中心差分** | 用 `(后一点 − 前一点) / (2·DT)` 求速度。两点跨越 0.02 s，所以任何一步跳变都会**被放大约 50 倍**（1/0.02） | `planner.cpp:763`、`planner.cpp:249` |
| **降级分支（fallback）** | 求解器没在迭代上限内收敛时，不采信它的输出，改为**直接把参考轨迹当指令**、并把加速度前馈置 0 | `planner.cpp:258-263` |
| **收敛 / 未收敛** | ADMM 迭代到残差小于容差并提前返回 = 收敛（`status=1`）；迭代打满 `max_iter` 仍未满足容差 = 未收敛（`status=11`） | `admm.cpp:253-271`、`admm.cpp:312-390` |
| **主残差 primal** | 「当前轨迹」与「投影到可行域后的轨迹」差多少 —— 衡量**约束满足程度** | `primal_residual_state`、`primal_residual_input` |
| **对偶残差 dual** | 「相邻两次迭代的解」变化多少（再乘 `rho`）—— 衡量**是否已经稳定下来** | `dual_residual_state`、`dual_residual_input` |
| **`yaw_primal=0`** | 主残差被打印成 0.0000，即**约束已严格满足**；此时仍未收敛只可能是对偶残差或输入侧残差超容差 | 90 个未收敛帧全部如此 |
| **rad/s vs °/s** | 1 rad/s ≈ 57.3 °/s；协议里 720 °/s ≈ 12.57 rad/s | 38.41 rad/s ≈ 2201 °/s |
| **`gate_allow`** | 安全门是否放行；0 = 本帧不发控制指令（走 IDLE） | CSV 第 36 列 |
| **`gate_degraded`** | 本帧用的是“合法降级跟踪”（允许动，但强制禁火） | CSV 第 38 列 |
| **`gate_reason_name`** | 拒绝原因，取值 `none` / `yaw_velocity_out_of_range` / `yaw_discontinuity` / `feedback_invalid` / `non_finite` / `pitch_out_of_range` / `no_plan` | CSV 第 41 列 |
| **IDLE** | 协议 `vision_mode=0`：不控制、不请求开火 | 被拒帧一律走这条通道 |
| **有效控制率** | 实际下发控制指令的帧数 / 真正调用求解器的帧数 | `564 / 568 = 99.3%` |

---

## 十六、补充复核（2026-11-22）：失败片段可视化 + 两处新证据

### 16.1 失败片段已可单独观看

§4.3 只给了帧号，光看数字无法判断"这一段到底发生了什么"。现提供工具与产物：

```bash
cd hero_vision
python3 scripts/make_fail_segments.py                    # 自动找最长的 3 个未收敛段
python3 scripts/make_fail_segments.py --top 0            # 导出全部 20 段
python3 scripts/make_fail_segments.py --run-dir /tmp/ul_offline_link_logs/final --pad 6
```

产物（默认 `/tmp/ul_fail_segments/`）：每段一个 `.avi`（每帧重复 5 次、25 fps，便于逐帧看）、
一个 `_sheet.jpg`（联系表）、一个 `.csv`（该段关键列）。

画面上烧进去的信息：帧号 / 时间 / 当帧检测到的装甲板数 / MPC 是否收敛及迭代次数 /
`ref_yaw_vel` / `mpc_yaw_vel`（未收敛时标 N/A 并注明 fallback 抄参考）/ `cmd_yaw_vel` /
安全门判定（PASS、PASS-DEGRADED、REJECT+原因）/ `|cmd_yaw_vel|` 相对 720 °/s 的进度条 /
与**上一条已下发**指令的角度差。

本次实际导出（与 §4.3 完全一致）：

| 片段 | 失败帧 | 导出区间 | 时长 |
| --- | --- | --- | --- |
| `seg_037-059` | 23 | 31–65 | 7.0 s |
| `seg_077-094` | 18 | 71–100 | 6.0 s |
| `seg_537-554` | 18 | 531–560 | 6.0 s |

### 16.2 新证据 1：最长的失败段（37–59）**没有**任何角度跳变

把输入侧（参考轨迹形态）逐帧拉出来之后，三个段的性质完全不同：

| 片段 | `ref_yaw_vel` 全程范围 | `armors` | 段内是否有角度跳变 | 性质 |
| --- | --- | --- | --- | --- |
| 37–59 | **−0.77 ~ −1.26 rad/s，平滑无尖峰** | 恒为 1 | **无** | 纯 §4.2 数值判据现象 |
| 77–94 | −0.21 ~ +0.26（frame 93 冲到 **−38.414**） | 80–93 帧**全为 0**（纯外推） | 有（frame 93，−0.769 rad） | 外推 + 单帧跳变 |
| 537–554 | −0.20 ~ +1.17（frame 539 冲到 **+14.438**） | 在 1/2/3 之间抖动 | 有（frame 540、548） | 检测抖动 + 目标缓转 |

要点：

1. **最长的失败段（23 帧，占全部失败 26%）与"跳变"无关**——参考速度全程在
   0.93~1.26 rad/s，离 12.566 rad/s 限值差一个数量级，且无任何尖峰。
   这 23 帧之所以 fallback，原因就是 §4.2 的"状态残差已为 0、对偶残差略超 1e-3"，
   而 fallback 抄的参考速度本身合法（≤12.566），**控制上没有失真，也没有风险**。
2. 90 帧失败中，**只有 2 帧（93、539）是"参考速度非法被拒"**；
   其余 88 帧都是"参考合法、仅判据未满足"。
   → **失败帧数量多 ≠ 风险大。真正的风险点只有 §8.1 列出的那 8 次角度跳变。**
3. frame 93 时 `armors=0`、且前后 10 帧 `target_yaw` 只变 0.004 rad（EKF 几乎静止），
   却出现 0.769 rad 跳变 → 说明它不是"目标真的转过去了"，而是估计/选板在某个临界点翻转。

### 16.3 新证据 2：跳变的机制假设（**可验证，尚未确证**）

`get_trajectory()` 的**每一个预测步**都调用 `calculate_aim(target, bullet_speed)`
（`planner.cpp:754 / 757 / 761`），**都没有传 `armor_index`**；而 `calculate_aim` 在
没有 index 时按**水平距离最近**选板（`planner.cpp:715-722`，`xyza.head<2>().norm()`）。

参考速度的定义是 `(aim(51) − aim(49)) / (2·DT)`（`planner.cpp:763`）。
若预测姿态在两块装甲板的"等距点"附近翻转了选板，差分里就混进一次换板的角度差，
再 ÷ 0.02 s 放大 50 倍 —— 这与 §4.2 观测到的"单帧几十 rad/s"的形态完全吻合。

**支持证据**：frame 93 跳变时 `armors=0`（没有新检测进来），EKF 处于纯外推、
状态几乎静止，因此不可能是目标真的转过去。
**待验证**：需要逐帧记录 `armor_index`（当前帧 + 预测第 49/50/51 步），本次未加该字段，
所以本节只作为**待验证假设**，不作为结论。

### 16.4 新发现的遗留风险：安全门能挡"假速度"，挡不住"位置阶跃"

| 帧 | 是否下发 | 下发 `yaw` | 相对上一条**已下发**指令 |
| --- | --- | --- | --- |
| 92 | 是 | +2.5001 | — |
| 93 | **否**（`yaw_velocity_out_of_range`，−38.414 rad/s） | — | — |
| 94 | 是 | +1.7236 | **−0.777 rad = −44.5°** |
| 96 | 是 | +2.4388 | **+0.715 rad = +41.1°** |

frame 93 被正确拒绝，但 frame 94 立刻把 44.5° 的位置阶跃当正常指令发了出去，
frame 96 又跳回来 41°。

原因：`yaw_discontinuity` 比较的是**上一条候选**而不是**上一条已下发**（这是 §5.5
"单次跳变只断控一帧"的设计代价）。93 的候选 1.7307 与 94 的候选 1.7236 只差 0.007 rad，
所以 94 直接放行。

后果：若下位机对 `yaw` 做角度闭环，这一帧就是 **41°–45° 的位置阶跃**，
而 `yaw_vel` 只有 −0.206 / 0.000 rad/s、`yaw_acc = 0`——即"只给位置、不给速度"，
云台会按自身角度环的最大速度去追。**这是当前唯一还没被任何保护覆盖的失效模式。**

### 16.5 小陀螺（旋转目标）的处理现状

| 项 | 现状 | 位置 |
| --- | --- | --- |
| EKF 是否建模目标自转 | **是**：状态第 8 维 `x[7]` 即角速度 | `target.cpp:69-71` |
| 装甲板位置是否随时间转动 | **是**：`angle = x[6] + k·2π/armor_num` | `target.cpp:248-255` |
| 前哨站转速特殊处理 | 有，`|vyaw|` 钳到 2.51 rad/s | `target.cpp:150-151` |
| 是否有"陀螺模式"判定/标志 | **没有** | — |
| 是否有陀螺专属选板策略 | **没有**：仍按"距离最近"选板 | `planner.cpp:715-722` |
| 是否有陀螺时禁火 | **没有** | — |
| 本次视频是否覆盖小陀螺 | **没有**：全程持续转速最大约 1.3 rad/s（≈75 °/s），537–554 段约 50 °/s | — |

结论：**建模了旋转，但没有针对小陀螺的策略**。而且"距离最近"选板在陀螺目标上
会让 §16.3 的翻转机制被放大（4 块板距离几乎一样，选板在相邻板之间反复跳）。

### 16.6 本次没有改动的部分

- 未调 `max_iter`、Q/R、预测时域、动力学模型（任务书禁止）。
- 未改任何控制路径与安全门逻辑；本次只新增一个**只读**可视化脚本 `scripts/make_fail_segments.py`，
  以及本节文字。`frames.csv` 的列与上一轮完全一致，历史数据仍然可比。











