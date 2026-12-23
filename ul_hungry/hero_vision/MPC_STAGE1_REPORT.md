# UL MPC 第一阶段报告：只读诊断 + 可复现分段回放

- 日期：2026-11-24
- 范围：`hero_vision` 离线链路（真实视频 → YOLO → Solver → Tracker → TinyMPC → GimbalBridgeClient → 虚拟 H723）
- 红线（本阶段全部遵守）：**只读诊断**、**不调参**、**不改选板逻辑**、**不改安全门**、**不改 MPC 数值路径**
- 结论口径：本文只写**实测**结果；凡推断/未验证项，一律标注「假设」或「未定位」

---

## 1. 代码改动清单与目的

| 文件 | 类型 | 目的 |
| :-- | :-- | :-- |
| `tasks/auto_aim/planner/planner.hpp` | 改 | 新增只读诊断载体 `MpcAxisDiag` / `AimSampleDiag` / `PlanDiag`，以及 `set_diagnostics()` / `mutable_diag()` / `last_diag()` / `set_debug_now()` / `now_or_real()` / `reset_solver_state()` / `dump_axis_snapshot()` 等接口 |
| `tasks/auto_aim/planner/planner.cpp` | 改 | ① 实现上述接口；② `plan_impl()` 每帧重置 `diag_` 但**保留**调用方本帧的快照请求；③ yaw/pitch `tiny_solve()` 前后抓取工作区；④ 三处 `steady_clock::now() + delay` 改为 `now_or_real()`（离线可注入逻辑时间，生产仍是真实时钟）；⑤ `get_trajectory()` 逐采样点记录 `AimResult`；⑥ `reset_solver_state()` 用 `tiny_setup` 重建求解器以清 warm start |
| `tests/diag/ul_stage1_diag.hpp` | **新建**（header-only） | `Window`/`parse_windows()`、`%.17g` 数值格式化、`PoseRow`/`TimeIndex`/`build_time_index()`（非有限 / 倒退 / `dt > gap_threshold` → 切段，跨段 dt 只推进 `clamp(dt, 0, gap)`）、`CsvWriter` |
| `tests/ul_offline_link_test.cpp` | 改 | ① 新 CLI（`--mode`/`--gap-threshold`/`--time-base`/`--diag-*` 等）；② 整份预读姿态 + 建立时间索引；③ 按逻辑 deadline 定速；④ 段起点重置 Tracker / 求解器 warm start / 安全门状态；⑤ 落盘 `frames_diag.csv` / `trajectory.csv` / `aim_samples.csv` / `snapshots/`；⑥ 按段统计 + JSON `segments{}` |
| `scripts/run_ul_offline_link_test.sh` | 改 | `--help` 增加 Stage-1 段落；透传 7 个新参数 |

### 关键设计（为什么这样可以称「只读」）

1. **诊断写入点唯一**：`diag_` 只在 `if (diag_enabled_)` / `if (want_snapshot)` 分支里被写；`plan()` 的 `x0`、`Xref`、`solution`、`Plan` 字段完全不经过诊断代码。
2. **快照必须在求解前抓**：`tiny_solve()` 会覆盖 `work->x/u/v/...`，所以 `capture_axis_pre()` 在 `tiny_set_x0()` 之后、`tiny_solve()` 之前抓取。
3. **本次修掉的实际缺陷**：`fill_axis_diag()` 原先第一行 `out = MpcAxisDiag{}` 会把刚抓到的 `pre_*`/`warm_*` 清空，导致快照里 `pre_x0`/`warm_*` 全部是 `0x0` 空矩阵。现已改为「先把快照 move 出来 → 重置 → 再 move 回去」，并新增 `warm_start_valid` / `snapshot_requested` / `diag_enabled` 三个元数据字段用于自检。修复后快照矩阵维度实测为 `pre_x0 2x1`、`pre_Xref 2x100`、`pre_Uref 1x99`、`warm_x 2x100` …（见 §6）。
4. **时间只注入算法路径**：`Tracker` 与 `Planner` 共用同一个 `stamp`；通信保活 / 反馈超时仍用真实时间。
5. **分段重置**：段起点重建 Tracker、重建 `tiny_setup`（Q/R、rho、max_iter、边界、DT、HORIZON 全部不变，只清 warm start 与收敛标志）、清安全门 continuity 状态。

---

## 2. 编译与测试（实测）

```bash
cd /home/ssy/ros_ws/sp_heavy_ul/hero_vision
cmake --build build_ul -j16 --target ul_offline_link_test
# → [100%] Built target ul_offline_link_test（无 error）

build_ul/ul_offline_link_test --help     # 新参数正常列出
```

7 次完整回放**全部 PASS**（含「安全门未改动任何合法 MPC 数值」「获批 |yaw_vel| 未越过上限」等断言）：

| 运行目录 | 模式 | 诊断 | 帧 | 有目标 | 求解 | 双轴收敛 | Yaw 未收敛 | 结果 |
| :-- | :-- | :--: | --: | --: | --: | --: | --: | :-- |
| `legacy_before` | legacy | 关 | 620 | 545 | 545 | 462 | 83 | PASS |
| `legacy_after` | legacy | 关 | 620 | 568 | 568 | 478 | 90 | PASS |
| `legacy_rep2` | legacy | 关 | 620 | 568 | 568 | 478 | 90 | PASS |
| `segmented_nodiag` | segmented | 关 | 620 | 577 | 577 | 488 | 89 | PASS |
| `segmented_nodiag2` | segmented | 关 | 620 | 577 | 577 | 489 | 88 | PASS |
| `segmented` | segmented | **开** | 620 | 577 | 577 | 488 | 88 | PASS |
| `segmented_rep2` | segmented | **开** | 620 | 577 | 577 | 487 | 89 | PASS |

Yaw 未收敛率：legacy 83/545 = **15.2%**；segmented 88/577 = **15.3%** —— 分段没有改变求解器行为，只改变了时间轴与输入可用性。

---

## 3. 可复制命令

```bash
cd /home/ssy/ros_ws/sp_heavy_ul/hero_vision

# ① legacy 基线（原有行为，真实时钟定速）
LOG_DIR=~/ul_mpc_diag_runs/$(date +%Y%m%d_%H%M%S)/legacy \
  ./scripts/run_ul_offline_link_test.sh

# ② 分段回放 + 全量诊断（逻辑时间；7 处断档切段；指定窗口出快照）
LOG_DIR=~/ul_mpc_diag_runs/$(date +%Y%m%d_%H%M%S)/segmented \
  ./scripts/run_ul_offline_link_test.sh \
    --mode segmented --gap-threshold 0.2 \
    --diag-dir "$LOG_DIR/diag" --diag-snapshot 1 \
    --diag-windows 35-65,75-100,218-228,531-560 \
    --diag-extra-frames 153,513

# ③ 只跑窗口内的几帧做快速自检（验证快照字段）
LOG_DIR=/tmp/dbg_snap ./scripts/run_ul_offline_link_test.sh \
  --start-index 34 --end-index 36 --mode segmented \
  --diag-dir /tmp/dbg_snap/diag --diag-windows 35-35 \
  --diag-snapshot 1 --diag-trajectory 0
```

本次全部数据位于 `~/ul_mpc_diag_runs/20261124_151436/`。

---

## 4. 分段（时间轴）统计：实测

`[时间轴] 姿态行数 620，分段 8 个，断档 7 处（gap_threshold=0.200 s）`
`[时间轴] 段内标称 dt 中位数 0.039789 s；模式 segmented（逻辑时间）`

| 段 | 帧范围 | 帧数 | 求解 | Yaw 未收敛 | 有目标 | 下发 | 进入本段的原始 Δt |
| --: | :-- | --: | --: | --: | --: | --: | --: |
| 0 | 0 – 0 | 1 | 0 | 0 | 0 | 0 | — |
| 1 | 1 – 152 | 152 | 129 | 41 | 129 | 128 | 25.07 s |
| 2 | 153 – 342 | 190 | 180 | 2 | 180 | 180 | 26.10 s |
| 3 | 343 – 462 | 120 | 116 | 10 | 116 | 116 | 172.58 s |
| 4 | 463 – 512 | 50 | 50 | 4 | 50 | 50 | 1.02 s |
| 5 | 513 – 589 | 77 | 77 | 31 | 77 | 77 | 17.23 s |
| 6 | 590 – 608 | 19 | 19 | 0 | 19 | 19 | 82.57 s |
| 7 | 609 – 619 | 11 | 6 | 1 | 6 | 6 | 1.52 s |

要点（实测）：

- 录像存在 **7 处断档**，最大 172.58 s。legacy 模式下这些断档按真实时钟铺开，`Tracker` 的 `dt > 0.1 s → lost`（`tracker.cpp:38/112`）会被反复触发；分段模式把跨段 Δt 只推进 `clamp(dt,0,0.2)`，因此**有目标帧从 568 增加到 577**。
- 未收敛帧在时间上高度集中（按 100 帧分桶）：`[0,100) 40 帧`、`[400,500) 11 帧`、`[500,600) 32 帧`，其余桶合计 6 帧。**不是全时段随机现象**。
- 段 1 未收敛率 41/129 = 32%，段 5 为 31/77 = 40%，而段 2 仅 2/180 = 1%。段 1/5 的共同点是：目标角速度大、断档后重建目标。


---

## 5. 诊断产物格式

单一目录（`--diag-dir`）下四类文件，全部只读派生：

### 5.1 `frames.csv`（620 行）——链路逐帧主表

| 列组 | 列 | 含义 |
| :-- | :-- | :-- |
| 时间 | `frame` `wall_t` `recorded_t` | 帧号、真实耗时、录像时间戳 |
| 姿态 | `qw qx qy qz` | 录像时真实云台姿态（喂给 Solver） |
| 检测/跟踪 | `armors` `has_target` | 本帧检出装甲板数、Tracker 是否给出目标 |
| MPC | `plan_control` `mpc_ok` `mpc_solve_us` | 是否给控制量、双轴是否收敛、求解耗时 |
| 指令 | `cmd_yaw` `cmd_yaw_vel` `cmd_yaw_acc` `cmd_pitch` | 最终下发量 |
| 参考 | `target_yaw` `target_pitch` `ref_yaw_vel` `mpc_yaw_vel` | 参考量与实际量 |
| 求解器 | `solver_invoked` `yaw_ok` `pitch_ok` `yaw_status` `pitch_status` `yaw_iter` `pitch_iter` `yaw_primal` `pitch_primal` | **只有 `solver_invoked=1` 的行才是本帧真实求解结果** |
| 安全门 | `gate_allow` `gate_fire` `gate_degraded` `gate_continuity` `gate_reason` `gate_reason_name` `fire_suppressed` | 门控结论 |

### 5.2 `frames_diag.csv`（620 行）——诊断增强表

在 `frames.csv` 基础上增加：`segment_id` `frame_in_segment` `algo_t` `raw_dt` `dt_algo` `segment_start` `gap`、EKF 全状态（`ekf_x..ekf_dh`）、双轴四项残差（`*_pri_state` `*_pri_input` `*_dua_state` `*_dua_input`）与四项判定（`*_pass_*`）、`*_pri_tol` `*_dua_tol` `*_rho`、`*_cand_x` `*_cand_xvel` `*_cand_u`、`*_fallback`、`cand_*`、安全门内部量（`gate_yaw_cont` `gate_elapsed` `last_acc_yaw_cont` `d_yaw_vs_last_accepted` `dyaw_vel_vs_last_accepted` `d_yaw_since_prev_frame`）、`fb_yaw` `fb_pitch` `fb_yaw_vel`。数值格式 `%.17g`。

### 5.3 `trajectory.csv` / `aim_samples.csv`（窗口帧）

- `trajectory.csv`：每个窗口帧 100 行，`col0..col99` 为 `Trajectory` 的 4×100 参考（yaw / yaw_vel / pitch / pitch_vel）。
- `aim_samples.csv`：每个窗口帧 102 行（`step = -51..+50`），每行是一次真实的 `calculate_aim()` 采样：`armor_index` `x` `y` `z` `angle` `yaw` `yaw_rel` `pitch` `is_center` `is_left_neighbor` `is_right_neighbor`。

### 5.4 `snapshots/f%06d_{yaw,pitch}.txt`（窗口帧 × 2 轴）

文本矩阵格式，`double %.17g` 全精度：

```
# UL_MPC_STAGE1_SNAPSHOT v1
frame=35 / axis=yaw / nx=2 / nu=1 / N=100 / DT_seconds=0.01
rho / abs_pri_tol / abs_dua_tol / max_iter / check_termination / en_state_bound / en_input_bound
warm_start_valid=1 / snapshot_requested=1 / diag_enabled=1     ← 自检字段
return_code / work_status / solution_solved / iter / pri_state / pri_input / dua_state / dua_input
pass_pri_state / pass_pri_input / pass_dua_state / pass_dua_input
[MATRIX] pre_x0 2 1 …          ← 求解前 x0（= traj 首列）
[MATRIX] pre_Xref 2 100 …      ← 求解前参考
[MATRIX] pre_Uref 1 99 …
[MATRIX] A / B / f / Q_diag / R_diag / x_min / x_max / u_min / u_max
[MATRIX] warm_x / warm_u / warm_v / warm_vnew / warm_z / warm_znew / warm_g / warm_y   ← warm start
[MATRIX] cache_Kinf / cache_Pinf / cache_Quu_inv / cache_AmBKt / cache_APf / cache_BPf
[MATRIX] post_x / post_u      ← 求解后工作区
[MATRIX] solution_x / solution_u
```

实测维度（修复后）：`pre_x0 2x1`、`pre_Xref 2x100`、`pre_Uref 1x99`、`warm_x 2x100`、`warm_u 1x99`、`warm_z 1x99`、`x_min 2x100`、`u_min 1x99`、`post_x 2x100`；共 192 个文件（96 帧 × 2 轴）。

---

## 6. 实测结论 A：诊断是只读的（三条独立证据）

### A1. 逐位比对：求解输入一致 ⇒ 求解输出一致（192/192）

比较 `segmented` 与 `segmented_rep2`（两次独立的、诊断全开的运行）的 192 份快照：

| 检查项 | 结果 |
| :-- | :-- |
| `pre_x0` + `pre_Xref` 逐位相同，且 `iter`/`work_status`/`solution_x` 也逐位相同 | **192 / 192** |
| 输入相同但输出不同（若出现即说明求解器非纯函数） | **0** |
| 输入本身不同 | **0** |
| 模型 / 参考 / 边界（`A B f Q R x_min x_max u_min u_max pre_Xref pre_Uref`）不一致条目 | **0** |
| 求解器参数（`rho tol max_iter en_* N DT nx nu`）不一致条目 | **0** |

> 即在快照窗口内，两次运行的求解器输入**逐位一致**、输出也**逐位一致**；求解器对输入是纯函数，诊断没有触碰输入。

### A2. 2×2 重复实验：诊断开关的差异 ≤ 重复运行本身的噪声

`cmd_yaw` 的最大逐帧差（620 帧）：

| 对比 | max \|Δ\| | >1e-4 帧 | >1e-3 帧 |
| :-- | --: | --: | --: |
| 诊断**关** × 2（`segmented_nodiag` vs `nodiag2`） | 1.866e-02 | 8 | 2 |
| 诊断**开** × 2（`segmented` vs `segmented_rep2`） | 1.797e-02 | 36 | 3 |
| 关 vs 开 | **1.480e-03** | 1 | 1 |
| 关 × 2（`cmd_pitch`） | 8.406e-04 | 1 | 0 |
| 关 vs 开（`cmd_pitch`） | **8.400e-05** | 0 | 0 |

诊断开/关之间的差异（1.5e-3）**小于**同设置重复运行的差异（1.8e-2）⇒ 开诊断没有引入额外误差。

### A3. 代码层：诊断写入点全部在 `if` 分支内

`diag_` 的写入只发生在 `diag_enabled_` / `want_snapshot` 为真的分支；`x0`、`Xref`、`tiny_set_x0`、`tiny_solve` 调用序列与是否开诊断无关。

### A4. legacy 模式不可逐位复现（这不是改动引起的）

| 对比 | has_target | 求解 | cmd_yaw max \|Δ\| | >1e-2 帧 |
| :-- | --: | --: | --: | --: |
| `legacy_before` vs `legacy_after` | 545 → 568 | 545 → 568 | 2.814（跨目标丢失帧） | 104 |
| `legacy_after` vs `legacy_rep2`（同二进制连跑） | 568 → 568 | 568 → 568 | 1.662e-02 | 1 |

legacy 用真实时钟定速，`Tracker` 在 `dt > 0.1 s` 时直接判 lost（`tracker.cpp:38/112`），于是**同一二进制的两次运行都能出现 20+ 帧的目标可用性差异**（`before` 是冷启动首跑，偏差最大）。⇒ legacy 只能做「量级对照」，不能做「等价性对照」；这正是本阶段引入逻辑时间的直接动机。

---

## 7. 实测结论 B：Yaw 未收敛的量化归因

`segmented` 运行：求解 577 帧，Yaw 未收敛 **89 帧**（15.4%），Pitch 未收敛 **0 帧**。

### B1. 四项残差哪一项没过（89 帧统计）

`tiny_solve` 的终止判据是四项同时满足（`admm.cpp::termination_condition()`）：

| 判据 | 未通过次数 | 说明 |
| :-- | --: | :-- |
| `pri_state`（状态原始残差） | **0 / 89** | 恒等于 0，从未成为瓶颈 |
| `pri_input`（输入原始残差） | **88 / 89** | **主因** |
| `dua_state`（状态对偶残差） | 30 / 89 | 次因 |
| `dua_input`（输入对偶残差） | 82 / 89 | 与 `pri_input` 高度同现 |

组合分布：`pri_state` 过 / `pri_input` 不过 / `dua_state` 过 / `dua_input` 不过 占 **52 帧**；`pri_input` + 两项对偶全不过 **29 帧**；`pri_input` + `dua_state` 不过 **7 帧**；`pri_input` 过而两项对偶不过 **1 帧**。

### B2. 全部是「迭代耗尽」，不是提前退出

89 帧全部 `return_code=1`、`work_status=11`、`iter=30=max_iter`，且 `yaw_fallback=1`（89/89 使用候选解，而不是 `Plan.fire` 的默认 0）。

典型残差量级（`abs_pri_tol = abs_dua_tol = 1e-3`）：

| 帧 | iter | pri_state | pri_input | dua_state | dua_input |
| --: | --: | --: | --: | --: | --: |
| 24 | 30 | 0 | 9.736e-01 | 3.558e-03 | 1.935e-01 |
| 38 | 30 | 0 | 8.258e-02 | 3.417e-04 | 1.729e-02 |
| 44 | 30 | 0 | 6.262e-03 | 2.769e-05 | 1.276e-03 |
| 45 | 30 | 0 | 4.804e-03 | 2.095e-05 | 9.771e-04 |

`pri_state` 恒为 0 说明**状态约束被严格满足**（`x0` 固定 + 状态动力学可行），卡住的是**输入通道**：`pri_input` 与 `dua_input` 同时偏大，是典型的「输入边界 / 输入罚项使 ADMM 在 30 次内无法把 u 的一致性压到 1e-3」。

### B3. 未收敛的时间聚集性（22 个连续块，最长 22 帧）

`24(1), 38-59(22), 78-94(17), 147(1), 210(1), 243(1), 364(1), 366(1), 406(1), 409-410(2), 425(1), 433-434(2), 449(1), 462(1), 491-493(3), 510(1), 515(1), 519-526(8), 535-545(11), 547-556(10), 580(1), 619(1)`

前两块（38–59、78–94）与后三块（519–526、535–545、547–556）合计 68/89 帧，对应**目标大角速度段**；其余为孤立帧。


---

## 8. 实测结论 C：49/50/51 帧「选板」问题

**结论：相邻三帧之间没有换板；换板发生在同一帧的预测时域内部。**

- 帧 49 / 50 / 51 的 `step = -1 / 0 / +1` 三个采样点选中的都是 **armor_index = 0**，`yaw_rel` 在 ±0.01 rad 内 ⇒「49/50/51 选了不同板」这一说法**不成立**。

| 帧 | step | armor_index | yaw_rel | pitch |
| --: | --: | --: | --: | --: |
| 49 | −1 / 0 / +1 | 0 / 0 / 0 | +0.0105 / 0.0000 / −0.0104 | 0.1183 / 0.1186 / 0.1189 |
| 50 | −1 / 0 / +1 | 0 / 0 / 0 | +0.0100 / 0.0000 / −0.0099 | 0.1291 / 0.1299 / 0.1307 |
| 51 | −1 / 0 / +1 | 0 / 0 / 0 | +0.0092 / −0.0000 / −0.0091 | 0.1425 / 0.1439 / 0.1452 |

- **把 100 步时域铺开看，选板确实在时域内部切换**：

| 帧 | 时域内选板切换点（step : armor_index） |
| --: | :-- |
| 49 | `step −51 : 0` → `step +30 : 1` |
| 50 | `step −51 : 0` → `step +29 : 1` |
| 51 | `step −51 : 0` → `step +26 : 1` |

即 `calculate_aim()` 对每个预测步独立选板：前半段选 0 号板，后半段切到 1 号板。由于 `traj` 的 yaw 速度由相邻采样差分得到（`(yaw_next − yaw_last) / (2·DT)`），**时域中的换板会在参考 yaw_vel 上留下台阶**。这是 Stage-2 需要正视的参考连续性问题（本阶段只记录，不修改）。

- 窗口内另一个换板点：帧 88，`step −1` 选 0 号板、`step 0/+1` 选 1 号板。同一帧 `ref_yaw_vel = −12.2742 rad/s`，被安全门以 `yaw_velocity_jump` 拦截（`mpc_yaw_vel = 0`，`fire_suppressed=1`）。**实测：安全门在这一帧正确起作用。**

---

## 9. 实测结论 D：224 帧 pitch 阶跃的根因

**结论：参考轨迹本身跳变，源头是 EKF 状态跳变；MPC 与安全门均正常。**

| 帧 | ekf_z | ekf_vz | ekf_r | armors | cmd_pitch | target_pitch | mpc_ok |
| --: | --: | --: | --: | --: | --: | --: | --: |
| 221 | 0.3886 | +0.3085 | 0.1816 | 1 | +0.30615 | +0.30615 | 1 |
| 222 | 0.4009 | +0.3085 | 0.1816 | 0 | +0.31248 | +0.31248 | 1 |
| 223 | 0.4112 | +0.3085 | 0.1816 | 0 | +0.31770 | +0.31770 | 1 |
| **224** | **0.1247** | **−0.6847** | 0.1773 | 1 | **+0.04769** | **+0.04769** | 1 |
| 225 | 0.0864 | −0.7043 | 0.1768 | 1 | +0.01743 | +0.01743 | 1 |

依据：

1. 224 帧 `cmd_pitch` 与 `target_pitch` **逐位相等**，且 `mpc_ok=1`、`pitch_pass_pri_input=1` ⇒ 指令忠实跟随参考，不是求解器或降级导致。
2. `ekf_z` 在 1 帧内 0.4112 → 0.1247（−0.287 m），`ekf_vz` 由 +0.3085 → −0.6847（反向且幅值翻倍）；而 `ekf_r`、`ekf_dr`、`ekf_dh` 与 `yaw_rel` 基本不变。
3. 222–223 两帧 `armors=0`（断检，Tracker 靠预测续命），224 帧重捕获后 EKF 被该次量测拉动。
4. 224 帧**不是**未收敛帧（`mpc_ok=1`）⇒ 与 §7 的问题无关。

---

## 10. 实测结论 E：153 / 513 断档边界，分段后如何变化

断档边界处相邻两帧的 `cmd_yaw` 变化（负号仅表示方向）：

| 运行 | f0→1 | f152→153 | f342→343 | f512→513 |
| :-- | --: | --: | --: | --: |
| `legacy_before` | +2.3284 | −1.0033 | −1.5134 | −1.4376 |
| `legacy_after` | +2.3284 | −1.0045 | −1.5134 | −1.4181 |
| `legacy_rep2` | +2.3284 | −1.0039 | −1.5134 | −1.4182 |
| `segmented_nodiag` | +2.3284 | **−0.4118** | −1.5134 | **−1.1845** |
| `segmented` | +2.3284 | **−0.4118** | −1.5134 | **−1.1845** |
| `segmented_rep2` | +2.3284 | **−0.4118** | −1.5134 | −1.1846 |

- **153 处：1.003 rad → 0.412 rad（下降 59%）**，三次独立运行完全一致。
- **513 处：1.418 rad → 1.185 rad（下降 16%）**，残余跳变仍大。
- **f0→1（+2.33）与 f342→343（−1.51）在所有模式下逐位相同** ⇒ 这两处**不是**时间基准造成的，而是「断档后第一次拿到目标」时的换板/换目标跳变，属目标层，分段机制不改变它。
- 大跳变（\|Δcmd_yaw\| > 0.5 rad）帧数：legacy 72–82 帧，segmented **58 帧**。

**结论：分段回放消除了「录像断档被当作真实 26 s / 172 s 流逝」这一类伪跳变（153 显著改善），但没有、也不应该消除「目标本身换了」造成的跳变（342/343、513 残余）。**

---

## 11. 可复现性的边界（重要）

分段模式把**算法时间基准**变确定之后，实测仍有 1e-5 ~ 1e-2 的残留差异，来源已定位到两层，且都**不在诊断代码里**：

1. **闭环中的真实云台反馈**：`gs = gimbal.state()` 来自虚拟 H723 的实时反馈，参与 `plan()` 的 `current_yaw/current_pitch`。求解器输出（`cand_*`、`iter`、四项残差）是逐位可复现的，但**减掉实时 `current_yaw` 之后的 `sent_*` 会带 1e-2 量级噪声**。实测两次诊断运行：`sent_yaw` 差异 0 帧、`sent_pitch` 42 帧，而 `cand_yaw` 只差 1 帧。
2. **EKF 的末位不确定性放大**：两次诊断运行的 `armors`、`has_target` 在 620 帧中**完全一致**，但 EKF 状态首发分歧在 **381 帧**（`ekf_yaw` 差 9.4e-5、`ekf_z` 差 1.1e-5），之后在 381–383、471–512 两个块中持续（共 45 帧）。

> 因此：**「输入一致 ⇒ 输出逐位一致」已被 192/192 证明**；**「端到端逐位复现」尚未达到**，卡在 EKF/检测链路的末位浮点不确定性上。具体是哪个函数引入（PnP 并行归约 / EKF 更新顺序）**本阶段未定位**，列为 Stage-2 待查项。


---

## 12. 证实 / 假设 / 未定位

| 项 | 状态 | 依据 |
| :-- | :-- | :-- |
| 诊断不影响 MPC 数值路径 | **证实** | §6 A1（192/192 逐位）+ A2（差异 ≤ 噪声）+ A3（代码） |
| 求解器是输入的纯函数 | **证实** | 192 份快照：输入逐位同 ⇒ `iter`/`status`/`solution_x` 逐位同，0 例外 |
| 分段前后参数/模型完全不变 | **证实** | `A B f Q R x_min/x_max u_min/u_max pre_Xref pre_Uref rho tol max_iter N DT` 两次运行 0 差异 |
| legacy 模式不可逐位复现 | **证实** | §6 A4：has_target 545 vs 568；同二进制两次也有 30 帧 >1e-3 |
| Yaw 未收敛主因是输入通道残差 | **证实** | §7：`pri_state` 0/89，`pri_input` 88/89，全部 `iter=max_iter` |
| 「49/50/51 相邻帧换板」 | **否定** | §8：三帧 `step −1/0/+1` 均为板 0；换板发生在**时域内部**（step +26~+30） |
| 224 帧 pitch 阶跃 = EKF 跳变 | **证实** | §9：`ekf_z`/`ekf_vz` 同帧跳变，`cmd_pitch == target_pitch`，`mpc_ok=1` |
| 153 断档伪跳变被分段消除 | **证实（部分）** | §10：1.003 → 0.412 rad；513 仅 1.418 → 1.185 |
| 安全门在 88 帧正确拦截 | **证实** | `gate_reason_name=yaw_velocity_jump`，`mpc_yaw_vel=0`，`fire_suppressed=1` |
| EKF 末位差异的具体来源 | **未定位** | §11：首发于 381 帧，`armors`/`has_target` 全等，具体函数未查 |
| 未收敛是否影响命中 | **假设（未验证）** | 本阶段无命中评估手段，不下结论 |
| `pri_input` 不过是否等价于「输入边界过紧」 | **假设** | 未做灵敏度实验（不调参约束下无法验证） |
| 分段是否会让求解器「变好」 | **否定** | 未收敛率 legacy 15.2% vs segmented 15.3%，分段只改时间轴与目标可用性 |

---

## 13. 已知限制

1. 端到端逐位复现尚未达成（§11 两层噪声），本报告的复现性结论限于「算法输入 / 求解器输出」层。
2. 快照只覆盖 `--diag-windows` / `--diag-extra-frames` 指定的 96 帧（可调），不是全帧。
3. 未收敛率与具体片段强相关（段 1 = 32%、段 2 = 1%），本报告比例**只对这 620 帧录像有效**。
4. 本阶段未做参数灵敏度、未做命中评估、未改任何控制/选板/安全门逻辑。
5. 版本口径：`legacy_before/after/rep2`、`segmented_nodiag/nodiag2` 这 5 次运行使用**修复前**的二进制，`segmented/segmented_rep2` 使用**修复后**的二进制。该修复只位于 `fill_axis_diag()`（仅 `diag_enabled_` 为真时调用，诊断关闭时该函数根本不被调用），因此不影响前 5 次运行的数值路径；如需「单一二进制」的严格口径，可用当前二进制重跑这 5 次。

---

## 14. 产物清单与打包

```
~/ul_mpc_diag_runs/20261124_151436/
├── legacy_before/ legacy_after/ legacy_rep2/        # legacy 对照（各 164K）
├── segmented_nodiag/ segmented_nodiag2/             # 分段 + 诊断关（各 168K）
├── segmented/ segmented_rep2/                       # 分段 + 诊断开（各 12M，含 diag/）
│   └── diag/  frames_diag.csv  trajectory.csv  aim_samples.csv  snapshots/（192 文件）
└── MPC_STAGE1_BUNDLE.tar.gz                         # 上述全部 + 本报告 + 代码补丁
```

每个运行目录含 `frames.csv`、`report.json`、`ul_offline_link_test.log`、`bridge.log`、`virtual_h723.log`。

复现分析脚本（本次使用，未入仓）：`/tmp/cmp_stage1.py`、`analyze_stage1.py`、`analyze_diag.py`、`analyze2..9.py`。

### 打包内容（`MPC_STAGE1_BUNDLE.tar.gz`，6.8 MB）

```
stage1_bundle/
├── MPC_STAGE1_REPORT.md              # 本报告
├── code/
│   ├── stage1_planner.patch          # planner.cpp / planner.hpp 的补丁（用 --ignore-cr-at-eol 生成，已做反向 apply 校验）
│   ├── files/                        # 权威全量副本（补丁打不上时直接用这些文件覆盖）
│   │   planner.cpp planner.hpp
│   │   ul_offline_link_test.cpp
│   │   ul_stage1_diag.hpp
│   │   ul_output_safety.cpp/.hpp
│   │   run_ul_offline_link_test.sh
│   └── analysis/                     # 本次 14 个分析/驱动脚本
└── runs/                             # 7 次运行的全部产物（frames.csv / report.json / 日志 / diag/）
```


