# 英雄自瞄 `standard` 与 `standard_mpc` 源码对比报告

## 0. 分析范围、依据与结论摘要

本报告只分析当前工作区的外层工程，不分析内部嵌套的 `sp_vision_25-main`。分析对象是当前工作区源码（包括工作区中尚未提交的 `tasks/auto_aim/planner/planner.cpp`、`planner.hpp`、`configs/standard9.yaml` 等现状），没有用文件名代替调用链判断，也没有把 `Planner` 的调试量当作实际串口输出。

核心结论如下。

1. CMake 同时构建 `standard`、`standard_mpc`、`mt_standard`、`auto_aim_debug_mpc` 四个独立目标；仅凭 CMake 不能称其中某一个为唯一主程序。外层工程唯一直接的自动启动证据是 `autostart_sp_vision.sh` 启动 `build/auto_aim_debug_mpc` 并传入 `configs/standard9.yaml`（`autostart_sp_vision.sh:6-20`）。该脚本写死的工作目录与本次分析路径不同，因此部署机最终启动项仍需现场确认。
2. `standard.cpp` 是 `CBoard + Aimer + io::Command` 链；`standard_mpc.cpp` 是 `Gimbal + Planner + Plan + BCP 17-byte payload` 链。二者复用 Camera、YOLO、Solver、Tracker、Target 和无阻力弹道模型，但最终控制、开火与串口协议不同。
3. 当前 `standard9.yaml` 配置 `planner.trajectory_type: "mpc"`（`configs/standard9.yaml:93-105`），所以 Yaw MPC 和 Pitch MPC 都实际运行。
4. Pitch MPC 没有被取消：成功时 `plan.pitch` 来自 `pitch_solver_->work->x(0, HALF_HORIZON)`（`tasks/auto_aim/planner/planner.cpp:246-249`），`standard_mpc` 又把它作为 `gimbal.send()` 最后一个参数发送（`src/standard_mpc.cpp:79-87`）。
5. 串口只发送 Pitch 角度，不发送 `pitch_vel` 或 `pitch_acc`；这两个量虽然在 `Plan` 中存在并会被计算，但不在 `Gimbal::send()` 签名和 17-byte payload 中（`tasks/auto_aim/planner/planner.hpp:27-38`，`io/gimbal/gimbal.hpp:126-145`，`io/gimbal/gimbal.cpp:151-161`）。
6. `status=1, iter=30` 的准确含义是 TinyMPC 在 30 次 ADMM 迭代内没有满足残差阈值，而不是源码已证明数值“发散”。日志文字 `diverged` 比实际状态更强。
7. 当前最需要优先处理的安全问题不是“Pitch MPC 是否存在”本身，而是：实际 Pitch 对准误差未进入最终开火门；`GimbalState::bullet_speed` 在接收代码中从未更新，当前一直使用初始化的 25 m/s；Pitch 收发符号不对称；`standard` 路径忽略 `command.control` 且固定发送控制模式 1。详见第 10 节。

---

## 1. 项目入口与构建目标

### 1.1 CMake 构建关系

顶层 `add_sp_target()` 会给目标链接 `io`、`serial`、`tools`、`auto_aim`、`tinympcstatic`、OpenCV、MVS、yaml-cpp，并在 OpenVINO 存在时链接其 Runtime（`CMakeLists.txt:101-127`）。四个关注目标如下。

| 源文件 | CMake 目标 | 直接构建/链接依据 | 真实控制链 |
|---|---|---|---|
| `src/standard.cpp` | `standard` | `CMakeLists.txt:143-146` | `CBoard + Aimer + io::Command` |
| `src/standard_mpc.cpp` | `standard_mpc` | `CMakeLists.txt:132-142`，额外链接 `auto_buff` | `Gimbal + Planner + Plan`，兼有打符分支 |
| `src/mt_standard.cpp` | `mt_standard` | `CMakeLists.txt:157-188` | 异步 YOLOv5 + `CommandGener` + `Aimer/Shooter/CBoard`，兼有非 MPC 打符 |
| `src/auto_aim_debug_mpc.cpp` | `auto_aim_debug_mpc` | `CMakeLists.txt:148-151` | `Gimbal + Planner`，无模式门控的可视化调试入口 |

`auto_aim` 目标把 Solver、Aimer、Target、Tracker、Shooter、YOLO、Planner、TinyMPC 等全部编入同一对象库（`tasks/auto_aim/CMakeLists.txt:8-29`）。因此“链接了某模块”不等于入口真实调用了该模块。例如 `standard.cpp` 构造了 `Shooter`，但循环内没有调用 `Shooter::shoot()`。

### 1.2 四个入口的初始化与用途

#### `standard.cpp`

- 命令行默认配置为 `configs/standard3.yaml`，读取第一个位置参数；帮助或空路径直接退出（`src/standard.cpp:24-35`）。
- 初始化 `Exiter/Plotter/Recorder`、`CBoard/Camera`、`YOLO(debug=false)/Solver/Tracker/Aimer/Shooter`（`src/standard.cpp:37-48`）。其中 Plotter、Recorder、Shooter 在该入口后续均未实际使用。
- 主循环不按 `mode` 分支，只记录模式变化；无论 `idle/auto_aim/buff` 都继续检测、规划并发送（`src/standard.cpp:54-79`）。

#### `standard_mpc.cpp`

- 配置路径没有默认值，必须传位置参数（`src/standard_mpc.cpp:25-38`）。
- 初始化 `Gimbal/Camera`、`YOLO(debug=true)/Solver/Tracker/Planner`、容量 1 且满时覆盖旧元素的目标队列，以及整套打符模块（`src/standard_mpc.cpp:40-59`；队列覆盖语义见 `tools/thread_safe_queue.hpp:22-36`）。
- 单独规划线程约每 10 ms 读取最新目标和云台状态，调用五参数 Planner 重载并发送；主线程负责模式、通信健康、采图、检测、跟踪和打符分支（`src/standard_mpc.cpp:65-93,99-170`）。

#### `mt_standard.cpp`

- 初始化 `Camera/CBoard`、`MultiThreadDetector/Solver/Tracker/Aimer/Shooter`、打符模块与 `CommandGener`（`src/mt_standard.cpp:40-59`）。
- 检测线程只在 `auto_aim` 模式采图并异步推理（`src/mt_standard.cpp:64-75`）。`MultiThreadDetector` 直接按配置加载模型，但后处理注释明确“暂不支持 yolov8/ROI”，实际结构与同步 `YOLO` 不完全等价（`tasks/auto_aim/multithread/mt_detector.hpp:18-37`，`mt_detector.cpp:43-77`）。
- 主线程拿到异步检测结果后执行 Solver/Tracker，再把目标推给 `CommandGener`（`src/mt_standard.cpp:77-99`）。`CommandGener::generate_command()` 才真正执行 `Aimer::aim()`、`Shooter::shoot()`、赋值 `command.shoot` 并调用 `CBoard::send()`（`tasks/auto_aim/multithread/commandgener.cpp:37-68`）。这与 `standard.cpp` “构造 Shooter 但不调用”的行为不同。
- 打符分支使用 `auto_buff::Aimer::aim()` 和 `CBoard`，不是 `Planner/TinyMPC`（`src/mt_standard.cpp:102-129`）。

#### `auto_aim_debug_mpc.cpp`

- 初始化 `Gimbal/Camera/YOLO(debug=true)/Solver/Tracker/Planner` 和目标队列（`src/auto_aim_debug_mpc.cpp:28-49`）。
- 规划线程无 `GimbalMode` 门控、无 `is_gimbal_alive()` 发送保护，持续调用 Planner 和 `gimbal.send()`，同时发布调试数据（`src/auto_aim_debug_mpc.cpp:51-124`）。
- 主线程持续采图、姿态同步、检测、跟踪、重投影与 GUI 显示（`src/auto_aim_debug_mpc.cpp:127-175`）。
- 自动启动脚本指向此调试入口，而不是 `standard_mpc`（`autostart_sp_vision.sh:6-20`）。这意味着在现有仓库证据下，“部署启动入口”和“名称上的主程序”不是同一个概念。

---

## 2. 两套自瞄完整流程

### 2.1 `standard.cpp` 完整调用链

```text
main(config)
  ├─ CBoard(config) ── 串口接收线程 ── process_packet()
  │                                      └─ yaw/pitch反馈 → 四元数队列
  ├─ Camera(config) ── HikRobot/MindVision采集线程
  ├─ YOLO(config, debug=false)
  ├─ Solver(config)
  ├─ Tracker(config, solver)
  ├─ Aimer(config)
  └─ Shooter(config) [仅构造，实际不调用]

while:
  Camera::read(img,t)
  → CBoard::imu_at(t-1ms)
  → Solver::set_R_gimbal2world(q)
  → YOLO::detect(img)
  → Tracker::track(armors,t)
       ├─ Tracker::set_target()/update_target()
       ├─ Solver::solve(armor): solvePnP + 相机/云台/世界坐标变换
       └─ Target EKF 预测/更新
  → Aimer::aim(targets,t,bullet_speed)
       ├─ 延迟预测
       ├─ 选装甲板
       ├─ 最多10次“飞行时间—目标位置—弹道”迭代
       ├─ yaw = atan2(y,x) + yaw_offset
       └─ pitch = ballistic_pitch + pitch_offset
  → io::Command{control=true, shoot=false, yaw, pitch}
  → CBoard::send(command)
       └─ 实际串口：mode=1、yaw、pitch、roll位置写入开火建议
```

源码依据与关键细节：

- 图像由 `Camera::read()` 转交具体相机实现（`io/camera.cpp:11-38`）；`standard9.yaml` 选择 HikRobot 时，采集线程通过 MVS 拉帧并以队列传给调用者（`io/hikrobot/hikrobot.cpp:109-179`，`HikRobot::read()` 在 `:45-52`）。
- 姿态按图像时间减 1 ms 查询（`src/standard.cpp:58-59`），`CBoard::process_packet()` 把反馈 yaw 与取负后的 pitch 组成四元数（`io/cboard.cpp:155-180`），`imu_at()` 再做 slerp（`io/cboard.cpp:245-263`）。
- `Solver::set_R_gimbal2world()` 更新坐标变换（`tasks/auto_aim/solver.cpp:48-52`）。`Solver::solve()` 并非在 `main()` 直接调用，而是在 Tracker 建立/更新目标时调用（`tasks/auto_aim/tracker.cpp:231-267,270-294`）；它执行 IPPE solvePnP、外参变换和姿态优化（`tasks/auto_aim/solver.cpp:54-88`）。
- `Aimer::aim()` 先补偿处理/发射延迟，再以弹道飞行时间迭代预测，最后把偏置各加一次（`tasks/auto_aim/aimer.cpp:32-122`）。弹道模型是不计空气阻力的重力抛物线，Pitch 定义为抬头为正（`tools/trajectory.hpp:6-16`，`tools/trajectory.cpp:7-30`）。
- `Aimer::aim()` 正常返回固定 `shoot=false`（`tasks/auto_aim/aimer.cpp:118-122`）。`standard.cpp` 没有把 `Shooter::shoot()` 结果写回，所以该入口不会主动给出 true 的开火建议（`src/standard.cpp:77-79`）。
- `CBoard::send()` 又不使用 `command.control`，固定 `ctrl_mode=1`；目标无效时仍会发送 mode=1、yaw=0、pitch=0（`io/cboard.cpp:183-224`）。

### 2.2 `standard_mpc.cpp` 完整调用链

```text
main(config)
  ├─ Gimbal(config) ── BCP串口接收线程
  │                      ├─ mode/yaw/pitch/yaw_vel/yaw_acc → GimbalState
  │                      └─ yaw、取负pitch → 四元数队列
  ├─ Camera(config)
  ├─ YOLO(config, debug=true)
  ├─ Solver(config)
  ├─ Tracker(config, solver)
  ├─ Planner(config)
  │    ├─ setup_yaw_solver()
  │    └─ setup_pitch_solver()
  └─ auto_buff模块

主线程（AUTO_AIM）:
  Camera::read(img,t)
  → Gimbal::q(t)
  → Solver::set_R_gimbal2world(q)
  → YOLO::detect(img)
  → Tracker::track(armors,t)
  → 最新 Target / nullopt 覆盖写入 target_queue

规划线程（约100 Hz，且 mode=AUTO_AIM）:
  target_queue.front() + Gimbal::state()
  → Planner::plan(optional_target, bullet_speed, yaw, yaw_vel, pitch)
       ├─ 延迟预测（高速/低速延迟）
       ├─ 初始弹道飞行时间预测
       ├─ 生成中心前后各约0.5 s的 yaw/yaw_vel/pitch/pitch_vel 参考轨迹
       ├─ Yaw TinyMPC
       ├─ Pitch TinyMPC
       ├─ 收敛则取MPC中点；不收敛则取参考轨迹中点
       ├─ MPC内部开火判定
       └─ 实测Yaw安全门
  → 若通信离线：Gimbal::send(false,false,0,0,0,0)
  → 否则：Gimbal::send(control,fire,yaw,yaw_vel,yaw_acc,pitch)
  → BCP串口帧：mode + yaw + yaw_vel + yaw_acc + pitch
```

主线程另有两条分支：小符/大符调用 `Buff_Detector → buff_solver.solve → SmallTarget/BigTarget → buff_aimer.mpc_aim → gimbal.send`（`src/standard_mpc.cpp:146-166`）；其他模式发送停控零值（`:168-169`）。这里的 `buff_aimer.mpc_aim` 名称不能等同于装甲板 Planner/TinyMPC：其实现直接计算 yaw/pitch 及有限差分速度/加速度，没有调用 TinyMPC（`tasks/auto_buff/buff_aimer.cpp:69-147`）。

Planner 的真实预测次序是：

1. `optional<Target>` 重载先按目标角速度选择 `high_speed_delay_time` 或 `low_speed_delay_time`，把 Target 副本预测到“当前时刻 + 延迟”（`tasks/auto_aim/planner/planner.cpp:306-324`）。
2. `plan_impl()` 用当前最近装甲板粗算一次飞行时间并把 Target 再预测该飞行时间（`:128-151`）。
3. `get_trajectory()` 围绕这个已预测的命中时刻向前回退 0.51 s，再以 0.01 s 采样 100 点；第 50 列是中心命中时刻的参考（`:729-752`）。
4. Yaw 和 Pitch MPC 都以参考轨迹第一列而不是实测云台状态为 `x0`（`:178-195`），最后却读取第 50 列作为发送计划（`:232-254`）。所以它是围绕预测命中轨迹的开环平滑/约束规划，不是以实测云台为初态、发送第一步控制量的典型闭环 receding-horizon MPC。

---

## 3. `standard` 与 `standard_mpc` 核心对比

| 项目 | `standard.cpp` | `standard_mpc.cpp` | 复用/替换判断 |
|---|---|---|---|
| 检测算法 | `YOLO(config,false)`（`src/standard.cpp:44,73`） | `YOLO(config,true)`（`src/standard_mpc.cpp:47,138`） | 同一 YOLO 工厂与同一配置选择逻辑；差别主要是 debug 绘制。`standard9` 实际选择 YOLOv5（`configs/standard9.yaml:5-12`；工厂见 `tasks/auto_aim/yolo.cpp:11-30`） |
| Solver | `Solver`，由 Tracker 内部调用 | 同左 | 完全复用（`tasks/auto_aim/tracker.cpp:231-294`） |
| Tracker/Target | 同步跟踪，EKF 状态机 | 同一实现 | 完全复用（`tasks/auto_aim/tracker.cpp:31-95`） |
| Aimer | 实际调用 `Aimer::aim()` | 装甲自瞄不调用 Aimer | 被 Planner 替换；打符使用另一个 `auto_buff::Aimer` |
| Planner | 无 | 实际调用 `Planner::plan()` | 新增 |
| MPC | 无 | Yaw、Pitch 各一个 TinyMPC | 新增；`standard9` 两轴都启用 |
| Yaw 计算 | 预测装甲点 `atan2(y,x)+yaw_offset`，直接作为命令（`aimer.cpp:118-122`） | 每个参考点同样 `atan2+yaw_offset`，再经 Yaw MPC/降级（`planner.cpp:683-718,729-752,232-244`） | 基础角度算法复用思想，输出生成被替换 |
| Pitch 计算 | 迭代弹道 `Trajectory.pitch + pitch_offset`（`aimer.cpp:68-121`） | 参考轨迹逐点 `Trajectory.pitch + pitch_offset`，再经 Pitch MPC/降级（`planner.cpp:711-716,729-752,246-255`） | 弹道模型复用，输出生成被替换 |
| 弹道解算 | 最多 10 次飞行时间迭代（`aimer.cpp:78-116`） | 先用一次粗飞行时间预测，再对各参考点重算弹道角；没有同等的飞行时间收敛循环（`planner.cpp:133-151,683-718`） | 同一 `tools::Trajectory`，调用策略不同 |
| 开火判断 | `Aimer` 返回 false；`Shooter` 构造但未调用，因此始终不请求开火 | `yaw_ok && pitch_ok && 规划误差阈值`，再过实测 Yaw 安全门（`planner.cpp:257-273,580-615`） | 完全替换。`auto_fire` 只在 Shooter 中读取，Planner 不读取它（`shooter.cpp:10-23`） |
| 云台反馈利用 | 四元数用于 Solver 世界坐标；主循环算出的 `ypr` 未用于 Shooter（`standard.cpp:59,69-77`） | 四元数用于 Solver；yaw/yaw_vel/pitch 传给 Planner，但 MPC 模式下不作为 `x0`，只在最终 Yaw 开火门使用；Pitch 反馈未参与门控（`standard_mpc.cpp:77-86`，`planner.cpp:178-195,580-615`） | 通信与安全门新增，但当前 MPC 仍是开环初态 |
| 下位机字段 | `CBoard` 25-byte payload：固定 mode、yaw、pitch、以 roll 字段承载开火建议、其余常数（`cboard.cpp:202-230`） | `Gimbal` 17-byte payload：mode、yaw、yaw_vel、yaw_acc、pitch（`gimbal.cpp:124-167`） | 协议完全替换 |
| 异常处理 | 串口打开失败直接 `exit(-1)`；串口写异常吞掉；相机/弹道无解返回无控制（`cboard.cpp:31-40,232-238`；`aimer.cpp:63-107`） | 串口自动重连、100 ms alive 判断、发送统计；无解返回停控；MPC 不收敛有参考轨迹降级（`gimbal.cpp:20-50,346-386`；`planner.cpp:239-255`） | `standard_mpc` 新增通信健康与 MPC 降级，但仍有协议/线程安全缺口 |
| 降级策略 | 子弹速度 `<14` 改 23 m/s；无目标/无解输出 control=false 零值（`aimer.cpp:36-43,63-107`） | 子弹速度不在 `[10,25]` 改 22 m/s；Yaw/Pitch 各自失败退回参考角/速度且加速度置零；通信离线停控（`planner.cpp:128-131,239-255`，`standard_mpc.cpp:81-87`） | `standard_mpc` 新增显式轴级降级 |

完全复用模块：Camera 抽象及具体驱动、YOLO 工厂/模型后处理、Armor、Solver、Tracker、Target EKF、`tools::Trajectory`。

被替换模块：装甲自瞄的 Aimer 输出、Shooter 开火逻辑、CBoard 发送协议。

新增模块：Planner、Yaw/Pitch TinyMPC、`Plan` 数据结构、目标队列/规划线程、Gimbal BCP 协议、通信 alive/统计/重连、打符模式分支。

---

## 4. Pitch 轴当前真实实现

### 4.1 `standard.cpp` 如何计算和发送 Pitch

1. Tracker 给出世界坐标中的装甲板预测状态。
2. `Aimer::aim()` 预测延迟并最多迭代 10 次飞行时间（`tasks/auto_aim/aimer.cpp:39-116`）。
3. 每次弹道由 `tools::Trajectory(v0,d,h)` 求低时间解；其 `pitch` 是抬头为正的弹道角（`tools/trajectory.hpp:6-16`，`trajectory.cpp:9-30`）。
4. 最终 `command.pitch = current_traj.pitch + pitch_offset_`（`aimer.cpp:118-122`）；`pitch_offset_` 从 YAML 的 degree 除以 57.3 转 rad（`:14-24`）。
5. `CBoard::send()` 把它直接转换为 `degree*1000` 的 int32 发送，没有再做相对化或取负（`io/cboard.cpp:216-224`）。

因此从上位机源码可证明：该入口发出的数值来源是“世界坐标绝对弹道 Pitch + 静态偏置”，不是 Pitch 速度/加速度，也不是由当前 Pitch 相减得到的增量。下位机最终把该字段理解成绝对角度、相对角度还是增量，仍需下位机协议处理代码确认。

### 4.2 `standard_mpc.cpp` 如何计算和发送 Pitch

`standard9.yaml` 下的装甲自瞄路径如下：

1. `Planner` 构造时读取 `pitch_offset`、`max_pitch_acc` 并创建 Pitch TinyMPC（`tasks/auto_aim/planner/planner.cpp:18-28,110-111`）。
2. `calculate_aim()` 对选中装甲板重新求无阻力弹道并返回 `bullet_traj.pitch + pitch_offset_`（`:683-718`）。偏置在这里加一次。
3. `get_trajectory()` 在 100 个采样点上生成 `[pitch,pitch_vel]` 参考（`:729-752`）。这里反复计算的是不同预测时刻的弹道参考，不是把偏置累计多次。
4. `plan_impl()` 用参考第一列 `[pitch,pitch_vel]` 初始化 Pitch MPC，把整段参考写入 `Xref` 并调用 `tiny_solve()`（`:189-195`）。实测 `current_pitch` 没有进入 MPC 初态。
5. 成功时：`plan.pitch = pitch_solver_->work->x(0,50)`；失败时：`plan.pitch = traj(2,50)`（`:246-255`）。
6. `standard_mpc` 调用五反馈参数重载，返回的是绝对计划量；只有另一个四参数兼容重载会执行 `plan.pitch -= current_pitch`，但本入口没有调用它（`:298-324` 对比 `:327-366`；入口调用见 `src/standard_mpc.cpp:79`）。
7. 最终 `gimbal.send(..., plan.pitch)`（`src/standard_mpc.cpp:85-87`），串口将该角度转成 `degree*1000`（`io/gimbal/gimbal.cpp:130-161`）。

### 4.3 `plan.pitch` 与 `plan.target_pitch`

- `plan.target_pitch`：第 50 列的原始弹道参考角，即 `traj(2, HALF_HORIZON)`（`planner.cpp:232-233`）。它已经包含弹道补偿和 `pitch_offset`。
- `plan.pitch`：实际计划输出。Pitch MPC 收敛时是优化后的第 50 列角度；未收敛时回退为 `plan.target_pitch` 同源的参考角（`planner.cpp:246-255`）。
- 标准 MPC 配置下，`plan.target_pitch` 只用于调试/安全分析，没有传给 `gimbal.send()`；真正发送的是 `plan.pitch`（`src/auto_aim_debug_mpc.cpp:86-97` 与 `:62-63` 可直接对照）。
- Quintic 模式是另一条分支：五次多项式只规划 Yaw，Pitch 直接使用当前运动目标的弹道状态，`plan.pitch=shoot.pitch`（`planner.cpp:428-457`）。但把 `trajectory_type` 改成 quintic 会同时换掉 Yaw MPC，不是“只关闭 Pitch MPC”的开关。

### 4.4 Pitch MPC 是否参与输出、是否发送速度/加速度

结论：**Pitch MPC 实际参与角度输出；Pitch 速度和加速度不发送。**

- 参与角度输出证据：`pitch_ok` 分支给 `plan.pitch` 赋 MPC 状态（`planner.cpp:246-249`），入口把 `plan.pitch` 作为最后一个实参（`standard_mpc.cpp:85-87`），协议把最后一个实参编码为 Pitch int32（`gimbal.cpp:106-138,151-161`）。
- `plan.pitch_vel` 和 `plan.pitch_acc` 会从 MPC 读取（`planner.cpp:248-249`），调试入口也会画图（`auto_aim_debug_mpc.cpp:95-97`），但 `Gimbal::send()` 只有六个参数且 Pitch 只有一个 float（`gimbal.hpp:126-128`）。payload 也没有 Pitch vel/acc（`gimbal.hpp:141-145`）。

### 4.5 Pitch MPC 不收敛与开火关系

- 不收敛时仍发送参考 Pitch 角和参考 Pitch 速度（内部），并把内部 Pitch 加速度置零（`planner.cpp:250-255`）；只有角度进入协议。
- 当前工作区源码明确要求 `yaw_ok && pitch_ok` 才能置 `plan.fire=true`（`planner.cpp:257-273`）。所以 Pitch MPC 未在 30 次内收敛会禁止本周期开火，但不会禁止角度控制。
- 最终 `apply_fire_safety()` 只计算 `plan.yaw-target_yaw`、实测 yaw 与计划/目标 yaw 的误差；传入的 `current_pitch` 完全没有被读取（`planner.cpp:580-615`）。因此“Pitch MPC 求解器收敛”被当成 Pitch 轴条件，但“真实机械 Pitch 已对准目标”没有被验证。

### 4.6 是否存在重复规划、重复补偿或职责冲突

- **不存在静态偏置被数值累计两次的证据。** `pitch_offset_` 在 `calculate_aim()` 每个时刻的弹道参考中加一次（`planner.cpp:711-718`），MPC只是跟踪这些参考。
- **存在两层 Pitch 职责。** 上位机先生成带弹道补偿的 Pitch 参考，又用开环 Pitch MPC 改写成 `plan.pitch`；下位机还必须把收到的单一 Pitch 角度闭环到机械轴。若设计目标是“下位机负责 Pitch 角度闭环，上位机只给弹道补偿后的角度”，当前 Pitch MPC 是额外、且没有实测 Pitch 初态的上层轨迹整形。
- **存在反馈职责缺口。** Planner 接收 `current_pitch`，但 MPC 模式既不用它初始化 Pitch MPC，也不用它做开火安全门（`planner.cpp:178-195,580-615`）。
- **存在符号接口风险。** 接收时 `pitch_rad = -pitch_deg`（`io/gimbal/gimbal.cpp:302-326`），发送时却对 `plan.pitch` 不取负（`:130-161`）。除非下位机特意规定“反馈 Pitch 与目标 Pitch 的符号相反”，否则该接口不对称。仓库没有下位机解析/控制代码，必须联调确认。

### 4.7 恢复“非 MPC Pitch 输出”的最小改动范围（本次未修改）

行为层面的最小范围是：

1. 在 `Planner::plan_impl()` 的 Pitch 输出组装处（`tasks/auto_aim/planner/planner.cpp:246-255`）始终令 `plan.pitch = plan.target_pitch` 或等价的 `traj(2, HALF_HORIZON)`，不再以 Pitch MPC 结果覆盖。
2. 在开火判定处（`:257-273`）取消 `pitch_ok` 作为优化器条件，但必须以真实 Pitch 对准误差或下位机“已到位”反馈替代，不能简单删除安全条件。
3. 清理层面再移除构造函数中的 `setup_pitch_solver()`（`:110-111`）、`pitch_solver_` 成员与 `setup_pitch_solver()`（`planner.hpp:110-138`，`planner.cpp:657-681`）。这不是最小行为修改所必需，但可避免无用求解和误导日志。
4. `Gimbal::send()` 本来就只发送一个 Pitch 角度，因此若下位机协议仍接收绝对 Pitch 目标，串口 payload 不必因取消 Pitch MPC 而改变。

在做上述改动前，必须先确认下位机 Pitch 目标符号、绝对/相对语义和到位反馈。否则只是把“Pitch MPC 角度”换成“弹道参考角”，不能证明机械控制正确或开火安全。

---

## 5. Yaw MPC 当前真实实现

### 5.1 状态、控制、矩阵与时域

- 状态：`x=[yaw_relative, yaw_vel]`，角度单位 rad、速度 rad/s（`planner.hpp:15-19`，`planner.cpp:181-185`）。Yaw 角相对 `yaw0` 做了 `limit_rad`，发送时再加回 `yaw0`（`planner.cpp:232,236-243,743-746`）。
- 控制：`u=[yaw_acc]`，单位 rad/s²；但它是 Planner 内部优化控制量，最终只作为协议中的 `yaw_acc` 前馈字段发送，不等同于下位机电机电流或力矩。
- 离散模型：

  ```text
  A = [[1, 0.01],
       [0, 1   ]]

  B = [[0   ],
       [0.01]]

  f = [0, 0]
  ```

  源码见 `tasks/auto_aim/planner/planner.cpp:637-645`。它是前向 Euler 形式，没有常加速度离散模型常见的 `0.5*dt^2` 位置项。
- `standard9.yaml` 权重：`Q_yaw=[9e6,0]`、`R_yaw=[1]`（`configs/standard9.yaml:107-109`）。即极强惩罚角度误差、不直接惩罚速度误差、控制加速度代价为 1。
- 加速度约束：`u ∈ [-40,40] rad/s²`（`configs/standard9.yaml:107`，`planner.cpp:647-651`）。状态上下界是近似无穷 `±1e17`。
- 采样周期 `DT=0.01 s`，100 个 knot points，参考跨度约 1 s；输出取 `HALF_HORIZON=50` 的中点（`planner.hpp:15-19`，`planner.cpp:232-243`）。

### 5.2 初始状态、参考与输出

- 当前源码明确以 `traj.col(0)` 作为 `x0`，不使用 `gs.yaw/gs.yaw_vel`（`planner.cpp:178-187`）。五参数重载虽然把反馈封装为 `gimbal_feedback`（`:298-324`），MPC 分支只把它留给最终安全门。
- 参考轨迹来自 Target EKF 在各时刻预测出的选中装甲板，通过 `atan2 + yaw_offset` 和中心差分形成 yaw/yaw_vel（`:683-718,729-752`）。
- 成功时输出第 50 列 `work->x` 的角度/速度和 `work->u` 的加速度；失败时输出同列参考角/速度、加速度 0（`:232-244`）。
- 这不是把 TinyMPC 的第一个控制量 `u(0)` 发给下位机，而是发中点 `u(50)`。因此应把该实现理解为“预测射击轨迹的中点状态与前馈规划”，不能称为基于实测状态的闭环 MPC 控制器。

### 5.3 未收敛降级与开火

- Yaw 未收敛时控制继续，参考轨迹角/速度照常发送，yaw_acc 清零（`planner.cpp:239-244`）。
- 该切换没有插值、保持上一有效解或 bumpless transfer，故从 MPC 解切到参考/从参考恢复到 MPC 时，角度与速度理论上都可能不连续；源码没有给出连续性上界。
- 当前开火必须同时满足 Yaw/Pitch 都收敛、两轴规划误差小于 `fire_thresh`，且最终实测 Yaw 安全门通过（`:257-273,580-615`）。Yaw MPC 未收敛必然禁止本周期开火。

---

## 6. MPC `status=1 iter=30` 问题分析

### 6.1 `status=1` 的准确含义

`Planner` 日志中的 `status` 是 `tiny_solve()` 的返回值，不是 `TinyWorkspace::status`（`planner.cpp:185-207`）。TinyMPC 的真实流程是：

- 每次求解把 `solution->solved=0`、`work->status=11 /* TINY_UNSOLVED */`、`work->iter=0`（`tasks/auto_aim/planner/tinympc/admm.cpp:274-280`）。
- 每轮计算后检查四个无穷范数残差是否都小于默认 `1e-3`（`admm.cpp:253-270`；阈值定义于 `tiny_api_constants.hpp:5-8`）。
- 满足时把内部 `work->status=1 /* TINY_SOLVED */`、`solution->solved=1`，但函数返回 **0**（`admm.cpp:363-375`）。
- 循环跑满仍不满足时把 `solution->solved=0` 并返回 **1**（`:382-388`）。

所以日志 `status=1 iter=30` 的严格含义是“达到当前最大迭代次数但没有达到停止阈值”。它不能单独证明残差爆炸、NaN、不可行或数学意义上的发散。建议把该现象称为“30 次内未收敛/迭代上限退出”。

### 6.2 为什么是 30 次

TinyMPC 默认上限是 1000（`tiny_api_constants.hpp:7`），但 Yaw setup 被源码显式覆盖为 30，并注释这是实时性与收敛性的折中（`planner.cpp:653-654`）；Pitch setup 也显式设为 30（`:680`）。因此 `iter=30` 正好是人为上限，不是求解器自主判定的“发散迭代数”。

### 6.3 可能原因与数值尺度

从源码可以确认以下风险，但仅凭源码不能把其中任一项断言为唯一根因：

1. `Q_yaw` 第一维 `9e6`、第二维 0，`R=1`，权重跨度至少 9,000,000:1；TinyMPC setup 以 `rho=1.0` 构造缓存（`planner.cpp:643-645`），内部又把 rho 加到 Q/R 对角（`tiny_api.cpp:107-108`）。这会形成明显的尺度不均衡和强角度跟踪/弱速度约束倾向，**可能**恶化条件数并让输入频繁贴加速度边界。
2. `B=[0,0.01]^T`，位置只能通过速度间接改变；同时角度误差权重极大、加速度限制为 40。这种模型/权重组合可能造成大量饱和投影，使 ADMM 在 30 次内难以把 primal/dual residual 都压到 `1e-3`。
3. Solver 每次只重置状态标志和迭代计数，没有清空 `v/z/g/y` 等 ADMM 工作量；它用上次 `vnew/znew` 作为本次 residual 的历史并继续 warm start（`admm.cpp:274-292`）。目标参考每帧变化或装甲板切换时可能暂时超时，随后在相近参考上借助 warm start 恢复，这与“diverged/recovered 交替”现象相容。
4. 当前 MPC 初态是虚拟参考的第一点而非实际云台状态（`planner.cpp:178-195`）。这降低了它作为真实反馈控制器的意义，也使日志只能描述“优化器跟踪虚拟参考的收敛”，不能描述机械云台稳定性。
5. `Q` 速度项为零并不一定让问题无解，因为 ADMM rho 和动态/控制代价仍提供正则，但它削弱了对速度参考的直接跟踪；是否合理必须通过归一化、残差曲线和真实机构标定判断。

### 6.4 日志是否证明真正发散、是否会造成输出不连续

- 不能证明真正发散。要证明数值发散至少应检查日志中的 primal/dual residual 是否持续增长、是否非有限，以及变量/缓存条件；当前源码只在收敛状态翻转时打一行（`planner.cpp:200-217`）。
- `Yaw/Pitch MPC recovered` 仅表示下一次调用在 30 次内达到阈值，不表示求解器从数学发散状态恢复。
- 未收敛周期不会直接发送未收敛的 `work->x/u`，而是发送参考轨迹降级量（`planner.cpp:227-255`），这是正确的隔离。
- 但降级和恢复均无连续切换机制，可能导致输出突变；尤其 yaw_acc 会在失败时直接变成 0，恢复时又切回 `work->u(0,50)`。
- 离线测试 `planner_test_offline` 调用不带反馈的 `planner.plan(target,22)`（`tests/planner_test_offline.cpp:34-43`）。此时 `apply_fire_safety()` 因没有 `gimbal_feedback` 把实测误差设为最大值并禁止最终开火（`planner.cpp:592-615`），所以离线日志只能用于 Planner 求解/轨迹分析，不能验证整车开火闭环。

---

## 7. 上下位机通信链路

### 7.1 `standard_mpc` 的 `Gimbal::send()`

调用链为 `standard_mpc plan thread → Gimbal::send(control,fire,yaw,yaw_vel,yaw_acc,pitch) → serial::Serial::write(frame)`（`src/standard_mpc.cpp:74-87`，`io/gimbal/gimbal.cpp:106-185`）。

发送帧：

| 顺序 | 字段 | C++ 输入类型 | 线上类型/单位 | 来源 |
|---|---|---|---|---|
| header | `0xFF, destination=0x02, id=0x20, len=17` | `uint8_t` | byte | `gimbal.hpp:138-145`，`gimbal.cpp:151-155` |
| payload[0] | `control_mode` | bool 组合 | `uint8_t`：0不控制、1控制不开火、2控制并请求开火 | `gimbal.cpp:127-128,157` |
| payload[1..4] | yaw | `float` rad | little-endian `int32_t`, degree×1000 | `gimbal.cpp:130-138,158` |
| payload[5..8] | yaw_vel | `float` rad/s | `int32_t`, (degree/s)×1000 | `:136,159` |
| payload[9..12] | yaw_acc | `float` rad/s² | `int32_t`, (degree/s²)×1000 | `:137,160` |
| payload[13..16] | pitch | `float` rad | `int32_t`, degree×1000 | `:138,161` |
| trailer | sum check, add check | `uint8_t` | 2 bytes | `:163-167` |

明确不发送：`target_yaw`、`target_pitch`、`pitch_vel`、`pitch_acc`、`current_yaw/current_pitch`、MPC status、弹速、装甲 ID。

上位机传入的 yaw/pitch 是绝对世界坐标计划角：当前入口使用五参数重载，未减去当前云台角（`planner.cpp:298-324`）。协议帧本身没有“绝对/相对/增量”标志；下位机如何解释该 int32，只能由下位机代码确认。不能仅凭变量名断言下位机闭环策略。

开火请求由上位机 `Planner` 最终决定并编码成 `control_mode=2`（`planner.cpp:257-273,580-615`，`gimbal.cpp:127-128`）。但下位机是否还做裁判系统、热量、弹仓、拨弹轮或机械安全互锁，仓库没有代码，必须下位机确认。因此“最终物理开火由谁决定”的准确表述是：上位机决定请求位；下位机决定是否执行的完整条件未知。

### 7.2 下位机反馈

声明的反馈 payload 为 25 byte：`mode + yaw + pitch + reserved[8] + yaw_vel + yaw_acc`（`io/gimbal/gimbal.hpp:144-149`）。解析后：

- yaw、yaw_vel、yaw_acc 从 degree×1000 转成 rad 系；Pitch 额外取负（`gimbal.cpp:298-326`）。
- `pitch_vel` 被固定写成 0，因为协议没有该字段（`:327`）。
- `bullet_speed` 和 `bullet_count` 只在构造函数初始化为 25.0 和 0（`:37-38`），`process_packet()` 没有任何更新代码（`:290-344`）。因此 `standard_mpc` 的弹道解算实际一直使用 25 m/s，调试入口的 `fired` 也无法由此反馈变 true。
- `is_gimbal_alive()` 只看最后成功处理数据的时间是否在 100 ms 内（`:380-386`）。

### 7.3 `standard` 的 CBoard 协议

`io::Command` 只有 `control/shoot/yaw/pitch` 等字段（`io/command.hpp:6-13`）。`CBoard::send()` 发送 payload 长度 25：固定 `ctrl_mode=1`、yaw、pitch、以 roll 位置的 1000/0 表示开火建议，再发四个 1000 常数（`io/cboard.cpp:202-230`）。它不发送 yaw_vel/yaw_acc，也不发送 Pitch 速度/加速度。

`CBoard` 接收 yaw/pitch 并把 Pitch 取负后生成四元数（`cboard.cpp:155-180`）。它没有维护公开的 yaw/pitch/yaw_vel 状态，只有姿态队列、模式和弹速原子量；而当前 `process_packet()` 也没有更新 mode 或 bullet_speed 的分支，因此这些值保持构造初值的风险同样存在（`cboard.cpp:22-27,155-181`）。

### 7.4 通信接口与 MPC 输出是否匹配

- Yaw 维度上，接口确实携带 Planner 的 angle/velocity/acceleration 三元组，形式上与 Yaw MPC 输出匹配。
- Pitch 维度上，接口只携带 angle，无法消费 Planner 的 Pitch velocity/acceleration；因此不支持完整的双轴 MPC 前馈输出。
- 接口不携带求解状态，失败降级必须完全由上位机在发送前完成，当前源码确实如此。
- 接口不声明绝对/相对语义，不带坐标系/时间戳，且 Pitch 收发符号不对称；必须把这些写入双方协议并由下位机实现确认。
- 接收状态机虽然累计了 add checksum，却只比较 sum checksum，未比较收到的 add checksum（`gimbal.cpp:259-270`；CBoard 同类问题见 `cboard.cpp:133-142`）。

---

## 8. 面向 EnginerrUp ROS2 重装机器人的复用评估

候选架构应先按“Yaw 轨迹三元组；Pitch 弹道补偿后的目标角；下位机 Pitch 角度闭环”设计接口草案，但在机械零位、符号、限位和电控协议确认前不能定版。

| 模块 | 当前功能与依赖 | 是否建议复用 | 必要修改 | 主要风险 |
|---|---|---|---|---|
| YOLO | OpenVINO + OpenCV；按 YAML 选择 v5/v8/v11，输出四角点/类别/颜色（`yolo.cpp:11-42`，`yolov5.cpp:13-55,123-213`） | 建议复用算法与模型适配层 | 封装 ROS2 component；明确图像编码、ROI 坐标、模型版本、推理线程和时间戳 | OpenVINO/设备耦合；debug GUI；YOLOv5 ROI/角点细节需回归 |
| Solver | IPPE solvePnP + 标定外参 + 世界坐标变换（`solver.cpp:27-88`） | 强烈建议复用 | 改为显式 frame_id/tf2 或严格的 Eigen 坐标接口；重做重装相机—云台外参 | 坐标系、Pitch 符号、机械变形；旧标定绝不能直接搬用 |
| Tracker/Target | EKF 估计车体中心、速度、旋转角速度、半径/高度，含状态机（`tracker.cpp:31-95`，`target.cpp:88-153`） | 建议复用并专项测试 | ROS2 时间源；异常时间跳变；参数化优先级和发散阈值 | 目标切换、装甲数量假设、负 dt/回溯预测、重装振动导致量测噪声变化 |
| Aimer | 选板、延迟预测、迭代弹道、静态 offset（`aimer.cpp:32-208`） | 选择性复用 | 抽出“选板 + 命中点 + 弹道”纯函数；不要保留与旧 CBoard 绑定的返回类型 | 与 Planner 功能重叠；标准入口未接 Shooter；偏置/符号是旧车标定 |
| Planner | 生成未来参考、MPC/Quintic、开火门（`planner.cpp:118-615`） | 不建议原样整体复用 | 拆成命中点预测、Yaw 轨迹规划、Pitch 目标、开火安全四层；输入输出显式时间戳/坐标系/有效性 | 当前 MPC 开环初态、中点输出、Pitch 门控缺失、模块职责混杂 |
| Yaw MPC | `[yaw,yaw_vel]`、`yaw_acc`、约束轨迹（`planner.cpp:630-655`） | 可作为原型复用，不可直接上车 | 用真实云台反馈作为状态；明确发送第一步还是期望轨迹点；归一化/重调 Q/R/rho/迭代上限；加入连续降级 | 9e6 权重尺度、30 次超时、参考跳变、下位机是否接收三元组 |
| Pitch MPC | `[pitch,pitch_vel]`、`pitch_acc`，但协议只发角度（`planner.cpp:657-681,246-255`） | 重装当前方案不建议复用 | 禁用/移除；保留弹道 Pitch 目标，由下位机做角度闭环；若未来恢复，需新增反馈速度和完整协议 | 当前无实测初态、速度/加速度不下发、开火不核对实测 Pitch、控制职责冲突 |
| 弹道解算 | 无空气阻力重力模型，输出 pitch/fly_time（`trajectory.cpp:7-30`） | 建议作为基线复用 | 统一弹速来源和有效期；按重装射击系统标定阻力/枪口偏置；加入可解性和范围检查 | 当前 Gimbal 弹速固定 25；远距离/不同弹丸阻力误差；offset 大且车体专属 |
| 开火判断 | 旧 Shooter 检查真实 yaw/pitch；Planner 检查求解状态、计划误差、真实 yaw（`shooter.cpp:19-47`，`planner.cpp:580-615`） | 只复用思想，不复用现状 | 重写为单一安全仲裁器：目标新鲜度、通信 alive、实际 yaw/pitch 误差、角速度、MPC状态、裁判限制、手动使能 | 两套逻辑分叉；Planner 忽略 `auto_fire` 和实际 Pitch；下位机二次安全未知 |
| 相机驱动 | HikRobot/MindVision 后台采集与队列（`camera.cpp:11-38`，`hikrobot.cpp:11-52,109-188`） | 可复用底层采集经验 | ROS2 lifecycle/composable node；发布硬件时间戳、CameraInfo；停止/重连状态机加固 | 当前时间戳是取帧后的 steady_clock；USB reset、handle 生命周期和阻塞 read 风险 |
| 串口通信 | CBoard 旧协议与 Gimbal BCP 两套实现（`cboard.cpp:183-243`，`gimbal.cpp:106-186`） | 仅当重装下位机协议完全一致时复用字段定义 | 建立单一版本化协议；声明绝对/相对、符号、单位、时间戳、序号、CRC；线程安全发送和明确 ACK | 两套协议冲突、Pitch 符号、add checksum 未校验、并发 send、下位机语义未知 |
| ROS2 通信 | 当前只发布字符串 `auto_aim_target_pos`、订阅导航目标/敌人状态；主自瞄入口未使用（`io/ros2/publish2nav.cpp:13-45`，`subscribe2nav.cpp:9-105`） | 不建议直接作为融合骨架 | 为检测、Target、AimSetpoint、GimbalState、FireRequest 定义强类型消息；QoS、时间同步、tf2、诊断、生命周期重写 | 字符串消息无单位/坐标系；`rclcpp::init(0,nullptr)` 和多线程封装不利于集成；条件编译隐藏依赖（`io/CMakeLists.txt:83-119`） |

推荐的重装数据边界：

```text
Image(timestamp, CameraInfo)
  → Detection(armor corners/class)
  → Solver(world-frame armor pose)
  → Tracker(Target state + covariance + timestamp)
  → Aim reference
       ├─ Yaw: angle + velocity + acceleration + valid_until
       └─ Pitch: ballistic absolute angle + valid_until
  → Safety arbiter(actual yaw/pitch + freshness + enable + solver health)
  → versioned lower-controller command
```

Yaw MPC 只能在重装下位机明确能消费 angle/velocity/acceleration 且反馈的 yaw/yaw_vel 时复用。Pitch 先采用“上位机给弹道补偿后的绝对目标角、下位机角度闭环”更符合现有通信能力，但这是候选设计，必须由机械/电控联合确认。

---

## 9. 建议保留、放弃或重写的模块

### 9.1 建议保留并移植验证

- Armor 数据模型、YOLO 后处理与模型适配框架，但去掉入口/GUI耦合。
- Solver 的 PnP 与坐标变换数学实现，但全部外参重新标定，并用 ROS2 frame/timestamp 明确表达。
- Tracker/Target EKF 的核心模型和目标状态机，配合重装数据重新标噪声与阈值。
- `tools::Trajectory` 作为可运行基线，以及 Aimer/Planner 中的命中点选取思路。
- Yaw angle/velocity/acceleration 参考生成思路和 TinyMPC 封装接口，前提是改成真实反馈初态并完成数值/实时性标定。

### 9.2 建议放弃原样复用或重写

- 不复用当前 Pitch MPC 作为重装默认方案。
- 不复用 `standard.cpp` 的固定 `ctrl_mode=1`、无模式门控发送逻辑。
- 不复用两套并存的 CBoard/Gimbal 语义；重装只保留一套版本化协议。
- 不复用当前分裂的 Shooter/Planner 开火逻辑；重写一个可审计的安全仲裁器。
- 不把 `io/ros2` 当前字符串发布器和自建 spin 线程当作 EnginerrUp 集成骨架。
- 不直接照搬 `standard9.yaml` 的 Q/R、offset、弹速和标定矩阵。

---

## 10. 需要立即关注的安全风险

按优先级排序：

1. **实际 Pitch 未进入开火安全门。** `apply_fire_safety()` 只检查实测 Yaw（`planner.cpp:580-615`）。Pitch MPC 收敛并不代表机械 Pitch 已到位。
2. **`standard_mpc` 的弹速实际固定为 25 m/s。** 构造初始化后接收解析从不更新 bullet_speed（`gimbal.cpp:37-38,290-344`），直接影响飞行时间、Pitch 弹道补偿和预测位置。
3. **Pitch 收发符号不对称且下位机语义缺失。** 反馈 Pitch 取负，命令 Pitch 不取负（`gimbal.cpp:302-326` 对比 `:130-161`）。上车前必须做限位内低速方向测试并核对下位机代码。
4. **`standard.cpp` 忽略 control，且所有模式持续发送。** `CBoard::send()` 固定 mode=1（`cboard.cpp:213-219`），入口也不按 mode 门控（`standard.cpp:57-79`）。目标丢失时可能发送零角目标，而不是明确停控。
5. **`standard_mpc` 不遵守 `auto_fire` 配置。** `auto_fire` 只由旧 Shooter 读取（`shooter.cpp:10-23`），Planner 不读取；因此不能把 YAML 的 `auto_fire:false` 当作该入口的禁火保证。
6. **接收协议未校验 add checksum。** Gimbal/CBoard 都只比较 sum check（`gimbal.cpp:259-270`，`cboard.cpp:133-142`）。损坏帧可能在单校验碰撞时被接收。
7. **可能并发发送。** `standard_mpc` 的规划线程和主线程打符/停控分支都可调用同一个 `gimbal.send()`（`standard_mpc.cpp:70-93,146-169`）；`Gimbal::send()` 内的静态限流时间和串口写没有发送互斥锁（`gimbal.cpp:106-185`）。模式切换边界存在数据竞争/帧交错风险。

在上述问题确认前，不建议允许自动实弹。至少应由下位机保留独立硬件/裁判安全互锁。

---

## 11. 需要与电控确认的问题

1. ID `0x20`、destination `0x02` 的命令与反馈完整字节定义、协议版本和两种 checksum 的要求是什么？
2. Yaw/Pitch 命令是绝对机械角、绝对世界角、相对当前角还是角度增量？角度零点在哪里？
3. 命令 Pitch 正方向与反馈 Pitch 正方向是否故意相反？为什么上位机只在接收端取负？
4. Yaw 的 angle/velocity/acceleration 在下位机中如何组合：位置环目标、速度/加速度前馈，还是只使用其中部分？
5. Pitch 下位机是否只做角度闭环？是否需要/支持 Pitch velocity/acceleration？
6. `control_mode=2` 是立即开火、开火建议、单发沿触发还是持续电平？下位机还有哪些热量/裁判/摩擦轮/拨弹安全条件？
7. 是否能反馈实时弹速、Pitch 速度、命令执行状态、到位标志、弹丸计数和故障码？它们在反馈 payload 的哪些偏移？
8. 通信超时后下位机是否自动停控/禁火？超时时间是多少？旧命令会保持多久？
9. 机械 Yaw/Pitch 限位、最大速度/加速度/jerk 和安全测试角域是多少？
10. 重装是否继续使用同一 BCP，还是由 ROS2/新 MCU 协议替换？若替换，谁负责坐标转换和时间同步？

凡上述问题，当前上位机仓库均不足以证明答案，必须查阅下位机源码和实机协议。

---

## 12. 后续融合建议

1. 先冻结一份上下位机接口说明，明确坐标系、正方向、绝对/相对、单位、时间戳、有效期和失效动作；不要先搬串口代码再猜语义。
2. 在 ROS2 中先移植 `YOLO → Solver → Tracker → 弹道参考`，通过 rosbag/离线回放验证，不接执行机构。
3. Pitch 先只输出 `target_pitch` 同类的弹道补偿绝对角，并由下位机角度闭环；同时把实际 Pitch 误差纳入上位机或下位机开火安全门。
4. Yaw MPC 单独建立闭环：以实测 yaw/yaw_vel 为 `x0`，定义究竟发送下一控制周期 setpoint 还是带时间戳轨迹，不再直接沿用第 50 列中点输出。
5. 对 Q/R 做单位归一化和扫描，记录每次求解的四个 residual、迭代数、约束饱和率和输出切换；不要以 `diverged/recovered` 文本代替数值诊断。
6. 建立统一 Safety Arbiter，集中处理目标时效、通信 alive、实测双轴误差、求解状态、模式、人工使能与下位机 ACK；旧 Shooter 和 Planner 的开火条件不应继续并存。
7. 最后才接串口/实机，依次做禁火方向测试、软限位测试、静态目标、低速动态目标、空弹高速目标、最后实弹。

最终建议：重装优先复用感知、位姿、跟踪、命中点预测和 Yaw 轨迹规划思想；Pitch MPC 暂不复用，保留弹道补偿后的 Pitch 绝对目标角。该建议与当前协议只发送 Pitch 角度的事实一致，但仍须以重装机械结构和下位机协议确认作为上线前置条件。
