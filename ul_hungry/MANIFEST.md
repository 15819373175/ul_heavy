# MANIFEST · ul_vision_board_20261129

## 1. 概览

| 项 | 值 |
|---|---|
| 包名 | `ul_vision_board_20261129.tar.gz` |
| 构建时间 | 2026-11-29 |
| 解包体积 | **317 MB**（997 常规文件 + 6 符号链接 + 74 目录 = 1077 条目） |
| 目标 | Ubuntu 22.04 **x86_64** 板载机，**重装系统后**可直接编译运行视觉上位机 |
| 与上一版关系 | 取代 `ul_all_src_20261128`（源码扩展名过滤快照，缺非源码资产）与 `ul_vision_portable_20261128`（补了库但未含 MVS 运行时/OpenVINO/udev） |
| SHA256 | 见 `dist/SHA256SUMS.txt` |

## 2. 内容与体积

| 路径 | 体积 | 文件数 | 说明 |
|---|---:|---:|---|
| `hero_vision/` | 224 MB | 886 | 视觉完整工程；含 `assets/`(模型+demo 序列)、`io/`(hik/mindvision/usbcamera)、`neo/`(5 个 Intel OpenCL deb) |
| `third_party/mvs/` | 49 MB | 42 | `/opt/MVS/include` + `/opt/MVS/lib/64`(含 `libMvUsb3vTL.so` 等运行时库) + `lib/CLProtocol` |
| `third_party/openvino/` | 45 MB | 17 | OpenVINO **2024.4.0.16579** 官方 deb（CPU/GPU/NPU 插件 + 各前端 + dev） |
| `ros2_deps/src/` | 352 KB | 37 | `ul_bcp_msgs`、`ul_bcp_bridge` |
| `system/` | 112 KB | 4 | `udev/80-drivers-SDK-*.rules`、`versions.txt`、`dpkg-selections.txt` |
| `scripts/` | 40 KB | 9 | 安装/自检/构建脚本 |
| `patches/` | 8 KB | 1 | `0001-cmake-allow-bundled-mvs-sdk.patch`（无完整 MVS 时的兜底） |
| 文档 | — | 2 | `README_板载机部署.md`、本文件 |

已剔除：`build_ul/`、`sp_vision_25-main/`、`logs/`、`*.log`、`__pycache__`、`ros2_deps/{build,install,log}`。

## 3. 版本基线（`system/versions.txt`）

```
Ubuntu 22.04.5 LTS / g++ 11.4.0 / cmake 4.2.2(源机) / OpenCV 4.5.4
Eigen 3.4.0 / fmt 8.1.1 / spdlog 1.9.2 / yaml-cpp 0.7.0 / ceres 2.0.0(可选)
OpenVINO 2024.4.0.16579 / ros-humble-ros-base 0.10.0 (jammy 20260915)
```

> 目标机用 apt 默认 cmake（3.22）也可编译；`libceres-dev` 缺失只影响 `auto_buff`。

## 4. 候选版 vs 生产版（`hero_vision/` 内容）

本包 `hero_vision/` 是**候选版**，与生产基线仅 4 个文件不同（无新增/删除）：

| 文件 | 差异 |
|---|---|
| `tasks/auto_aim/planner/planner.hpp` | 新增 `enum class ReferenceMode { PerPoint, CenterLocked }` + `set_reference_mode()` / `reference_mode()` |
| `tasks/auto_aim/planner/planner.cpp` | `plan_impl` 内新增 CenterLocked 分支（选定窗心装甲后整窗复用同一块） |
| `tests/ul_offline_link_test.cpp` | `--switch-exp` / `--video-out` / `--diag-dir` 诊断与 A/B 对比 |
| `scripts/run_ul_offline_link_test.sh` | 透传新参数 |

生产入口（`src/standard_mpc.cpp`、`standard`、debug 入口）**不调用** `set_reference_mode`，默认 `PerPoint` 即原基线行为 → 对现网零影响。

## 5. 实测验证（2026-11-29，本机）

在包内容的一份完整拷贝上执行（等价于解包后直接构建）：

| # | 检查 | 结果 |
|---|---|---|
| 1 | `bash scripts/build_all.sh` | **rc=0**；colcon `ul_bcp_msgs` 3.18 s + `ul_bcp_bridge` 10.3 s；cmake configure 1.6 s；`standard_mpc_ul` 3.3 MB |
| 2 | `CMakeCache.txt` | `MVS_CAMERA_LIB=<pkg>/third_party/mvs/lib/64/libMvCameraControl.so`，`MVS_INCLUDE_DIR=<pkg>/third_party/mvs/include`，`OpenVINO_DIR=/usr/lib/cmake/openvino2024.4.0`，`ul_bcp_msgs_DIR=<pkg>/ros2_deps/install/...` |
| 3 | `./build_ul/standard_mpc_ul -h` | rc=0，用法正常输出 |
| 4 | `RUNPATH` | 首位为 `<pkg>/third_party/mvs/lib/64` → 目标机**不装** MVS 也能找到主库 |
| 5 | 干净环境（`env -u LD_LIBRARY_PATH`）`ldd` | `libMvCameraControl.so → <pkg>/third_party/mvs/lib/64/…`；`libusb-1.0.so.0 → <pkg>/…/lib/64/…`；`libopenvino.so.2440` 正常解析 |
| 6 | `source scripts/env.sh` 后 `ldd` | 仍指向 `third_party/mvs/lib/64`（**已验证不会**被 `io/hikrobot` 的 4.7 主库抢先） |
| 7 | 运行时 dlopen 链探针（`MV_CC_EnumDevices`） | 用包内 SDK：`rc=0x0`；**只用 `io/hikrobot` 主库：`rc=0x8000000c`（失败）** → 证明 `third_party/mvs` 是运行必需 |
| 8 | `third_party/openvino/*.deb` | 17/17 `dpkg-deb -I` 可解析；版本统一 `2024.4.0.16579` |
| 9 | `bash scripts/verify_env.sh` | 依赖/模型/udev/SDK 逐项 OK（ROS2 未装时会明确提示） |

## 6. 与 `ul_all_src_20261128` 的差异（补齐清单）

| 上版缺失 | 本包位置 |
|---|---|
| 海康运行时兄弟库（`libMvUsb3vTL` / `libMediaProcess` / `libMvCamLVision` / `libMvProducerVIR` / `libMvSDKVersion` / `libusb-1.0`） | `third_party/mvs/lib/64/` |
| 海康 SDK 头文件 | `third_party/mvs/include/` |
| OpenVINO 2024.4.0 安装介质 | `third_party/openvino/` + `scripts/install_openvino_offline.sh` |
| 相机 udev 规则（`idVendor 2bdf`、`ttyvirserial`） | `system/udev/` + `scripts/install_udev_rules.sh` |
| 检测模型 / 测试序列 | `hero_vision/assets/`（含 `demo/`） |
| ROS2 桥源码 | `ros2_deps/src/` |
| ROS2 安装（在线/离线） | `scripts/install_ros2_humble.sh` |
| 编译期 CMake 补丁 | `patches/0001-…`（仅兜底用） |
| 环境基线 | `system/versions.txt`、`system/dpkg-selections.txt` |

## 7. 已知限制

1. **架构**：仅 x86_64。ARM 板需换 OpenVINO arm64 包与 MVS arm64 库（`io/*/lib/arm64` 已有，`third_party/mvs` 只有 64）。
2. **ROS2 离线 deb 未内置**（约 300 MB）：需先在有网同版本机器执行 `scripts/fetch_ros2_offline.sh`。
3. **`assets/demo/demo.avi`** 60 MB 属测试数据，生产可删（`README` §7）。
4. **开火链路**仍需 `ul_bridge_client.yaml: launcher_installed=true` + 桥 `auto_fire_enabled:=true` + H723 固件实现 `0x22/0x23/0x24`（当前未实现）。
5. 未包含 H723 固件、STM32 HAL、链接脚本、URDF —— 不属于视觉上位机。
