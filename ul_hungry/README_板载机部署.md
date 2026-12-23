# UL 视觉上位机 · 板载机重装部署包

> 用途：板载电脑**重装系统后**，把这个包拷过去，按顺序执行 4 步就能编译出 `standard_mpc_ul` 并跑起来。
> 与上一版 `ul_all_src_20261128.tar.gz` 的根本区别：那版是**按源码扩展名过滤**的快照，缺库/模型/udev 等非源码文件；本包把**编译期 + 运行期全部依赖**装进包里。

## 0. 与上一版相比补齐了什么

| 项目 | `ul_all_src`（源码快照） | **本包** |
|---|---|---|
| `hero_vision/` 源码 | ✓ | ✓（886 文件，224 MB） |
| `assets/` 检测模型（yolo11 / buff / onnx） | ✓ | ✓ |
| `assets/demo/` 离线测试序列 | ✗ | ✓（60 MB，`ul_offline_link_test` 默认输入） |
| `io/hikrobot` `io/mindvision` 头文件 + 主库 | 部分 | ✓ |
| **海康运行时兄弟库**（`libMvUsb3vTL.so`、`libMediaProcess.so` …） | ✗ → **相机能编译、插上打不开** | ✓ `third_party/mvs/lib/64` |
| 海康 SDK 头文件（独立于工程内副本） | ✗ | ✓ `third_party/mvs/include` |
| **OpenVINO 2024.4.0 离线 deb**（17 个） | ✗ | ✓ `third_party/openvino/` |
| **相机 udev 规则**（`2bdf` 厂商 / 虚拟串口） | ✗ | ✓ `system/udev/` + 安装脚本 |
| ROS2 桥源码 `ul_bcp_msgs` / `ul_bcp_bridge` | ✗ | ✓ `ros2_deps/src/` |
| ROS2 安装（在线/离线）脚本 | ✗ | ✓ `scripts/install_ros2_humble.sh`（`--offline`） |
| 环境自检 | ✗ | ✓ `scripts/verify_env.sh` |
| 版本基线快照 | ✗ | ✓ `system/versions.txt`、`system/dpkg-selections.txt` |
| Intel OpenCL 驱动 deb（GPU 推理可选） | ✗ | ✓ `hero_vision/neo/` |
| H723 固件 / ST HAL / 链接脚本 | ✗ | ✗（不属于上位机视觉） |

## 1. 包内容

```
ul_vision_board_20261129/
├── README_板载机部署.md          ← 本文件
├── MANIFEST.md                   ← 清单 / 校验 / 实测记录
├── hero_vision/                  ← 视觉完整工程（886 文件，224 MB）
│   ├── src/ tasks/ io/ tools/ tests/     源码（含 MPC + tinyMPC + 火控）
│   ├── assets/                            模型（+ demo/ 离线序列）
│   ├── io/hikrobot|mindvision|usbcamera/  相机 SDK 头文件与主库
│   ├── neo/                               5 个 Intel OpenCL deb（可选）
│   ├── configs/ calibration/ patterns/ imgs/ docs/
│   ├── CMakeLists.txt  build_ul.sh  autostart*.sh
│   └── （已剔除 build_ul/、sp_vision_25-main/、logs/）
├── ros2_deps/src/{ul_bcp_msgs,ul_bcp_bridge}
├── third_party/
│   ├── mvs/{include,lib/64,lib/CLProtocol}   ← 运行时必需（49 MB）
│   └── openvino/*.deb                       ← 2024.4.0.16579（17 个）
├── system/{udev/,versions.txt,dpkg-selections.txt}
├── patches/0001-cmake-allow-bundled-mvs-sdk.patch
└── scripts/
    ├── env.sh                     运行环境（source 一次即可）
    ├── install_deps.sh            apt + OpenVINO + udev + 自检
    ├── install_openvino_offline.sh
    ├── fetch_openvino_debs.sh     在有网机器上补 OpenVINO deb
    ├── install_ros2_humble.sh     在线 / --offline
    ├── fetch_ros2_offline.sh      在有网机器上抓 ROS2 deb
    ├── install_udev_rules.sh
    ├── verify_env.sh              编译前自检
    └── build_all.sh               一键 colcon + cmake 构建
```

## 2. 重装系统后的执行顺序

> 前提：Ubuntu 22.04 x86_64（与已验证环境一致）。ARM 板（Jetson）需换 arm64 的 OpenVINO/MVS 库，本包只带 amd64。

```bash
tar -xzf ul_vision_board_20261129.tar.gz
cd ul_vision_board_20261129

# ① 基础依赖 + OpenVINO 离线 + 相机 udev + 自检
bash scripts/install_deps.sh

# ② ROS2 Humble（二选一）
bash scripts/install_ros2_humble.sh              # 板载机能上网
bash scripts/install_ros2_humble.sh --offline    # 用包内 third_party/ros2_debs

# ③ 编译（colcon 建桥 + cmake 建 standard_mpc_ul）
bash scripts/build_all.sh

# ④ 运行
source scripts/env.sh
ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py serial_port:=/dev/ttyACM0
(cd hero_vision && ./build_ul/standard_mpc_ul configs/standard3.yaml)
```

要点：
- `install_deps.sh` 会**把 OpenVINO 装到 `/usr/lib/cmake/openvino2024.4.0`**，与 `build_ul.sh` 里写死的路径一致；装到别处时 `build_all.sh` 会自动探测并传 `-DOpenVINO_DIR`。
- `build_all.sh` 自动选择 MVS：`third_party/mvs`（包内）→ `/opt/MVS`（系统）→ `io/hikrobot`（最后手段，会打补丁并告警运行时缺库）。
- 全部离线：先在**能上网的同版本机器**上跑 `bash scripts/fetch_ros2_offline.sh`（约 300 MB deb），连同包一起拷过去。

---

## 3. 为什么必须带 `third_party/mvs`

工程内 `io/hikrobot/lib/amd64/libMvCameraControl.so` 只有主库，**运行时靠 dlopen 动态加载兄弟库**：

```bash
strings io/hikrobot/lib/amd64/libMvCameraControl.so | grep -E '^libMv'
# libMediaProcess.so  libMvCamLVision.so  libMvUsb3vTL.so
# libMvProducerVIR.so libMvSDKVersion.so
```

缺 `libMvUsb3vTL.so` 的典型现象：程序能启动、`MV_CC_EnumDevices` 返回空 → “相机打开失败/无设备”。
所以包里放了完整的 `/opt/MVS/lib/64`（48 MB，含 USB3 传输层、图像处理、GigE/PCIe 支持），
并由 `scripts/env.sh` 设置：

```bash
MVCAM_SDK_PATH=/…/third_party/mvs
MVCAM_COMMON_RUNENV=/…/third_party/mvs/lib
MVCAM_GENICAM_CLPROTOCOL=/…/third_party/mvs/lib/CLProtocol
LD_LIBRARY_PATH=/…/third_party/mvs/lib/64:…
```

**任何启动视觉的终端都必须先 `source scripts/env.sh`**，否则相机不可用。
（不想用包内 SDK 时，可安装官方 MVS 到 `/opt/MVS`，`env.sh` 会自动优先用包内、其次系统。）

## 4. 运行与开机自启

```bash
# 终端 1：协议桥（唯一串口所有者）
source scripts/env.sh
ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py serial_port:=/dev/ttyACM0

# 终端 2：视觉
source scripts/env.sh
cd hero_vision && ./build_ul/standard_mpc_ul configs/standard3.yaml
```

`hero_vision/autostart_sp_vision.sh` 是旧工程的（指向 `~/sp_vision_25-main`），要开机自启请改成：

```bash
#!/bin/bash
source /path/to/ul_vision_board_20261129/scripts/env.sh
cd /path/to/ul_vision_board_20261129/hero_vision
exec ./build_ul/standard_mpc_ul configs/standard3.yaml
```

## 5. 换机必改的 5 处

| # | 位置 | 改什么 |
|---|---|---|
| 1 | `hero_vision/configs/camera.yaml` | `camera_name`（hikrobot/mindvision/usbcamera）、`exposure_ms`、`gain`、`vid_pid` |
| 2 | `/dev/ttyACM0` | udev 固定名或 `serial_port:=` 参数 |
| 3 | `hero_vision/configs/calibration.yaml` | 相机内参 / 手眼矩阵（换相机必重标定） |
| 4 | `hero_vision/configs/ul_bridge_client.yaml` | `launcher_installed`（默认 false=不开火）、弹速、容差 |
| 5 | `ROS_DOMAIN_ID` | 桥与视觉需一致；多机同网时避免串台 |

## 6. 故障排查

| 现象 | 原因 / 处理 |
|---|---|
| `libMvUsb3vTL.so: cannot open shared object file` | 没 `source scripts/env.sh`；或 `third_party/mvs/lib/64` 缺失 |
| 相机枚举不到（`lsusb` 有 `2bdf:0001`） | udev 规则未装/未重新登录：`bash scripts/install_udev_rules.sh` 后 relogin |
| `OpenVINO not found — auto_aim will NOT build` | `bash scripts/install_openvino_offline.sh`；或显式 `-DOpenVINO_DIR=…` |
| `CeresConfig.cmake … Eigen 版本不匹配` | 用 `-DCeres_DIR=/usr/lib/cmake/Ceres`（`build_all.sh` 已处理） |
| `ul_bcp_msgs not found` | 先 `colcon build` 并 `source ros2_deps/install/setup.bash`（`build_all.sh` 已处理） |
| `fmt::v8 undefined reference` | 缺 `libfmt-dev` / `libspdlog-dev` |
| 视觉常年 IDLE、桥无反馈 | H723 固件尚未实现 `0x22/0x23/0x24`；先用 `ul_virtual_bridge.launch.py` + `virtual_h723.py` 对拍 |
| 运行后 yaw 抖动/选板跳变 | 参考生成是候选版（`CenterLocked`）；基线版见 §7 |

## 7. 可选裁剪（减小体积）

| 删除项 | 省 | 影响 |
|---|---:|---|
| `hero_vision/assets/demo/` | 60 MB | 只影响 `ul_offline_link_test` 默认输入 |
| `hero_vision/neo/` | 84 MB | 只影响 Intel GPU 推理（CPU 推理不需要） |
| `third_party/openvino/*npu* *paddle* *tensorflow*` | ~20 MB | 只支持 ONNX/IR 时不需要 |
| `io/*/lib/arm64`、`third_party/mvs` 的 GigE/PCIe 库 | ~15 MB | 只影响 ARM 板与 GigE 相机 |
| `third_party/openvino` 全部 | — | 目标机已有同版本 OpenVINO 时 |

> 本包 `hero_vision/` 是**候选版**（`planner.hpp` 中 `CenterLocked` 3 处）；生产基线版替换 4 个文件即可，见 `MANIFEST.md` §4。

## 8. 校验

```bash
sha256sum -c SHA256SUMS.txt
bash scripts/verify_env.sh
```

