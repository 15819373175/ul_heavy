#!/usr/bin/env bash
# 板载机一键构建：ros2_deps（ul_bcp_msgs + ul_bcp_bridge） → standard_mpc_ul
# 用法：
#   bash scripts/build_all.sh                 # 全量
#   SKIP_COLCON=1 bash scripts/build_all.sh   # 只建视觉（ros2_deps 已建）
#   TARGET=standard_mpc bash scripts/build_all.sh   # 无 ROS2 的串口版
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VISION="$ROOT/hero_vision"
DEPS="$ROOT/ros2_deps"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
BUILD_DIR="${BUILD_DIR:-$VISION/build_ul}"
TARGET="${TARGET:-standard_mpc_ul}"
JOBS="${JOBS:-$(nproc)}"

log()  { printf '\033[1;34m[build]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[build][WARN]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[build][ERROR]\033[0m %s\n' "$*" >&2; exit 1; }

# ---------- 1. 选 MVS SDK：包内 > 系统 > 工程内(仅链接期可用) ----------
if [ -f "$ROOT/third_party/mvs/lib/64/libMvCameraControl.so" ]; then
  MVS_ROOT="$ROOT/third_party/mvs"
  log "MVS SDK: $MVS_ROOT（包内自带，含运行时 TL 库）"
elif [ -f /opt/MVS/lib/64/libMvCameraControl.so ]; then
  MVS_ROOT="/opt/MVS"
  log "MVS SDK: /opt/MVS（系统安装）"
else
  MVS_ROOT="$VISION/io/hikrobot"
  warn "未找到完整 MVS SDK，退回 $MVS_ROOT（仅链接期可用，"
  warn "运行期需要 libMvUsb3vTL.so 等兄弟库，否则相机打不开）"
  if ! grep -q '\${MVS_ROOT}/lib/amd64' "$VISION/CMakeLists.txt"; then
    log "应用补丁 patches/0001（允许 CMake 使用 io/hikrobot/lib/amd64）"
    ( cd "$ROOT" && patch -p1 --batch < "$ROOT/patches/0001-cmake-allow-bundled-mvs-sdk.patch" )
  fi
fi

# ---------- 2. OpenVINO 路径 ----------
OV_DIR=""
for d in /usr/lib/cmake/openvino2024.4.0 /usr/lib/cmake/openvino* /opt/intel/openvino*/runtime/cmake; do
  [ -f "$d/OpenVINOConfig.cmake" ] && OV_DIR="$d" && break
done
[ -n "$OV_DIR" ] || die "未找到 OpenVINO（先 bash scripts/install_openvino_offline.sh）"
log "OpenVINO_DIR = $OV_DIR"

CERES_ARGS=()
[ -f /usr/lib/cmake/Ceres/CeresConfig.cmake ] && CERES_ARGS=(-DCeres_DIR=/usr/lib/cmake/Ceres)

# /usr/local 下可能存在与本机 OpenEXR 不匹配的 OpenCV（缺 libIlmImf-2_3.so.24），
# 优先使用 apt 安装的系统 OpenCV。
OPENCV_ARGS=()
for d in /usr/lib/x86_64-linux-gnu/cmake/opencv4 /usr/lib/cmake/opencv4; do
  if [ -f "$d/OpenCVConfig.cmake" ]; then
    OPENCV_ARGS=(-DOpenCV_DIR="$d")
    break
  fi
done

# ---------- 3. ROS2 依赖包 ----------
if [ "$TARGET" = "standard_mpc_ul" ] || [ "$TARGET" = "all" ]; then
  [ -f "$ROS_SETUP" ] || die "未找到 $ROS_SETUP（bash scripts/install_ros2_humble.sh）"
  if [ "${SKIP_COLCON:-0}" != "1" ]; then
    log "colcon build: ul_bcp_msgs + ul_bcp_bridge"
    ( cd "$ROOT" && set +u && source "$ROS_SETUP" && set -u && \
      colcon build --base-paths "$DEPS/src" --build-base "$DEPS/build" \
                   --install-base "$DEPS/install" --symlink-install )
  fi
  [ -f "$DEPS/install/setup.bash" ] || die "缺少 $DEPS/install/setup.bash"
fi

# ---------- 4. 配置 + 编译 ----------
log "cmake configure → $BUILD_DIR"
# shellcheck disable=SC1091
set +u
[ -f "$ROS_SETUP" ] && source "$ROS_SETUP"
[ -f "$DEPS/install/setup.bash" ] && source "$DEPS/install/setup.bash"
set -u
cmake -S "$VISION" -B "$BUILD_DIR" \
      -DCMAKE_BUILD_TYPE=Release \
      -DMVS_ROOT="$MVS_ROOT" \
      -DOpenVINO_DIR="$OV_DIR" \
      "${OPENCV_ARGS[@]+"${OPENCV_ARGS[@]}"}" \
      "${CERES_ARGS[@]+"${CERES_ARGS[@]}"}" 2>&1 | tail -25

if [ "$TARGET" = "standard_mpc_ul" ] && ! grep -q '^ul_bcp_msgs_DIR' "$BUILD_DIR/CMakeCache.txt"; then
  die "ul_bcp_msgs 未找到 → standard_mpc_ul 不会生成（检查 ros2_deps/install 与 source）"
fi

log "编译 $TARGET (-j$JOBS)"
cmake --build "$BUILD_DIR" -j "$JOBS" --target "$TARGET"

log "完成：$BUILD_DIR/$TARGET"
cat <<EOF

运行（先 source 环境，保证相机 SDK 运行时库与 ROS2 可见）：
  source $ROOT/scripts/env.sh
  ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py serial_port:=/dev/ttyACM0
  (cd $VISION && $BUILD_DIR/$TARGET configs/standard3.yaml)
EOF
