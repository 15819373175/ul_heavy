#!/usr/bin/env bash
# 统一运行环境：海康 SDK 运行时库 + OpenVINO + ROS2
# 用法：source scripts/env.sh
#
# 解决的核心问题：包内 io/hikrobot/lib/amd64/libMvCameraControl.so 会在运行时
# dlopen 加载 libMvUsb3vTL.so / libMediaProcess.so / libMvCamLVision.so 等兄弟库，
# 这些库不在 io/ 里，必须指向 third_party/mvs/lib/64，否则相机打不开。

_pkg_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# 优先使用包内完整 SDK（主库 + TL 运行时库同版本，避免 4.7/4.8 混用）
if [ -d "$_pkg_root/third_party/mvs/lib/64" ]; then
  export MVCAM_SDK_PATH="$_pkg_root/third_party/mvs"
  export MVCAM_COMMON_RUNENV="$_pkg_root/third_party/mvs/lib"
  export MVCAM_SOFTWARE_LIBENV="$_pkg_root/third_party/mvs/lib"
  export MVCAM_GENICAM_CLPROTOCOL="$_pkg_root/third_party/mvs/lib/CLProtocol"
  export LD_LIBRARY_PATH="$_pkg_root/third_party/mvs/lib/64:${LD_LIBRARY_PATH:-}"
elif [ -d /opt/MVS/lib/64 ]; then
  # 目标机自己装了官方 MVS
  export MVCAM_SDK_PATH=/opt/MVS
  export MVCAM_COMMON_RUNENV=/opt/MVS/lib
  export MVCAM_SOFTWARE_LIBENV=/opt/MVS/lib
  export MVCAM_GENICAM_CLPROTOCOL=/opt/MVS/lib/CLProtocol
  export LD_LIBRARY_PATH="/opt/MVS/lib/64:${LD_LIBRARY_PATH:-}"
else
  # 兜底：只有工程内主库（没有 TL 运行时库，相机大概率枚举不到）
  export LD_LIBRARY_PATH="$_pkg_root/hero_vision/io/hikrobot/lib/amd64:${LD_LIBRARY_PATH:-}"
  echo "[env][WARN] 未找到 third_party/mvs 或 /opt/MVS，相机运行时库缺失" >&2
fi

export LD_LIBRARY_PATH="$_pkg_root/hero_vision/io/mindvision/lib/amd64:${LD_LIBRARY_PATH:-}"


if [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  set +u; source /opt/ros/humble/setup.bash; set -u
fi
if [ -f "$_pkg_root/ros2_deps/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  set +u; source "$_pkg_root/ros2_deps/install/setup.bash"; set -u
fi

echo "[env] PKG_ROOT=$_pkg_root"
echo "[env] MVCAM_SDK_PATH=${MVCAM_SDK_PATH:-<未设置>}"
echo "[env] ROS_DISTRO=${ROS_DISTRO:-<未加载>}"
