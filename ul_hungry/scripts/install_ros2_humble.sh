#!/usr/bin/env bash
# 安装 ROS2 Humble（在线 / 离线两种模式）
#   bash scripts/install_ros2_humble.sh            # 在线（走 packages.ros.org）
#   bash scripts/install_ros2_humble.sh --offline  # 用 third_party/ros2_debs/*.deb
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

PKGS="ros-humble-ros-base ros-humble-diagnostic-msgs ros-humble-geometry-msgs
ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-tf2-ros ros-humble-launch-ros
ros-humble-rosidl-default-generators ros-humble-ament-cmake python3-colcon-common-extensions"

if [ -f /opt/ros/humble/setup.bash ]; then
  echo "[ros2] 已安装 ROS2 Humble，跳过"
  exit 0
fi

if [ "${1:-}" = "--offline" ]; then
  DEB_DIR="$ROOT/third_party/ros2_debs"
  shopt -s nullglob
  debs=("$DEB_DIR"/*.deb)
  shopt -u nullglob
  if [ ${#debs[@]} -eq 0 ]; then
    echo "[ros2][ERROR] $DEB_DIR 为空。请在有网机器上执行：bash scripts/fetch_ros2_offline.sh" >&2
    exit 1
  fi
  echo "[ros2] 离线安装 ${#debs[@]} 个 deb ..."
  sudo dpkg -i "${debs[@]}" || sudo apt-get -f install -y
else
  echo "[ros2] 配置官方 apt 源"
  sudo apt install -y curl gnupg lsb-release software-properties-common
  sudo add-apt-repository -y universe
  sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
  sudo apt update
  # shellcheck disable=SC2086
  sudo apt install -y $PKGS
fi

if [ -f /opt/ros/humble/setup.bash ]; then
  echo "[ros2] OK：/opt/ros/humble"
else
  echo "[ros2][ERROR] 安装后仍未找到 /opt/ros/humble/setup.bash" >&2
  exit 1
fi
