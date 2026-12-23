#!/usr/bin/env bash
# 在有网机器上抓取 ROS2 Humble 的离线 deb 到 third_party/ros2_debs/
# 只抓 ros-humble-* / python3-colcon* / 少量 python3 工具链包；
# Ubuntu 基础库（libc6/openssl/...）假定目标机重装系统后自带。
# 用法：bash scripts/fetch_ros2_offline.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/third_party/ros2_debs"
mkdir -p "$OUT"
cd "$OUT"

PKGS="ros-humble-ros-base ros-humble-diagnostic-msgs ros-humble-geometry-msgs
ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-tf2-ros ros-humble-launch-ros
ros-humble-rosidl-default-generators ros-humble-ament-cmake python3-colcon-common-extensions"

echo "[fetch-ros2] 解析依赖闭包 ..."
# shellcheck disable=SC2086
names=$( {
  printf '%s\n' $PKGS
  apt-cache depends --recurse --no-recommends --no-suggests --no-conflicts \
      --no-breaks --no-replaces --no-enhances $PKGS 2>/dev/null \
    | grep -oP '(?<=(Depends|PreDepends): )\S+' || true
} | grep -E '^(ros-humble-|python3-colcon|python3-empy|python3-lark|python3-catkin-pkg|python3-numpy|python3-yaml)' \
  | sort -u )

n=$(printf '%s\n' "$names" | wc -l)
echo "[fetch-ros2] 需要下载 $n 个包"
for p in $names; do
  apt-get download "$p" || echo "[fetch-ros2][WARN] 跳过 $p"
done
echo "[fetch-ros2] 完成：$(ls -1 "$OUT"/*.deb 2>/dev/null | wc -l) 个 deb，$(du -sh "$OUT" | cut -f1)"
echo "[fetch-ros2] 拷到目标机后执行： bash scripts/install_ros2_humble.sh --offline"
