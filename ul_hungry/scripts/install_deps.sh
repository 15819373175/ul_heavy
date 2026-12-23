#!/usr/bin/env bash
# 板载机（重装 Ubuntu 22.04 后）基础依赖 + OpenVINO 离线安装 + udev 规则
# 用法：bash scripts/install_deps.sh
#
# 前置：需要 sudo；OpenVINO deb 已在 third_party/openvino/（同版本 2024.4.0）
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "== [1/4] apt 基础依赖"
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config python3 python3-pip \
  libopencv-dev libeigen3-dev \
  libfmt-dev libspdlog-dev \
  libyaml-cpp-dev libusb-1.0-0-dev
# 可选（只有 auto_buff 打符用）
sudo apt install -y libceres-dev || echo "[WARN] libceres-dev 安装失败，auto_buff 将不构建"

echo "== [2/4] OpenVINO 2024.4.0（离线 deb）"
bash "$ROOT/scripts/install_openvino_offline.sh"

echo "== [3/4] 相机 udev 规则"
bash "$ROOT/scripts/install_udev_rules.sh"

echo "== [4/4] 环境自检"
bash "$ROOT/scripts/verify_env.sh" || true

cat <<'EOF'

下一步（二选一）：
  A. 板载机可联网： bash scripts/install_ros2_humble.sh
  B. 板载机不联网： 在有网机器上 bash scripts/fetch_ros2_offline.sh
                    拷包后在本机 bash scripts/install_ros2_humble.sh --offline
然后： bash scripts/build_all.sh
EOF
