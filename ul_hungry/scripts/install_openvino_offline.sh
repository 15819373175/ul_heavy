#!/usr/bin/env bash
# 离线安装 OpenVINO 2024.4.0（third_party/openvino/*.deb，与已验证环境同版本）
# 用法：bash scripts/install_openvino_offline.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEB_DIR="$ROOT/third_party/openvino"

if [ -f /usr/lib/cmake/openvino2024.4.0/OpenVINOConfig.cmake ]; then
  echo "[openvino] 已安装：$(dpkg-query -W -f='${Version}' libopenvino-2024.4.0 2>/dev/null || echo unknown)"
  exit 0
fi

shopt -s nullglob
debs=("$DEB_DIR"/*.deb)
shopt -u nullglob
if [ ${#debs[@]} -eq 0 ]; then
  echo "[openvino][ERROR] $DEB_DIR 下没有 .deb，请先在有网机器上执行：bash scripts/fetch_openvino_debs.sh" >&2
  exit 1
fi

echo "[openvino] 安装 ${#debs[@]} 个 deb ..."
# dpkg -i 一次装全，缺失依赖再让 apt 补齐
sudo dpkg -i "${debs[@]}" || sudo apt-get -f install -y

if [ -f /usr/lib/cmake/openvino2024.4.0/OpenVINOConfig.cmake ]; then
  echo "[openvino] OK"
else
  echo "[openvino][WARN] 未在 /usr/lib/cmake/openvino2024.4.0 找到 CMake 配置；" >&2
  echo "  如装到了别的路径，编译时请传 -DOpenVINO_DIR=<实际路径>" >&2
  ls -d /usr/lib/cmake/openvino* 2>/dev/null || true
fi
