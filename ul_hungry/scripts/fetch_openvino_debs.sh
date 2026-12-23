#!/usr/bin/env bash
# 在有网的机器上抓取 OpenVINO 2024.4.0 的全部 deb 到 third_party/openvino/
# （版本与已验证环境严格一致：2024.4.0.16579）
# 用法：bash scripts/fetch_openvino_debs.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$ROOT/third_party/openvino"
mkdir -p "$OUT"
cd "$OUT"

if ! apt-cache policy libopenvino-2024.4.0 2>/dev/null | grep -q '2024.4.0'; then
  echo "[fetch][ERROR] 当前 apt 源没有 OpenVINO 2024.4.0，请先加 Intel 源：" >&2
  echo "  wget https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB" >&2
  echo "  sudo apt-key add GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB" >&2
  echo "  echo 'deb https://apt.repos.intel.com/openvino/2024 ubuntu22 main' | sudo tee /etc/apt/sources.list.d/intel-openvino-2024.list" >&2
  echo "  sudo apt update" >&2
  exit 1
fi

PKGS="libopenvino-2024.4.0 libopenvino-dev-2024.4.0 libopenvino-ir-frontend-2024.4.0
libopenvino-onnx-frontend-2024.4.0 libopenvino-pytorch-frontend-2024.4.0
libopenvino-tensorflow-frontend-2024.4.0 libopenvino-tensorflow-lite-frontend-2024.4.0
libopenvino-paddle-frontend-2024.4.0 libopenvino-intel-cpu-plugin-2024.4.0
libopenvino-intel-gpu-plugin-2024.4.0 libopenvino-intel-npu-plugin-2024.4.0
libopenvino-auto-plugin-2024.4.0 libopenvino-auto-batch-plugin-2024.4.0
libopenvino-hetero-plugin-2024.4.0 openvino-2024.4.0 openvino-libraries-2024.4.0
openvino-libraries-dev-2024.4.0"

for p in $PKGS; do
  echo "== $p"
  apt-get download "$p" || true
done
echo "[fetch] 完成：$(ls -1 "$OUT"/*.deb 2>/dev/null | wc -l) 个 deb，$(du -sh "$OUT" | cut -f1)"
