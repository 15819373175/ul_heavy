#!/usr/bin/env bash
# 安装相机 udev 规则（海康 USB3 设备节点权限 / 虚拟串口）
# 用法：bash scripts/install_udev_rules.sh
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

sudo install -m 644 "$ROOT"/system/udev/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG plugdev "${SUDO_USER:-$USER}"

echo "[udev] 已安装："
ls -l /etc/udev/rules.d/80-drivers-SDK-*.rules
echo "[udev] 注意：组权限变更需重新登录（或 reboot）后生效；"
echo "       如需提高 USB 传输稳定性，可再执行（官方 MVS 脚本）："
echo "       sudo /opt/MVS/bin/set_usbfs_memory_size.sh   # 仅当装了官方 MVS 时存在"
