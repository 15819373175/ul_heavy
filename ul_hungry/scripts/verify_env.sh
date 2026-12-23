#!/usr/bin/env bash
# 编译前环境自检（不修改系统）
# 用法：bash scripts/verify_env.sh
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
fail=0
ok()   { printf '  \033[32m[ OK ]\033[0m %s\n' "$*"; }
bad()  { printf '  \033[31m[FAIL]\033[0m %s\n' "$*"; fail=$((fail+1)); }
warn() { printf '  \033[33m[WARN]\033[0m %s\n' "$*"; }

echo "== 编译器 / 构建工具"
for c in g++ cmake pkg-config; do
  command -v "$c" >/dev/null && ok "$c $($c --version 2>/dev/null | head -1)" || bad "缺少 $c"
done

echo "== 第三方库（pkg-config）"
for p in opencv4 eigen3 yaml-cpp fmt spdlog; do
  v=$(pkg-config --modversion "$p" 2>/dev/null) && ok "$p $v" || bad "缺少 $p（apt: lib$(echo $p|tr 'A-Z' 'a-z')-dev）"
done

echo "== OpenVINO"
if [ -f /usr/lib/cmake/openvino2024.4.0/OpenVINOConfig.cmake ]; then
  ok "OpenVINO 2024.4.0 @ /usr/lib/cmake/openvino2024.4.0"
else
  bad "未找到 OpenVINO 2024.4.0（bash scripts/install_openvino_offline.sh）"
fi

echo "== ROS2"
if [ -f /opt/ros/humble/setup.bash ]; then ok "ROS2 Humble"; else bad "未安装 ROS2 Humble（bash scripts/install_ros2_humble.sh）"; fi
if [ -f "$ROOT/ros2_deps/install/setup.bash" ]; then ok "ros2_deps 已构建"; else warn "ros2_deps 未构建（build_all.sh 会自动构建）"; fi

echo "== 相机 SDK"
if [ -f "$ROOT/third_party/mvs/lib/64/libMvUsb3vTL.so" ]; then
  ok "MVS 运行时库（third_party/mvs/lib/64，含 libMvUsb3vTL）"
elif [ -f /opt/MVS/lib/64/libMvUsb3vTL.so ]; then
  ok "系统 MVS（/opt/MVS/lib/64）"
else
  bad "缺少 MVS 运行时库：相机能编译但运行会 dlopen 失败"
fi
if [ -f "$ROOT/hero_vision/io/hikrobot/lib/amd64/libMvCameraControl.so" ]; then ok "海康主库 io/hikrobot/lib/amd64"; else bad "缺少 io/hikrobot/lib/amd64/libMvCameraControl.so"; fi
if [ -f "$ROOT/hero_vision/io/mindvision/lib/amd64/libMVSDK.so" ]; then ok "迈德威视 io/mindvision/lib/amd64"; fi

echo "== udev 规则（相机权限）"
if ls /etc/udev/rules.d/80-drivers-SDK-*.rules >/dev/null 2>&1; then ok "80-drivers-SDK-*.rules 已安装"; else warn "未安装 udev 规则（bash scripts/install_udev_rules.sh）"; fi

echo "== 模型资产"
miss=0
for m in yolo11.xml yolo11.bin yolo11_buff_int8.xml yolo11_buff_int8.bin yolov5.xml yolov8.xml; do
  [ -f "$ROOT/hero_vision/assets/$m" ] || { bad "缺少 assets/$m"; miss=1; }
done
[ $miss -eq 0 ] && ok "assets 模型齐全"

echo
if [ $fail -eq 0 ]; then echo "自检通过：可以 bash scripts/build_all.sh"; else echo "有 $fail 项 FAIL，请先修复"; exit 1; fi
