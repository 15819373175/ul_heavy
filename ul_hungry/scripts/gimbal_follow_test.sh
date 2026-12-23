#!/usr/bin/env bash
# =============================================================================
# 云台跟随测试启动脚本（云台/摩擦轮启停由电控决定，视觉只发 0x22 数据）
#
# 功能：
#   * 自动启动 ul_bcp_bridge（若尚未运行），由桥独占 /dev/ttyACM0；
#   * 启动 gimbal_follow_test_ul：绑定相机检测 + 0x22 mode=1 云台跟随；
#   * 相机窗口：绿色框=所有检测到的装甲板，红色框=当前跟踪/瞄准的装甲板；
#   * PlotJuggler：UDP Server 监听 127.0.0.1:9870（JSON 流）。
#
# 用法：
#   bash scripts/gimbal_follow_test.sh                      # 默认 vision 模式
#   bash scripts/gimbal_follow_test.sh --mode=sweep
#   bash scripts/gimbal_follow_test.sh --mode=manual
#   bash scripts/gimbal_follow_test.sh --mode=vision
#   CONFIG=configs/standard3.yaml bash scripts/gimbal_follow_test.sh
#
# 环境变量：
#   CONFIG         视觉 yaml（默认 configs/mvs.yaml，不存在则 configs/standard3.yaml）
#   UL_CONFIG      bridge 客户端 yaml（默认 configs/ul_bridge_client.yaml）
#   SERIAL_PORT    硬件串口（默认 /dev/ttyACM0）
#   SKIP_BRIDGE=1  不自动拉起 bridge（已有 bridge 或虚拟桥时使用）
#   RECORD         视频保存路径（默认 hero_vision/records/gimbal_follow_时间戳.avi；
#                  设为 0/none/off 关闭录制；命令行传 --record=... 时以命令行为准）
#   RECORD_FPS     视频帧率（默认 30）
#
# 安全：本脚本永远只发 0x22 mode=1（不请求开火），不会触发发射。
# =============================================================================
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VISION="$ROOT/hero_vision"
BINARY="$VISION/build_ul/gimbal_follow_test_ul"

CONFIG="${CONFIG:-configs/mvs.yaml}"
if [[ "$CONFIG" != /* ]]; then
  if [[ -f "$VISION/$CONFIG" ]]; then
    CONFIG="$VISION/$CONFIG"
  else
    CONFIG="$VISION/configs/standard3.yaml"
  fi
elif [[ ! -f "$CONFIG" ]]; then
  CONFIG="$VISION/configs/standard3.yaml"
fi
UL_CONFIG="${UL_CONFIG:-configs/ul_bridge_client.yaml}"
SERIAL_PORT="${SERIAL_PORT:-/dev/ttyACM0}"
RECORD_FPS="${RECORD_FPS:-30}"
if [[ -z "${RECORD+x}" ]]; then
  RECORD="$VISION/records/gimbal_follow_$(date +%Y%m%d_%H%M%S).avi"
fi

if [[ ! -x "$BINARY" ]]; then
  echo "[gimbal_follow_test] 缺少可执行文件: $BINARY" >&2
  echo "[gimbal_follow_test] 先编译: (cd $ROOT && SKIP_COLCON=1 TARGET=gimbal_follow_test_ul bash scripts/build_all.sh)" >&2
  exit 1
fi

# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh" >/dev/null

BRIDGE_PID=""
cleanup() {
  if [[ -n "$BRIDGE_PID" ]] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
    kill -INT "$BRIDGE_PID" 2>/dev/null || true
    sleep 0.3
    kill -TERM "$BRIDGE_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if [[ "${SKIP_BRIDGE:-0}" != "1" ]] && ! pgrep -f '[u]l_bcp_bridge_node' >/dev/null 2>&1; then
  if [[ ! -e "$SERIAL_PORT" ]]; then
    echo "[gimbal_follow_test] 串口不存在: $SERIAL_PORT" >&2
    echo "[gimbal_follow_test] 可设置 SERIAL_PORT=/dev/ttyACM0 或 SKIP_BRIDGE=1" >&2
    exit 2
  fi
  echo "[gimbal_follow_test] 启动 ul_bcp_bridge: $SERIAL_PORT"
  ros2 launch ul_bcp_bridge ul_hardware_bridge.launch.py \
    serial_port:="$SERIAL_PORT" > /tmp/ul_bcp_bridge_gimbal_follow.log 2>&1 &
  BRIDGE_PID=$!
  sleep 1.5
fi

echo "[gimbal_follow_test] config=$CONFIG  ul_config=$UL_CONFIG"
echo "[gimbal_follow_test] PlotJuggler: Streaming -> UDP Server, port 9870 (bind 127.0.0.1)"
echo "[gimbal_follow_test] 相机窗口按键: M=切换模式, WASD=manual 微调, Q/ESC=退出"
echo "[gimbal_follow_test] 云台/摩擦轮启停由电控决定；视觉只发 0x22 mode=1，不请求开火"

# 默认录制带 HUD 的相机画面，方便事后回看；RECORD=0 可关闭，命令行 --record 可覆盖路径。
record_arg_given=0
record_fps_arg_given=0
for arg in "$@"; do
  if [[ "$arg" == "--record" || "$arg" == --record=* || "$arg" == "-r" ]]; then
    record_arg_given=1
  fi
  if [[ "$arg" == "--record-fps" || "$arg" == --record-fps=* ]]; then
    record_fps_arg_given=1
  fi
done
if [[ "$record_arg_given" == "0" && "$RECORD" != "0" && \
      "$RECORD" != "none" && "$RECORD" != "off" ]]; then
  mkdir -p "$(dirname "$RECORD")"
  echo "[gimbal_follow_test] 录制视频: $RECORD (fps=$RECORD_FPS, RECORD=0 可关闭)"
  set -- "$@" --record="$RECORD"
  if [[ "$record_fps_arg_given" == "0" ]]; then
    set -- "$@" --record-fps="$RECORD_FPS"
  fi
fi

cd "$VISION"
"$BINARY" "$CONFIG" --ul-config="$UL_CONFIG" "$@"
