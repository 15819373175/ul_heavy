#!/usr/bin/env bash
# =============================================================================
# 固定相机装甲板识别测试（不接云台 / 不打开串口 / 不启动 ROS2 / 不发射）
#
# 画面：
#   绿色框 = 符合配置 enemy_color 的装甲板
#   黄色框 = 识别到但颜色不是 enemy_color 的装甲板
#   框上文字 = 置信度 颜色 名称 大小类型
#   HUD      = 总数 / 敌方颜色数量 / FPS / YOLO 推理耗时
#
# 用法：
#   bash scripts/armor_detect_test.sh
#   CONFIG=configs/standard3.yaml bash scripts/armor_detect_test.sh
#   bash scripts/armor_detect_test.sh --record=/tmp/armor_detect.avi
#   bash scripts/armor_detect_test.sh --config=configs/standard3.yaml
#
# 按键：Q/ESC 退出；S 保存当前带框截图到 --save-dir（默认 imgs/）
# PlotJuggler：Streaming -> UDP Server，端口 9870
# =============================================================================
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
VISION="$ROOT/hero_vision"
BINARY="$VISION/build_ul/armor_detect_test"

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

if [[ ! -x "$BINARY" ]]; then
  echo "[armor_detect_test] 缺少可执行文件: $BINARY" >&2
  echo "[armor_detect_test] 先编译: (cd $ROOT && SKIP_COLCON=1 TARGET=armor_detect_test bash scripts/build_all.sh)" >&2
  exit 1
fi

# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh" >/dev/null

# 默认把运行日志同步保存到 /tmp/armor_detect_test.log，方便事后查看
LOG="${ARMOR_DETECT_LOG:-/tmp/armor_detect_test.log}"
echo "[armor_detect_test] 日志: $LOG"

cd "$VISION"
set +e
"$BINARY" "$CONFIG" "$@" 2>&1 | tee -a "$LOG"
status=${PIPESTATUS[0]}
exit "$status"

