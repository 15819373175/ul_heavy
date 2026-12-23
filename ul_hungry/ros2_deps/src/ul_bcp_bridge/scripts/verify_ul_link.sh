#!/bin/bash
# UL 通信层一键闭环验证（无需硬件）。
#
# 用法（先 source 好环境）：
#   source /opt/ros/humble/setup.bash
#   source ~/ros_ws/sp_heavy_ul/engineer_up/install/setup.bash
#   ./verify_ul_link.sh
#
# 支持故障注入（透传给 virtual_h723.py）：
#   ./verify_ul_link.sh --corrupt-rate 0.05
#   ./verify_ul_link.sh --drop-rate 0.1
#   ./verify_ul_link.sh --silence-every 5 --silence-duration 1
#
# 退出码：0 = 闭环全部通过；非 0 = 有失败项或环境缺失。

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
LINK=/tmp/ul_h723_verify
LOG_DIR=/tmp/ul_verify_logs
VH_LOG=$LOG_DIR/virtual_h723.log
BR_LOG=$LOG_DIR/bridge.log

VH_PID=""
BR_PID=""

cleanup() {
    [[ -n "$BR_PID" ]] && kill "$BR_PID" 2>/dev/null
    [[ -n "$VH_PID" ]] && kill "$VH_PID" 2>/dev/null
    pkill -f 'ul_bcp_bridge_node.*ul_h723_verify' 2>/dev/null
    rm -f "$LINK"
}
trap cleanup EXIT INT TERM

# ---- 环境检查 ----
if ! command -v ros2 >/dev/null 2>&1; then
    echo "[ERROR] ros2 未找到，请先 source /opt/ros/humble/setup.bash" >&2
    exit 2
fi
if ! ros2 pkg prefix ul_bcp_bridge >/dev/null 2>&1; then
    echo "[ERROR] ul_bcp_bridge 不在 AMENT_PREFIX_PATH 中" >&2
    echo "        请先 source engineer_up/install/setup.bash" >&2
    exit 2
fi

mkdir -p "$LOG_DIR"
rm -f "$LINK" "$VH_LOG" "$BR_LOG"

# ---- 1. 虚拟下位机（纯 stdlib，不需要 ROS 环境） ----
python3 "$SCRIPT_DIR/virtual_h723.py" --symlink "$LINK" \
    --feedback-rate 100 --gimbal-mode 1 "$@" > "$VH_LOG" 2>&1 &
VH_PID=$!
sleep 2
if [[ ! -e "$LINK" ]]; then
    echo "[ERROR] 虚拟下位机未能建立 $LINK，日志：" >&2
    tail -5 "$VH_LOG" >&2
    exit 3
fi
echo "[1/3] 虚拟 H723 就绪: $(readlink -f "$LINK")"

# ---- 2. bridge 节点 ----
ros2 launch ul_bcp_bridge ul_virtual_bridge.launch.py \
    serial_port:="$LINK" > "$BR_LOG" 2>&1 &
BR_PID=$!
sleep 6
if ! pgrep -f 'ul_bcp_bridge_node' >/dev/null 2>&1; then
    echo "[ERROR] bridge 节点未启动，日志：" >&2
    tail -10 "$BR_LOG" >&2
    exit 4
fi
echo "[2/3] bridge 已独占串口 $LINK"

# ---- 3. 闭环验证 ----
echo "[3/3] 执行闭环验证（约 7 秒）"
python3 "$SCRIPT_DIR/verify_ul_link.py"
RESULT=$?

# ---- 附加信息：安全门是否误伤 ----
count_matches() {
    local n
    n=$(grep -c "$1" "$2" 2>/dev/null)
    echo "${n:-0}"
}

echo
echo "安全门统计（应为 0，非 0 说明有命令被拒绝）："
printf '  stale/missing 拒绝: %s\n' "$(count_matches 'Rejected missing/stale' "$BR_LOG")"
printf '  不安全命令拒绝   : %s\n' "$(count_matches 'Rejected unsafe gimbal command' "$BR_LOG")"
printf '  开火请求降级     : %s\n' "$(count_matches 'downgraded to aim-only' "$BR_LOG")"
echo "日志: $VH_LOG / $BR_LOG"

exit $RESULT
