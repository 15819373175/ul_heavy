#!/bin/bash
# =============================================================================
# UL 自瞄完整链路离线集成测试 —— 一键编排脚本
#
# 自动完成：
#   1. 启动 virtual_h723.py（PTY 虚拟下位机，带周期性计数器输出）
#   2. 启动 ul_bcp_bridge（唯一串口持有者，0x22/0x23 编解码）
#   3. 运行 ul_offline_link_test（真实 YOLO/Tracker/MPC → GimbalBridgeClient）
#   4. 回收本次启动的全部子进程
#   5. 汇总算法 / MPC / ROS2 / BCP / 安全门统计并给出 PASS/FAIL
#
# 用法：
#   ./run_ul_offline_link_test.sh                       # 跑完整 demo 视频
#   ./run_ul_offline_link_test.sh --max-frames 150      # 只跑前 150 帧（快速回归）
#   ./run_ul_offline_link_test.sh --input ../assets/demo/demo --playback-rate 1.0
#   ./run_ul_offline_link_test.sh --corrupt-rate 0.02   # 故障注入（透传 virtual_h723）
#
# 环境：
#   UL_WS       UL bridge 工作空间（默认 ../engineer_up）
#   TEST_BIN    测试可执行文件（默认 <hero_vision>/build_ul/ul_offline_link_test）
#   LOG_DIR     日志目录（默认 /tmp/ul_offline_link_logs）
#
# 退出码：0 = 整体集成通过；1 = 有判定失败；2/3/4 = 环境或启动失败。
#
# 全程禁火：本脚本固定使用 configs/ul_bridge_client.yaml（allow_fire_requests=false），
# 且测试程序把 planner 的 fire 输出写死为不转发。
# =============================================================================

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
HV_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
UL_WS="${UL_WS:-$HV_DIR/../engineer_up}"
UL_SETUP="$UL_WS/install/setup.bash"
ROS_SETUP="/opt/ros/humble/setup.bash"
VH_SCRIPT="$UL_WS/src/rm_communication/ul_bcp_bridge/scripts/virtual_h723.py"
TEST_BIN="${TEST_BIN:-$HV_DIR/build_ul/ul_offline_link_test}"

LINK=/tmp/ul_h723_offline
LOG_DIR="${LOG_DIR:-/tmp/ul_offline_link_logs}"
VH_LOG="$LOG_DIR/virtual_h723.log"
BR_LOG="$LOG_DIR/bridge.log"
TEST_LOG="$LOG_DIR/ul_offline_link_test.log"
REPORT_JSON="$LOG_DIR/report.json"
FRAMES_CSV="$LOG_DIR/frames.csv"
STATS_INTERVAL=1.0

INPUT_PATH="$HV_DIR/assets/demo/demo"
VISION_CONFIG="$HV_DIR/configs/demo.yaml"
UL_CONFIG="$HV_DIR/configs/ul_bridge_client.yaml"

usage() {
    cat <<'EOF'
UL 自瞄完整链路离线集成测试

用法:
  ./run_ul_offline_link_test.sh [选项]

测试链:
  demo.avi → YOLO → Solver → Tracker → Planner(MPC) → GimbalBridgeClient
      → /ul/gimbal/command → ul_bcp_bridge → BCP 0x22 → 虚拟 H723
      → BCP 0x23 → 反馈回上位机                    （全程禁火）

测试参数:
  --input <前缀>        视频+姿态前缀（默认 assets/demo/demo）
  --config <yaml>       视觉配置（默认 configs/demo.yaml）
  --ul-config <yaml>    UL 桥接配置（默认 configs/ul_bridge_client.yaml）
  --max-frames <N>      只跑前 N 帧（快速回归）
  --playback-rate <R>   播放倍速（1.0 = 30 fps 实时）
  --start-index <N>     起始帧号
  --end-index <N>       结束帧号
  --no-csv              不写逐帧 CSV
  -h, --help            显示本帮助

Stage-1 诊断 / 分段回放（默认关闭，生产行为不变）:
  --mode <legacy|segmented>         legacy=原样实时回放；segmented=按 recorded_t
                                    分段 + 逻辑时间回放（虚拟下位机离线试验）
  --gap-threshold <s>               分段阈值（默认 0.2 s）
  --diag-dir <dir>                  诊断输出目录（CSV / 轨迹 / 快照），空=关闭
  --diag-windows <spec>             轨迹/快照窗口，如 35-65,75-100,218-228,531-560
  --diag-extra-frames <spec>        额外输出轨迹的断档边界帧（默认 153,513）
  --diag-trajectory <0|1>           输出 100 点参考轨迹与每步选板（默认 1）
  --diag-snapshot <0|1>             输出求解前快照（x0/Xref/warm start，默认 0）

负向对照（用于验证"测试本身会失败"，不是只会 PASS）:
  --no-bridge           不启动 ul_bcp_bridge  → 预期 通信/响应 FAIL
  --no-vh               不启动虚拟 H723       → 预期 0x22 到达 FAIL

透传给 virtual_h723.py 的故障注入:
  --drop-rate <0~1>     随机丢弃反馈帧
  --corrupt-rate <0~1>  随机破坏校验和（制造 chkerr）
  --silence-every <s>   每隔 s 秒静默一次
  --silence-duration <s> 静默时长（秒）
  --feedback-rate <hz>  0x23 上报频率（默认 100）
  --gimbal-mode <0~3>   0x23 上报的云台模式

环境变量:
  UL_WS      UL bridge 工作空间（默认 ../engineer_up）
  TEST_BIN   测试可执行文件（默认 build_ul/ul_offline_link_test）
  LOG_DIR    日志目录（默认 /tmp/ul_offline_link_logs）

退出码:
  0 全部判定通过    1 有判定失败    2 环境错误
  3 文件缺失        4 bridge 启动失败

产物（默认 $LOG_DIR = /tmp/ul_offline_link_logs）:
  report.json              结构化报告（JSON）
  frames.csv               逐帧记录（Excel / pandas 可直接打开）
  virtual_h723.log         下位机侧 0x22 计数
  bridge.log               bridge 日志
  ul_offline_link_test.log 算法侧逐帧日志

示例:
  ./run_ul_offline_link_test.sh                      # 完整 620 帧
  ./run_ul_offline_link_test.sh --max-frames=90      # 快速回归
  ./run_ul_offline_link_test.sh --no-bridge          # 负向：应 FAIL
  ./run_ul_offline_link_test.sh --corrupt-rate=0.05  # 故障注入
EOF
}

TEST_ARGS=()
VH_ARGS=()
SKIP_VH=0
SKIP_BRIDGE=0

while [[ $# -gt 0 ]]; do
    if [[ "$1" == --*=* ]]; then
        key="${1%%=*}"
        val="${1#*=}"
        merged=1
        shift
    else
        key="$1"
        if [[ $# -gt 1 && "$2" != --* ]]; then
            val="$2"
            shift 2
        else
            val=""
            shift
        fi
        merged=0
    fi

    case "$key" in
        -h|--help)        usage; exit 0 ;;
        --input)          INPUT_PATH="$val" ;;
        --config)         VISION_CONFIG="$val" ;;
        --ul-config)      UL_CONFIG="$val" ;;
        --max-frames|--playback-rate|--start-index|--end-index)
            TEST_ARGS+=("$key=$val") ;;
        --mode|--gap-threshold|--diag-dir|--diag-windows|--diag-extra-frames|--diag-trajectory|--diag-snapshot)
            TEST_ARGS+=("$key=$val") ;;
        --no-csv)         FRAMES_CSV="" ;;
        --no-vh)          SKIP_VH=1 ;;
        --no-bridge)      SKIP_BRIDGE=1 ;;
        --drop-rate|--corrupt-rate|--silence-every|--silence-duration|--feedback-rate|--gimbal-mode)
            VH_ARGS+=("$key=$val") ;;
        --allow-fire-permit)
            VH_ARGS+=("$key") ;;
        *)
            echo "[ERROR] 未知参数: $key" >&2
            echo "        --help 查看全部选项" >&2
            exit 2
            ;;
    esac
done

VH_PID=""
BR_PID=""
VH_PTY_TARGET=""

# -----------------------------------------------------------------------------
# 进程回收
#
# 只回收本次测试自己启动的进程，且按“进程组”回收：
#   - 绝不使用 pkill / pkill -f 全局匹配，避免误杀其它终端里正在运行的
#     ul_bcp_bridge_node，或误删别人正在使用的 PTY 链接。
#   - 虚拟 H723 与 ros2 launch 都用 setsid 启动，因此它们的 pgid == pid，
#     kill -TERM -$pid 只会影响本测试拉起的这一组进程及其子进程。
# -----------------------------------------------------------------------------
kill_group() {
    local pid="$1" name="$2"
    [[ -z "$pid" ]] && return 0
    kill -0 "$pid" 2>/dev/null || return 0
    kill -TERM -"$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null
    for _ in $(seq 1 20); do
        kill -0 "$pid" 2>/dev/null || { echo "        已停止 $name"; return 0; }
        sleep 0.1
    done
    kill -KILL -"$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null
    echo "        强制停止 $name"
}

cleanup() {
    kill_group "$BR_PID" "ul_bcp_bridge"
    kill_group "$VH_PID" "virtual_h723"
    BR_PID=""
    VH_PID=""
    # 只删除本测试自己创建、且仍指向同一 PTY 的符号链接。
    if [[ -L "$LINK" ]]; then
        local now_target
        now_target="$(readlink -f "$LINK" 2>/dev/null || true)"
        if [[ -z "$VH_PTY_TARGET" || "$now_target" == "$VH_PTY_TARGET" ]]; then
            rm -f "$LINK"
        fi
    fi
}
trap cleanup EXIT INT TERM

# ---- 环境检查 ----
if [[ ! -x "$TEST_BIN" ]]; then
    echo "[ERROR] 测试程序不存在: $TEST_BIN" >&2
    echo "        先构建：cd $HV_DIR && ./build_ul.sh ul_offline_link_test" >&2
    exit 3
fi
if [[ ! -f "$VH_SCRIPT" ]]; then
    echo "[ERROR] 未找到 virtual_h723.py: $VH_SCRIPT" >&2
    exit 3
fi
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "[ERROR] 未找到 ROS2: $ROS_SETUP" >&2
    exit 2
fi
[[ -f "$INPUT_PATH.avi" ]] || { echo "[ERROR] 缺少视频: $INPUT_PATH.avi" >&2; exit 3; }
[[ -f "$INPUT_PATH.txt" ]] || { echo "[ERROR] 缺少姿态: $INPUT_PATH.txt" >&2; exit 3; }
[[ -f "$VISION_CONFIG" ]] || { echo "[ERROR] 缺少视觉配置: $VISION_CONFIG" >&2; exit 3; }
[[ -f "$UL_CONFIG" ]]    || { echo "[ERROR] 缺少 UL 配置: $UL_CONFIG" >&2; exit 3; }

set +u
# shellcheck disable=SC1090
source "$ROS_SETUP" >/dev/null 2>&1
if [[ -f "$UL_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$UL_SETUP" >/dev/null 2>&1
else
    echo "[ERROR] 未找到 UL 工作空间: $UL_SETUP" >&2
    exit 2
fi
set -u

if ! ros2 pkg prefix ul_bcp_bridge >/dev/null 2>&1; then
    echo "[ERROR] ul_bcp_bridge 不在 AMENT_PREFIX_PATH 中" >&2
    exit 2
fi

mkdir -p "$LOG_DIR"
rm -f "$LINK" "$VH_LOG" "$BR_LOG" "$TEST_LOG" "$REPORT_JSON" "$FRAMES_CSV"

echo "=============================================================="
echo "UL 自瞄完整链路离线集成测试"
echo "=============================================================="
echo "  测试程序 : $TEST_BIN"
echo "  视频     : $INPUT_PATH.avi"
echo "  视觉配置 : $VISION_CONFIG"
echo "  UL 配置  : $UL_CONFIG（allow_fire_requests=false）"
echo "  日志目录 : $LOG_DIR"
echo "=============================================================="


# ---- 1. 虚拟 H723（PTY + 周期计数器）----
if [[ $SKIP_VH -eq 1 ]]; then
    echo "[1/4] 跳过虚拟 H723（负向对照：下位机不存在）"
    : > "$VH_LOG"
    # 没有 PTY，bridge 也无法独占串口，一并跳过，避免误报为"环境失败"
    SKIP_BRIDGE=1
else
echo "[1/4] 启动虚拟 H723 ..."
setsid python3 "$VH_SCRIPT" --symlink "$LINK" --feedback-rate 100 --gimbal-mode 1 \
    --stats-interval "$STATS_INTERVAL" "${VH_ARGS[@]}" > "$VH_LOG" 2>&1 &
VH_PID=$!
for _ in $(seq 1 50); do
    [[ -e "$LINK" ]] && break
    sleep 0.2
done
if [[ ! -e "$LINK" ]]; then
    echo "[ERROR] 虚拟 H723 未能建立 $LINK，日志：" >&2
    tail -10 "$VH_LOG" >&2
    exit 3
fi
VH_PTY_TARGET="$(readlink -f "$LINK" 2>/dev/null || true)"
echo "        就绪: $(readlink -f "$LINK")"
fi

# ---- 2. ul_bcp_bridge（唯一串口持有者）----
if [[ $SKIP_BRIDGE -eq 1 ]]; then
    echo "[2/4] 跳过 ul_bcp_bridge（负向对照：指令无人转发）"
    : > "$BR_LOG"
else
echo "[2/4] 启动 ul_bcp_bridge ..."
setsid ros2 launch ul_bcp_bridge ul_virtual_bridge.launch.py serial_port:="$LINK" \
    > "$BR_LOG" 2>&1 &
BR_PID=$!
sleep 6
if ! kill -0 "$BR_PID" 2>/dev/null || ! grep -q "Exclusively opened BCP serial port" "$BR_LOG" 2>/dev/null; then
    echo "[ERROR] bridge 节点未启动，日志：" >&2
    tail -15 "$BR_LOG" >&2
    exit 4
fi
echo "        bridge 已独占 $LINK"
fi

# ---- 统计工具：对齐到 virtual_h723 的计数器边界，避免统计窗口漂移 ----
last_stats() { grep '\[virtual_h723\]\[stats\]' "$VH_LOG" 2>/dev/null | tail -1; }

wait_next_stats() {
    local prev="$1" cur=""
    for _ in $(seq 1 60); do
        cur="$(last_stats)"
        if [[ -n "$cur" && "$cur" != "$prev" ]]; then
            echo "$cur"
            return 0
        fi
        sleep 0.1
    done
    echo "$prev"
}

if [[ $SKIP_VH -eq 1 ]]; then
    SNAP_BEFORE=""
else
    SNAP_BEFORE="$(wait_next_stats "$(last_stats)")"
fi
if [[ -z "$SNAP_BEFORE" ]]; then
    echo "[WARN] 未拿到 virtual_h723 计数器快照，0x22 统计将不可用（负向对照属预期）" >&2
fi

# ---- 3. 离线链路测试 ----
cd "$HV_DIR" || exit 3
echo "[3/4] 运行 ul_offline_link_test（真实算法 + 真实通信往返）..."
# OpenCV CommandLineParser 只可靠支持 --key=value 形式，统一用等号拼接。
TEST_CMD=(
    "$TEST_BIN" "$INPUT_PATH"
    "--config-path=$VISION_CONFIG"
    "--ul-config=$UL_CONFIG"
    "--report-json=$REPORT_JSON"
)
[[ -n "$FRAMES_CSV" ]] && TEST_CMD+=("--csv=$FRAMES_CSV")
TEST_CMD+=("${TEST_ARGS[@]}")

"${TEST_CMD[@]}" 2>&1 | tee "$TEST_LOG"
TEST_RC=${PIPESTATUS[0]}
if [[ $SKIP_VH -eq 1 ]]; then
    SNAP_AFTER=""
else
    SNAP_AFTER="$(wait_next_stats "$(last_stats)")"
fi

echo "[4/4] 回收子进程 ..."
cleanup
VH_PID=""
BR_PID=""
echo "        已停止虚拟 H723 与 bridge"

# ---- 5. 汇总报告（解析 JSON + 对数器差值），并给出最终 PASS/FAIL ----
python3 - "$REPORT_JSON" "$SNAP_BEFORE" "$SNAP_AFTER" "$BR_LOG" "$TEST_RC" "$TEST_LOG" <<'PY'
import json
import os
import re
import sys

report_path, snap_before, snap_after, br_log, test_rc, test_log = sys.argv[1:7]


def field(line, key):
    match = re.search(r"\b{}=([-\d.]+)".format(key), line or "")
    return float(match.group(1)) if match else None


def count_lines(path, needle):
    try:
        with open(path, "r", errors="ignore") as handle:
            return sum(1 for line in handle if needle in line)
    except OSError:
        return 0


print()
print("==============================================================")
print("最终报告")
print("==============================================================")

if not os.path.isfile(report_path):
    print("[FAIL] 未生成测试报告 JSON：{}".format(report_path))
    print("       测试程序退出码：{}（日志 {}）".format(test_rc, test_log))
    sys.exit(1)

with open(report_path, "r") as handle:
    data = json.load(handle)

algo = data.get("algorithm", {})
link = data.get("link", {})
mpc = data.get("mpc_output", {})
safety = data.get("safety", {})
verdict = data.get("verdict", {})

print("[数据集 / 模型 / 配置]")
print("  视频            : {}".format(data.get("input_video")))
print("  姿态            : {}".format(data.get("input_pose")))
print("  视觉配置        : {}".format(data.get("config")))
print("  UL 通信配置     : {}".format(data.get("ul_config")))
print("  规划器          : {}".format(data.get("planner")))
print("  视频帧率/倍速   : {:.2f} fps / {:.2f}x".format(
    data.get("video_fps", 0.0), data.get("playback_rate", 0.0)))
print("  测试时长        : {:.2f} s".format(data.get("duration_s", 0.0)))

print()
print("[视频检测 / 跟踪 / 规划]")
print("  读取帧数        : {}".format(algo.get("frames_read")))
print("  检测到装甲板帧  : {}".format(algo.get("frames_with_armor")))
print("  Tracker 有效帧  : {}".format(algo.get("frames_with_target")))
print("  Planner 有效规划: {}".format(algo.get("plans_valid")))
print("  MPC 收敛规划    : {}".format(algo.get("plans_mpc_ok")))
print("  MPC 求解耗时    : mean {:.0f} us / max {:.0f} us".format(
    algo.get("mpc_solve_us_mean", 0.0), algo.get("mpc_solve_us_max", 0.0)))
print("  非有限输出      : {}".format(algo.get("non_finite_outputs")))

print()
print("[MPC 输出范围]（rad / rad·s⁻¹ / rad·s⁻²）")
for key in ("yaw", "yaw_velocity", "yaw_acc", "pitch", "target_yaw", "target_pitch"):
    item = mpc.get(key, {})
    print("  {:<13} : [{:+.4f}, {:+.4f}] mean {:+.4f} |max| {:.4f} (n={})".format(
        key, item.get("min", 0.0), item.get("max", 0.0), item.get("mean", 0.0),
        item.get("abs_max", 0.0), item.get("samples", 0)))

rx_before = field(snap_before, "rx_vision")
rx_after = field(snap_after, "rx_vision")
fire_before = field(snap_before, "fire_requests")
fire_after = field(snap_after, "fire_requests")
vision_delta = None
fire_delta = None
if rx_before is not None and rx_after is not None:
    vision_delta = rx_after - rx_before
if fire_before is not None and fire_after is not None:
    fire_delta = fire_after - fire_before

print()
print("[ROS2 / BCP 通信]")
print("  ROS2 指令发送次数 : {}".format(link.get("commands_sent")))
print("  Bridge 发布的 0x23 解码反馈帧数 : {}".format(link.get("feedback_frames_raw")))
print("    （本项统计的是 Bridge 解码后经 ROS2 发布的反馈，不是物理串口原始帧）")
print("  0x23 反馈频率     : {:.1f} Hz".format(link.get("feedback_rate_hz", 0.0)))
print("  online=true 帧数  : {}".format(link.get("feedback_online_true")))
print("  0x23 yaw 跨度     : {:.4f} rad".format(link.get("feedback_yaw_span", 0.0)))
print("  虚拟 H723 收 0x22 : {}".format(
    "n/a" if vision_delta is None else int(vision_delta)))
print("  GimbalBridgeClient: tx={} rx={} chkerr={} drop={}".format(
    link.get("client_tx"), link.get("client_rx"),
    link.get("client_checksum_errors"), link.get("client_tx_dropped")))
print("  末 1s 平均误差    : yaw {:.4f} rad / pitch {:.4f} rad".format(
    link.get("tail_yaw_error_rad", 0.0), link.get("tail_pitch_error_rad", 0.0)))
print("  全程最小误差      : yaw {:.4f} rad / pitch {:.4f} rad".format(
    link.get("best_yaw_error_rad", 0.0), link.get("best_pitch_error_rad", 0.0)))
print("  说明：虚拟 H723 只按 0x22 的 yaw_velocity 积分，无位置闭环与限位，")
print("        稳态跟随误差偏大属于仿真模型限制，不代表真实云台表现。")

stale_rejects = count_lines(br_log, "Rejected missing/stale")
unsafe_rejects = count_lines(br_log, "Rejected unsafe gimbal command")
downgrades = count_lines(br_log, "downgraded to aim-only")

# 优先使用 Bridge 自己发布的真实诊断计数（按原因分类），
# 日志行数只作为交叉验证——RCLCPP_WARN_THROTTLE 会限流，行数不能当真值。
bdiag = data.get("bridge_diagnostics", {})
diag_samples = bdiag.get("samples", 0)
diag_available = diag_samples and diag_samples > 0
diag_rejects = bdiag.get("vision_command_rejections", 0)
diag_stale = bdiag.get("vision_stale_rejections", 0)
diag_by_reason = bdiag.get("reject_by_adapter_error", {})

print()
print("[bridge 安全门]")
if diag_available:
    print("  诊断样本数        : {}".format(diag_samples))
    print("  指令拒绝总数      : {}（真实诊断计数）".format(diag_rejects))
    print("    其中 stale/缺失 : {}".format(diag_stale))
    if diag_by_reason:
        for reason, count in sorted(diag_by_reason.items(), key=lambda kv: str(kv[0])):
            print("    adapter_error={} : {}".format(reason, count))
    else:
        print("    按原因分类      : 无拒绝")
    print("  （日志行数交叉验证：stale={} / unsafe={}，受日志限流影响仅供参考）".format(
        stale_rejects, unsafe_rejects))
else:
    print("  [WARN] 未取到 Bridge 诊断计数，仅能用日志行数（受限流影响）")
    print("  stale/missing 拒绝: {}（日志行数）".format(stale_rejects))
    print("  不安全命令拒绝    : {}（日志行数）".format(unsafe_rejects))
print("  开火请求降级      : {}".format(downgrades))
print("  Bridge fire_requests_forwarded : {}".format(
    bdiag.get("fire_requests_forwarded")))
print("  Bridge fire_requests_rejected  : {}".format(
    bdiag.get("fire_requests_rejected")))

ulo = data.get("ul_output_safety", {})
conv = data.get("convergence", {})
print()
print("[UL 上位机安全输出检查]")
print("  允许下发帧数        : {}".format(ulo.get("allows")))
print("  拒绝帧数            : {}".format(ulo.get("rejects")))
print("  候选 |yaw_vel| max  : {:.4f} rad/s".format(ulo.get("candidate_yaw_vel_abs_max", 0.0)))
print("  获准 |yaw_vel| max  : {:.4f} rad/s（上限 {:.4f}）".format(
    ulo.get("allowed_yaw_vel_abs_max", 0.0), ulo.get("yaw_velocity_limit", 0.0)))
print("  候选超 720deg/s 帧  : {}".format(ulo.get("over_720_frames")))
reason_counts = ulo.get("reason_counts", {})
if reason_counts:
    for name, count in reason_counts.items():
        print("    {:<32s} : {}".format(name, count))
print("  MPC 求解器调用帧数  : {}".format(conv.get("solver_calls")))
print("  双轴收敛/仅Yaw失败/仅Pitch失败/双轴失败 : {} / {} / {} / {}".format(
    conv.get("both_ok"), conv.get("yaw_only_fail"),
    conv.get("pitch_only_fail"), conv.get("both_fail")))
print("  Yaw/Pitch 最长连续失败 : {} / {} 帧".format(
    conv.get("yaw_fail_run_max"), conv.get("pitch_fail_run_max")))


print()
print("[禁火确认]")
print("  planner 判定 fire 帧数     : {}".format(safety.get("planner_fire_frames")))
print("  上位机强制抑制（未转发）   : {}".format(safety.get("fire_suppressed")))
print("  上位机实际转发 fire 次数   : {}".format(safety.get("fire_sent")))
print("  虚拟 H723 实际收到开火请求 : {}".format(
    "STATS MISSING" if fire_delta is None else int(fire_delta)))

checks = []
checks.append(("算法通过（真实视频→Target→MPC）", bool(verdict.get("algorithm_pass"))))
checks.append(("通信通过（指令经 Bridge→H723→反馈）", bool(verdict.get("link_pass"))))
checks.append(("响应通过（仿真云台 yaw 被推动）", bool(verdict.get("response_pass"))))
checks.append(("整体集成通过（同一次运行）", bool(verdict.get("integration_pass"))))
checks.append(("BCP 0x22 实际到达虚拟 H723",
               vision_delta is not None and vision_delta > 0))

# 禁火验收必须由虚拟 H723 的真实计数器确认；统计缺失一律判 FAIL，
# 绝不因为“拿不到数”就默认通过。
fire_stats_ok = fire_delta is not None
fire_zero = fire_stats_ok and fire_delta == 0
fire_host_ok = safety.get("fire_sent", None) == 0
bridge_fire_ok = bdiag.get("fire_requests_forwarded", 0) == 0
checks.append(("禁火：虚拟 H723 开火请求计数可用",
               fire_stats_ok))
checks.append(("禁火：虚拟 H723 实际收到开火请求数 == 0", fire_zero))
checks.append(("禁火：上位机转发 fire 次数 == 0", fire_host_ok))
checks.append(("禁火：Bridge 转发 fire_requests_forwarded == 0", bridge_fire_ok))

# 指令新鲜度：优先用 Bridge 真实诊断计数
if diag_available:
    checks.append(("指令时间戳新鲜（Bridge stale 拒绝 == 0）", diag_stale == 0))
    checks.append(("Bridge 诊断计数可读", True))
else:
    checks.append(("指令时间戳新鲜（日志行数 stale == 0）", stale_rejects == 0))
    checks.append(("Bridge 诊断计数可读", False))

# 安全门本身的有效性：不允许出现“候选超限但依旧下发”的情况
checks.append(("安全门有效（获批 |yaw_vel| 未越过上限）",
               ulo.get("allowed_yaw_vel_abs_max", 0.0) <=
               (ulo.get("yaw_velocity_limit", 0.0) + 1e-9)))
checks.append(("安全门未改动任何合法 MPC 数值", ulo.get("value_changed_frames", 1) == 0))


print()
print("==============================================================")
print("判定")
print("==============================================================")
all_ok = True
for name, ok in checks:
    print("  [{}] {}".format("PASS" if ok else "FAIL", name))
    all_ok = all_ok and ok
print("==============================================================")
print("  总结果: {}".format("PASS" if all_ok else "FAIL"))
print("  日志: {} / {} / {}".format(
    os.path.join(os.path.dirname(report_path), "virtual_h723.log"),
    os.path.join(os.path.dirname(report_path), "bridge.log"),
    test_log))
print("==============================================================")
sys.exit(0 if all_ok else 1)
PY

REPORT_RC=$?
exit $REPORT_RC
