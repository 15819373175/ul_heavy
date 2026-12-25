#!/usr/bin/env bash
# =============================================================================
# hero_vision 构建脚本（UL / UC 通用）
#
# 用法:
#   ./build_ul.sh                  # 只构建 standard_mpc_ul（UL ROS2 版）
#   ./build_ul.sh standard_mpc     # 构建指定 target
#   ./build_ul.sh all              # 构建全部 target
#   ./build_ul.sh --help
#
# 环境变量:
#   BUILD_DIR    构建目录            （默认 build_ul）
#   BUILD_TYPE   CMake build type    （默认 Release）
#   JOBS         并行任务数          （默认 nproc）
#   UL_WS        UL bridge 工作空间  （默认 ../engineer_up）
#   CLEAN=1      配置前清空构建目录
#
# 为什么固定 Ceres_DIR（方案 A：只修查找指向，不动系统）:
#   本机有两份 Ceres:
#     /usr/lib/cmake/Ceres        -> 2.0.0, 用 Eigen 3.4.0 编译（apt 官方包，与系统 Eigen 一致）
#     /usr/local/lib/cmake/Ceres  -> 2.1.0, 用 Eigen 3.3.7 编译
#   CeresConfig.cmake 对 Eigen 版本做严格相等校验（VERSION_EQUAL），
#   CMake 默认把 /usr/local 排在 /usr 前面，于是命中 2.1.0 后直接判 NOT FOUND。
#   因此这里显式把 Ceres_DIR 固定到 apt 版。
#   全程不删除、不重装 Ceres，也不降级 Eigen。
# =============================================================================

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

BUILD_DIR="${BUILD_DIR:-build_ul}"
BUILD_TYPE="${BUILD_TYPE:-Release}"
JOBS="${JOBS:-$(nproc)}"

CERES_CMAKE_DIR="/usr/lib/cmake/Ceres"
OPENVINO_CMAKE_DIR="/usr/lib/cmake/openvino2024.4.0"

ROS_SETUP="/opt/ros/humble/setup.bash"
UL_WS="${UL_WS:-$SCRIPT_DIR/../engineer_up}"
UL_SETUP="$UL_WS/install/setup.bash"

TARGET="${1:-standard_mpc_ul}"

log() { printf '\033[1;34m[build_ul]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[build_ul][WARN]\033[0m %s\n' "$*" >&2; }
die() { printf '\033[1;31m[build_ul][ERROR]\033[0m %s\n' "$*" >&2; exit 1; }

if [[ "$TARGET" == "-h" || "$TARGET" == "--help" ]]; then
    sed -n '2,30p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
    exit 0
fi

# ---------- 0. 依赖预检 ----------
# OpenVINO 是自瞄检测的硬依赖
[[ -f "$OPENVINO_CMAKE_DIR/OpenVINOConfig.cmake" ]] \
    || die "未找到 $OPENVINO_CMAKE_DIR/OpenVINOConfig.cmake（请先 apt install openvino-2024.4.0）"

# Ceres 在工程源码中零使用（只有 auto_buff 里遗留的一行 find_package），
# 因此降级为可选：找得到就给 CMake 指路，找不到也不影响构建。
CERES_ARGS=()
if [[ -f "$CERES_CMAKE_DIR/CeresConfig.cmake" ]]; then
    CERES_ARGS=(-DCeres_DIR="$CERES_CMAKE_DIR")
    log "Ceres: $CERES_CMAKE_DIR（可选依赖，源码未使用）"
else
    warn "未找到 $CERES_CMAKE_DIR —— 不影响构建（Ceres 源码零使用）"
fi

# ---------- 1. 加载环境（顺序敏感：先 ROS，再 UL bridge 工作空间） ----------
# ROS 的 setup.bash 在 nounset 下会引用未定义变量，故临时关闭 set -u 影响
set +u
if [[ -f "$ROS_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$ROS_SETUP"
    log "ROS2: ${ROS_DISTRO:-unknown}"
else
    warn "未找到 $ROS_SETUP，ROS2 相关代码不会编译"
fi

if [[ -f "$UL_SETUP" ]]; then
    # shellcheck disable=SC1090
    source "$UL_SETUP"
    log "UL bridge 工作空间: $UL_WS/install"
else
    warn "未找到 $UL_SETUP —— ul_bcp_msgs/ul_bcp_bridge 不可用，standard_mpc_ul 不会生成"
fi

# ---------- 2. 配置 ----------
if [[ "$BUILD_DIR" = /* ]]; then
    BUILD_ABS="$BUILD_DIR"
else
    BUILD_ABS="$SCRIPT_DIR/$BUILD_DIR"
fi

if [[ "${CLEAN:-0}" == "1" ]]; then
    [[ -z "$BUILD_ABS" || "$BUILD_ABS" == "/" ]] && die "拒绝清空非法 BUILD_DIR: '$BUILD_ABS'"
    case "$BUILD_ABS" in
        "$SCRIPT_DIR"/* | /tmp/* ) ;;
        *) die "CLEAN 只允许清理脚本目录内或 /tmp 下的构建目录，收到: $BUILD_ABS" ;;
    esac
    log "CLEAN=1，删除 $BUILD_ABS"
    rm -rf "$BUILD_ABS"
fi

log "配置 $BUILD_DIR (BUILD_TYPE=$BUILD_TYPE)"
log "  Ceres_DIR    = $CERES_CMAKE_DIR   (2.0.0 / Eigen 3.4.0)"
log "  OpenVINO_DIR = $OPENVINO_CMAKE_DIR (2024.4.0)"

cmake -S "$SCRIPT_DIR" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE="$BUILD_TYPE" \
    "${CERES_ARGS[@]}" \
    -DOpenVINO_DIR="$OPENVINO_CMAKE_DIR" \
    ${EXTRA_CMAKE_ARGS:-}

# ---------- 3. 校验 UL 依赖是否真的被找到 ----------
if [[ "$TARGET" == "standard_mpc_ul" ]]; then
    if ! grep -q '^ul_bcp_msgs_DIR' "$BUILD_DIR/CMakeCache.txt" 2>/dev/null; then
        die "ul_bcp_msgs 未找到，standard_mpc_ul 无法生成。请先构建 engineer_up 的 ul_bcp_msgs/ul_bcp_bridge（或设置 UL_WS）"
    fi
fi

# ---------- 4. 构建 ----------
if [[ "$TARGET" == "all" ]]; then
    log "构建全部 target (-j$JOBS)"
    cmake --build "$BUILD_DIR" -j "$JOBS"
    log "完成: $BUILD_ABS/（全部 target）"
else
    log "构建 target: $TARGET (-j$JOBS)"
    cmake --build "$BUILD_DIR" -j "$JOBS" --target "$TARGET"
    log "完成: $BUILD_ABS/$TARGET"
fi
