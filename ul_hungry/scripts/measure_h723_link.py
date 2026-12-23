#!/usr/bin/env python3
"""H723 USB-CDC 链路测量工具（仅依赖 Python 标准库，不需要 pyserial / ROS2）。

为什么单独做这个工具：
  * 板载机离线部署时不该临时 pip install pyserial，所以全程用 termios + select；
  * `ul_bcp_bridge` 必须独占串口，而本工具测的是**裸链路**，不经过 ROS/DDS，
    避免把 DDS 调度抖动算进链路指标；
  * 相机、检测、MPC 全部不参与，只看串口帧。

协议（与 USER/Module/Protocol/trans_frame.h、bcp_codec.cpp 完全一致）：
  FF 05 ID LEN Payload SC AC
  SC = 前 4+LEN 字节的 uint8 逐字节累加和
  AC = 对 SC 的 uint8 逐字节累加和

H723 侧周期与超时（USER/Task/Robot_Config/robot.h）：
  0x23 云台反馈 10 ms（100 Hz）；0x24 发射状态 100 ms（10 Hz）；
  下行 0x22/0x12 失效时间 150 ms；USB RX 环形缓冲 512 B，单圈最多取 128 B。

固件 1 Hz 日志（UART7，115200，需另接 USB-TTL）：
  [TRN] L1 rx1234 12:56 22:1234 F0:0 E0/0/0 T1234/12 b0 o0 y0 p0 m1 v1
        L=链路在线  E=校验/长度/地址错误  T=tx 0x23/0x24  b=tx_busy  o=ring_overflow

典型用法：
  # 1) 被动测量（默认，不向车上发任何命令，最安全）
  python3 scripts/measure_h723_link.py --port /dev/ttyACM0 --duration 30

  # 2) 同时测下行：100 Hz 发 0x22 mode=0（不控制、不请求开火）
  python3 scripts/measure_h723_link.py --duration 30 --send-vision-hz 100

  # 3) 接上 UART7 日志，做双向丢帧对照
  python3 scripts/measure_h723_link.py --duration 30 --send-vision-hz 100 \
      --log-port /dev/ttyUSB0

  # 4) 压测：100→1000 Hz，每档 5 s
  python3 scripts/measure_h723_link.py --stress-start 100 --stress-end 1000 \
      --stress-step 100 --stress-step-seconds 5

  # 5) 无硬件自检（PTY 上跑一个 100 Hz 假 H723）
  python3 scripts/measure_h723_link.py --self-test

安全约束（刻意写死，不做成参数）：
  * 永不发送 vision_mode=2；开火链路只能走 Bridge 的三个显式开关去测。
  * 0x12 只发全零（等价于 Bridge 的安全空转帧），不提供运动参数。
  * 发 0x22 时默认把目标角锁定为**最近一次反馈角**，不会产生阶跃。

退出码：0 = 全部检查通过；1 = 链路或指标不合格；2 = 参数/环境错误。

完整测量流程、判据和故障排查见 docs/H723通信测量手册.md。
"""

import argparse
import json
import math
import os
import re
import select
import struct
import sys
import termios
import threading
import time

HEAD = 0xFF
ADDRESS = 0x05
MAX_PAYLOAD = 64

ID_CHASSIS_COMMAND_FEEDBACK = 0x10
ID_CHASSIS_ODOMETRY = 0x11
ID_CHASSIS_COMMAND = 0x12
ID_CHASSIS_IMU = 0x13
ID_VISION_COMMAND = 0x22
ID_GIMBAL_FEEDBACK = 0x23
ID_SHOOT_STATUS = 0x24
ID_HEARTBEAT = 0xF0

ID_NAMES = {
    ID_CHASSIS_COMMAND_FEEDBACK: "0x10",
    ID_CHASSIS_ODOMETRY: "0x11",
    ID_CHASSIS_COMMAND: "0x12",
    ID_CHASSIS_IMU: "0x13",
    ID_VISION_COMMAND: "0x22",
    ID_GIMBAL_FEEDBACK: "0x23",
    ID_SHOOT_STATUS: "0x24",
    ID_HEARTBEAT: "0xF0",
}

# 固件声明的上报周期，用于判定丢帧与断流。
GIMBAL_PERIOD_MS = 10.0
SHOOT_PERIOD_MS = 100.0

# PC 侧超时（bridge/gimbal_bridge_client 的 150 ms / 200 ms），超过即判定断流。
GIMBAL_STALL_MS = 150.0
SHOOT_STALL_MS = 200.0

# 0x24 reject_reason 编码，见 h7_.../docs/0x24_reject_reason.md。
REJECT_NAMES = {
    0: "NONE",
    1: "FRICTION_NOT_READY",
    2: "HEAT_LIMIT",
    3: "TRIGGER_NOT_READY",
    4: "TRIGGER_FAULT",
    5: "RC_OFFLINE",
    6: "REFEREE_NOT_READY",
    7: "SYSTEM_FAULT",
    8: "NO_AMMO",
    9: "LAUNCHER_NOT_INSTALLED",
    10: "VISION_NOT_ACTIVE",
    255: "UNKNOWN",
}

LAUNCHER_NAMES = {
    0: "NOT_INSTALLED",
    1: "INSTALLED_UNLOCKED",
    2: "LOCKED_FIRST_SHOT_UNCONFIRMED",
    3: "VALID_FIRST_SHOT_CONFIRMED",
    255: "UNKNOWN_OR_FAULT",
}

GIMBAL_MODE_NAMES = {0: "IDLE", 1: "AUTO_AIM", 2: "SMALL_BUFF", 3: "BIG_BUFF"}


def checksums(data):
    """BCP 的两个 uint8 校验和：SC 为累加和，AC 为 SC 的累加和。"""
    sum_check = 0
    add_check = 0
    for value in data:
        sum_check = (sum_check + value) & 0xFF
        add_check = (add_check + sum_check) & 0xFF
    return sum_check, add_check


def encode_frame(frame_id, payload):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    frame = bytearray((HEAD, ADDRESS, frame_id, len(payload)))
    frame.extend(payload)
    frame.extend(checksums(frame))
    return bytes(frame)


def encode_vision_command(mode, yaw_mdeg, yaw_vel_mdeg_s, yaw_acc_mdeg_s2, pitch_mdeg):
    """0x22：mode u8 + 4 个 int32（毫度 / 毫度每秒 / 毫度每秒方 / 毫度）。"""
    payload = struct.pack("<B4i", mode, yaw_mdeg, yaw_vel_mdeg_s,
                          yaw_acc_mdeg_s2, pitch_mdeg)
    return encode_frame(ID_VISION_COMMAND, payload)


def encode_chassis_zero():
    """0x12：6 个 int32，全零即“原地不动”，与 Bridge 无源时的安全帧一致。"""
    return encode_frame(ID_CHASSIS_COMMAND, struct.pack("<6i", 0, 0, 0, 0, 0, 0))


def decode_gimbal_feedback(payload):
    """0x23：mode u8 + yaw i32 + pitch i32 + 8B 保留 + yaw_vel i32 + yaw_acc i32。"""
    if len(payload) != 25:
        return None
    mode, yaw, pitch, yaw_vel, yaw_acc = struct.unpack("<B2i8x2i", payload)
    return {
        "gimbal_mode": mode,
        "yaw_deg": yaw / 1000.0,
        "pitch_deg": pitch / 1000.0,
        "yaw_vel_dps": yaw_vel / 1000.0,
        "yaw_acc_dps2": yaw_acc / 1000.0,
    }


def decode_shoot_status(payload):
    """0x24：can_fire u8 + reject_reason u8 + bullet_speed u32 + launcher_state u8。"""
    if len(payload) != 7:
        return None
    can_fire, reject, bullet_mmps, launcher = struct.unpack("<BBIB", payload)
    return {
        "can_fire": can_fire,
        "reject_reason": reject,
        "bullet_speed_mmps": bullet_mmps,
        "launcher_state": launcher,
    }


class FrameParser:
    """与固件 trans_frame_parser_feed 语义一致的流式解析器，附带计数。"""

    def __init__(self):
        self.buffer = bytearray()
        self.frames = 0
        self.checksum_errors = 0
        self.length_errors = 0
        self.address_errors = 0
        self.discarded_bytes = 0

    def feed(self, data, stamp):
        self.buffer.extend(data)
        result = []
        while True:
            try:
                head_index = self.buffer.index(HEAD)
            except ValueError:
                self.discarded_bytes += len(self.buffer)
                self.buffer.clear()
                return result
            if head_index:
                del self.buffer[:head_index]
                self.discarded_bytes += head_index
            if len(self.buffer) < 4:
                return result
            if self.buffer[1] != ADDRESS:
                self.address_errors += 1
                del self.buffer[0]
                self.discarded_bytes += 1
                continue
            payload_length = self.buffer[3]
            if payload_length > MAX_PAYLOAD:
                self.length_errors += 1
                del self.buffer[0]
                self.discarded_bytes += 1
                continue
            total = 4 + payload_length + 2
            if len(self.buffer) < total:
                return result
            expected_sc, expected_ac = checksums(self.buffer[:4 + payload_length])
            if (self.buffer[4 + payload_length] != expected_sc or
                    self.buffer[5 + payload_length] != expected_ac):
                self.checksum_errors += 1
                del self.buffer[0]
                self.discarded_bytes += 1
                continue
            result.append((self.buffer[2], bytes(self.buffer[4:4 + payload_length]), stamp))
            self.frames += 1
            del self.buffer[:total]
        return result

    def stats(self):
        return {
            "frames": self.frames,
            "checksum_errors": self.checksum_errors,
            "length_errors": self.length_errors,
            "address_errors": self.address_errors,
            "discarded_bytes": self.discarded_bytes,
            "buffered_bytes": len(self.buffer),
        }


def open_port(path, baud):
    """原始模式打开串口；USB CDC 的波特率只是占位，但仍按请求设置。"""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        iflag, oflag, cflag, lflag, _, _, cc = termios.tcgetattr(fd)
        iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                   termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON |
                   termios.IXOFF | termios.IXANY)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG |
                   termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        cc = list(cc)
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        speed = getattr(termios, "B%d" % baud, termios.B115200)
        termios.tcsetattr(fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, speed, speed, cc])
        termios.tcflush(fd, termios.TCIFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


def write_all(fd, data, timeout=0.05):
    """非阻塞写，EAGAIN 时短暂等待；返回 True 表示整帧写出。"""
    view = memoryview(data)
    deadline = time.monotonic() + timeout
    while view:
        try:
            written = os.write(fd, view)
        except BlockingIOError:
            if time.monotonic() > deadline:
                return False
            select.select([], [fd], [], 0.002)
            continue
        except OSError:
            return False
        if written <= 0:
            return False
        view = view[written:]
    return True


class ArrivalTracker:
    """按固定周期统计到达间隔、超周期空档与估算丢帧数。"""

    def __init__(self, expected_ms):
        self.expected_ms = float(expected_ms)
        self.count = 0
        self.first_t = None
        self.last_t = None
        self.intervals = []
        self.gap_events = 0
        self.max_gap_ms = 0.0
        self.estimated_lost = 0

    def add(self, stamp):
        self.count += 1
        if self.first_t is None:
            self.first_t = stamp
        elif self.last_t is not None:
            gap_ms = (stamp - self.last_t) * 1000.0
            self.intervals.append(gap_ms)
            if gap_ms > self.max_gap_ms:
                self.max_gap_ms = gap_ms
            if gap_ms > 1.5 * self.expected_ms:
                self.gap_events += 1
            # 只有空档达到 2.5 个周期才视为真丢帧：
            # USB CDC 会把相邻两帧合并成一次 IN 事务，10 ms 帧出现 ~20 ms 空档
            # 是正常的成批到达，不能算丢帧。
            if gap_ms >= 2.5 * self.expected_ms:
                self.estimated_lost += max(
                    0, int(round(gap_ms / self.expected_ms)) - 1)
        self.last_t = stamp

    def summary(self):
        values = sorted(self.intervals)
        count = len(values)

        def quantile(p):
            if not values:
                return 0.0
            index = int(round(p * (count - 1)))
            return values[min(count - 1, max(0, index))]

        mean = sum(values) / count if count else 0.0
        var = sum((v - mean) ** 2 for v in values) / count if count else 0.0
        span = (self.last_t - self.first_t) if self.first_t is not None else 0.0
        return {
            "count": self.count,
            "hz": (self.count / span) if span > 0 else 0.0,
            "p50_ms": quantile(0.50),
            "p95_ms": quantile(0.95),
            "p99_ms": quantile(0.99),
            "mean_ms": mean,
            "std_ms": math.sqrt(var),
            "max_gap_ms": self.max_gap_ms,
            "gap_events": self.gap_events,
            "estimated_lost": self.estimated_lost,
            "lost_pct": (self.estimated_lost * 100.0 /
                         max(1, self.count + self.estimated_lost)),
        }



TRN_RE = re.compile(
    r"\[TRN\] L(\d+) rx(\d+) 12:(\d+) 22:(\d+) F0:(\d+) "
    r"E(\d+)/(\d+)/(\d+) T(\d+)/(\d+) b(\d+) o(\d+) "
    r"y(-?[\d.]+) p(-?[\d.]+) m(\d+) v(\d+)")

TRN_FIELDS = (
    "link", "rx_frames", "rx_0x12", "rx_0x22", "rx_0xf0",
    "err_checksum", "err_length", "err_address", "tx_0x23", "tx_0x24",
    "tx_busy", "ring_overflow", "yaw_deg", "pitch_deg",
    "gimbal_mode", "vision_mode",
)

TRN_COUNTERS = (
    "rx_frames", "rx_0x12", "rx_0x22", "rx_0xf0",
    "err_checksum", "err_length", "err_address", "tx_0x23", "tx_0x24",
    "tx_busy", "ring_overflow",
)


class McuLogReader(threading.Thread):
    """后台读取 H723 UART7 日志，抽出 [TRN] 每秒一行计数器。"""

    def __init__(self, path, baud):
        super().__init__(daemon=True)
        self.path = path
        self.baud = baud
        self.samples = []
        self.error = ""
        self.raw_lines = 0
        self._stop_event = threading.Event()
        self._fd = None

    def stop(self):
        self._stop_event.set()

    def run(self):
        try:
            self._fd = open_port(self.path, self.baud)
        except OSError as exc:
            self.error = str(exc)
            return
        buffer = b""
        while not self._stop_event.is_set():
            try:
                readable, _, _ = select.select([self._fd], [], [], 0.2)
            except OSError:
                break
            if not readable:
                continue
            try:
                chunk = os.read(self._fd, 4096)
            except BlockingIOError:
                continue
            except OSError:
                break
            if not chunk:
                break
            buffer += chunk
            if len(buffer) > 8192:
                buffer = buffer[-4096:]
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                self.raw_lines += 1
                self._handle(line.decode("ascii", "replace").strip())
        try:
            os.close(self._fd)
        except OSError:
            pass

    def _handle(self, line):
        match = TRN_RE.search(line)
        if not match:
            return
        values = {}
        for name, text in zip(TRN_FIELDS, match.groups()):
            values[name] = float(text) if name in ("yaw_deg", "pitch_deg") else int(text)
        self.samples.append((time.monotonic(), values))

    def delta_summary(self):
        """用首尾两行做差，得到整段时间内 H723 侧的真实增量。"""
        if len(self.samples) < 2:
            return None
        t0, first = self.samples[0]
        t1, last = self.samples[-1]
        delta = {name: last[name] - first[name] for name in TRN_COUNTERS}
        delta["span_s"] = t1 - t0
        delta["lines"] = len(self.samples)
        delta["last"] = last
        return delta



def step_towards(current, target, max_step):
    """按最大步长逼近目标；max_step<=0 表示不移动（首个周期不产生阶跃）。"""
    if max_step <= 0.0:
        return current
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + max_step if delta > 0 else current - max_step


class LinkError(RuntimeError):
    """链路无法建立或中断。"""


class LinkProbe:
    """串口裸链路测量：读 0x23/0x24，可选下发 0x22/0x12，统计抖动与错误。"""

    def __init__(self, args):
        self.args = args
        self.parser = FrameParser()
        self.trackers = {
            ID_GIMBAL_FEEDBACK: ArrivalTracker(GIMBAL_PERIOD_MS),
            ID_SHOOT_STATUS: ArrivalTracker(SHOOT_PERIOD_MS),
        }
        self.rx_counts = {}
        self.rx_bytes = 0
        self.last_stamp = {}
        self.tx_counts = {}
        self.tx_failures = 0
        self.disconnects = 0
        self.reconnects = 0
        self.first_rx_t = None
        self.bad_payload = 0
        self.unknown_ids = {}

        self.last_feedback = None
        self.last_shoot = None
        self.prev_yaw_deg = None
        self.max_yaw_step_deg = 0.0
        self.yaw_first = None
        self.yaw_last = None
        self.gimbal_modes = {}
        self.shoot_variants = {}

        self._cmd_yaw_deg = None
        self._cmd_pitch_deg = None
        self._last_vision_send = None

        self.phase_records = []
        self.csv_handle = None
        self.t0 = None
        self.t1 = None

    # ── 计划 ────────────────────────────────────────────────────────────────
    def phases(self):
        args = self.args
        if args.stress_start is not None:
            rates = list(range(args.stress_start, args.stress_end + 1,
                               max(1, args.stress_step)))
            if not rates:
                rates = [args.stress_start]
            return [("压力档 %d Hz" % rate, float(rate), args.stress_step_seconds)
                    for rate in rates]
        return [("测量", float(args.send_vision_hz), float(args.duration))]


    # ── 主流程 ──────────────────────────────────────────────────────────────
    def run(self):
        if self.args.csv:
            self.csv_handle = open(self.args.csv, "w", encoding="utf-8")
            self.csv_handle.write("t_s,dir,id,len,gap_ms\n")

        try:
            fd = open_port(self.args.port, self.args.baud)
        except OSError as exc:
            raise LinkError(
                "无法打开 %s: %s\n  排查：ls -l %s；sudo usermod -aG dialout $USER"
                % (self.args.port, exc, self.args.port))

        self.t0 = time.monotonic()
        try:
            for label, vision_hz, seconds in self.phases():
                print("[*] %s：%.1f s，0x22 %.0f Hz，0x12 %.0f Hz"
                      % (label, seconds, vision_hz, self.args.send_chassis_hz),
                      flush=True)
                fd = self._run_phase(fd, label, vision_hz, seconds)
        finally:
            self.t1 = time.monotonic()
            if fd is not None:
                try:
                    os.close(fd)
                except OSError:
                    pass
            if self.csv_handle is not None:
                self.csv_handle.close()
        return self

    def _reopen(self):
        for _ in range(10):
            time.sleep(0.5)
            try:
                fd = open_port(self.args.port, self.args.baud)
            except OSError:
                continue
            self.reconnects += 1
            print("[!] 串口重新打开成功（第 %d 次重连）" % self.reconnects, flush=True)
            return fd
        return None

    def _run_phase(self, fd, label, vision_hz, seconds):
        start = time.monotonic()
        end = start + seconds
        args = self.args
        vision_period = (1.0 / vision_hz) if vision_hz > 0 else None
        chassis_period = (1.0 / args.send_chassis_hz) if args.send_chassis_hz > 0 else None
        next_vision = start
        next_chassis = start
        tracker = self.trackers[ID_GIMBAL_FEEDBACK]
        interval_mark = len(tracker.intervals)
        snapshot = self._snapshot()
        vision_sent = 0
        chassis_sent = 0

        while True:
            now = time.monotonic()
            if now >= end:
                break
            timeout = min(0.002, end - now)
            if vision_period is not None:
                timeout = min(timeout, max(0.0, next_vision - now))
            if chassis_period is not None:
                timeout = min(timeout, max(0.0, next_chassis - now))
            if timeout <= 0:
                timeout = 0.0005

            try:
                readable, _, _ = select.select([fd], [], [], timeout)
                if readable:
                    chunk = os.read(fd, 4096)
                    if not chunk:
                        raise ConnectionError("read()==0，设备可能已断开")
                    stamp = time.monotonic()
                    self.rx_bytes += len(chunk)
                    for frame_id, payload, frame_stamp in self.parser.feed(chunk, stamp):
                        self._on_frame(frame_id, payload, frame_stamp)
            except (BlockingIOError, InterruptedError):
                pass
            except (OSError, ConnectionError) as exc:
                self.disconnects += 1
                print("[!] 串口读失败：%s" % exc, flush=True)
                try:
                    os.close(fd)
                except OSError:
                    pass
                fd = self._reopen()
                if fd is None:
                    raise LinkError("串口断开且重连失败：%s" % exc)

            now = time.monotonic()
            if vision_period is not None and now >= next_vision:
                next_vision += vision_period
                if next_vision < now:
                    next_vision = now + vision_period
                if self._send_vision(fd):
                    vision_sent += 1
            if chassis_period is not None and now >= next_chassis:
                next_chassis += chassis_period
                if next_chassis < now:
                    next_chassis = now + chassis_period
                if write_all(fd, encode_chassis_zero()):
                    self.tx_counts[ID_CHASSIS_COMMAND] = \
                        self.tx_counts.get(ID_CHASSIS_COMMAND, 0) + 1
                    chassis_sent += 1
                else:
                    self.tx_failures += 1

        elapsed = max(1e-9, time.monotonic() - start)
        record = {
            "label": label,
            "seconds": elapsed,
            "vision_hz": vision_hz,
            "vision_sent": vision_sent,
            "chassis_sent": chassis_sent,
            "rx_0x23": self.rx_counts.get(ID_GIMBAL_FEEDBACK, 0) - snapshot["rx_0x23"],
            "rx_0x24": self.rx_counts.get(ID_SHOOT_STATUS, 0) - snapshot["rx_0x24"],
            "err_checksum": self.parser.checksum_errors - snapshot["err_sc"],
            "err_length": self.parser.length_errors - snapshot["err_len"],
            "err_address": self.parser.address_errors - snapshot["err_addr"],
            "stalls": tracker.gap_events - snapshot["stalls"],
            "lost": tracker.estimated_lost - snapshot["lost"],
            "intervals": tracker.intervals[interval_mark:],
        }
        self.phase_records.append(record)
        return fd

    def _snapshot(self):
        return {
            "rx_0x23": self.rx_counts.get(ID_GIMBAL_FEEDBACK, 0),
            "rx_0x24": self.rx_counts.get(ID_SHOOT_STATUS, 0),
            "err_sc": self.parser.checksum_errors,
            "err_len": self.parser.length_errors,
            "err_addr": self.parser.address_errors,
            "stalls": self.trackers[ID_GIMBAL_FEEDBACK].gap_events,
            "lost": self.trackers[ID_GIMBAL_FEEDBACK].estimated_lost,
        }


    # ── 收帧 ────────────────────────────────────────────────────────────────
    def _on_frame(self, frame_id, payload, stamp):
        self.rx_counts[frame_id] = self.rx_counts.get(frame_id, 0) + 1
        tracker = self.trackers.get(frame_id)
        if tracker is not None:
            tracker.add(stamp)
        if self.first_rx_t is None:
            self.first_rx_t = stamp

        if self.csv_handle is not None:
            previous = self.last_stamp.get(frame_id)
            gap_ms = (stamp - previous) * 1000.0 if previous is not None else 0.0
            self.csv_handle.write("%.6f,rx,0x%02X,%d,%.3f\n"
                                  % (stamp - self.t0, frame_id, len(payload), gap_ms))
        self.last_stamp[frame_id] = stamp

        if frame_id == ID_GIMBAL_FEEDBACK:
            info = decode_gimbal_feedback(payload)
            if info is None:
                self.bad_payload += 1
                return
            self.last_feedback = info
            mode = info["gimbal_mode"]
            self.gimbal_modes[mode] = self.gimbal_modes.get(mode, 0) + 1
            yaw = info["yaw_deg"]
            if self.prev_yaw_deg is not None:
                step = abs(yaw - self.prev_yaw_deg)
                if step > self.max_yaw_step_deg:
                    self.max_yaw_step_deg = step
            else:
                self.yaw_first = yaw
            self.prev_yaw_deg = yaw
            self.yaw_last = yaw
        elif frame_id == ID_SHOOT_STATUS:
            info = decode_shoot_status(payload)
            if info is None:
                self.bad_payload += 1
                return
            self.last_shoot = info
            key = (info["can_fire"], info["reject_reason"], info["launcher_state"])
            self.shoot_variants[key] = self.shoot_variants.get(key, 0) + 1
        elif frame_id not in ID_NAMES:
            self.unknown_ids[frame_id] = self.unknown_ids.get(frame_id, 0) + 1

    # ── 发帧 ────────────────────────────────────────────────────────────────
    def _send_vision(self, fd):
        args = self.args
        feedback = self.last_feedback
        mode = args.vision_mode
        if feedback is None and args.yaw_deg is None and args.pitch_deg is None:
            # 没有反馈就绝不凭空下发控制角，避免一上车就把云台拽到 0°。
            mode = 0

        if self._cmd_yaw_deg is None:
            self._cmd_yaw_deg = feedback["yaw_deg"] if feedback else 0.0
            self._cmd_pitch_deg = feedback["pitch_deg"] if feedback else 0.0

        if args.yaw_deg is not None:
            desired_yaw = args.yaw_deg
        elif feedback is not None:
            desired_yaw = feedback["yaw_deg"]      # 跟随实际角度 = 原地保持
        else:
            desired_yaw = self._cmd_yaw_deg

        if args.pitch_deg is not None:
            desired_pitch = args.pitch_deg
        elif feedback is not None:
            desired_pitch = feedback["pitch_deg"]
        else:
            desired_pitch = self._cmd_pitch_deg

        now = time.monotonic()
        dt = 0.0 if self._last_vision_send is None else max(0.0, now - self._last_vision_send)
        self._last_vision_send = now
        max_step = args.ramp_deg_s * dt
        self._cmd_yaw_deg = step_towards(self._cmd_yaw_deg, desired_yaw, max_step)
        self._cmd_pitch_deg = step_towards(self._cmd_pitch_deg, desired_pitch, max_step)

        frame = encode_vision_command(
            mode,
            int(round(self._cmd_yaw_deg * 1000.0)),
            0,
            0,
            int(round(self._cmd_pitch_deg * 1000.0)))
        ok = write_all(fd, frame)
        if ok:
            self.tx_counts[ID_VISION_COMMAND] = \
                self.tx_counts.get(ID_VISION_COMMAND, 0) + 1
        else:
            self.tx_failures += 1
        if self.csv_handle is not None:
            self.csv_handle.write("%.6f,%s,0x%02X,%d,%.3f\n"
                                  % (now - self.t0, "tx", ID_VISION_COMMAND,
                                     len(frame), 0.0))
        return ok


    # ── 报告 ────────────────────────────────────────────────────────────────
    def report(self, mcu):
        gimbal = self.trackers[ID_GIMBAL_FEEDBACK].summary()
        shoot = self.trackers[ID_SHOOT_STATUS].summary()
        stats = self.parser.stats()
        duration = (self.t1 - self.t0) if (self.t0 and self.t1) else 0.0

        print()
        print("=" * 72)
        print("H723 USB-CDC 链路测量结果")
        print("=" * 72)
        print("端口 %s   时长 %.2f s   收到 %d 字节"
              % (self.args.port, duration, self.rx_bytes))
        print("模式 0x22=%s(%.1f Hz) 0x12=%.1f Hz 断开 %d 次 重连 %d 次"
              % ({0: "idle", 1: "aim"}.get(self.args.vision_mode, "?"),
                 self.args.send_vision_hz, self.args.send_chassis_hz,
                 self.disconnects, self.reconnects))
        print()
        print("-- 上行（H723 -> PC）--")
        self._print_rx_line("0x23 云台反馈", gimbal, 100.0)
        self._print_rx_line("0x24 发射状态", shoot, 10.0)
        others = {fid: count for fid, count in self.rx_counts.items()
                  if fid not in (ID_GIMBAL_FEEDBACK, ID_SHOOT_STATUS)}
        if others:
            print("  其他 ID: %s" % ", ".join(
                "0x%02X=%d" % item for item in sorted(others.items())))
        print()
        print("-- 下行（PC -> H723）--")
        for frame_id in (ID_VISION_COMMAND, ID_CHASSIS_COMMAND):
            print("  0x%02X 已写出 %d 帧"
                  % (frame_id, self.tx_counts.get(frame_id, 0)))
        print("  写失败 %d 次" % self.tx_failures)
        print()
        print("-- 解析错误 --")
        print("  SC 校验错 %d   长度错 %d   地址错 %d   丢弃字节 %d   负载非法 %d"
              % (stats["checksum_errors"], stats["length_errors"],
                 stats["address_errors"], stats["discarded_bytes"],
                 self.bad_payload))
        if self.unknown_ids:
            print("  未知 ID: %s" % ", ".join(
                "0x%02X=%d" % item for item in sorted(self.unknown_ids.items())))
        print()
        print("-- 0x23 内容 --")
        if self.last_feedback is not None:
            info = self.last_feedback
            print("  最新 yaw=%.2f° pitch=%.2f° yaw_vel=%.1f°/s mode=%s"
                  % (info["yaw_deg"], info["pitch_deg"], info["yaw_vel_dps"],
                     GIMBAL_MODE_NAMES.get(info["gimbal_mode"], info["gimbal_mode"])))
            print("  相邻帧最大 yaw 跳变 %.2f°（10 ms 内）" % self.max_yaw_step_deg)
            if self.yaw_first is not None and self.yaw_last is not None:
                print("  yaw 首尾 %.2f° → %.2f°（连续累计，允许超过 ±360°）"
                      % (self.yaw_first, self.yaw_last))
            if self.gimbal_modes:
                print("  mode 分布: %s" % ", ".join(
                    "%s:%d" % (GIMBAL_MODE_NAMES.get(k, k), v)
                    for k, v in sorted(self.gimbal_modes.items())))
        else:
            print("  未收到任何 0x23")
        print()
        print("-- 0x24 内容 --")
        if self.last_shoot is not None:
            info = self.last_shoot
            print("  can_fire=%d reject=%s launcher=%s bullet_speed=%d mm/s"
                  % (info["can_fire"],
                     REJECT_NAMES.get(info["reject_reason"], info["reject_reason"]),
                     LAUNCHER_NAMES.get(info["launcher_state"],
                                        info["launcher_state"]),
                     info["bullet_speed_mmps"]))
        else:
            print("  未收到任何 0x24")

        if len(self.phase_records) > 1:
            print()
            print("-- 压力分档 --")
            print("  %-16s %8s %8s %8s %8s %8s %8s"
                  % ("档位", "发送", "收0x23", "实测Hz", "p95ms", "最大空档",
                     "估算丢帧"))
            for record in self.phase_records:
                values = sorted(record["intervals"])
                p95 = values[min(len(values) - 1, int(0.95 * (len(values) - 1)))] \
                    if values else 0.0
                print("  %-16s %8d %8d %8.1f %8.2f %8.1f %8d"
                      % (record["label"], record["vision_sent"], record["rx_0x23"],
                         (record["rx_0x23"] - 1) / record["seconds"]
                         if record["rx_0x23"] > 1 else 0.0,
                         p95, max(values) if values else 0.0, record["lost"]))

        checks = self._checks(mcu, duration, gimbal, shoot, stats)
        self.last_checks = checks
        print()
        print("=" * 72)
        ok = True
        for name, passed, detail in checks:
            ok = ok and passed
            print("  [%s] %-34s %s" % ("PASS" if passed else "FAIL", name, detail))
        print("=" * 72)
        print("结论: %s" % ("链路合格" if ok else "存在不合格项"))
        return ok

    def _print_rx_line(self, name, summary, expected_hz):
        print("  %-14s %5d 帧  %6.1f Hz (期望 %.0f)  p50=%.2f p95=%.2f p99=%.2f "
              "max=%.1f ms  空档≥2T=%d  估算丢帧=%d (%.2f%%)"
              % (name, summary["count"], summary["hz"], expected_hz,
                 summary["p50_ms"], summary["p95_ms"], summary["p99_ms"],
                 summary["max_gap_ms"], summary["gap_events"],
                 summary["estimated_lost"], summary["lost_pct"]))


    def _checks(self, mcu, duration, gimbal, shoot, stats):
        checks = []
        checks.append(("收到 0x23 反馈", gimbal["count"] > 0,
                       "%d 帧" % gimbal["count"]))
        checks.append(("0x23 帧率 ≈100 Hz", 85.0 <= gimbal["hz"] <= 115.0,
                       "%.1f Hz" % gimbal["hz"]))
        checks.append(("0x23 最大空档 < 150 ms", gimbal["max_gap_ms"] < GIMBAL_STALL_MS,
                       "%.1f ms" % gimbal["max_gap_ms"]))
        checks.append(("0x24 帧率 ≈10 Hz", 8.0 <= shoot["hz"] <= 12.0,
                       "%.1f Hz" % shoot["hz"]))
        checks.append(("0x24 最大空档 < 200 ms", shoot["max_gap_ms"] < SHOOT_STALL_MS,
                       "%.1f ms" % shoot["max_gap_ms"]))
        error_total = (stats["checksum_errors"] + stats["length_errors"] +
                       stats["address_errors"])
        checks.append(("帧解析零错误", error_total == 0,
                       "SC/长度/地址 = %d/%d/%d"
                       % (stats["checksum_errors"], stats["length_errors"],
                          stats["address_errors"])))
        checks.append(("串口写无失败", self.tx_failures == 0,
                       "%d 次" % self.tx_failures))
        checks.append(("无串口断开", self.disconnects == 0,
                       "%d 次" % self.disconnects))
        if mcu is not None:
            checks.extend(self._mcu_checks(mcu, duration, gimbal, shoot))
        return checks

    def _mcu_checks(self, mcu, duration, gimbal, shoot):
        delta = mcu.delta_summary()
        if delta is None:
            return [("H723 日志可用", False,
                     "仅 %d 行 [TRN]，%s"
                     % (len(mcu.samples), mcu.error or "日志端口无输出"))]
        span = max(0.5, delta["span_s"])
        print()
        print("-- H723 侧（UART7 [TRN] 增量，跨度 %.1f s / %d 行，精度 ±1 行）--"
              % (span, delta["lines"]))
        print("  rx帧 %d  0x12 %d  0x22 %d  F0 %d"
              % (delta["rx_frames"], delta["rx_0x12"], delta["rx_0x22"],
                 delta["rx_0xf0"]))
        print("  错误 SC/长度/地址 %d/%d/%d  tx_busy %d  ring_overflow %d"
              % (delta["err_checksum"], delta["err_length"], delta["err_address"],
                 delta["tx_busy"], delta["ring_overflow"]))
        print("  tx 0x23 %d  0x24 %d"
              % (delta["tx_0x23"], delta["tx_0x24"]))

        checks = []
        host_tx_hz = self.tx_counts.get(ID_VISION_COMMAND, 0) / max(1e-9, duration)
        mcu_rx_hz = delta["rx_0x22"] / span
        if host_tx_hz > 0.5:
            loss = max(0.0, 1.0 - mcu_rx_hz / host_tx_hz) * 100.0
            # 日志每行 1 s，做差带 ±1 帧量化误差，阈值随样本量自适应。
            tolerance = 0.5 + 100.0 / max(1.0, mcu_rx_hz * span)
            checks.append(("下行 0x22 到达率", loss <= tolerance,
                           "PC %.1f Hz / H723 %.1f Hz，丢失 %.3f%%（阈值 %.2f%%）"
                           % (host_tx_hz, mcu_rx_hz, loss, tolerance)))
        mcu_tx_hz = delta["tx_0x23"] / span
        if mcu_tx_hz > 0.5:
            loss = max(0.0, 1.0 - gimbal["hz"] / mcu_tx_hz) * 100.0
            tolerance = 0.5 + 100.0 / max(1.0, mcu_tx_hz * span)
            checks.append(("上行 0x23 到达率", loss <= tolerance,
                           "H723 %.1f Hz / PC %.1f Hz，丢失 %.3f%%（阈值 %.2f%%）"
                           % (mcu_tx_hz, gimbal["hz"], loss, tolerance)))
        checks.append(("H723 tx_busy 未增长", delta["tx_busy"] == 0,
                       "增量 %d" % delta["tx_busy"]))
        checks.append(("H723 ring_overflow 未增长", delta["ring_overflow"] == 0,
                       "增量 %d" % delta["ring_overflow"]))
        mcu_error_total = (delta["err_checksum"] + delta["err_length"] +
                           delta["err_address"])
        checks.append(("H723 侧解析零错误", mcu_error_total == 0,
                       "%d/%d/%d" % (delta["err_checksum"], delta["err_length"],
                                     delta["err_address"])))
        return checks



class FakeH723(threading.Thread):
    """自检用：在 PTY 主端冒充 H723，100 Hz 发 0x23、10 Hz 发 0x24。"""

    def __init__(self, master_fd):
        super().__init__(daemon=True)
        self.master_fd = master_fd
        self.received_vision = 0
        self.received_chassis = 0
        self.stop_flag = threading.Event()

    def run(self):
        parser = FrameParser()
        now = time.monotonic()
        next_gimbal = now
        next_shoot = now
        yaw_deg = 0.0
        while not self.stop_flag.is_set():
            readable, _, _ = select.select([self.master_fd], [], [], 0.002)
            if readable:
                try:
                    data = os.read(self.master_fd, 4096)
                except OSError:
                    break
                for frame_id, payload, _ in parser.feed(data, time.monotonic()):
                    if frame_id == ID_VISION_COMMAND and len(payload) == 17:
                        self.received_vision += 1
                    elif frame_id == ID_CHASSIS_COMMAND and len(payload) == 24:
                        self.received_chassis += 1
            now = time.monotonic()
            if now >= next_gimbal:
                next_gimbal += 0.01
                if next_gimbal < now:
                    next_gimbal = now + 0.01
                yaw_deg = (yaw_deg + 0.5) % 360.0
                payload = struct.pack("<B2i8x2i", 1, int(yaw_deg * 1000.0), 5000,
                                      0, 0)
                self._write(encode_frame(ID_GIMBAL_FEEDBACK, payload))
            if now >= next_shoot:
                next_shoot += 0.1
                if next_shoot < now:
                    next_shoot = now + 0.1
                payload = struct.pack("<BBIB", 0, 6, 0, 255)
                self._write(encode_frame(ID_SHOOT_STATUS, payload))

    def _write(self, data):
        try:
            os.write(self.master_fd, data)
        except (BlockingIOError, OSError):
            pass


def self_test():
    if not hasattr(os, "openpty"):
        print("self-test 需要 Linux/Unix PTY", file=sys.stderr)
        return 2

    master_fd, slave_fd = os.openpty()
    os.set_blocking(master_fd, False)
    # 先把从端切到原始模式，避免 ECHO 把主机下行帧回灌成“假上行”。
    attrs = termios.tcgetattr(slave_fd)
    attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                  termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON)
    attrs[1] &= ~termios.OPOST
    attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG)
    termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)
    slave_path = os.ttyname(slave_fd)

    emulator = FakeH723(master_fd)
    emulator.start()
    args = build_args(port=slave_path, duration=3.0, send_vision_hz=200.0,
                      send_chassis_hz=50.0, vision_mode=1)
    probe = LinkProbe(args)
    failures = []
    try:
        probe.run()
        ok = probe.report(None)
    finally:
        emulator.stop_flag.set()
        emulator.join(1.0)
        os.close(master_fd)
        os.close(slave_fd)

    sent_vision = probe.tx_counts.get(ID_VISION_COMMAND, 0)
    if probe.rx_counts.get(ID_GIMBAL_FEEDBACK, 0) < 255:
        failures.append("0x23 收帧不足：%d" % probe.rx_counts.get(ID_GIMBAL_FEEDBACK, 0))
    if probe.rx_counts.get(ID_SHOOT_STATUS, 0) < 25:
        failures.append("0x24 收帧不足：%d" % probe.rx_counts.get(ID_SHOOT_STATUS, 0))
    if emulator.received_vision < sent_vision * 0.95:
        failures.append("下行 0x22 到达 %d / 写出 %d"
                        % (emulator.received_vision, sent_vision))
    if emulator.received_chassis < probe.tx_counts.get(ID_CHASSIS_COMMAND, 0) * 0.95:
        failures.append("下行 0x12 到达 %d / 写出 %d"
                        % (emulator.received_chassis,
                           probe.tx_counts.get(ID_CHASSIS_COMMAND, 0)))
    if not ok:
        failures.append("report() 判定不合格")

    print()
    if failures:
        for item in failures:
            print("[SELFTEST FAIL] %s" % item)
        return 1
    print("[SELFTEST PASS] 0x23=%d 0x24=%d 下行0x22=%d/%d 下行0x12=%d"
          % (probe.rx_counts.get(ID_GIMBAL_FEEDBACK, 0),
             probe.rx_counts.get(ID_SHOOT_STATUS, 0),
             emulator.received_vision, sent_vision, emulator.received_chassis))
    return 0




def default_args():
    return argparse.Namespace(
        port="/dev/ttyACM0",
        baud=115200,
        duration=30.0,
        send_vision_hz=0.0,
        send_chassis_hz=0.0,
        vision_mode=0,
        yaw_deg=None,
        pitch_deg=None,
        ramp_deg_s=10.0,
        stress_start=None,
        stress_end=1000,
        stress_step=100,
        stress_step_seconds=5.0,
        log_port=None,
        log_baud=115200,
        csv=None,
        json=None,
        self_test=False,
    )


def build_args(**overrides):
    args = default_args()
    for key, value in overrides.items():
        if not hasattr(args, key):
            raise AttributeError("unknown arg %s" % key)
        setattr(args, key, value)
    return args


def parse_args(argv=None):
    defaults = default_args()
    parser = argparse.ArgumentParser(
        description="H723 USB-CDC 链路测量（只依赖标准库，不经过 ROS2）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("--port", default=defaults.port, help="H723 USB CDC 设备")
    parser.add_argument("--baud", type=int, default=defaults.baud,
                        help="CDC 波特率占位值")
    parser.add_argument("--duration", type=float, default=defaults.duration,
                        help="测量时长（秒）")
    parser.add_argument("--send-vision-hz", type=float, default=defaults.send_vision_hz,
                        help="0x22 发送频率，0=只收不发")
    parser.add_argument("--send-chassis-hz", type=float, default=defaults.send_chassis_hz,
                        help="0x12 发送频率（内容固定全零），0=不发")
    parser.add_argument("--vision-mode", type=int, choices=(0, 1),
                        default=defaults.vision_mode,
                        help="0=不控制不请求开火；1=控制但不请求开火")
    parser.add_argument("--yaw-deg", type=float, default=None,
                        help="显式目标 yaw（度）；缺省沿用实际反馈角")
    parser.add_argument("--pitch-deg", type=float, default=None,
                        help="显式目标 pitch（度）；缺省沿用实际反馈角")
    parser.add_argument("--ramp-deg-s", type=float, default=defaults.ramp_deg_s,
                        help="目标角限速，避免阶跃")
    parser.add_argument("--stress-start", type=int, default=None,
                        help="压测起始发送频率；设置后忽略 --duration")
    parser.add_argument("--stress-end", type=int, default=defaults.stress_end,
                        help="压测结束发送频率")
    parser.add_argument("--stress-step", type=int, default=defaults.stress_step,
                        help="压测频率步长")
    parser.add_argument("--stress-step-seconds", type=float,
                        default=defaults.stress_step_seconds, help="每档时长")
    parser.add_argument("--log-port", default=None,
                        help="H723 UART7 日志串口（USB-TTL），用于双向对照")
    parser.add_argument("--log-baud", type=int, default=defaults.log_baud)
    parser.add_argument("--csv", default=None, help="逐帧时序 CSV 输出路径")
    parser.add_argument("--json", default=None, help="汇总 JSON 输出路径")
    parser.add_argument("--self-test", action="store_true",
                        help="无硬件自检：在 PTY 上跑假 H723")
    return parser.parse_args(argv)


def validate(args):
    if args.duration <= 0 and args.stress_start is None:
        raise LinkError("--duration 必须为正")
    if args.send_vision_hz < 0 or args.send_chassis_hz < 0:
        raise LinkError("发送频率不能为负")
    if args.ramp_deg_s <= 0:
        raise LinkError("--ramp-deg-s 必须为正")
    if args.stress_start is not None:
        if args.stress_end < args.stress_start:
            raise LinkError("--stress-end 不能小于 --stress-start")
        if args.stress_step <= 0:
            raise LinkError("--stress-step 必须为正")
        if args.stress_step_seconds <= 0:
            raise LinkError("--stress-step-seconds 必须为正")


def main(argv=None):
    args = parse_args(argv)
    if args.self_test:
        return self_test()
    try:
        validate(args)
    except LinkError as exc:
        print("[ERROR] %s" % exc, file=sys.stderr)
        return 2

    if args.vision_mode == 1:
        print("[!] 将下发 mode=1（控制但不请求开火）：请确认无弹、云台已限流，"
              "且没有其他程序占用串口", flush=True)
    if args.send_vision_hz > 0 and args.vision_mode == 0:
        print("[i] 0x22 mode=0：H723 只计数、不执行控制，适合纯链路测量",
              flush=True)

    mcu = None
    if args.log_port:
        mcu = McuLogReader(args.log_port, args.log_baud)
        mcu.start()
        time.sleep(0.2)
        if mcu.error:
            print("[!] 日志口打开失败：%s（继续只测 PC 侧）" % mcu.error, flush=True)
            mcu = None

    probe = LinkProbe(args)
    try:
        probe.run()
    except LinkError as exc:
        print("[ERROR] %s" % exc, file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("\n[!] 手动中断，只输出已完成部分的统计", flush=True)
    finally:
        if mcu is not None:
            time.sleep(0.3)
            mcu.stop()
            mcu.join(1.5)

    if probe.t0 is None:
        return 2
    ok = probe.report(mcu)

    if args.json:
        payload = {
            "port": args.port,
            "duration_s": (probe.t1 - probe.t0) if probe.t1 else 0.0,
            "tx_counts": probe.tx_counts,
            "tx_failures": probe.tx_failures,
            "rx_counts": {("0x%02X" % k): v for k, v in probe.rx_counts.items()},
            "parser": probe.parser.stats(),
            "gimbal": probe.trackers[ID_GIMBAL_FEEDBACK].summary(),
            "shoot": probe.trackers[ID_SHOOT_STATUS].summary(),
            "last_feedback": probe.last_feedback,
            "last_shoot": probe.last_shoot,
            "mcu": mcu.delta_summary() if mcu is not None else None,
            "checks": [{"name": name, "pass": passed, "detail": detail}
                       for name, passed, detail in probe.last_checks],
            "verdict": "pass" if ok else "fail",
        }
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, ensure_ascii=False, indent=2)
        print("JSON 已写入 %s" % args.json)

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

