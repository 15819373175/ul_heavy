#!/usr/bin/env python3
"""Virtual H723 for UL BCP integration tests.

The simulator never controls real hardware. By default it also reports
``can_fire = false``. Use ``--allow-fire-permit`` only to exercise the host-side
permission path; even then, mode=2 is counted and logged rather than fired.

On Linux this program creates a PTY and prints the slave device that the bridge
should open. ``--self-test`` is platform-independent and does not create a PTY.
"""

import argparse
import dataclasses
import math
import os
import random
import select
import struct
import sys
import time
from typing import Iterable, List, Optional, Tuple


HEAD = 0xFF
ADDRESS = 0x05
ID_CHASSIS_COMMAND_FEEDBACK = 0x10
ID_CHASSIS_ODOMETRY = 0x11
ID_CHASSIS = 0x12
ID_CHASSIS_IMU = 0x13
ID_VISION_COMMAND = 0x22
ID_GIMBAL_FEEDBACK = 0x23
ID_SHOOT_STATUS = 0x24
ID_HEARTBEAT = 0xF0
MAX_PAYLOAD = 64

LAUNCHER_NOT_INSTALLED = 0
LAUNCHER_INSTALLED_UNLOCKED = 1
LAUNCHER_LOCKED_FIRST_SHOT_UNCONFIRMED = 2
LAUNCHER_VALID_FIRST_SHOT_CONFIRMED = 3
LAUNCHER_UNKNOWN_OR_FAULT = 255


def checksums(data: Iterable[int]) -> Tuple[int, int]:
    sum_check = 0
    add_check = 0
    for value in data:
        sum_check = (sum_check + value) & 0xFF
        add_check = (add_check + sum_check) & 0xFF
    return sum_check, add_check


def encode_frame(frame_id: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload is too large")
    frame = bytearray((HEAD, ADDRESS, frame_id, len(payload)))
    frame.extend(payload)
    frame.extend(checksums(frame))
    return bytes(frame)


class StreamParser:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.frames = 0
        self.checksum_errors = 0
        self.length_errors = 0

    def feed(self, data: bytes) -> List[Tuple[int, bytes]]:
        self.buffer.extend(data)
        result = []
        while True:
            try:
                head_index = self.buffer.index(HEAD)
            except ValueError:
                self.buffer.clear()
                break
            if head_index:
                del self.buffer[:head_index]
            if len(self.buffer) < 4:
                break
            if self.buffer[1] != ADDRESS:
                del self.buffer[0]
                continue
            payload_length = self.buffer[3]
            if payload_length > MAX_PAYLOAD:
                self.length_errors += 1
                del self.buffer[0]
                continue
            total_length = 4 + payload_length + 2
            if len(self.buffer) < total_length:
                break
            expected_sc, expected_ac = checksums(self.buffer[:4 + payload_length])
            if (self.buffer[4 + payload_length] != expected_sc or
                    self.buffer[5 + payload_length] != expected_ac):
                self.checksum_errors += 1
                del self.buffer[0]
                continue
            result.append((self.buffer[2], bytes(self.buffer[4:4 + payload_length])))
            self.frames += 1
            del self.buffer[:total_length]
        return result


@dataclasses.dataclass
class ChassisCommand:
    linear_x: float = 0.0
    linear_y: float = 0.0
    linear_z: float = 0.0
    angular_x: float = 0.0
    angular_y: float = 0.0
    angular_z: float = 0.0


@dataclasses.dataclass
class VisionCommand:
    mode: int = 0
    yaw_deg: float = 0.0
    yaw_velocity_deg_s: float = 0.0
    yaw_acceleration_deg_s2: float = 0.0
    pitch_deg: float = 0.0


class VirtualH723:
    """Protocol behavior and simple gimbal dynamics, independent of transport."""

    def __init__(self, allow_fire_permit: bool = False, stage_period: float = 3.0,
                 gimbal_mode: int = 1) -> None:
        self.allow_fire_permit = allow_fire_permit
        self.stage_period = max(stage_period, 0.1)
        self.start_time = time.monotonic()
        self.gimbal_mode = gimbal_mode
        self.last_update = self.start_time
        self.chassis = ChassisCommand()
        self.vision = VisionCommand()
        self.yaw_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_velocity_deg_s = 0.0
        self.yaw_acceleration_deg_s2 = 0.0
        self.chassis_x = 0.0
        self.chassis_y = 0.0
        self.chassis_yaw_rad = 0.0
        self.received_chassis = 0
        self.received_vision = 0
        self.received_heartbeat = 0
        self.received_heartbeat_total = 0
        self.last_heartbeat = 0
        self.fire_requests = 0

    def handle_frame(self, frame_id: int, payload: bytes) -> None:
        if frame_id == ID_CHASSIS:
            if len(payload) != 24:
                return
            raw = struct.unpack("<6i", payload)
            # Undo the original host adapter's y/yaw sign conversion.
            self.chassis = ChassisCommand(
                raw[0] / 10000.0, -raw[1] / 10000.0, raw[2] / 10000.0,
                raw[3] / 10000.0, raw[4] / 10000.0, -raw[5] / 10000.0)
            self.received_chassis += 1
        elif frame_id == ID_VISION_COMMAND:
            if len(payload) != 17:
                return
            mode, yaw, yaw_vel, yaw_acc, pitch = struct.unpack("<B4i", payload)
            self.vision = VisionCommand(
                mode, yaw / 1000.0, yaw_vel / 1000.0,
                yaw_acc / 1000.0, pitch / 1000.0)
            self.received_vision += 1
            if mode == 2:
                self.fire_requests += 1
                print("[virtual_h723] mode=2 fire request observed; no physical firing is possible")
        elif frame_id == ID_HEARTBEAT and len(payload) == 1:
            self.last_heartbeat = payload[0]
            self.received_heartbeat += 1
            self.received_heartbeat_total += 1

    def launcher_state(self, now: Optional[float] = None) -> int:
        if now is None:
            now = time.monotonic()
        stage = int((now - self.start_time) / self.stage_period) % 4
        return (
            LAUNCHER_NOT_INSTALLED,
            LAUNCHER_INSTALLED_UNLOCKED,
            LAUNCHER_LOCKED_FIRST_SHOT_UNCONFIRMED,
            LAUNCHER_VALID_FIRST_SHOT_CONFIRMED,
        )[stage]

    def update(self, now: Optional[float] = None) -> None:
        if now is None:
            now = time.monotonic()
        dt = max(0.0001, min(now - self.last_update, 0.1))
        self.last_update = now
        old_velocity = self.yaw_velocity_deg_s
        self.chassis_x += self.chassis.linear_x * dt
        self.chassis_y += self.chassis.linear_y * dt
        self.chassis_yaw_rad += self.chassis.angular_z * dt

        if self.vision.mode != 0:
            yaw_error = self.vision.yaw_deg - self.yaw_deg
            requested_velocity = self.vision.yaw_velocity_deg_s
            if abs(requested_velocity) < 0.01:
                requested_velocity = max(-180.0, min(180.0, yaw_error * 5.0))
            self.yaw_velocity_deg_s += (
                requested_velocity - self.yaw_velocity_deg_s) * min(1.0, dt * 12.0)
            self.yaw_deg += self.yaw_velocity_deg_s * dt
            pitch_error = self.vision.pitch_deg - self.pitch_deg
            self.pitch_deg += pitch_error * min(1.0, dt * 8.0)
        else:
            self.yaw_velocity_deg_s *= max(0.0, 1.0 - dt * 10.0)

        self.yaw_acceleration_deg_s2 = (self.yaw_velocity_deg_s - old_velocity) / dt

    def chassis_command_feedback_frame(self) -> bytes:
        """0x10 is MCU command information, never asserted as measured velocity."""
        return encode_frame(ID_CHASSIS_COMMAND_FEEDBACK, struct.pack(
            "<3i", int(self.chassis.linear_x * 10000.0),
            int(self.chassis.linear_y * 10000.0),
            int(self.chassis.angular_z * 10000.0)))

    def odometry_frame_provisional(self) -> bytes:
        return encode_frame(ID_CHASSIS_ODOMETRY, struct.pack(
            "<6i", int(self.chassis.linear_x * 10000.0),
            int(self.chassis.linear_y * 10000.0),
            int(self.chassis.angular_z * 10000.0),
            int(self.chassis_x * 10000.0), int(self.chassis_y * 10000.0),
            int(self.chassis_yaw_rad * 10000.0)))

    def chassis_imu_frame(self) -> bytes:
        # Euler is degree*10000; gyro is already rad/s*10000; accel is m/s^2*10000.
        yaw_deg = math.degrees(self.chassis_yaw_rad)
        return encode_frame(ID_CHASSIS_IMU, struct.pack(
            "<9i", int(yaw_deg * 10000.0), 0, 0, 0, 0,
            int(self.chassis.angular_z * 10000.0), 0, 0, 98100))

    def heartbeat_frame(self) -> bytes:
        return encode_frame(ID_HEARTBEAT, bytes((self.last_heartbeat,)))

    def gimbal_frame(self) -> bytes:
        payload = struct.pack(
            "<B2i8x2i",
            self.gimbal_mode,
            int(self.yaw_deg * 1000.0),
            int(self.pitch_deg * 1000.0),
            int(self.yaw_velocity_deg_s * 1000.0),
            int(self.yaw_acceleration_deg_s2 * 1000.0),
        )
        return encode_frame(ID_GIMBAL_FEEDBACK, payload)

    def shoot_status_frame(self, now: Optional[float] = None) -> bytes:
        stage = self.launcher_state(now)
        stage_allows_request = stage in (
            LAUNCHER_LOCKED_FIRST_SHOT_UNCONFIRMED,
            LAUNCHER_VALID_FIRST_SHOT_CONFIRMED,
        )
        can_fire = self.allow_fire_permit and stage_allows_request
        reject_reason = 0 if can_fire else 1
        # Before an official measured speed is available, zero deliberately asks
        # the host to use its explicitly configured planning fallback.
        bullet_speed_mmps = 0
        payload = struct.pack(
            "<BBIB", int(can_fire), reject_reason, bullet_speed_mmps, stage)
        return encode_frame(ID_SHOOT_STATUS, payload)


def maybe_corrupt(frame: bytes, corruption_rate: float) -> bytes:
    if corruption_rate <= 0.0 or random.random() >= corruption_rate:
        return frame
    damaged = bytearray(frame)
    damaged[-1] ^= 0x01  # Corrupt AC while preserving the payload.
    return bytes(damaged)


def self_test() -> int:
    parser = StreamParser()
    sim = VirtualH723(allow_fire_permit=True, stage_period=1.0)

    chassis_payload = struct.pack("<6i", 1000, -2000, 3000, 4000, 5000, -6000)
    vision_payload = struct.pack("<B4i", 2, 720000, 90000, -180000, -12500)
    stream = b"noise" + encode_frame(ID_CHASSIS, chassis_payload) + encode_frame(
        ID_VISION_COMMAND, vision_payload)
    decoded = []
    for offset in range(0, len(stream), 3):
        decoded.extend(parser.feed(stream[offset:offset + 3]))
    for frame_id, payload in decoded:
        sim.handle_frame(frame_id, payload)

    assert sim.received_chassis == 1
    assert sim.received_vision == 1
    assert sim.fire_requests == 1
    assert math.isclose(sim.chassis.linear_y, 0.2)
    assert math.isclose(sim.vision.yaw_deg, 720.0)

    sim.handle_frame(ID_HEARTBEAT, b"\x01")
    assert sim.received_heartbeat == 1
    auxiliary = StreamParser().feed(
        sim.chassis_command_feedback_frame() + sim.odometry_frame_provisional() +
        sim.chassis_imu_frame() + sim.heartbeat_frame())
    assert [item[0] for item in auxiliary] == [
        ID_CHASSIS_COMMAND_FEEDBACK, ID_CHASSIS_ODOMETRY, ID_CHASSIS_IMU, ID_HEARTBEAT]
    assert [len(item[1]) for item in auxiliary] == [12, 24, 36, 1]

    feedback_parser = StreamParser()
    feedback = feedback_parser.feed(sim.gimbal_frame())
    assert len(feedback) == 1 and feedback[0][0] == ID_GIMBAL_FEEDBACK
    assert len(feedback[0][1]) == 25

    # Locked but first shot unconfirmed must be permitted when all other gates pass.
    locked_time = sim.start_time + 2.1
    status = feedback_parser.feed(sim.shoot_status_frame(locked_time))
    assert len(status) == 1 and status[0][0] == ID_SHOOT_STATUS
    can_fire, _, _, launcher_state = struct.unpack("<BBIB", status[0][1])
    assert can_fire == 1
    assert launcher_state == LAUNCHER_LOCKED_FIRST_SHOT_UNCONFIRMED

    bad = bytearray(sim.gimbal_frame())
    bad[-1] ^= 1
    assert feedback_parser.feed(bytes(bad)) == []
    assert feedback_parser.checksum_errors == 1
    print("virtual_h723 self-test passed")
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--feedback-rate", type=float, default=100.0)
    parser.add_argument("--drop-rate", type=float, default=0.0)
    parser.add_argument("--corrupt-rate", type=float, default=0.0)
    parser.add_argument("--silence-every", type=float, default=0.0,
                        help="periodically stop feedback to simulate interruption")
    parser.add_argument("--silence-duration", type=float, default=1.0)
    parser.add_argument("--stage-period", type=float, default=3.0)
    parser.add_argument("--gimbal-mode", type=int, choices=(0, 1, 2, 3), default=1,
                        help="0x23 mode feedback; default 1 starts hero auto-aim")
    parser.add_argument("--allow-fire-permit", action="store_true",
                        help="report can_fire in locked states; still never fires hardware")
    parser.add_argument("--symlink", default="",
                        help="optional stable symlink, e.g. /tmp/ul_h723")
    parser.add_argument("--stats-interval", type=float, default=0.0,
                        help="print a machine-parsable counter line every N seconds "
                             "(0 disables; useful for offline integration tests)")
    return parser.parse_args()


def run_pty(args: argparse.Namespace) -> int:
    if os.name != "posix" or not hasattr(os, "openpty"):
        print("PTY mode requires Linux/Unix; use --self-test on this platform", file=sys.stderr)
        return 2

    master_fd, slave_fd = os.openpty()
    slave_name = os.ttyname(slave_fd)
    os.set_blocking(master_fd, False)
    created_symlink = ""
    if args.symlink:
        if os.path.lexists(args.symlink):
            if not os.path.islink(args.symlink):
                raise RuntimeError("refusing to replace non-symlink path: " + args.symlink)
            os.unlink(args.symlink)
        os.symlink(slave_name, args.symlink)
        created_symlink = args.symlink

    print("[virtual_h723] PTY slave:", slave_name, flush=True)
    if created_symlink:
        print("[virtual_h723] stable link:", created_symlink, flush=True)
    print("[virtual_h723] provisional 0x24 enabled; real hardware fire is impossible", flush=True)
    print("[virtual_h723] fire permit reporting:", args.allow_fire_permit, flush=True)

    parser = StreamParser()
    sim = VirtualH723(args.allow_fire_permit, args.stage_period, args.gimbal_mode)
    period = 1.0 / max(args.feedback_rate, 1.0)
    next_feedback = time.monotonic()
    next_status = next_feedback
    next_chassis_feedback = next_feedback
    next_stats = next_feedback

    try:
        while True:
            now = time.monotonic()
            readable, _, _ = select.select([master_fd], [], [], min(period, 0.01))
            if readable:
                try:
                    data = os.read(master_fd, 4096)
                except BlockingIOError:
                    data = b""
                for frame_id, payload in parser.feed(data):
                    sim.handle_frame(frame_id, payload)

            sim.update(now)
            if args.stats_interval > 0.0 and now >= next_stats:
                next_stats = now + args.stats_interval
                print(
                    "[virtual_h723][stats] rx_vision={} rx_chassis={} rx_heartbeat={} "
                    "fire_requests={} yaw_deg={:.4f} pitch_deg={:.4f}".format(
                        sim.received_vision, sim.received_chassis,
                        sim.received_heartbeat_total, sim.fire_requests,
                        sim.yaw_deg, sim.pitch_deg), flush=True)
            silent = False
            if args.silence_every > 0.0:
                phase = (now - sim.start_time) % args.silence_every
                silent = phase < args.silence_duration

            if now >= next_feedback:
                next_feedback += period
                # 落后时直接对齐到当前时刻，不补发历史帧，
                # 否则输入繁忙（命令 + 心跳）时循环加快会造成 0x23 突发超发。
                if next_feedback < now:
                    next_feedback = now + period
                if not silent and random.random() >= args.drop_rate:
                    os.write(master_fd, maybe_corrupt(sim.gimbal_frame(), args.corrupt_rate))
            if now >= next_status:
                next_status += 0.1
                if next_status < now:
                    next_status = now + 0.1
                if not silent and random.random() >= args.drop_rate:
                    os.write(master_fd, maybe_corrupt(sim.shoot_status_frame(now), args.corrupt_rate))
            if now >= next_chassis_feedback:
                next_chassis_feedback += 0.02
                if not silent and random.random() >= args.drop_rate:
                    frames = (
                        sim.chassis_command_feedback_frame() +
                        sim.odometry_frame_provisional() + sim.chassis_imu_frame())
                    os.write(master_fd, maybe_corrupt(frames, args.corrupt_rate))
            if sim.received_heartbeat:
                os.write(master_fd, sim.heartbeat_frame())
                sim.received_heartbeat = 0
    except KeyboardInterrupt:
        print("\n[virtual_h723] stopped")
    finally:
        os.close(master_fd)
        os.close(slave_fd)
        if created_symlink and os.path.islink(created_symlink):
            os.unlink(created_symlink)
    return 0


def main() -> int:
    args = parse_args()
    if args.self_test:
        return self_test()
    return run_pty(args)


if __name__ == "__main__":
    sys.exit(main())
