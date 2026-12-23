#!/usr/bin/env python3
"""把 standard_mpc_ul 某次运行目录里的原始日志转换成 PlotJuggler 数据。

生成:
  <run_dir>/plotjuggler.csv   可直接用 PlotJuggler 打开的时间序列
  <run_dir>/events.csv        模式 / reject_reason / can_fire 变化表

可选 --udp: 按原始时间轴把同一份数据通过 UDP 9870 重放给 PlotJuggler，
对应 PlotJuggler 的 Streaming -> UDP Server。关闭 PlotJuggler 后原始
jsonl 日志仍然保留，随时可以再次执行本脚本回放。
"""
import argparse
import csv
import json
import socket
import sys
import time
from pathlib import Path

NUMERIC_KEYS = {
    "0x22_tx": {
        "/tx_0x22_interval_ms": "interval_ms",
        "/tx_0x22_mode": "vision_mode",
        "/tx_0x22_yaw_rad": "yaw_rad",
        "/tx_0x22_yaw_deg": "yaw_deg",
        "/tx_0x22_yaw_velocity_rad_s": "yaw_velocity_rad_s",
        "/tx_0x22_yaw_acceleration_rad_s2": "yaw_acceleration_rad_s2",
        "/tx_0x22_pitch_rad": "pitch_rad",
        "/tx_0x22_pitch_deg": "pitch_deg",
        "/tx_0x22_spin": "spin_target",
        "/tx_0x22_can_fire": "can_fire_snapshot",
        "/tx_0x22_frame_id": "frame_id",
    },
    "0x23_rx": {
        "/rx_0x23_interval_ms": "interval_ms",
        "/gimbal_mode_raw": "gimbal_mode",
        "/gimbal_yaw": "yaw_rad",
        "/gimbal_pitch": "pitch_rad",
        "/gimbal_yaw_vel": "yaw_velocity_rad_s",
        "/gimbal_yaw_acc": "yaw_acceleration_rad_s2",
        "/rx_0x23_yaw_rad": "yaw_rad",
        "/rx_0x23_pitch_rad": "pitch_rad",
        "/rx_0x23_yaw_velocity_rad_s": "yaw_velocity_rad_s",
        "/rx_0x23_yaw_acceleration_rad_s2": "yaw_acceleration_rad_s2",
        "/rx_0x23_accepted": "accepted",
        "/rx_0x23_frame_id": "frame_id",
    },
    "0x24_rx": {
        "/rx_0x24_interval_ms": "interval_ms",
        "/shoot_trusted": "trusted",
        "/shoot_can_fire": "can_fire",
        "/shoot_reject_reason": "reject_reason_raw",
        "/shoot_bullet_speed_mmps": "bullet_speed_mmps",
        "/shoot_launcher_state": "launcher_state",
        "/rx_0x24_frame_id": "frame_id",
    },
}


def read_jsonl(path: Path):
    if not path.exists():
        return []
    values = []
    with path.open("r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                values.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return values


def find_run_dir(args):
    if args.run_dir:
        path = Path(args.run_dir)
        if not path.is_dir():
            raise SystemExit(f"运行目录不存在: {path}")
        return path
    root = Path(args.runs_dir)
    if not root.is_dir():
        raise SystemExit(f"runs 目录不存在: {root}")
    dirs = [p for p in root.iterdir() if p.is_dir()]
    if not dirs:
        raise SystemExit(f"runs 目录下没有运行目录: {root}")
    return max(dirs, key=lambda p: p.stat().st_mtime)


def to_number(value):
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    if isinstance(value, (int, float)):
        return float(value)
    return None


def load_merged_rows(run_dir: Path):
    logs = run_dir / "logs"
    events = []
    for event_name, filename in (
        ("telemetry", "telemetry.jsonl"),
        ("0x22_tx", "0x22_tx.jsonl"),
        ("0x23_rx", "0x23_rx.jsonl"),
        ("0x24_rx", "0x24_rx.jsonl"),
    ):
        for item in read_jsonl(logs / filename):
            t = item.get("t_rel_s")
            if t is None:
                t = item.get("t")
            if not isinstance(t, (int, float)):
                continue
            events.append((float(t), event_name, item))

    events.sort(key=lambda x: x[0])
    state = {}
    rows = []
    prev = {
        "vision_mode": None,
        "gimbal_mode": None,
        "reject_reason": None,
        "can_fire": None,
    }

    def apply(event_name, item):
        if event_name == "telemetry":
            for key, value in item.items():
                if key in ("t", "t_rel_s", "t_mono_ns"):
                    continue
                num = to_number(value)
                if num is not None:
                    state[f"/{key}"] = num
            return
        mapping = NUMERIC_KEYS[event_name]
        for out_key, src_key in mapping.items():
            if src_key in item:
                num = to_number(item[src_key])
                if num is not None:
                    state[out_key] = num

        if event_name == "0x22_tx":
            mode = item.get("vision_mode")
            state["/vision_mode_change_event"] = (
                1.0 if prev["vision_mode"] is not None and mode != prev["vision_mode"] else 0.0
            )
            prev["vision_mode"] = mode
        elif event_name == "0x23_rx":
            mode = item.get("gimbal_mode")
            state["/gimbal_mode_change_event"] = (
                1.0 if prev["gimbal_mode"] is not None and mode != prev["gimbal_mode"] else 0.0
            )
            prev["gimbal_mode"] = mode
        elif event_name == "0x24_rx":
            reject = item.get("reject_reason_raw")
            state["/reject_reason_change_event"] = (
                1.0 if prev["reject_reason"] is not None and reject != prev["reject_reason"] else 0.0
            )
            prev["reject_reason"] = reject
            can_fire = item.get("can_fire")
            state["/can_fire_change_event"] = (
                1.0 if prev["can_fire"] is not None and can_fire != prev["can_fire"] else 0.0
            )
            prev["can_fire"] = can_fire

    index = 0
    while index < len(events):
        t = events[index][0]
        same_time = []
        while index < len(events) and abs(events[index][0] - t) <= 1e-9:
            same_time.append(events[index])
            index += 1
        for _, event_name, item in same_time:
            apply(event_name, item)
        row = {"time": t}
        row.update(state)
        rows.append(row)

    return rows


def write_csv(rows, path: Path):
    if not rows:
        path.write_text("", encoding="utf-8")
        return 0
    columns = []
    seen = set()
    for row in rows:
        for key in row:
            if key not in seen:
                seen.add(key)
                columns.append(key)
    if "time" in columns:
        columns.remove("time")
        columns.insert(0, "time")
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)
    return len(rows)


def write_events_csv(run_dir: Path):
    items = read_jsonl(run_dir / "logs" / "events.jsonl")
    if not items:
        return 0
    keys = ["time"]
    seen = {"time"}
    for item in items:
        for key in item:
            if key == "t_rel_s":
                out_key = "time"
            elif key == "t_mono_ns":
                continue
            elif key == "event":
                out_key = "event"
            else:
                out_key = key
            if out_key not in seen:
                seen.add(out_key)
                keys.append(out_key)
    out_path = run_dir / "events.csv"
    with out_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        writer.writeheader()
        for item in items:
            row = {}
            for key, value in item.items():
                if key == "t_rel_s":
                    row["time"] = value
                elif key == "t_mono_ns":
                    continue
                elif key == "event":
                    row["event"] = value
                else:
                    row[key] = value
            writer.writerow(row)
    return len(items)


def replay_udp(rows, host, port, speed):
    if not rows:
        return
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    first_t = rows[0]["time"]
    last_t = first_t
    started = time.monotonic()
    for row in rows:
        rel = row["time"] - first_t
        if speed > 0.0:
            target = started + rel / speed
            wait = target - time.monotonic()
            if wait > 0.0:
                time.sleep(wait)
        payload = {}
        for key, value in row.items():
            if key == "time":
                continue
            payload[key.lstrip("/")] = value
        payload["t"] = row["time"]
        sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), (host, port))
        last_t = row["time"]
    sock.close()
    print(f"[replay] UDP 完成: {len(rows)} 帧, 时间跨度 {last_t - first_t:.3f} s -> {host}:{port}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", nargs="?", help="运行目录；省略时配合 --latest 使用")
    parser.add_argument("--runs-dir", default="runs", help="runs 根目录（默认 runs）")
    parser.add_argument("--latest", action="store_true", help="选择最新运行目录")
    parser.add_argument("--no-csv", action="store_true", help="不写 plotjuggler.csv")
    parser.add_argument("--udp", action="store_true", help="按原始时间轴 UDP 重放到 PlotJuggler")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9870)
    parser.add_argument("--speed", type=float, default=1.0, help="UDP 回放倍速，1.0 为原始速度")
    args = parser.parse_args()

    if not args.run_dir and not args.latest:
        args.latest = True
    run_dir = find_run_dir(args)
    rows = load_merged_rows(run_dir)

    if not args.no_csv:
        out_path = run_dir / "plotjuggler.csv"
        count = write_csv(rows, out_path)
        print(f"[replay] run_dir={run_dir}")
        print(f"[replay] CSV: {out_path} ({count} 行)")
        event_count = write_events_csv(run_dir)
        print(f"[replay] 事件表: {run_dir / 'events.csv'} ({event_count} 条)")

    if args.udp:
        replay_udp(rows, args.host, args.port, args.speed)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
