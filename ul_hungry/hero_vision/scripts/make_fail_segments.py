#!/usr/bin/env python3
"""把 UL 离线测试里 MPC 未收敛的片段裁成独立视频，并叠加逐帧 MPC / 安全门数据。

用途：UL_MPC_SAFETY_REPORT.md §4.3 只给出了失败帧的编号，
      单看数字无法判断"这一段到底发生了什么"。本工具把对应视频帧
      单独导出，并把当帧的参考速度、MPC 结果、下发速度、安全门判定
      直接烧在画面上，便于人工复盘。

输入：<run-dir>/frames.csv（run_ul_offline_link_test.sh 的产物）
      <video>（默认 assets/demo/demo.avi，帧号与 frames.csv 的 frame 列一一对应）

输出：每段一个 .avi（每帧重复 REPEAT 次、25 fps，便于逐帧观察）
      每段一个 _sheet.jpg（联系表，可一眼扫完整段）
      每段一个 .csv（该段关键列）

用法：
  python3 scripts/make_fail_segments.py
  python3 scripts/make_fail_segments.py --run-dir /tmp/ul_offline_link_logs/final
  python3 scripts/make_fail_segments.py --top 5 --pad 6 --out /tmp/seg
"""
import argparse
import csv
import math
import os

import cv2
import numpy as np

LIMIT = 720.0 * math.pi / 180.0  # 12.5664 rad/s，与安全门 yaw_velocity_out_of_range 同源
REPEAT = 5
FPS = 25

C_OK = (0, 200, 0)
C_WARN = (0, 140, 255)
C_BAD = (0, 0, 255)
C_DIM = (150, 150, 150)
C_WHITE = (255, 255, 255)
C_REF = (255, 220, 120)
C_MPC = (120, 255, 120)


def load_rows(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return rows, {int(r['frame']): r for r in rows}


def fail_segments(rows):
    """连续未收敛段（口径与报告一致：has_target=1 且 yaw_ok!=1）。"""
    segs, cur = [], None
    for r in rows:
        bad = r['has_target'] == '1' and r['yaw_ok'] != '1'
        n = int(r['frame'])
        if bad:
            if cur and n == cur[1] + 1:
                cur[1] = n
            else:
                cur = [n, n]
                segs.append(cur)
        else:
            cur = None
    return segs


def fnum(r, k, d=0.0):
    try:
        return float(r[k])
    except (KeyError, TypeError, ValueError):
        return d


def put(img, s, x, y, color, scale=0.9, thick=2):
    cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def panel(img, y0, y1):
    """把 [y0,y1) 横向整行压暗，保留底下画面。"""
    roi = img[y0:y1, :]
    roi[...] = (roi * 0.25).astype(np.uint8)


def annotate(base, r, prev):
    img = base.copy()
    has_t = r['has_target'] == '1'
    yaw_ok = r['yaw_ok'] == '1'
    allow = r['gate_allow'] == '1'
    deg = r['gate_degraded'] == '1'
    ref = fnum(r, 'ref_yaw_vel')
    mpc = fnum(r, 'mpc_yaw_vel')
    cmd = fnum(r, 'cmd_yaw_vel')

    dyaw = float('nan')
    if prev is not None and prev['command_sent'] == '1' and r['command_sent'] == '1':
        dyaw = fnum(r, 'cmd_yaw') - fnum(prev, 'cmd_yaw')

    h, w = img.shape[:2]
    panel(img, 0, 250)
    panel(img, 262, 318)
    cv2.line(img, (0, 251), (w, 251), (90, 90, 90), 1)
    cv2.line(img, (0, 319), (w, 319), (90, 90, 90), 1)

    put(img, '#%03d  t=%.2fs  armors=%s' % (int(r['frame']), fnum(r, 'wall_t'), r['armors']),
        16, 40, C_WHITE, 1.0)

    if not has_t:
        put(img, 'NO TARGET (no_plan)', 16, 84, C_DIM, 1.0)
    elif not yaw_ok:
        put(img, 'YAW MPC NOT CONVERGED  (iter=%s)' % r['yaw_iter'], 16, 84, C_WARN, 1.0)
    else:
        put(img, 'YAW MPC CONVERGED  (iter=%s)' % r['yaw_iter'], 16, 84, C_OK, 1.0)

    if has_t:
        put(img, 'ref_yaw_vel = %+8.3f rad/s' % ref, 16, 128, C_REF, 0.9)
        if yaw_ok:
            put(img, 'mpc_yaw_vel = %+8.3f rad/s' % mpc, 16, 168, C_MPC, 0.9)
        else:
            put(img, 'mpc_yaw_vel = N/A  -> fallback 直接抄 ref', 16, 168, C_WARN, 0.85)
        put(img, 'cmd_yaw_vel = %+8.3f rad/s  (%+.0f deg/s)' % (cmd, cmd * 180 / math.pi),
            16, 212, C_WHITE, 0.9)
    else:
        put(img, 'ref / mpc / cmd = N/A', 16, 150, C_DIM, 0.9)

    if allow and not deg:
        gate, gcol = 'GATE: PASS (MPC)', C_OK
    elif allow and deg:
        gate, gcol = 'GATE: PASS-DEGRADED (track, fire forced off)', (255, 170, 0)
    elif not has_t:
        gate, gcol = 'GATE: no_plan', C_DIM
    else:
        gate, gcol = 'GATE: REJECT  %s' % r['gate_reason_name'], C_BAD
    put(img, gate, 16, 306, gcol, 0.95)

    # 速度条：|cmd| 相对 720 deg/s
    bx, by, bw, bh = 16, h - 96, w - 32, 36
    cv2.rectangle(img, (bx, by), (bx + bw, by + bh), (70, 70, 70), -1)
    frac = min(abs(cmd) / LIMIT, 1.0)
    bcol = C_OK if abs(cmd) <= LIMIT * 0.98 else C_BAD
    cv2.rectangle(img, (bx, by), (bx + int(frac * bw), by + bh), bcol, -1)
    put(img, '|cmd_yaw_vel| = %.2f / %.2f rad/s (720 deg/s)' % (abs(cmd), LIMIT),
        bx + 10, by + 27, C_WHITE, 0.72)

    if dyaw == dyaw:  # 与上一条已下发指令的角度差
        put(img, 'step vs last sent = %+.3f rad (%+.1f deg)' % (dyaw, dyaw * 180 / math.pi),
            bx, by - 14, C_WHITE, 0.8)
    return img


def main():
    ap = argparse.ArgumentParser(description='裁剪 UL 离线测试的 MPC 未收敛片段')
    ap.add_argument('--run-dir', default='/tmp/ul_offline_link_logs/final')
    ap.add_argument('--video', default='assets/demo/demo.avi')
    ap.add_argument('--out', default='/tmp/ul_fail_segments')
    ap.add_argument('--top', type=int, default=3, help='导出最长的几段（0=全部）')
    ap.add_argument('--pad', type=int, default=6, help='前后各多带几帧上下文')
    args = ap.parse_args()

    csv_path = os.path.join(args.run_dir, 'frames.csv')
    if not os.path.isfile(csv_path):
        raise SystemExit('[ERROR] 找不到 %s' % csv_path)
    if not os.path.isfile(args.video):
        raise SystemExit('[ERROR] 找不到视频 %s（请在 hero_vision 目录下运行）' % args.video)

    rows, by_frame = load_rows(csv_path)
    all_segs = fail_segments(rows)
    if not all_segs:
        raise SystemExit('没有未收敛段，无需裁剪')
    segs = sorted(sorted(all_segs, key=lambda s: s[1] - s[0], reverse=True)[:args.top or None])

    os.makedirs(args.out, exist_ok=True)
    need = set()
    for a, b in segs:
        need |= set(range(max(0, a - args.pad), b + args.pad + 1))

    maxf, frames = max(by_frame), {}
    cap = cv2.VideoCapture(args.video)
    i = 0
    while True:
        ok, img = cap.read()
        if not ok or i > maxf:
            break
        if i in need:
            frames[i] = img.copy()
        i += 1
    cap.release()
    print('frames.csv 共 %d 帧，视频读到 %d 帧，捕获 %d 帧' % (len(by_frame), i, len(frames)))
    print('未收敛段 %d 个（共 %d 帧），导出 %d 段：%s' % (
        len(all_segs), sum(b - a + 1 for a, b in all_segs), len(segs),
        ', '.join('%d-%d' % (a, b) for a, b in segs)))

    cols = ['frame', 'wall_t', 'armors', 'has_target', 'yaw_ok', 'yaw_iter', 'yaw_primal',
            'ref_yaw_vel', 'mpc_yaw_vel', 'cmd_yaw', 'cmd_yaw_vel', 'target_yaw',
            'gate_allow', 'gate_degraded', 'gate_continuity', 'gate_reason_name', 'command_sent']

    for a, b in segs:
        lo, hi = max(0, a - args.pad), b + args.pad
        name = 'seg_%03d-%03d' % (a, b)
        vw = cv2.VideoWriter(os.path.join(args.out, name + '.avi'),
                             cv2.VideoWriter_fourcc(*'MJPG'), FPS,
                             (frames[a].shape[1], frames[a].shape[0]))
        imgs = []
        for n in range(lo, hi + 1):
            if n not in frames:
                continue
            out = annotate(frames[n], by_frame[n], by_frame.get(n - 1))
            imgs.append(out)
            for _ in range(REPEAT):
                vw.write(out)
        vw.release()

        cols_n = 4
        rows_n = (len(imgs) + cols_n - 1) // cols_n
        th = [cv2.resize(im, (480, 360)) for im in imgs]
        while len(th) < rows_n * cols_n:
            th.append(np.zeros((360, 480, 3), np.uint8))
        sheet = np.vstack([np.hstack(th[k * cols_n:(k + 1) * cols_n]) for k in range(rows_n)])
        cv2.imwrite(os.path.join(args.out, name + '_sheet.jpg'), sheet)

        with open(os.path.join(args.out, name + '.csv'), 'w') as fo:
            wr = csv.writer(fo)
            wr.writerow(cols)
            for n in range(lo, hi + 1):
                if n in by_frame:
                    wr.writerow([by_frame[n][c] for c in cols])

        print('  %-16s 失败 %2d 帧，导出 %d-%d（%d 帧，%.1fs @%dfps x%d）'
              % (name, b - a + 1, lo, hi, len(imgs), len(imgs) * REPEAT / FPS, FPS, REPEAT))

    print('完成 ->', args.out)


if __name__ == '__main__':
    main()
