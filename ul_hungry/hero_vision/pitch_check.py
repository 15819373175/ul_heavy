#!/usr/bin/env python3
"""只读检查 standard_mpc_ul 的运行目录。只用 Python 3 标准库，不连接设备。
python3 pitch_check.py runs/某次运行目录
省略路径时读取 ./runs 下最近一次含非空 telemetry.jsonl 的运行。
"""
import argparse
import json
import math
from pathlib import Path

def load(p):
    rows, bad = [], 0
    if not p.is_file():
        print('未找到', p)
        return rows
    with p.open(encoding='utf-8') as f:
        for line in f:
            try:
                r = json.loads(line)
                if not isinstance(r,dict): raise ValueError
                rows.append(r)
            except ValueError:
                bad += 1
    if bad: print(p.name, '跳过损坏行',bad)
    return rows

def t(r):
    if 't_rel_s' in r: return r['t_rel_s']
    if 't_mono_ns' in r: return r['t_mono_ns']*1e-9
    return r.get('t')

def flag(r,key):
    return '1' if r.get(key)==1 else '0' if r.get(key)==0 else '?'

def ratio(rows,key,want=1):
    valid=[r for r in rows if r.get(key) in (0,1)]
    n=len(valid)
    k=sum(r[key]==want for r in valid)
    return f'{k}/{n} ({100*k/n:.2f}%)' if n else '无样本'

def angle(r,k):
    a=r.get(k)
    if isinstance(a,(float,int)) and math.isfinite(a): return math.degrees(a)

def valid(r):
    return all(r.get(k)==1 for k in ('alive','has_target','control','safety_allow_control','solver_invoked'))

def pairs(rows):
    for a,b in zip(rows,rows[1:]):
        if t(a) is None or t(b) is None: continue
        dt=t(b)-t(a)
        if 0<dt<=.15: yield a,b,dt

def rate(rows,key,ok,label):
    speeds=[]
    for a,b,dt in pairs(rows):
        if not ok(a) or not ok(b): continue
        v,w=angle(a,key),angle(b,key)
        if None not in (v,w): speeds.append(abs(w-v)/dt)
    if not speeds:
        print(label,'无有效相邻样本')
        return
    speeds.sort()
    print(label,'相邻对',len(speeds),'  P95 / P99 / 最大 (°/s)',
          ' / '.join(f'{speeds[math.ceil(q*len(speeds))-1]:.2f}' for q in (.95,.99,1)))

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run',type=Path,nargs='?')
    p=ap.parse_args().run
    if p is None:
        files=[x for x in Path('runs').glob('*/logs/telemetry.jsonl') if x.stat().st_size]
        if not files: ap.error('请指定运行目录，或在含 runs 的目录中执行')
        p=max(files,key=lambda x:x.stat().st_mtime).parent
    if p.name=='telemetry.jsonl': p=p.parent
    if (p/'logs').is_dir(): p=p/'logs'
    print('读取',p.resolve())
    rows=load(p/'telemetry.jsonl')
    if not rows: ap.error('缺少有效的规划遥测，无法统计 MPC')
    m=[r for r in rows if r.get('trajectory_planner_type',0)==0 and r.get('solver_invoked')==1]
    print('遥测行',len(rows),'实际调用 MPC',len(m),'反馈在线',ratio(rows,'alive'))
    print('Pitch 未收敛',ratio(m,'mpc_pitch_ok',0),'  Yaw 未收敛',ratio(m,'mpc_yaw_ok',0))
    print('未调用求解器且目标角和规划角都为零的行',sum(r.get('solver_invoked')==0 and r.get('target_pitch')==r.get('plan_pitch')==0 for r in rows))
    print('以下按各自原始时间戳差分，略过非正或超过 150 ms 的间隔。各流未做时间对齐。')
    rate(rows,'plan_pitch',lambda r: True,'规划角（含无效行）')
    rate(rows,'plan_pitch',valid,'规划角（连续有效）')
    tx=load(p/'0x22_tx.jsonl')
    rx=load(p/'0x23_rx.jsonl')
    rate(tx,'pitch_rad',lambda r:r.get('vision_mode') in (1,2),'客户端 TX（排除 IDLE）')
    print('RX 反馈被接受',ratio(rx,'accepted'))
    rate(rx,'pitch_rad',lambda r:r.get('accepted')==1,'RX 角度差分（已接受）')
    jumps=[]
    for i,(a,b,dt) in enumerate(pairs(rows)):
        ds=[]
        for key in ('target_pitch','plan_pitch'):
            y,z=angle(a,key),angle(b,key)
            if None in (y,z): break
            ds.append(z-y)
        if len(ds)==2: jumps.append((max(map(abs,ds)),i,a,b,dt,ds))
    print('最大相邻跳变，角度单位 °。状态位按顺序为 在线/有目标/控制/安全允许控制/调用求解器/Pitch收敛，? 表示缺字段')
    def state(r):return ''.join(flag(r,k) for k in ('alive','has_target','control','safety_allow_control','solver_invoked','mpc_pitch_ok'))
    for group,seq in [('全部',jumps),('连续有效',[j for j in jumps if valid(j[2]) and valid(j[3])])]:
        print(group,'  时间(s) | dt(ms) | 绿线变化 | 红线变化 | 状态 | 相机帧 | 板索引')
        for _,i,a,b,dt,(g,r) in sorted(seq,key=lambda j:-j[0])[:6]:
            def change(k): return str(a.get(k,'?'))+'→'+str(b.get(k,'?'))
            print(f'{t(b):10.4f}  {dt*1000:6.1f}  {g:+8.3f}  {r:+8.3f}  {state(a)}→{state(b)}  {change("camera_frame_id")}  {change("armor_id")}')
if __name__=='__main__':main()
