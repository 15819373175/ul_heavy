import json,sys,cv2,numpy as np
from pathlib import Path
p=Path(sys.argv[1])
rows=list(map(json.loads,(p/'logs/telemetry.jsonl').open()))
idx=(p/'video.txt').read_text().splitlines()[1:]
cap=cv2.VideoCapture(str(p/'video.avi'))
assert cap.isOpened() and rows and len(rows)==len(idx)
assert not (p/'logs/0x22_tx.jsonl').stat().st_size
pn=u=online=0
for i,(r,line) in enumerate(zip(rows,idx)):
 assert [i,r['camera_frame_id'],r['t_mono_ns']]==list(map(int,line.split()[:3]))
 assert r['video_index']==i and cap.grab()
 online+=int(r.get('online',False))
 for o in r['pnp']:
  if not o['ok']:continue
  d=np.array(o['corners_px'])-np.array(o['reprojected_px'])
  assert d.shape==(4,2) and abs(np.sqrt((d*d).sum()/4)-o['rms_px'])<1e-3
  pn+=1
 for e in r['updates']:
  a=np.array(e['innovation'])
  assert len(e['post_x'])==11 and len(e['prior_x'])==11
  assert np.isclose(e['nis_prior'],a@np.linalg.solve(e['S'],a))
  assert 0<=e['pnp_index']<len(r['pnp'])
  u+=1
assert not cap.grab()
cap.release()
print('CHECK frames=%d pnp=%d updates=%d online_frames=%d skipped_ids=%d'%(len(rows),pn,u,online,sum(max(0,b['camera_frame_id']-a['camera_frame_id']-1) for a,b in zip(rows,rows[1:]))))
if 'selftest' in p.parts:
 assert len(rows)==pn==12 and u==11
else:
 if not online: print('WARNING no live feedback - check ROS2 bridge')
 if not u: print('WARNING no EKF updates - check blue plate visibility')
 if not pn or not u or not online: sys.exit(3)
print('PASS: video index, frame log, reprojection and NIS')
