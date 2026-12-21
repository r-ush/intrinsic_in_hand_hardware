"""ROS 2 Humble. Passive single-finger position test. No motor or tare publications."""
import argparse, csv, json, time, math
from datetime import datetime
from pathlib import Path
import numpy as np
from measure_error import Tip, HAND

GRID = [(x,z) for z in (30,20,10) for x in (5,15,25,33)]
ROOT = Path(__file__).resolve().parent / 'error' / 'position_auto' / 'inner_corner_v2'
FIELDS = 'attempt point repeat length_mm height_mm status samples valid dx_mm dy_mm dz_mm mean_mm rmse_mm jitter_mm'.split()

def inner_targets(tip):
    # Inner flat face of the current CAD: 37.75 x 41 mm. Use its actual
    # lower edge, including the small rotation relative to the straight pose.
    tri = tip.tri
    inner = ((tri[:,:,1] - tip.y_mid) * tip.inner > .0155).all(axis=1)
    flat = tri[inner & (np.ptp(tri[:,:,0], axis=1) > .037)]
    corners = np.unique(flat.reshape(-1,3), axis=0)
    if len(corners) != 4 or not np.isclose(np.ptp(corners[:,2]), .041, atol=1e-5):
        raise ValueError('Link 2 안쪽 평면의 CAD 치수를 확인하세요.')
    bottom = corners[np.argsort(corners[:,2])[:2]]
    origin, end = bottom[np.argsort(bottom[:,0])]
    width = np.linalg.norm(end-origin)
    if not np.isclose(width, .03775, atol=1e-5):
        raise ValueError('Link 2 평면 길이가 37.75 mm와 다릅니다.')
    direction = (end-origin)/width
    return [origin + (x*direction + np.array([0.,0.,z]))/1000 for x,z in GRID]


class Test:
    def __init__(self, folder, side):
        self.folder = folder
        folder.mkdir(parents=True,exist_ok=True)
        self.side = side
        self.tip = Tip(side)
        self.targets = inner_targets(self.tip)
        self.path = folder/'trials.csv'
        self.rows = []
        if self.path.exists():
            with self.path.open() as f: self.rows = list(csv.DictReader(f))
        self.i = sum(r['status'] != 'retry' for r in self.rows)
        self.phase = 'release'
        self.low = None
        self.msg = ''
        self.frames = []

    def reference(self, joints):
        return self.tip.now(self.targets[self.i//3], joints)

    def release(self):
        self.phase = 'release'
        self.low = None

    def tick(self,t,load,point,joints):
        if self.i >= 36: return
        if self.phase == 'release':
            if load >= 1: self.low = None
            elif self.low is None: self.low = t
            elif t-self.low >= .55: self.phase = 'ready'
            return
        if self.phase == 'ready':
            if load >= 2:
                self.start = t
                self.phase = 'hold'
                self.frames = []
            return
        if load < 1:
            self.save('retry')
            return
        if t-self.start < .7: return
        p,axes = self.reference(joints)
        est = point if point is not None else np.full(3,np.nan)
        self.frames.append([t-self.start,*(1000*p),*(1000*est),*(1000*(axes@(est-p)))])
        if t-self.start >= 3.7:
            self.save('done' if len(self.frames)>=72 else 'retry')

    def save(self,status):
        n = len(self.rows)+1
        a = np.array(self.frames).reshape(-1,10)
        np.savetxt(self.folder/f'press_{n:03}.csv',a,delimiter=',',fmt='%.6f',comments='',
                   header='time_s,target_x_mm,target_y_mm,target_z_mm,pf_x_mm,pf_y_mm,pf_z_mm,err_length_mm,err_across_mm,err_height_mm')
        e = a[:,7:]
        e = e[np.isfinite(e).all(1)]
        stats = [float('nan')]*6
        if len(e):
            d = np.linalg.norm(e,axis=1)
            stats = [*e.mean(0),d.mean(),np.sqrt(np.mean(d**2)),np.linalg.norm(e.std(0))]
        if status=='done' and not len(e): status='no_estimate'
        k,r = divmod(self.i,3)
        row = dict(zip(FIELDS,[n,k+1,r+1,*GRID[k],status,len(a),len(e),*stats]))
        with self.path.open('a',newline='') as f:
            w = csv.DictWriter(f,FIELDS)
            if not self.rows: w.writeheader()
            w.writerow(row)
        self.rows.append(row)
        if status=='retry':
            self.msg='유지 시간 또는 데이터 부족 · 같은 점 재시도'
        else:
            self.i += 1
            self.msg=f'P{k+1:02}  {r+1}/3  '+(f'평균 {stats[3]:.2f} mm' if len(e) else '추정 실패 기록')
        self.release()
        self.report()

    def report(self):
        done=[r for r in self.rows if r['status']!='retry']
        good=[r for r in done if int(r['valid'])]
        def avg(rs,key):
            return np.mean([float(r[key]) for r in rs]) if rs else np.nan
        lines=[f'{self.side} Link 2 안쪽 · (관절 쪽 모서리부터, 밑면부터) mm · CAD 목표점 기준 3차원 거리 (mm)',
               f'완료 {len(done)}/36   추정값 없는 시행 {len(done)-len(good)}   재시도 {len(self.rows)-len(done)}',
               f"유효 프레임 {sum(int(r['valid']) for r in done)}/{sum(int(r['samples']) for r in done)}",
               '각 시행 동일 가중치 · 유효 추정만 집계 · nan = 데이터 없음']
        for k in range(13):
            rs=[r for r in good if not k or int(r['point'])==k]
            if k and not rs: continue
            rms=np.sqrt(avg([dict(v=float(r['rmse_mm'])**2) for r in rs],'v'))
            b=np.array([[float(r[key]) for key in ('dx_mm','dy_mm','dz_mm')] for r in rs])
            rep=np.linalg.norm(b.std(0,ddof=1)) if k and len(rs)>1 else np.nan
            label=f'P{k:02} {GRID[k-1]}' if k else '전체'
            lines.append(f"{label} n={len(rs)} 평균 {avg(rs,'mean_mm'):.2f}  RMSE {rms:.2f}  흔들림 {avg(rs,'jitter_mm'):.2f}"+(f'  반복 표준편차 {rep:.2f}' if k else ''))
        (self.folder/'summary.txt').write_text('\n'.join(lines)+'\n')
        return lines

def main():
    import tkinter as tk
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import WrenchStamped
    from cff_contact_node import Finger
    ap=argparse.ArgumentParser()
    ap.add_argument('--side',choices=['left','right'],default='right')
    ap.add_argument('--minimal',action='store_true',help='Skip input LPF and sensor calibration')
    ap.add_argument('--new',action='store_true')
    args=ap.parse_args()
    side=args.side
    output = ROOT / "minimal" if args.minimal else ROOT
    folders=sorted(output.glob(side+'_*'))
    folder=folders[-1] if folders and not args.new else output/(side+datetime.now().strftime('_%Y%m%d_%H%M%S'))
    test=Test(folder,side)
    print(folder,flush=True)
    if test.i>=36:
        print(*test.report(),sep='\n')
        print('새 실험은 --new 옵션을 사용하세요.')
        return
    cfg=json.loads((HAND/'hand.json').read_text())
    sensor=cfg['sensors'][side]
    fg=Finger(side,test.tip.f,sensor,1.5,1.)
    if fg.stale: raise SystemExit('표면 지도와 CAD가 다릅니다. mesh_prep.py 확인 필요')
    cal=Path(__file__).resolve().parents[1]/'sensor_calib.json'
    fg.minimal = args.minimal
    if not args.minimal and cal.exists(): fg.calib=json.loads(cal.read_text()).get(side,{})
    root=tk.Tk()
    motors = '·'.join(map(str, sorted(test.tip.f['motor_ids'])))
    mode = 'minimal' if args.minimal else 'standard'
    root.title(f'CFF {mode} | 모터 {motors}번 · {side}_link2 안쪽 평면')
    def label(size):
        w=tk.Label(root,font=('sans',size,'bold'),pady=8)
        w.pack()
        return w
    title=label(17)
    canvas=tk.Canvas(root,width=630,height=245,bg='#13243b')
    canvas.pack()
    status=label(19)
    last=label(13)
    tk.Label(root,text='창을 닫으면 중지 · 완료된 측정은 자동 저장됩니다').pack()
    rclpy.init(args=[])
    node=rclpy.create_node('cff_position_test')
    joints={}; stamps={}; ids=test.tip.f['motor_ids']
    state={'last':-100.,'draw':None,'zero':None}
    def joint(msg):
        for name,q in zip(msg.name,msg.position):
            if name.startswith('id') and name[2:].isdigit():
                i=int(name[2:]); joints[i]=math.degrees(q); stamps[i]=time.monotonic()
    def valid(t):
        return all(t-stamps.get(i,-100)<.5 and abs(joints[i])<=2 for i in ids)
    def wrench(msg):
        now=time.monotonic()
        if not valid(now): return
        if state['zero'] is None: state['zero']=now
        if now-state['zero']<2: return
        f,m=msg.wrench.force,msg.wrench.torque
        stamp=msg.header.stamp
        fg.add(np.array([f.x,f.y,f.z,m.x,m.y,m.z]),stamp.sec+stamp.nanosec*1e-9,5.,joints)
        state['last']=now
    node.create_subscription(JointState,'/hand/joint_states',joint,qos_profile_sensor_data)
    node.create_subscription(WrenchStamped,sensor['topic'],wrench,qos_profile_sensor_data)
    def update():
        t=time.monotonic()
        if test.i>=36:
            title.config(text='측정 완료 · summary.txt 저장됨')
            status.config(text=test.report()[4],fg='#146844',font=('sans',13))
            last.config(text=test.msg)
            canvas.delete('all')
            canvas.create_text(315,120,text=str(folder),fill='white',width=600)
            timer.cancel()
            root.protocol("WM_DELETE_WINDOW",root.destroy)
        else:
            if not valid(t) or (t-state['last']>.4 and state['last']>0):
                if test.phase=='hold': test.save('retry')
                test.release()
                fg.tare()
                state.update(zero=None,last=-100.)
            if not valid(t): msg='관절 신호 대기 · 곧게 편 자세(±2°) 확인'
            elif fg.filtered is None: msg='F/T 신호 대기 및 영점 설정 · 손을 떼세요'
            else:
                f,m,poses=fg.wrench(joints)
                est=fg.pf.step(f,m,poses)
                test.tick(t,np.linalg.norm(f),None if est is None else est.point,joints)
                msg={'release':'손을 떼세요','ready':'표시된 점을 누르세요','hold':f"그대로 유지  {max(0,3.7-t+getattr(test,'start',t)):.1f}초"}[test.phase]
            k,r=divmod(min(test.i,35),3)
            if state['draw']!=test.i:
                state['draw']=test.i
                x,z=GRID[k]
                title.config(text=f'{test.i}/36 완료   P{k+1:02}  ({r+1}/3)   관절 쪽에서 {x} mm · 밑면에서 {z} mm')
                canvas.delete('all')
                canvas.create_text(315,20,text='관절 쪽  ←                 안쪽 측면                 →  손가락 끝',fill='white',font=('sans',14))
                for j,(a,b) in enumerate(GRID):
                    u,v=32+15*a,290-7*b
                    canvas.create_oval(u-24,v-24,u+24,v+24,fill='#ffb436' if j==k else '#446385',outline='')
                    canvas.create_text(u,v,text=str(j+1),fill='black' if j==k else 'white',font=('sans',15,'bold'))
            status.config(text=msg,fg='#127144' if test.phase=='ready' else '#a64200')
            last.config(text=test.msg)
        root.update()
    timer=node.create_timer(1/30,update)
    root.protocol('WM_DELETE_WINDOW',timer.cancel)
    try:
        while rclpy.ok() and not timer.is_canceled(): rclpy.spin_once(node,timeout_sec=.05)
        if test.i>=36: root.mainloop()
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
