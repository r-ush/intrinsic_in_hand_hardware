"""손가락 굴리기: 시뮬레이션 / 실시간 자세 확인 / 실제 모터 재생

  python3 finger_roll.py 경로.json --sim     모터 없이 플래너 경로만 애니메이션
  python3 finger_roll.py --live              토크 OFF, 손으로 움직이는 실제 자세를 화면에 표시 (캘리브레이션 확인용)
  python3 finger_roll.py 경로.json           실제 모터로 재생 (계획 = 색칠, 실제 = 검은 점선)
  python3 finger_roll.py 경로.json --fake    실제 재생과 같은 순서를 가상 모터로 (모터 없이 흐름 확인)

  옵션  --duration 30   굴리기 구간을 몇 초 동안 재생할지 (기본 30, 느릴수록 안전)
        --open 15       파지 전/후 θ₁ 을 몇 도 벌릴지 (기본 15)
        --vel 30        준비 자세로 갈 때 속도 (1 = 0.229 rpm, 기본 30 ≈ 41°/s)

경로.json 은 workspaceV3.html 에서 '경로 계산' 후 '경로 저장 (JSON)' 버튼으로 받습니다.
진행 단계에서는 그래프 창을 클릭한 뒤 Space/Enter, 또는 터미널에서 Enter.
"""
import argparse
import csv
import json
import math
import os
import select
import sys
import time

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Rectangle

from finger_hw import (Fingers, IDS, JOINT_NAMES, DEFAULT_GEOMETRY, load_calib, clamp_to_limits)

HERE = os.path.dirname(os.path.abspath(__file__))
COL_L, COL_R, COL_OBJ = '#2f6f8f', '#a8582a', '#4b5258'
FILL_L, FILL_R = '#cfe2ea', '#efd9c9'
CONTROL_HZ = 20


# ---------------- 기구학 (workspaceV3.html 의 finger() 와 동일) ----------------
def finger_polys(G, side, t1, t2):
    s = 1 if side == 0 else -1
    T1, T2, h = math.radians(t1), math.radians(t1 + t2), G['b'] / 2
    e1, n1 = np.array([s * math.sin(T1), math.cos(T1)]), np.array([s * math.cos(T1), -math.sin(T1)])
    e2, n2 = np.array([s * math.sin(T2), math.cos(T2)]), np.array([s * math.cos(T2), -math.sin(T2)])
    a1 = np.array([-G['d'] / 2 if side == 0 else G['d'] / 2, 0.0])
    a2 = a1 + e1 * G['l1']
    tc = a2 + e2 * (G['l2'] - h)

    def rect(o, e, n, u0, u1):
        return np.array([o + e * u0 + n * h, o + e * u1 + n * h, o + e * u1 - n * h, o + e * u0 - n * h])

    def circ(c):
        a = np.linspace(0, 2 * math.pi, 28, endpoint=False)
        return np.stack([c[0] + h * np.cos(a), c[1] + h * np.sin(a)], 1)

    if MOTOR_MOUNT['θ1'] == 'link':
        link1 = [rect(a1, e1, n1, -G['mtop'], G['l1']), rect(a1, e1, n1, -G['mtop'], G['l1'])]
    else:   # 모터1 몸체는 베이스에 고정 → 링크1 은 혼(축)에 붙은 팔
        link1 = [circ(a1), rect(a1, e1, n1, 0, G['l1'])]
    return link1 + [circ(a2), rect(a2, e2, n2, 0, G['l2'] - h), circ(tc)], (a1, a2)


# 모터 몸체를 어디에 붙였는지 (XM430 STL 외곽선을 그릴 위치)
#   'parent' : 몸체는 고정, 혼이 링크를 돌림  ← 기본
#              θ1 모터 = 센서 위에 고정 (몸체가 축 아래로 35.25 mm),  θ2 모터 = 링크1 끝에 고정 (링크1과 함께 움직임)
#   'link'   : 몸체가 그 관절이 돌리는 링크와 함께 회전 (workspaceV3.html 플래너의 가정)
MOTOR_MOUNT = {'θ1': 'parent', 'θ2': 'parent'}


def joint_frames(G, side, t1, t2):
    """[(축 위치, 링크 방향 e, 법선 n)] for 관절1, 관절2 + 각 관절의 부모 프레임"""
    s = 1 if side == 0 else -1
    T1, T2 = math.radians(t1), math.radians(t1 + t2)
    e0, n0 = np.array([0.0, 1.0]), np.array([s * 1.0, 0.0])
    e1, n1 = np.array([s * math.sin(T1), math.cos(T1)]), np.array([s * math.cos(T1), -math.sin(T1)])
    e2, n2 = np.array([s * math.sin(T2), math.cos(T2)]), np.array([s * math.cos(T2), -math.sin(T2)])
    a1 = np.array([-G['d'] / 2 if side == 0 else G['d'] / 2, 0.0])
    a2 = a1 + e1 * G['l1']
    return {'θ1': ((a1, e1, n1), (a1, e0, n0)), 'θ2': ((a2, e2, n2), (a2, e1, n1))}


def motor_world(outline, frame, mount):
    """모터 외곽선(모터 x,y; 원점=혼 축)을 관절 위치로. 모터 -Y(케이블 쪽, 35.25 mm)가
    'link' 이면 링크 끝 방향, 'parent' 이면 반대(부모 쪽) 방향을 향함"""
    o, e, n = frame
    u = -outline[:, 1] if mount == 'link' else outline[:, 1]
    return o + np.outer(u, e) + np.outer(outline[:, 0], n)


def obstacles(G, dy=0.0):
    """센서·브래킷 (workspaceV3.html 과 같은 배치). dy 만큼 아래로 내려서 그림"""
    out = []
    for sd in (0, 1):
        x = -G['d'] / 2 if sd == 0 else G['d'] / 2
        top = 26 + (23 if sd == 1 else 0)
        out.append((x - 22, -26 + dy, 44, 4, '브래킷'))
        out.append((x - 40, -top - 21 + dy, 80, 21, '센서 A' if sd == 0 else '센서 B'))
    out.append((G['d'] / 2 - 22, -49 + dy, 44, 23, '스페이서'))
    return out


# ---------------- 화면 ----------------
def setup_korean_font():
    from matplotlib import font_manager
    import glob
    names = {f.name for f in font_manager.fontManager.ttflist}
    for want in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans CJK JP', 'UnDotum'):
        if want in names:
            plt.rcParams['font.family'] = [want, 'DejaVu Sans']
            plt.rcParams['font.monospace'] = ['DejaVu Sans Mono', want]
            return
    for path in glob.glob('/usr/share/fonts/**/NotoSansCJK-Regular.ttc', recursive=True) + \
            glob.glob('/usr/share/fonts/**/NanumGothic*.ttf', recursive=True):
        font_manager.fontManager.addfont(path)
        name = font_manager.FontProperties(fname=path).get_name()
        plt.rcParams['font.family'] = [name, 'DejaVu Sans']
        plt.rcParams['font.monospace'] = ['DejaVu Sans Mono', name]
        return


class Viewer:
    def __init__(self, G, title):
        setup_korean_font()
        plt.rcParams['axes.unicode_minus'] = False
        plt.ion()
        self.G = G
        self.fig, self.ax = plt.subplots(figsize=(8, 8.4))
        self.fig.canvas.manager.set_window_title(title)
        ax = self.ax
        ax.set_xlim(-140, 140); ax.set_ylim(-85, 205); ax.set_aspect('equal')
        ax.set_xticks(range(-140, 141, 20)); ax.set_yticks(range(-80, 201, 20))
        ax.grid(True, color='#e7e9e3', lw=0.8); ax.set_axisbelow(True)
        ax.set_xlabel('x [mm]'); ax.set_ylabel('y [mm]')
        self.motor = None
        try:
            from motor_shape import load_outline
            self.motor = load_outline()
        except Exception as ex:  # noqa
            print('모터 형상(XM430 STL)을 불러오지 못해 생략합니다:', ex)
        dy = 0.0
        if self.motor is not None and MOTOR_MOUNT['θ1'] == 'parent':
            dy = min(0.0, self.motor['outline'][:, 1].min() - (-22.0))   # 브래킷 윗면 = 모터 바닥
            ax.set_ylim(-85 + dy, 205)
        for x, y, w, h, name in obstacles(G, dy):
            ax.add_patch(Rectangle((x, y), w, h, fc='#e2e4de', ec='#9aa09a'))
            if name.startswith('센서'):
                ax.text(x + w / 2, y + h / 2, name, ha='center', va='center', fontsize=9, color='#61676d')
        self.plan = [[ax.add_patch(Polygon(np.zeros((3, 2)), closed=True, fc=fill, ec=col, lw=2, alpha=0.9))
                      for _ in range(5)] for col, fill in ((COL_L, FILL_L), (COL_R, FILL_R))]
        self.real = [[ax.add_patch(Polygon(np.zeros((3, 2)), closed=True, fill=False, ec='k', lw=1.6, ls='--', zorder=6))
                      for _ in range(5)] for _ in range(2)]
        self.motor_patches = []
        if self.motor is not None:
            for _ in range(4):   # 왼θ1, 왼θ2, 오른θ1, 오른θ2
                body = ax.add_patch(Polygon(np.zeros((3, 2)), closed=True, fc='#3b4045', ec='#1f2326', lw=1.0,
                                            alpha=0.8, zorder=3, visible=False))
                horn = ax.add_patch(Circle((0, 0), self.motor['horn_r'], fc='#8d949a', ec='#1f2326', lw=0.8,
                                           zorder=4, visible=False))
                hub = ax.add_patch(Circle((0, 0), self.motor['hub_r'], fc='#c9ced1', ec='#1f2326', lw=0.6,
                                          zorder=5, visible=False))
                self.motor_patches.append((body, horn, hub))
        self.obj = ax.add_patch(Circle((0, 0), G['R'], fc='#c9ced1', ec=COL_OBJ, lw=1.5, visible=False))
        self.obj_mark, = ax.plot([], [], color=COL_OBJ, lw=1.2)
        self.status = ax.text(0.01, 0.99, '', transform=ax.transAxes, va='top', fontsize=10,
                              bbox=dict(fc='white', ec='#d7dad3', alpha=0.9))
        self.info = ax.text(0.99, 0.99, '', transform=ax.transAxes, va='top', ha='right', fontsize=9, family=list(plt.rcParams['font.monospace']),
                            bbox=dict(fc='white', ec='#d7dad3', alpha=0.9))
        self.key = None
        self.fig.canvas.mpl_connect('key_press_event', self._on_key)
        self.fig.tight_layout()
        self.fig.show()

    def _on_key(self, ev):
        self.key = ev.key

    def alive(self):
        return plt.fignum_exists(self.fig.number)

    def _set_finger(self, patches, side, t1, t2):
        polys, _ = finger_polys(self.G, side, t1, t2)
        for p, xy in zip(patches, polys):
            p.set_xy(xy); p.set_visible(True)

    def _set_motors(self, pose):
        for k, (body, horn, hub) in enumerate(self.motor_patches):
            side, joint = divmod(k, 2)
            if pose is None:
                for p in (body, horn, hub):
                    p.set_visible(False)
                continue
            name = 'θ1' if joint == 0 else 'θ2'
            child, parent = joint_frames(self.G, side, pose[2 * side], pose[2 * side + 1])[name]
            mount = MOTOR_MOUNT[name]
            body.set_xy(motor_world(self.motor['outline'], child if mount == 'link' else parent, mount))
            horn.center = hub.center = tuple(child[0])
            for p in (body, horn, hub):
                p.set_visible(True)

    def update(self, plan=None, obj=None, real=None, status=None, info=None):
        if self.motor_patches:
            self._set_motors(real if real is not None else plan)   # 모터는 실제 각도(없으면 계획)로
        for side in (0, 1):
            if plan is not None:
                self._set_finger(self.plan[side], side, plan[2 * side], plan[2 * side + 1])
            else:
                for p in self.plan[side]:
                    p.set_visible(False)
            if real is not None:
                self._set_finger(self.real[side], side, real[2 * side], real[2 * side + 1])
            else:
                for p in self.real[side]:
                    p.set_visible(False)
        if obj is not None:
            x, y, phi = obj
            self.obj.center = (x, y); self.obj.set_visible(True)
            a = math.radians(phi)
            self.obj_mark.set_data([x, x + 0.8 * self.G['R'] * math.cos(a)], [y, y + 0.8 * self.G['R'] * math.sin(a)])
        else:
            self.obj.set_visible(False); self.obj_mark.set_data([], [])
        if status is not None:
            self.status.set_text(status)
        if info is not None:
            self.info.set_text(info)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()

    def wait_continue(self, status, tick=None):
        """그래프 창 Space/Enter 또는 터미널 Enter 까지 대기. 대기 중 tick() 으로 화면 갱신"""
        print('\n' + status.replace('\n', '\n  ') + '\n  (그래프 창에서 Space/Enter, 또는 여기서 Enter)')
        self.status.set_text(status + '\n[Space/Enter 로 진행]')
        self.key = None
        while True:
            if not self.alive():
                raise KeyboardInterrupt
            if self.key in (' ', 'enter'):
                return
            if select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                return
            if tick:
                tick()
            self.fig.canvas.flush_events()
            time.sleep(0.04)


def angle_info(plan=None, real=None, cur=None):
    lines = ['관절        계획    실제   전류']
    for k, i in enumerate(IDS):
        p = f'{plan[k]:7.1f}' if plan is not None else '      -'
        r = f'{real[k]:7.1f}' if real is not None else '      -'
        c = f'{cur[k]:5.0f}mA' if cur is not None else ''
        lines.append(f'ID{i} {JOINT_NAMES[i]:<6}{p} {r}  {c}')
    return '\n'.join(lines)


# ---------------- 경로 ----------------
def load_traj(path):
    with open(path) as f:
        T = json.load(f)
    G = dict(DEFAULT_GEOMETRY)
    G.update({k: v for k, v in T['params'].items() if k in G})
    th = np.array([f['th'] for f in T['frames']], float)
    obj = np.array([f['obj'] for f in T['frames']], float)
    return T, G, th, obj


def interp(arr, s):
    """s ∈ [0,1] 위치의 프레임 보간"""
    x = s * (len(arr) - 1)
    k = min(int(x), len(arr) - 2)
    w = x - k
    return arr[k] * (1 - w) + arr[k + 1] * w


def describe_traj(T, th, duration):
    stop = T.get('stop')
    print(f'경로: {T.get("mode")} / {len(th)} 프레임 / 저장 {T.get("saved", "?")}')
    if stop:
        print(f'⚠ 플래너가 중간에 멈춘 경로입니다: {stop.get("why")} (프레임 {stop.get("frame")})')
    speed = np.abs(np.diff(th, axis=0)).max(axis=0) * (len(th) - 1) / duration
    print('최대 관절 속도 [°/s]: ' + ', '.join(f'ID{i} {v:.0f}' for i, v in zip(IDS, speed)))
    return speed


# ---------------- 모드 ----------------
def run_sim(T, G, th, obj, duration):
    describe_traj(T, th, duration)
    v = Viewer(G, '손가락 굴리기 - 시뮬레이션')
    print('창을 닫으면 종료합니다. 반복 재생합니다.')
    while v.alive():
        t0 = time.time()
        while v.alive():
            s = min((time.time() - t0) / duration, 1.0)
            p = interp(th, s)
            v.update(plan=p, obj=interp(obj, s),
                     status=f'시뮬레이션  {s * duration:5.1f} / {duration:.0f} s', info=angle_info(plan=p))
            if s >= 1:
                break
            time.sleep(1 / 30)
        end = time.time()
        while v.alive() and time.time() - end < 1.5:
            v.fig.canvas.flush_events(); time.sleep(0.05)


def run_live(G):
    calib = load_calib()
    hw = Fingers(calib)
    try:
        hw.clear_hw_errors()
        hw.setup_control()   # 캘리브레이션과 같은 모드(5)에서 읽기. 토크는 OFF
        hw.anchor()
        v = Viewer(G, '손가락 굴리기 - 실제 자세 (토크 OFF)')
        print('토크 OFF. 손가락을 손으로 움직이면 화면의 점선이 따라 움직여야 합니다. 창을 닫으면 종료.')
        lim = [(G['th1min'], G['th1max']), (G['th2min'], G['th2max'])] * 2
        while v.alive():
            a, cur = hw.read_angles()
            out = [JOINT_NAMES[i] for i, x, (lo, hi) in zip(IDS, a, lim) if not lo <= x <= hi]
            v.update(real=a, status='실제 자세 (검은 점선)\n손으로 움직여서 화면과 같은지 확인'
                     + (f'\n⚠ 관절 한계 밖: {", ".join(out)}' if out else ''),
                     info=angle_info(real=a, cur=cur))
            time.sleep(1 / CONTROL_HZ)
    finally:
        hw.restore()


def run_real(T, G, th, obj, args):
    calib = None if args.fake else load_calib()
    speed = describe_traj(T, th, args.duration)
    if speed.max() > 90:
        print(f'⚠ 관절 속도가 빠릅니다 (최대 {speed.max():.0f}°/s). --duration 을 늘리는 것을 권장합니다.')

    th_safe = np.array([clamp_to_limits(list(r), G)[0] for r in th])
    if np.abs(th_safe - th).max() > 0.5:
        print(f'⚠ 관절 한계를 넘는 프레임이 있어 한계값으로 잘랐습니다 (최대 {np.abs(th_safe - th).max():.1f}°)')
    th = th_safe

    def opened(a):
        a = list(a)
        a[0] -= args.open; a[2] -= args.open      # θ₁ 을 바깥으로 벌림
        return clamp_to_limits(a, G)[0]

    log_rows = []
    if args.fake:
        from finger_hw import SimFingers
        hw = SimFingers()
        print('[가상 모터] 실제 모터 대신 가상 손가락으로 재생합니다.')
    else:
        hw = Fingers(calib)
    v = None
    try:
        hw.clear_hw_errors()
        hw.setup_control()
        hw.anchor()
        hw.hold_current_pose()
        hw.set_velocity(args.vel)
        v = Viewer(G, '손가락 굴리기 - 실제 모터')

        def show(plan_a, status, show_obj=None):
            def tick():
                a, cur = hw.read_angles()
                v.update(plan=plan_a, obj=show_obj, real=a, info=angle_info(plan_a, a, cur))
            return tick

        start_open = opened(th[0])
        v.wait_continue('1) 토크를 켜고 파지 준비 자세(벌린 자세)로 이동합니다.\n   손가락 주변을 비워두세요.',
                        show(start_open, ''))
        hw.torque(True)
        ok = hw.move_and_wait(start_open, on_update=lambda a, c: v.update(plan=start_open, real=a, info=angle_info(start_open, a, c)))
        if not ok:
            print('⚠ 준비 자세에 도달하지 못했습니다 (간섭/전류 제한 확인)')

        v.wait_continue('2) 물체를 그림(회색 원) 위치에 놓고 진행하면 손가락을 오므려 잡습니다.',
                        show(start_open, '', obj[0]))
        ok = hw.move_and_wait(list(th[0]), tol_deg=4,
                              on_update=lambda a, c: v.update(plan=th[0], obj=obj[0], real=a, info=angle_info(th[0], a, c)))
        if not ok:
            print('  (물체에 닿아 목표각까지 못 간 관절이 있을 수 있습니다 — 전류 제한으로 그 힘으로 쥐고 있음)')

        v.wait_continue(f'3) 굴리기를 시작합니다 ({args.duration:.0f}초).\n   중단: Ctrl+C 또는 창 닫기 (토크 OFF)',
                        show(th[0], '', obj[0]))
        # 스트리밍 중 속도 상한: 계획 속도의 2배 (최소 20°/s)
        cap = {i: max(1, math.ceil(max(20.0, 2 * sp) / 6 / 0.229)) for i, sp in zip(IDS, speed)}
        hw.set_velocity(cap)
        t0 = time.time()
        while True:
            t = time.time() - t0
            s = min(t / args.duration, 1.0)
            p, o = interp(th, s), interp(obj, s)
            hw.send_angles(p)
            a, cur = hw.read_angles()
            log_rows.append([round(t, 3)] + [round(x, 2) for x in p] + [round(x, 2) for x in a] + [round(x) for x in cur])
            v.update(plan=p, obj=o, real=a, status=f'굴리는 중  {t:5.1f} / {args.duration:.0f} s',
                     info=angle_info(p, a, cur))
            if not v.alive():
                raise KeyboardInterrupt
            if s >= 1:
                break
            time.sleep(max(0.0, 1 / CONTROL_HZ - (time.time() - t0 - t)))

        hw.set_velocity(args.vel)
        end_open = opened(th[-1])
        v.wait_continue('4) 완료. 진행하면 손가락을 벌려 물체를 놓고 토크를 끕니다.\n   물체를 받을 준비를 하세요.',
                        show(th[-1], '', obj[-1]))
        hw.move_and_wait(end_open, on_update=lambda a, c: v.update(plan=end_open, real=a, info=angle_info(end_open, a, c)))
        print('완료')
    except KeyboardInterrupt:
        print('\n중단 → 토크 OFF')
    finally:
        hw.restore()
        if log_rows:
            os.makedirs(os.path.join(HERE, 'data'), exist_ok=True)
            path = os.path.join(HERE, 'data', time.strftime('finger_roll_%Y%m%d_%H%M%S.csv'))
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t'] + [f'plan_{i}' for i in IDS] + [f'real_{i}' for i in IDS] + [f'current_mA_{i}' for i in IDS])
                w.writerows(log_rows)
            print('기록 저장:', path)
        if v is not None and v.alive():
            v.status.set_text('종료 (토크 OFF). 창을 닫으세요.')
            plt.ioff(); plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('traj', nargs='?', help='workspaceV3.html 에서 저장한 경로 JSON')
    ap.add_argument('--sim', action='store_true', help='모터 없이 시뮬레이션만')
    ap.add_argument('--live', action='store_true', help='토크 OFF 실시간 자세 표시')
    ap.add_argument('--fake', action='store_true', help='가상 모터로 실제 재생 순서 확인')
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--open', type=float, default=15.0)
    ap.add_argument('--vel', type=int, default=30)
    args = ap.parse_args()

    try:
        if args.live:
            G = load_traj(args.traj)[1] if args.traj else dict(DEFAULT_GEOMETRY)
            run_live(G)
            return
        if not args.traj:
            ap.error('경로 JSON 이 필요합니다 (또는 --live)')
        T, G, th, obj = load_traj(args.traj)
        if args.sim:
            run_sim(T, G, th, obj, args.duration)
        else:
            run_real(T, G, th, obj, args)
    except KeyboardInterrupt:
        print('\n종료')


if __name__ == '__main__':
    main()
