"""관절각(θ₁, θ₂)으로 손가락 직접 제어 — 링크 치수와 무관

각도 기준 (finger_calibrate.py 로 맞춘 값)
  θ = 0 : 손가락을 똑바로 편 자세,  θ > 0 : 상대 손가락 쪽으로 굽힘
  순서 : 왼손 θ₁, 왼손 θ₂, 오른손 θ₁, 오른손 θ₂  (= ID1, ID2, ID3, ID4)

사용법
  python3 finger_joint.py                     대화형 (그래프 창에 자세 표시)
  python3 finger_joint.py --no-view           대화형, 그래프 창 없이
  python3 finger_joint.py 30 45 30 45         한 번 이동 후 종료 (--vel 로 속도 지정 가능)
  python3 finger_joint.py --sim               모터 없이 가상 손가락으로 (화면만)

대화형 명령
  30 45 30 45     관절각 지정 ('-' = 그 관절 유지, 숫자 하나 = 4개 모두)
  L 30 45         왼손만 (θ₁ θ₂)       R 30 45   오른손만
  v 30 80 30 80   관절별 속도 (1 = 0.229 rpm, '-' = 유지)
  c 300           관절별 힘 제한 (Goal Current, 1 = 2.69 mA)
  0               모두 편 자세로
  p               현재 각도 출력
  q               종료 (토크 OFF)
"""
import argparse
import os
import select
import sys
import time

from finger_hw import (Fingers, IDS, JOINT_NAMES, GOAL_CURRENT, ADDR_GOAL_CURRENT, load_calib)

# 소프트 관절 한계 [°] — 기구가 정해지면 여기만 수정
JOINT_LIMITS = {
    1: (-45, 90),    # 왼손 θ₁
    2: (0, 150),     # 왼손 θ₂
    3: (-45, 90),    # 오른손 θ₁
    4: (0, 150),     # 오른손 θ₂
}
PROFILE_VELOCITY = {1: 30, 2: 30, 3: 30, 4: 30}   # 1 = 0.229 rpm (30 ≈ 41°/s)
TOLERANCE_DEG = 2.0

# 그래프 창용 임시 치수 [mm] — 실제 치수가 정해지면 수정 (제어에는 영향 없음)
VIEW_GEOMETRY = dict(d=110, l1=112, l2=60, b=30, R=22.5, mtop=11.25)


def clamp(angles):
    out, warn = [], []
    for i, a in zip(IDS, angles):
        lo, hi = JOINT_LIMITS[i]
        c = min(max(a, lo), hi)
        if abs(c - a) > 1e-6:
            warn.append(f'ID{i} {JOINT_NAMES[i]} {a:.1f}°→{c:.1f}° (한계 {lo}~{hi}°)')
        out.append(c)
    if warn:
        print('  ⚠ 관절 한계로 제한: ' + ', '.join(warn))
    return out


def parse_values(tokens, n=4):
    text = ' '.join(tokens).replace(',', ' ').replace('[', ' ').replace(']', ' ').split()
    if len(text) == 1 and n > 1:
        text = text * n
    if len(text) != n:
        raise ValueError(f'값을 {n}개 입력하세요')
    try:
        return [None if t == '-' else float(t) for t in text]
    except ValueError:
        raise ValueError(f'숫자 또는 - 만 입력하세요: {" ".join(tokens)}')


def fmt(angles):
    return ' | '.join(f'{JOINT_NAMES[i]} {a:6.1f}°' for i, a in zip(IDS, angles))


class App:
    def __init__(self, hw, view):
        self.hw = hw
        self.view = view
        self.target = None
        self.arrived = True
        self.move_t = 0.0

    def handle(self, line):
        tok = line.split()
        if not tok:
            return True
        cmd = tok[0].lower()
        now = self.hw.read_angles()[0]
        if cmd in ('q', 'quit', 'exit'):
            return False
        if cmd == 'p':
            print('  현재: ' + fmt(now))
            return True
        if cmd == 'v':
            vals = parse_values(tok[1:])
            for i, v in zip(IDS, vals):
                if v is not None:
                    PROFILE_VELOCITY[i] = int(v)
            self.hw.set_velocity(PROFILE_VELOCITY)
            print('  속도: ' + ', '.join(f'ID{i} {PROFILE_VELOCITY[i]} ({PROFILE_VELOCITY[i] * 0.229 * 6:.0f}°/s)' for i in IDS))
            return True
        if cmd == 'c':
            vals = parse_values(tok[1:])
            for i, v in zip(IDS, vals):
                if v is not None:
                    GOAL_CURRENT[i] = int(v)
                    self.hw.w2(i, ADDR_GOAL_CURRENT, GOAL_CURRENT[i], 'goal current')
            print('  힘 제한: ' + ', '.join(f'ID{i} {GOAL_CURRENT[i]} ({GOAL_CURRENT[i] * 2.69 / 1000:.2f}A)' for i in IDS))
            return True
        if cmd in ('l', 'r'):
            a, b = parse_values(tok[1:], 2)
            vals = [a, b, None, None] if cmd == 'l' else [None, None, a, b]
        else:
            vals = parse_values(tok)
        goal = clamp([n if v is None else v for v, n in zip(vals, now)])
        self.hw.send_angles(goal)
        self.target, self.arrived, self.move_t = goal, False, time.time()
        print('  목표: ' + fmt(goal))
        return True

    def ready(self):
        """다음 명령 처리 가능 여부: 이전 이동 도착 또는 10초 경과 (물체/간섭으로 못 가는 경우)"""
        return self.arrived or self.target is None or time.time() - self.move_t > 10

    def tick(self):
        now, cur = self.hw.read_angles()
        if self.target is not None and not self.arrived and \
                all(abs(a - b) <= TOLERANCE_DEG for a, b in zip(now, self.target)):
            self.arrived = True
            print('  도착: ' + fmt(now) + '\n> ', end='', flush=True)
        if self.view:
            from finger_roll import angle_info
            self.view.update(plan=self.target, real=now, info=angle_info(self.target, now, cur),
                             status='색칠 = 목표, 점선 = 실제\n(그림 치수는 임시값)')
        return now


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('angles', nargs='*', help='왼손θ₁ 왼손θ₂ 오른손θ₁ 오른손θ₂')
    ap.add_argument('--vel', nargs='+', help='관절별 속도 (1개면 모두 같은 값)')
    ap.add_argument('--no-view', action='store_true', help='그래프 창 없이')
    ap.add_argument('--sim', action='store_true', help='모터 없이 가상 손가락으로')
    args = ap.parse_args()

    if args.sim:
        from finger_hw import SimFingers
        hw = SimFingers()
        print('[시뮬레이션] 모터 없이 가상 손가락으로 동작합니다.')
    else:
        hw = Fingers(load_calib())
    try:
        hw.clear_hw_errors()
        hw.setup_control()
        hw.anchor()
        hw.hold_current_pose()
        if args.vel:
            for i, v in zip(IDS, parse_values(args.vel)):
                if v is not None:
                    PROFILE_VELOCITY[i] = int(v)
        hw.set_velocity(PROFILE_VELOCITY)
        print('현재: ' + fmt(hw.read_angles()[0]))
        hw.torque(True)

        if args.angles:
            goal = clamp(parse_values(args.angles))
            print('목표: ' + fmt(goal))
            ok = hw.move_and_wait(goal, tol_deg=TOLERANCE_DEG, timeout=15)
            print(('도착: ' if ok else '⚠ 시간 초과 (간섭/힘 제한 확인): ') + fmt(hw.read_angles()[0]))
            return

        view = None
        if not args.no_view:
            from finger_roll import Viewer
            view = Viewer(VIEW_GEOMETRY, '손가락 관절 제어')
        app = App(hw, view)
        print(__doc__.split('대화형 명령')[1].rstrip())
        print('> ', end='', flush=True)
        buf, eof, running = b'', False, True
        while running:
            if view is not None and not view.alive():
                break
            # select + os.read: 여러 줄이 한꺼번에 들어와도(붙여넣기) 한 줄씩 바로 처리
            if not eof and select.select([sys.stdin], [], [], 0)[0]:
                data = os.read(sys.stdin.fileno(), 4096)
                eof = not data
                buf += data
            while running and b'\n' in buf and app.ready():
                line, buf = buf.split(b'\n', 1)
                try:
                    running = app.handle(line.decode(errors='ignore').strip())
                except ValueError as ex:
                    print(' ', ex)
                if running:
                    print('> ', end='', flush=True)
            if eof and not buf and app.ready():
                break
            app.tick()
            time.sleep(0.05)
    except KeyboardInterrupt:
        print('\n중단')
    finally:
        hw.restore()
        print('토크 OFF, 종료')


if __name__ == '__main__':
    main()
