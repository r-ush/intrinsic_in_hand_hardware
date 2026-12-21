"""두 손가락(2-DOF × 2) DYNAMIXEL 공통 코드

관절 ↔ 모터 매핑 (플래너 x[0..3] 순서와 동일)
  ID1 = 왼손 θ₁, ID2 = 왼손 θ₂, ID3 = 오른손 θ₁, ID4 = 오른손 θ₂

각도 기준 (workspaceV3.html 과 동일)
  θ = 0  : 손가락을 똑바로 편 자세 (링크1 위쪽 수직, 링크2 는 링크1 과 일직선)
  θ > 0  : 상대 손가락 쪽으로 굽힘
  → 모터마다 0점 틱과 회전 방향(sign)을 finger_calibrate.py 로 측정해 finger_calib.json 에 저장

제어 모드: Current-based Position (5)
  - 멀티턴이라 0/4095 경계를 넘어가도 문제 없음
  - Goal Current 로 힘을 제한 → 물체/기구에 걸려도 과부하(Overload) 에러 대신 그 힘으로 버팀
"""
import json
import os
import time
from dynamixel_sdk import *

DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 57600
PROTOCOL_VERSION = 2.0

IDS = [1, 2, 3, 4]
JOINT_NAMES = {1: '왼손 θ₁', 2: '왼손 θ₂', 3: '오른손 θ₁', 4: '오른손 θ₂'}
CALIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'finger_calib.json')
TICK_PER_DEG = 4096 / 360

# 관절별 힘 제한 (Goal Current, 1 = 2.69 mA). 300 ≈ 0.8 A. 물체를 너무 세게 쥐면 낮추고, 못 움직이면 올림
GOAL_CURRENT = {1: 300, 2: 300, 3: 300, 4: 300}

ADDR_DRIVE_MODE = 10
ADDR_OPERATING_MODE = 11
ADDR_CURRENT_LIMIT = 38
ADDR_TORQUE_ENABLE = 64
ADDR_HW_ERROR = 70
ADDR_GOAL_CURRENT = 102
ADDR_PROFILE_ACCELERATION = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_POSITION = 132

MODE_CURRENT_BASED_POSITION = 5
HW_ERROR_NAMES = {0: '입력 전압 이상', 2: '과열', 3: '엔코더 이상', 4: '전기 충격', 5: '과부하(Overload)'}

# 기본 형상 (workspaceV3 '추천값' 과 같음). 경로 JSON 이 있으면 그 params 를 사용
DEFAULT_GEOMETRY = dict(d=110, l1=112, l2=60, b=30, R=22.5, mtop=11.25,
                        th1min=-45, th1max=90, th2min=0, th2max=180)


def to_signed32(v):
    return v - (1 << 32) if v > 0x7FFFFFFF else v


def wrap_tick(v):
    """틱 차이를 [-2048, 2048) 로"""
    return (v + 2048) % 4096 - 2048


def load_calib(path=CALIB_PATH):
    if not os.path.exists(path):
        raise SystemExit(f'캘리브레이션 파일이 없습니다: {path}\n먼저 python3 finger_calibrate.py 를 실행하세요.')
    with open(path) as f:
        c = json.load(f)
    return {'zero': {int(k): v for k, v in c['zero'].items()}, 'sign': {int(k): v for k, v in c['sign'].items()}}


class Fingers:
    def __init__(self, calib=None):
        self.calib = calib
        self.port = PortHandler(DEVICENAME)
        self.pkt = PacketHandler(PROTOCOL_VERSION)
        if not self.port.openPort():
            raise SystemExit(f'포트 열기 실패: {DEVICENAME} (다른 프로그램이 쓰는 중인지, 권한 확인)')
        if not self.port.setBaudRate(BAUDRATE):
            raise SystemExit('Baudrate 설정 실패')
        self.sync_write = GroupSyncWrite(self.port, self.pkt, ADDR_GOAL_POSITION, 4)
        self.sync_read = GroupSyncRead(self.port, self.pkt, ADDR_PRESENT_CURRENT, 10)  # 126 전류(2) + 128 속도(4) + 132 위치(4)
        for i in IDS:
            if not self.sync_read.addParam(i):
                raise RuntimeError(f'sync read 등록 실패 ID{i}')
        self.orig_mode = {}
        self.zero_eff = {}
        self.torque_is_on = False

    # ---------- 저수준 ----------
    def check(self, dxl_id, result, error, what):
        if result != COMM_SUCCESS:
            raise RuntimeError(f'[ID{dxl_id} {JOINT_NAMES[dxl_id]}] {what}: {self.pkt.getTxRxResult(result)}')
        if error & 0x7F:
            raise RuntimeError(f'[ID{dxl_id} {JOINT_NAMES[dxl_id]}] {what}: {self.pkt.getRxPacketError(error)}')

    def w1(self, i, addr, v, what):
        self.check(i, *self.pkt.write1ByteTxRx(self.port, i, addr, v), what)

    def w2(self, i, addr, v, what):
        self.check(i, *self.pkt.write2ByteTxRx(self.port, i, addr, v), what)

    def w4(self, i, addr, v, what):
        self.check(i, *self.pkt.write4ByteTxRx(self.port, i, addr, v & 0xFFFFFFFF), what)

    def r1(self, i, addr, what):
        v, r, e = self.pkt.read1ByteTxRx(self.port, i, addr)
        self.check(i, r, e, what)
        return v

    def read_state(self):
        """{id: (위치 틱, 전류 mA)}"""
        for _ in range(3):
            if self.sync_read.txRxPacket() == COMM_SUCCESS:
                break
        else:
            raise RuntimeError('Sync Read 실패 (전원/케이블 확인)')
        out = {}
        for i in IDS:
            pos = to_signed32(self.sync_read.getData(i, ADDR_PRESENT_POSITION, 4))
            cur = self.sync_read.getData(i, ADDR_PRESENT_CURRENT, 2)
            cur = cur - 65536 if cur > 32767 else cur
            out[i] = (pos, cur * 2.69)
        return out

    def read_ticks(self):
        return {i: p for i, (p, _) in self.read_state().items()}

    # ---------- 설정 ----------
    def clear_hw_errors(self, ask=True):
        for i in IDS:
            he = self.r1(i, ADDR_HW_ERROR, 'HW error 읽기')
            if he == 0:
                continue
            names = [n for b, n in HW_ERROR_NAMES.items() if he >> b & 1]
            print(f'⚠ ID{i} {JOINT_NAMES[i]} 하드웨어 에러: {names}')
            if he & 0b100000:
                print('  → 이동 중 걸리거나 부딪혀 힘이 과하게 걸린 것. 기구 간섭 여부를 먼저 확인하세요.')
            if ask and input(f'  ID{i} 재부팅해서 에러를 지울까요? (y/n) ').strip().lower() != 'y':
                raise SystemExit('에러 상태로는 제어할 수 없습니다.')
            self.pkt.reboot(self.port, i)
            time.sleep(1.0)

    def torque(self, on):
        for i in IDS:
            self.w1(i, ADDR_TORQUE_ENABLE, 1 if on else 0, 'torque')
        self.torque_is_on = on

    def setup_control(self, goal_current=None):
        """Current-based Position 모드 + 속도기반 프로파일 + 전류 제한. 원래 모드는 restore() 에서 복구"""
        goal_current = goal_current or GOAL_CURRENT
        self.torque(False)
        for i in IDS:
            self.orig_mode[i] = self.r1(i, ADDR_OPERATING_MODE, 'mode 읽기')
            self.w1(i, ADDR_OPERATING_MODE, MODE_CURRENT_BASED_POSITION, 'mode 쓰기')
            self.w1(i, ADDR_DRIVE_MODE, 0, 'drive mode')
            v, r, e = self.pkt.read2ByteTxRx(self.port, i, ADDR_CURRENT_LIMIT)
            self.check(i, r, e, 'current limit')
            self.w2(i, ADDR_GOAL_CURRENT, min(goal_current[i], v), 'goal current')
            self.w4(i, ADDR_PROFILE_ACCELERATION, 0, 'profile acc')

    def set_velocity(self, vel):
        """vel: 전체 공통 int 또는 {id: int}. 1 = 0.229 rpm, 0 = 제한 없음"""
        for i in IDS:
            self.w4(i, ADDR_PROFILE_VELOCITY, vel[i] if isinstance(vel, dict) else vel, 'profile vel')

    def restore(self):
        """토크 OFF, 원래 운전 모드로 복구, 포트 닫기 (예외가 나도 최대한 진행)"""
        for i in IDS:
            try:
                self.pkt.write1ByteTxRx(self.port, i, ADDR_TORQUE_ENABLE, 0)
                if i in self.orig_mode and self.orig_mode[i] != MODE_CURRENT_BASED_POSITION:
                    self.pkt.write1ByteTxRx(self.port, i, ADDR_OPERATING_MODE, self.orig_mode[i])
            except Exception as ex:  # noqa
                print('복구 중 오류:', ex)
        self.torque_is_on = False
        self.port.closePort()

    # ---------- 각도 변환 ----------
    def anchor(self):
        """캘리브레이션 0점을 현재 멀티턴 위치 기준으로 다시 맞춤 (전원/모드가 바뀌면 회전수 카운트가 리셋되므로)"""
        ticks = self.read_ticks()
        for i in IDS:
            self.zero_eff[i] = ticks[i] - wrap_tick(ticks[i] - self.calib['zero'][i])

    def ticks_to_angles(self, ticks):
        return [(ticks[i] - self.zero_eff[i]) * self.calib['sign'][i] / TICK_PER_DEG for i in IDS]

    def angles_to_ticks(self, angles):
        return {i: int(round(self.zero_eff[i] + self.calib['sign'][i] * a * TICK_PER_DEG)) for i, a in zip(IDS, angles)}

    def read_angles(self):
        st = self.read_state()
        return self.ticks_to_angles({i: p for i, (p, _) in st.items()}), [st[i][1] for i in IDS]

    def send_angles(self, angles):
        self.sync_write.clearParam()
        for i, t in self.angles_to_ticks(angles).items():
            self.sync_write.addParam(i, list((t & 0xFFFFFFFF).to_bytes(4, 'little')))
        self.sync_write.txPacket()

    def hold_current_pose(self):
        """토크 켜기 전에 목표 = 현재 위치로 맞춰서 켜는 순간 튀지 않게"""
        self.send_angles(self.read_angles()[0])

    def move_and_wait(self, angles, tol_deg=2.0, timeout=8.0, on_update=None):
        self.send_angles(angles)
        t0 = time.time()
        while time.time() - t0 < timeout:
            now, cur = self.read_angles()
            if on_update:
                on_update(now, cur)
            if all(abs(a - b) <= tol_deg for a, b in zip(angles, now)):
                return True
            time.sleep(0.03)
        return False


class SimFingers:
    """모터 없이 쓰는 가상 손가락 (Fingers 와 같은 사용법). 프로파일 속도대로 목표각을 따라감"""

    def __init__(self, start=(0.0, 0.0, 0.0, 0.0)):
        self.ang = list(start)
        self.goal = list(start)
        self.vel = {i: 30 for i in IDS}
        self.torque_is_on = False
        self._t = time.time()
        self.calib = None

    def _step(self):
        now = time.time()
        dt, self._t = now - self._t, now
        if not self.torque_is_on:
            return
        for k, i in enumerate(IDS):
            v = self.vel[i] * 0.229 * 6 if self.vel[i] > 0 else 300.0   # °/s
            d = self.goal[k] - self.ang[k]
            self.ang[k] += max(-v * dt, min(v * dt, d))

    def read_angles(self):
        self._step()
        return list(self.ang), [0.0] * 4

    def send_angles(self, angles):
        self._step()
        self.goal = list(angles)

    def set_velocity(self, vel):
        self._step()
        self.vel = {i: (vel[i] if isinstance(vel, dict) else vel) for i in IDS}

    def torque(self, on):
        self._step()
        self.torque_is_on = on

    def hold_current_pose(self):
        self.goal = list(self.ang)

    def clear_hw_errors(self, ask=True): pass
    def setup_control(self, goal_current=None): pass
    def anchor(self): pass
    def w2(self, *a): pass
    def restore(self): self.torque_is_on = False

    move_and_wait = Fingers.move_and_wait


def clamp_to_limits(angles, G):
    """플래너 관절 한계로 자르기. (자른 각도, 잘렸는지)"""
    lim = [(G['th1min'], G['th1max']), (G['th2min'], G['th2max'])] * 2
    out = [min(max(a, lo), hi) for a, (lo, hi) in zip(angles, lim)]
    return out, any(abs(a - b) > 1e-6 for a, b in zip(angles, out))
