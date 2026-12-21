"""모터마다 각도(도, 0~360)를 따로 지정해서 동시에 이동

사용법
  1) 한 번만 이동:   python3 move_angles.py 90 180 45 270
                     → ID1=90°, ID2=180°, ID3=45°, ID4=270°
  2) 대화형 모드:    python3 move_angles.py
                     → 각도 4개를 계속 입력 (토크 유지), q 입력 시 종료
     대화형에서 '-' 를 넣으면 그 모터는 현재 위치 유지  예) 90 - - 270

속도 (모터별)
  - 기본값: 아래 PROFILE_VELOCITY 딕셔너리에서 수정
  - 한 번만 이동할 때: python3 move_angles.py 90 180 45 270 --vel 30 80 30 80
  - 대화형 모드에서:   > v 30 80 - 100     ('-' 는 기존 속도 유지)
  - 단위: 1 = 0.229 rpm (50 ≈ 11.5 rpm), 0 = 최대 속도

각도 기준: 0° = 0, 180° = 2048(중앙), 360° = 4095
"""
import sys
import time
from dynamixel_sdk import *

# --- 설정 ---
DXL_IDS = [1, 2, 3, 4]
BAUDRATE = 57600
DEVICENAME = '/dev/ttyUSB0'
PROTOCOL_VERSION = 2.0
# 모터별 이동 속도 (작을수록 느림, 0 = 최대속도, 1 = 0.229 rpm)
PROFILE_VELOCITY = {
    1: 50,
    2: 50,
    3: 50,
    4: 50,
}
TOLERANCE = 15          # 도착 판정 오차 (틱)
TIMEOUT_SEC = 10

ADDR_DRIVE_MODE = 10
ADDR_HW_ERROR = 70
ADDR_TORQUE_ENABLE = 64
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
ADDR_MAX_POS_LIMIT = 48
ADDR_MIN_POS_LIMIT = 52

port = PortHandler(DEVICENAME)
pkt = PacketHandler(PROTOCOL_VERSION)
sync_write = GroupSyncWrite(port, pkt, ADDR_GOAL_POSITION, 4)
sync_read = GroupSyncRead(port, pkt, ADDR_PRESENT_POSITION, 4)
limits = {}


def deg_to_tick(deg):
    return int(round(deg / 360 * 4096))


def tick_to_deg(tick):
    return tick * 360 / 4096


def check(dxl_id, result, error, what):
    if result != COMM_SUCCESS:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getTxRxResult(result)}')
    if error != 0:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getRxPacketError(error)}')


def read_positions():
    if sync_read.txRxPacket() != COMM_SUCCESS:
        raise RuntimeError('Sync Read 실패')
    out = {}
    for i in DXL_IDS:
        v = sync_read.getData(i, ADDR_PRESENT_POSITION, 4)
        out[i] = v - (1 << 32) if v > 0x7FFFFFFF else v
    return out


def show(pos, goals=None):
    parts = []
    for i in DXL_IDS:
        s = f'ID{i}: {tick_to_deg(pos[i]):6.1f}°'
        if goals:
            s += f'→{tick_to_deg(goals[i]):6.1f}°'
        parts.append(s)
    print('  ' + ' | '.join(parts))


def move_to_angles(angles):
    """angles: {id: 각도(도) 또는 None(현재 위치 유지)}"""
    current = read_positions()
    goals = {}
    for i in DXL_IDS:
        if angles.get(i) is None:
            goals[i] = current[i]
            continue
        tick = deg_to_tick(angles[i])
        lo, hi = limits[i]
        if not lo <= tick <= hi:
            clamped = min(max(tick, lo), hi)
            print(f'  ⚠ ID{i}: {angles[i]}° 는 리밋({tick_to_deg(lo):.0f}°~{tick_to_deg(hi):.0f}°) 밖 → '
                  f'{tick_to_deg(clamped):.1f}° 로 제한')
            tick = clamped
        goals[i] = tick

    sync_write.clearParam()
    for i, g in goals.items():
        sync_write.addParam(i, list(g.to_bytes(4, 'little')))
    sync_write.txPacket()

    start = time.time()
    while time.time() - start < TIMEOUT_SEC:
        pos = read_positions()
        show(pos, goals)
        if all(abs(goals[i] - pos[i]) <= TOLERANCE for i in DXL_IDS):
            print('  도착')
            return
        time.sleep(0.1)
    print('  ⚠ 타임아웃 (부하/기구 간섭 확인)')


def set_velocities(vels):
    """vels: {id: 속도 또는 None(유지)}"""
    for i in DXL_IDS:
        v = vels.get(i)
        if v is None:
            continue
        v = int(v)
        if not 0 <= v <= 32767:
            raise ValueError(f'ID{i} 속도 {v} 는 범위(0~32767) 밖')
        check(i, *pkt.write4ByteTxRx(port, i, ADDR_PROFILE_VELOCITY, v), 'profile vel')
        PROFILE_VELOCITY[i] = v
    print('  속도: ' + ' | '.join(
        f'ID{i}: {PROFILE_VELOCITY[i]} ({"최대" if PROFILE_VELOCITY[i] == 0 else f"{PROFILE_VELOCITY[i] * 0.229:.1f}rpm"})'
        for i in DXL_IDS))


def parse(tokens):
    # "90,90,90,90" / "[90, 90, 90, 90]" / "90 90 90 90" 모두 허용
    text = ' '.join(tokens).replace(',', ' ').replace('[', ' ').replace(']', ' ')
    tokens = text.split()
    if len(tokens) == 1:                 # 숫자 하나 → 모든 모터에 같은 값
        tokens = tokens * len(DXL_IDS)
    if len(tokens) != len(DXL_IDS):
        raise ValueError(f'값을 {len(DXL_IDS)}개 입력하세요 (ID {DXL_IDS} 순서)  예) 90 90 90 90  또는  90')
    try:
        return {i: (None if t == '-' else float(t)) for i, t in zip(DXL_IDS, tokens)}
    except ValueError:
        raise ValueError(f'숫자 또는 - 만 입력하세요: {tokens}')


if not port.openPort():
    print('Failed to open the port'); quit()
if not port.setBaudRate(BAUDRATE):
    print('Failed to set baudrate'); quit()

HW_ERROR_NAMES = {0: '입력 전압 이상', 2: '과열', 3: '엔코더 이상', 4: '전기 충격', 5: '과부하(Overload)'}


def clear_hw_errors():
    """Hardware Error Status 확인 → 에러가 있으면 원인 출력 후 재부팅 여부 질문"""
    for i in DXL_IDS:
        he, r, _ = pkt.read1ByteTxRx(port, i, ADDR_HW_ERROR)
        if r != COMM_SUCCESS:
            raise RuntimeError(f'[ID:{i}] 응답 없음: {pkt.getTxRxResult(r)}')
        if he == 0:
            continue
        names = [n for b, n in HW_ERROR_NAMES.items() if he >> b & 1]
        print(f'⚠ ID{i} 하드웨어 에러: {names}')
        if he & 0b100000:
            print('  → 이동 중 걸리거나 부딪혀 힘이 과하게 걸린 것. 기구 간섭 여부를 먼저 확인하세요.')
        if input(f'  ID{i} 재부팅해서 에러를 지울까요? (y/n) ').strip().lower() != 'y':
            raise RuntimeError(f'ID{i} 에러 상태로는 제어 불가')
        pkt.reboot(port, i)
        time.sleep(1)
        print(f'  ID{i} 재부팅 완료')


torque_on = []
try:
    clear_hw_errors()
    for i in DXL_IDS:
        lo, r, e = pkt.read4ByteTxRx(port, i, ADDR_MIN_POS_LIMIT)
        check(i, r, e, 'min limit')
        hi, r, e = pkt.read4ByteTxRx(port, i, ADDR_MAX_POS_LIMIT)
        check(i, r, e, 'max limit')
        limits[i] = (lo, hi)
        sync_read.addParam(i)

    args = sys.argv[1:]
    angle_args, vel_args = args, None
    if '--vel' in args:
        k = args.index('--vel')
        angle_args, vel_args = args[:k], args[k + 1:]

    # Drive Mode = 0 (속도 기반 프로파일). 4(시간 기반)이면 PROFILE_VELOCITY 가 '이동 시간(ms)'으로 해석됨
    for i in DXL_IDS:
        pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 0)   # EEPROM 수정은 토크 OFF 상태에서만
        check(i, *pkt.write1ByteTxRx(port, i, ADDR_DRIVE_MODE, 0), 'drive mode')

    set_velocities(parse(vel_args) if vel_args else dict(PROFILE_VELOCITY))
    for i in DXL_IDS:
        check(i, *pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 1), 'torque on')
        torque_on.append(i)

    print('현재 각도:')
    show(read_positions())

    if angle_args:
        move_to_angles(parse(angle_args))
    else:
        print(f'\n각도 {len(DXL_IDS)}개 입력 (ID {DXL_IDS} 순서, 유지는 -, 종료는 q)')
        print(f'속도 변경은 v 로 시작  예) v 30 80 - 100')
        while True:
            line = input('> ').strip()
            if line.lower() in ('q', 'quit', 'exit'):
                break
            if not line:
                continue
            try:
                tokens = line.split()
                if tokens[0].lower() == 'v':
                    set_velocities(parse(tokens[1:]))
                else:
                    move_to_angles(parse(tokens))
            except ValueError as ex:
                print(' ', ex)
except KeyboardInterrupt:
    print('\n중단')
finally:
    # 종료 시 토크 OFF (기구에 하중이 걸려 있으면 처질 수 있음)
    for i in torque_on:
        pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
