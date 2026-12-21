"""XM430-W350-R 여러 개 동시 제어 테스트 (Sync Write / Sync Read)
각 모터를 현재 위치 기준 (중앙 방향으로) STEP 만큼 움직였다가 원위치로 복귀.
실행: python3 test_4motors.py
"""
from dynamixel_sdk import *
import time

# --- 설정 (scan_motors.py 결과로 수정) ---
DXL_IDS = [1, 2, 3, 4]
BAUDRATE = 57600
DEVICENAME = '/dev/ttyUSB0'
PROTOCOL_VERSION = 2.0

STEP = 300          # 이동량 (4096 = 360°, 300 ≈ 26°). 기구가 조립돼 있으면 작게 시작
TOLERANCE = 15
TIMEOUT_SEC = 5

# XM430-W350 Control Table
ADDR_OPERATING_MODE = 11
ADDR_TORQUE_ENABLE = 64
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
PROFILE_VELOCITY = 50   # 천천히 (0 = 최대속도)

port = PortHandler(DEVICENAME)
pkt = PacketHandler(PROTOCOL_VERSION)
sync_write = GroupSyncWrite(port, pkt, ADDR_GOAL_POSITION, 4)
sync_read = GroupSyncRead(port, pkt, ADDR_PRESENT_POSITION, 4)


def check(dxl_id, result, error, what):
    if result != COMM_SUCCESS:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getTxRxResult(result)}')
    if error != 0:
        raise RuntimeError(f'[ID:{dxl_id}] {what}: {pkt.getRxPacketError(error)}')


def to_signed(v):
    return v - (1 << 32) if v > 0x7FFFFFFF else v


def read_positions():
    if sync_read.txRxPacket() != COMM_SUCCESS:
        raise RuntimeError('Sync Read 실패')
    return {i: to_signed(sync_read.getData(i, ADDR_PRESENT_POSITION, 4)) for i in DXL_IDS}


def move_to(goals):
    sync_write.clearParam()
    for i, g in goals.items():
        sync_write.addParam(i, list((g & 0xFFFFFFFF).to_bytes(4, 'little')))
    sync_write.txPacket()
    start = time.time()
    while time.time() - start < TIMEOUT_SEC:
        pos = read_positions()
        print('  ' + ' | '.join(f'ID{i}: {pos[i]:5d}→{goals[i]:5d}' for i in DXL_IDS))
        if all(abs(goals[i] - pos[i]) <= TOLERANCE for i in DXL_IDS):
            return True
        time.sleep(0.1)
    print('  ⚠ 타임아웃 (리밋/부하/기구 간섭 확인)')
    return False


if not port.openPort():
    print('Failed to open the port'); quit()
if not port.setBaudRate(BAUDRATE):
    print('Failed to set baudrate'); quit()

torque_on = []
try:
    # 0) 실제 연결된 모터 자동 탐지 (설정한 DXL_IDS 대신 사용)
    detected = [i for i in range(0, 21) if pkt.ping(port, i)[1] == COMM_SUCCESS]
    if detected:
        DXL_IDS = detected
    print('사용할 모터 ID:', DXL_IDS)

    # 1) 연결 및 모드 확인
    for i in DXL_IDS:
        model, r, e = pkt.ping(port, i)
        check(i, r, e, 'ping')
        mode, r, e = pkt.read1ByteTxRx(port, i, ADDR_OPERATING_MODE)
        check(i, r, e, 'read mode')
        print(f'ID {i}: model {model}, operating mode {mode}')
        if mode not in (3, 4):
            raise RuntimeError(f'ID {i} 가 위치제어 모드(3)가 아님 → Wizard에서 Operating Mode=3 설정')
        sync_read.addParam(i)

    # 2) 속도 제한 + 토크 ON
    for i in DXL_IDS:
        check(i, *pkt.write4ByteTxRx(port, i, ADDR_PROFILE_VELOCITY, PROFILE_VELOCITY), 'profile vel')
        check(i, *pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 1), 'torque on')
        torque_on.append(i)

    home = read_positions()
    print('시작 위치:', home)

    # 3) +STEP 이동 → 원위치 복귀
    # 리밋 초과 방지: 중앙(2048) 방향으로 STEP 이동
    print(f'\n▶ 중앙 방향으로 {STEP} 이동')
    move_to({i: home[i] + (STEP if home[i] < 2048 else -STEP) for i in DXL_IDS})
    time.sleep(0.5)
    print('\n▶ 원위치 복귀')
    move_to(home)
    print('\n완료')
finally:
    for i in torque_on:
        pkt.write1ByteTxRx(port, i, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
