import sys
import time
from dynamixel_sdk import *  # Dynamixel SDK 임포트

# --- 설정 값 ---
MY_DXL = 2  # 다이나믹셀 ID (위자드에서 설정한 ID)
BAUDRATE = 57600  # 통신 속도 (보레이트)
DEVICENAME = '/dev/ttyUSB0'  # 리눅스 연결 포트 이름

# --- 왕복 동작 설정 ---
REPEAT_COUNT = 3  # 왕복 횟수 (실행 시 인자로도 지정 가능: python test_motor.py 5)
POSITION_A = 0  # 왕복 시작 위치
POSITION_B = 1024  # 왕복 반대쪽 위치 (1024 = 약 90도)
PAUSE_SEC = 0.5  # 각 위치에 도달한 뒤 쉬는 시간 (초)
MOVE_TIMEOUT_SEC = 5.0  # 한 번 이동할 때 최대 대기 시간 (초)

# 다이나믹셀 제어 테이블 주소 (Protocol 2.0 기준, XM/XH/XL 등)
ADDR_TORQUE_ENABLE = 64  # 토크 ON/OFF 주소
ADDR_GOAL_POSITION = 116  # 목표 위치 주소
ADDR_PRESENT_POSITION = 132  # 현재 위치 주소
DXL_MINIMUM_POSITION_VALUE = 0  # 최소 위치 값
DXL_MAXIMUM_POSITION_VALUE = 4095  # 최대 위치 값 (0 ~ 4095)
DXL_MOVING_THRESHOLD = 10  # 목표 위치 도달 판정 오차
TORQUE_ENABLE = 1  # 토크 켬
TORQUE_DISABLE = 0  # 토크 끔
PROTOCOL_VERSION = 2.0  # 프로토콜 버전

# 실행 인자로 왕복 횟수 덮어쓰기
if len(sys.argv) > 1:
    REPEAT_COUNT = int(sys.argv[1])

for pos in (POSITION_A, POSITION_B):
    if not DXL_MINIMUM_POSITION_VALUE <= pos <= DXL_MAXIMUM_POSITION_VALUE:
        print(f'위치 값 {pos}는 {DXL_MINIMUM_POSITION_VALUE}~{DXL_MAXIMUM_POSITION_VALUE} 범위여야 합니다')
        quit()

# 초기화
portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)


def check_result(dxl_comm_result, dxl_error):
    """통신 결과를 확인하고, 실패하면 메시지를 출력한 뒤 False를 반환"""
    if dxl_comm_result != COMM_SUCCESS:
        print('%s' % packetHandler.getTxRxResult(dxl_comm_result))
        return False
    if dxl_error != 0:
        print('%s' % packetHandler.getRxPacketError(dxl_error))
        return False
    return True


def move_to(goal_position):
    """목표 위치로 이동 명령을 보내고 도달할 때까지 기다림"""
    dxl_comm_result, dxl_error = packetHandler.write4ByteTxRx(
        portHandler, MY_DXL, ADDR_GOAL_POSITION, goal_position
    )
    if not check_result(dxl_comm_result, dxl_error):
        return False

    start = time.time()
    while True:
        dxl_present_position, dxl_comm_result, dxl_error = packetHandler.read4ByteTxRx(
            portHandler, MY_DXL, ADDR_PRESENT_POSITION
        )
        if check_result(dxl_comm_result, dxl_error):
            print(f'[ID:{MY_DXL}] GoalPos:{goal_position}  PresPos:{dxl_present_position}')
            if abs(goal_position - dxl_present_position) <= DXL_MOVING_THRESHOLD:
                return True

        if time.time() - start > MOVE_TIMEOUT_SEC:
            print(f'{MOVE_TIMEOUT_SEC}초 안에 목표 위치에 도달하지 못했습니다')
            return False


# 1. 포트 열기
if portHandler.openPort():
    print('Succeeded to open the port')
else:
    print('Failed to open the port')
    quit()

# 2. 보레이트 설정
if portHandler.setBaudRate(BAUDRATE):
    print('Succeeded to change the baudrate')
else:
    print('Failed to change the baudrate')
    portHandler.closePort()
    quit()

try:
    # 3. 토크 활성화 (모터에 힘을 줌)
    dxl_comm_result, dxl_error = packetHandler.write1ByteTxRx(
        portHandler, MY_DXL, ADDR_TORQUE_ENABLE, TORQUE_ENABLE
    )
    if not check_result(dxl_comm_result, dxl_error):
        quit()
    print('Dynamixel has been successfully connected')

    # 4. 시작 위치로 이동
    if not move_to(POSITION_A):
        quit()

    # 5. A <-> B 왕복
    for i in range(1, REPEAT_COUNT + 1):
        print(f'--- 왕복 {i}/{REPEAT_COUNT} ---')
        if not move_to(POSITION_B):
            break
        time.sleep(PAUSE_SEC)
        if not move_to(POSITION_A):
            break
        time.sleep(PAUSE_SEC)

finally:
    # 6. 토크 비활성화 및 포트 닫기 (중간에 Ctrl+C로 멈춰도 실행됨)
    packetHandler.write1ByteTxRx(
        portHandler, MY_DXL, ADDR_TORQUE_ENABLE, TORQUE_DISABLE
    )
    portHandler.closePort()
