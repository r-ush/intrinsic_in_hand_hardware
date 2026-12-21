"""연결된 DYNAMIXEL 모터의 ID / Baudrate / 상태를 스캔 (Wizard Scan 대용)
실행: python3 scan_motors.py
※ Wizard는 완전히 종료한 상태에서 실행할 것
"""
from dynamixel_sdk import *

DEVICENAME = '/dev/ttyUSB0'
PROTOCOL_VERSION = 2.0
BAUDRATES = [57600, 1000000, 115200]

ADDR_MODEL_NUMBER = 0
ADDR_OPERATING_MODE = 11
ADDR_MIN_POS_LIMIT = 52
ADDR_MAX_POS_LIMIT = 48
ADDR_TORQUE_ENABLE = 64
ADDR_HW_ERROR = 70
ADDR_PRESENT_POSITION = 132
ADDR_PRESENT_VOLTAGE = 144

port = PortHandler(DEVICENAME)
pkt = PacketHandler(PROTOCOL_VERSION)
if not port.openPort():
    print(f'포트 열기 실패: {DEVICENAME} (권한/Wizard 실행 여부 확인)')
    quit()

found = {}
try:
    for baud in BAUDRATES:
        port.setBaudRate(baud)
        ids = [i for i in range(0, 253) if pkt.ping(port, i)[1] == COMM_SUCCESS]
        for dxl_id in ids:
            found[dxl_id] = baud
        print(f'[{baud} bps] ' + (f'발견: ID {ids}' if ids else '없음'))
        if ids:
            break

    if not found:
        print('\n모터를 찾지 못함 → 12V 전원/허브 스위치/4핀 결선 확인')
    else:
        print('\n--- 상세 정보 ---')
        for dxl_id in sorted(found):
            port.setBaudRate(found[dxl_id])
            r = lambda addr, n: (pkt.read1ByteTxRx if n == 1 else
                                 pkt.read2ByteTxRx if n == 2 else
                                 pkt.read4ByteTxRx)(port, dxl_id, addr)[0]
            pos = r(ADDR_PRESENT_POSITION, 4)
            if pos > 0x7FFFFFFF:
                pos -= 1 << 32
            print(f'ID {dxl_id:3d} | baud {found[dxl_id]} | model {r(ADDR_MODEL_NUMBER, 2)} '
                  f'| mode {r(ADDR_OPERATING_MODE, 1)} | torque {r(ADDR_TORQUE_ENABLE, 1)} '
                  f'| pos {pos} | limit {r(ADDR_MIN_POS_LIMIT, 4)}~{r(ADDR_MAX_POS_LIMIT, 4)} '
                  f'| {r(ADDR_PRESENT_VOLTAGE, 2) / 10:.1f}V | HW err {r(ADDR_HW_ERROR, 1)}')
        if len(set(found.values())) > 1:
            print('\n⚠ 모터별 Baudrate가 다름 → Wizard에서 하나로 통일 필요')
        print(f'\n→ test_4motors.py 의 DXL_IDS = {sorted(found)} , BAUDRATE = {list(found.values())[0]}')
finally:
    port.closePort()
