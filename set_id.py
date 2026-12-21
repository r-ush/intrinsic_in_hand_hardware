"""모터 ID 변경 — 반드시 모터를 '1개만' 연결한 상태에서 실행
사용: python3 set_id.py <새 ID>      예) python3 set_id.py 3
"""
import sys
from dynamixel_sdk import *

DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 57600
ADDR_ID = 7
ADDR_TORQUE_ENABLE = 64

if len(sys.argv) != 2:
    print(__doc__); quit()
new_id = int(sys.argv[1])
assert 0 <= new_id <= 252

port = PortHandler(DEVICENAME)
pkt = PacketHandler(2.0)
if not port.openPort() or not port.setBaudRate(BAUDRATE):
    print('포트 열기 실패'); quit()

try:
    data, result = pkt.broadcastPing(port)
    ids = sorted(data.keys()) if result == COMM_SUCCESS else []
    if len(ids) != 1:
        print(f'발견된 ID: {ids} → 모터를 정확히 1개만 연결하세요 (같은 ID 여러 개면 충돌)')
        quit()
    old_id = ids[0]
    if old_id == new_id:
        print(f'이미 ID {new_id} 입니다.'); quit()

    pkt.write1ByteTxRx(port, old_id, ADDR_TORQUE_ENABLE, 0)   # EEPROM 수정은 토크 OFF 필요
    r, e = pkt.write1ByteTxRx(port, old_id, ADDR_ID, new_id)
    if r != COMM_SUCCESS or e != 0:
        print('변경 실패:', pkt.getTxRxResult(r), pkt.getRxPacketError(e)); quit()

    _, r, _ = pkt.ping(port, new_id)
    print(f'ID {old_id} → {new_id} 변경 ' + ('성공' if r == COMM_SUCCESS else '확인 실패'))
finally:
    port.closePort()
