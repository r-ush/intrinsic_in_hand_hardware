import can
from typing import List
from .fts_communication_base import FTSCommunicationBase, GRAVITY_CONSTANT, D2R
from .fts_model_info import FTSensorModelInfo

import time
import sys

def unsigned32(n):
    return n & 0xFFFFFFFF

class FTSCommunicationIXXATCAN(FTSCommunicationBase):
    def __init__(self, model_name: str, channel: str, bitrate: int, id_list: List[int]):
        super().__init__()
        self.ftsModelInfo = FTSensorModelInfo()
        self.ftsModelInfo.setFTSensorInfo(model_name)
        self.id_list = id_list
        self.numSensors = len(id_list)

        self.can_id = 0x102
        self.channel = channel
        self.bitrate = bitrate
        self.bus = None

        self.ftValue = [[] for _ in range(self.numSensors)]
        self.accValue = [[] for _ in range(self.numSensors)]
        for i in range(self.numSensors):
            self.ftValue[i] = [0.0] * 6
            self.accValue[i] = [0.0] * 6

        self.initialize()

    def initialize(self):
        try:
            self.bus = can.interface.Bus(channel=self.channel, interface='socketcan', bitrate=self.bitrate)
        except Exception as e:
            print(f"CAN 버스 초기화 오류: {e}")
            return False
        return True

    def sendStartForceRead(self):
        for sensor_id in self.id_list:
            message = can.Message(arbitration_id=self.can_id, data=[sensor_id, 0x03, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00], is_extended_id=False)
            try:
                self.bus.send(message)
            except Exception:
                print(f"센서 ID {sensor_id}에 대한 힘 읽기 시작 메시지 전송 실패")

    def sendStartAccRead(self):
        for sensor_id in self.id_list:
            message = can.Message(arbitration_id=self.can_id, data=[sensor_id, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00], is_extended_id=False)
            try:
                self.bus.send(message)
            except Exception:
                print(f"센서 ID {sensor_id}에 대한 가속도 읽기 시작 메시지 전송 실패")

    def sendZeroSetCommand(self):
        for sensor_id in self.id_list:
            message = can.Message(arbitration_id=self.can_id, data=[sensor_id, 0x02,  0x00, 0x00, 0x00, 0x00, 0x00, 0x00], is_extended_id=False)
            try:
                self.bus.send(message)
            except Exception:
                print(f"센서 ID {sensor_id}에 대한 제로셋 명령 전송 실패")

    def read(self):
        try:
            message = self.bus.recv(timeout=1.0)
            for sensor_index, sensor_id in enumerate(self.id_list):
                if message.arbitration_id in [sensor_id + i for i in range(4)]:
                    data_type = message.arbitration_id - sensor_id
                    if data_type == 0:  # 힘 읽기
                        for i in range(3):
                            self.ftValue[sensor_index][i] = (unsigned32(message.data[1 + 2*i]) + unsigned32(message.data[2*i]) * 256 - 32767) / self.ftsModelInfo.c2fCoeff - self.ftsModelInfo.c2fBias
                    elif data_type == 1:  # 토크 읽기
                        for i in range(3):
                            self.ftValue[sensor_index][i+3] = (unsigned32(message.data[1 + 2*i]) + unsigned32(message.data[2*i]) * 256 - 32767) / self.ftsModelInfo.c2tCoeff - self.ftsModelInfo.c2tBias
                    elif data_type == 2:  # 선형 가속도 읽기
                        for i in range(3):
                            self.accValue[sensor_index][i] = ((int(message.data[1 + 2*i]) + int(message.data[2 + 2*i]) * 256) * 2 - self.ftsModelInfo.acclBitFullRange) / self.ftsModelInfo.acclBitReadRange * GRAVITY_CONSTANT
                    elif data_type == 3:  # 각가속도 읽기
                        for i in range(3):
                            self.accValue[sensor_index][i+3] = ((int(message.data[1 + 2*i]) + int(message.data[2 + 2*i]) * 256) * 2 - self.ftsModelInfo.accaBitFullRange) / self.ftsModelInfo.accaBitReadRange * D2R
                    else:
                        return False
            return True
        except Exception as e:
            print(f"CAN 메시지 읽기 오류: {e}")
            return False
        
