import socket
import struct
from typing import List
from .fts_communication_base import FTSCommunicationBase
from .fts_model_info import FTSensorModelInfo

BUF_SIZE = 14

class CommProtocolECAN:
    def __init__(self):
        self.buf = bytearray(BUF_SIZE)

class FTSCommunicationECAN(FTSCommunicationBase):
    def __init__(self, model_name: str, ip: str, port: int, id_list: List[int]):
        super().__init__()
        self.ftsModelInfo = FTSensorModelInfo()
        self.ftsModelInfo.setFTSensorInfo(model_name)
        self.id_list = id_list
        self.numSensors = len(id_list)

        self.sock = None
        self.serverAddr = (ip, port)
        self.message = bytearray(BUF_SIZE)

        self.ftValue = [[] for _ in range(self.numSensors)]
        self.accValue = [[] for _ in range(self.numSensors)]
        for i in range(self.numSensors):
            self.ftValue[i] = [0.0] * 6
            self.accValue[i] = [0.0] * 6

        self.bufInitFts = []
        self.bufInitAcc = []
        self.bufZeroset = []
        for sensor_id in self.id_list:
            self.bufInitFts.append(self.setProtocolBuf(0x04, 0x00, 0x00, 0x01, 0x02, 0x06, sensor_id, 0x03, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00))
            self.bufInitAcc.append(self.setProtocolBuf(0x04, 0x00, 0x00, 0x01, 0x02, 0x06, sensor_id, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00))
            self.bufZeroset.append(self.setProtocolBuf(0x04, 0x00, 0x00, 0x01, 0x02, 0x06, sensor_id, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00))

        self.initialize()

    def setProtocolBuf(self, *args):
        protocol = CommProtocolECAN()
        for i, value in enumerate(args):
            protocol.buf[i] = value
        return protocol

    def initialize(self):
        print("initialize")
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.connect(self.serverAddr)
        except socket.error as e:
            print("error")
            print(f"Socket error: {e}")
            input()
            return False

        self.sendStartForceRead()
        self.socketCommRecv()
        return True

    def sendStartForceRead(self):
        for buf in self.bufInitFts:
            self.socketCommSend(buf.buf)

    def sendStartAccRead(self):
        for buf in self.bufInitAcc:
            self.socketCommSend(buf.buf)

    def sendZeroSetCommand(self):
        for buf in self.bufZeroset:
            self.socketCommSend(buf.buf)

    def read(self):
        self.socketCommRecv()
        # print(self.message)
        for j, sensor_id in enumerate(self.id_list):
            if self.message[4] in [sensor_id + i for i in range(4)]:
                data_type = self.message[4] - sensor_id
                # print(sensor_id, data_type)
                if data_type == 0:  # force read
                    for i in range(3):
                        self.ftValue[j][i] = (int(self.message[6 + 2*i]) * 256 + int(self.message[7 + 2*i])) / self.ftsModelInfo.c2fCoeff - self.ftsModelInfo.c2fBias
                elif data_type == 1:  # torque read
                    for i in range(3):
                        self.ftValue[j][i+3] = (int(self.message[6 + 2*i]) * 256 + int(self.message[7 + 2*i])) / self.ftsModelInfo.c2tCoeff - self.ftsModelInfo.c2tBias
                elif data_type == 2:  # linear acceleration read
                    for i in range(3):
                        self.accValue[j][i] = ((int(self.message[6 + 2*i]) * 256 + int(self.message[7 + 2*i])) * 2 - self.ftsModelInfo.acclBitFullRange) / self.ftsModelInfo.acclBitReadRange * GRAVITY_CONSTANT
                elif data_type == 3:  # angular acceleration read
                    for i in range(3):
                        self.accValue[j][i+3] = ((int(self.message[6 + 2*i]) * 256 + int(self.message[7 + 2*i])) * 2 - self.ftsModelInfo.accaBitFullRange) / self.ftsModelInfo.accaBitReadRange * D2R
                return True
        return False

    def socketCommSend(self, buf):
        try:
            return self.sock.send(buf)
        except socket.error as e:
            print(f"Send failed: {e}")
            return -1

    def socketCommRecv(self):
        try:
            data = self.sock.recv(BUF_SIZE)
            self.message[:] = data
            return self.message
        except socket.error as e:
            print(f"Receive failed: {e}")
            return None