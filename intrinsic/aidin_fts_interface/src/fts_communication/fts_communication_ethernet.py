from .fts_communication_base import FTSCommunicationBase

class FTSCommunicationEthernet(FTSCommunicationBase):
    def __init__(self, ip, port):
        self.ip = ip
        self.port = port
        # 여기에 이더넷 통신 초기화 코드 추가

    def initialize(self):
        """F/T 센서 읽기를 위한 통신 초기화 함수"""
        pass

    def sendStartForceRead(self):
        """F/T 센서 읽기를 시작하기 위한 프로토콜 전송 함수"""
        pass

    def sendStartAccRead(self):
        """가속도계 읽기를 시작하기 위한 프로토콜 전송 함수"""
        pass

    def sendZeroSetCommand(self):
        """제로셋을 설정하기 위한 프로토콜 전송 함수"""
        pass

    def read(self):
        """스레드를 위한 읽기 함수"""
        pass