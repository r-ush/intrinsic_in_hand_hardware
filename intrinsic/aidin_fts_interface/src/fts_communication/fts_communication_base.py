from abc import ABC, abstractmethod
import math
import numpy as np

GRAVITY_CONSTANT = 9.81
D2R = math.pi / 180
R2D = 180 / math.pi

class FTSCommunicationBase(ABC):
    def __init__(self):
        # 센서 모델의 사양 정보
        self.ftsModelInfo = None

        # 측정된 FTS 값
        self.ftValue = []

        # 측정된 IMU 값
        self.accValue = []

    @abstractmethod
    def initialize(self):
        """F/T 센서 읽기를 위한 통신 초기화 함수"""
        pass

    @abstractmethod
    def sendStartForceRead(self):
        """F/T 센서 읽기를 시작하기 위한 프로토콜 전송 함수"""
        pass

    @abstractmethod
    def sendStartAccRead(self):
        """가속도계 읽기를 시작하기 위한 프로토콜 전송 함수"""
        pass

    @abstractmethod
    def sendZeroSetCommand(self):
        """제로셋을 설정하기 위한 프로토콜 전송 함수"""
        pass

    @abstractmethod
    def read(self):
        """스레드를 위한 읽기 함수"""
        pass

    def getFTValue(self, i):
        """F/T 센서 값 반환"""
        return self.ftValue[i]

    def getAccValue(self, i):
        """가속도계 값 반환"""
        return self.accValue[i]
