import numpy as np
import sys

class SensorParameters:
    def __init__(self, model_name, c2f_coeff, c2f_bias, c2t_coeff, c2t_bias,
                 accl_bit_full_range, accl_bit_read_range,
                 acca_bit_full_range, acca_bit_read_range,
                 nominal_force_range, nominal_torque_range, max_sample_rate):
        self.modelName = model_name
        self.c2fCoeff = c2f_coeff
        self.c2fBias = c2f_bias
        self.c2tCoeff = c2t_coeff
        self.c2tBias = c2t_bias
        self.acclBitFullRange = accl_bit_full_range
        self.acclBitReadRange = accl_bit_read_range
        self.accaBitFullRange = acca_bit_full_range
        self.accaBitReadRange = acca_bit_read_range
        self.nominalForceRange = nominal_force_range
        self.nominalTorqueRange = nominal_torque_range
        self.maxSampleRate = max_sample_rate

class FTSensorModelInfo:
    def __init__(self):
        self.modelName = ""
        self.c2fCoeff = 0
        self.c2fBias = 0
        self.c2tCoeff = 0
        self.c2tBias = 0
        self.acclBitFullRange = 0
        self.acclBitReadRange = 0
        self.accaBitFullRange = 0
        self.accaBitReadRange = 0
        self.nominalForceRange = 0.0
        self.nominalTorqueRange = 0.0
        self.maxSampleRate = 0

    def setFTSensorInfo(self, model_name):
        sensor_params = self.sensorParametersMap().get(model_name)
        if sensor_params:
            self.modelName = sensor_params.modelName
            self.c2fCoeff = sensor_params.c2fCoeff
            self.c2fBias = sensor_params.c2fBias
            self.c2tCoeff = sensor_params.c2tCoeff
            self.c2tBias = sensor_params.c2tBias
            self.acclBitFullRange = sensor_params.acclBitFullRange
            self.acclBitReadRange = sensor_params.acclBitReadRange
            self.accaBitFullRange = sensor_params.accaBitFullRange
            self.accaBitReadRange = sensor_params.accaBitReadRange
            self.nominalForceRange = sensor_params.nominalForceRange
            self.nominalTorqueRange = sensor_params.nominalTorqueRange
            self.maxSampleRate = sensor_params.maxSampleRate
            print(f"[FTS Information Load] {model_name} model.")
        else:
            self.errorHandling("[FTS Information Load] Failed to load FTS.")
            self.modelName = "failed"
            self.c2fCoeff = -1
            self.c2fBias = -1
            self.c2tCoeff = -1
            self.c2tBias = -1
            self.acclBitFullRange = -1
            self.acclBitReadRange = -1
            self.accaBitFullRange = -1
            self.accaBitReadRange = -1
            self.nominalForceRange = -1
            self.nominalTorqueRange = -1
            self.maxSampleRate = -1

    @staticmethod
    def sensorParametersMap():
        return {
            "AFT200": SensorParameters("AFT200", 100, 300, 500, 50, 65535, 16384, 65535, 35768 // 250, 200, 15, 1000),
            # "AFT20": SensorParameters("AFT20", 100, 300, 500, 50, 65535, 16384, 65535, 35768 // 250, 200, 15, 1000),
            "AFT50": SensorParameters("AFT50", 300, 100, 50000, 0.6, 65535, 16384, 65535, 35768 // 250, 50, 0.25, 100)
        }

    @staticmethod
    def errorHandling(message):
        print(message, file=sys.stderr)
        sys.exit(1)
