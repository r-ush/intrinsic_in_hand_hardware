#!/usr/bin/env python3
"""AIDIN AFT200-D80 force/torque reader through a Systembase eCAN in TCP Server mode.

Run:     python3 ft_reader.py
Import:  from ft_reader import AFT200
         with AFT200("192.168.0.21") as sensor:
             sensor.start()
             print(sensor.read().fz)
"""
import argparse
import csv
import socket
import struct
import sys
import time
from dataclasses import astuple, dataclass, fields

DEFAULT_IP = "192.168.0.21"
DEFAULT_PORT = 4001

FRAME_LEN = 14  # eCAN frame: TYPE(1) ID(4, big-endian) DLC(1) DATA(8)
TYPE_STD_DATA = 0x04
TYPE_ERROR = 0xFF
COMMAND_CAN_ID = 0x102
COMMAND_DLC = 6

MODE_BIAS = 0x02
MODE_STREAM = 0x03
MODE_SAMPLE_RATE = 0x05

BIAS_SETTLE_SEC = 0.5

BUS_STATUS = {
    0x00: "Error Active (정상)",
    0x01: "Error Passive",
    0x02: "에러 카운터 96 도달",
    0x03: "Error Passive, 에러 카운터 96 도달",
    0x04: "Bus off",
    0x05: "Error Passive, Bus off",
    0x06: "에러 카운터 96 도달, Bus off",
    0x07: "Error Passive, 에러 카운터 96 도달, Bus off",
}
LAST_ERROR = {
    0: "No Error",
    1: "Stuff Error",
    2: "Form Error",
    3: "Ack Error (응답하는 노드 없음)",
    4: "Bit Error (High)",
    5: "Bit Error (Low)",
    6: "CRC Error",
}


class NoDataError(TimeoutError):
    """No complete force/torque sample arrived before the timeout."""


@dataclass(frozen=True)
class Wrench:
    """Force in N, torque in Nm, time in Unix seconds."""

    time: float
    fx: float
    fy: float
    fz: float
    tx: float
    ty: float
    tz: float


class AFT200:
    def __init__(self, ip=DEFAULT_IP, port=DEFAULT_PORT, sensor_id=1, temp_comp=True, timeout=1.0):
        self.sensor_id = sensor_id
        self.temp_flag = 0x01 if temp_comp else 0x00
        self.timeout = timeout
        self.resync_bytes = 0
        self._force_id = sensor_id
        self._torque_id = sensor_id + 1
        self._buf = bytearray()
        self._force = None
        self._sock = socket.create_connection((ip, port), timeout=timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        self._sock.close()

    def _send_command(self, *data):
        payload = bytes((self.sensor_id, *data)).ljust(8, b"\x00")
        self._sock.sendall(struct.pack(">BIB", TYPE_STD_DATA, COMMAND_CAN_ID, COMMAND_DLC) + payload)

    def set_sample_rate(self, hz):
        """Set the sensor output rate (100-1000 Hz)."""
        if not 100 <= hz <= 1000:
            raise ValueError("sample rate must be 100-1000 Hz")
        param = round(1_000_000 / hz)
        self._send_command(MODE_SAMPLE_RATE, param >> 8, param & 0xFF)

    def bias(self):
        """Zero the sensor at its current load. Call before start(), with the sensor at rest."""
        self._send_command(MODE_BIAS, self.temp_flag)
        time.sleep(BIAS_SETTLE_SEC)

    def start(self):
        """Start continuous force/torque output."""
        self._send_command(MODE_STREAM, self.temp_flag)

    def _is_frame_start(self, accept_error):
        kind = self._buf[0]
        if kind == TYPE_ERROR:
            return accept_error
        return kind == TYPE_STD_DATA and self._buf[1:3] == b"\x00\x00" and self._buf[5] <= 8

    def _next_frame(self, deadline, accept_error=False):
        """Return one 14-byte frame, realigning if the TCP stream is off by some bytes."""
        while True:
            while len(self._buf) >= FRAME_LEN:
                if not self._is_frame_start(accept_error):
                    del self._buf[0]
                    self.resync_bytes += 1
                    continue
                frame = bytes(self._buf[:FRAME_LEN])
                del self._buf[:FRAME_LEN]
                return frame

            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise NoDataError("no frame received before the timeout")
            self._sock.settimeout(remaining)
            try:
                chunk = self._sock.recv(4096)
            except socket.timeout as exc:
                raise NoDataError("no frame received before the timeout") from exc
            if not chunk:
                raise ConnectionError("eCAN closed the connection")
            self._buf += chunk

    def read(self, timeout=None):
        """Block until the next force frame and its torque frame arrive; return a Wrench."""
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            frame = self._next_frame(deadline)
            can_id = int.from_bytes(frame[1:5], "big")
            if frame[5] < 6:
                continue
            raw = struct.unpack(">3H", frame[6:12])
            if can_id == self._force_id:
                self._force = [value / 100 - 300 for value in raw]
            elif can_id == self._torque_id and self._force is not None:
                torque = [value / 500 - 50 for value in raw]
                wrench = Wrench(time.time(), *self._force, *torque)
                self._force = None
                return wrench

    def bus_status(self, timeout=1.0):
        """Ask the eCAN for its CAN error state; return (status, rec, tec, lec)."""
        self._sock.sendall(bytes([TYPE_ERROR]) + bytes(FRAME_LEN - 1))
        deadline = time.monotonic() + timeout
        while True:
            frame = self._next_frame(deadline, accept_error=True)
            if frame[0] == TYPE_ERROR:
                return frame[1], frame[2], frame[3], frame[4]


class AFT200SocketCAN:
    """Same interface as AFT200, through a USB-CAN adapter on Linux SocketCAN (e.g. CANable -> can0).

    Bring the interface up first (1 Mbps):  sudo ip link set can0 up type can bitrate 1000000
    """

    _FMT = "=IB3x8s"  # struct can_frame: id, dlc, pad, data

    def __init__(self, interface="can0", sensor_id=1, temp_comp=True, timeout=1.0):
        self.sensor_id = sensor_id
        self.temp_flag = 0x01 if temp_comp else 0x00
        self.timeout = timeout
        self.resync_bytes = 0
        self.interface = interface
        self._force_id = sensor_id
        self._torque_id = sensor_id + 1
        self._force = None
        self._sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self._sock.bind((interface,))

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        self._sock.close()

    def _send_command(self, *data):
        payload = bytes((self.sensor_id, *data)).ljust(8, b"\x00")
        self._sock.send(struct.pack(self._FMT, COMMAND_CAN_ID, COMMAND_DLC, payload))

    set_sample_rate = AFT200.set_sample_rate
    bias = AFT200.bias
    start = AFT200.start

    def read(self, timeout=None):
        """Block until the next force frame and its torque frame arrive; return a Wrench."""
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise NoDataError("no frame received before the timeout")
            self._sock.settimeout(remaining)
            try:
                frame = self._sock.recv(16)
            except socket.timeout as exc:
                raise NoDataError("no frame received before the timeout") from exc
            can_id, dlc, data = struct.unpack(self._FMT, frame)
            can_id &= socket.CAN_EFF_MASK
            if dlc < 6:
                continue
            raw = struct.unpack(">3H", data[:6])
            if can_id == self._force_id:
                self._force = [value / 100 - 300 for value in raw]
            elif can_id == self._torque_id and self._force is not None:
                torque = [value / 500 - 50 for value in raw]
                wrench = Wrench(time.time(), *self._force, *torque)
                self._force = None
                return wrench


def open_sensor(ip=DEFAULT_IP, port=DEFAULT_PORT, sensor_id=1, temp_comp=True, timeout=1.0, can_interface=""):
    """eCAN over TCP, or a SocketCAN interface (CANable) when can_interface is given."""
    if can_interface:
        return AFT200SocketCAN(can_interface, sensor_id, temp_comp, timeout)
    return AFT200(ip, port, sensor_id, temp_comp, timeout)


def parse_args():
    parser = argparse.ArgumentParser(description="AIDIN AFT200 F/T 값을 eCAN으로 읽습니다.")
    parser.add_argument("--ip", default=DEFAULT_IP)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--can", default="", help="SocketCAN 인터페이스 (예: can0, CANable 사용 시). 주면 eCAN 대신 사용")
    parser.add_argument("--sensor-id", type=int, default=1)
    parser.add_argument("--no-temp-comp", action="store_true", help="온도 보상 끄기")
    parser.add_argument("--bias", action="store_true", help="시작 전에 현재 하중을 영점으로 설정")
    parser.add_argument("--rate", type=int, help="센서 출력 주기 설정 [Hz], 100-1000")
    parser.add_argument("--duration", type=float, help="측정 시간 [s], 생략하면 Ctrl+C까지")
    parser.add_argument("--csv", help="모든 샘플을 저장할 CSV 경로")
    parser.add_argument("--print-hz", type=float, default=10.0, help="화면 출력 주기 [Hz], 0이면 끔")
    return parser.parse_args()


def report_no_data(sensor):
    print("F/T 데이터가 들어오지 않습니다.", file=sys.stderr)
    if isinstance(sensor, AFT200SocketCAN):
        print(f"`ip -details -statistics link show {sensor.interface}` 로 버스 상태(ERROR-ACTIVE/BUS-OFF)를 보고, "
              "배선(CAN H/L/GND), 종단 저항, bitrate 1000000, 센서 5V 전원을 확인하세요.", file=sys.stderr)
        return
    try:
        status, rec, tec, lec = sensor.bus_status()
    except (NoDataError, OSError):
        print("eCAN 상태 응답도 없습니다. Operation Mode가 TCP Server인지 확인하세요.", file=sys.stderr)
        return
    print(
        f"CAN 상태: {BUS_STATUS.get(status, hex(status))}, REC={rec}, TEC={tec}, "
        f"마지막 에러: {LAST_ERROR.get(lec, lec)}",
        file=sys.stderr,
    )
    print("배선, 종단 저항, Baudrate(1000 kbps), 센서 전원을 확인하세요.", file=sys.stderr)


def print_wrench(w):
    print(
        f"F[N] {w.fx:8.2f} {w.fy:8.2f} {w.fz:8.2f}   "
        f"T[Nm] {w.tx:8.3f} {w.ty:8.3f} {w.tz:8.3f}",
        flush=True,
    )


def run(sensor, args, writer):
    print_period = 1.0 / args.print_hz if args.print_hz > 0 else None
    count = 0
    first_time = last_time = next_print = None
    started = time.monotonic()
    try:
        while args.duration is None or time.monotonic() - started < args.duration:
            wrench = sensor.read()
            now = time.monotonic()
            count += 1
            first_time = first_time if first_time is not None else now
            last_time = now
            if writer:
                writer.writerow(astuple(wrench))
            if print_period is not None and (next_print is None or now >= next_print):
                print_wrench(wrench)
                next_print = now + print_period
    except KeyboardInterrupt:
        print()
    except NoDataError:
        report_no_data(sensor)
        return 1

    rate = (count - 1) / (last_time - first_time) if count > 1 and last_time > first_time else 0.0
    print(f"샘플 {count}개, 평균 {rate:.1f} Hz, 재정렬 {sensor.resync_bytes} bytes")
    return 0 if count else 1


def main():
    args = parse_args()
    try:
        sensor = open_sensor(args.ip, args.port, args.sensor_id, not args.no_temp_comp, 2.0, args.can)
    except OSError as exc:
        if args.can:
            print(f"{args.can} 열기 실패: {exc}", file=sys.stderr)
            print(f"CANable이 꽂혀 있고 can0이 만들어졌는지 확인하세요: ip -br link | grep {args.can}\n"
                  f"  없으면: sudo slcand -o -c -s8 /dev/ttyACM0 {args.can} && sudo ip link set {args.can} up",
                  file=sys.stderr)
        else:
            print(f"{args.ip}:{args.port} 연결 실패: {exc}", file=sys.stderr)
            print("경로, eCAN 전원, 다른 프로그램의 접속 여부를 확인하세요.", file=sys.stderr)
        return 1

    with sensor:
        if args.rate is not None:
            sensor.set_sample_rate(args.rate)
        if args.bias:
            sensor.bias()
        sensor.start()

        if not args.csv:
            return run(sensor, args, None)
        with open(args.csv, "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow([field.name for field in fields(Wrench)])
            return run(sensor, args, writer)


if __name__ == "__main__":
    sys.exit(main())
