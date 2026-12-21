#!/usr/bin/env python3
"""Zero of the hand's motors: put the connected fingers straight (along the plate edge), then run.

    python3 hand_calibrate.py               # zero = present ticks of every connected motor (IDs 1-4)
    python3 hand_calibrate.py --flip 3      # reverse the direction of ID3 (if RViz bends the wrong way)
Run with the launch stopped (it needs the motor port).
"""
import argparse
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
CALIB = HERE / "hand_calib.json"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flip", type=int, nargs="*", default=[])
    ap.add_argument("--device", default="/dev/ttyUSB0")
    args = ap.parse_args()
    calib = json.loads(CALIB.read_text(encoding="utf-8"))
    if args.flip:
        for i in args.flip:
            calib["sign"][str(i)] *= -1
            print(f"ID{i} 방향 반전 -> sign {calib['sign'][str(i)]}")
    else:
        from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
        port, pkt = PortHandler(args.device), PacketHandler(2.0)
        if not (port.openPort() and port.setBaudRate(57600)):
            raise SystemExit(f"{args.device} 열기 실패 (launch나 위자드가 쓰는 중)")
        for i in (1, 2, 3, 4):
            pos, res, _ = pkt.read4ByteTxRx(port, i, 132)
            if res != COMM_SUCCESS:
                print(f"ID{i}: 응답 없음 (그대로 둠)")
                continue
            pos = pos - (1 << 32) if pos > 0x7FFFFFFF else pos
            calib["zero"][str(i)] = int(pos % 4096)
            print(f"ID{i}: 0점 = {pos % 4096}")
        port.closePort()
    CALIB.write_text(json.dumps(calib, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"저장: {CALIB}")


if __name__ == "__main__":
    main()
