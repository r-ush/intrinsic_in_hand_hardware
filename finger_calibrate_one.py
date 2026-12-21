#!/usr/bin/env python3
"""Zero and direction of the single finger on the AFT200 (joint1 = ID4 lower motor, joint2 = ID3 upper motor) -> finger_calib.json.
The motors do the moving; you only look and type.

python3 finger_calibrate_one.py                # IDs 4 3 (joint1 = ID4 lower, joint2 = ID3 upper), test bend 30 deg
python3 finger_calibrate_one.py 3 4 --test 20  # other IDs / test angle
python3 finger_calibrate_one.py --hand         # old way: torque off, you bend the joints by hand

1) Torque ON at the present pose. For joint1, then joint2: nudge the joint from the keyboard until the
   finger is straight up from the sensor (check with a square), then empty Enter.
     +  -     1 deg          ++  --   5 deg          .  ,   0.2 deg          a number: that many deg
2) Each motor turns exactly +test deg by itself and comes back. Answer whether the finger bent towards
   sensor +Y (the green "sensor +Y" arrow in RViz = the side the CAD fingertip is bent to).
3) Saved. The motors stay ON holding the straight pose (so the finger does not drop).
   Torque off: python3 finger_joint_state_node.py --ros-args -p release_now:=true
Only the entries of these IDs in finger_calib.json are changed. Do not run other motor programs meanwhile.
"""
import json
import sys
import time
from pathlib import Path

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

CALIB = Path(__file__).resolve().parent / "finger_calib.json"
ADDR_OPERATING_MODE = 11
ADDR_CURRENT_LIMIT = 38
ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_CURRENT = 102
ADDR_PROFILE_ACCELERATION = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
MODE_CURRENT_BASED_POSITION = 5
TICK_PER_DEG = 4096 / 360
GOAL_CURRENT = 300  # 1 = 2.69 mA (about 0.8 A): enough to hold the finger, stalls gently if it hits something
PROFILE_VELOCITY = 20  # 1 = 0.229 rpm -> about 27 deg/s
STEPS = {"+": 1.0, "-": -1.0, "++": 5.0, "--": -5.0, ".": 0.2, ",": -0.2}


class Motors:
    def __init__(self, ids):
        self.ids = ids
        self.port, self.pkt = PortHandler("/dev/ttyUSB0"), PacketHandler(2.0)
        if not self.port.openPort() or not self.port.setBaudRate(57600):
            raise SystemExit("/dev/ttyUSB0 열기 실패 (다른 모터 프로그램 종료, 권한 확인)")
        self.goal = {}

    def check(self, i, r, e, what):
        if r != COMM_SUCCESS or e & 0x7F:
            raise SystemExit(f"ID{i} {what} 실패: {self.pkt.getTxRxResult(r) if r != COMM_SUCCESS else self.pkt.getRxPacketError(e)}")

    def tick(self, i):
        v, r, e = self.pkt.read4ByteTxRx(self.port, i, ADDR_PRESENT_POSITION)
        self.check(i, r, e, "위치 읽기")
        return v - (1 << 32) if v > 0x7FFFFFFF else v

    def torque(self, i, on):
        self.check(i, *self.pkt.write1ByteTxRx(self.port, i, ADDR_TORQUE_ENABLE, int(on)), "토크")

    def hold_here(self):
        """Current-based position mode, goal = present position, torque on (no jump)."""
        for i in self.ids:
            self.torque(i, False)
            self.check(i, *self.pkt.write1ByteTxRx(self.port, i, ADDR_OPERATING_MODE, MODE_CURRENT_BASED_POSITION),
                       "모드")
            limit, r, e = self.pkt.read2ByteTxRx(self.port, i, ADDR_CURRENT_LIMIT)
            self.check(i, *self.pkt.write2ByteTxRx(self.port, i, ADDR_GOAL_CURRENT, min(GOAL_CURRENT, limit or GOAL_CURRENT)),
                       "전류 제한")
            self.check(i, *self.pkt.write4ByteTxRx(self.port, i, ADDR_PROFILE_ACCELERATION, 0), "가속")
            self.check(i, *self.pkt.write4ByteTxRx(self.port, i, ADDR_PROFILE_VELOCITY, PROFILE_VELOCITY), "속도")
            self.goal[i] = self.tick(i)
            self.move_to(i, self.goal[i], wait=False)
            self.torque(i, True)

    def move_to(self, i, goal, wait=True):
        self.goal[i] = goal
        self.check(i, *self.pkt.write4ByteTxRx(self.port, i, ADDR_GOAL_POSITION, goal & 0xFFFFFFFF), "목표 위치")
        t0 = time.time()
        while wait and time.time() - t0 < 4.0:
            if abs(self.tick(i) - goal) < 0.7 * TICK_PER_DEG:
                break
            time.sleep(0.02)
        time.sleep(0.3 if wait else 0.0)
        return (self.tick(i) - goal) / TICK_PER_DEG  # remaining error, deg


def ask_yes(prompt):
    while True:
        a = input(prompt).strip().lower()
        if a in ("y", "n"):
            return a == "y"
        print("  y 또는 n")


def calibrate_with_motors(m, test_deg):
    m.hold_here()
    print("토크 ON (현재 자세 유지).")
    zero = {}
    for k, i in enumerate(m.ids):
        print(f"\n[관절{k + 1} = ID{i}] 손가락이 센서에서 수직으로 곧게 서도록 맞추세요"
              f"{' (관절1이 수직, 관절2는 관절1과 일직선)' if k else ' (링크1이 센서 면에 수직)'}.")
        print("  +/- 1°, ++/-- 5°, ./, 0.2°, 숫자 = 그만큼(°), 빈 Enter = 이 위치가 0점")
        start = m.goal[i]
        while True:
            cmd = input(f"  ID{i} 이동량 {(m.goal[i] - start) / TICK_PER_DEG:+.1f}° > ").strip()
            if cmd == "":
                break
            try:
                step = STEPS[cmd] if cmd in STEPS else float(cmd)
            except ValueError:
                print("  알 수 없는 입력")
                continue
            if abs(step) > 45:
                print("  한 번에 45°까지만")
                continue
            err = m.move_to(i, m.goal[i] + int(round(step * TICK_PER_DEG)))
            if abs(err) > 1.0:
                print(f"  목표에서 {err:+.1f}° 남음: 걸렸거나 힘이 부족합니다. 반대로 돌려 보세요.")
        zero[i] = m.goal[i]

    sign = {}
    for k, i in enumerate(m.ids):
        input(f"\n[관절{k + 1} = ID{i}] Enter를 누르면 +{test_deg:g}° 돌아갑니다 (손 떼고 지켜보세요) ")
        err = m.move_to(i, zero[i] + int(round(test_deg * TICK_PER_DEG)))
        if abs(err) > 2.0:
            print(f"  {test_deg - abs(err):.0f}°쯤에서 멈췄습니다(걸림). 방향 판단에는 충분합니다.")
        sign[i] = 1 if ask_yes("  손가락이 센서 +Y 쪽(RViz 초록 화살표, CAD에서 손끝이 굽어 있는 쪽)으로 굽었나요? (y/n) ") else -1
        m.move_to(i, zero[i])
        print(f"  ID{i}: sign {sign[i]:+d}, 0점으로 복귀")
    return zero, sign


def calibrate_by_hand(m):
    for i in m.ids:
        m.torque(i, False)
    input("토크 OFF. 손가락을 센서에서 수직으로 똑바로 편 자세로 잡고 Enter ")
    zero = {i: m.tick(i) for i in m.ids}
    sign = {}
    for k, i in enumerate(m.ids):
        input(f"관절{k + 1} (ID{i})만 센서 +Y 쪽으로 약 30° 굽히고 Enter ")
        d = (m.tick(i) - zero[i]) / TICK_PER_DEG
        if abs(d) < 10:
            raise SystemExit(f"ID{i}: {d:.1f}°만 움직였습니다. 더 크게 굽혀서 다시 실행하세요.")
        sign[i] = 1 if d > 0 else -1
        print(f"  ID{i}: {d:+.1f}° → sign {sign[i]:+d}")
        input("  다시 똑바로 펴고 Enter ")
    return zero, sign


def main():
    args = sys.argv[1:]
    hand = "--hand" in args
    test_deg = 30.0
    if "--test" in args:
        test_deg = float(args[args.index("--test") + 1])
        del args[args.index("--test"):args.index("--test") + 2]
    ids = [int(a) for a in args if a != "--hand"] or [4, 3]
    print(f"모터 ID {ids} (관절1 = ID{ids[0]}, 관절2 = ID{ids[1]})")
    m = Motors(ids)
    try:
        zero, sign = calibrate_by_hand(m) if hand else calibrate_with_motors(m, test_deg)
        calib = json.loads(CALIB.read_text(encoding="utf-8")) if CALIB.exists() else {"zero": {}, "sign": {}}
        for i in ids:
            calib["zero"][str(i)] = zero[i] % 4096
            calib["sign"][str(i)] = sign[i]
        calib["one_finger_ids"] = [str(i) for i in ids]
        calib["note_one_finger"] = (f"IDs {ids}: finger_calibrate_one.py{' --hand' if hand else ''}, "
                                    f"0 = straight up from the sensor, + = towards sensor +Y, "
                                    f"{time.strftime('%Y-%m-%d %H:%M:%S')}")
        CALIB.write_text(json.dumps(calib, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n저장: {CALIB}")
        print("  " + ", ".join(f"ID{i}: 0점 {zero[i] % 4096}, sign {sign[i]:+d}" for i in ids))
        if not hand:
            print("모터는 곧게 편 자세로 토크 ON 유지 중입니다. 끄려면 손가락을 잡고:\n"
                  "  python3 ~/kotaiho/in_hand_project/finger_joint_state_node.py --ros-args -p release_now:=true")
    except (KeyboardInterrupt, EOFError):
        print("\n중단: 저장하지 않았습니다. 토크는 켜진 상태 그대로입니다.")
    finally:
        m.port.closePort()


if __name__ == "__main__":
    main()
