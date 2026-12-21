#!/usr/bin/env python3
"""One finger's DYNAMIXEL joint angles -> /finger/joint_states (for contact_sensing part:=finger).

python3 finger_joint_state_node.py                              # read only (torque untouched: move by hand
                                                                #  with torque off, or by another setting)
python3 finger_joint_state_node.py --ros-args -p hold:=true     # torque on at the present pose: one rigid finger
python3 finger_joint_state_node.py --ros-args -p control:=true  # also drive the motors from /finger/joint_cmd
python3 finger_joint_state_node.py --ros-args -p fake:=true     # no motors: angles from parameters
    ros2 param set /finger_joint_state theta_deg "[0.0, 30.0]"  # (fake) set joint1, joint2 [deg]

Angles follow finger_calib.json (finger_calibrate_one.py): 0 = finger straight up from the sensor,
+ = bending towards the side the CAD fingertip is bent to (sensor +Y). Published in rad, names joint1, joint2.

/finger/joint_cmd  std_msgs/Float64MultiArray  [joint1, joint2] in deg (control:=true only).
  ros2 topic pub --once /finger/joint_cmd std_msgs/msg/Float64MultiArray "{data: [0.0, 30.0]}"
Motor IDs: parameter ids, default [4, 3] (joint1 = ID4 lower motor, joint2 = ID3 upper motor); [0] = first pair that answers.
Only one program may use /dev/ttyUSB0: do not run finger_joint.py / finger_roll.py at the same time.
"""
import json
import time
import math
from pathlib import Path

import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, Int32MultiArray

HERE = Path(__file__).resolve().parent
TICK_PER_DEG = 4096 / 360
ADDR_OPERATING_MODE = 11
ADDR_CURRENT_LIMIT = 38
ADDR_TORQUE_ENABLE = 64
ADDR_POSITION_D_GAIN = 80
ADDR_POSITION_I_GAIN = 82
ADDR_POSITION_P_GAIN = 84
ADDR_GOAL_CURRENT = 102
ADDR_PROFILE_ACCELERATION = 108
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_PRESENT_POSITION = 132
MODE_POSITION = 3  # single turn, goal 0..4095, current limited only by Current Limit (38)
MODE_CURRENT_BASED_POSITION = 5
JOINT_LIMITS_DEG = [(-45.0, 90.0), (0.0, 120.0)]  # commands are clamped to these


def signed32(v):
    return v - (1 << 32) if v > 0x7FFFFFFF else v


class FingerJointState(Node):
    def __init__(self):
        super().__init__("finger_joint_state")
        self.ids = [int(i) for i in self.declare_parameter("ids", [4, 3]).value if int(i) > 0]  # [0] = auto
        self.device = self.declare_parameter("device", "/dev/ttyUSB0").value
        self.baud = self.declare_parameter("baudrate", 57600).value
        calib_path = self.declare_parameter("calib", str(HERE / "finger_calib.json")).value
        rate = self.declare_parameter("rate", 50.0).value
        self.fake = self.declare_parameter("fake", False).value
        self.control = self.declare_parameter("control", False).value
        self.hold = self.declare_parameter("hold", False).value or self.control
        self.declare_parameter("release_on_exit", False)
        release_now = self.declare_parameter("release_now", False).value  # just torque off and quit
        # Hold: the finger is a lever on joint1 (10 N at 15 cm = 1.5 N m), so allow the full current limit
        # (-1) and a stiffer position loop; 300 (0.8 A, about 1 N m on the XM430-W210) let it give way.
        goal_current = self.declare_parameter("goal_current", -1).value  # 1 = 2.69 mA, -1 = current limit
        # P sets stiffness; I removes the steady sag under a constant push or the finger's weight
        self.p_gain = self.declare_parameter("position_p_gain", 4800).value  # factory 800; 4800 chosen by user (2026-11-20)
        self.i_gain = self.declare_parameter("position_i_gain", 50).value  # factory 0; 300 made ID3 buzz (2026-11-20), 50 is small
        self.d_gain = self.declare_parameter("position_d_gain", 4700).value  # value found in the motors (Wizard)
        self.osc_ticks = {}  # first second after torque on: check the gains do not make the joints buzz
        self.recent = {}  # last 0.5 s of ticks per motor: buzz watchdog while running (e.g. when pressed)
        # gains to fall back to, one step per detected buzz
        # floor 1600: at 800 the hand's fingers gave way by 2.5 deg under a 10 N press (2026-11-24)
        self.fallback = [g for g in ((3200, 50), (2400, 0), (1600, 0)) if g[0] < self.p_gain or g[1] < self.i_gain]
        self.yield_warn_deg = self.declare_parameter("yield_warn_deg", 0.5).value
        if self.control and int(goal_current) < 0:
            goal_current = 300  # commanded moves: keep the gentle limit
        # operating mode while holding: 3 = position (default, stiffest), 5 = current-based position
        self.op_mode = int(self.declare_parameter("operating_mode", 5 if self.control else 3).value)
        self.hold_ticks = None
        # move profile (slider / bent_check goals): trapezoid, max speed + ramp; both 0 = jump at full speed
        velocity = self.declare_parameter("profile_velocity", 30).value  # 1 = 0.229 rpm (30 = 41 deg/s), 0 = no limit
        self.accel = self.declare_parameter("profile_acceleration", 8).value  # 1 = 21.5 deg/s^2 (8 = 172), 0 = no ramp
        self.declare_parameter("theta_deg", self.cad_angles())
        topic = self.declare_parameter("topic", "/finger/joint_states").value
        # names = "id" -> joint names id1, id2, ... (two-finger hand); default joint1, joint2 in ID order
        self.name_style = self.declare_parameter("joint_names", "order").value
        allow_missing = self.declare_parameter("allow_missing", False).value  # hand: skip motors not connected
        self.pub = self.create_publisher(JointState, topic, 10)
        self.orig_mode = {}

        if not self.fake:
            from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler
            self.ok = COMM_SUCCESS
            calib = json.loads(Path(calib_path).read_text(encoding="utf-8"))
            self.port = PortHandler(self.device)
            self.pkt = PacketHandler(2.0)
            if not self.port.openPort() or not self.port.setBaudRate(self.baud):
                raise SystemExit(f"{self.device} 열기 실패: 다른 모터 프로그램이 쓰는 중이거나 권한 없음. "
                                 f"권한: sudo usermod -aG dialout $USER 후 재로그인 "
                                 f"(당장은 sudo chmod a+rw {self.device})")
            if not self.ids:
                self.ids = self.detect_pair()
            if allow_missing:
                found = [i for i in self.ids if self.pkt.ping(self.port, i)[1] == COMM_SUCCESS]
                if len(found) < len(self.ids):
                    self.get_logger().warning(f"응답 없는 모터 {sorted(set(self.ids) - set(found))}: 화면에서 CAD 자세로 둡니다")
                if not found:
                    raise SystemExit(f"모터 {self.ids} 모두 응답 없음 (전원, 케이블 확인)")
                self.ids = found
            self.zero = {i: calib["zero"][str(i)] for i in self.ids}
            self.sign = {i: calib["sign"][str(i)] for i in self.ids}
            # per-motor goal-tick limits (hand_calib.json "tick_range"); others use tick_min..tick_max
            self.tick_range = {int(k): (int(v[0]), int(v[1])) for k, v in calib.get("tick_range", {}).items()}
            if not calib.get("hand") and any(str(i) not in calib.get("one_finger_ids", []) for i in self.ids):
                self.get_logger().warning(
                    f"finger_calib.json의 ID{self.ids} 0점이 조립 후 보정값이 아닙니다: 화면 모양이 실제와 다를 수 있음. "
                    f"python3 finger_calibrate_one.py {' '.join(map(str, self.ids))} 를 한 번 실행하세요.")
            if release_now:
                for i in self.ids:
                    self.pkt.write1ByteTxRx(self.port, i, ADDR_TORQUE_ENABLE, 0)
                    self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_P_GAIN, 800)  # factory gains
                    self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_I_GAIN, 0)
                self.port.closePort()
                raise SystemExit(f"ID{self.ids} 토크 OFF (손가락을 손으로 잡고 실행하세요)")
            self.reader = GroupSyncRead(self.port, self.pkt, ADDR_PRESENT_POSITION, 4)
            for i in self.ids:
                self.reader.addParam(i)
            self.writer = GroupSyncWrite(self.port, self.pkt, ADDR_GOAL_POSITION, 4)
            ticks = self.read_ticks()
            if ticks is None:
                raise SystemExit(f"모터 {self.ids} 응답 없음 (전원, 케이블, ID 확인)")
            # Multi-turn counters reset on power-up: put the zero in the same turn as the present position.
            self.zero_eff = {i: ticks[i] - ((ticks[i] - self.zero[i] + 2048) % 4096 - 2048) for i in self.ids}
            if self.hold:
                ticks = self.setup_control(goal_current, velocity)  # torque on, goal = present pose
            if self.control:
                self.create_subscription(Float64MultiArray, "/finger/joint_cmd", self.on_cmd, 10)
            if self.hold:
                # raw goal ticks per motor ([id, tick, id, tick, ...], e.g. from contact_sensing/joint_slider.py),
                # clamped to tick_min..tick_max (2048 +- 1024 by default)
                self.tick_min = int(self.declare_parameter("tick_min", 1024).value)
                self.tick_max = int(self.declare_parameter("tick_max", 3072).value)
                gt = self.declare_parameter("goal_ticks_topic", "/hand/goal_ticks").value
                self.create_subscription(Int32MultiArray, gt, self.on_goal_ticks, 10)
                rng = {i: self.tick_range.get(i, (self.tick_min, self.tick_max)) for i in self.ids}
                self.get_logger().info(f"{gt}: 모터별 목표 tick 받음 ("
                                       + ", ".join(f"ID{i} {lo}..{hi}" for i, (lo, hi) in rng.items()) + ")")
            mode = ("control (/finger/joint_cmd)" if self.control else
                    "hold: torque ON at the present pose (rigid finger)" if self.hold else "read only")
            self.get_logger().info(f"motors {self.ids} on {self.device}: {mode}, "
                                   f"angles now {[round(a, 1) for a in self.angles(ticks)]} deg")
        else:
            self.ids = self.ids or [4, 3]
            self.get_logger().info("fake: angles from parameter theta_deg (ros2 param set /finger_joint_state "
                                   "theta_deg \"[0.0, 30.0]\")")
        self.names = ([f"id{i}" for i in self.ids] if self.name_style == "id"
                      else [f"joint{k + 1}" for k in range(len(self.ids))])
        self.create_timer(1.0 / rate, self.on_timer)
        # gains / move profile can be changed while running: ros2 param set /finger_joint_state position_p_gain 1600
        self.add_on_set_parameters_callback(self.on_params)

    @staticmethod
    def cad_angles():
        spec = HERE / "finger_part" / "finger_ym" / "part_spec.json"
        try:
            return [float(j["cad_angle_deg"]) for j in json.loads(spec.read_text())["kinematics"]["joints"]]
        except Exception:  # noqa: BLE001
            return [0.0, 0.0]

    # ---------- hardware ----------
    def detect_pair(self):
        for pair in ((1, 2), (4, 3)):
            if all(self.pkt.ping(self.port, i)[1] == self.ok for i in pair):
                self.get_logger().info(f"motor IDs {list(pair)} found (joint1 = ID{pair[0]}, joint2 = ID{pair[1]})")
                return list(pair)
        raise SystemExit("모터 ID (1,2) 또는 (3,4) 응답 없음 (전원, 케이블 확인)")

    def read_ticks(self):
        for _ in range(3):
            if self.reader.txRxPacket() == self.ok:
                return {i: signed32(self.reader.getData(i, ADDR_PRESENT_POSITION, 4)) for i in self.ids}
        return None

    def angles(self, ticks):
        return [(ticks[i] - self.zero_eff[i]) * self.sign[i] / TICK_PER_DEG for i in self.ids]

    def setup_control(self, goal_current, velocity):
        """Torque on in self.op_mode, holding the present pose. Returns the ticks read after the mode change
        (a mode change resets the multi-turn count, so the zero is re-anchored here)."""
        for i in self.ids:
            self.pkt.write1ByteTxRx(self.port, i, ADDR_TORQUE_ENABLE, 0)
            mode, _, _ = self.pkt.read1ByteTxRx(self.port, i, ADDR_OPERATING_MODE)
            self.orig_mode[i] = mode
            if mode != self.op_mode:
                self.pkt.write1ByteTxRx(self.port, i, ADDR_OPERATING_MODE, self.op_mode)
        time.sleep(0.05)
        ticks = self.read_ticks()
        if ticks is None:
            raise SystemExit(f"모터 {self.ids} 응답 없음 (모드 변경 후)")
        self.zero_eff = {i: ticks[i] - ((ticks[i] - self.zero[i] + 2048) % 4096 - 2048) for i in self.ids}
        for i in self.ids:
            limit, _, _ = self.pkt.read2ByteTxRx(self.port, i, ADDR_CURRENT_LIMIT)
            if self.op_mode == MODE_CURRENT_BASED_POSITION:
                current = (limit or 1193) if int(goal_current) < 0 else min(int(goal_current), limit or int(goal_current))
                self.pkt.write2ByteTxRx(self.port, i, ADDR_GOAL_CURRENT, current)
            self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_P_GAIN, int(self.p_gain))
            self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_I_GAIN, int(self.i_gain))
            self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_D_GAIN, int(self.d_gain))
            self.pkt.write4ByteTxRx(self.port, i, ADDR_PROFILE_ACCELERATION, int(self.accel))
            self.pkt.write4ByteTxRx(self.port, i, ADDR_PROFILE_VELOCITY, int(velocity))
            self.pkt.write4ByteTxRx(self.port, i, ADDR_GOAL_POSITION, ticks[i] & 0xFFFFFFFF)  # hold, no jump
            self.pkt.write1ByteTxRx(self.port, i, ADDR_TORQUE_ENABLE, 1)
        self.hold_ticks = dict(ticks)
        name = {MODE_POSITION: "position (3)", MODE_CURRENT_BASED_POSITION: "current-based position (5)"}
        extra = (f", goal current {'limit' if int(goal_current) < 0 else goal_current}"
                 if self.op_mode == MODE_CURRENT_BASED_POSITION else "")
        self.get_logger().info(f"hold: mode {name.get(self.op_mode, self.op_mode)}{extra}, "
                               f"position P {self.p_gain} I {self.i_gain} D {self.d_gain}, "
                               f"profile velocity {velocity} acceleration {self.accel}")
        return ticks

    def on_cmd(self, msg):
        if len(msg.data) != len(self.ids):
            self.get_logger().warning(f"joint_cmd needs {len(self.ids)} values [deg]")
            return
        self.writer.clearParam()
        for k, (i, a) in enumerate(zip(self.ids, msg.data)):
            lo, hi = JOINT_LIMITS_DEG[k] if k < len(JOINT_LIMITS_DEG) else (-180.0, 180.0)
            a = min(max(float(a), lo), hi)
            tick = int(round(self.zero_eff[i] + self.sign[i] * a * TICK_PER_DEG))
            if self.op_mode == MODE_POSITION:
                tick = min(max(tick, 0), 4095)  # single-turn goal range
            self.writer.addParam(i, list((tick & 0xFFFFFFFF).to_bytes(4, "little")))
            if self.hold_ticks is not None:
                self.hold_ticks[i] = tick
        self.writer.txPacket()

    LIVE = {"position_p_gain": (ADDR_POSITION_P_GAIN, 2), "position_i_gain": (ADDR_POSITION_I_GAIN, 2),
            "position_d_gain": (ADDR_POSITION_D_GAIN, 2), "profile_velocity": (ADDR_PROFILE_VELOCITY, 4),
            "profile_acceleration": (ADDR_PROFILE_ACCELERATION, 4)}

    def on_params(self, params):
        """ros2 param set on a gain / profile: write it to all motors now (RAM, torque may stay on)."""
        if self.fake or self.hold_ticks is None:
            return SetParametersResult(successful=True)
        done = []
        for p in params:
            if p.name not in self.LIVE:
                continue
            addr, size = self.LIVE[p.name]
            v = int(p.value)
            if v < 0:
                return SetParametersResult(successful=False, reason=f"{p.name} must be >= 0")
            for i in self.ids:
                (self.pkt.write2ByteTxRx if size == 2 else self.pkt.write4ByteTxRx)(self.port, i, addr, v)
            if p.name == "position_p_gain":
                self.p_gain = v
            elif p.name == "position_i_gain":
                self.i_gain = v
            elif p.name == "position_d_gain":
                self.d_gain = v
            done.append(f"{p.name} {v}")
        if done:
            # new gains = new start for the buzz fallback ladder (only steps below the new values)
            self.fallback = [g for g in ((3200, 50), (2400, 0), (1600, 0)) if g[0] < self.p_gain or g[1] < self.i_gain]
            self.fallback_of = {i: list(self.fallback) for i in self.ids}
            self.recent = {}
            self.get_logger().info("모터 전부에 바로 적용: " + ", ".join(done))
        return SetParametersResult(successful=True)

    def on_goal_ticks(self, msg):
        d = list(msg.data)
        self.writer.clearParam()
        sent = []
        for i, tick in zip(d[0::2], d[1::2]):
            if i not in self.ids:
                continue
            lo, hi = self.tick_range.get(i, (self.tick_min, self.tick_max))
            tick = min(max(int(tick), lo), hi)
            goal = tick + (self.zero_eff[i] - self.zero[i])  # same turn as the present position (multi-turn modes)
            self.writer.addParam(i, list((goal & 0xFFFFFFFF).to_bytes(4, "little")))
            if self.hold_ticks is not None:
                self.hold_ticks[i] = goal
            sent.append(f"ID{i} {tick}")
        if sent:
            self.writer.txPacket()
            self.last_goal_t = time.time()
            self.get_logger().info("목표: " + ", ".join(sent), throttle_duration_sec=0.5)

    def restore(self):
        """Exit: hold mode keeps the torque on (a released finger would drop); else torque off, mode restored."""
        if self.fake:
            return
        release = self.get_parameter("release_on_exit").value
        for i in self.orig_mode:
            if self.hold and not release:
                continue
            self.pkt.write1ByteTxRx(self.port, i, ADDR_TORQUE_ENABLE, 0)
            if self.orig_mode[i] != self.op_mode:
                self.pkt.write1ByteTxRx(self.port, i, ADDR_OPERATING_MODE, self.orig_mode[i])
        if self.hold and not release:
            print("모터 토크 유지 중 (손가락이 떨어지지 않게). 끄려면: "
                  "python3 finger_joint_state_node.py --ros-args -p release_now:=true")
        self.port.closePort()

    # ---------- publish ----------
    def buzz_watchdog(self, ticks):
        """Joint buzzing = the position keeps flipping back and forth. Then lower the gains one step."""
        buzzing = []
        for i in self.ids:
            r = self.recent.setdefault(i, [])
            r.append(ticks[i])
            del r[:-25]
            if len(r) < 25:
                continue
            d = np.diff(r)
            d = d[d != 0]
            flips = int(np.sum(np.sign(d[1:]) != np.sign(d[:-1]))) if len(d) > 1 else 0
            # >= 3 ticks (0.26 deg): a 1-tick dither while a pen pushes on the finger is not a buzz
            if flips >= 8 and max(r) - min(r) >= 3:
                buzzing.append(i)
        # per motor: only the buzzing one steps down (with 4 motors one dithering joint must not soften all)
        if not hasattr(self, "fallback_of"):
            self.fallback_of = {i: list(self.fallback) for i in self.ids}
        for i in buzzing:
            if not self.fallback_of[i]:
                continue
            p, i_gain = self.fallback_of[i].pop(0)
            self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_P_GAIN, p)
            self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_I_GAIN, i_gain)
            self.recent[i] = []
            self.get_logger().warning(f"ID{i} 떨림 감지: 이 모터만 게인을 P {p}, I {i_gain}로 낮췄습니다")

    def on_timer(self):
        if self.fake:
            deg = list(self.get_parameter("theta_deg").value)
        else:
            ticks = self.read_ticks()
            if ticks is None:
                self.get_logger().warning("모터 읽기 실패", throttle_duration_sec=2.0)
                return
            deg = self.angles(ticks)
            if self.hold_ticks is not None and len(self.osc_ticks.get(self.ids[0], [])) < 60:
                for i in self.ids:
                    self.osc_ticks.setdefault(i, []).append(ticks[i])
                if len(self.osc_ticks[self.ids[0]]) == 60:
                    swing = {i: max(v[20:]) - min(v[20:]) for i, v in self.osc_ticks.items()}
                    if max(swing.values()) > 4 and (self.p_gain > 1600 or self.i_gain > 0):
                        for i in self.ids:
                            self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_P_GAIN, 1600)
                            self.pkt.write2ByteTxRx(self.port, i, ADDR_POSITION_I_GAIN, 0)
                        self.get_logger().warning(f"관절이 떨려서(진폭 {swing} tick) 게인을 P 1600, I 0으로 낮췄습니다")
                    else:
                        self.get_logger().info(f"고정 확인: 떨림 없음 (흔들림 {swing} tick, 1 tick = 0.088°)")
            if self.hold_ticks is not None and not self.fake:
                self.buzz_watchdog(ticks)
            if self.hold_ticks is not None:
                pushed = {i: (ticks[i] - self.hold_ticks[i]) / TICK_PER_DEG for i in self.ids}
                worst = max(pushed, key=lambda i: abs(pushed[i]))
                moving = time.time() - getattr(self, "last_goal_t", 0.0) < 3.0  # slider move: not a push
                if abs(pushed[worst]) > self.yield_warn_deg and not self.control and not moving:
                    self.get_logger().warning(
                        f"손가락이 밀림: ID{worst} {pushed[worst]:+.1f}° (고정 자세에서). 너무 세게 누르거나 "
                        f"모터 힘 부족: 이 동안 접촉 위치가 흔들립니다", throttle_duration_sec=1.0)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [math.radians(a) for a in deg]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FingerJointState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.restore()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
