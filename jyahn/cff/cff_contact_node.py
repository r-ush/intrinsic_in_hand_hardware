#!/usr/bin/env python3
"""Live particle-filter contact point on both fingers, drawn in RViz next to the team's own contact point.

Start the robot with the team's launch first, then (nothing touching the fingers for the first second):
    ros2 launch $PWD/jyahn/cff/cff.launch.py        # this node + an RViz window
    python3 $PWD/jyahn/cff/cff_contact_node.py      # this node only

Listens to  the two F/T topics of hand.json, /hand/joint_states, /hand/tare. Never sends anything to the motors.
Publishes   /hand/cff_markers (MarkerArray): light-blue dots = particles, green ball = contact point, green arrow = force
            /hand/<side>/cff_point (PointStamped, world, m), /hand/<side>/cff_force (Vector3Stamped, world, N)
Log         $PWD/jyahn/cff/logs/cff_<time>.csv (world axes; moment about the sensor origin)

The wrench goes through the same corrections, in the same order, as contact_sensing/hand_contact_node.py (tare,
5 Hz low-pass, sensor_calib.json, gravity). One difference: the low-pass uses the time the sensor was read
(header.stamp), not the time this program got around to the message, so a busy moment does not let noise through.
"""
import os
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")  # small matrices: faster, and leaves the other cores alone
sys.dont_write_bytecode = True  # no __pycache__ in the team's folders

import csv  # noqa: E402
import hashlib  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import rclpy.executors  # noqa: E402
from geometry_msgs.msg import Point, PointStamped, Vector3Stamped, WrenchStamped  # noqa: E402
from rcl_interfaces.msg import ParameterDescriptor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Empty  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
HAND = HERE.parent / "mujoco_robot" / "robotmeshes"
sys.path[:0] = [str(HERE), str(ROOT)]
import height_table  # noqa: E402
from cff_core import ContactParticleFilter, SurfaceMap  # noqa: E402
from finger_kinematics import finger_link_poses  # noqa: E402

G_WORLD = np.array([0.0, 0.0, -9.81])
Z = np.array([0.0, 0.0, 1.0])
TARE_S = 0.5
RATE = 30.0
ARROW_M_PER_N = 0.01
DRAW_HZ = 4.0  # light smoothing of the drawn ball and arrow only (not of the topics and the log)
LINKS = ("base", "link1", "link2")  # RViz labels cannot show Korean


class Finger:
    def __init__(self, side, finger, sensor, on_n, off_n):
        self.side, self.f = side, finger
        self.rot, self.origin = np.array(sensor["R_world_from_sensor"]), np.array(sensor["origin_world_m"])
        self.mass, self.com = np.array(finger["mass_kg"]), np.array(finger["com_world_m"])
        surface = SurfaceMap(HERE / f"cff_{side}.npz")
        mesh = HAND / finger["contact_mesh"]
        self.stale = surface.meta["sha256"] != hashlib.sha256(mesh.read_bytes()).hexdigest()
        self.pf = ContactParticleFilter(surface, self.origin, force_on=on_n, force_off=off_n)
        self.minimal = False
        self.calib = {}
        self.tare()

    def tare(self):
        self.buf, self.offset, self.tare_joints = [], None, None
        self.filtered, self.t = None, None
        self.shown, self.press = None, 0
        self.pf.reset()

    def add(self, w, t, cutoff, joints):
        """One raw sensor sample -> tare, then low-pass. True when the tare has just finished."""
        if self.offset is None:
            self.buf.append((t, w))
            if t - self.buf[0][0] >= TARE_S and len(self.buf) > 50:
                self.offset = np.mean([x for _, x in self.buf], axis=0)
                self.tare_joints = dict(joints)
                return True
            return False
        if self.minimal or self.filtered is None:
            self.filtered = w
        else:
            dt = min(max(t - self.t, 0.0), 0.05)
            self.filtered = self.filtered + (1 - math.exp(-2 * math.pi * cutoff * dt)) * (w - self.filtered)
        self.t = t
        return False

    def wrench(self, joints):
        """Corrected force and moment (world axes, moment about the sensor origin) and the link poses."""
        c, w = self.calib, self.filtered - self.offset
        if self.minimal:
            f = w[:3]  # Sensor axes, tared only. Keep rotation and gravity below.
        else:
            f = np.array(c.get("force_matrix", np.diag(c.get("force_gain", [1.0, 1.0, 1.0]))), float) @ w[:3]
            w = np.r_[f, w[3:] * np.array(c.get("moment_gain", [1.0, 1.0, 1.0]), float)
                      + c.get("moment_offset_z_m", 0.0) * np.cross(Z, f)]
            w = height_table.mz_correction(c.get("mz_correction", {}), w)
            if c.get("height_table") and np.hypot(w[0], w[1]) > 0.5:
                w[3:] += height_table.correction(c["height_table"], w) / 1000 * np.cross(Z, w[:3])
        poses = finger_link_poses(self.f, joints)
        for mid, q in joints.items():  # motors that started after the tare: no movement since then
            self.tare_joints.setdefault(mid, q)
        moved = self.coms(poses) - self.coms(finger_link_poses(self.f, self.tare_joints))
        moment = self.rot @ w[3:] - (self.mass[:, None] * np.cross(moved, G_WORLD)).sum(axis=0)
        return self.rot @ w[:3], moment, [(np.eye(3), np.zeros(3))] + [(r, t) for _, r, t in poses]

    def coms(self, poses):
        return np.array([r @ c + t for (_, r, t), c in zip(poses, self.com)])


class CffContact(Node):
    def __init__(self):
        super().__init__("hand_cff")
        hand = json.loads((HAND / "hand.json").read_text(encoding="utf-8"))
        conf = json.loads((ROOT / "contact_config.json").read_text(encoding="utf-8"))
        on_n = self.number("force_on_N", conf.get("force_on_N", 1.5))
        off_n = self.number("force_off_N", conf.get("force_off_N", 1.0))
        self.min_n = self.number("position_min_N", 3.0)
        self.cutoff = self.number("filter_cutoff_hz", conf.get("filter_cutoff_hz", 5.0))
        self.joints = {}
        self.fingers = {s: Finger(s, f, hand["sensors"][s], on_n, off_n) for s, f in hand["fingers"].items()}
        for side, fg in self.fingers.items():
            if fg.stale:
                self.get_logger().warning(f"{side}: 손가락 mesh가 지도를 만든 뒤에 바뀌었습니다. mesh_prep.py를 다시 실행하세요")
            self.create_subscription(WrenchStamped, hand["sensors"][side]["topic"],
                                     lambda m, fg=fg: self.on_wrench(fg, m), 200)
        self.create_subscription(JointState, "/hand/joint_states", self.on_joints, 10)
        self.create_subscription(Empty, "/hand/tare", lambda _m: self.on_tare(), 1)
        self.markers = self.create_publisher(MarkerArray, "/hand/cff_markers", 10)
        self.pubs = {s: (self.create_publisher(PointStamped, f"/hand/{s}/cff_point", 10),
                         self.create_publisher(Vector3Stamped, f"/hand/{s}/cff_force", 10)) for s in self.fingers}
        self.calib_mtime = None
        self.minimal = self.declare_parameter("minimal", False).value
        if self.minimal:
            for fg in self.fingers.values():
                fg.minimal = True
            self.get_logger().info("PF minimal: LPF 및 센서 추가 보정 OFF / 영점·좌표변환·자중 보상 ON")
        else:
            self.load_calib()
            self.create_timer(2.0, self.load_calib)
        logs = HERE / "logs"
        if self.minimal:
            logs = logs / "minimal"
        logs.mkdir(parents=True, exist_ok=True)
        self.path = logs / time.strftime("cff_%Y%m%d_%H%M%S.csv")
        self.file = open(self.path, "w", newline="", encoding="utf-8")
        self.csv = csv.writer(self.file)
        self.csv.writerow(["time_s", "side", "press", "F_N", "Fx_w", "Fy_w", "Fz_w", "Mx_w", "My_w", "Mz_w"]
                          + [f"id{i}_deg" for i in (1, 2, 3, 4)]
                          + ["link", "point_x_mm", "point_y_mm", "point_z_mm", "spread_mm", "share", "restarted"])
        self.t0 = time.time()
        self.create_timer(1.0 / RATE, self.on_timer)
        self.create_timer(3.0, self.check_inputs)
        self.get_logger().info("particle filter 시작: 영점을 잡는 동안 손가락을 건드리지 마세요")
        self.get_logger().info(f"초록 공 = 접촉점 ({self.min_n:g} N 이상), 하늘색 점 = 입자, 기록: {self.path}")

    def number(self, name, default):
        """Parameter as float. ROS refuses "2" for a parameter declared as 2.0, so any number type is let in."""
        return float(self.declare_parameter(name, float(default), ParameterDescriptor(dynamic_typing=True)).value)

    # ---------- inputs ----------
    def load_calib(self):
        path = ROOT / "sensor_calib.json"
        mtime = path.stat().st_mtime if path.exists() else None
        if mtime != self.calib_mtime:
            self.calib_mtime = mtime
            calib = json.loads(path.read_text(encoding="utf-8")) if mtime else {}
            for side, fg in self.fingers.items():
                fg.calib = calib.get(side, {})

    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name.startswith("id"):
                self.joints[int(name[2:])] = math.degrees(pos)

    def on_tare(self):
        for fg in self.fingers.values():
            fg.tare()
        self.get_logger().info("영점 다시 잡는 중 (손대지 마세요)")

    def on_wrench(self, fg, msg):
        f, m = msg.wrench.force, msg.wrench.torque
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if fg.add(np.array([f.x, f.y, f.z, m.x, m.y, m.z]), t, self.cutoff, self.joints):
            self.get_logger().info(f"{fg.side}: 영점 완료")

    def check_inputs(self):
        for fg in self.fingers.values():
            if fg.offset is None:
                self.get_logger().warning(f"{fg.side}: 센서값을 기다리는 중 (로봇 launch가 켜져 있나요?)")
        if not self.joints:
            self.get_logger().warning("관절 각도가 안 들어옵니다. 위치가 실제 자세와 다를 수 있습니다 (모터 USB 확인)")
        self.file.flush()

    # ---------- output ----------
    def on_timer(self):
        arr = MarkerArray()
        for k, fg in enumerate(self.fingers.values()):
            arr.markers += self.update(k, fg)
        self.markers.publish(arr)

    def update(self, k, fg):
        dots = self.marker("particles", k, Marker.SPHERE_LIST, (0.3, 0.9, 1.0), 0.0025)
        ball = self.marker("cff_point", k, Marker.SPHERE, (0.1, 1.0, 0.2), 0.009)
        arrow = self.marker("cff_force", k, Marker.ARROW, (0.1, 0.8, 0.2), 0.0)
        text = self.marker("cff_text", k, Marker.TEXT_VIEW_FACING, (0.5, 1.0, 0.5), 0.012)
        out = [dots, ball, arrow, text]
        for m in out:
            m.action = Marker.DELETE
        if fg.filtered is None:
            return out
        force, moment, poses = fg.wrench(self.joints)
        was = fg.pf.pressed
        e = fg.pf.step(force, moment, poses)
        if e is None:
            fg.shown = None
            return out
        fg.press += not was
        self.log(fg, force, moment, e)
        norm = float(np.linalg.norm(force))
        if norm < self.min_n:
            return out
        if e.point is None:
            text.action = Marker.ADD
            text.pose.position = to_point(fg.origin + np.array([0.0, 0.0, 0.11]))
            text.text = f"PF {norm:.1f} N: no point"
            return out
        self.publish(fg, e)
        if fg.shown is None or np.linalg.norm(e.point - fg.shown[0]) > 0.02:
            fg.shown = (e.point, e.force)
        else:
            a = 1 - math.exp(-2 * math.pi * DRAW_HZ / RATE)
            fg.shown = tuple(old + a * (new - old) for old, new in zip(fg.shown, (e.point, e.force)))
        p, f = fg.shown
        for m in out:
            m.action = Marker.ADD
        dots.points = [to_point(q) for q in e.particles]
        ball.pose.position = to_point(p)
        arrow.points = [to_point(p - ARROW_M_PER_N * f), to_point(p)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.003, 0.007, 0.01
        text.pose.position = to_point(p + np.array([0.0, 0.0, 0.05]))  # above the team's label
        text.text = f"PF {np.linalg.norm(f):.1f} N\n{LINKS[e.link]} +-{e.spread * 1000:.0f} mm" + ("" if e.share > 0.7 else " (?)")
        return out

    def publish(self, fg, e):
        now = self.get_clock().now().to_msg()
        p, f = PointStamped(), Vector3Stamped()
        p.header.frame_id = f.header.frame_id = "world"
        p.header.stamp = f.header.stamp = now
        p.point = to_point(e.point)
        f.vector.x, f.vector.y, f.vector.z = (float(v) for v in e.force)
        self.pubs[fg.side][0].publish(p)
        self.pubs[fg.side][1].publish(f)

    def log(self, fg, force, moment, e):
        point = [math.nan] * 3 if e.point is None else np.round(e.point * 1000, 2)
        self.csv.writerow([round(time.time() - self.t0, 3), fg.side, fg.press, round(float(np.linalg.norm(force)), 3),
                           *np.round(force, 3), *np.round(moment, 5),
                           *[round(self.joints.get(i, math.nan), 2) for i in (1, 2, 3, 4)],
                           e.link, *point, round(e.spread * 1000, 2), round(e.share, 3), int(e.restarted)])

    def marker(self, ns, mid, kind, rgb, size):
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type = ns, mid, kind
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = rgb
        m.color.a = 1.0
        m.scale.x = m.scale.y = m.scale.z = size
        return m


def to_point(p):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def main():
    rclpy.init()
    node = CffContact()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.file.close()
        try:  # ros2 launch passes Ctrl+C on a second time, in the middle of this
            node.destroy_node()
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
