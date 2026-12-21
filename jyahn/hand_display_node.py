#!/usr/bin/env python3
"""RViz display of the two-finger hand (hand_part/hand.json, built by hand_part/build_hand_model.py).

Publishes /hand/markers (frame "world": long leg of the L-plate on the grid, sensors standing with -X up and
+Z = world +x): the hand mesh, the two sensor discs
(left = can0 / motors 1, 2 in blue, right = can1 / motors 3, 4 in orange), labels, and a live force arrow per
sensor (tared over the first second, 1 cm per N). The four finger links follow /hand/joint_states
(names id1..id4, degrees: 0 = finger straight along sensor +Z, + = towards the other finger); a motor without
data stays in the CAD pose. The force arrow is the sensor reading turned into world axes (R_world_from_sensor).
    python3 hand_display_node.py
"""
import json
from pathlib import Path

import numpy as np
import rclpy
import rclpy.executors
import math

from geometry_msgs.msg import Point, WrenchStamped
from sensor_msgs.msg import JointState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

HERE = Path(__file__).resolve().parent
HAND = HERE / "mujoco_robot" / "robotmeshes"
COLORS = {"left": (0.2, 0.5, 1.0), "right": (1.0, 0.55, 0.1)}
TARE_SAMPLES = 500
DISPLAY_CUTOFF_HZ = 2.0  # force arrow / |F| text: 2nd-order low-pass so sensor noise and hand tremor do not shake them
TEXT_STEP_N = 0.5  # the |F| label changes only when the force moved this much
ARROW_M_PER_N = 0.01
SHOW_MIN_N = 0.5


class HandDisplay(Node):
    def __init__(self):
        super().__init__("hand_display")
        self.cfg = json.loads((HAND / "hand.json").read_text(encoding="utf-8"))
        self.sensors = self.cfg["sensors"]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.static_pub = self.create_publisher(MarkerArray, "/hand/model", latched)
        self.pub = self.create_publisher(MarkerArray, "/hand/markers", 10)
        self.state = {}
        for name, s in self.sensors.items():
            self.state[name] = {"tare": [], "offset": None, "force": None, "stage1": None, "t": None, "text_n": None}
            self.create_subscription(WrenchStamped, s["topic"], lambda m, n=name: self.on_wrench(n, m), 50)
        self.joint_deg = {}  # motor id -> degrees from straight
        self.create_subscription(JointState, "/hand/joint_states", self.on_joints, 10)
        self.calib, self.calib_mtime = {}, None
        self.load_calib()
        self.create_timer(2.0, self.load_calib)
        self.publish_static()
        self.create_timer(1.0 / 30.0, self.publish_live)
        self.create_timer(5.0, self.publish_static)
        for name, s in self.sensors.items():
            self.get_logger().info(f"{name}: {s['topic']} ({s['can']}, motors {s['motor_ids']})")

    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name.startswith("id"):
                self.joint_deg[int(name[2:])] = math.degrees(pos)

    def link_poses(self):
        return [p for f in self.cfg["fingers"].values() for p in finger_link_poses(f, self.joint_deg)]

    def load_calib(self):
        """Force correction from weight_calib.py (hand_part/sensor_calib.json), same as the contact node."""
        path = HERE / "sensor_calib.json"
        mtime = path.stat().st_mtime if path.exists() else None
        if mtime != self.calib_mtime:
            self.calib_mtime = mtime
            calib = json.loads(path.read_text(encoding="utf-8")) if mtime else {}
            # force matrix, plus the bent-finger force leakage from Mz (height_table.mz_correction, F rows only)
            self.calib = {n: (np.array(c.get("force_matrix", np.diag(c.get("force_gain", [1, 1, 1]))), float),
                              np.array([c.get("mz_correction", {}).get(f"F{a}<-Mz", 0.0) for a in "xyz"])
                              * c.get("moment_gain", [1, 1, 1])[2])
                          for n, c in calib.items()}

    def on_wrench(self, name, msg):
        w = msg.wrench
        f = np.array([w.force.x, w.force.y, w.force.z, w.torque.z])  # Mz for the leakage correction
        st = self.state[name]
        if st["offset"] is None:
            st["tare"].append(f)
            if len(st["tare"]) >= TARE_SAMPLES:
                st["offset"] = np.mean(st["tare"], axis=0)
                self.get_logger().info(f"{name}: 영점 완료")
            return
        a, leak = self.calib.get(name, (np.eye(3), np.zeros(3)))
        d = f - st["offset"]
        f = a @ d[:3] + leak * d[3]
        now = self.get_clock().now().nanoseconds * 1e-9
        if st["force"] is None or st["t"] is None:
            st["force"] = st["stage1"] = f
        else:  # two equal 1st-order stages (critically damped), -3 dB at DISPLAY_CUTOFF_HZ
            dt = min(max(now - st["t"], 0.0), 0.05)
            k = 1.0 - math.exp(-2.0 * math.pi * 1.554 * DISPLAY_CUTOFF_HZ * dt)
            st["stage1"] = st["stage1"] + k * (f - st["stage1"])
            st["force"] = st["force"] + k * (st["stage1"] - st["force"])
        st["t"] = now

    def marker(self, ns, mid, kind, rgb, alpha=1.0):
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = (float(c) for c in rgb)
        m.color.a = alpha
        m.scale.x = m.scale.y = m.scale.z = 1.0
        return m

    def publish_static(self):
        arr = MarkerArray()
        mesh = self.marker("hand", 0, Marker.MESH_RESOURCE, (0.75, 0.75, 0.72))
        mesh.mesh_resource = "file://" + str(HAND / "base.stl")
        arr.markers.append(mesh)
        for k, (name, s) in enumerate(self.sensors.items()):
            rot = np.array(s["R_world_from_sensor"])
            a, b = np.array(s["mount_face_world_m"]), np.array(s["tool_face_world_m"])
            disc = self.marker("sensor", k, Marker.CYLINDER, COLORS[name], 0.8)
            mid = (a + b) / 2
            disc.pose.position = Point(x=float(mid[0]), y=float(mid[1]), z=float(mid[2]))
            axis = (b - a) / np.linalg.norm(b - a)  # cylinder z -> sensor axis
            q = quat_from_z(axis)
            disc.pose.orientation.x, disc.pose.orientation.y, disc.pose.orientation.z, disc.pose.orientation.w = q
            disc.scale.x = disc.scale.y = s["diameter_m"] + 0.002
            disc.scale.z = float(np.linalg.norm(b - a)) + 0.001
            arr.markers.append(disc)
            text = self.marker("label", k, Marker.TEXT_VIEW_FACING, COLORS[name])
            top = b + np.array([0.0, 0.0, 0.07])
            text.pose.position = Point(x=float(top[0]), y=float(top[1]), z=float(top[2]))
            side = "왼쪽" if name == "left" else "오른쪽"
            text.text = f"{side} {s['can']} (ID {s['motor_ids'][0]},{s['motor_ids'][1]})"
            text.scale.z = 0.018
            arr.markers.append(text)
            for j, (vec, rgb) in enumerate(zip(rot.T, ((1, 0, 0), (0, 1, 0), (0, 0, 1)))):
                ax = self.marker(f"axes_{name}", j, Marker.ARROW, rgb)
                ax.points = [to_point(b), to_point(b + 0.03 * vec)]
                ax.scale.x, ax.scale.y, ax.scale.z = 0.002, 0.004, 0.006
                arr.markers.append(ax)
        self.static_pub.publish(arr)

    def publish_live(self):
        arr = MarkerArray()
        for k, (link, rot, trans) in enumerate(self.link_poses()):
            m = self.marker("links", k, Marker.MESH_RESOURCE, (0.62, 0.66, 0.72))
            m.mesh_resource = "file://" + str(HAND / f"{link}.stl")
            m.pose.position = to_point(trans)
            qx, qy, qz, qw = quat_from_matrix(rot)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
            arr.markers.append(m)
        for k, (name, s) in enumerate(self.sensors.items()):
            st = self.state[name]
            arrow = self.marker("force", k, Marker.ARROW, COLORS[name])
            text = self.marker("force_text", k, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0))
            base = np.array(s["tool_face_world_m"])
            text.pose.position = to_point(base + np.array([0.0, 0.0, 0.05]))
            text.scale.z = 0.012
            if st["force"] is None:
                arrow.action = Marker.DELETE
                text.text = "영점 중..." if st["offset"] is None else ""
            else:
                f_world = np.array(s["R_world_from_sensor"]) @ st["force"]
                norm = float(np.linalg.norm(f_world))
                if st["text_n"] is None or abs(norm - st["text_n"]) >= TEXT_STEP_N:
                    st["text_n"] = norm
                text.text = f"|F| {st['text_n']:4.1f} N"
                if norm < SHOW_MIN_N:
                    arrow.action = Marker.DELETE
                else:
                    arrow.points = [to_point(base - ARROW_M_PER_N * f_world), to_point(base)]  # arrow points at the sensor
                    arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.004, 0.008, 0.012
            arr.markers += [arrow, text]
        self.pub.publish(arr)


def finger_link_poses(f, joint_deg):
    """[(link name, R, t)] of one finger (hand.json "fingers" entry): x_now = R x_cad + t.
    joint_deg: motor id -> degrees (0 = straight); a missing id keeps the CAD angle."""
    out = []
    axis = np.array(f["axis_world"])
    rot, trans = np.eye(3), np.zeros(3)
    for k, (link, mid) in enumerate(zip(f["links"], f["motor_ids"])):
        q = joint_deg.get(mid)
        delta = 0.0 if q is None else math.radians(q - f["cad_deg"][k])
        pivot = np.array(f["pivots_world_m"][k])
        r = axis_angle(axis, delta)
        # pivot of this joint moves with the previous links: rotate about its current position
        pivot_now = rot @ pivot + trans
        rot, trans = r @ rot, r @ (trans - pivot_now) + pivot_now
        out.append((link, rot.copy(), trans.copy()))
    return out


def to_point(p):
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def axis_angle(axis, angle):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def quat_from_matrix(r):
    w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    return x, y, z, w


def quat_from_z(axis):
    """Quaternion (x, y, z, w) turning +z onto axis."""
    z = np.array([0.0, 0.0, 1.0])
    c = float(z @ axis)
    if c < -0.999999:
        return (1.0, 0.0, 0.0, 0.0)
    v = np.cross(z, axis)
    q = np.array([v[0], v[1], v[2], 1.0 + c])
    q /= np.linalg.norm(q)
    return tuple(float(x) for x in q)


def main():
    rclpy.init()
    node = HandDisplay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
