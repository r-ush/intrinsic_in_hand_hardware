#!/usr/bin/env python3
"""Contact point on each finger of the two-finger hand (part:=hand), shown in RViz.

Same method as the one-finger contact node: the force line r0 = F x M / |F|^2 of the tared wrench is
intersected with the finger's surface in its current pose (first entry along F). Here everything is done in
the hand's world frame (hand_part/hand.json: long leg of the L-plate on the grid, sensors standing with
sensor -X up): each sensor's wrench is turned into world axes about its moment origin, and the finger meshes
(hand_part/contact_left.npz / contact_right.npz, built by build_hand_model.py) are posed by /hand/joint_states.
The links' weight is compensated as the fingers move (gravity = world -z).

Topics: /hand/contact (MarkerArray), /hand/left/contact_point, /hand/right/contact_point (PointStamped, world).
Re-tare (nothing touching):  ros2 topic pub --once /hand/tare std_msgs/msg/Empty
Log: every estimate while a finger is touched (30 Hz) goes to contact_sensing/logs/hand_contact_<time>.csv, and
one summary line per press to the terminal and hand_contact_<time>.log. Coordinates in mm: world (RViz) and
sensor axes with the origin at the centre of that sensor's tool face.
    python3 hand_contact_node.py
"""
import csv
import json
import math
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

import height_table
import rclpy
import rclpy.executors
from geometry_msgs.msg import PointStamped, WrenchStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from visualization_msgs.msg import Marker, MarkerArray

HERE = Path(__file__).resolve().parent
HAND = HERE / "mujoco_robot" / "robotmeshes"
sys.path.insert(0, str(HERE))
from contact_estimator import ContactEstimator  # noqa: E402
from hand_display_node import finger_link_poses, to_point  # noqa: E402

G_WORLD = np.array([0.0, 0.0, -9.81])
TARE_S = 0.5
ARROW_M_PER_N = 0.01
# drawn point/arrow only (30 Hz markers; the logged values are not smoothed): median of the last frames (drops
# one-frame flips to another surface), then a low-pass whose speed grows with the force, because the point's
# noise is moment noise / |F| (light press = shaky point -> smoothed more)
# drawing filters (30 Hz frames): median of 3 frames, then a critically damped 2nd-order low-pass, which cuts the
# hand's 8-12 Hz tremor much harder than a 1st-order one for the same delay
POINT_HZ = 2.0  # contact point, at SMOOTH_REF_N and above (slower for light pushes, whose point is noisier)
FORCE_HZ = 2.5  # force arrow
SMOOTH_REF_N = 5.0
SMOOTH_MEDIAN = 3  # frames (~100 ms)
JUMP_FRAMES = 6  # a move > 2 cm is followed at once only after it has lasted this many frames (200 ms)
TEXT_STEP_N = 0.5  # the |F| label changes only when the smoothed force moved this much (no flickering digit)


class Smooth2:
    """Critically damped 2nd-order low-pass: two equal 1st-order stages (x1.554 keeps the -3 dB point at hz)."""

    def __init__(self, x):
        self.reset(x)

    def reset(self, x):
        self.a, self.b = np.array(x, float), np.array(x, float)

    def update(self, x, hz, dt=1.0 / 30.0):
        k = 1.0 - math.exp(-2.0 * math.pi * 1.554 * hz * dt)
        self.a = self.a + k * (np.asarray(x, float) - self.a)
        self.b = self.b + k * (self.a - self.b)
        return self.b.copy()


class Finger:
    def __init__(self, side, f, s):
        self.side, self.f = side, f
        self.rot = np.array(s["R_world_from_sensor"])
        self.origin = np.array(s["origin_world_m"])
        self.est = ContactEstimator(str(HAND / f["contact_mesh"]), regions=(1,), approx_tolerance_m=0.004)
        self.group = np.load(HAND / f["contact_mesh"])["face_group"]
        self.mass = np.array(f["mass_kg"])
        self.com_cad = np.array(f["com_world_m"])
        self.filtered = None  # low-pass filtered raw wrench (first order, cutoff_hz)
        self.last_t = None
        self.tare_buf = []
        self.offset = None
        self.tare_joints = None  # joint angles at the tare (filled in from the first message if they came later)
        self.touching = False
        self.force_gain = np.ones(3)  # per-axis gains from hand_part/sensor_calib.json (weight_calib.py)
        self.force_matrix = np.eye(3)
        self.moment_dz = 0.0
        self.height_table = {}
        self.mz_corr = {}
        self.moment_gain = np.ones(3)
        self.tool = np.array(s["tool_face_world_m"])
        self.press = None  # rows of the current press, for the summary
        self.shown = None  # smoothed (point, force) for drawing
        self.p_filt = self.f_filt = None  # Smooth2 filters of the drawn point / force
        self.f_text = None  # |F| shown in the label (changes in TEXT_STEP_N steps)
        self.recent = []  # last raw (point, force) frames
        self.far = 0  # frames the raw point has been > 2 cm from the drawn one

    def to_sensor_mm(self, p):
        return (self.rot.T @ (p - self.tool)) * 1000

    def coms(self, poses):
        return np.array([r @ c + t for (_, r, t), c in zip(poses, self.com_cad)])


class HandContact(Node):
    def __init__(self):
        super().__init__("hand_contact")
        cfg = json.loads((HAND / "hand.json").read_text(encoding="utf-8"))
        ccfg = json.loads((HERE / "contact_config.json").read_text(encoding="utf-8"))
        self.on_n = float(self.declare_parameter("force_on_N", float(ccfg.get("force_on_N", 1.5))).value)
        self.off_n = float(self.declare_parameter("force_off_N", float(ccfg.get("force_off_N", 1.0))).value)
        self.point_min = float(self.declare_parameter("position_min_N", float(ccfg.get("position_min_N", 5.0))).value)
        self.show_line = bool(self.declare_parameter("show_force_line", False).value)  # green force line in RViz
        self.gravity = bool(self.declare_parameter("gravity_compensation", True).value)
        # same point filter as the one-finger node (contact_config.json filter_cutoff_hz, 5 Hz)
        self.cutoff = float(self.declare_parameter("filter_cutoff_hz", float(ccfg.get("filter_cutoff_hz", 5.0))).value)
        self.fingers = {side: Finger(side, cfg["fingers"][side], cfg["sensors"][side]) for side in cfg["fingers"]}
        self.joint_deg = {}
        self.create_subscription(JointState, "/hand/joint_states", self.on_joints, 10)
        for side, s in cfg["sensors"].items():
            self.create_subscription(WrenchStamped, s["topic"], lambda m, sd=side: self.on_wrench(sd, m), 200)
        self.create_subscription(Empty, "/hand/tare", lambda _m: self.tare(), 1)
        self.pub = self.create_publisher(MarkerArray, "/hand/contact", 10)
        self.point_pub = {side: self.create_publisher(PointStamped, f"/hand/{side}/contact_point", 10)
                          for side in self.fingers}
        self.create_timer(1.0 / 30.0, self.on_timer)
        self.calib_mtime = None
        self.load_calib()
        self.create_timer(2.0, self.load_calib)
        log_dir = HERE / "logs"
        log_dir.mkdir(exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.csv_path = log_dir / f"hand_contact_{stamp}.csv"
        self.sum_path = log_dir / f"hand_contact_{stamp}.log"
        self.csv_file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["time_s", "side", "press", "F_N", "Fx_s", "Fy_s", "Fz_s", "Mx_s", "My_s", "Mz_s",
                           "Fx_w", "Fy_w", "Fz_w", "status", "link", "alternatives",
                           "point_x_w", "point_y_w", "point_z_w", "point_x_s", "point_y_s", "point_z_s",
                           "line_x_s", "line_y_s", "line_z_s", "line_dir_x_s", "line_dir_y_s", "line_dir_z_s",
                           "line_x_w", "line_y_w", "line_z_w", "line_to_finger_mm", "free_moment_Nm"]
                          + [f"id{i}_deg" for i in (1, 2, 3, 4)])
        self.press_count = 0
        self.t0 = time.time()
        self.get_logger().info(f"기록: {self.csv_path} (누를 때마다 요약: {self.sum_path.name})")
        self.get_logger().info(f"접촉 추정: {list(self.fingers)} (점 표시는 {self.point_min:.1f} N 이상, 필터 {self.cutoff:g} Hz), "
                               f"영점 다시: ros2 topic pub --once /hand/tare std_msgs/msg/Empty")

    def load_calib(self):
        """Per-sensor gains (weight_calib.py); reloaded when the file changes, removed file = no correction."""
        path = HERE / "sensor_calib.json"
        mtime = path.stat().st_mtime if path.exists() else None
        if mtime == self.calib_mtime:
            return
        self.calib_mtime = mtime
        calib = json.loads(path.read_text(encoding="utf-8")) if mtime else {}
        for side, fg in self.fingers.items():
            c = calib.get(side, {})
            fg.force_gain = np.array(c.get("force_gain", [1.0, 1.0, 1.0]), float)
            # full 3x3 force correction (axis crosstalk) when weight_calib.py saved one; replaces the gains
            fg.force_matrix = np.array(c["force_matrix"], float) if "force_matrix" in c else np.diag(fg.force_gain)
            fg.moment_dz = float(c.get("moment_offset_z_m", 0.0))
            fg.moment_gain = np.array(c.get("moment_gain", [1.0, 1.0, 1.0]), float)
            fg.height_table = c.get("height_table", {})  # height_table.py: line height -> correction (mm)
            fg.mz_corr = c.get("mz_correction", {})  # bent-finger twist correction (bent_check.py data)
            self.get_logger().info(f"{side} 센서 보정: 힘 행렬 {fg.force_matrix.round(3).tolist()}, "
                                   f"모멘트 게인 {fg.moment_gain.round(3).tolist()}, 원점 {fg.moment_dz * 1000:+.1f} mm"
                                   + (f", 높이 보정표 위 {len(fg.height_table.get('top', []))}점 옆 "
                                      f"{len(fg.height_table.get('side', []))}점" if fg.height_table else "")
                                   + (", 굽힘(Mz) 보정" if fg.mz_corr else "")
                                   + ("" if c else " (보정 없음)"))

    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name.startswith("id"):
                self.joint_deg[int(name[2:])] = math.degrees(pos)

    def tare(self):
        for fg in self.fingers.values():
            fg.offset, fg.tare_buf, fg.filtered = None, [], None
        self.get_logger().info("영점 다시 잡는 중 (0.5초 동안 손대지 마세요)")

    def on_wrench(self, side, msg):
        fg = self.fingers[side]
        w = np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
                      msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z])
        now = self.get_clock().now().nanoseconds * 1e-9
        if fg.offset is None:
            fg.tare_buf.append((now, w))
            if now - fg.tare_buf[0][0] >= TARE_S and len(fg.tare_buf) > 50:
                fg.offset = np.mean([x for _, x in fg.tare_buf], axis=0)
                fg.tare_joints = dict(self.joint_deg)
                self.get_logger().info(f"{side}: 영점 완료")
            return
        if fg.filtered is None:
            fg.filtered = w
        else:
            dt = min(max(now - fg.last_t, 0.0), 0.05)
            fg.filtered = fg.filtered + (1.0 - math.exp(-2.0 * math.pi * self.cutoff * dt)) * (w - fg.filtered)
        fg.last_t = now

    def on_timer(self):
        arr = MarkerArray()
        for k, (side, fg) in enumerate(self.fingers.items()):
            arr.markers += self.update_finger(k, side, fg)
        self.pub.publish(arr)

    def update_finger(self, k, side, fg):
        point_m = self.marker("point", k, Marker.SPHERE, (1.0, 0.1, 0.1))
        arrow = self.marker("force", k, Marker.ARROW, (1.0, 0.85, 0.1))
        text = self.marker("text", k, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0))
        line = self.marker("line", k, Marker.LINE_LIST, (0.3, 1.0, 0.3))
        hide = [point_m, arrow, text, line]
        for m in hide:
            m.action = Marker.DELETE
        if fg.offset is None or fg.filtered is None:
            return hide
        w = fg.filtered - fg.offset
        f_c = fg.force_matrix @ w[:3]  # weight calibration (identity = none)
        w = np.r_[f_c, w[3:] * fg.moment_gain + fg.moment_dz * np.cross([0.0, 0.0, 1.0], f_c)]
        w = height_table.mz_correction(fg.mz_corr, w)  # twist leakage of a bent finger (before the height table)
        f_c = w[:3]
        if fg.height_table and np.hypot(f_c[0], f_c[1]) > 0.5:  # shift the force line along the finger
            w[3:] += height_table.correction(fg.height_table, w) / 1000 * np.cross([0.0, 0.0, 1.0], f_c)
        poses = finger_link_poses(fg.f, self.joint_deg)
        force = fg.rot @ w[:3]
        moment = fg.rot @ w[3:]  # about the sensor origin, world axes
        for mid, q in self.joint_deg.items():  # motors that started after the tare: no movement since then
            fg.tare_joints.setdefault(mid, q)
        if self.gravity:
            # the moved links' weight (an external load the sensor reads) since the tare
            com_tare = fg.coms(finger_link_poses(fg.f, fg.tare_joints))
            moment -= (fg.mass[:, None] * np.cross(fg.coms(poses) - com_tare, G_WORLD)).sum(axis=0)
        f_norm = float(np.linalg.norm(force))
        was = fg.touching
        fg.touching = f_norm > (self.off_n if fg.touching else self.on_n)
        if fg.touching and not was:
            self.press_count += 1
            fg.press = {"n": self.press_count, "rows": []}
        if was and not fg.touching:
            try:
                self.summarize(side, fg)
            except Exception as e:  # a log summary must never stop the contact estimation
                self.get_logger().warning(f"요약 실패 ({e})")
                fg.press = None
        if not fg.touching:
            fg.shown, fg.recent, fg.far, fg.f_text = None, [], 0, None
            return hide
        fg.est.set_group_poses([(np.eye(3), np.zeros(3))] + [(r, t) for _, r, t in poses])
        m0 = moment + np.cross(fg.origin, force)  # moment about the world origin
        c = fg.est.estimate(force, m0)
        # force line (green, 30 cm each way): where the wrench says the push acts
        r0 = np.cross(force, m0) / (f_norm ** 2)
        u = force / f_norm
        d_line = float(np.linalg.norm(np.cross(fg.est.centroids - r0, u), axis=1).min() * 1000)
        self.log_row(side, fg, f_norm, w, force, c, r0, u, d_line)
        if f_norm < self.point_min:
            return hide
        line.action = Marker.ADD if self.show_line else Marker.DELETE
        line.points = [to_point(r0 - 0.3 * u), to_point(r0 + 0.3 * u)]
        line.scale.x = 0.0015
        if c.point is None:
            text.action = Marker.ADD
            text.pose.position = to_point(fg.origin + np.array([0.0, 0.0, 0.09]))
            text.text = f"|F| {f_norm:.1f} N  접촉점 못 찾음 ({c.status})"
            text.scale.z = 0.012
            self.get_logger().warning(
                f"{side}: |F| {f_norm:.1f} N 접촉점 없음 ({c.status}), 힘선-손가락 최소거리 {d_line:.0f} mm, "
                f"센서값 F {np.round(w[:3], 1).tolist()} N M {np.round(w[3:], 3).tolist()} Nm", throttle_duration_sec=1.0)
            return [point_m, arrow, text, line]
        fg.recent = (fg.recent + [(c.point.copy(), force.copy())])[-SMOOTH_MEDIAN:]
        med_p = np.median([q for q, _ in fg.recent], axis=0)
        med_f = np.median([g for _, g in fg.recent], axis=0)
        point_hz = max(POINT_HZ * min(1.0, (f_norm / SMOOTH_REF_N) ** 2), 0.2)
        if fg.shown is None:
            fg.p_filt, fg.f_filt = Smooth2(med_p), Smooth2(med_f)
            fg.shown = (med_p, med_f)
        else:
            fg.far = fg.far + 1 if np.linalg.norm(med_p - fg.shown[0]) > 0.02 else 0
            if fg.far >= JUMP_FRAMES:  # really moved (e.g. pressed another link): go there at once
                fg.p_filt.reset(med_p)
                fg.far = 0
            fg.shown = (fg.p_filt.update(med_p, point_hz), fg.f_filt.update(med_f, FORCE_HZ))
        p, force = fg.shown
        f_shown = float(np.linalg.norm(force))
        if fg.f_text is None or abs(f_shown - fg.f_text) >= TEXT_STEP_N:
            fg.f_text = f_shown
        link = ["센서쪽", "링크1", "링크2"][int(fg.group[c.face])]
        point_m.action = Marker.ADD
        point_m.pose.position = to_point(p)
        point_m.scale.x = point_m.scale.y = point_m.scale.z = 0.008
        if c.status != "ok":
            point_m.color.g = 0.5
        arrow.action = Marker.ADD
        arrow.points = [to_point(p - ARROW_M_PER_N * force), to_point(p)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.003, 0.007, 0.01
        text.action = Marker.ADD
        text.pose.position = to_point(p + np.array([0.0, 0.0, 0.03]))
        text.text = f"{fg.f_text:.1f} N {link}" + (" (?)" if c.alternatives else "")
        text.scale.z = 0.012
        msg = PointStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.point = to_point(p)
        self.point_pub[side].publish(msg)
        return [point_m, arrow, text, line]

    def log_row(self, side, fg, f_norm, w, force, c, r0, u, d_line):
        """One CSV row: wrench, contact point and force line (sensor axes: origin = tool face centre)."""
        link = "" if c.point is None else ["sensor_side", "link1", "link2"][int(fg.group[c.face])]
        p_w = c.point * 1000 if c.point is not None else [math.nan] * 3
        p_s = fg.to_sensor_mm(c.point) if c.point is not None else [math.nan] * 3
        # line point nearest the sensor tool face centre, in sensor axes
        q = r0 + ((fg.tool - r0) @ u) * u
        q_s, u_s = fg.to_sensor_mm(q), fg.rot.T @ u
        row = [round(time.time() - self.t0, 3), side, fg.press["n"], round(f_norm, 3), *np.round(w, 4),
               *np.round(force, 3), c.status, link, len(c.alternatives), *np.round(p_w, 2), *np.round(p_s, 2),
               *np.round(q_s, 2), *np.round(u_s, 4), *np.round(q * 1000, 2), round(d_line, 2),
               round(c.free_moment, 4)] + [round(self.joint_deg.get(i, math.nan), 2) for i in (1, 2, 3, 4)]
        self.csv.writerow(row)
        fg.press["rows"].append((f_norm, c.status, link, None if c.point is None else p_s, q_s, u_s, d_line))

    def summarize(self, side, fg):
        """One line per press: peak force, where the point was, where the force line ran."""
        rows = fg.press["rows"] if fg.press else []
        if not rows:
            return
        f = np.array([r[0] for r in rows])
        if f.max() < self.point_min:  # light touch: no point shown, nothing to summarize
            fg.press = None
            return
        strong = [r for r in rows if r[0] >= max(self.point_min, 0.6 * f.max())]  # settled part of the press
        pts = np.array([r[3] for r in strong if r[3] is not None])
        links = [r[2] for r in strong if r[2]]
        q = np.median([r[4] for r in strong], axis=0)
        u = np.median([r[5] for r in strong], axis=0)
        found = len(pts) / max(len(strong), 1)
        where = (f"접촉점(센서축) x {np.median(pts[:, 0]):+.0f} y {np.median(pts[:, 1]):+.0f} "
                 f"z {np.median(pts[:, 2]):+.0f} mm, 흩어짐 {pts.std(axis=0).max():.1f} mm, "
                 f"{max(set(links), key=links.count)}") if len(pts) else "접촉점 못 찾음"
        msg = (f"[누름 {fg.press['n']}] {side}: 최대 {f.max():.1f} N ({len(rows) / 30:.1f}초), {where} "
               f"(찾은 비율 {found * 100:.0f}%) | 힘선: 센서면 중심에서 가장 가까운 점 "
               f"x {q[0]:+.0f} y {q[1]:+.0f} z {q[2]:+.0f} mm, 방향 ({u[0]:+.2f}, {u[1]:+.2f}, {u[2]:+.2f}), "
               f"손가락까지 {np.median([r[6] for r in strong]):.0f} mm")
        self.get_logger().info(msg)
        with open(self.sum_path, "a", encoding="utf-8") as fsum:
            fsum.write(time.strftime("%H:%M:%S ") + msg + "\n")
        self.csv_file.flush()
        fg.press = None

    def marker(self, ns, mid, kind, rgb):
        m = Marker()
        m.header.frame_id = "world"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b = (float(c) for c in rgb)
        m.color.a = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        return m


def main():
    rclpy.init()
    node = HandContact()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.csv_file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
