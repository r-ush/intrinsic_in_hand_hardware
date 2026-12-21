#!/usr/bin/env python3
"""Real-time contact point on the part mounted on the AFT200 (D60 cylinder or L-shape), for RViz2.

Choose the part with the ROS parameter "part" (cylinder | lshape | finger; default: "part" in contact_config.json):
  python3 contact_node.py --ros-args -p part:=lshape
These config keys can also be overridden as ROS parameters (unset = value from contact_config.json):
  python3 contact_node.py --ros-args -p position_min_N:=5.0 -p force_weighted_display:=true

Subscribes:  /aft200/wrench (geometry_msgs/WrenchStamped, from ft_ros2_node.py)
Publishes:   /contact/point        geometry_msgs/PointStamped   (part frame; only while in contact AND
                                                                  |F| >= position_min_N, where the point is reliable)
             /contact/wrench_part  geometry_msgs/WrenchStamped  (tared, part frame, slow filter_cutoff_hz; used for the point)
             /contact/force_fast   geometry_msgs/WrenchStamped  (tared, part frame, fast_cutoff_hz, every sensor sample;
                                                                  for force control)
             /contact/in_contact   std_msgs/Bool                (decided on the fast signal with force_on_N / force_off_N;
                                                                  sent on every change and at estimate_rate_hz)
             /contact/markers      visualization_msgs/MarkerArray (point, force arrow, trail, label)
             /contact/part         visualization_msgs/MarkerArray (part STL and axes, latched)
Service:     /contact_estimator/tare (std_srvs/Trigger) re-zeroes with the part unloaded
"""
import dataclasses
import json
import math
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, TransformStamped, WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from contact_estimator import (ContactEstimator, load_config, load_stl_triangles,
                               rotation_sensor_from_part, wrench_to_part)

HERE = Path(__file__).resolve().parent
COLOR_OK = (0.1, 0.85, 0.25, 1.0)
COLOR_APPROX = (1.0, 0.6, 0.1, 1.0)
COLOR_AMBIGUOUS = (1.0, 0.95, 0.1, 1.0)
COLOR_LOW_FORCE = (0.6, 0.6, 0.6, 0.6)
# contact_config.json keys that a ROS parameter of the same name overrides when given.
PARAM_OVERRIDES = {"position_min_N": float, "show_low_force_estimate": bool, "force_weighted_display": bool}


def color(marker, rgba):
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = map(float, rgba)


def point(xyz):
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


class ContactNode(Node):
    def __init__(self):
        super().__init__("contact_estimator")
        config_path = self.declare_parameter("config", str(HERE / "contact_config.json")).value
        cfg = load_config(config_path, self.declare_parameter("part", "").value or None)
        self.part = cfg.get("part", "cylinder")
        for key, kind in PARAM_OVERRIDES.items():
            value = self.declare_parameter(key, None, ParameterDescriptor(dynamic_typing=True)).value
            if value is not None:
                if kind is bool and isinstance(value, str):
                    value = value.strip().lower() in ("1", "true", "yes", "on")
                cfg[key] = kind(value)
                self.get_logger().info(f"{key} = {cfg[key]} (ROS parameter overrides config)")
        self.frame = cfg["frame_id"]
        self.sign = cfg["wrench_sign"]
        if self.sign not in (-1, 1):
            raise ValueError("wrench_sign must be 1 or -1")
        self.rot = rotation_sensor_from_part(cfg)
        self.p = np.asarray(cfg["p_sensor_to_part_m"], float)
        self.torque_gain = np.asarray(cfg.get("torque_gain", 1.0), float) * np.ones(3)  # Mx, My, Mz
        self.moment_offset_z = float(cfg.get("moment_offset_z_m", 0.0))  # raises force lines, part stays put
        # sensor coupling: the force channels pick up part of the moment, F_true = F - C @ M (calib_height.py)
        self.crosstalk = np.asarray(cfg.get("force_moment_crosstalk", np.zeros((3, 3))), float)
        hm = cfg.get("height_map_m")  # [[measured line heights], [true heights]] from calib_height.py
        self.height_map = (np.asarray(hm[0], float), np.asarray(hm[1], float)) if hm else None
        # side pushes up to |Fz|/|F| = lo are treated as horizontal at the calibrated line height, fading out at hi:
        # the calibration learned that height from natural slightly-downward pen presses (2026-11-20: -Y face
        # error +26 -> +9 mm at 180 mm, rms 11.7 -> 9.0 mm on recorded presses)
        self.flatten = tuple(cfg.get("flatten_side_push", [0.3, 0.45]))
        hf = cfg.get("height_fix_dir")  # {"deg": [scale, offset_m]}: residual per push direction (calib_height.py)
        self.height_fix_dir = sorted((float(k), float(v[0]), float(v[1])) for k, v in hf.items()) if hf else None
        # per-launch height fix from session_calib.py (the sensor's bias changes from launch to launch);
        # re-read whenever the file changes, no relaunch needed
        self.session_file = HERE / "session_fix.json"
        self.session_mtime = None
        self.load_session_fix()
        hd = cfg.get("height_map_dir")  # {"deg": [[raw], [true]]}: per push direction (calib_height.py)
        self.height_map_dir = sorted((float(k), np.asarray(v[0], float), np.asarray(v[1], float))
                                     for k, v in hd.items()) if hd else None
        self.cutoff = cfg["filter_cutoff_hz"]
        self.on_n = cfg["force_on_N"]
        self.off_n = cfg["force_off_N"]
        self.tare_seconds = cfg["tare_seconds"]
        # Friction cone: a face is a candidate only if the push is within atan(mu) of its normal.
        # Stops a near-vertical edge press from being placed far down the vertical side wall.
        mu = float(cfg.get("friction_coef", 1.0))
        self.estimator = ContactEstimator(cfg["mesh"], tuple(cfg["contact_regions"]), cfg["approx_tolerance_mm"] / 1000,
                                          min_cos=1.0 / math.sqrt(1.0 + mu * mu))
        self.estimator.edge_band = float(cfg.get("edge_band_mm", 3.0)) / 1000
        self.estimator.edge_band_near_hole = float(cfg.get("edge_band_near_hole_mm", 1.0)) / 1000
        self.estimator.cylinder_edge_snap = cfg.get("edge_snap") == "cylinder"
        # Display-only smoothing of the sphere/arrow (topics and log stay unsmoothed).
        smooth_hz = float(cfg.get("display_smoothing_hz", 2.0))
        self.display_alpha = 1.0 if smooth_hz <= 0 else 1.0 - math.exp(-2 * math.pi * smooth_hz / cfg["estimate_rate_hz"])
        self.disp_point = None
        self.disp_force = None
        # Weight each point by |F|^2 (position variance ~ 1/|F|^2) so light-force jumps barely move the sphere.
        # At constant force this equals the plain smoothing above.
        self.force_weighted_display = bool(cfg.get("force_weighted_display", False))
        self.disp_wsum = 0.0
        self.display_meshes = cfg.get("display_meshes") or []
        if self.display_meshes:  # big assemblies: RViz loads the mesh files itself
            self.stl_triangles = None
            top = np.load(cfg["mesh"])["vertices_m"]
        else:
            self.stl_triangles = load_stl_triangles(cfg["stl"]) / 1000.0  # mm -> m
            top = self.stl_triangles.reshape(-1, 3)
        # label above the part, centred on it. Finger: in sensor axes ("world", sensor lying flat on the grid),
        # since the part frame there keeps the tilted final_1.stl axes.
        self.label_frame = "world" if self.display_meshes else self.frame
        if self.display_meshes:
            top = top @ self.rot.T + self.p
        lo, hi = top.min(axis=0), top.max(axis=0)
        self.label_pos = (0.0 if self.display_meshes else (lo[0] + hi[0]) / 2,
                          0.0 if self.display_meshes else (lo[1] + hi[1]) / 2,
                          (max(hi[2], 0.26) if self.display_meshes else hi[2]) + 0.025)  # finger: above it straight
        self.show_theta = cfg.get("edge_snap") == "cylinder"

        self.offset = None
        self.tare_samples = []
        self.tare_start = None
        self.filtered = None
        self.last_stamp = None
        self.in_contact = False
        # Fast path for control: contact on/off and force with a light filter.
        self.fast_cutoff = float(cfg.get("fast_cutoff_hz", 35.0))
        self.fast = None
        # The point is only trusted above this force (press analysis 2026-11-12: about 3-5 mm at 7 N).
        self.position_min = float(cfg.get("position_min_N", 7.0))
        self.show_low_force = bool(cfg.get("show_low_force_estimate", True))
        self.trail = deque(maxlen=max(int(cfg["trail_points"]), 1))
        self.show_trail = cfg["trail_points"] > 0
        self.trail_seconds = float(cfg.get("trail_seconds", 3.0))  # 0 keeps points until re-tare

        # Moving finger links (part:=finger): joint angles from finger_joint_state_node.py.
        self.kin = None
        self.joint_deg = None  # None until the first /finger/joint_states: CAD pose
        self.joint_time = None  # monotonic time of the last joint message
        self.pose_deg = None  # joint angles the mesh and estimator are posed at
        self.grav_delta = np.zeros(3)  # moment change from the links' weight since the tare [N m, sensor axes]
        self.tare_coms = None
        self.part_dirty = False
        if cfg.get("kinematics"):
            spec = json.loads(Path(cfg["kinematics"]).read_text(encoding="utf-8"))["kinematics"]
            self.kin = {
                "joints": [(np.array(j["axis_part"], float), np.array(j["point_part_m"], float),
                            float(j["cad_angle_deg"]), j["name"]) for j in spec["joints"]],
                "mass": np.array(spec["mass_kg"], float),
                "com": np.array(spec["com_part_m"], float),
            }
            if cfg.get("mass_kg"):
                self.kin["mass"] = np.array(cfg["mass_kg"], float)
            self.gravity = np.array(cfg.get("gravity_sensor", [0.0, 0.0, -9.81]), float)
            self.gravity_comp = bool(cfg.get("gravity_compensation", True))
            self.poses = self.group_poses(None)
            self.create_subscription(JointState, cfg.get("joint_topic", "/finger/joint_states"), self.on_joints, 10)
        self.create_subscription(WrenchStamped, cfg["input_topic"], self.on_wrench, 100)
        self.point_pub = self.create_publisher(PointStamped, "/contact/point", 10)
        self.wrench_pub = self.create_publisher(WrenchStamped, "/contact/wrench_part", 10)
        self.fast_pub = self.create_publisher(WrenchStamped, "/contact/force_fast", 100)
        self.contact_pub = self.create_publisher(Bool, "/contact/in_contact", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/contact/markers", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.part_pub = self.create_publisher(MarkerArray, "/contact/part", latched)
        self.create_service(Trigger, "~/tare", self.on_tare)
        self.create_timer(1.0, self.load_session_fix)
        self.create_timer(1.0 / cfg["estimate_rate_hz"], self.on_timer)

        self.tf_broadcaster = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        # "world" = sensor axes. The part (STL, contact points) is drawn rotated by yaw/R and shifted by p.
        tf.header.frame_id = "world"
        tf.child_frame_id = self.frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, self.p)
        q = quat_from_matrix(self.rot)
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = q
        self.tf_broadcaster.sendTransform(tf)
        # Republish so the cylinder comes back after RViz Reset or a display toggle.
        self.part_msg = self.part_markers()
        self.part_pub.publish(self.part_msg)
        self.create_timer(2.0, lambda: self.part_pub.publish(self.part_msg))

        self.get_logger().info(
            f"part={self.part} ({Path(cfg['stl']).name}, regions {cfg['contact_regions']}), "
            f"sign={self.sign:+d} torque_gain={self.torque_gain.round(3).tolist()} moment_offset_z={self.moment_offset_z * 1000:+.1f}mm height_map={'dir ' + str([int(d) for d, _, _ in self.height_map_dir]) if self.height_map_dir else ('on' if self.height_map else 'off')} crosstalk={self.crosstalk[:2, :2].round(3).tolist()} yaw/R={self.rot.round(3).tolist()} p={self.p.tolist()} m, "
            f"on/off={self.on_n}/{self.off_n} N (fast {self.fast_cutoff:g} Hz), point filter {self.cutoff} Hz, "
            f"point shown from {self.position_min:g} N"
        )
        self.start_tare()

    # ---------- finger joints ----------
    def group_poses(self, joint_deg):
        """[(R, t)] per rigid group (base, link1, link2) from the mesh-file (CAD) pose to joint_deg."""
        poses = [(np.eye(3), np.zeros(3))]
        rot, trans = np.eye(3), np.zeros(3)
        for k, (axis, pivot, cad, _) in enumerate(self.kin["joints"]):
            angle = 0.0 if joint_deg is None else math.radians(joint_deg[k] - cad)
            r = axis_angle(axis, angle)
            # x -> rot (r (x - pivot) + pivot) + trans: each joint turns about its CAD axis, carried by the parent
            rot, trans = rot @ r, rot @ (pivot - r @ pivot) + trans
            poses.append((rot.copy(), trans.copy()))
        return poses

    def coms_sensor(self):
        """Centre of mass of each group in sensor axes for the current poses."""
        return np.array([self.rot @ (r @ c + t) + self.p for (r, t), c in zip(self.poses, self.kin["com"])])

    def on_joints(self, msg):
        named = dict(zip(msg.name, msg.position))
        try:
            deg = [math.degrees(named[name]) for _, _, _, name in self.kin["joints"]]
        except KeyError:
            return
        self.joint_deg = deg
        self.joint_time = time.monotonic()
        if self.pose_deg is not None and max(abs(a - b) for a, b in zip(deg, self.pose_deg)) < 0.2:
            return
        self.pose_deg = deg
        self.poses = self.group_poses(deg)
        self.estimator.set_group_poses(self.poses)
        if self.gravity_comp and self.tare_coms is not None:
            shift = self.coms_sensor() - self.tare_coms
            self.grav_delta = (self.kin["mass"][:, None] * np.cross(shift, self.gravity)).sum(axis=0)
        self.part_dirty = True

    # ---------- input ----------
    def start_tare(self):
        self.tare_samples = []
        self.tare_start = None
        self.offset = None
        self.filtered = None
        self.fast = None
        self.set_contact(False)
        self.trail.clear()
        self.get_logger().warning(f"영점 측정 중: {self.tare_seconds:.1f}초 동안 부품(실린더/손가락)에서 손을 떼세요")

    def on_tare(self, _request, response):
        self.start_tare()
        response.success = True
        response.message = "taring; keep the part unloaded"
        return response

    def on_wrench(self, msg):
        f, t = msg.wrench.force, msg.wrench.torque
        raw = np.array([f.x, f.y, f.z, t.x, t.y, t.z])
        now = time.monotonic()

        if self.offset is None:
            self.tare_start = self.tare_start or now
            self.tare_samples.append(raw)
            if now - self.tare_start >= self.tare_seconds and len(self.tare_samples) >= 20:
                samples = np.array(self.tare_samples)
                self.offset = samples.mean(axis=0)
                if self.kin is not None:
                    self.tare_coms = self.coms_sensor()
                    self.grav_delta = np.zeros(3)
                std = samples.std(axis=0)
                self.get_logger().info(
                    f"영점 완료 ({len(samples)} samples). 잡음 std F={std[:3].round(3).tolist()} N, "
                    f"M={std[3:].round(4).tolist()} Nm"
                )
            return

        wrench = raw - self.offset
        wrench[3:] *= self.torque_gain  # sensor torque scale (calib_height.py)
        # crosstalk / origin correction: full up to |Fz| = 0.6 |F| (side pushes, also on slanted faces), fading to
        # none at 0.9 (pushes from above, |Fz|/|F| 0.94-1.0, already land right without it)
        f_norm = float(np.linalg.norm(wrench[:3]))
        weight = 0.0 if f_norm < 1e-6 else min(max((0.9 - abs(wrench[2]) / f_norm) / 0.3, 0.0), 1.0)
        wrench[:3] -= weight * (self.crosstalk @ wrench[3:])
        wrench[3:] += weight * self.moment_offset_z * np.array([-wrench[1], wrench[0], 0.0])  # e_z x F
        if self.height_fix_dir is not None and weight > 0.0:
            self.fix_height_per_direction(wrench, weight)
        if self.kin is not None:
            # weight of the moved links: the sensor reads sign * (external wrench), gravity is external
            wrench[3:] -= self.sign * self.grav_delta
        if self.height_map is not None or self.height_map_dir is not None:
            self.correct_height(wrench)
        if self.flatten and self.flatten[1] > self.flatten[0] and self.session_mtime is None:
            self.flatten_side_push(wrench)
        force, moment = wrench_to_part(wrench[:3], wrench[3:], self.rot, self.p, self.sign)
        sample = np.concatenate([force, moment])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.filtered is None or self.last_stamp is None:
            self.filtered = sample
        else:
            dt = min(max(stamp - self.last_stamp, 0.0), 0.1)
            alpha = 1.0 - math.exp(-2.0 * math.pi * self.cutoff * dt)
            self.filtered = self.filtered + alpha * (sample - self.filtered)
        fast_alpha = 1.0 if self.fast is None else 1.0 - math.exp(-2.0 * math.pi * self.fast_cutoff * dt)
        self.fast = sample if self.fast is None else self.fast + fast_alpha * (sample - self.fast)
        self.last_stamp = stamp
        out = WrenchStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame
        out.wrench.force.x, out.wrench.force.y, out.wrench.force.z = map(float, self.fast[:3])
        out.wrench.torque.x, out.wrench.torque.y, out.wrench.torque.z = map(float, self.fast[3:])
        self.fast_pub.publish(out)
        f_fast = float(np.linalg.norm(self.fast[:3]))
        self.set_contact(f_fast > (self.off_n if self.in_contact else self.on_n))

    def flatten_side_push(self, w):
        """In place: tilt a nearly horizontal force line to horizontal about its closest point to the sensor."""
        f = w[:3]
        n2 = float(f @ f)
        if n2 < 1.0:
            return
        lo, hi = self.flatten
        a = min(max((hi - abs(f[2]) / math.sqrt(n2)) / (hi - lo), 0.0), 1.0)
        if a <= 0.0:
            return
        r0 = np.cross(f, w[3:]) / n2
        fh = np.array([f[0], f[1], 0.0])
        fh *= math.sqrt(n2) / (np.linalg.norm(fh) + 1e-12)
        fn = (1.0 - a) * f + a * fh
        fn *= math.sqrt(n2) / (np.linalg.norm(fn) + 1e-12)
        w[:3] = fn
        w[3:] = np.cross(r0, fn)

    def load_session_fix(self):
        try:
            mtime = self.session_file.stat().st_mtime
        except OSError:
            if self.session_mtime is not None:
                self.session_mtime, self.height_fix_dir = None, None
                self.get_logger().info("session_fix.json 없음: 세션 보정 끔")
            return
        if mtime == self.session_mtime:
            return
        try:
            data = json.loads(self.session_file.read_text(encoding="utf-8"))
            if "height_table_dir" in data:  # {deg: [[line height m, shift m], ...]}: piecewise linear in height
                fix = data["height_table_dir"]
                self.height_fix_dir = sorted((float(k), np.array(v, float)) for k, v in fix.items())
            else:
                fix = data["height_fix_dir"]
                self.height_fix_dir = sorted((float(k), float(v[0]), float(v[1])) for k, v in fix.items())
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warning(f"session_fix.json 읽기 실패: {e}")
            return
        self.session_mtime = mtime
        self.get_logger().info(f"세션 높이 보정 적용: {fix}")

    def fix_height_per_direction(self, w, weight):
        """Per push direction, line height z -> scale * z + offset (blend of the two nearest calibrated directions)."""
        f, m = w[:3], w[3:]
        n2 = float(f @ f)
        if n2 < 1.0:
            return
        r0 = np.cross(f, m) / n2
        fh2 = float(f[0] ** 2 + f[1] ** 2)
        if fh2 < 1e-9:
            return
        p_ax = r0 - (r0[0] * f[0] + r0[1] * f[1]) / fh2 * f  # point of the line nearest the z axis
        ang = math.degrees(math.atan2(self.sign * f[1], self.sign * f[0]))
        fixes = self.height_fix_dir
        dist = [abs((ang - fx[0] + 180.0) % 360.0 - 180.0) for fx in fixes]
        order = np.argsort(dist)
        a, b = order[0], order[min(1, len(order) - 1)]
        wa = 1.0 if a == b or dist[a] + dist[b] < 1e-9 else dist[b] / (dist[a] + dist[b])
        z = p_ax[2]

        def move(fx):  # how far to move the line (x, y, z), sensor axes
            if len(fx) == 2:  # table [height, dz(, dx, dy)]: interpolated in height, held beyond the ends
                t = fx[1]
                return np.array([np.interp(z, t[:, 0], t[:, k]) if t.shape[1] > k else 0.0 for k in (2, 3, 1)])
            return np.array([0.0, 0.0, fx[1] * z + fx[2] - z])
        d = wa * move(fixes[a]) + (1.0 - wa) * move(fixes[b])
        w[3:] = m + np.cross(weight * d, f)  # line moved by d

    def correct_height(self, w):
        """Move the force line to its calibrated height (calib_height.py), in place, sensor axes.
        The line's closest point to the sensor origin gets z -> map(z); for steep forces the change fades out."""
        f, m = w[:3], w[3:]
        n2 = float(f @ f)
        if n2 < 1.0:
            return
        r0 = np.cross(f, m) / n2
        z = r0[2]

        def through(raw, true):
            if z <= raw[0]:
                return true[0] + (z - raw[0]) * (true[1] - true[0]) / (raw[1] - raw[0])
            if z >= raw[-1]:
                return true[-1] + (z - raw[-1]) * (true[-1] - true[-2]) / (raw[-1] - raw[-2])
            return float(np.interp(z, raw, true))

        if self.height_map_dir is not None:
            ang = math.degrees(math.atan2(self.sign * f[1], self.sign * f[0]))
            maps = self.height_map_dir
            # blend the two nearest calibrated directions (angular distance, wraps at 360)
            dist = [abs((ang - d + 180.0) % 360.0 - 180.0) for d, _, _ in maps]
            order = np.argsort(dist)
            a, b = order[0], order[1] if len(order) > 1 else order[0]
            da, db = dist[a], dist[b]
            wa = 1.0 if da + db < 1e-9 or a == b else db / (da + db)
            zt = wa * through(maps[a][1], maps[a][2]) + (1.0 - wa) * through(maps[b][1], maps[b][2])
        else:
            zt = through(*self.height_map)
        # full correction for the push angles it was calibrated with (|Fz| < 0.4 |F|), fading out for steep pushes
        vert = abs(f[2]) / math.sqrt(n2)
        weight = min(max((0.8 - vert) / 0.4, 0.0), 1.0)
        r0[2] = z + weight * (zt - z)
        w[3:] = np.cross(r0, f) + (m @ f) / n2 * f

    def set_contact(self, value):
        """Contact state from the fast signal; published at once when it changes."""
        if value != self.in_contact:
            self.in_contact = value
            self.contact_pub.publish(Bool(data=value))

    # ---------- estimation and output ----------
    def on_timer(self):
        if self.part_dirty:
            self.part_dirty = False
            self.part_msg = self.part_markers()
            self.part_pub.publish(self.part_msg)
        if self.filtered is None:
            return
        force, moment = self.filtered[:3], self.filtered[3:]
        stamp = self.get_clock().now().to_msg()
        self.publish_wrench(force, moment, stamp)

        f_norm = float(np.linalg.norm(force))
        self.contact_pub.publish(Bool(data=self.in_contact))  # heartbeat; changes are sent from on_wrench
        if not self.in_contact:
            self.disp_point = self.disp_force = None
            self.publish_markers(None, force, f"no contact  |F| {f_norm:.1f} N", stamp)
            return

        contact = self.estimator.estimate(force, moment)
        if contact.point is None:
            label = "check wrench_sign" if contact.status == "check_sign" else "no surface hit"
            self.publish_markers(None, force, f"{label}  |F| {f_norm:.1f} N", stamp)
            self.get_logger().warning(f"{contact.status}: |F|={f_norm:.1f} N", throttle_duration_sec=1.0)
            return

        if f_norm < self.position_min:
            # In contact, but too light for a trustworthy point: no /contact/point, no trail, grey marker only.
            text = f"contact  |F| {f_norm:.1f} N < {self.position_min:g} N: position unreliable"
            self.disp_point = self.disp_force = None
            self.publish_markers(contact if self.show_low_force else None, force, text, stamp, low=True)
            return

        c = contact.point
        theta = math.degrees(math.atan2(c[1], c[0]))
        region = self.estimator.region_names.get(contact.region, "?")
        # finger display: sensor axes, origin = centre of the sensor top (mating) face, so z = height above it
        cs = self.rot @ c
        lc = cs if self.display_meshes else c  # coordinates for the terminal log
        text = (f"{region}  z {c[2] * 1000:.1f} mm  th {theta:.0f} deg  |F| {f_norm:.1f} N" if self.show_theta else
                f"{region}  ({cs[0] * 1000:.0f}, {cs[1] * 1000:.0f}, {cs[2] * 1000:.0f}) mm  |F| {f_norm:.1f} N")
        if self.joint_deg is not None:
            text += "  q(" + ", ".join(f"{a:.0f}" for a in self.joint_deg) + ")deg"
        if contact.status == "approx":
            text += "  (approx)"
        if contact.alternatives:
            text += f"  (ambiguous: {len(contact.alternatives) + 1} candidates)"
        self.trail.append((time.monotonic(), c))
        w = f_norm ** 2
        if self.disp_point is None:
            self.disp_point, self.disp_force = c.copy(), force.copy()
            self.disp_wsum = w
        else:
            k = self.display_alpha
            if self.force_weighted_display:
                self.disp_wsum = (1.0 - self.display_alpha) * self.disp_wsum + w
                k = w / self.disp_wsum
            self.disp_point += k * (c - self.disp_point)
            self.disp_force += self.display_alpha * (force - self.disp_force)
        self.publish_markers(dataclasses.replace(contact, point=self.disp_point.copy()), self.disp_force, text, stamp)
        out = PointStamped()
        out.header.stamp = stamp
        out.header.frame_id = self.frame
        out.point = point(c)
        self.point_pub.publish(out)
        self.get_logger().info(
            f"[{contact.status}] {region}: x {lc[0] * 1000:6.1f} y {lc[1] * 1000:6.1f} z {lc[2] * 1000:6.1f} mm"
            + (" (z from sensor top face)" if self.display_meshes else f", theta {theta:6.1f} deg")
            + (f", q {[round(a, 1) for a in self.joint_deg]} deg" if self.joint_deg is not None else "")
            + f", |F| {f_norm:5.1f} N, free moment {contact.free_moment * 1000:5.1f} mNm"
            + "".join(f" | also possible: x {a[0] * 1000:.1f} y {a[1] * 1000:.1f} z {a[2] * 1000:.1f} mm"
                      for a in ([self.rot @ a for a in contact.alternatives] if self.display_meshes
                                else contact.alternatives)),
            throttle_duration_sec=0.25,
        )

    def publish_wrench(self, force, moment, stamp):
        msg = WrenchStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame
        msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, force)
        msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, moment)
        self.wrench_pub.publish(msg)

    def new_marker(self, ns, marker_id, marker_type, stamp):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = stamp
        m.ns = ns
        m.id = marker_id
        m.type = marker_type
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def publish_markers(self, contact, force, text, stamp, low=False):
        markers = MarkerArray()

        label = self.new_marker("label", 0, Marker.TEXT_VIEW_FACING, stamp)
        label.header.frame_id = self.label_frame
        label.pose.position.x, label.pose.position.y, label.pose.position.z = map(float, self.label_pos)
        label.scale.z = 0.007
        # This RViz2 font drops any text containing a plain space: fields joined by tabs, spaces removed.
        if self.kin is not None and (self.joint_time is None or time.monotonic() - self.joint_time > 1.0):
            # shape is not following the real finger: say so on screen and in the terminal
            text += "  NO-JOINT-INPUT: shape fixed (run finger_joint_state_node.py)"
            self.get_logger().warning("/finger/joint_states 없음: 손가락 모양이 실제와 다를 수 있음 "
                                      "(finger_joint_state_node.py 실행/모터 포트 권한 확인)",
                                      throttle_duration_sec=5.0)
        label.text = "\t".join(field.replace(" ", "") for field in text.split("  ") if field.strip())
        color(label, (1.0, 1.0, 1.0, 1.0))
        markers.markers.append(label)

        sphere = self.new_marker("contact", 0, Marker.SPHERE, stamp)
        arrow = self.new_marker("contact", 1, Marker.ARROW, stamp)
        if contact is None:
            sphere.action = Marker.DELETE
            arrow.action = Marker.DELETE
        else:
            rgba = (COLOR_LOW_FORCE if low else COLOR_AMBIGUOUS if contact.alternatives
                    else COLOR_OK if contact.status == "ok" else COLOR_APPROX)
            sphere.pose.position = point(contact.point)
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.006
            color(sphere, rgba)
            f_norm = float(np.linalg.norm(force))
            length = min(max(f_norm * 0.004, 0.015), 0.08)
            arrow.points = [point(contact.point - force / f_norm * length), point(contact.point)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.0025, 0.006, 0.01
            color(arrow, (0.95, 0.2, 0.2, 1.0))
        alt = self.new_marker("alternatives", 0, Marker.SPHERE_LIST, stamp)
        if contact is not None and contact.alternatives:
            alt.points = [point(a) for a in contact.alternatives]
            alt.scale.x = alt.scale.y = alt.scale.z = 0.006
            color(alt, (1.0, 0.95, 0.1, 0.45))
        else:
            alt.action = Marker.DELETE
        markers.markers += [sphere, arrow, alt]

        if self.show_trail:
            trail = self.new_marker("trail", 0, Marker.POINTS, stamp)
            now = time.monotonic()
            while self.trail_seconds > 0 and self.trail and now - self.trail[0][0] > self.trail_seconds:
                self.trail.popleft()
            if self.trail:
                trail.points = [point(c) for _, c in self.trail]
                trail.scale.x = trail.scale.y = 0.002
                color(trail, (0.3, 0.7, 1.0, 0.8))
                if self.trail_seconds > 0:  # older points fade out
                    for t, _ in self.trail:
                        faded = Marker().color
                        faded.r, faded.g, faded.b = 0.3, 0.7, 1.0
                        faded.a = max(0.1, 1.0 - (now - t) / self.trail_seconds)
                        trail.colors.append(faded)
            else:
                trail.action = Marker.DELETE
            markers.markers.append(trail)
        self.marker_pub.publish(markers)

    def part_markers(self):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        if self.display_meshes:
            for i, item in enumerate(self.display_meshes):
                mesh = self.new_marker("part", i, Marker.MESH_RESOURCE, stamp)
                mesh.mesh_resource = "file://" + item["file"]
                mesh.scale.x = mesh.scale.y = mesh.scale.z = float(item.get("scale", 1.0))
                if self.kin is not None and item.get("group") is not None:
                    r, t = self.poses[int(item["group"])]
                    mesh.pose.position = point(t)
                    q = quat_from_matrix(r)
                    mesh.pose.orientation.x, mesh.pose.orientation.y, mesh.pose.orientation.z, \
                        mesh.pose.orientation.w = q
                color(mesh, item.get("rgba", (0.75, 0.75, 0.8, 0.45)))
                markers.markers.append(mesh)
        else:
            mesh = self.new_marker("part", 0, Marker.TRIANGLE_LIST, stamp)
            mesh.scale.x = mesh.scale.y = mesh.scale.z = 1.0
            mesh.points = [point(v) for v in self.stl_triangles.reshape(-1, 3)]
            color(mesh, (0.75, 0.75, 0.8, 0.45))
            markers.markers.append(mesh)
        for i, (axis, rgba) in enumerate(zip(np.eye(3), [(1, 0, 0, 1), (0, 1, 0, 1), (0, 0, 1, 1)])):
            arrow = self.new_marker("axes", i, Marker.ARROW, stamp)
            arrow.header.frame_id = "world"  # sensor axes
            arrow.points = [point((0, 0, 0)), point(axis * 0.045)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.0015, 0.004, 0.006
            color(arrow, rgba)
            markers.markers.append(arrow)
        for i, (text, pos, rgba) in enumerate([("sensor +X", (0.05, 0, 0), (1.0, 0.3, 0.3, 1.0)),
                                               ("sensor +Y", (0, 0.05, 0), (0.3, 0.9, 0.3, 1.0))]):
            label = self.new_marker("axes", 3 + i, Marker.TEXT_VIEW_FACING, stamp)
            label.header.frame_id = "world"
            label.pose.position.x, label.pose.position.y, label.pose.position.z = map(float, pos)
            label.scale.z = 0.006
            label.text = text.replace(" ", "\t")  # plain spaces break RViz2 text here (see publish_markers)
            color(label, rgba)
            markers.markers.append(label)
        return markers


def axis_angle(axis, angle):
    """Rotation matrix about a unit axis (Rodrigues)."""
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def quat_from_matrix(r):
    """(x, y, z, w) of a 3x3 rotation matrix."""
    w = math.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    n = math.sqrt(w * w + x * x + y * y + z * z)
    return x / n, y / n, z / n, w / n


def main():
    rclpy.init()
    node = ContactNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
