#!/usr/bin/env python3
"""Play a path saved from the planner page (demo_workspace (1).html) ('경로 저장 (JSON)') on the two-finger hand, the way the slider
window moves it: planner joint angles -> goal ticks on /hand/goal_ticks (same topic and tick convention as
joint_slider.py; finger_joint_state_node.py clamps and sends them to the motors). joint_slider.py is not changed;
it only publishes while one of its sliders is dragged, so leave it alone while this window plays.

    ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=hand slider:=true ...  # terminal 1
    python3 traj_player.py ~/Downloads/traj_tip_R15.json        # terminal 2 (no path: newest ~/Downloads/traj_*.json)
    python3 traj_player.py traj.json --preview                  # no motors: this window publishes /hand/joint_states
                                                                #  itself (launch with joints:=none) -> RViz only

Which finger rolls: --mover can0 (default) mirrors the page's path, so the page's right finger's motion is done
by the left finger (can0 sensor, IDs 2/1) and the right finger (can1) holds; --mover can1 plays it as the page.
Joint mapping: planner [left th1, left th2, right th1, right th2] -> hand.json fingers.*.motor_ids
(left [2, 1], right [4, 3]); tick = zero + sign * deg * 4096/360 with hand_calib.json, as the slider does.
Frames outside hand_calib.json "tick_range" (default 1024..3072, about +-90 deg) are not played: playback ends
at the frame before the first one outside.

Nothing moves until a button is pressed:
  1 벌린 시작 자세   the slider frame's pose with both th1 opened outwards (put the object in by hand)
  2 쥐기             move to the slider frame's pose (then the hand is "on the path")
  재생 / 일시정지    run along the path to its end at the chosen total time (처음으로: back to frame 0)
  프레임 슬라이더    on the path: the hand follows the slider along the path at the playback speed (both ways)
  3 놓기             open both th1 from where the hand is
  멈춤               hold the present position and leave the path
The planned object (or USB plug) is drawn in RViz on /hand/markers (namespace traj_plan); with
--obj-stl ../D30_cylinder.stl its length is used, its size is checked against the path (R, '긴/짧은 원통') and the
window shows where to put the object (centre and bottom height). The object is drawn as a round cylinder.
Each run is logged to contact_sensing/logs/traj_play_*.csv (time, command and present angles).
원통 지름 (window) / --D: the same path re-planned for another round cylinder with the page's own planner
(traj_regen.js, ~30 s, cached in contact_sensing/traj_gen/). Playback speed: each part of the path is slowed
to --vmax [deg/s] and speeds change at most --amax [deg/s^2] (no sudden jumps the motors cannot follow).
"""
import argparse
import csv
import glob
import json
import math
import os
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
HAND = HERE.parent / "hand_part"
PAGE = HERE.parent / "demo_workspace (1).html"  # the planner page (its planner is used to re-plan and smooth)
TICK_PER_DEG = 4096 / 360
TICK_MIN, TICK_MAX = 1024, 3072  # same defaults as joint_slider.py / finger_joint_state_node.py
NAMES = ["왼손 θ₁", "왼손 θ₂", "오른손 θ₁", "오른손 θ₂"]
TH1 = (0, 2)  # planner indices of the two th1 joints (opening = th1 - open)
SEND_HZ = 30.0


class Hand:
    """hand.json + hand_calib.json: planner joint index -> motor id, degrees <-> goal ticks, planner plane -> world."""

    def __init__(self, hand_dir=HAND):
        model = json.loads((hand_dir / "hand.json").read_text(encoding="utf-8"))
        calib = json.loads((hand_dir / "hand_calib.json").read_text(encoding="utf-8"))
        left, right = model["fingers"]["left"], model["fingers"]["right"]
        self.ids = [int(left["motor_ids"][0]), int(left["motor_ids"][1]),
                    int(right["motor_ids"][0]), int(right["motor_ids"][1])]
        self.zero = {i: int(calib["zero"][str(i)]) for i in self.ids}
        self.sign = {i: int(calib["sign"][str(i)]) for i in self.ids}
        rng = calib.get("tick_range", {})
        self.range = {i: tuple(int(v) for v in rng.get(str(i), (TICK_MIN, TICK_MAX))) for i in self.ids}
        self.lim = []  # joint-angle range [deg] the tick range allows, per planner index
        for i in self.ids:
            a, b = ((t - self.zero[i]) * self.sign[i] / TICK_PER_DEG for t in self.range[i])
            self.lim.append((min(a, b), max(a, b)))
        # planner frame: origin = midpoint of the two J1 axes, x across (left -> right finger), y along the straight
        # fingers; the left finger flexes (+) about its axis_world, which is -z of the planner frame
        pl, pr = np.array(left["pivots_world_m"][0], float), np.array(right["pivots_world_m"][0], float)
        self.mid = (pl + pr) / 2
        self.ex = (pr - pl) / np.linalg.norm(pr - pl)
        self.zp = -np.array(left["axis_world"], float)
        self.ey = np.cross(self.zp, self.ex)

    def ticks(self, deg):
        out = {}
        for i, a in zip(self.ids, deg):
            lo, hi = self.range[i]
            out[i] = min(max(int(round(self.zero[i] + self.sign[i] * a * TICK_PER_DEG)), lo), hi)
        return out

    def inside(self, deg, tol=0.05):
        return all(lo - tol <= a <= hi + tol for a, (lo, hi) in zip(deg, self.lim))

    def clamp(self, deg):
        return np.array([min(max(a, lo), hi) for a, (lo, hi) in zip(deg, self.lim)])

    def world(self, p_mm):
        return self.mid + (p_mm[0] * self.ex + p_mm[1] * self.ey) / 1000.0


def load_stl(path):
    """Vertices (n x 3) of a binary or ASCII STL."""
    b = Path(path).read_bytes()
    if b[:5] == b"solid" and b"facet" in b[:512]:
        import re
        return np.array([[float(x) for x in m.split()] for m in re.findall(rb"vertex\s+([^\n\r]+)", b)])
    n = int.from_bytes(b[80:84], "little")
    d = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return d["v"].reshape(-1, 3).astype(float)


def rot_axis_angle(axis, ang):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * (K @ K)


def quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


class ObjectMesh:
    """Cylinder STL (mm or m): radius, length and axis from its bounding box; posed at the planned object centre
    with its axis along the joint axes and its middle on the fingers' mid-plane (centre of left_link2.stl)."""

    def __init__(self, path, hand, finger_stl=HAND / "left_link2.stl"):
        self.path = Path(path).resolve()
        v = load_stl(self.path)
        self.scale = 0.001 if np.ptp(v, axis=0).max() > 1.0 else 1.0  # mm -> m
        lo, hi = v.min(0), v.max(0)
        ext, self.centre = hi - lo, (hi + lo) / 2
        best = None
        for a in range(3):  # cylinder axis: the two other extents are equal (the diameter)
            o = [i for i in range(3) if i != a]
            r = np.hypot(v[:, o[0]] - self.centre[o[0]], v[:, o[1]] - self.centre[o[1]]).max()
            score = abs(ext[o[0]] - ext[o[1]]) + abs(2 * r - ext[o[0]])
            if best is None or score < best[0]:
                best = (score, a, o)
        _, a, o = best
        self.radius_mm = ext[o[0]] / 2 * self.scale * 1000
        self.length_mm = ext[a] * self.scale * 1000
        self.axis = np.eye(3)[a]
        self.hand = hand
        self.jaxis = -hand.zp  # joint-axis direction (world)
        fv = load_stl(finger_stl)
        fv = fv * (0.001 if np.ptp(fv, axis=0).max() > 1.0 else 1.0)
        along = fv @ self.jaxis
        self.finger_mid = (along.min() + along.max()) / 2  # [m] along the joint axis
        self.finger_width_mm = (along.max() - along.min()) * 1000
        # STL axis -> joint axis
        c = np.cross(self.axis, self.jaxis)
        if np.linalg.norm(c) < 1e-9:
            self.R_align = np.eye(3) if self.axis @ self.jaxis > 0 else rot_axis_angle(np.eye(3)[o[0]], math.pi)
        else:
            self.R_align = rot_axis_angle(c, math.atan2(np.linalg.norm(c), self.axis @ self.jaxis))

    def centre_world(self, obj):
        w = self.hand.world(obj[:2])
        return w + self.jaxis * (self.finger_mid - w @ self.jaxis)

    def pose(self, obj):
        """(position, quaternion) of the mesh marker for planner object [x, y, phi]."""
        R = rot_axis_angle(self.hand.zp, math.radians(obj[2])) @ self.R_align  # phi turns about planner +z
        t = self.centre_world(obj) - R @ (self.centre * self.scale)
        return t, quat(R)


def lever_arms(th, contacts, params):
    """Per joint [mm/rad]: how far the contact point moves along its normal (into the object) per radian of the
    joint. Its sign is the joint's closing direction under the contact load; 0 for joints that carry no load."""
    d, l1 = float(params.get("d", 120.0)), float(params.get("l1", 112.0))
    out = np.zeros(4)
    for side in (0, 1):
        sg = 1.0 if side == 0 else -1.0
        t1 = math.radians(th[2 * side])
        a1 = np.array([-d / 2 if side == 0 else d / 2, 0.0])
        a2 = a1 + l1 * np.array([sg * math.sin(t1), math.cos(t1)])
        px, py, nx, ny, link = contacts[side]
        p, n = np.array([px, py]), np.array([nx, ny])
        for j, a in enumerate((a1, a2)):
            if j == 1 and int(link) != 2:
                continue
            v = p - a
            out[2 * side + j] = n @ (sg * np.array([v[1], -v[0]]))
    return out


def squeeze_dir(th, contacts, params):
    """Joint change [deg] per mm that moves each finger's contact point 1 mm along its contact normal (into the
    object), with the least joint motion. contacts: [[x, y, nx, ny, link], ...] for left, right (planner frame)."""
    d, l1 = float(params.get("d", 120.0)), float(params.get("l1", 112.0))
    out = np.zeros(4)
    for side in (0, 1):
        sg = 1.0 if side == 0 else -1.0  # + flexes the left finger clockwise, the right one counter-clockwise
        t1 = math.radians(th[2 * side])
        a1 = np.array([-d / 2 if side == 0 else d / 2, 0.0])
        a2 = a1 + l1 * np.array([sg * math.sin(t1), math.cos(t1)])
        px, py, nx, ny, link = contacts[side]
        p, n = np.array([px, py]), np.array([nx, ny])

        def dp(a):  # d(contact point)/d(theta) [mm/rad] for a rotation about joint a
            v = p - a
            return sg * np.array([v[1], -v[0]])
        g = np.array([n @ dp(a1), n @ dp(a2) if int(link) == 2 else 0.0])
        gg = float(g @ g)
        if gg > 1e-9:
            out[2 * side: 2 * side + 2] = np.degrees(g / gg)
    return out


class Trajectory:
    """Frames of a saved path: th [deg] x4 per frame, t [s] at the page's total time, optional obj / plug."""

    def __init__(self, path, hand, mirror=False):
        self.path = Path(path)
        self.mirror = mirror
        doc = json.loads(self.path.read_text(encoding="utf-8"))
        frames = doc["frames"]
        if not frames or "th" not in frames[0]:
            raise SystemExit(f"{path}: 경로 프레임이 없음 (demo_workspace.html의 '경로 저장 (JSON)' 파일인지 확인)")
        self.doc, self.n = doc, len(frames)
        self.th = np.array([f["th"][:4] for f in frames], float)
        t = np.array([f.get("t", math.nan) for f in frames], float)
        if np.isnan(t).any() or (np.diff(t) <= 0).any():  # older files (workspaceV3 / finger_roll format): no time
            t = np.linspace(0.0, float(doc.get("T", 5.0)), self.n)
        self.t = t
        self.obj = [f.get("obj") for f in frames]
        self.plug = [f.get("plug") for f in frames]
        self.phase = [f.get("phase", 0) for f in frames]
        self.params = doc.get("params", {})
        self.R = float(self.params.get("R", 15.0))
        contacts = [f.get("c") for f in frames]
        if mirror:
            # the page's right finger's motion is done by the left finger and vice versa: the hand (and the planner's
            # base) is mirror-symmetric about x = 0 and + always flexes towards the other finger, so the mirrored path
            # (left/right joints swapped, object x and rotation negated) is the same path seen in a mirror
            self.th = self.th[:, [2, 3, 0, 1]]
            self.obj = [None if o is None else [-o[0], o[1], -o[2]] for o in self.obj]
            self.plug = [None if q is None else [[-x, y] for x, y in q] for q in self.plug]
            contacts = [None if c is None else [[-c[1][0], c[1][1], -c[1][2], c[1][3], c[1][4]],
                                                [-c[0][0], c[0][1], -c[0][2], c[0][3], c[0][4]]] for c in contacts]
        # extra squeeze: joint change per mm into the object, per frame (needs the contacts the page saves)
        self.sq = (np.array([squeeze_dir(self.th[k], contacts[k], self.params) for k in range(self.n)])
                   if all(contacts) else None)
        # backlash: the contact load keeps each loaded joint at the open end of its play, so the finger stands
        # open by the play; the command gets +play in the closing direction (smoothly 0 for joints with < 5 mm arm)
        self.close_dir = (np.tanh(np.array([lever_arms(self.th[k], contacts[k], self.params)
                                            for k in range(self.n)]) / 5.0) if all(contacts) else None)
        outside = [k for k in range(self.n) if not hand.inside(self.th[k])]
        self.first_out = outside[0] if outside else None
        self.last = (outside[0] - 1) if outside else self.n - 1
        self.out_joints = ([NAMES[j] for j in range(4) if not (hand.lim[j][0] - 0.05 <= self.th[self.first_out][j]
                                                                 <= hand.lim[j][1] + 0.05)]
                           if outside else [])
        if self.last >= 1:  # peak joint speed at the page's timing, over the playable part
            d = np.abs(np.diff(self.th[: self.last + 1], axis=0)).max(axis=1) / np.diff(self.t[: self.last + 1])
            self.vpeak = float(d.max())
        else:
            self.vpeak = 0.0
        self.t_end = float(self.t[max(self.last, 0)])
        # largest joint change per path-second on each segment [deg/s at the page's timing]: the playback speed
        # profile slows down where the joints move fast and speeds up where they hardly move
        if self.last >= 1:
            self.g = np.abs(np.diff(self.th[: self.last + 1], axis=0)).max(axis=1) / np.diff(self.t[: self.last + 1])
        else:
            self.g = np.zeros(0)

    def _seg(self, s):
        s = min(max(s, 0.0), self.t_end)
        if self.last <= 0:
            return 0, 0.0
        k = int(np.searchsorted(self.t, s, side="right")) - 1
        k = min(max(k, 0), self.last - 1)
        return k, (s - self.t[k]) / (self.t[k + 1] - self.t[k])

    def pose(self, s, squeeze=0.0, backlash=None):
        k, a = self._seg(s)
        lerp = (lambda x: x[k]) if self.last <= 0 else (lambda x: x[k] * (1 - a) + x[k + 1] * a)
        q = lerp(self.th)
        if squeeze and self.sq is not None:
            q = q + squeeze * lerp(self.sq)
        if backlash is not None and self.close_dir is not None and np.any(backlash):
            q = q + np.asarray(backlash, float) * lerp(self.close_dir)
        return q

    def backlash_mm(self, s, backlash):
        """How much further the two contacts press into the object [mm per finger] with this play compensation."""
        if self.close_dir is None:
            return 0.0, 0.0
        k, _ = self._seg(s)
        q = np.radians(np.asarray(backlash, float) * self.close_dir[k])
        contacts = self.doc["frames"][k].get("c")
        if not contacts:
            return 0.0, 0.0
        if self.mirror:
            c = contacts
            contacts = [[-c[1][0], c[1][1], -c[1][2], c[1][3], c[1][4]], [-c[0][0], c[0][1], -c[0][2], c[0][3], c[0][4]]]
        g = lever_arms(self.th[k], contacts, self.params)
        return float(g[0] * q[0] + g[1] * q[1]), float(g[2] * q[2] + g[3] * q[3])

    def frame(self, s):
        k, a = self._seg(s)
        return k + (1 if a >= 0.5 and self.last > 0 else 0)

    def obj_at(self, s):
        k, a = self._seg(s)
        o0 = self.obj[k]
        if o0 is None:
            return None
        o1 = self.obj[min(k + 1, self.n - 1)] or o0
        return [o0[j] * (1 - a) + o1[j] * a for j in range(3)]

    def describe(self):
        d = self.doc
        what = d.get("mode", "?") + (f" · {d['method']}" if d.get("method") else "") + \
            ("" if d.get("mode") == "usb" else f" · R {self.R:g} mm")
        stop = d.get("stop") or {}
        why = stop.get("why") if isinstance(stop, dict) else None
        what += " · 좌우 반전 (페이지 오른손 동작 → 왼쪽 손가락)" if self.mirror else ""
        sm = d.get("smooth")
        what += f" · 매끄럽게 (σ {sm['sigma']:g}, 관절 최대 {sm['max_joint_change_deg']:.1f}° 바뀜)" if sm else ""
        ps = float(self.params.get("smoothSigma") or 0)
        what += f" · 페이지에서 매끄럽게 (σ {ps:g})" if ps > 0 else ""
        return f"{self.path.name}  ({what}, {self.n} 프레임, 페이지 시간 {self.t[-1]:.1f} s" + \
            (f", 플래너 멈춤: {why}" if why else "") + ")"


class Player:
    """Command generator (no ROS, no GUI): step(dt, present) moves self.cmd [deg, planner order]."""

    def __init__(self, traj, hand, total_time, vmove=15.0, open_deg=15.0, max_err=8.0, vmax=20.0, amax=60.0):
        self.traj, self.hand = traj, hand
        self.vmove, self.open_deg, self.max_err = vmove, open_deg, max_err
        self.vmax, self.amax = vmax, amax  # joint speed [deg/s] and acceleration [deg/s^2] limits along the path
        self.uniform = True  # True: like the page (every frame the same time, total time stretched as a whole)
        self.speed = 1.0  # playback speed factor (window: 재생 속도 %), live
        # joint sync: each motor follows its command with its own delay (the loaded distal ones are slower); the
        # faster joints get their path pose that much later, so the real hand stays on the planned path (a fast
        # th1 does not open the grip before a slow th2 has curled). Delays [s] in planner order, learned live.
        self.sync = True
        self.tau = np.array([0.15, 0.45, 0.15, 0.15])
        self.clock = 0.0
        from collections import deque
        self.s_hist = deque(maxlen=200)
        self.cp_hist = deque(maxlen=90)
        self.tau_t = 0.0
        self.wait_err = max_err / 2  # a joint further behind than this: the path waits for it
        self.wait_t = 0.0
        self.v = 0.0  # present playback speed [path-seconds per second]
        self.cmd = None
        self.mode = "idle"  # idle | goto | path
        self.on_path = False
        self.s = self.s_target = 0.0
        self.goal, self.goal_done = None, None
        self.err_t = 0.0
        self.err = math.nan
        self.msg = ""
        self.squeeze = 0.0  # extra press into the object [mm per finger] on top of the page's delta
        self.backlash = np.zeros(4)  # joint play [deg] per planner joint, compensated in the closing direction
        self.set_total(total_time)

    def path_pose(self, s):
        return self.hand.clamp(self.traj.pose(s, self.squeeze, self.backlash))

    def _s_at(self, t):
        h = self.s_hist
        if not h:
            return self.s
        if t <= h[0][0]:
            return h[0][1]
        for (t0, s0), (t1, s1) in zip(reversed(list(h)[:-1]), reversed(list(h)[1:])):
            if t0 <= t <= t1:
                return s0 + (s1 - s0) * ((t - t0) / (t1 - t0) if t1 > t0 else 1.0)
        return h[-1][1]

    def sync_pose(self):
        """Path pose with the faster joints delayed to the slowest joint's delay (sync off: the pose at s)."""
        self.s_hist.append((self.clock, self.s))
        if not self.sync:
            return self.path_pose(self.s)
        lag = self.tau.max() - self.tau
        q = np.empty(4)
        for j in range(4):
            q[j] = self.path_pose(self._s_at(self.clock - lag[j]))[j]
        return q

    def _learn_delays(self, present):
        """Every 0.5 s: each moving joint's delay = the time shift that best lines its present angle up with its
        command over the last 3 s (constant offsets such as droop under load do not count)."""
        if self.cmd is None or np.isnan(present).any():
            return
        self.cp_hist.append((self.clock, self.cmd.copy(), np.array(present, float)))
        if self.clock - self.tau_t < 0.5 or len(self.cp_hist) < 45:
            return
        self.tau_t = self.clock
        t = np.array([h[0] for h in self.cp_hist])
        C = np.array([h[1] for h in self.cp_hist])
        Pr = np.array([h[2] for h in self.cp_hist])
        dt = float(np.median(np.diff(t)))
        if not 0.005 < dt < 0.1:
            return
        n = len(t)
        for j in range(4):
            if np.ptp(C[:, j]) < 1.5:
                continue
            best = None
            for k in range(0, min(28, n - 20)):
                e = float(np.std(Pr[k:, j] - C[: n - k, j]))
                if best is None or e < best[0]:
                    best = (e, k)
            self.tau[j] = min(max(0.7 * self.tau[j] + 0.3 * best[1] * dt, 0.0), 0.8)

    def set_total(self, total):
        """total: the playback time if the whole path ran at one speed (the page's timing stretched); on top of that
        each segment is slowed to vmax and the speed changes at most amax (smooth start, stop and speed changes)."""
        self.total = max(total, 0.05)
        self.rate = (self.traj.t_end / self.total if self.traj.t_end > 0 else 0.0) * max(self.speed, 0.01)
        g, t = self.traj.g, self.traj.t
        n = len(g)
        if n == 0:
            self.cap, self.acc, self.node = np.zeros(0), np.zeros(0), np.zeros(1)
            self.real_time = 0.0
            return
        gg = np.maximum(g, 1e-3)
        if self.uniform:  # the page's timing: one speed for all frames (only the start and the stop are ramped)
            self.cap = np.full(n, self.rate)
            self.acc = np.full(n, self.rate / 0.3)  # full speed after 0.3 s
        else:
            self.cap = np.minimum(self.rate, self.vmax / gg) if self.vmax > 0 else np.full(n, self.rate)
            self.acc = self.amax / gg if self.amax > 0 else np.full(n, 1e9)  # path-seconds per second^2
        node = np.empty(n + 1)
        node[0], node[n] = self.cap[0], self.cap[-1]
        node[1:n] = np.minimum(self.cap[:-1], self.cap[1:])
        ds = np.diff(t[: n + 1])
        if self.amax > 0 and n > 1 and not self.uniform:  # corners: joint accel = speed^2 * curvature <= amax
            vel = np.diff(self.traj.th[: n + 1], axis=0) / ds[:, None]
            h = np.abs(np.diff(vel, axis=0)).max(axis=1) / ((ds[:-1] + ds[1:]) / 2)
            node[1:n] = np.minimum(node[1:n], np.sqrt(self.amax / np.maximum(h, 1e-6)))
        for k in range(n - 1, -1, -1):  # backward: slow down in time before a fast segment
            node[k] = min(node[k], math.sqrt(node[k + 1] ** 2 + 2 * self.acc[k] * ds[k]))
        for k in range(n):  # forward: the same when playing backwards
            node[k + 1] = min(node[k + 1], math.sqrt(node[k] ** 2 + 2 * self.acc[k] * ds[k]))
        self.node = node
        # real time from frame 0 (at rest) to the end (stopping there)
        s, v, tt, dt = 0.0, 0.0, 0.0, 1.0 / 240
        while s < self.traj.t_end - 1e-9 and tt < 3600:
            v = self._speed(s, v, self.traj.t_end, dt)
            s = min(s + v * dt, self.traj.t_end)
            tt += dt
        self.real_time = tt

    def _limit(self, s):
        """(max playback speed, acceleration) at path time s."""
        k, _ = self.traj._seg(s)
        if len(self.cap) == 0:
            return 0.0, 1.0
        t0, t1 = self.traj.t[k], self.traj.t[k + 1]
        a = self.acc[k]
        c = min(self.cap[k], math.sqrt(self.node[k + 1] ** 2 + 2 * a * max(t1 - s, 0.0)),
                math.sqrt(self.node[k] ** 2 + 2 * a * max(s - t0, 0.0)))
        return c, a

    def _speed(self, s, v, target, dt):
        c, a = self._limit(s)
        brake = math.sqrt(2 * a * abs(target - s))  # stop at the target without overshoot
        return min(c, v + a * dt, max(brake, a * dt))

    def _lagging(self, present):
        if self.cmd is None or self.wait_err <= 0 or np.isnan(present).all():
            return False
        return float(np.nanmax(np.abs(present - self.cmd))) > self.wait_err

    def peak_speed(self):
        if len(self.cap) == 0:
            return 0.0
        return float((self.cap * self.traj.g).max())

    def uniform_total(self):
        """Total time for the page's timing with the fastest joint at vmax."""
        return max(self.traj.t_end, self.traj.vpeak * self.traj.t_end / self.vmax if self.vmax > 0 else 0.0)

    def _start_from(self, present):
        if self.mode == "idle" and not self.on_path or self.cmd is None:
            if np.isnan(present).all():
                return False
            self.cmd = np.where(np.isnan(present), self.cmd if self.cmd is not None else 0.0, present)
        return True

    def goto(self, target, present, on_done=None, leave_path=True):
        if not self._start_from(present):
            self.msg = "모터 위치를 아직 받지 못함 (/hand/joint_states)"
            return False
        self.cmd = np.where(np.isnan(self.cmd), target, self.cmd)
        self.goal, self.goal_done, self.mode = np.array(target, float), on_done, "goto"
        if leave_path:
            self.on_path = False
        return True

    def opened(self, deg):
        q = np.array(deg, float)
        for j in TH1:
            q[j] -= self.open_deg
        return self.hand.clamp(q)

    def grasp(self, s, present):
        def done():
            self.on_path, self.s, self.s_target = True, s, s
            self.s_hist.clear()
            self.cp_hist.clear()
            self.msg = f"경로 위 (프레임 {self.traj.frame(s)}): 재생 또는 프레임 슬라이더로 움직입니다"
        return self.goto(self.path_pose(s), present, done)

    def follow(self, s_target):
        if not self.on_path:
            self.msg = "먼저 '2 쥐기'로 경로 위 자세로 가세요"
            return False
        s_target = min(max(s_target, 0.0), self.traj.t_end)
        if self.mode == "path" and (s_target - self.s) * (self.s_target - self.s) < 0:
            self.v = 0.0  # direction reversed (frame slider): start again from rest
        self.s_target = s_target
        self.mode = "path" if abs(self.s_target - self.s) > 1e-9 else "idle"
        return True

    def pause(self):
        if self.mode == "path":
            self.s_target = self.s
        self.mode = "idle"
        self.v = 0.0
        self.wait_t = 0.0

    def hold(self, present):
        self.mode, self.on_path = "idle", False
        if not np.isnan(present).all():
            self.cmd = np.where(np.isnan(present), self.cmd if self.cmd is not None else 0.0, present)

    def step(self, dt, present):
        self.clock += dt
        if self.mode in ("path", "idle") and self.on_path:
            self._learn_delays(present)
        if self.mode == "goto":
            d = self.goal - self.cmd
            m, lim = float(np.abs(d).max()), self.vmove * dt
            if m <= lim:
                self.cmd, self.mode = self.goal.copy(), "idle"
                if self.goal_done:
                    self.goal_done()
            else:
                self.cmd = self.cmd + d * (lim / m)
        elif self.mode == "path" and self._lagging(present):
            # a joint is behind the command (slow motor, or pushing on the object): hold the command until it
            # catches up instead of running away from it; stop if it does not come within 2 s
            self.v = 0.0
            self.wait_t += dt
            j = int(np.nanargmax(np.abs(present - self.cmd)))
            self.msg = f"{NAMES[j]}(ID{self.hand.ids[j]})가 명령보다 {abs(present[j] - self.cmd[j]):.1f}° 뒤처짐: 따라올 때까지 기다림"
            self.cmd = self.sync_pose()  # s waits; the delayed joints still come up to it
            if self.wait_t > 2.0:
                self.pause()
                self.msg = (f"{NAMES[j]}(ID{self.hand.ids[j]})가 2초 동안 따라오지 못함 ({present[j]:+.1f}°, 명령 "
                            f"{self.cmd[j]:+.1f}°): 멈춤 → 물체·손가락에 걸렸는지 확인, ▶로 이어서")
        elif self.mode == "path":
            if self.wait_t > 0:
                self.wait_t = 0.0
                self.msg = "재생"
            n_sub = max(1, int(math.ceil(dt * 240)))  # small steps so one step never jumps over a slower segment
            for _ in range(n_sub):
                h = dt / n_sub
                diff = self.s_target - self.s
                self.v = self._speed(self.s, self.v, self.s_target, h)
                ds = self.v * h
                if abs(diff) <= ds:
                    self.s, self.mode, self.v = self.s_target, "idle", 0.0
                    if self.s >= self.traj.t_end - 1e-9:
                        self.msg = f"경로 끝 (프레임 {self.traj.last})"
                    break
                self.s += math.copysign(ds, diff)
            self.cmd = self.sync_pose()
        elif self.mode == "idle" and self.on_path and self.cmd is not None:
            want = self.sync_pose()  # holding on the path: delayed joints arrive; squeeze changes at the move speed
            d = want - self.cmd
            m, lim = float(np.abs(d).max()), self.vmove * dt
            if m > 1e-9:
                self.cmd = want if m <= lim else self.cmd + d * (lim / m)
        # safety: the hand does not follow the command (blocked, squeezed too hard, or moved by someone else)
        if self.cmd is not None and not np.isnan(present).all():
            self.err = float(np.nanmax(np.abs(present - self.cmd)))
            if self.err > self.max_err > 0:
                self.err_t += dt
                if self.mode == "goto" and self.err_t > 0.3:
                    self.pause()
                    self.msg = f"명령과 실제 각도 차이 {self.err:.1f}° > {self.max_err:g}°: 멈춤 (간섭·과한 쥠 확인)"
                elif self.mode == "idle" and self.on_path and self.err_t > 0.3:
                    self.on_path = False
                    self.msg = f"자세가 명령과 {self.err:.1f}° 다름 (다른 곳에서 움직임?): '2 쥐기'부터 다시"
            else:
                self.err_t = 0.0
        return self.cmd


# ---------------------------------------------------------------- ROS + window
def ros_io(hand, preview):
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Int32MultiArray
    from visualization_msgs.msg import Marker, MarkerArray

    class Io(Node):
        def __init__(self):
            super().__init__("hand_traj_player")
            self.present = {}  # motor id -> deg
            self.preview = preview
            self.goal_pub = None if preview else self.create_publisher(Int32MultiArray, "/hand/goal_ticks", 10)
            self.js_pub = self.create_publisher(JointState, "/hand/joint_states", 10) if preview else None
            if not preview:
                self.create_subscription(JointState, "/hand/joint_states", self.on_joints, 10)
            self.marker_pub = self.create_publisher(MarkerArray, "/hand/markers", 10)
            self.Marker, self.MarkerArray = Marker, MarkerArray

        def on_joints(self, msg):
            for name, pos in zip(msg.name, msg.position):
                if name.startswith("id"):
                    self.present[int(name[2:])] = math.degrees(pos)

        def present_vec(self):
            return np.array([self.present.get(i, math.nan) for i in hand.ids], float)

        def send(self, cmd):
            if self.preview:
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = [f"id{i}" for i in sorted(hand.ids)]
                deg = dict(zip(hand.ids, cmd))
                msg.position = [math.radians(deg[i]) for i in sorted(hand.ids)]
                self.js_pub.publish(msg)
                self.present = dict(deg)
                return
            msg = Int32MultiArray()
            msg.data = [int(v) for i, t in hand.ticks(cmd).items() for v in (i, t)]
            self.goal_pub.publish(msg)

        def markers(self, traj, s, obj_len_mm, delete=False, mesh=None):
            arr = self.MarkerArray()
            z = hand.mid[2] if mesh is None else hand.mid[2] + mesh.jaxis[2] * (mesh.finger_mid - hand.mid @ mesh.jaxis)

            def mk(mid, kind, rgba):
                m = self.Marker()
                m.header.frame_id = "world"
                m.header.stamp = self.get_clock().now().to_msg()
                m.ns, m.id, m.type = "traj_plan", mid, kind
                m.action = self.Marker.DELETE if delete else self.Marker.ADD
                m.pose.orientation.w = 1.0
                m.color.r, m.color.g, m.color.b, m.color.a = rgba
                return m

            if delete:
                arr.markers = [mk(k, self.Marker.SPHERE, (0.0, 0.0, 0.0, 0.0)) for k in range(3)]
                self.marker_pub.publish(arr)
                return
            o = traj.obj_at(s)
            if o is not None:  # round cylinder of the path's radius (axis along the joint axes = world z)
                if mesh is not None:
                    obj_len_mm = mesh.length_mm
                c = hand.world(o[:2])
                cyl = mk(0, self.Marker.CYLINDER, (0.2, 0.75, 0.35, 0.5))
                cyl.pose.position.x, cyl.pose.position.y, cyl.pose.position.z = float(c[0]), float(c[1]), float(z)
                cyl.scale.x = cyl.scale.y = 2 * traj.R / 1000.0
                cyl.scale.z = obj_len_mm / 1000.0
                phi = math.radians(o[2])  # rotation mark on the rim, like the page's dot
                r = hand.world([o[0] + 0.7 * traj.R * math.cos(phi), o[1] + 0.7 * traj.R * math.sin(phi)])
                dot = mk(1, self.Marker.SPHERE, (0.1, 0.45, 0.2, 0.95))
                dot.pose.position.x, dot.pose.position.y = float(r[0]), float(r[1])
                dot.pose.position.z = float(z + obj_len_mm / 2000.0)
                dot.scale.x = dot.scale.y = dot.scale.z = 0.004
                arr.markers += [cyl, dot]
            k = traj.frame(s)
            plug = traj.plug[k] if 0 <= k < traj.n else None
            if plug:
                from geometry_msgs.msg import Point
                line = mk(2, self.Marker.LINE_STRIP, (0.85, 0.45, 0.1, 0.95))
                line.scale.x = 0.0015
                for p in list(plug) + [plug[0]]:
                    w = hand.world(p)
                    line.points.append(Point(x=float(w[0]), y=float(w[1]), z=float(z)))
                arr.markers.append(line)
            if arr.markers:
                self.marker_pub.publish(arr)

    rclpy.init()
    return rclpy, Io()


def object_checks(traj, mesh):
    """[(text, is_warning)]: does the saved path assume the object and finger surface that are really there?"""
    p, out = traj.params, []
    if traj.doc.get("mode") == "usb":
        return out
    skin, delta = float(p.get("skin", 0) or 0), float(p.get("delta", 0) or 0)
    out.append((f"경로 가정: 원통 R {traj.R:g} mm, 손가락 형상 '{p.get('geom', '?')}', 실리콘 {skin:g} mm, "
                f"눌림 δ {delta:.2f} mm/쪽 (실제 손가락에 실리콘이 없으면 페이지에서 끄고 다시 저장)", False))
    if mesh is None:
        return out
    dR = mesh.radius_mm - traj.R
    out.append((f"물체 STL {mesh.path.name}: Ø{2 * mesh.radius_mm:.1f} × {mesh.length_mm:.1f} mm"
                + (f" = 경로 R {traj.R:g} mm" if abs(dR) <= 0.25 else
                   f" ≠ 경로 지름 {2 * traj.R:g} mm (실제 물체가 이 STL이면 지름 칸에 {2 * mesh.radius_mm:g} → '경로 다시 계산')"),
                abs(dR) > 0.25))
    long_ = mesh.length_mm >= mesh.finger_width_mm
    geom = p.get("geom")
    want = "긴 원통 (full)" if long_ else "짧은 원통 (short)"
    ok = geom == "full" if long_ else geom == "short"  # "filled" is a design proposal, not the real finger
    out.append((f"물체 길이 {mesh.length_mm:.0f} mm {'≥' if long_ else '<'} 손가락 폭 {mesh.finger_width_mm:.0f} mm → "
                f"페이지 손가락 형상 '{want}'" + (" ✓" if ok else f" (지금 경로는 '{geom}')"), not ok))
    return out


def find_node():
    """Node.js 14+ (the page's planner uses modern JS; /usr/bin/node may be too old): nvm's newest, then PATH."""
    import shutil
    import subprocess
    cands = sorted(glob.glob(os.path.expanduser("~/.nvm/versions/node/v*/bin/node")),
                   key=lambda f: [int(x) for x in Path(f).parent.parent.name[1:].split(".")], reverse=True)
    cands += [c for c in (shutil.which("node"), shutil.which("nodejs")) if c]
    for c in cands:
        try:
            v = subprocess.run([c, "--version"], capture_output=True, text=True, timeout=5).stdout.strip()
            if int(v.lstrip("v").split(".")[0]) >= 14:
                return c
        except (OSError, ValueError, subprocess.SubprocessError):
            pass
    raise RuntimeError("Node.js 14 이상이 없음 (nvm install 20)")


def regen_path(src, R, report=None):
    """Re-plan the saved path src for cylinder radius R [mm] with demo_workspace.html's planner (traj_regen.js).
    Cached in contact_sensing/traj_gen/ (reused while newer than src and the page). Returns the new file's path."""
    import subprocess
    src = Path(src).resolve()
    out_dir = HERE / "traj_gen"
    out_dir.mkdir(exist_ok=True)
    out = out_dir / f"{src.stem}__D{2 * R:g}.json"
    page = PAGE
    if out.exists() and out.stat().st_mtime > max(src.stat().st_mtime, page.stat().st_mtime):
        return out
    proc = subprocess.Popen([find_node(), str(HERE / "traj_regen.js"), str(src), f"{R:g}", str(out)],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            env={**os.environ, "HAND_PLANNER_PAGE": str(PAGE)})
    for line in proc.stdout:
        if report:
            report(line.strip())
    err = proc.stderr.read().strip()
    if proc.wait() != 0:
        raise RuntimeError(err or "traj_regen.js 실패")
    return out


def smooth_path(src, sigma=3.0):
    """The path with the planner's stair steps smoothed out and re-fitted to the object (traj_smooth.js, page
    geometry). Cached in contact_sensing/traj_gen/. Returns the new file's path."""
    import subprocess
    src = Path(src).resolve()
    out_dir = HERE / "traj_gen"
    out_dir.mkdir(exist_ok=True)
    out = out_dir / f"{src.stem}__smooth{sigma:g}.json"
    deps = [src, HERE / "traj_smooth.js", PAGE]
    if out.exists() and out.stat().st_mtime > max(d.stat().st_mtime for d in deps):
        return out
    r = subprocess.run([find_node(), str(HERE / "traj_smooth.js"), str(src), str(out), f"{sigma:g}"],
                       capture_output=True, text=True, timeout=120, env={**os.environ, "HAND_PLANNER_PAGE": str(PAGE)})
    if r.returncode != 0:
        raise RuntimeError(r.stderr.strip() or "traj_smooth.js 실패")
    print(r.stdout.strip())
    return out


def newest_download():
    places = [os.path.expanduser("~/Downloads"), str(HERE.parent), str(HERE)]
    files = sorted((f for d in places for f in glob.glob(os.path.join(d, "traj_*.json"))), key=os.path.getmtime)
    if not files:
        raise SystemExit("경로 파일을 지정하세요 (traj_*.json 없음: ~/Downloads, in_hand_project, contact_sensing): "
                         "demo_workspace.html에서 '경로 저장 (JSON)'")
    return files[-1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("path", nargs="?", help="demo_workspace.html '경로 저장 (JSON)' file (default: newest ~/Downloads/traj_*.json)")
    ap.add_argument("--preview", action="store_true", help="no motors: publish /hand/joint_states (launch joints:=none)")
    ap.add_argument("--time", type=float, help="playback time if the path ran at one speed [s] (default: the page's); parts faster than "
                                                    "--vmax are slowed further")
    ap.add_argument("--vmax", type=float, default=20.0, help="max joint speed along the path [deg/s] (default 20)")
    ap.add_argument("--amax", type=float, default=60.0,
                    help="max joint acceleration along the path [deg/s^2] (default 60; smooth start, stop, speed changes)")
    ap.add_argument("--timing", choices=["html", "smooth"], default="html",
                    help="html (default): every frame the same time like the page, the whole path stretched so the "
                         "fastest joint is at --vmax (or --time); smooth: each part slowed only where needed "
                         "(--vmax, --amax), so the speed ratio differs from the page")
    ap.add_argument("--no-sync", action="store_true",
                    help="do not delay the faster joints to the slowest one (window: 관절 지연 맞춤)")
    ap.add_argument("--no-smooth", action="store_true",
                    help="play the page's frames as they are (default: the planner's stair steps are smoothed and the "
                         "frames re-fitted to the object, window: 경로 매끄럽게)")
    ap.add_argument("--smooth-sigma", type=float, default=3.0, help="smoothing width [frames] (default 3)")
    ap.add_argument("--D", type=float, help="cylinder diameter [mm]: re-plans the path with the page's planner if it "
                                            "differs from the file's 2R (window: 원통 지름)")
    ap.add_argument("--vmove", type=float, default=15.0, help="joint speed for the open / grasp / release moves [deg/s]")
    ap.add_argument("--open", type=float, default=15.0, help="how far both th1 open for start / release [deg]")
    ap.add_argument("--max-err", type=float, default=8.0,
                    help="a joint behind the command by more than half of this [deg] makes the path wait for it "
                         "(stops after 2 s); a pose move stops above this (0 = off)")
    ap.add_argument("--mover", choices=["can0", "can1"], default="can0",
                    help="which real finger does the page's RIGHT finger's motion (the one that rolls the object over "
                         "its tip): can0 (default, the left finger, IDs 2/1: the path is mirrored) or can1 (as the page)")
    ap.add_argument("--backlash", type=float, nargs=2, default=[0.0, 0.0], metavar=("TH1", "TH2"),
                    help="joint play [deg] of th1 and th2 (both fingers): each loaded joint is commanded this much "
                         "further in its closing direction, so the fingertips close by the play (window: 백래쉬 보정)")
    ap.add_argument("--squeeze", type=float, default=0.0,
                    help="extra press into the object per finger [mm] on top of the page's delta (window: 조임)")
    ap.add_argument("--obj-len", type=float, default=50.0, help="cylinder length drawn in RViz [mm] (without --obj-stl)")
    ap.add_argument("--obj-stl", help="the real object's STL (e.g. ../D30_cylinder.stl): its length for RViz, checked "
                                      "against the path's diameter and the finger width")
    args = ap.parse_args()

    hand = Hand()
    mover_side = next(side for side, s in json.loads((HAND / "hand.json").read_text(encoding="utf-8"))["sensors"].items()
                      if s.get("can") == args.mover)
    src_path = Path(args.path or newest_download())
    raw = {"path": src_path, "smooth": not args.no_smooth}  # the page's (or re-planned) file before smoothing

    def load(path):
        raw["path"] = Path(path)
        page_sigma = float((json.loads(Path(path).read_text(encoding="utf-8")).get("params") or {}).get("smoothSigma") or 0)
        if page_sigma > 0:  # the page already smoothed the joints (and re-solved contact and no-slip): use as is
            print(f"페이지에서 이미 매끄럽게 한 경로 (σ {page_sigma:g}): 그대로 사용")
        elif raw["smooth"]:
            try:
                path = smooth_path(path, args.smooth_sigma)
            except (RuntimeError, OSError) as err:
                print(f"매끄럽게 하기 실패 (원래 프레임 사용): {err}")
        return Trajectory(path, hand, mirror=(mover_side == "left"))

    traj = load(src_path)
    if args.D and abs(args.D / 2 - traj.R) > 1e-6:
        print(f"지름 {args.D:g} mm로 경로 다시 계산 (약 1분)…")
        traj = load(regen_path(src_path, args.D / 2, print))
    print(traj.describe())
    print("관절 → 모터: " + ", ".join(f"{n} = ID{i}" for n, i in zip(NAMES, hand.ids)))
    print(f"페이지 오른손(굴리는 손가락)의 동작 → {args.mover} 손가락 ({'왼손' if mover_side == 'left' else '오른손'}, "
          f"ID{hand.ids[0 if mover_side == 'left' else 2]}/ID{hand.ids[1 if mover_side == 'left' else 3]})")
    mesh = ObjectMesh(args.obj_stl, hand) if args.obj_stl else None
    checks = object_checks(traj, mesh)
    for line, bad in checks:
        print(("⚠ " if bad else "  ") + line)
    if traj.last < 0:
        raise SystemExit(f"0번 프레임부터 모터 범위 밖 ({', '.join(traj.out_joints)}): "
                         + ", ".join(f"{n} {lo:.0f}~{hi:.0f}°" for n, (lo, hi) in zip(NAMES, hand.lim)))
    player = Player(traj, hand, traj.t_end, args.vmove, args.open, args.max_err, args.vmax, args.amax)
    player.uniform = args.timing == "html"
    player.sync = not args.no_sync
    total = max(args.time if args.time else (player.uniform_total() if player.uniform else traj.t_end), 0.05)
    player.set_total(total)
    player.squeeze = args.squeeze if traj.sq is not None else 0.0
    player.backlash = np.array([args.backlash[0], args.backlash[1]] * 2, float)

    import threading
    import tkinter as tk
    rclpy, io = ros_io(hand, args.preview)
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(io)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    if args.preview:
        player.cmd = np.zeros(4)  # preview starts with straight fingers

    root = tk.Tk()
    root.title("손 경로 재생 (goal tick)" + (" · 미리보기" if args.preview else ""))
    font = ("TkFixedFont", 10)
    title_lab = tk.Label(root, anchor="w")
    title_lab.grid(row=0, column=0, columnspan=6, sticky="w", padx=6, pady=(6, 0))
    warn_lab = tk.Label(root, anchor="w", justify="left")
    warn_lab.grid(row=1, column=0, columnspan=6, sticky="w", padx=6)
    check_lab = tk.Label(root, anchor="w", justify="left", wraplength=680)
    check_lab.grid(row=2, column=0, columnspan=6, sticky="w", padx=6)

    def show_traj_info():
        title_lab.configure(text=traj.describe())
        stop = traj.doc.get("stop") or {}
        warn = []
        if traj.first_out is not None:
            warn.append(f"프레임 {traj.first_out}부터 {', '.join(traj.out_joints)}이(가) 모터 범위 밖 → "
                        f"프레임 {traj.last}까지만 재생")
        warn_lab.configure(text="\n".join(warn) or "모든 프레임이 모터 범위 안", fg="#b5711a" if warn else "#2f7d4f")
        chk = object_checks(traj, mesh)
        check_lab.configure(text="\n".join(["범위: " + ", ".join(f"{n}(ID{i}) {lo:.0f}~{hi:.0f}°"
                                                              for n, i, (lo, hi) in zip(NAMES, hand.ids, hand.lim))]
                                           + [("⚠ " if bad else "") + line for line, bad in chk]),
                            fg="#b5711a" if any(bad for _, bad in chk) else "black")
    show_traj_info()

    for c, h in enumerate(["관절", "계획", "명령", "현재", "차이", "goal tick"]):
        tk.Label(root, text=h, fg="#61676d").grid(row=3, column=c, padx=6, sticky="w")
    cells = []
    for j in range(4):
        tk.Label(root, text=f"{NAMES[j]} (ID{hand.ids[j]})", anchor="w").grid(row=4 + j, column=0, padx=6, sticky="w")
        row = [tk.Label(root, text="-", width=9, anchor="e", font=font) for _ in range(5)]
        for c, lab in enumerate(row):
            lab.grid(row=4 + j, column=1 + c, padx=4, sticky="e")
        cells.append(row)

    ui = {"sel": 0.0, "dragging": False}
    frame_var = tk.IntVar(value=0)

    def on_scale(_v=None):
        if not ui["dragging"]:  # only the user's mouse moves the path target, not the playback updating the slider
            return
        ui["sel"] = float(traj.t[frame_var.get()])
        if player.on_path:
            player.follow(ui["sel"])

    def drag(on):
        def handler(_e):
            ui["dragging"] = True
            root.after(1, on_scale)
            if not on:
                root.after(2, lambda: ui.update(dragging=False))
        return handler

    scale = tk.Scale(root, from_=0, to=max(traj.last, 0), orient="horizontal", length=520, resolution=1,
                     variable=frame_var, command=on_scale, label="프레임")
    scale.bind("<ButtonPress-1>", drag(True))
    scale.bind("<ButtonRelease-1>", drag(False))
    scale.grid(row=8, column=0, columnspan=6, padx=6, pady=4, sticky="we")

    bar = tk.Frame(root)
    bar.grid(row=9, column=0, columnspan=6, pady=4)
    play_btn = tk.Button(bar, text="▶ 재생", width=10)

    def present():
        return io.present_vec()

    def b_open_start():
        player.goto(player.opened(traj.pose(ui["sel"])), present())
        player.msg = "벌린 시작 자세로 이동: 도착하면 물체를 넣고 '2 쥐기'"

    def b_grasp():
        if player.grasp(ui["sel"], present()):
            player.msg = f"프레임 {traj.frame(ui['sel'])} 자세로 이동 (쥐기)"

    def b_play():
        if player.mode == "path":
            player.pause()
            player.msg = "일시정지"
        elif player.follow(traj.t_end):
            player.msg = "재생"

    def b_home():
        if player.follow(0.0):
            player.msg = "처음 프레임으로"

    def b_release():
        base = player.cmd if player.cmd is not None else present()
        if player.goto(player.opened(base), present()):
            player.msg = "놓기: θ₁ 벌림"

    def b_hold():
        player.hold(present())
        if player.cmd is not None:
            io.send(player.cmd)
        player.msg = "현재 위치에 멈춤 (경로에서 벗어남)"

    play_btn.configure(command=b_play)
    for text, cmd in (("1 벌린 시작 자세", b_open_start), ("2 쥐기", b_grasp), ("|◀ 처음으로", b_home)):
        tk.Button(bar, text=text, command=cmd).pack(side="left", padx=4)
    play_btn.pack(side="left", padx=4)
    for text, cmd in (("3 놓기 (θ₁ 벌림)", b_release), ("■ 멈춤", b_hold)):
        tk.Button(bar, text=text, command=cmd).pack(side="left", padx=4)

    opts = tk.Frame(root)
    opts.grid(row=10, column=0, columnspan=6, pady=2)
    total_var = tk.StringVar(value=f"{total:.1f}")
    open_var = tk.StringVar(value=f"{args.open:g}")
    vmove_var = tk.StringVar(value=f"{args.vmove:g}")
    speed_lab = tk.Label(opts, text="", fg="#61676d")

    vmax_var = tk.StringVar(value=f"{args.vmax:g}")
    html_var = tk.BooleanVar(value=player.uniform)

    def apply_opts(_e=None):
        try:
            player.vmax = max(1.0, float(vmax_var.get()))
            player.uniform = html_var.get()
            player.set_total(max(0.05, float(total_var.get())))
            player.open_deg = float(open_var.get())
            player.vmove = max(1.0, float(vmove_var.get()))
        except ValueError:
            player.msg = "숫자를 입력하세요"
        pk = player.peak_speed()
        ratio = player.total / player.speed / traj.t_end if traj.t_end > 0 else 1.0
        speed_lab.configure(
            text=(f"→ HTML의 {ratio:.1f}배 시간, " if player.uniform else "→ ") + f"실제 약 {player.real_time:.1f} s, 최고 {pk:.0f}°/s"
                 + (" (모터 프로파일 속도보다 빠름: 따라가지 못해 멈출 수 있음)" if pk > 40 else ""),
            fg="#b4382f" if pk > 40 else "#61676d")

    def on_timing():
        player.uniform = html_var.get()
        player.vmax = max(1.0, float(vmax_var.get() or 20))
        if player.uniform:  # same speed ratio as the page, the fastest joint at the max joint speed
            total_var.set(f"{player.uniform_total():.1f}")
        else:
            total_var.set(f"{traj.t_end:.1f}")
        apply_opts()

    for text, var in (("전체 시간 [s]", total_var), ("관절 최고 속도 [°/s]", vmax_var), ("벌림 [°]", open_var),
                      ("자세 이동 속도 [°/s]", vmove_var)):
        tk.Label(opts, text=text).pack(side="left", padx=(8, 2))
        e = tk.Entry(opts, textvariable=var, width=6, justify="right")
        e.pack(side="left")
        e.bind("<Return>", apply_opts)
        e.bind("<FocusOut>", apply_opts)
    speed_lab.pack(side="left", padx=10)
    spf = tk.Frame(root)
    spf.grid(row=16, column=0, columnspan=6, sticky="w", padx=6)
    speed_var = tk.IntVar(value=100)

    def on_speed(_v=None):
        player.speed = speed_var.get() / 100.0
        apply_opts()

    tk.Label(spf, text="재생 속도 [%] (재생 중에도 바로 반영)").pack(side="left")
    tk.Scale(spf, from_=10, to=300, resolution=5, orient="horizontal", length=320, variable=speed_var,
             command=on_speed).pack(side="left", padx=4)
    for pct in (25, 50, 100, 200):
        tk.Button(spf, text=f"{pct}%", command=lambda pct=pct: (speed_var.set(pct), on_speed())).pack(side="left", padx=1)
    tf = tk.Frame(root)
    tf.grid(row=14, column=0, columnspan=6, pady=(0, 4), sticky="w", padx=6)
    tk.Checkbutton(tf, text="HTML과 같은 속도 비율 (모든 프레임 같은 시간; 끄면 빠른 구간만 늦춤)", variable=html_var,
                   command=on_timing).pack(side="left")
    tk.Button(tf, text="HTML 시간 그대로", command=lambda: (html_var.set(True), total_var.set(f"{traj.t_end:g}"),
                                                       apply_opts())).pack(side="left", padx=6)
    smooth_var = tk.BooleanVar(value=raw["smooth"])

    def on_smooth():
        if player.mode in ("path", "goto"):
            smooth_var.set(raw["smooth"])
            player.msg = "움직이는 중에는 바꿀 수 없음: 멈춘 뒤 다시"
            return
        raw["smooth"] = smooth_var.get()
        apply_traj(raw["path"])

    tk.Checkbutton(tf, text="경로 매끄럽게 (계단 제거)", variable=smooth_var, command=on_smooth).pack(side="left", padx=8)
    sync_var = tk.BooleanVar(value=player.sync)
    tk.Checkbutton(tf, text="관절 지연 맞춤 (느린 관절에 맞춰 나머지를 늦춤)", variable=sync_var,
                   command=lambda: setattr(player, "sync", sync_var.get())).pack(side="left", padx=8)

    sqf = tk.Frame(root)
    sqf.grid(row=11, column=0, columnspan=6, pady=(0, 6), sticky="w", padx=6)
    sq_var = tk.StringVar(value=f"{player.squeeze:.1f}")
    sq_lab = tk.Label(sqf, text="", fg="#61676d")
    def set_squeeze(v):
        delta = float(traj.params.get("delta", 0) or 0)
        v = min(max(round(v, 2), -2.0), 3.0)
        player.squeeze = v
        sq_var.set(f"{v:.1f}")
        sq_lab.configure(text=f"한쪽 총 눌림 {delta + v:.2f} mm (경로 {delta:.2f} + 조임 {v:+.1f}) → "
                              f"지름 {2 * (traj.R - delta - v):.1f} mm로 쥐는 것과 같음"
                              + (" · 쥔 상태면 바로 반영" if player.on_path else ""))

    def sq_entry(_e=None):
        try:
            set_squeeze(float(sq_var.get()))
        except ValueError:
            sq_var.set(f"{player.squeeze:.1f}")

    tk.Label(sqf, text="조임 [mm/쪽]").pack(side="left")
    if traj.sq is None:
        tk.Label(sqf, text="이 경로 파일에는 접촉점 정보가 없음: demo_workspace.html을 새로고침하고 '경로 저장'을 다시 하면 사용 가능",
                 fg="#b5711a").pack(side="left", padx=6)
    else:
        tk.Button(sqf, text="−0.1", command=lambda: set_squeeze(player.squeeze - 0.1)).pack(side="left", padx=2)
        e = tk.Entry(sqf, textvariable=sq_var, width=5, justify="right")
        e.pack(side="left")
        e.bind("<Return>", sq_entry)
        e.bind("<FocusOut>", sq_entry)
        tk.Button(sqf, text="+0.1", command=lambda: set_squeeze(player.squeeze + 0.1)).pack(side="left", padx=2)
        sq_lab.pack(side="left", padx=8)
        set_squeeze(player.squeeze)
    apply_opts()

    blf = tk.Frame(root)
    blf.grid(row=17, column=0, columnspan=6, pady=(0, 4), sticky="w", padx=6)
    bl_vars = [tk.StringVar(value=f"{player.backlash[0]:g}"), tk.StringVar(value=f"{player.backlash[1]:g}")]
    bl_lab = tk.Label(blf, text="", fg="#61676d")

    def show_backlash():
        if traj.close_dir is None:
            bl_lab.configure(text="이 경로 파일에는 접촉점 정보가 없음 (페이지에서 다시 저장)", fg="#b5711a")
            return
        s_now = player.s if player.on_path else ui["sel"]
        mm = traj.backlash_mm(s_now, player.backlash)
        bl_lab.configure(text=f"→ 이 프레임에서 끝단이 물체 쪽으로 왼손 {mm[0]:.1f} mm, 오른손 {mm[1]:.1f} mm 더 닫힘"
                              + (" · 쥔 상태면 바로 반영" if player.on_path else ""), fg="#61676d")

    def set_backlash(_e=None):
        try:
            b1, b2 = (min(max(float(v.get()), 0.0), 6.0) for v in bl_vars)
        except ValueError:
            player.msg = "백래쉬에 숫자를 입력하세요"
            return
        player.backlash = np.array([b1, b2, b1, b2])
        bl_vars[0].set(f"{b1:g}")
        bl_vars[1].set(f"{b2:g}")
        show_backlash()

    tk.Label(blf, text="백래쉬 보정 [°]  θ₁").pack(side="left")
    for k, v in enumerate(bl_vars):
        if k == 1:
            tk.Label(blf, text="θ₂").pack(side="left", padx=(6, 0))
        e = tk.Entry(blf, textvariable=v, width=5, justify="right")
        e.pack(side="left", padx=2)
        e.bind("<Return>", set_backlash)
        e.bind("<FocusOut>", set_backlash)
    tk.Button(blf, text="적용", command=set_backlash).pack(side="left", padx=4)
    bl_lab.pack(side="left", padx=6)
    set_backlash()

    # cylinder diameter: re-plan the same path (same page settings) for another round cylinder
    dfr = tk.Frame(root)
    dfr.grid(row=12, column=0, columnspan=6, pady=(0, 6), sticky="w", padx=6)
    d_var = tk.StringVar(value=f"{2 * traj.R:g}")
    d_lab = tk.Label(dfr, text="", fg="#61676d")
    regen = {"thread": None, "msg": "", "result": None, "error": None, "D": None}

    def b_regen(_e=None):
        try:
            D = float(d_var.get())
        except ValueError:
            player.msg = "지름에 숫자를 입력하세요"
            return
        if not 2.0 < D < 160.0:
            player.msg = "지름은 2~160 mm"
            return
        if traj.doc.get("mode") == "usb":
            player.msg = "USB 경로는 지름을 바꿀 수 없음"
            return
        if regen["thread"] is not None and regen["thread"].is_alive():
            player.msg = "계산 중입니다"
            return
        if player.mode in ("path", "goto"):
            player.msg = "움직이는 중에는 경로를 바꿀 수 없음: 멈춘 뒤 다시"
            return
        if abs(D / 2 - traj.R) < 1e-6:
            player.msg = f"이미 지름 {D:g} mm 경로입니다"
            return

        def work():
            try:
                regen["result"] = regen_path(src_path, D / 2, lambda line: regen.update(msg=line))
            except Exception as err:  # noqa: BLE001
                regen["error"] = str(err)
        regen.update(msg="시작", result=None, error=None, D=D)
        regen["thread"] = threading.Thread(target=work, daemon=True)
        regen["thread"].start()

    def apply_traj(path):
        nonlocal traj
        new = load(path)
        was_on = player.on_path
        player.pause()
        traj = new
        player.traj = new
        player.on_path = False  # the new path's poses differ: start again from '1 벌린 시작 자세'
        player.s = player.s_target = 0.0
        ui["sel"] = 0.0
        frame_var.set(0)
        scale.configure(to=max(traj.last, 0))
        if traj.sq is None:
            player.squeeze = 0.0
        on_timing()  # the new path's own total time (its fastest joint differs)
        if traj.sq is not None:
            set_squeeze(player.squeeze)
        show_traj_info()
        d_var.set(f"{2 * traj.R:g}")
        stop = traj.doc.get("stop") or {}
        player.msg = (f"지름 {2 * traj.R:g} mm 경로 적용 ({traj.n} 프레임"
                      + (f", 플래너 멈춤: {stop.get('why')}" if isinstance(stop, dict) and stop.get("why") else "") + ")"
                      + (": 손은 그 자리에 있음 → 물체를 빼고 '1 벌린 시작 자세' → '2 쥐기'" if was_on else
                         ": '1 벌린 시작 자세' → '2 쥐기'"))

    tk.Label(dfr, text="원통 지름 [mm]").pack(side="left")
    de = tk.Entry(dfr, textvariable=d_var, width=6, justify="right")
    de.pack(side="left", padx=2)
    de.bind("<Return>", b_regen)
    tk.Button(dfr, text="경로 다시 계산", command=b_regen).pack(side="left", padx=4)
    d_lab.pack(side="left", padx=8)

    status = tk.Label(root, text="", anchor="w", justify="left", wraplength=640)
    status.grid(row=15, column=0, columnspan=6, sticky="w", padx=6, pady=(2, 6))

    log = {"f": None, "w": None, "t0": time.monotonic()}

    def log_row(pres):
        if player.mode == "idle" and not player.on_path:  # log moves and holding on the path (squeeze changes)
            return
        if log["f"] is None:
            (HERE / "logs").mkdir(exist_ok=True)
            path = HERE / "logs" / time.strftime("traj_play_%Y%m%d_%H%M%S.csv")
            log["f"] = open(path, "w", newline="")
            log["w"] = csv.writer(log["f"])
            log["w"].writerow(["t", "mode", "s", "frame", "squeeze_mm"] + [f"cmd_id{i}" for i in hand.ids] + [f"present_id{i}" for i in hand.ids])
            print(f"기록: {path}")
        log["w"].writerow([f"{time.monotonic() - log['t0']:.3f}", player.mode, f"{player.s:.4f}", traj.frame(player.s), f"{player.squeeze:.2f}"]
                          + [f"{v:.3f}" for v in player.cmd] + [f"{v:.3f}" for v in pres])

    state = {"last": time.monotonic(), "sent": None, "mk": 0.0}

    def tick():
        now = time.monotonic()
        if regen["thread"] is not None:  # diameter re-plan running in the background
            if regen["result"] is not None:
                path, regen["result"], regen["thread"] = regen["result"], None, None
                try:
                    apply_traj(path)
                    d_lab.configure(text=f"계산 완료: {Path(path).name}", fg="#2f7d4f")
                except Exception as err:  # noqa: BLE001
                    d_lab.configure(text=f"불러오기 실패: {err}", fg="#b4382f")
            elif regen["error"] is not None:
                d_lab.configure(text=f"계산 실패: {regen['error'][-200:]}", fg="#b4382f")
                regen["thread"] = None
            else:
                m = regen["msg"]
                d_lab.configure(text=f"지름 {regen['D']:g} mm 계산 중 (약 1분) "
                                     + (f"{m.split()[-1]}%" if m.startswith("progress") else ""), fg="#61676d")
        dt = min(now - state["last"], 0.1)
        state["last"] = now
        pres = present()
        cmd = player.step(dt, pres)
        if cmd is not None:
            ticks = hand.ticks(cmd)
            if args.preview or ticks != state["sent"]:
                io.send(cmd)
                state["sent"] = ticks
            log_row(pres)
        # view
        s_view = player.s if player.on_path or player.mode == "path" else ui["sel"]
        plan = traj.pose(s_view)
        ticks = hand.ticks(cmd) if cmd is not None else {}
        for j in range(4):
            c = cells[j]
            c[0].configure(text=f"{plan[j]:+.1f}°")
            c[1].configure(text="-" if cmd is None else f"{cmd[j]:+.1f}°")
            c[2].configure(text="-" if math.isnan(pres[j]) else f"{pres[j]:+.1f}°")
            e = math.nan if cmd is None or math.isnan(pres[j]) else pres[j] - cmd[j]
            c[3].configure(text="-" if math.isnan(e) else f"{e:+.1f}°",
                           fg="#b4382f" if not math.isnan(e) and abs(e) > args.max_err / 2 else "black")
            c[4].configure(text=str(ticks.get(hand.ids[j], "-")))
        if (player.on_path or player.mode == "path") and not ui["dragging"]:
            frame_var.set(traj.frame(player.s))
        play_btn.configure(text="⏸ 일시정지" if player.mode == "path" else "▶ 재생")
        k = traj.frame(s_view)
        missing = [f"ID{i}" for i, v in zip(hand.ids, pres) if math.isnan(v)]
        o = traj.obj_at(s_view)
        where_obj = ""
        if o is not None:  # where the object has to be at this frame (to place it by hand at '1 벌린 시작 자세')
            where_obj = f"\n물체 중심: J1 두 축 가운데에서 오른손 쪽 {o[0]:+.1f} mm, 손가락 방향 {o[1]:.1f} mm, 회전 {o[2]:+.0f}°"
            if mesh is not None:
                c = mesh.centre_world(o) * 1000
                where_obj += (f" · world ({c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f}) mm, "
                              f"밑면 높이 {c[2] - mesh.length_mm / 2:.1f} mm (base 바닥 = 0)")
        where = "경로 위" if player.on_path else "경로 밖"
        status.configure(text=f"{player.mode} · {where} · 프레임 {k}/{traj.last} (단계 {traj.phase[k]}) · "
                              f"경로 시간 {player.s if player.on_path else ui['sel']:.2f}/{traj.t_end:.2f} "
                              f"(실제 약 {player.real_time:.1f} s)"
                              + (f" · 응답 없음 {', '.join(missing)}" if missing and not args.preview else "")
                              + where_obj
                              + ("\n관절 지연 [s] (맞춤 " + ("켬" if player.sync else "끔") + "): "
                                 + ", ".join(f"ID{i} {t:.2f}" for i, t in zip(hand.ids, player.tau)))
                              + (f"\n{player.msg}" if player.msg else ""))
        if now - state["mk"] > 0.1:
            io.markers(traj, s_view, args.obj_len, mesh=mesh)
            state["mk"] = now
            show_backlash()
        root.after(int(1000 / SEND_HZ), tick)

    root.after(100, tick)
    try:
        root.mainloop()
    finally:
        player.pause()
        try:
            io.markers(traj, 0.0, args.obj_len, delete=True, mesh=mesh)
        except Exception:  # noqa: BLE001
            pass
        if log["f"]:
            log["f"].close()
        executor.shutdown()  # stop the spin thread before the node goes away
        spin.join(timeout=2.0)
        io.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
