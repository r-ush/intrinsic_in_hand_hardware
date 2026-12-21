#!/usr/bin/env python3
"""Press-check of one finger in bent poses (part:=hand launch running, joint node in hold mode).

For each pose (PIP, DIP in degrees, + = towards the other finger) the finger is moved there through
/hand/goal_ticks (the other finger is bent outward when it would be touched), the sensor is tared, and you press
known spots one by one: PIP centre 39.5, link1 screws 90.125 / 100.875, DIP centre 151.5, tip screws
191.375 / 211.375 mm (distances along the straight finger from the sensor face), from the top (sensor -x face)
and on the outer side face. Each press is compared with the spot's position in the current pose:
  - the estimated contact point (the same calibration as the contact node, and without the height table)
  - how far the measured force line passes from the spot
Every press (raw tared wrench, joints, spot) is saved to hand_part/bent_check_<side>.json for a later refit.

    python3 bent_check.py --side right
    python3 bent_check.py --side left --poses "40,-40 40,40"      # a subset of the poses
    python3 bent_check.py --side right --faces top,outer           # also the outer side face (default: top only)
    python3 bent_check.py --side right --no-move      # pose set by hand / slider: uses the joint readings
Keys at each spot: Enter = record (press within 5 s, 2-3 s firm, pen perpendicular), s = skip, q = finish.
"""
import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray

HERE = Path(__file__).resolve().parent
HAND = HERE.parent / "hand_part"
sys.path.insert(0, str(HERE))
from contact_estimator import load_stl_triangles  # noqa: E402
from hand_display_node import finger_link_poses  # noqa: E402
import hand_contact_node as hc  # noqa: E402
import height_table as ht  # noqa: E402

TICK_PER_DEG = 4096 / 360
IDS = {"left": {"pip": 2, "dip": 1}, "right": {"pip": 4, "dip": 3}}
OTHER = {"left": "right", "right": "left"}
TOPIC = {"left": "/aft200/wrench", "right": "/aft200_2/wrench"}
# spot: (mm from the sensor face along the straight finger, name, link it moves with: 1 = link1, 2 = link2)
SPOTS = [(39.5, "PIP 회전중심", 1), (90.125, "연결부 나사1", 1), (100.875, "연결부 나사2", 1),
         (151.5, "DIP 회전중심", 1), (191.375, "끝 나사1", 2), (211.375, "끝 나사2", 2)]
FACE_NAME = {"top": "위(-x면)에서 아래로", "outer": "바깥쪽 옆면을 안쪽으로", "inner": "안쪽 옆면을 바깥쪽으로"}
MIN_GAP_MM = 10.0


def spot_points(fg, side):
    """Spot points per face, found in the straight pose (top = highest point at that height near the centre line,
    side = most protruding point at that height) and returned in the link's CAD-pose world frame (m), ready for
    finger_link_poses: x_now = R x_cad + t."""
    f = fg.f
    pts = {}
    links = {}
    straight = finger_link_poses(f, {i: 0.0 for i in (1, 2, 3, 4)})
    for k, (nm, r, t) in enumerate(straight):
        tri = load_stl_triangles(HAND / f"{nm}.stl") @ r.T + t
        links[k + 1] = (tri - fg.tool) @ fg.rot  # triangles in the sensor frame, z from the face
    out = 1.0 if side == "right" else -1.0  # outer side: right finger +y, left finger -y
    for z_mm, _, link in SPOTS:
        z = z_mm / 1000
        tri = links[link]
        cut = []  # cross-section of the link at this height: triangle edges crossing the plane
        for i, j in ((0, 1), (1, 2), (2, 0)):
            a, b = tri[:, i], tri[:, j]
            m = (a[:, 2] - z) * (b[:, 2] - z) < 0
            u = (z - a[m, 2]) / (b[m, 2] - a[m, 2])
            cut.append(a[m] + (b[m] - a[m]) * u[:, None])
        near = np.vstack(cut)
        mid = near[np.abs(near[:, 1]) < 0.006]
        top = np.array([(mid if len(mid) else near)[:, 0].min(), 0.0, z])

        def side_point(sgn):  # most protruding point on that side (where a pen pressed sideways lands)
            yy = near[:, 1] * sgn
            q = near[yy >= yy.max() - 0.0007]
            return np.array([float(np.median(q[:, 0])), float(yy.max() * sgn), z])
        r0, t0 = straight[link - 1][1], straight[link - 1][2]
        for face, q in (("top", top), ("outer", side_point(out)), ("inner", side_point(-out))):
            pts[(z_mm, face)] = r0.T @ (fg.tool + fg.rot @ q - t0)  # straight-pose world -> CAD-pose world
    return pts


def apply_calib(c, w, table=True):
    """Same correction as hand_contact_node (force matrix, moment gain, origin, height table)."""
    a = np.array(c.get("force_matrix", np.diag(c.get("force_gain", [1, 1, 1]))), float)
    f = a @ w[:3]
    m = w[3:] * np.array(c.get("moment_gain", [1, 1, 1]), float) + c.get("moment_offset_z_m", 0.0) * np.cross(
        [0.0, 0.0, 1.0], f)
    out = ht.mz_correction(c.get("mz_correction", {}), np.r_[f, m])
    f = out[:3]
    if table and c.get("height_table") and np.hypot(f[0], f[1]) > 0.5:
        out[3:] += ht.correction(c["height_table"], out) / 1000 * np.cross([0.0, 0.0, 1.0], f)
    return out


class Rig:
    def __init__(self, side):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("bent_check")
        self.side = side
        self.raw = []
        self.joints = {}
        calib = json.loads((HAND / "hand_calib.json").read_text())
        self.zero = {int(k): v for k, v in calib["zero"].items()}
        self.sign = {int(k): v for k, v in calib["sign"].items()}
        self.lock = threading.Lock()
        self.node.create_subscription(WrenchStamped, TOPIC[side], self.on_wrench, 2000)
        self.node.create_subscription(JointState, "/hand/joint_states", self.on_joints, 10)
        self.pub = self.node.create_publisher(Int32MultiArray, "/hand/goal_ticks", 10)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            rclpy.spin(self.node)
        except Exception:  # shutdown from close()
            pass

    def wait_topics(self, timeout=10.0):
        """Discovery takes ~3 s here: wait until both the joints and the sensor are coming in."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            with self.lock:
                n = sum(1 for r in self.raw if r[0] > time.time() - 0.3)
            if self.joints and n >= 50:
                return True
            time.sleep(0.2)
        return False

    def close(self):
        rclpy.try_shutdown()  # wakes the spin thread; join it so the process exits cleanly
        self.thread.join(timeout=2.0)

    def on_wrench(self, m):
        w = m.wrench
        with self.lock:
            self.raw.append((time.time(), w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z))
            if len(self.raw) > 20000:
                del self.raw[:10000]

    def on_joints(self, m):
        for n, p in zip(m.name, m.position):
            if n.startswith("id"):
                self.joints[int(n[2:])] = math.degrees(p)

    def window(self, sec):
        t0 = time.time()
        time.sleep(sec)
        with self.lock:
            a = np.array([r for r in self.raw if r[0] >= t0])
        return a

    def move(self, goals_deg, timeout=15.0):
        msg = Int32MultiArray()
        msg.data = [v for i, d in goals_deg.items()
                    for v in (i, int(round(self.zero[i] + self.sign[i] * d * TICK_PER_DEG)))]
        t0 = time.time()
        print("  이동 중...", end="", flush=True)
        while time.time() - t0 < timeout:
            self.pub.publish(msg)
            time.sleep(0.3)
            if all(i in self.joints and abs(self.joints[i] - d) < 1.5 for i, d in goals_deg.items()):
                time.sleep(0.8)
                print(" 도착")
                return True
        print()
        return False


def gap_mm(cfg, side, j, cache={}):
    from scipy.spatial import cKDTree
    if not cache:
        for f in cfg["fingers"].values():
            for nm in f["links"]:
                cache[nm] = load_stl_triangles(HAND / f"{nm}.stl").reshape(-1, 3)[::3]

    def pts(s):
        return np.vstack([cache[nm] @ r.T + t for nm, r, t in finger_link_poses(cfg["fingers"][s], j)])
    return float(cKDTree(pts(OTHER[side])).query(pts(side))[0].min() * 1000)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--side", required=True, choices=["left", "right"])
    ap.add_argument("--poses", default="40,-40 40,40 -40,-40 -40,40", help="PIP,DIP pairs in degrees")
    ap.add_argument("--faces", default="top", help="top (-x face, pressed downward), outer, inner; comma separated")
    ap.add_argument("--spots", default="", help="subset of spot distances, e.g. 90.125,191.375")
    ap.add_argument("--no-move", action="store_true", help="do not command the motors; use the present pose once")
    a = ap.parse_args()
    side = a.side
    cfg = json.loads((HAND / "hand.json").read_text())
    calib_all = json.loads((HAND / "sensor_calib.json").read_text()) if (HAND / "sensor_calib.json").exists() else {}
    calib = calib_all.get(side, {})
    # the bent-finger correction, on or off in the file (bent_fit.py --on / --off): score both on every press
    mzp = calib.get("mz_correction") or calib.get("mz_correction_off")
    base_c = {k: v for k, v in calib.items() if k not in ("mz_correction", "mz_correction_off")}
    variants = {"calib": (calib, True), "no_table": (calib, False),
                "bent_on": ({**base_c, "mz_correction": mzp} if mzp else base_c, True), "bent_off": (base_c, True)}
    bent_state = "켬" if calib.get("mz_correction") else "끔"
    fg = hc.Finger(side, cfg["fingers"][side], cfg["sensors"][side])
    ref = spot_points(fg, side)
    spots = [s for s in SPOTS if not a.spots or any(abs(s[0] - float(x)) < 0.5 for x in a.spots.split(","))]
    faces = [x.strip() for x in a.faces.split(",") if x.strip()]
    poses = [tuple(float(v) for v in p.split(",")) for p in a.poses.split()] if not a.no_move else [None]
    rig = Rig(side)
    print("토픽 연결 중 (몇 초)...")
    if not rig.wait_topics():
        rig.close()
        raise SystemExit("/hand/joint_states 또는 센서 토픽이 안 들어옵니다 (launch part:=hand 실행 중인지 확인)")
    ids, oids = IDS[side], IDS[OTHER[side]]
    out_path = HAND / f"bent_check_{side}.json"
    saved = json.loads(out_path.read_text()) if out_path.exists() else []
    session = time.strftime("%Y%m%d_%H%M%S")
    results = []
    print(f"{side} 손가락 (PIP ID{ids['pip']}, DIP ID{ids['dip']}), 자세 {len(poses)}개 x 점 {len(spots)}개 x 면 {faces}")
    try:
        for pose in poses:
            if pose is not None:
                pip, dip = pose
                goal = {ids["pip"]: pip, ids["dip"]: dip, oids["pip"]: 0.0, oids["dip"]: 0.0}
                if gap_mm(cfg, side, goal) < MIN_GAP_MM:
                    goal[oids["pip"]] = -40.0  # make room: the other finger bends outward
                g = gap_mm(cfg, side, goal)
                if g < MIN_GAP_MM:
                    print(f"\n[PIP {pip:+.0f}, DIP {dip:+.0f}] 다른 손가락과 {g:.0f} mm: 닿을 수 있어 건너뜀")
                    continue
                tag = f"PIP {pip:+.0f}, DIP {dip:+.0f}"
                other = "" if goal[oids["pip"]] == 0 else f" (닿지 않게 다른 손가락 PIP {goal[oids['pip']]:+.0f}°)"
                if input(f"\n[{tag}]{other} 로 움직입니다. 손 치우고 Enter (s = 이 자세 건너뛰기) ").strip().lower() == "s":
                    continue
                if not rig.move(goal):
                    print("  !! 목표 각도에 1.5° 안으로 못 갔습니다 (모터 힘/범위 확인). 현재 각도로 계속합니다")
            joints = dict(rig.joints)
            tag = f"PIP {joints.get(ids['pip'], 0):+.1f}, DIP {joints.get(ids['dip'], 0):+.1f}"
            input(f"  [{tag}] 아무것도 안 닿게 두고 Enter (1초 영점) ")
            base = rig.window(1.0)[:, 1:].mean(axis=0)
            link_poses = finger_link_poses(fg.f, joints)
            fg.est.set_group_poses([(np.eye(3), np.zeros(3))] + [(r, t) for _, r, t in link_poses])
            for z_mm, name, link in spots:
                for face in faces:
                    r, t = link_poses[link - 1][1], link_poses[link - 1][2]
                    p_world = r @ ref[(z_mm, face)] + t
                    p_exp = fg.to_sensor_mm(p_world)
                    while True:
                        k = input(f"    {name} {z_mm:g} mm, {FACE_NAME[face]}: Enter 후 5초 안에 2~3초 꾹 "
                                  f"(s 건너뛰기, q 끝) ").strip().lower()
                        if k in ("s", "q"):
                            break
                        a_ = rig.window(5.0)
                        w = a_[:, 1:] - base
                        fn = np.linalg.norm(w[:, :3], axis=1)
                        if fn.max() < 4.0:
                            print("      힘이 4 N 미만: 다시")
                            continue
                        rawd = np.median(w[fn >= 0.6 * fn.max()], axis=0)
                        res = {}
                        for label, (cv, tbl) in variants.items():
                            wc = apply_calib(cv, rawd, tbl)
                            force, moment = fg.rot @ wc[:3], fg.rot @ wc[3:]
                            m0 = moment + np.cross(fg.origin, force)
                            c = fg.est.estimate(force, m0)
                            r0 = np.cross(force, m0) / (force @ force)
                            u = force / np.linalg.norm(force)
                            miss = float(np.linalg.norm(np.cross(p_world - r0, u)) * 1000)
                            pt = None if c.point is None else fg.to_sensor_mm(c.point)
                            res[label] = (pt, miss)
                        pt, miss = res["calib"]
                        err = None if pt is None else float(np.linalg.norm(pt - p_exp))
                        print(f"      |F| {np.linalg.norm(rawd[:3]):.1f} N(원본)  찍힌 점 "
                              f"{'없음' if pt is None else np.round(pt).astype(int).tolist()}  "
                              f"정답 {np.round(p_exp).astype(int).tolist()}  → 차이 "
                              f"{'-' if err is None else f'{err:.0f}'} mm, 힘선이 정답에서 {miss:.0f} mm "
                              f"(높이표 없이 {res['no_table'][1]:.0f} | 굽힘보정 켬 {res['bent_on'][1]:.0f} / 끔 {res['bent_off'][1]:.0f} mm; "
                              f"지금 파일: {bent_state})")
                        rec = {"session": session, "side": side, "pose_cmd": pose, "joints_deg": joints,
                               "spot_mm": z_mm, "spot": name, "face": face, "link": link,
                               "raw_delta": np.round(rawd, 5).tolist(), "expected_sensor_mm": np.round(p_exp, 2).tolist(),
                               "point_sensor_mm": None if pt is None else np.round(pt, 2).tolist(),
                               "line_miss_mm": round(miss, 2), "line_miss_no_table_mm": round(res["no_table"][1], 2),
                               "line_miss_bent_on_mm": round(res["bent_on"][1], 2),
                               "line_miss_bent_off_mm": round(res["bent_off"][1], 2),
                               "error_mm": None if err is None else round(err, 2), "time": time.ctime()}
                        if input("      Enter = 저장, r = 다시 ").strip().lower() == "r":
                            continue
                        saved.append(rec)
                        results.append(rec)
                        out_path.write_text(json.dumps(saved, indent=1), encoding="utf-8")
                        break
                    if k == "q":
                        raise KeyboardInterrupt
    except KeyboardInterrupt:
        print("\n중단")
    finally:
        rig.close()
    if results:
        print(f"\n요약 ({side}, 이번 {len(results)}번, 저장: {out_path.name}):  힘선-정답 거리 mm "
              f"[높이표 없이]  굽힘보정 켬 / 끔")
        for rec in results:
            j = rec["joints_deg"]
            print(f"  PIP {j.get(str(IDS[side]['pip']), j.get(IDS[side]['pip'], 0)):+5.1f} "
                  f"DIP {j.get(str(IDS[side]['dip']), j.get(IDS[side]['dip'], 0)):+5.1f}  "
                  f"{rec['spot_mm']:7.3f} {rec['face']:5s}: {rec['line_miss_mm']:5.1f} [{rec['line_miss_no_table_mm']:5.1f}]"
                  f"  {rec['line_miss_bent_on_mm']:5.1f} / {rec['line_miss_bent_off_mm']:5.1f}"
                  f"  점 차이 {'-' if rec['error_mm'] is None else rec['error_mm']}")


if __name__ == "__main__":
    main()
