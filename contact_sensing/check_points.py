#!/usr/bin/env python3
"""How far is the point shown in RViz from where you really press? (runs alongside the finger launch)

For each spot (height above the sensor top + face), press it with the pen tip for ~3 s. The tool records the
point the contact node publishes (/contact/point, exactly what RViz shows) and compares it with the model's
surface at that height and face. Prints the error in x, y, z (sensor axes, mm).
    python3 check_points.py
    python3 check_points.py --only -Y 152 --times 6   # same spot 6 times: how repeatable is it?
    python3 check_points.py --height 152 --times 3    # all 4 faces at 152 mm, 3 rounds
"""
import argparse
import json
import math
import sys
import time
import types
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, WrenchStamped
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from contact_estimator import load_config, rotation_sensor_from_part  # noqa: E402
import contact_node as cn  # noqa: E402

SPOTS = [(75.7, "+X"), (75.7, "-Y"), (118.0, "+X"), (118.0, "-X"), (118.0, "+Y"), (118.0, "-Y"),
         (152.5, "+X"), (152.5, "-X"), (152.5, "-Y"), (180.0, "+X"), (180.0, "-X"), (180.0, "-Y"),
         (213.0, "+X"), (213.0, "-X"), (213.0, "-Y"), (231.0, "top")]
FACE_NAMES = {"+X": "빨간 화살표 쪽 면", "-X": "빨간 화살표 반대쪽 면", "+Y": "초록 화살표 쪽 면",
              "-Y": "초록 화살표 반대쪽 면", "top": "꼭대기를 위에서"}


def expected_point(surface, z_mm, face):
    """Middle of the model surface facing `face` at height z (sensor axes, origin = sensor top centre)."""
    c, n = surface
    if face == "top":
        sel = n[:, 2] > 0.8
        k = np.argmax(np.where(sel, c[:, 2], -1))
        top = c[k]
        near = sel & (c[:, 2] > top[2] - 0.003)
        return c[near].mean(axis=0)
    ax, sg = {"+X": (0, 1), "-X": (0, -1), "+Y": (1, 1), "-Y": (1, -1)}[face]
    sel = (np.abs(c[:, 2] - z_mm / 1000) < 0.004) & (sg * n[:, ax] > 0.7)
    if not sel.any():
        return None
    outer = sg * c[sel, ax]
    pts = c[sel][outer > outer.max() - 0.002]
    return pts.mean(axis=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", nargs=2, metavar=("FACE", "HEIGHT_MM"))
    ap.add_argument("--times", type=int, default=1)
    ap.add_argument("--height", type=float)
    args = ap.parse_args()
    spots = SPOTS if args.only is None else [(float(args.only[1]), args.only[0])]
    if args.height is not None:
        spots = [(args.height, f) for f in ("+X", "-X", "+Y", "-Y")]
        spots = spots * args.times  # rounds: +X -X +Y -Y, +X -X +Y -Y, ...
    else:
        spots = [s for s in spots for _ in range(args.times)]
    cfg = load_config(HERE / "contact_config.json", "finger")
    rot = rotation_sensor_from_part(cfg)
    spec = json.loads(Path(cfg["kinematics"]).read_text(encoding="utf-8"))["kinematics"]
    kin = {"joints": [(np.array(j["axis_part"]), np.array(j["point_part_m"]), j["cad_angle_deg"], j["name"])
                      for j in spec["joints"]]}
    mesh = np.load(cfg["mesh"])

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("check_points")
    pts, state = [], {"q": None, "frame": None}
    node.create_subscription(PointStamped, "/contact/point", lambda m: (
        pts.append((time.time(), m.point.x, m.point.y, m.point.z)), state.__setitem__("frame", m.header.frame_id)), 50)
    raw = []
    node.create_subscription(WrenchStamped, "/aft200/wrench", lambda m: raw.append(
        [m.wrench.force.x, m.wrench.force.y, m.wrench.force.z, m.wrench.torque.x, m.wrench.torque.y,
         m.wrench.torque.z]), 2000)
    node.create_subscription(JointState, "/finger/joint_states",
                             lambda m: state.__setitem__("q", [math.degrees(a) for a in m.position]), 10)

    def spin(sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.02)

    spin(1.0)
    base = np.mean(raw, axis=0) if raw else np.zeros(6)
    saved = {}
    if state["q"] is None:
        raise SystemExit("/finger/joint_states 없음 (launch 확인)")
    poses = cn.ContactNode.group_poses(types.SimpleNamespace(kin=kin), state["q"])
    c = np.zeros((len(mesh["face_group"]), 3))
    n = np.zeros_like(c)
    for g in range(3):
        m = mesh["face_group"] == g
        r, t = poses[g]
        c[m] = (mesh["face_centroids_m"][m] @ r.T + t) @ rot.T
        n[m] = mesh["face_normals"][m] @ r.T @ rot.T
    print("RViz 화살표: 빨강 = 센서 +X, 초록 = 센서 +Y. 각 곳을 볼펜 끝으로 3초 정도 눌렀다 떼세요.")
    print("못 누르는 곳은 s 입력 후 Enter (건너뜀)\n")
    results = []
    for z_mm, face in spots:
        exp = expected_point((c, n), z_mm, face)
        if exp is None:
            continue
        a = input(f"[{face:>3} {FACE_NAMES[face]}, 높이 {z_mm:.0f} mm] Enter 후 4초 안에 누르기 (s = 건너뛰기) ").strip()
        if a.lower() == "s":
            continue
        pts.clear()
        raw.clear()
        spin(4.0)
        w = np.array(raw) - base if raw else np.zeros((0, 6))
        saved[f"{face}_{z_mm:.0f}_{len(saved)}"] = w
        fn = np.linalg.norm(w[:, :3], axis=1) if len(w) else np.zeros(0)
        tilt = float(np.median(w[fn > 0.6 * fn.max(), 2] / fn[fn > 0.6 * fn.max()])) if len(fn) and fn.max() > 3 else 0.0
        if len(pts) < 3:
            print("  점이 안 나왔습니다 (힘이 5 N 미만이었거나 접촉을 못 찾음)")
            results.append((z_mm, face, None))
            continue
        got = np.array([q[1:] for q in pts])
        got = np.median(got[len(got) // 3:], axis=0)  # settled part of the press
        got_s = rot @ got  # /contact/point is in the part frame -> sensor axes, origin at the sensor top centre
        err = (got_s - exp) * 1000
        results.append((z_mm, face, err))
        print(f"  화면 ({got_s[0] * 1000:+5.0f},{got_s[1] * 1000:+5.0f},{got_s[2] * 1000:5.0f}) / 실제 "
              f"({exp[0] * 1000:+5.0f},{exp[1] * 1000:+5.0f},{exp[2] * 1000:5.0f}) mm → 오차 "
              f"x {err[0]:+5.0f} y {err[1]:+5.0f} z {err[2]:+5.0f}, 거리 {np.linalg.norm(err):4.0f} mm "
              f"(누른 각도 Fz/F {tilt:+.2f})")
    rclpy.try_shutdown()
    np.savez(HERE / "check_points_raw.npz", base=base, **saved)
    print("\n요약 (거리 오차 mm):")
    for z_mm, face, err in results:
        print(f"  {face:>3} {z_mm:5.0f}: " + ("점 없음" if err is None else f"{np.linalg.norm(err):4.0f}  "
                                              f"(x {err[0]:+4.0f} y {err[1]:+4.0f} z {err[2]:+4.0f})"))
    if args.times > 1:
      for f in dict.fromkeys(r[1] for r in results):
        e = np.array([r[2] for r in results if r[2] is not None and r[1] == f])
        if len(e) > 1:
            print(f"\n{f} 면 {len(e)}번: 평균 오차 x {e[:, 0].mean():+.0f} y {e[:, 1].mean():+.0f} z {e[:, 2].mean():+.0f} mm, "
                  f"흩어짐(표준편차) x {e[:, 0].std():.0f} y {e[:, 1].std():.0f} z {e[:, 2].std():.0f} mm")


if __name__ == "__main__":
    main()
