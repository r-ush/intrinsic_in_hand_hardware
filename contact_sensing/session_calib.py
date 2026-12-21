#!/usr/bin/env python3
"""1-minute height calibration, run once after every launch (the sensor's bias changes from launch to launch).

Press 3 marked spots on each of the 4 faces (12 presses). Within one launch the force line of a press is
repeatable to ~1-2 mm, but its height is off by a different amount per face and per launch (e.g. +Y face at
152 mm: +18 mm, every time). This measures that offset per face and writes session_fix.json; the running
contact node picks it up within 1 s (no relaunch). Delete session_fix.json to switch it off.
    python3 session_calib.py
Put a small pen dot in the middle (across the width) of each face at each height first, measured with a ruler
from the sensor top.
"""
import json
import math
import sys
import time
import types
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.signals import SignalHandlerOptions

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from contact_estimator import load_config, rotation_sensor_from_part  # noqa: E402
import contact_node as cn  # noqa: E402
from check_points import FACE_NAMES, expected_point  # noqa: E402

HEIGHTS_MM = (75.7, 152.5, 213.0)
FACES = {"+X": 180.0, "-X": 0.0, "+Y": -90.0, "-Y": 90.0}  # push direction (deg) when pressing that face


def main():
    cfg = load_config(HERE / "contact_config.json", "finger")
    rot = rotation_sensor_from_part(cfg)
    gain = np.asarray(cfg.get("torque_gain", 1.0), float) * np.ones(3)
    cross = np.asarray(cfg.get("force_moment_crosstalk", np.zeros((3, 3))), float)
    z0 = float(cfg.get("moment_offset_z_m", 0.0))
    top = float(np.asarray(cfg["p_sensor_to_part_m"])[2])
    spec = json.loads(Path(cfg["kinematics"]).read_text(encoding="utf-8"))["kinematics"]
    kin = {"joints": [(np.array(j["axis_part"]), np.array(j["point_part_m"]), j["cad_angle_deg"], j["name"])
                      for j in spec["joints"]]}
    mesh = np.load(cfg["mesh"])
    poses = cn.ContactNode.group_poses(types.SimpleNamespace(kin=kin), [0.0, 0.0])
    c = np.zeros((len(mesh["face_group"]), 3))
    n = np.zeros_like(c)
    for g in range(3):
        m = mesh["face_group"] == g
        r, t = poses[g]
        c[m] = (mesh["face_centroids_m"][m] @ r.T + t) @ rot.T
        n[m] = mesh["face_normals"][m] @ r.T @ rot.T

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("session_calib")
    raw = []
    node.create_subscription(WrenchStamped, "/aft200/wrench", lambda msg: raw.append(
        [msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z, msg.wrench.torque.x, msg.wrench.torque.y,
         msg.wrench.torque.z]), 2000)

    def spin(sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.02)

    input("손가락이 곧게(0°, 0°) 서 있고 아무것도 안 닿게 한 뒤 Enter (2초 영점) ")
    raw.clear()
    spin(2.0)
    if len(raw) < 100:
        raise SystemExit("/aft200/wrench 가 안 들어옵니다 (launch 확인)")
    base = np.mean(raw, axis=0)

    data = {f: [] for f in FACES}
    measure = make_measure(raw, spin, base, gain, cross, z0, c, n, top)
    print("각 점을 볼펜 끝으로 3초 꾹, 점마다 2번 (두 번이 높이 6 mm 또는 옆 8 mm 넘게 다르면 3번째). 볼펜은 면에 최대한 수직으로.")
    print("키 입력: Enter = 측정, s = 이 점 건너뛰기")
    for z_mm in HEIGHTS_MM:
        for face in FACES:
            got = []
            while len(got) < 2 or (len(got) == 2 and (abs(got[0][1] - got[1][1]) > 6.0 or
                                                      abs(got[0][2] + got[0][3] - got[1][2] - got[1][3]) > 8.0)):
                tag = ["", " (한 번 더)", " (차이가 커서 세 번째, 점 위치 정확히)"][len(got)]
                a = input(f"[{face:>3} {FACE_NAMES[face]}, 높이 {z_mm:.0f} mm]{tag} ").strip()
                if a.lower() == "s":
                    break
                r = measure(face, z_mm)
                if r is not None:
                    got.append(r)
            if not got:
                continue
            g = np.array(got)
            mid = np.median(g, axis=0)  # 2 presses: mean, 3: the middle one
            data[face].append((float(mid[0]), mid[1] / 1000, z_mm, mid[2] / 1000, mid[3] / 1000))
    rclpy.try_shutdown()
    save(data, top)


def make_measure(raw, spin, base, gain, cross, z0, c, n, top):
    def measure(face, z_mm):
            raw.clear()
            spin(4.0)
            w = np.array(raw) - base
            fn = np.linalg.norm(w[:, :3], axis=1)
            if fn.max() < 4.0:
                print("  힘이 4 N 미만: 다시")
                return None
            m = w[fn > 0.6 * fn.max()].mean(axis=0)
            m[3:] *= gain
            f_norm = np.linalg.norm(m[:3])
            wt = min(max((0.9 - abs(m[2]) / f_norm) / 0.3, 0.0), 1.0)
            m[:3] -= wt * (cross @ m[3:])
            m[3:] += wt * z0 * np.array([-m[1], m[0], 0.0])
            f = m[:3]
            ang = math.degrees(math.atan2(f[1], f[0]))
            if abs((ang - FACES[face] + 180) % 360 - 180) > 40:
                print(f"  미는 방향이 {ang:+.0f}° ({face} 면이면 {FACES[face]:+.0f}°): 다른 면을 누른 것 같아 다시")
                return None
            r0 = np.cross(f, m[3:]) / (f @ f)
            fh2 = f[0] ** 2 + f[1] ** 2
            p_ax = r0 - (r0[0] * f[0] + r0[1] * f[1]) / fh2 * f
            exp = expected_point((c, n), z_mm, face)
            ax = 0 if face[1] == "X" else 1
            p_face = r0 + (exp[ax] - r0[ax]) / f[ax] * f  # where the line crosses the face
            z_face = (p_face[2] - top) * 1000
            shift = z_mm - z_face
            tilt = f[2] / f_norm
            side = 1 - ax  # across the face: x on the Y faces, y on the X faces
            dside = (exp[side] - p_face[side]) * 1000
            print(f"  면에서 선 높이 {z_face:5.1f} mm → 차이 {shift:+5.1f} mm, 옆 {dside:+5.1f} mm "
                  f"(누른 각도 Fz/F {tilt:+.2f})")
            d = [0.0, 0.0]
            d[side] = dside
            return float(p_ax[2]), float(shift), d[0], d[1]
    return measure


def save(data, top):
    table = {}
    print("\n면별 높이 보정 (mm):")
    for face, pts in data.items():
        if not pts:
            print(f"  {face}: 데이터 없음 → 보정 안 함")
            continue
        pts.sort()
        table[str(int(FACES[face]))] = [[round(p, 5), round(s, 5), round(dx, 5), round(dy, 5)]
                                        for p, s, _, dx, dy in pts]
        print(f"  {face}: " + ", ".join(f"{zm:.0f} mm에서 높이 {s * 1000:+.1f} 옆 {(dx + dy) * 1000:+.1f}"
                                        for _, s, zm, dx, dy in pts))
    if not table:
        raise SystemExit("저장할 보정이 없습니다")
    (HERE / "session_fix.json").write_text(json.dumps({"height_table_dir": table, "made": time.ctime()}, indent=1),
                                            encoding="utf-8")
    print("\nsession_fix.json 저장 → 실행 중인 노드가 1초 안에 적용합니다 (launch 다시 켤 필요 없음).")
    print("확인: python3 check_points.py --height 152 --times 2")


if __name__ == "__main__":
    main()
