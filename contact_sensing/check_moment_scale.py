#!/usr/bin/env python3
"""Check the AFT200 moment scale with the finger's own weight (no pressing by hand).

The motors move the finger to a few poses; at each pose the moment change from the links' weight is
measured and compared with the model (CAD centres of mass, motors 82 g each). A moment scale far from 1
(e.g. 1.5) explains contact heights that drift with height; a scale near 1 rules the sensor out.

Run with the launch in control mode (motors driven from /finger/joint_cmd, 0.8 A limit):
    ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=finger joint_control:=true
    python3 check_moment_scale.py
Keep hands and objects away from the finger while it moves. It returns to 0, 0 at the end.
"""
import json
import math
import sys
import time
import types
from pathlib import Path

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from contact_estimator import load_config, rotation_sensor_from_part  # noqa: E402
import contact_node as cn  # noqa: E402

POSES = [(0, 0), (30, 0), (-30, 0), (0, 0), (0, 60), (30, 60), (0, 0)]
SETTLE_S, AVG_S = 2.5, 2.5


def main():
    cfg = load_config(HERE / "contact_config.json", "finger")
    rot, p = rotation_sensor_from_part(cfg), np.asarray(cfg["p_sensor_to_part_m"], float)
    spec = json.loads(Path(cfg["kinematics"]).read_text(encoding="utf-8"))["kinematics"]
    kin = {"joints": [(np.array(j["axis_part"]), np.array(j["point_part_m"]), j["cad_angle_deg"], j["name"])
                      for j in spec["joints"]]}
    masses, coms = np.array(spec["mass_kg"]), np.array(spec["com_part_m"])
    g = np.array(cfg.get("gravity_sensor", [0, 0, -9.81]))

    def gravity_moment(q):
        poses = cn.ContactNode.group_poses(types.SimpleNamespace(kin=kin), list(q))
        c = np.array([rot @ (r @ cm + t) + p for (r, t), cm in zip(poses, coms)])
        return sum(m * np.cross(ci, g) for m, ci in zip(masses, c)), c

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C works during input()
    node = rclpy.create_node("check_moment_scale")
    buf, state = [], {"q": None}
    node.create_subscription(WrenchStamped, "/aft200/wrench", lambda m: buf.append(
        [m.wrench.force.x, m.wrench.force.y, m.wrench.force.z, m.wrench.torque.x, m.wrench.torque.y,
         m.wrench.torque.z]), 2000)
    node.create_subscription(JointState, "/finger/joint_states",
                             lambda m: state.__setitem__("q", [math.degrees(a) for a in m.position]), 10)
    pub = node.create_publisher(Float64MultiArray, "/finger/joint_cmd", 10)

    def spin(seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(node, timeout_sec=0.02)

    spin(1.0)
    if not buf or state["q"] is None:
        raise SystemExit("/aft200/wrench 또는 /finger/joint_states 없음: launch를 joint_control:=true 로 실행하세요.")
    input("손가락이 움직입니다. 주변을 비우고 손을 떼고 Enter ")
    rows = []
    for q in POSES:
        pub.publish(Float64MultiArray(data=[float(q[0]), float(q[1])]))
        spin(SETTLE_S)
        buf.clear()
        spin(AVG_S)
        w = np.array(buf).mean(axis=0) * cfg["wrench_sign"]
        qa = state["q"]
        m_pred, _ = gravity_moment(qa)
        rows.append((qa, w, m_pred))
        print(f"  q {qa[0]:+6.1f} {qa[1]:+6.1f} deg  F {w[:3].round(2)}  M {w[3:].round(4)}")
    pub.publish(Float64MultiArray(data=[0.0, 0.0]))
    spin(1.0)
    rclpy.try_shutdown()

    ref_w, ref_m = rows[0][1], rows[0][2]
    meas = np.array([(w[3:5] - ref_w[3:5]) for _, w, _ in rows[1:]]).ravel()
    pred = np.array([(m[:2] - ref_m[:2]) for _, _, m in rows[1:]]).ravel()
    k = float(meas @ pred / (pred @ pred))
    drift = np.linalg.norm(rows[-1][1][3:5] - ref_w[3:5])
    print("\n자세별 모멘트 변화 (Mx, My, N m): 측정 / 모델")
    for (qa, w, m) in rows[1:]:
        print(f"  q {qa[0]:+5.0f} {qa[1]:+5.0f}: 측정 {(w[3:5] - ref_w[3:5]).round(4)}  모델 {(m[:2] - ref_m[:2]).round(4)}")
    print(f"\n측정/모델 배율 k = {k:.3f}   (0,0 복귀 시 영점 변화 {drift * 1000:.1f} mNm,"
          f" 힘 변화 최대 {max(np.linalg.norm(w[:3] - ref_w[:3]) for _, w, _ in rows):.2f} N)")
    print("  k가 0.85~1.15: 센서 모멘트 배율은 정상(질량 추정 오차 범위). 높이 오차 원인은 다른 곳.")
    print("  k가 1.3 이상 또는 0.75 이하: 센서 모멘트(또는 힘) 배율 문제일 가능성이 큼.")


if __name__ == "__main__":
    main()
