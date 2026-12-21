#!/usr/bin/env python3
"""How much do the joints give way while you press? (runs alongside the finger launch)

Records 40 s. Press anywhere with the pen as usual, a few times, especially high up. For every press it prints
the largest joint deflection and how far that moves a point at the fingertip (180 / 212 mm).
    python3 check_wobble.py
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

J1_MM, J2_MM = 41.6, 150.0  # joint heights above the sensor top (measured)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("check_wobble")
    w, q = [], []
    node.create_subscription(WrenchStamped, "/aft200/wrench", lambda m: w.append(
        (time.time(), m.wrench.force.x, m.wrench.force.y, m.wrench.force.z)), 2000)
    node.create_subscription(JointState, "/finger/joint_states", lambda m: q.append(
        (time.time(), *[math.degrees(a) for a in m.position])), 50)
    print("손을 떼세요: 2초 영점 ...")
    t0 = time.time()
    while time.time() - t0 < 2.0:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not w or not q:
        raise SystemExit("/aft200/wrench 또는 /finger/joint_states 가 없습니다 (launch 확인)")
    f0 = np.mean([r[1:] for r in w], axis=0)
    q0 = np.mean([r[1:] for r in q], axis=0)
    print("40초 동안 볼펜으로 평소처럼 여러 곳을 눌렀다 떼세요 (특히 ID3 위, 손끝)")
    w.clear()
    q.clear()
    t0 = time.time()
    while time.time() - t0 < 40.0:
        rclpy.spin_once(node, timeout_sec=0.02)
    rclpy.try_shutdown()

    W, Q = np.array(w), np.array(q)
    fmag = np.linalg.norm(W[:, 1:] - f0, axis=1)
    pressed = fmag > 3.0
    # split into presses
    edges = np.flatnonzero(np.diff(pressed.astype(int)))
    starts = list(W[edges[::2] + 1, 0]) if pressed[0] == 0 else [W[0, 0]] + list(W[edges[1::2] + 1, 0])
    ends = list(W[edges[1::2] + 1, 0]) if pressed[0] == 0 else list(W[edges[::2] + 1, 0])
    print(f"\n누름 {min(len(starts), len(ends))}번 (3 N 이상):")
    worst = 0.0
    for k, (a, b) in enumerate(zip(starts, ends)):
        if b - a < 0.2:
            continue
        sel = (Q[:, 0] >= a) & (Q[:, 0] <= b)
        if not sel.any():
            continue
        dq = Q[sel, 1:] - q0
        d1, d2 = np.abs(dq).max(axis=0)
        fmax = fmag[(W[:, 0] >= a) & (W[:, 0] <= b)].max()
        shift180 = math.radians(d1) * (180 - J1_MM) + math.radians(d2) * (180 - J2_MM)
        shift212 = math.radians(d1) * (212 - J1_MM) + math.radians(d2) * (212 - J2_MM)
        worst = max(worst, shift212)
        print(f"  {k + 1:2d}: 최대 {fmax:5.1f} N, 관절 밀림 ID4 {d1:.2f}° ID3 {d2:.2f}° → 손끝 이동 180 mm {shift180:.1f} mm,"
              f" 212 mm {shift212:.1f} mm")
    print(f"\n가장 큰 손끝 이동: {worst:.1f} mm (1 tick = 0.088°)")


if __name__ == "__main__":
    main()
