#!/usr/bin/env python3
"""Check the AFT200 force scale with a known weight (no pressing by hand).

Hang an object of known mass from the finger (e.g. a bag with a water bottle on a string around the
fingertip, weighed on a kitchen scale), or set it on the top. The measured |dF| should equal m * 9.81.
Works with any launch running (needs /aft200/wrench).
    python3 check_force_scale.py 0.512      # mass in kg
"""
import sys
import time

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import WrenchStamped


def main():
    if len(sys.argv) < 2:
        raise SystemExit("사용법: python3 check_force_scale.py <무게 kg>  (예: 0.512)")
    mass = float(sys.argv[1])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C works during input()
    node = rclpy.create_node("check_force_scale")
    buf = []
    node.create_subscription(WrenchStamped, "/aft200/wrench", lambda m: buf.append(
        [m.wrench.force.x, m.wrench.force.y, m.wrench.force.z, m.wrench.torque.x, m.wrench.torque.y,
         m.wrench.torque.z]), 2000)

    def mean(seconds):
        buf.clear()
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(node, timeout_sec=0.02)
        if len(buf) < 100:
            raise SystemExit("/aft200/wrench 가 안 들어옵니다 (launch 실행 확인)")
        a = np.array(buf)
        return a.mean(axis=0), a[:, :3].std(axis=0)

    results = []
    for k in range(3):
        input(f"\n[{k + 1}/3] 물체를 떼고(아무것도 안 닿게) Enter → 3초 측정 ")
        w0, _ = mean(3.0)
        input("  물체를 걸고(또는 올리고), 흔들림이 멈추면 Enter → 3초 측정 ")
        w1, sd = mean(3.0)
        d = w1 - w0
        f = float(np.linalg.norm(d[:3]))
        results.append(f)
        print(f"  힘 변화 {d[:3].round(3)} N, |dF| {f:.3f} N, 기대값 {mass * 9.81:.3f} N → 비율 {f / (mass * 9.81):.3f}"
              f"  (흔들림 std {sd.round(2)})")
    rclpy.try_shutdown()
    r = np.array(results) / (mass * 9.81)
    print(f"\n힘 배율(측정/실제) 평균 {r.mean():.3f}, 범위 {r.min():.3f}~{r.max():.3f}")
    print("  0.95~1.05: 힘 배율 정상.  0.8 이하 또는 1.2 이상: 힘 배율 문제(높이 계산이 그만큼 틀어짐).")


if __name__ == "__main__":
    main()
