#!/usr/bin/env python3
"""Record a press test (weak -> strong) for analyze_press.py. Nothing to copy from the terminal.

Run while contact_demo.launch.py is running:
    python3 record_press.py
Then:
    1. Keep hands off for the first 2 s (baseline / tare).
    2. Press ONE marked point, slowly from very light to strong, hold briefly, release.
       Repeat 3-5 times. Keep the push direction the same each time.
    3. Ctrl+C. The file goes to ~/kotaiho/in_hand_project/data/press_<time>.npz

Saved: raw /aft200/wrench (1000 Hz), /contact/point, the mounted part name and the config used.
"""
import json
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, WrenchStamped
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "data"


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Recorder(Node):
    def __init__(self):
        super().__init__("press_recorder")
        self.wrench = []
        self.points = []
        self.create_subscription(WrenchStamped, "/aft200/wrench", self.on_wrench, 2000)
        self.create_subscription(PointStamped, "/contact/point", self.on_point, 200)
        self.start = time.monotonic()
        self.create_timer(0.5, self.status)

    def on_wrench(self, m):
        f, t = m.wrench.force, m.wrench.torque
        self.wrench.append((stamp_s(m), f.x, f.y, f.z, t.x, t.y, t.z))

    def on_point(self, m):
        self.points.append((stamp_s(m), m.point.x, m.point.y, m.point.z))

    def status(self):
        el = time.monotonic() - self.start
        if not self.wrench:
            print(f"\r{el:5.1f}s  /aft200/wrench 수신 없음 - 센서 노드가 켜져 있는지 확인", end="", flush=True)
            return
        base = np.array(self.wrench[: min(len(self.wrench), 1500)])[:, 1:4].mean(0)
        f = np.linalg.norm(np.array(self.wrench[-1][1:4]) - base)
        hint = "손 떼고 기다리세요 (기준값 측정)" if el < 2.0 else "같은 점을 약하게 -> 세게 눌렀다 떼기 반복, 끝나면 Ctrl+C"
        print(f"\r{el:5.1f}s  samples {len(self.wrench):6d}  |F| {f:5.1f} N  contact pts {len(self.points):5d}  {hint}   ",
              end="", flush=True)

    def mounted_part(self):
        client = self.create_client(GetParameters, "/contact_estimator/get_parameters")
        if not client.wait_for_service(timeout_sec=1.0):
            return ""
        future = client.call_async(GetParameters.Request(names=["part"]))
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if future.result() is None or not future.result().values:
            return ""
        return future.result().values[0].string_value


def main():
    rclpy.init()
    node = Recorder()
    part = node.mounted_part()
    print(f"녹화 시작 (part = {part or '알 수 없음'}). 처음 2초는 손을 떼세요.")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    print()
    if len(node.wrench) < 3000:
        print(f"샘플이 {len(node.wrench)}개뿐이라 저장하지 않습니다 (3초 이상 녹화하세요).")
    else:
        DATA.mkdir(exist_ok=True)
        out = DATA / time.strftime("press_%Y%m%d_%H%M%S.npz")
        cfg_text = (HERE / "contact_config.json").read_text(encoding="utf-8")
        np.savez_compressed(out, wrench=np.array(node.wrench), points=np.array(node.points).reshape(-1, 4),
                            part=part, config=cfg_text)
        dur = node.wrench[-1][0] - node.wrench[0][0]
        print(f"저장: {out}  ({len(node.wrench)} samples, {dur:.1f} s, part={part or '?'})")
        print(f"분석: python3 {HERE / 'analyze_press.py'} {out}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
