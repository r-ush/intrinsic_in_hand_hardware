#!/usr/bin/env python3
"""Slider window for the two-finger hand: one slider per motor (ID 1..4), raw goal tick.

Range per motor from hand_part/hand_calib.json "tick_range" (default 1024..3072 = 2048 +- 1024); the label shows it
in Dynamixel Wizard degrees (tick * 360 / 4096, 2048 = 180 deg).

Publishes [id, tick, ...] on /hand/goal_ticks (std_msgs/Int32MultiArray); finger_joint_state_node.py (hold mode,
started by the hand launch) clamps and sends them to the motors. RViz follows through /hand/joint_states.
Sliders start at the motors' present ticks, so opening the window does not move anything.

    python3 joint_slider.py              # with the hand launch running
    (or: ros2 launch ... part:=hand slider:=true)
"""
import json
import math
import threading
import tkinter as tk
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32MultiArray

HAND = Path(__file__).resolve().parent.parent / "hand_part"
TICK_PER_DEG = 4096 / 360
TICK_MIN, TICK_MAX, CENTRE = 1024, 3072, 2048
IDS = [1, 2, 3, 4]
LABEL = {1: "ID1 왼쪽 DIP (can0)", 2: "ID2 왼쪽 PIP (can0)", 3: "ID3 오른쪽 DIP (can1)", 4: "ID4 오른쪽 PIP (can1)"}
SEND_HZ = 30.0  # small goal steps while dragging; the motors' move profile smooths between them


class SliderNode(Node):
    def __init__(self):
        super().__init__("hand_joint_slider")
        calib = json.loads((HAND / "hand_calib.json").read_text(encoding="utf-8"))
        self.zero = {i: int(calib["zero"][str(i)]) for i in IDS}
        self.sign = {i: int(calib["sign"][str(i)]) for i in IDS}
        self.range = {i: tuple(int(v) for v in calib.get("tick_range", {}).get(str(i), (TICK_MIN, TICK_MAX))) for i in IDS}
        self.present = {}  # id -> tick (from /hand/joint_states degrees)
        self.pub = self.create_publisher(Int32MultiArray, "/hand/goal_ticks", 10)
        self.create_subscription(JointState, "/hand/joint_states", self.on_joints, 10)

    def on_joints(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name.startswith("id"):
                i = int(name[2:])
                if i in self.zero:
                    self.present[i] = int(round(self.zero[i] + self.sign[i] * math.degrees(pos) * TICK_PER_DEG))

    def send(self, goals):
        msg = Int32MultiArray()
        msg.data = [int(v) for i, t in goals.items() for v in (i, t)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = SliderNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    root = tk.Tk()
    root.title("손 관절 슬라이더 (goal tick)")
    vars_, scales, now_labels = {}, {}, {}
    state = {"dirty": set(), "ready": set()}

    def on_move(i):
        if i in state["ready"]:
            state["dirty"].add(i)

    def wiz(t):  # Dynamixel Wizard degrees
        return t * 360 / 4096

    for row, i in enumerate(IDS):
        lo, hi = node.range[i]
        tk.Label(root, text=f"{LABEL[i]}  {wiz(lo):.0f}~{wiz(hi):.0f}°", width=30, anchor="w").grid(
            row=row, column=0, padx=6, pady=4)
        v = tk.IntVar(value=CENTRE)
        sc = tk.Scale(root, from_=lo, to=hi, orient="horizontal", length=460 * (hi - lo) // 2048, resolution=1,
                      tickinterval=512 if (CENTRE - lo) % 512 == 0 else 0, variable=v,
                      command=lambda _v, i=i: on_move(i), state="disabled")
        # same pixels per tick on every row, shifted so equal ticks line up (2048 = straight in one column)
        sc.grid(row=row, column=1, padx=(6 + 460 * (lo - min(r[0] for r in node.range.values())) // 2048, 6), sticky="w")
        lab = tk.Label(root, text="현재 -", width=26, anchor="w")
        lab.grid(row=row, column=2, padx=6)
        vars_[i], scales[i], now_labels[i] = v, sc, lab

    status = tk.Label(root, text="모터 위치 기다리는 중 (/hand/joint_states)...", anchor="w")
    status.grid(row=len(IDS), column=0, columnspan=3, sticky="w", padx=6)

    def to_present():
        for i in IDS:
            if i in node.present:
                vars_[i].set(min(max(node.present[i], node.range[i][0]), node.range[i][1]))
                state["dirty"].add(i)

    def to_centre():
        for i in state["ready"]:
            vars_[i].set(CENTRE)
            state["dirty"].add(i)

    buttons = tk.Frame(root)
    buttons.grid(row=len(IDS) + 1, column=0, columnspan=3, pady=6)
    tk.Button(buttons, text="모두 2048 (곧게)", command=to_centre).pack(side="left", padx=6)
    tk.Button(buttons, text="지금 위치에 멈춤", command=to_present).pack(side="left", padx=6)

    def tick():
        for i in IDS:  # enable a slider once its motor reported, starting at its present tick (no jump)
            if i not in state["ready"] and i in node.present:
                vars_[i].set(min(max(node.present[i], node.range[i][0]), node.range[i][1]))
                scales[i].configure(state="normal")
                state["ready"].add(i)
            if i in node.present:
                deg = (node.present[i] - node.zero[i]) * node.sign[i] / TICK_PER_DEG
                now_labels[i].configure(text=f"현재 {node.present[i]} ({wiz(node.present[i]):.0f}°, 관절 {deg:+.0f}°)")
        if state["ready"]:
            missing = [i for i in IDS if i not in state["ready"]]
            status.configure(text="연결된 모터: " + ", ".join(f"ID{i}" for i in sorted(state["ready"]))
                             + (f"   (응답 없음: {missing})" if missing else ""))
        if state["dirty"]:
            node.send({i: vars_[i].get() for i in state["dirty"]})
            state["dirty"].clear()
        root.after(int(1000 / SEND_HZ), tick)

    root.after(100, tick)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
