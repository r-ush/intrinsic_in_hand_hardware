"""ROS-free copy of finger_link_poses() / axis_angle() from contact_sensing/hand_display_node.py.

hand_display_node.py imports rclpy at the top, so it cannot be imported without ROS 2. These two functions are
copied unchanged so the link poses can be computed offline (replay, tests). Keep them identical to the originals.

    import json
    from finger_kinematics import finger_link_poses
    cfg = json.load(open("hand_part/hand.json"))
    poses = finger_link_poses(cfg["fingers"]["left"], {1: 0.0, 2: 10.0})   # motor id -> deg
    # poses = [("left_link1", R1, t1), ("left_link2", R2, t2)]: x_now = R @ x_mesh + t (world frame, m)
"""
import math

import numpy as np


def axis_angle(axis, angle):
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def finger_link_poses(f, joint_deg):
    """[(link name, R, t)] of one finger (hand.json "fingers" entry): x_now = R x_cad + t.
    joint_deg: motor id -> degrees (0 = straight); a missing id keeps the CAD angle."""
    out = []
    axis = np.array(f["axis_world"])
    rot, trans = np.eye(3), np.zeros(3)
    for k, (link, mid) in enumerate(zip(f["links"], f["motor_ids"])):
        q = joint_deg.get(mid)
        delta = 0.0 if q is None else math.radians(q - f["cad_deg"][k])
        pivot = np.array(f["pivots_world_m"][k])
        r = axis_angle(axis, delta)
        # pivot of this joint moves with the previous links: rotate about its current position
        pivot_now = rot @ pivot + trans
        rot, trans = r @ rot, r @ (trans - pivot_now) + pivot_now
        out.append((link, rot.copy(), trans.copy()))
    return out
