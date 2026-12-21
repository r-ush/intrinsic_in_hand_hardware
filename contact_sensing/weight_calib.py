#!/usr/bin/env python3
"""Moment/force calibration of one hand sensor with a weight resting on the finger (runs alongside the hand launch).

A round weight rests on the finger alone, its centre over the first screw of the DIP motor (link1, about 118 mm
from the sensor's tool face; --z-mm if elsewhere). Its weight then acts along the vertical through its centre:
force = m g, lever = that distance, which gives both the force and the moment gains. If the weight also leans on
something else (other finger, plate), pass --partial: only the moment/force ratio (the lever, which sets the
contact point) is calibrated then. Three poses of the hand:
    x   : as it stands now (sensor -x up)   -> the weight pulls along sensor +x: gives Fx and My gains
    -y  : turned so sensor -y faces the floor -> pulls along -y: Fy and Mx
    +y  : turned so sensor +y faces the floor -> pulls along +y: Fy and Mx
In every pose: first without the weight (Enter), then with it (Enter); the difference is the weight alone,
so the finger's own weight in the new pose drops out. The result goes to hand_part/sensor_calib.json, which the
running hand contact node reloads within 2 s.
    python3 weight_calib.py                       # right sensor (can1), 1 kg, all three poses
    python3 weight_calib.py --side left
    python3 weight_calib.py --poses x             # only some poses (earlier ones are kept in the raw file)
    python3 weight_calib.py --z-mm 118            # screw distance from the tool face along the finger
Second height (separates the moment gain from an offset of the sensor's moment origin, which otherwise makes
points near the sensor wrong): put the weight on a link1 spot, e.g. the screw at 119 mm, pose x only:
    python3 weight_calib.py --side right --mass 1.5 --z-mm 119 --poses x --extra
A pen press at a known spot also works as a second height (only for the moments; its force size is unknown):
take press N from the newest contact log (pushed from above, i.e. along sensor +x) at Z mm from the sensor face:
    python3 weight_calib.py --side right --add-press 16 39.1
Recompute from the saved raw file without measuring:  python3 weight_calib.py --side right --refit [--partial]
"""
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import WrenchStamped
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

HERE = Path(__file__).resolve().parent
HAND = HERE.parent / "hand_part"
G = 9.80665
ORIGIN_MM = 9.25  # sensor moment origin below the tool face
PIVOT1_MM = 39.5  # PIP axis from the sensor face (new adapter, CAD-checked 2026-11-25)
POSES = {"x": ("지금 자세 그대로 (센서 -x 위)", np.array([1.0, 0.0, 0.0])),
         "-y": ("센서 -y 쪽이 바닥을 보게 손 전체를 돌림", np.array([0.0, -1.0, 0.0])),
         "+y": ("센서 +y 쪽이 바닥을 보게 손 전체를 돌림", np.array([0.0, 1.0, 0.0]))}
TOPIC = {"left": "/aft200/wrench", "right": "/aft200_2/wrench"}
PIP_ID = {"left": 2, "right": 4}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", choices=("left", "right"), default="right")
    ap.add_argument("--mass", type=float, default=1.0, help="kg")
    ap.add_argument("--z-mm", type=float, default=191.375, help="screw from the tool face along the finger (mm)")
    ap.add_argument("--poses", nargs="+", choices=list(POSES), default=list(POSES))
    ap.add_argument("--partial", action="store_true",
                    help="the weight also rests on something else: calibrate only the lever (moment/force ratio)")
    ap.add_argument("--refit", action="store_true", help="no measuring: recompute from the saved raw file")
    ap.add_argument("--add-press", nargs=2, metavar=("PRESS", "Z_MM"),
                    help="add press PRESS of the newest hand_contact log as a known-height record and refit")
    ap.add_argument("--extra", action="store_true",
                    help="extra measurement at another height (kept next to the main poses, key pose@z)")
    args = ap.parse_args()
    weight = args.mass * G
    raw_path = HAND / f"weight_calib_raw_{args.side}.json"
    if args.add_press:
        add_press(args.side, raw_path, int(args.add_press[0]), float(args.add_press[1]))
        args.refit = True
    if args.refit:
        if not raw_path.exists():
            raise SystemExit(f"{raw_path} 없음: 먼저 측정하세요")
        store = json.loads(raw_path.read_text())
        if "--z-mm" in " ".join(__import__("sys").argv):  # new distance for all saved poses
            for key, rec in store.items():
                if "@" in key:  # extra heights keep their own distance
                    continue
                pip = math.radians(rec.get("pip_deg", 0.0))
                rec["r_z_mm"] = round(ORIGIN_MM + PIVOT1_MM + (args.z_mm - PIVOT1_MM) * math.cos(pip), 2)
            raw_path.write_text(json.dumps(store, indent=1), encoding="utf-8")
        fit(args.side, store, not args.partial)
        return

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("weight_calib")
    raw, joints = [], {}
    node.create_subscription(WrenchStamped, TOPIC[args.side], lambda m: raw.append(
        [m.wrench.force.x, m.wrench.force.y, m.wrench.force.z, m.wrench.torque.x, m.wrench.torque.y,
         m.wrench.torque.z]), 2000)
    node.create_subscription(JointState, "/hand/joint_states", lambda m: joints.update(
        {n: math.degrees(p) for n, p in zip(m.name, m.position)}), 10)

    def record(sec):
        raw.clear()
        t0 = time.time()
        while time.time() - t0 < sec:
            rclpy.spin_once(node, timeout_sec=0.02)
        if len(raw) < 100:
            raise SystemExit(f"{TOPIC[args.side]} 가 안 들어옵니다 (launch part:=hand 실행 중인지 확인)")
        a = np.array(raw)
        return a.mean(axis=0), a[:, :3].std(axis=0).max()

    store = json.loads(raw_path.read_text()) if raw_path.exists() else {}
    print(f"{args.side} 센서 ({TOPIC[args.side]}), 무게 {args.mass} kg = {weight:.2f} N, "
          f"나사 위치: 센서 면에서 {args.z_mm:.0f} mm. 손가락은 곧게 편 상태로.")
    for pose in args.poses:
        text, g_dir = POSES[pose]
        print(f"\n[{pose}] {text}")
        input("  무게추를 빼고, 손을 고정한 뒤 Enter (2초) ")
        base, n0 = record(2.0)
        input(f"  무게추 중심을 센서 면에서 {args.z_mm:.0f} mm 지점에 맞춰 손가락 위에만 올리고(다른 데 닿지 않게), "
              f"멈추면 Enter (3초) ")
        loaded, n1 = record(3.0)
        d = loaded - base
        pip = joints.get(f"id{PIP_ID[args.side]}", 0.0)
        r_z = ORIGIN_MM + PIVOT1_MM + (args.z_mm - PIVOT1_MM) * math.cos(math.radians(pip))
        print(f"  측정 F {np.round(d[:3], 2).tolist()} N, M {np.round(d[3:], 3).tolist()} Nm "
              f"(흔들림 {max(n0, n1):.2f} N, PIP {pip:+.1f}°)")
        axis = int(np.argmax(np.abs(g_dir)))
        if np.sign(d[axis]) != np.sign(g_dir[axis]) or abs(d[axis]) < 0.5 * weight:
            print(f"  !! 무게 방향이 예상({pose})과 다릅니다: 자세나 방향을 확인하고 이 자세를 다시 하세요")
        if abs(pip) > 3:
            print("  !! PIP가 3° 넘게 굽어 있습니다: 손가락을 곧게 하고 다시 하는 게 좋습니다")
        store[f"{pose}@{args.z_mm:.0f}" if args.extra else pose] = {"delta": d.round(5).tolist(), "r_z_mm": round(r_z, 2), "mass_kg": args.mass,
                       "pip_deg": round(pip, 2), "time": time.ctime()}
        raw_path.write_text(json.dumps(store, indent=1), encoding="utf-8")
    rclpy.try_shutdown()
    fit(args.side, store, not args.partial)


def add_press(side, raw_path, press, z_mm):
    """Settled wrench of one logged press, undone back to the raw (tared) sensor reading with the calibration
    that was active then (the log stores corrected values; the calibration is the current sensor_calib.json)."""
    import glob
    import pandas as pd
    log = sorted(glob.glob(str(HERE / "logs" / "hand_contact_*.csv")))[-1]
    d = pd.read_csv(log)
    g = d[(d.press == press) & (d.side == side)]
    if g.empty:
        raise SystemExit(f"{Path(log).name} 에 {side} 누름 {press} 가 없습니다")
    s = g[g.F_N >= 0.6 * g.F_N.max()]
    w = s[["Fx_s", "Fy_s", "Fz_s", "Mx_s", "My_s", "Mz_s"]].median().values
    c = json.loads((HAND / "sensor_calib.json").read_text())[side]
    a = np.array(c.get("force_matrix", np.diag(c["force_gain"])))
    f_raw = np.linalg.solve(a, w[:3])
    m_raw = (w[3:] - c.get("moment_offset_z_m", 0.0) * np.cross([0.0, 0.0, 1.0], w[:3])) / np.array(c["moment_gain"])
    store = json.loads(raw_path.read_text())
    store[f"press{press}@{z_mm:.0f}"] = {"delta": np.round(np.r_[f_raw, m_raw], 5).tolist(),
                                         "r_z_mm": round(z_mm + ORIGIN_MM, 2), "press": True, "log": Path(log).name}
    raw_path.write_text(json.dumps(store, indent=1), encoding="utf-8")
    print(f"{Path(log).name} 누름 {press} ({side}, |F| {np.linalg.norm(w[:3]):.1f} N)를 {z_mm:.1f} mm 기준점으로 추가")


def fit(side, store, full_weight=True):
    """Gains from the full 3D wrench (the hand need not be turned exactly: a tilted pose only tilts the force).
    Force gain = m g / |F|. Moment gain = true / measured distance (from the moment origin, along the finger)
    at which the force line crosses the finger's centre line: scaling the moments scales that distance."""
    gains = {"force": {}, "moment": {}}
    rows = []
    for key, rec in store.items():
        if rec.get("press"):
            continue
        pose = key.split("@")[0]
        d = np.array(rec["delta"])
        w = rec["mass_kg"] * G
        f, m = d[:3], d[3:]
        r0 = np.cross(f, m) / (f @ f)
        u = f / np.linalg.norm(f)
        t = -(r0[0] * u[0] + r0[1] * u[1]) / (u[0] ** 2 + u[1] ** 2)
        cross = r0 + t * u  # point of the force line nearest the finger's centre line (sensor z axis)
        lever = cross[2] * 1000
        r = rec["r_z_mm"] / 1000
        fa = 0 if pose == "x" else 1  # force axis the weight mostly loads
        ma = 1 if pose == "x" else 0  # moment axis it mostly loads
        share = float(np.linalg.norm(f) / w)
        f_gain = 1 / share if full_weight else 1.0
        gains["force"].setdefault(fa, []).append(f_gain)
        if "@" not in key:
            gains["moment"].setdefault(ma, []).append(r * 1000 / lever * f_gain)
        tilt = math.degrees(math.asin(min(abs(u[2]), 1.0)))
        rows.append(f"  [{key:>6}] |F| {np.linalg.norm(f):5.2f} N (무게의 {share * 100:3.0f}%), 기울기 {tilt:4.1f}°, "
                    f"힘선이 손가락 중심 지나는 곳 {lever - ORIGIN_MM:5.1f} mm (무게추 {r * 1000 - ORIGIN_MM:5.1f} mm, "
                    f"센서 면 기준), 중심에서 {np.hypot(cross[0], cross[1]) * 1000:4.1f} mm")
        if full_weight and not 0.8 < share < 1.25:
            rows.append(f"       !! 힘이 무게의 {share * 100:.0f}%: 무게추가 다른 곳에도 닿았으면 --partial, 아니면 센서 힘 크기 이상")
        if lever - ORIGIN_MM > 245:
            rows.append("       !! 손가락 끝(약 242 mm)보다 멉니다: 무게추가 끝에 기댔거나 센서 모멘트 이상")
    print("\n결과:")
    print("\n".join(rows))
    fg = [float(np.mean(gains["force"].get(k, [1.0]))) for k in (0, 1)] + [1.0]
    mg = [float(np.mean(gains["moment"].get(k, [1.0]))) for k in (0, 1)] + [1.0]
    print(f"  힘 게인 Fx {fg[0]:.3f} Fy {fg[1]:.3f} / 모멘트 게인 Mx {mg[0]:.3f} My {mg[1]:.3f}  (1.000 = 보정 없음)"
          + ("" if full_weight else "  (--partial: 힘 크기는 보정 안 함)"))
    if len(gains["moment"].get(0, [])) == 2 and False:
        a, b = gains["moment"][0]
        print(f"  Mx: -y / +y 자세 게인 {a:.3f} / {b:.3f} (10% 넘게 다르면 무게추 위치가 달랐던 것: 다시)")
    entry = {"force_gain": [round(g, 4) for g in fg], "moment_gain": [round(g, 4) for g in mg]}
    if full_weight and len(store) >= 2:
        entry = fit_matrix(store)
    path = HAND / "sensor_calib.json"
    calib = json.loads(path.read_text()) if path.exists() else {}
    calib[side] = {**entry, "poses": sorted(store), "made": time.ctime()}
    path.write_text(json.dumps(calib, indent=1), encoding="utf-8")
    print(f"\n저장: {path} → 실행 중인 hand_contact 노드가 2초 안에 적용합니다. 끄려면 이 파일에서 {side} 항목을 지우세요.")


def fit_matrix(store):
    """Force crosstalk too: in every pose the weight pulls exactly along that pose's axis (hand level: x pose
    standing on the table, -y/+y lying on its side), so the reading F_meas should be (m g) * axis.
    Force: F_true = A F_meas with A as close to identity as the data allow (min-norm change; the finger axis z
    is not loaded by any pose and stays as it is).
    Moments: M_true = g * M_meas + dz * (z x F_true): a gain per axis and, when the weight was put at two
    heights, an offset dz of the sensor's moment origin along the finger (shared by both axes)."""
    wkeys = [k for k in store if not store[k].get("press")]
    meas = np.array([store[k]["delta"][:3] for k in wkeys]).T
    true = np.array([POSES[k.split("@")[0]][1] * store[k]["mass_kg"] * G for k in wkeys]).T
    a = np.eye(3)
    a[:, :2] = np.eye(3)[:, :2] + (true - meas) @ np.linalg.pinv(meas[:2], rcond=0.05)
    # pen presses: true force = corrected measured force (its size is not known otherwise)
    keys = wkeys + [k for k in store if store[k].get("press")]
    extra = [a @ np.array(store[k]["delta"][:3]) for k in keys[len(wkeys):]]
    if extra:
        true = np.column_stack([true] + extra)
    meas = np.array([store[k]["delta"][:3] for k in keys]).T
    # moments: unknowns g_x, g_y, dz; one equation per record (its loaded moment axis)
    rows, rhs, heights = [], [], {0: set(), 1: set()}
    for k, col in zip(keys, true.T):
        pose, rec = k.split("@")[0], store[k]
        d = np.array(rec["delta"])
        ma = int(np.argmax(np.abs(col[:2]))) ^ 1  # force along x loads My (1), along y loads Mx (0)
        m_true = np.cross([0.0, 0.0, rec["r_z_mm"] / 1000], col)
        zxf = np.cross([0.0, 0.0, 1.0], col)
        row = [0.0, 0.0, zxf[ma]]
        row[ma] = d[3 + ma]
        rows.append(row)
        rhs.append(m_true[ma])
        heights[ma].add(round(rec["r_z_mm"]))
    rows, rhs = np.array(rows), np.array(rhs)
    two_heights = any(max(h) - min(h) > 30 for h in heights.values() if h)
    if two_heights:
        sol = np.linalg.lstsq(rows, rhs, rcond=None)[0]
    else:
        sol = np.r_[np.linalg.lstsq(rows[:, :2], rhs, rcond=None)[0], 0.0]
    mg = [float(sol[0]) if heights[0] else 1.0, float(sol[1]) if heights[1] else 1.0, 1.0]
    dz = float(sol[2])
    print("\n힘 보정 행렬 (축 사이 섞임 포함, 손이 각 자세에서 수평이었다고 가정):")
    for row in a:
        print("   [" + "  ".join(f"{v:+.3f}" for v in row) + "]")
    print(f"  모멘트 게인 Mx {mg[0]:.3f} My {mg[1]:.3f}, 모멘트 원점 보정 {dz * 1000:+.1f} mm"
          + ("" if two_heights else " (높이 한 곳뿐: 원점 보정 못 함 → --extra 로 다른 높이 측정 권장)"))
    print("  보정 후 각 측정의 힘선 높이 (센서 면 기준):")
    for k, f_m in zip(keys, meas.T):
        d = np.array(store[k]["delta"])
        f = a @ f_m
        m = d[3:] * np.array(mg) + dz * np.cross([0.0, 0.0, 1.0], f)
        r0 = np.cross(f, m) / (f @ f)
        u = f / np.linalg.norm(f)
        t = -(r0[0] * u[0] + r0[1] * u[1]) / (u[0] ** 2 + u[1] ** 2)
        z = (r0 + t * u)[2] * 1000 - ORIGIN_MM
        print(f"    [{k:>6}] {z:6.1f} mm (실제 {store[k]['r_z_mm'] - ORIGIN_MM:6.1f}), |F| {np.linalg.norm(f):5.2f} N")
    return {"force_matrix": np.round(a, 4).tolist(), "force_gain": np.round(np.diag(a), 4).tolist(),
            "moment_gain": [round(g, 4) for g in mg], "moment_offset_z_m": round(dz, 5)}


if __name__ == "__main__":
    main()
