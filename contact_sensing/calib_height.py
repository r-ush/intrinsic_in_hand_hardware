#!/usr/bin/env python3
"""Height calibration for part:=finger: torque gain and moment-origin height from two known points.

Run while the finger launch is running (finger held straight, q = 0, 0):
    python3 calib_height.py            # shows the result
    python3 calib_height.py --save     # also writes torque_gain and moment_offset_z_m (the part is never moved) into contact_config.json

Landmarks: the centre screw of the ID4 horn (lower motor, joint1 axis) and of the ID3 horn (upper motor, joint2 axis). Push the screw
head straight in, along the horn axis (sensor X), 5-15 N, with a pen or a hex key; either side (horn or idler)
works. The force line then lies on the joint axis, whose height is known from the CAD.

Model (horizontal push): computed height h = -M_y/F etc. from the raw wrench, true height = gain * h + z0.
gain corrects the sensor's torque scale, z0 the height of its moment origin. Heights are in sensor axes
(origin assumed 9.25 mm below the mating face). With the gain, contact heights stop drifting with height.
"""
import argparse
import json
import math
import re
import sys
import time
import types
from pathlib import Path

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from contact_estimator import load_config, rotation_sensor_from_part  # noqa: E402

PRESS_SECONDS = 5.0
MIN_FORCE_N = 4.0
MAX_VERTICAL = 0.35  # |Fz| / |F|: only near-horizontal pushes


def axis_angle(axis, angle):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def landmark_heights(cfg, joint_deg):
    """Joint-axis heights (m, sensor axes) for the current joint angles, same kinematics as contact_node."""
    rot = rotation_sensor_from_part(cfg)
    p = np.asarray(cfg["p_sensor_to_part_m"], float)
    spec = json.loads(Path(cfg["kinematics"]).read_text(encoding="utf-8"))["kinematics"]
    r_acc, t_acc, out = np.eye(3), np.zeros(3), []
    for k, j in enumerate(spec["joints"]):
        axis, pivot = np.array(j["axis_part"]), np.array(j["point_part_m"])
        point = rot @ (r_acc @ pivot + t_acc) + p  # this joint is carried by the previous groups
        out.append((j["name"], point, rot @ (r_acc @ axis)))
        r = axis_angle(axis, math.radians(joint_deg[k] - j["cad_angle_deg"]))
        r_acc, t_acc = r_acc @ r, r_acc @ (pivot - r @ pivot) + t_acc
    return out


class Probe:
    def __init__(self, sign):
        self.node = rclpy.create_node("calib_height")
        self.sign = sign
        self.raw = []
        self.joints = None
        self.node.create_subscription(WrenchStamped, "/aft200/wrench", self.on_wrench, 2000)
        self.node.create_subscription(JointState, "/finger/joint_states", self.on_joints, 10)

    def on_wrench(self, m):
        f, t = m.wrench.force, m.wrench.torque
        self.raw.append([f.x, f.y, f.z, t.x, t.y, t.z])

    def on_joints(self, m):
        self.joints = [math.degrees(a) for a in m.position]

    def collect(self, seconds):
        self.raw = []
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return np.array(self.raw) * self.sign


def press_terms(samples, offset):
    """Per near-horizontal sample: a = Fx My/|F|^2, b = -Fy Mx/|F|^2, c = (Fx^2+Fy^2)/|F|^2.
    Height of the force line = gy*a + gx*b + z0*c (gx, gy: Mx, My gains; z0: moment-origin offset)."""
    w = samples - offset
    f, m = w[:, :3], w[:, 3:]
    fn = np.linalg.norm(f, axis=1)
    ok = (fn > MIN_FORCE_N) & (np.abs(f[:, 2]) < MAX_VERTICAL * fn)
    f, m, n2 = f[ok], m[ok], fn[ok] ** 2
    terms = np.c_[f[:, 0] * m[:, 1] / n2, -f[:, 1] * m[:, 0] / n2, (f[:, 0] ** 2 + f[:, 1] ** 2) / n2]
    return terms, f, fn[ok]

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--repeats", type=int, default=4, help="presses per landmark (faces X, -X, Y, -Y in turn)")
    ap.add_argument("--points", type=float, nargs="*", default=[75.7, 115.9, 150.0, 178.0, 209.587],
                    help="heights (mm) above the sensor top face of the points to press, measured with a ruler; "
                         "empty = CAD joint axes")
    ap.add_argument("--per-direction", action="store_true",
                    help="also save the per-direction height fix (off: it made live presses worse, 2026-11-20)")
    ap.add_argument("--extra", type=float, default=30.0,
                    help="seconds of free presses recorded at the end (problem spots), 0 = skip")
    ap.add_argument("--dump", default=str(HERE / "calib_height_raw.npz"), help="raw samples of every press")
    args = ap.parse_args()
    raw_presses = []
    cfg_path = HERE / "contact_config.json"
    cfg = load_config(cfg_path, "finger")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C works during input()
    probe = Probe(cfg["wrench_sign"])
    print("손을 떼세요: 2초 영점 ...")
    base = probe.collect(2.0)
    if len(base) < 100:
        raise SystemExit("/aft200/wrench 가 안 들어옵니다. launch(part:=finger)를 먼저 실행하세요.")
    offset = base.mean(axis=0)
    if probe.joints is None:
        raise SystemExit("/finger/joint_states 가 안 들어옵니다 (launch의 모터 노드 확인).")
    top = float(cfg["p_sensor_to_part_m"][2])
    if args.points:
        labels = {75.7: "ID4 모터가 끝나는 높이", 115.9: "육각나사 연결부가 끝나는 높이",
                  150.0: "ID3 혼 중심 높이", 178.0: "ID3 넘어 손끝 부품이 시작하는 높이", 209.587: "손끝 두번째 구멍 높이"}
        marks = [(labels.get(h, f"{h:g} mm 지점"), np.array([0.0, 0.0, top + h / 1000]), None) for h in args.points]
    else:
        marks = landmark_heights(cfg, probe.joints)
    print(f"관절각 {[round(a, 1) for a in probe.joints]}°")

    rows, data = [], []  # median terms per press; (true, raw height, direction)
    names = {"joint1": "ID4(아래 모터) 혼 중심 나사 (관절1 축)", "joint2": "ID3(위 모터) 혼 중심 나사 (관절2 축)"}
    for name, point, axis in marks:
        typed = input(f"\n[{names.get(name, name)}] 자로 잰 높이(센서 윗면부터, mm)를 입력하세요. "
                      f"Enter = 모형 값 {(point[2] - top) * 1000:.1f} > ").strip()
        if typed:
            point = np.array([0.0, 0.0, top + float(typed) / 1000])
        for rep in range(args.repeats):
            how = ["X쪽 면을", "-X쪽 면을", "Y쪽 면을", "-Y쪽 면을"][rep % 4] + " 그 면에 수직으로"
            input(f"\n[{names.get(name, name)} {rep + 1}/{args.repeats}] 센서 윗면에서 {(point[2] - top) * 1000:.1f} mm. "
                  f"{how} 수평하게 5~15 N → Enter 후 {PRESS_SECONDS:.0f}초 안에 누르고 떼기 ")
            for attempt in range(2):
                samples = probe.collect(PRESS_SECONDS)
                raw_presses.append((point[2], rep, samples - offset))
                terms, f, fn = press_terms(samples, offset)
                if len(terms) >= 50:
                    break
                print(f"  수평으로 {MIN_FORCE_N} N 이상 누른 구간이 짧습니다 ({len(terms)}개)." + (" 다시 합니다." if not attempt else " 건너뜀"))
                if not attempt:
                    input("  Enter ")
            if len(terms) < 50:
                continue
            med = np.median(terms, axis=0)
            fdir = np.median(f[:, :2] / fn[:, None], axis=0)
            ang = math.degrees(math.atan2(fdir[1], fdir[0]))
            hraw = med[0] + med[1]
            print(f"  힘 방향 {ang:+.0f}° (0 = 센서 +X, 90 = +Y), 계산 {(hraw - top) * 1000:.1f} mm / 실제 "
                  f"{(point[2] - top) * 1000:.1f} mm, 샘플 {len(terms)}, 최대 {fn.max():.1f} N")
            rows.append(med)
            data.append((point[2], hraw, ang))
    extra = np.zeros((0, 6))
    if args.extra > 0:
        input(f"\n[추가 기록 {args.extra:.0f}초] 문제 되는 곳(-X쪽 ID3 위, -X쪽 손끝, 위에서 누르기 등)을 "
              f"한 곳씩 2~3초 눌렀다 떼기를 반복하세요. 누른 곳은 메모해 두세요. Enter → 시작 ")
        extra = probe.collect(args.extra) - offset
        print("  기록 끝")
    rclpy.try_shutdown()
    np.savez(args.dump, offset=offset, base=base, extra=extra, joints=probe.joints, true_z=[r[0] for r in raw_presses], rep=[r[1] for r in raw_presses],
             **{f"press{k}": r[2] for k, r in enumerate(raw_presses)})
    print(f"\n원본 데이터 저장: {args.dump}")

    if len({round(d[0], 4) for d in data}) < 2:
        raise SystemExit("두 높이 이상 측정되어야 합니다.")
    # Sensor model: F_true = F - C M (C: 2x3 for Fx, Fy), moment origin raised by z0. Fitted on the presses;
    # a press that fits far worse than the rest (bad press) is dropped, at most 2.
    from scipy.optimize import least_squares
    presses = []
    for z, rep_k, w in raw_presses:
        fn = np.linalg.norm(w[:, :3], axis=1)
        ok = (fn > MIN_FORCE_N) & (np.abs(w[:, 2]) < MAX_VERTICAL * fn)
        if ok.sum() >= 50:
            f = w[ok]
            ang = math.degrees(math.atan2(np.median(f[:, 1]), np.median(f[:, 0])))
            presses.append((z, ang, f[::5]))

    def line_heights(w, prm):
        z0, c = prm[0], np.reshape(prm[1:7], (2, 3))
        f = w[:, :3].copy()
        m = w[:, 3:]
        f[:, :2] -= m @ c.T
        m = m + z0 * np.c_[-f[:, 1], f[:, 0], np.zeros(len(f))]
        return np.cross(f, m)[:, 2] / np.einsum("ij,ij->i", f, f)

    def fit(use):
        def resid(prm):
            r = [np.median(line_heights(presses[k][2], prm)) - presses[k][0] for k in use]
            return np.concatenate([r, 0.002 * np.asarray(prm[1:])])
        return least_squares(resid, np.zeros(7)).x

    use = list(range(len(presses)))
    dropped = []
    for _ in range(3):
        x = fit(use)
        err = {k: np.median(line_heights(presses[k][2], x)) - presses[k][0] for k in use}
        worst = max(err, key=lambda k: abs(err[k]))
        if abs(err[worst]) > 0.012 and len(use) > 8 and len(dropped) < 2:
            use.remove(worst)
            dropped.append(worst)
        else:
            break
    print(f"\n결과: Fx<-(Mx,My,Mz) {np.round(x[1:4], 3)}, Fy<-(Mx,My,Mz) {np.round(x[4:7], 3)} 1/m, 원점 {x[0] * 1000:+.1f} mm")
    worst_used = 0.0
    for k, (z, ang, w) in enumerate(presses):
        before = np.median(line_heights(w, np.zeros(7)))
        after = np.median(line_heights(w, x))
        if k in use:
            worst_used = max(worst_used, abs(after - z))
        print(f"  {'제외 ' if k in dropped else '     '}실제 {(z - top) * 1000:6.1f} mm  방향 {ang:+4.0f}°  "
              f"보정 전 {(before - top) * 1000:6.1f}  보정 후 {(after - top) * 1000:6.1f}")
    if dropped:
        print(f"  (다른 누름과 크게 달라서 {len(dropped)}개를 뺐습니다)")
    if worst_used > 0.015 or abs(x[0]) > 0.03 or np.abs(x[1:]).max() > 4:
        raise SystemExit("보정 후에도 15 mm 넘게 틀립니다. 저장하지 않음. 출력을 알려 주세요.")
    # residual per push direction after the shared model: height -> scale * height + offset
    by_dir = {}
    for k in use:
        z, ang, w = presses[k]
        d = int(((round(ang / 90.0) * 90 + 180) % 360) - 180)
        by_dir.setdefault(d, []).append((z, float(np.median(line_heights(w, x)))))
    fix = {}
    for d, pts in sorted(by_dir.items()):
        if len({round(z, 4) for z, _ in pts}) >= 3:
            t, h = np.array(pts).T
            sc, off = np.polyfit(h, t, 1)
            if 0.8 < sc < 1.25 and abs(off) < 0.03:
                fix[str(d)] = [round(float(sc), 4), round(float(off), 5)]
    print("  방향별 추가 보정: " + ", ".join(f"{d}° x{v[0]:.3f} {v[1] * 1000:+.1f}mm" for d, v in fix.items()))
    if args.save:
        cm = [[round(float(v), 4) for v in x[1:4]], [round(float(v), 4) for v in x[4:7]], [0.0, 0.0, 0.0]]
        text = cfg_path.read_text(encoding="utf-8")
        i, j = text.index('    "finger": {'), text.index('    "lshape": {')
        lines = text[i:j].split("\n")
        keys = ('"torque_gain"', '"moment_offset_z_m"', '"height_map_m"', '"force_moment_crosstalk"', '"height_map_dir"',
                '"height_fix_dir"')
        lines = [ln for ln in lines if not ln.strip().startswith(keys)]
        if fix and args.per_direction:
            lines.insert(1, f'      "height_fix_dir": {json.dumps(fix)},')
        lines.insert(1, f'      "force_moment_crosstalk": {json.dumps(cm)},')
        lines.insert(2, f'      "moment_offset_z_m": {x[0]:.5f},')
        text = text[:i] + "\n".join(lines) + text[j:]
        json.loads(text)
        cfg_path.write_text(text, encoding="utf-8")
        print("  저장했습니다(손가락/센서 위치는 그대로). launch를 다시 실행하면 적용됩니다.")

def build_direction_map(raw_presses):
    """Median line height of each good press, grouped by push direction (nearest of 0/90/180/-90 deg)."""
    groups = {}
    rows = []
    for z, _, w in raw_presses:
        fn = np.linalg.norm(w[:, :3], axis=1)
        ok = (fn > MIN_FORCE_N) & (np.abs(w[:, 2]) < MAX_VERTICAL * fn)
        if ok.sum() < 50:
            continue
        f, m = w[ok, :3], w[ok, 3:]
        h = float(np.median(np.cross(f, m)[:, 2] / np.einsum("ij,ij->i", f, f)))
        ang = math.degrees(math.atan2(np.median(f[:, 1]), np.median(f[:, 0])))
        d = int(((round(ang / 90.0) * 90 + 180) % 360) - 180)
        groups.setdefault(d, []).append((float(z), h))
        rows.append((d, float(z), h))
    hmap = {}
    for d, pts in groups.items():
        by_z = {}
        for z, h in pts:
            by_z.setdefault(round(z, 5), []).append(h)
        zs = sorted(by_z)
        if len(zs) >= 2:
            hmap[str(d)] = [[round(float(np.median(by_z[z])), 5) for z in zs], [round(z, 5) for z in zs]]
    return hmap, sorted(rows)


def save_map(cfg_path, hmap):
    text = cfg_path.read_text(encoding="utf-8")
    i, j = text.index('    "finger": {'), text.index('    "lshape": {')
    lines = text[i:j].split("\n")
    keys = ('"torque_gain"', '"moment_offset_z_m"', '"height_map_m"', '"force_moment_crosstalk"', '"height_map_dir"')
    lines = [ln for ln in lines if not ln.strip().startswith(keys)]
    lines.insert(1, f'      "height_map_dir": {json.dumps(hmap)},')
    text = text[:i] + "\n".join(lines) + text[j:]
    json.loads(text)
    cfg_path.write_text(text, encoding="utf-8")

if __name__ == "__main__":
    main()
