#!/usr/bin/env python3
"""Measure how far the particle filter's contact point and force are from the truth, one press at a time.

Needs the robot (team launch) and the particle filter (cff.launch.py position_min_N:=2) running. Then:
    python3 measure_error.py --side left                       # inner side face, straight finger, 24 presses
    python3 measure_error.py --side left --pose grasp          # the same points, finger bent by hand with the sliders
    python3 measure_error.py --side left --face top            # top face, 12 presses
    python3 measure_error.py --side left --weight 500          # force: a 500 g weight on the face that looks up
    python3 measure_error.py --report                          # results so far + error_model.json (no robot needed)
Stop any time with q; the next run goes on with the points that are left. --new starts that set again (the old file is
kept under another name).

Listens to /hand/<side>/cff_point, /hand/<side>/cff_force, /hand/joint_states. Sends /hand/tare (zero of the sensors) and
the target ball on /hand/cff_markers. Never sends anything to the motors. Writes only to $PWD/jyahn/cff/error/.

Directions (of the fingertip link, they turn with it): length + = towards the fingertip, height + = up,
across + = from the left finger's side to the right finger's side (world +y when straight).
"""
import sys

sys.dont_write_bytecode = True  # no __pycache__ in the team's folders

import argparse  # noqa: E402
import csv  # noqa: E402
import json  # noqa: E402
import math  # noqa: E402
import threading  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
HAND = HERE.parent / "mujoco_robot" / "robotmeshes"
OUT = HERE / "error"
sys.path.insert(0, str(HERE))
from finger_kinematics import finger_link_poses  # noqa: E402

LENGTHS, HEIGHTS = (10, 20, 35, 50), (10, 20, 30)  # side face: mm from the fingertip end, mm from the lower face
TOP_LENGTHS, TOP_EDGE = (20, 35, 50), 8  # top face: mm from the fingertip end, mm in from each side
FORCES = (3, 6)  # N, only a rough aim: the real force is recorded
SETTLE_S, RECORD_S, MIN_S = 0.7, 3.0, 1.5
TARE_EVERY = 10
G = 9.81
NAMES = {"side": "안쪽 옆면", "top": "윗면", "straight": "곧게 편 자세", "grasp": "굽힌 자세", "left": "왼쪽", "right": "오른쪽"}
FIELDS = ["time", "side", "face", "pose", "length_mm", "height_mm", "aim_N", "F_N", "err_length_mm", "err_across_mm",
          "err_height_mm", "shake_length_mm", "shake_across_mm", "shake_height_mm", "rho", "frames", "missing",
          "Fx_N", "Fy_N", "Fz_N", "id1_deg", "id2_deg", "id3_deg", "id4_deg"]


class Tip:
    """Fingertip link: true position of the points to press, and its axes at the present joint angles."""

    def __init__(self, side):
        self.f = json.loads((HAND / "hand.json").read_text(encoding="utf-8"))["fingers"][side]
        self.inner = 1.0 if side == "left" else -1.0  # world y towards the other finger
        _, self.r0, self.t0 = finger_link_poses(self.f, {m: 0.0 for m in self.f["motor_ids"]})[1]
        with np.load(HAND / self.f["contact_mesh"]) as m:
            tri = m["vertices_m"][m["faces"][m["face_group"] == 2]]
        self.tri = tri @ self.r0.T + self.t0  # straight finger, world
        v = self.tri.reshape(-1, 3)
        self.end = v[:, 0].max()
        body = v[v[:, 0] > self.end - 0.03]  # the printed tip without the metal brackets
        self.low, self.high = body[:, 2].min(), body[:, 2].max()
        self.y_mid, self.half = (body[:, 1].min() + body[:, 1].max()) / 2, np.ptp(body[:, 1]) / 2

    def _outermost(self, start, axis):
        """Last surface hit by a ray from inside the finger: the face that can be pressed from outside."""
        a, e1, e2 = self.tri[:, 0], self.tri[:, 1] - self.tri[:, 0], self.tri[:, 2] - self.tri[:, 0]
        h = np.cross(axis, e2)
        det = (e1 * h).sum(1)
        ok = np.abs(det) > 1e-14
        s = start - a[ok]
        u = (s * h[ok]).sum(1) / det[ok]
        q = np.cross(s, e1[ok])
        v, t = (q @ axis) / det[ok], (e2[ok] * q).sum(1) / det[ok]
        t = t[(u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 0)]
        return start + axis * t.max()

    def point(self, face, length, height):
        """Point on the straight finger (world, m). Top face: height = mm in from the inner (+) or outer (-) side."""
        x = self.end - length / 1000 + 1e-6  # a hair off so the ray does not run along a mesh edge
        if face == "side":
            return self._outermost(np.array([x, self.y_mid, self.low + height / 1000 + 1e-6]), np.array([0, self.inner, 0]))
        y = self.y_mid + self.inner * math.copysign(self.half - abs(height) / 1000, height)
        return self._outermost(np.array([x, y + 1e-6, (self.low + self.high) / 2]), np.array([0, 0, 1.0]))

    def now(self, point, joints):
        """-> the point at these joint angles (world), and the turn from world axes to the link's own axes."""
        _, r, t = finger_link_poses(self.f, joints)[1]
        return r @ (self.r0.T @ (point - self.t0)) + t, self.r0 @ r.T


def plan(face):
    pts = [(a, b) for a in LENGTHS for b in HEIGHTS] if face == "side" else \
        [(a, b) for a in TOP_LENGTHS for b in (TOP_EDGE, -TOP_EDGE)]
    todo = [(a, b, n) for n in FORCES for a, b in pts]
    np.random.default_rng(1).shuffle(todo)  # mixed, so a slow drift does not look like an effect of the place
    return [tuple(int(v) for v in x) for x in todo]


def where(face, length, height):
    if face == "side":
        return f"손가락 끝에서 {length} mm, 아랫면에서 {height} mm"
    return f"손가락 끝에서 {length} mm, {'안쪽' if height > 0 else '바깥쪽'} 가장자리에서 {abs(height)} mm"


def read(path):
    if not path.exists():
        return []
    with open(path, encoding="utf-8") as f:
        return [{k: (v if k in ("time", "side", "face", "pose") else float(v)) for k, v in r.items()} for r in csv.DictReader(f)]


# ---------- measuring ----------
def measure(a):
    import rclpy
    from geometry_msgs.msg import Point, PointStamped, Vector3Stamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Empty
    from visualization_msgs.msg import Marker, MarkerArray

    weight = a.weight is not None
    tip, want = Tip(a.side), plan(a.face)
    OUT.mkdir(exist_ok=True)
    (OUT / "frames").mkdir(exist_ok=True)
    name = f"force_{a.face}_{a.side}" if weight else f"position_{a.face}_{a.side}_{a.pose}"
    path = OUT / f"{name}.csv"
    if a.new and path.exists():
        path.rename(OUT / f"{name}.old_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    rows = read(path)
    if not weight:
        done = {(int(r["length_mm"]), int(r["height_mm"]), int(r["aim_N"])) for r in rows}
        want = [w for w in want if w not in done]
        if not want:
            print("이 묶음은 다 쟀습니다. 결과: python3 measure_error.py --report   (처음부터 다시: --new)")
            return

    rclpy.init()
    node = rclpy.create_node("hand_cff_error")
    lock, joints, frames = threading.Lock(), {}, []
    force = {}

    def on_point(m):
        now = time.monotonic()
        with lock:
            frames.append([now, m.point.x, m.point.y, m.point.z, math.nan, math.nan, math.nan,
                           *[joints.get(i, math.nan) for i in (1, 2, 3, 4)]])
            force["stamp"] = (m.header.stamp.sec, m.header.stamp.nanosec)

    def on_force(m):  # sent right after the point, with the same stamp
        with lock:
            if frames and force.get("stamp") == (m.header.stamp.sec, m.header.stamp.nanosec):
                frames[-1][4:7] = [m.vector.x, m.vector.y, m.vector.z]

    def on_joints(m):
        for n, p in zip(m.name, m.position):
            if n.startswith("id"):
                joints[int(n[2:])] = math.degrees(p)

    node.create_subscription(PointStamped, f"/hand/{a.side}/cff_point", on_point, 50)
    node.create_subscription(Vector3Stamped, f"/hand/{a.side}/cff_force", on_force, 50)
    node.create_subscription(JointState, "/hand/joint_states", on_joints, 10)
    tare_pub = node.create_publisher(Empty, "/hand/tare", 1)
    ball_pub = node.create_publisher(MarkerArray, "/hand/cff_markers", 10)
    target = {"p": None, "recording": False}

    def show():
        m = Marker()
        m.header.frame_id, m.ns, m.id, m.type = "world", "target", 0, Marker.SPHERE
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.006
        m.color.a, m.color.r, m.color.g, m.color.b = 1.0, 1.0, 0.0 if target["recording"] else 0.2, 1.0
        if target["p"] is None or not joints:
            m.action = Marker.DELETE
        else:
            p = tip.now(target["p"], joints)[0]
            m.pose.position = Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
        ball_pub.publish(MarkerArray(markers=[m]))

    node.create_timer(0.1, show)
    spinner = threading.Thread(target=lambda: _spin(rclpy, node), daemon=True)
    spinner.start()

    def pressed():
        with lock:
            return bool(frames) and time.monotonic() - frames[-1][0] < 0.3

    def tare():
        input("  영점을 잡습니다. 손가락에서 손(추)을 떼고 Enter: ")
        tare_pub.publish(Empty())
        time.sleep(2.0)
        if pressed():
            print("  ! 손을 뗐는데도 힘이 잡힙니다. 손가락이 어디에 닿아 있는지 보세요.")

    def record():
        """Wait for a press, let it settle, keep RECORD_S of frames. -> frames or None"""
        if pressed():
            print("  아직 눌려 있습니다. 먼저 손을 떼세요.", flush=True)
            while pressed():
                time.sleep(0.05)
            time.sleep(0.3)
        with lock:
            frames.clear()
        target["recording"], t0 = True, time.monotonic()
        print("  지금 누르세요", flush=True)
        try:
            while not pressed():
                if time.monotonic() - t0 > 15:
                    print("  15초 동안 접촉점이 안 나왔습니다 (2 N 이상으로 눌러야 합니다).")
                    return None
                time.sleep(0.02)
            t1 = time.monotonic()
            print("  기록 중... 그대로 누르고 계세요", flush=True)
            while time.monotonic() - t1 < SETTLE_S + RECORD_S and (pressed() or time.monotonic() - t1 < 0.5):
                time.sleep(0.02)
        finally:
            target["recording"] = False
        with lock:
            got = np.array([x for x in frames if t1 + SETTLE_S <= x[0] <= t1 + SETTLE_S + RECORD_S])
        print("\a  이제 떼세요.")
        if len(got) < 10 or got[-1, 0] - got[0, 0] < MIN_S:
            print("  너무 짧게 눌렀습니다. 다시 해 주세요.")
            return None
        return got

    try:
        t0 = time.monotonic()  # ROS programs need a moment to find each other
        while time.monotonic() - t0 < 10 and not (node.count_publishers(f"/hand/{a.side}/cff_point")
                                                  and all(i in joints for i in tip.f["motor_ids"])):
            time.sleep(0.1)
        time.sleep(0.5)
        if not node.count_publishers(f"/hand/{a.side}/cff_point"):
            print("particle filter가 꺼져 있습니다. 다른 터미널에서 먼저 켜세요:\n"
                  "  ros2 launch $PWD/jyahn/cff/cff.launch.py position_min_N:=2")
            return
        if not all(i in joints for i in tip.f["motor_ids"]):
            print("관절 각도가 안 들어옵니다. 로봇 launch와 모터 USB를 확인하세요.")
            return
        ids = tip.f["motor_ids"]
        if a.pose == "straight":
            while max(abs(joints[i]) for i in ids) > 2:
                print("지금 각도: " + ", ".join(f"ID{i} {joints[i]:+.1f}°" for i in ids))
                if input("손가락을 곧게 펴 주세요 (슬라이더 창의 '모두 2048 (곧게)'). 폈으면 Enter, 그만하려면 q: ").strip() == "q":
                    return
        else:
            print("지금 각도: " + ", ".join(f"ID{i} {joints[i]:+.1f}°" for i in ids))
            if max(abs(joints[i]) for i in ids) < 5:
                print("  ! 아직 거의 곧은 자세입니다. 슬라이더로 peg를 잡을 때처럼 굽혀 주세요.")
            if input("이 자세로 잴까요? 맞으면 Enter, 그만하려면 q: ").strip() == "q":
                return
        print(f"\n{NAMES[a.side]} 손가락, {NAMES[a.face]}, {NAMES[a.pose]}" + (f", 추 {a.weight:g} g = {a.weight * G / 1000:.2f} N"
              if weight else f": 남은 {len(want)}번. RViz의 분홍 공이 누를 점입니다."))
        new_file = not path.exists()
        n, i = 0, 0
        while weight or i < len(want):
            if n % TARE_EVERY == 0 or weight:
                tare()
            if weight:
                length = height = math.nan
                target["p"] = tip.point(a.face, 35, 20 if a.face == "side" else TOP_EDGE)  # a good place for the weight
                aim, ask = a.weight * G / 1000, f"\n[추 {len(rows) + 1}번째] Enter를 누른 뒤 분홍 공 자리에 추를 살살 올리세요 (q 끝): "
            else:
                length, height, aim = want[i]
                target["p"] = tip.point(a.face, length, height)
                ask = (f"\n[{i + 1}/{len(want)}] {where(a.face, length, height)}, 약 {aim} N\n"
                       "  Enter를 누른 뒤 3초 넘게 꾹 누르세요 (s 건너뛰기, q 끝): ")
            key = input(ask).strip().lower()
            if key == "q":
                break
            if key == "s" and not weight:
                i += 1
                continue
            got = record()
            if got is None:
                continue
            turn = float(np.ptp(got[:, 7:11], axis=0).max())
            pts = got[:, 1:4]
            local, loads = [], []
            for x in got:
                p, axes = tip.now(target["p"], dict(zip((1, 2, 3, 4), x[7:11])))
                local.append(axes @ (x[1:4] - p) * 1000)
                loads.append(axes @ x[4:7])
            local, load = np.array(local), np.nanmean(loads, axis=0)
            shake = local - local.mean(0)
            rho = float((shake[1:] * shake[:-1]).sum() / max((shake ** 2).sum(), 1e-12))
            err = local.mean(0) if not weight else np.full(3, math.nan)
            f_n = float(np.mean(np.linalg.norm(np.array(loads), axis=1)))
            span = got[-1, 0] - got[0, 0]
            if weight:
                print(f"  잰 힘 {f_n:.2f} N, 정답 {aim:.2f} N → 오차 {f_n - aim:+.2f} N ({(f_n / aim - 1) * 100:+.0f}%)")
            else:
                second = f"높이 {err[2]:+.1f}" if a.face == "side" else f"좌우 {err[1]:+.1f}"
                print(f"  힘 {f_n:.1f} N | 오차: 길이 {err[0]:+.1f}, {second} mm")
            odd = [t for t, bad in ((f"관절이 {turn:.1f}° 움직임", turn > 1.5), (f"오차가 큼 ({np.linalg.norm(err):.0f} mm): 다른 점을 눌렀나요?",
                                     not weight and np.linalg.norm(err) > 15), (f"누르는 동안 접촉점이 {shake.std(0).max():.0f} mm 흔들림",
                                                                              shake.std(0).max() > 6)) if bad]
            if odd:
                print("  ! " + " / ".join(odd))
            if input("  저장: Enter, 버리고 다시: r : ").strip().lower() == "r":
                continue
            row = [time.strftime("%Y-%m-%d %H:%M:%S"), a.side, a.face, a.pose, length, height, aim, f_n, *err, *shake.std(0), rho,
                   len(got), max(0.0, 1 - len(got) / (span * 30 + 1)), *load, *[float(np.mean(got[:, 7 + k])) for k in range(4)]]
            with open(path, "a", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                if new_file:
                    w.writerow(FIELDS)
                    new_file = False
                w.writerow([round(v, 4) if isinstance(v, float) else v for v in row])
            rows.append(row)
            np.savetxt(OUT / "frames" / f"{name}_{len(rows):03d}_{time.strftime('%Y%m%d_%H%M%S')}.csv",
                       np.c_[got[:, 0] - got[0, 0], pts * 1000, got[:, 4:]], delimiter=",", fmt="%.4f", comments="",
                       header="t_s,x_mm,y_mm,z_mm,Fx_N,Fy_N,Fz_N,id1_deg,id2_deg,id3_deg,id4_deg")
            n, i = n + 1, i + 1
        print(f"\n저장: {path} ({len(rows)}번)\n결과 보기: python3 $PWD/jyahn/cff/measure_error.py --report")
    except (KeyboardInterrupt, EOFError):
        print(f"\n멈췄습니다. 저장된 것: {len(rows)}번. 다시 실행하면 이어서 합니다.")
    finally:
        target["p"] = None
        time.sleep(0.25)  # lets the target ball disappear
        rclpy.try_shutdown()
        spinner.join(2.0)


def _spin(rclpy, node):
    try:
        rclpy.spin(node)
    except Exception:  # noqa: BLE001  shutdown while waiting
        pass


# ---------- results ----------
def stats(rows, second):
    e = np.array([[r["err_length_mm"], r[f"err_{second}_mm"]] for r in rows])
    s = np.array([[r["shake_length_mm"], r[f"shake_{second}_mm"]] for r in rows])
    return e, np.sqrt((s ** 2).mean(0))


def report():
    rows = [r for p in sorted(OUT.glob("position_*.csv")) if ".old_" not in p.name for r in read(p)]
    weights = [r for p in sorted(OUT.glob("force_*.csv")) if ".old_" not in p.name for r in read(p)]
    if not rows and not weights:
        print("아직 잰 것이 없습니다.")
        return
    model = {"note": "length: + towards the fingertip, second axis: height (side face, + up) or across (top face). "
                     "bias once per episode ~ N(mean, cov), shake every frame (30 Hz): s = rho*s + sqrt(1-rho^2)*N(0, sd)"}
    for face in ("side", "top"):
        second, label = ("height", "높이") if face == "side" else ("across", "좌우")
        for side in ("left", "right"):
            part = [r for r in rows if r["face"] == face and r["side"] == side]
            if not part:
                continue
            e, shake = stats(part, second)
            n = len(e)
            print(f"\n■ 위치: {NAMES[side]} 손가락 {NAMES[face]} ({n}번)")
            d = np.linalg.norm(e, axis=1)
            print(f"  거리: 중앙값 {np.median(d):.1f} mm, 가장 큰 값 {d.max():.1f} mm")
            if n < 3:
                print("  평균과 표준편차는 3번부터 계산합니다.")
                continue
            sd, ci = e.std(0, ddof=1), 1.96 * e.std(0, ddof=1) / math.sqrt(n)
            print(f"  {'':12}{'평균(치우침)':>16}{'표준편차':>10}{'떨림':>8}")
            for k, t in enumerate(("길이", label)):
                print(f"  {t:12}{e[:, k].mean():+8.1f} ±{ci[k]:.1f} mm{sd[k]:9.1f} mm{shake[k]:7.1f} mm")
            rho = float(np.mean([r["rho"] for r in part]))
            for title, key, groups in (("힘", "F_N", ((0, 4.5, "4.5 N 미만"), (4.5, 1e9, "4.5 N 이상"))),):
                for lo, hi, t in groups:
                    g = [r for r in part if lo <= r[key] < hi]
                    if len(g) > 2:
                        x, s = stats(g, second)
                        print(f"  {title} {t} ({len(g)}번): 평균 {x[:, 0].mean():+.1f}, {x[:, 1].mean():+.1f} | "
                              f"표준편차 {x[:, 0].std(ddof=1):.1f}, {x[:, 1].std(ddof=1):.1f} | 떨림 {s[0]:.1f}, {s[1]:.1f} mm")
            for pose in ("straight", "grasp"):
                g = [r for r in part if r["pose"] == pose]
                if 2 < len(g) < n:
                    x, _ = stats(g, second)
                    print(f"  {NAMES[pose]} ({len(g)}번): 평균 {x[:, 0].mean():+.1f}, {x[:, 1].mean():+.1f} | "
                          f"표준편차 {x[:, 0].std(ddof=1):.1f}, {x[:, 1].std(ddof=1):.1f} mm")
            for r, x in zip(part, d):
                if x > 15:
                    print(f"  ! {x:.0f} mm 틀린 기록: {where(face, int(r['length_mm']), int(r['height_mm']))}, {r['F_N']:.1f} N ({r['time']})")
            if n < 48 and face == "side":
                print(f"  (아직 {n}/48번: 평균과 표준편차는 더 재면 바뀔 수 있습니다)")
            model[f"{side}_{face}"] = {"presses": n, "axes": ["length", second], "mean_mm": e.mean(0).round(3).tolist(),
                                       "cov_mm2": np.cov(e.T).round(3).tolist(), "shake_sd_mm": shake.round(3).tolist(),
                                       "shake_rho": round(rho, 3), "missing_share": round(float(np.mean([r["missing"] for r in part])), 4)}
    for face in ("side", "top"):
        for side in ("left", "right"):
            part = [r for r in weights if r["face"] == face and r["side"] == side]
            if not part:
                continue
            print(f"\n■ 힘: {NAMES[side]} 손가락 {NAMES[face]} ({len(part)}번)")
            ratio = np.array([r["F_N"] / r["aim_N"] for r in part])
            for aim in sorted({r["aim_N"] for r in part}):
                f = np.array([r["F_N"] for r in part if r["aim_N"] == aim])
                print(f"  정답 {aim:5.2f} N ({len(f)}번): 잰 값 {f.mean():5.2f} N, 오차 {f.mean() - aim:+.2f} N ({(f.mean() / aim - 1) * 100:+.0f}%)")
            if len(part) > 2:
                model[f"{side}_{face}_force"] = {"weighings": len(part), "gain_mean": round(float(ratio.mean()), 4),
                                                 "gain_sd": round(float(ratio.std(ddof=1)), 4)}
    (OUT / "error_model.json").write_text(json.dumps(model, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"\nMuJoCo에 넣을 값: {OUT / 'error_model.json'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--side", choices=("left", "right"), default="left")
    ap.add_argument("--face", choices=("side", "top"), default="side")
    ap.add_argument("--pose", choices=("straight", "grasp"), default="straight")
    ap.add_argument("--weight", type=float, metavar="GRAM", help="measure the force with a known weight instead")
    ap.add_argument("--new", action="store_true", help="start this set again")
    ap.add_argument("--report", action="store_true", help="show the results")
    a = ap.parse_args()
    report() if a.report else measure(a)


if __name__ == "__main__":
    main()
