#!/usr/bin/env python3
"""Run the particle filter on the team's recorded presses (no robot) and compare three methods:
  old       first surface the force line enters (contact_estimator.py, as logged)
  old+map   the same, but surface that cannot be touched is skipped (mesh_prep.py)
  pf        the particle filter (cff_core.py)

    python3 replay.py                      # known-spot presses + the newest contact logs
    python3 replay.py --logs 10            # more logs
    python3 replay.py --log FILE.csv
Reads local files only; nothing is written.
"""
import sys

sys.dont_write_bytecode = True  # no __pycache__ in the team's folders

import argparse  # noqa: E402
import json  # noqa: E402
import time  # noqa: E402
from pathlib import Path  # noqa: E402

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
HAND = ROOT / "mujoco_robot" / "robotmeshes"
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(ROOT)]
import height_table  # noqa: E402
from cff_core import ContactParticleFilter, SurfaceMap  # noqa: E402
from contact_estimator import ContactEstimator  # noqa: E402
from finger_kinematics import finger_link_poses  # noqa: E402

METHODS = ("old", "old+map", "pf")


class Finger:
    def __init__(self, side, move_mm=3.0, **kw):
        hand = json.loads((HAND / "hand.json").read_text())
        self.f, self.sensor = hand["fingers"][side], hand["sensors"][side]
        self.origin = np.array(self.sensor["origin_world_m"])
        self.est = ContactEstimator(str(HAND / self.f["contact_mesh"]), regions=(1,))
        npz = HERE / f"cff_{side}.npz"
        self.pf = ContactParticleFilter(SurfaceMap(npz, move_mm / 1000), self.origin, **kw)
        c = np.load(npz)
        self.trees = [(cKDTree(c["surf_pos_m"][c["surf_group"] == g]), c["surf_cell"][c["surf_group"] == g] >= 0)
                      for g in range(3)]
        self.ms = []

    def poses(self, deg):
        return [(np.eye(3), np.zeros(3))] + [(r, t) for _, r, t in finger_link_poses(self.f, deg)]

    def run(self, force, m_sensor, deg):
        """-> point of each method (nan if none), PF estimate"""
        poses = self.poses(deg)
        self.est.set_group_poses(poses)
        m0 = m_sensor + np.cross(self.origin, force)
        hits = self.est._entries(np.cross(force, m0) / (force @ force), force) or []
        out = {k: np.full(3, np.nan) for k in METHODS}
        c = self.est.estimate(force, m0)
        if c.point is not None:
            out["old"] = out["old+map"] = c.point
        for k, p in hits:
            g = int(self.est.group[k])
            tree, ok = self.trees[g]
            if ok[tree.query(poses[g][0].T @ (p - poses[g][1]))[1]]:
                out["old+map"] = p
                break
        t0 = time.perf_counter()
        e = self.pf.step(force, m_sensor, poses)
        self.ms.append((time.perf_counter() - t0) * 1000)
        if e is not None and e.point is not None:
            out["pf"] = e.point
        return out, e


def known_spots(fingers):
    """Presses at measured spots (hand_part/bent_check_<side>.json): distance from the true spot."""
    calib = json.loads((ROOT / "sensor_calib.json").read_text())
    rows = []
    for side, fg in fingers.items():
        c, rot = calib[side], np.array(fg.sensor["R_world_from_sensor"])
        for r in json.loads((HAND / f"bent_check_{side}.json").read_text()):
            w = np.array(r["raw_delta"], float)  # same corrections as hand_contact_node.py
            f = np.array(c["force_matrix"]) @ w[:3]
            w = np.r_[f, w[3:] * c["moment_gain"] + c["moment_offset_z_m"] * np.cross([0, 0, 1.0], f)]
            w = height_table.mz_correction(c.get("mz_correction", {}), w)
            w[3:] += height_table.correction(c["height_table"], w) / 1000 * np.cross([0, 0, 1.0], w[:3])
            spot = rot @ (np.array(r["expected_sensor_mm"]) / 1000) + np.array(fg.sensor["tool_face_world_m"])
            fg.pf.reset()
            deg = {int(k): v for k, v in r["joints_deg"].items()}
            for _ in range(15):  # half a second of the same push
                out, _ = fg.run(rot @ w[:3], rot @ w[3:], deg)
            rows.append({"side": side, "day": r["session"][:8],
                         **{k: np.linalg.norm(out[k] - spot) * 1000 for k in METHODS}})
    d = pd.DataFrame(rows)
    print("\n[1] 위치를 아는 점을 누른 기록: 정답과의 거리 mm (중앙값 / 90% / 못 찾음)")
    for (side, day), g in d.groupby(["side", "day"]):
        print(f"  {side:5} {day} {len(g):3}번  " + "   ".join(
            f"{k}: {g[k].median():4.1f} / {g[k].quantile(0.9):4.1f} / {g[k].isna().sum()}" for k in METHODS))


def logs(fingers, files, min_n):
    """Contact logs: no true position there, so only how steady the point is."""
    frames = []
    for path in files:
        df = pd.read_csv(path)
        for side, fg in fingers.items():
            d = df[df.side == side].dropna(subset=["id1_deg", "id2_deg", "id3_deg", "id4_deg"])
            last_t, last_press = -1.0, None
            for r in d.to_dict("records"):
                if r["press"] != last_press or r["time_s"] - last_t > 0.1:
                    fg.pf.reset()
                last_t, last_press = r["time_s"], r["press"]
                force = np.array([r["Fx_w"], r["Fy_w"], r["Fz_w"]])
                q = np.array([r["line_x_w"], r["line_y_w"], r["line_z_w"]]) / 1000
                m = np.cross(q - fg.origin, force) + r["free_moment_Nm"] * force / np.linalg.norm(force)
                out, e = fg.run(force, m, {i: r[f"id{i}_deg"] for i in (1, 2, 3, 4)})
                if r["F_N"] >= min_n and e is not None:
                    frames.append({"key": (path.name, side, r["press"]), "t": r["time_s"], "restart": e.restarted,
                                   "share": e.share, **out})
    if not frames:
        print("[2] 로컬 접촉 로그에 해당 프레임이 없어 건너뜁니다.")
        return
    by = {}
    for x in frames:
        by.setdefault(x["key"], []).append(x)
    print(f"\n[2] 접촉 로그 {len(files)}개, {len(by)}번 누름, {min_n:g} N 이상 {len(frames):,}프레임")
    for k in METHODS:
        shake, jump, pairs, miss = [], 0, 0, 0
        for rows in by.values():
            p, t = np.array([x[k] for x in rows]), np.array([x["t"] for x in rows])
            miss += np.isnan(p).any(1).sum()
            step = np.linalg.norm(np.diff(p, axis=0), axis=1) * 1000
            step = step[(np.diff(t) < 0.1) & np.isfinite(step)]
            jump, pairs = jump + (step > 10).sum(), pairs + len(step)
            shake.append(step)
        s = np.concatenate(shake)
        print(f"  {k:8} 다음 프레임까지 움직임 중앙값 {np.median(s):.2f} mm, 95% {np.percentile(s, 95):5.2f} mm | "
              f"1 cm 넘게 튐 {jump:4} / {pairs:,} ({jump / pairs * 100:.2f}%) | 못 찾음 {miss / len(frames) * 100:.1f}%")
    print(f"  pf: 새로 시작 {sum(x['restart'] for x in frames)}번, "
          f"입자가 한 곳에 모인 정도(평균) {np.mean([x['share'] for x in frames]) * 100:.0f}%")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", type=int, default=6, help="how many of the newest contact logs")
    ap.add_argument("--log", type=Path, help="one log file instead")
    ap.add_argument("--min-n", type=float, default=3.0)
    ap.add_argument("--move-mm", type=float, default=3.0)
    ap.add_argument("--alpha", type=float, default=0.5)
    a = ap.parse_args()
    fingers = {s: Finger(s, a.move_mm, alpha=a.alpha) for s in ("left", "right")}
    files = [a.log] if a.log else sorted((ROOT / "logs").glob("hand_contact_*.csv"))[-a.logs:]
    known_spots(fingers)
    logs(fingers, files, a.min_n)
    ms = np.concatenate([f.ms for f in fingers.values()])
    print(f"\n[3] 계산 시간: 손가락당 중앙값 {np.median(ms):.1f} ms, 99% {np.percentile(ms, 99):.1f} ms (30 Hz 여유: 33 ms)")


if __name__ == "__main__":
    main()
