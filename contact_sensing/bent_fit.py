#!/usr/bin/env python3
"""Refit the press-position calibration from bent_check.py presses and save it in hand_part/sensor_calib.json.

Uses the top presses in hand_part/bent_check_<side>.json (known spots, any pose) and fits, so that each press's
force line passes through its spot (least squares):
  - the bent-finger twist (Mz) correction (height_table.mz_correction):
        F += [Fx<-Mz, Fy<-Mz, Fz<-Mz] Mz,  My += My<-Mz Mz,  Mz = Mz (1 + Mz* + Mz*z (z_line - 0.13 m)) + Mz<-My My
  - the height tables (line height -> shift along the finger, knots 38..215 mm): "top" from top presses, "side"
    from outer / inner presses, each only when there are >= 4 straight-finger presses of that kind (both joints of
    that finger within 3 deg) to pin it; otherwise that table is kept as it is.
Prints the error per press before / after, when each pose is left out of the fit (how well it carries to a pose it
has not seen), and per measuring session (a jump between sessions = something changed on the hand).
    python3 bent_fit.py                          # report only
    python3 bent_fit.py --since 20261202         # only sessions from that day on (after a change on the hand)
    python3 bent_fit.py --save                   # write it (a dated backup of sensor_calib.json is made first);
                                                 # bent_check.py and the running hand_contact node use it within 2 s
    python3 bent_fit.py --off | --on             # switch the twist correction off / back on (live)
"""
import argparse
import json
import shutil
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

import height_table as ht
from bent_check import IDS, apply_calib

HAND = Path(__file__).resolve().parent.parent / "hand_part"
NAMES = list(ht.MZ_TERMS)
Z0 = 0.13
SHRINK = 3.0  # mm-equivalent penalty per unit twist coefficient
KNOTS = [38.0, 65.0, 90.0, 115.0, 140.0, 165.0, 190.0, 215.0]  # mm from the sensor face (line height)
TABLE_OF_FACE = {"top": "top", "outer": "side", "inner": "side"}
SMOOTH = 0.3  # penalty per mm of second difference between neighbouring knots
KEEP = 0.1  # pull towards the old table (knots without data stay where they were)
STRAIGHT_DEG = 3.0
MIN_STRAIGHT = 4  # straight presses needed before the table is refitted


def miss(w_all, p_all):
    """Perpendicular offset (m) of each press's force line from its spot (both relative to the moment origin)."""
    f, m = w_all[:, :3], w_all[:, 3:]
    r0 = np.cross(f, m) / (f * f).sum(1)[:, None]
    u = f / np.linalg.norm(f, axis=1)[:, None]
    v = p_all - r0
    return v - (v * u).sum(1)[:, None] * u


def pipeline(w0, p, table):
    out = []
    for w in w0:
        w = ht.mz_correction(p, w)
        if table and np.hypot(w[0], w[1]) > 0.5:
            w[3:] += ht.correction(table, w) / 1000 * np.cross([0, 0, 1.0], w[:3])
        out.append(w)
    return np.array(out)


def at_knots(table, key):
    rows = (table or {}).get(key)
    return np.array([np.interp(z, *np.array(rows, float).T) if rows else 0.0 for z in KNOTS])


def fit(w0, p_all, table, refit_keys):
    """-> (twist parameters, height tables); refit_keys = which tables ("top", "side") are refitted."""
    old = np.concatenate([at_knots(table, k) for k in refit_keys]) if refit_keys else np.zeros(0)
    n_mz, nk = len(NAMES), len(KNOTS)

    def unpack(q):
        p = {**dict(zip(NAMES, q[:n_mz])), "z0_m": Z0}
        tbl = dict(table or {})
        for i, key in enumerate(refit_keys):
            tbl[key] = [[z, float(v)] for z, v in zip(KNOTS, q[n_mz + i * nk:n_mz + (i + 1) * nk])]
        return p, tbl

    def res(q):
        p, tbl = unpack(q)
        r = [miss(pipeline(w0, p, tbl), p_all).ravel() * 1000, SHRINK * q[:n_mz], KEEP * (q[n_mz:] - old)]
        for i in range(len(refit_keys)):
            t = q[n_mz + i * nk:n_mz + (i + 1) * nk]
            r.append(SMOOTH * (t[:-2] - 2 * t[1:-1] + t[2:]))
        return np.concatenate(r)
    return unpack(least_squares(res, np.r_[np.zeros(n_mz), old]).x)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--off", action="store_true", help="switch the twist correction off (kept as mz_correction_off)")
    ap.add_argument("--on", action="store_true", help="switch a correction that was turned off back on")
    ap.add_argument("--side", choices=["left", "right"], help="only this finger (default both)")
    ap.add_argument("--since", default="", help="only bent_check sessions from this time on, e.g. 20261202 or 20261202_1700")
    ap.add_argument("--keep-table", action="store_true", help="do not refit the top-push height table")
    a = ap.parse_args()
    path = HAND / "sensor_calib.json"
    calib = json.loads(path.read_text())
    cfg = json.loads((HAND / "hand.json").read_text())
    if a.off or a.on:  # live switch: the running hand_contact / display nodes reload the file within 2 s
        src_key, dst_key = ("mz_correction", "mz_correction_off") if a.off else ("mz_correction_off", "mz_correction")
        for side in [a.side] if a.side else ["right", "left"]:
            if src_key in calib[side]:
                calib[side][dst_key] = calib[side].pop(src_key)
                print(f"{side}: 굽힘 보정 {'끔' if a.off else '켬'}")
            else:
                print(f"{side}: 이미 {'꺼져' if a.off else '켜져'} 있음")
        path.write_text(json.dumps(calib, indent=1), encoding="utf-8")
        return
    changed = False
    for side in [a.side] if a.side else ["right", "left"]:
        src = HAND / f"bent_check_{side}.json"
        if not src.exists():
            print(f"{side}: {src.name} 없음 (bent_check.py --side {side} 먼저)")
            continue
        c = {k: v for k, v in calib[side].items() if k not in ("mz_correction", "mz_correction_off")}
        s = cfg["sensors"][side]
        rot = np.array(s["R_world_from_sensor"])
        origin = rot.T @ (np.array(s["origin_world_m"]) - np.array(s["tool_face_world_m"]))
        recs = [r for r in json.loads(src.read_text())
                if r.get("face", "top") in TABLE_OF_FACE and r["session"] >= a.since]
        if len(recs) < 8:
            print(f"{side}: 누름 {len(recs)}번뿐 (8번 이상 필요)")
            continue
        w0 = np.array([apply_calib(c, np.array(r["raw_delta"]), table=False) for r in recs])
        p_all = np.array([r["expected_sensor_mm"] for r in recs]) / 1000 - origin
        own = [(float(r["joints_deg"].get(str(IDS[side]["pip"]), 0.0)), float(r["joints_deg"].get(str(IDS[side]["dip"]), 0.0)))
               for r in recs]
        poses = [(round(pip), round(dip)) for pip, dip in own]
        straight = {"top": 0, "side": 0}
        for r, (pip, dip) in zip(recs, own):
            straight[TABLE_OF_FACE[r.get("face", "top")]] += abs(pip) < STRAIGHT_DEG and abs(dip) < STRAIGHT_DEG
        refit_keys = [] if a.keep_table else [k for k, n in straight.items() if n >= MIN_STRAIGHT]
        table = c.get("height_table")
        p, tbl = fit(w0, p_all, table, refit_keys)
        e0 = np.linalg.norm(miss(pipeline(w0, {}, table), p_all), axis=1) * 1000
        old_mz = calib[side].get("mz_correction")
        e_now = np.linalg.norm(miss(pipeline(w0, old_mz or {}, table), p_all), axis=1) * 1000
        e1 = np.linalg.norm(miss(pipeline(w0, p, tbl), p_all), axis=1) * 1000
        cv = np.full(len(recs), np.nan)
        for ps in sorted(set(poses)):
            te = np.array([x == ps for x in poses])
            if te.all():
                continue
            q, t2 = fit(w0[~te], p_all[~te], table, refit_keys)
            cv[te] = np.linalg.norm(miss(pipeline(w0[te], q, t2), p_all[te]), axis=1) * 1000
        faces = sorted(set(r.get("face", "top") for r in recs))
        print(f"== {side} ({len(recs)}번 누름 {faces}, 곧은 자세 위 {straight['top']}번 / 옆 {straight['side']}번 → "
              f"다시 맞추는 높이표: {', '.join(refit_keys) or '없음'}): 힘선-정답 평균/최대 mm")
        print(f"   굽힘보정 없이 {e0.mean():.1f}/{e0.max():.1f} | 지금 파일 {e_now.mean():.1f}/{e_now.max():.1f} | "
              f"새로 맞춤 {e1.mean():.1f}/{e1.max():.1f} | 자세 하나 빼고 맞춘 뒤 그 자세 {np.nanmean(cv):.1f}/{np.nanmax(cv):.1f}")
        print("   굽힘 항: " + "  ".join(f"{k} {v:+.3f}" for k, v in p.items() if k != "z0_m"))
        for key in refit_keys:
            print(f"   {'위' if key == 'top' else '옆'} 높이표 (높이 mm: 예전 → 새 보정 mm): "
                  + "  ".join(f"{z:.0f}: {o:+.1f}→{v:+.1f}" for (z, v), o in zip(tbl[key], at_knots(table, key))))
        sessions = sorted(set(r["session"] for r in recs))
        if len(sessions) > 1:
            print("   세션별 평균 (지금 파일 → 새로 맞춤): " + "  ".join(
                f"{ss}: {e_now[[r['session'] == ss for r in recs]].mean():.1f}→{e1[[r['session'] == ss for r in recs]].mean():.1f}"
                for ss in sessions))
        for r, b, n_, f1, x, (pip, dip) in zip(recs, e0, e_now, e1, cv, own):
            print(f"   PIP {pip:+5.1f} DIP {dip:+5.1f} {r['spot_mm']:7.3f} {r.get('face', 'top'):5s}: 보정없이 {b:5.1f}  지금 {n_:5.1f}  "
                  f"새로 {f1:5.1f}  (자세 빼고 {x:5.1f})")
        if a.save:
            calib[side].pop("mz_correction_off", None)
            calib[side]["mz_correction"] = {**{k: round(float(v), 4) for k, v in p.items()},
                                            "data": f"{src.name} ({len(recs)} presses since {a.since or 'start'})",
                                            "made": time.ctime()}
            if refit_keys:
                calib[side]["height_table"] = {**tbl, **{k: [[z, round(v, 2)] for z, v in tbl[k]] for k in refit_keys}}
            changed = True
    if a.save and changed:
        backup = path.with_name(f"sensor_calib.json.bak_{time.strftime('%Y%m%d_%H%M%S')}")
        shutil.copy2(path, backup)
        path.write_text(json.dumps(calib, indent=1), encoding="utf-8")
        print(f"저장: {path} (이전 것: {backup.name})")


if __name__ == "__main__":
    main()
