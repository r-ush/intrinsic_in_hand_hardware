#!/usr/bin/env python3
"""Height correction table from pen presses at known spots (hand, part:=hand).

The force line height (where it crosses the finger axis, mm from the sensor face) is off by an amount that
changes along the finger, not linearly (link1 middle read 5-15 mm short while 39.5 and 191 mm were right).
This makes a table measured height -> correction, separately for pushes from the top (sensor +x force) and from
the side (+-y force), per sensor, and saves it in hand_part/sensor_calib.json ("height_table"); the running
hand_contact node uses it within 2 s.

    python3 height_table.py --side right 87:39.5 88:39.5 89:90.1 90:90.1 ...      # press:true_mm, newest log
Options: --log FILE (default newest logs/hand_contact_*.csv), --anchor 191.4 (weight point, correction 0),
--add (keep the table rows already saved for this side and add these).
"""
import argparse
import glob
import json
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
HAND = HERE.parent / "hand_part"
ORIGIN_MM = 9.25


def line_height_mm(w):
    """Force line height where it crosses the sensor z axis (mm from the sensor face); w = sensor-frame wrench."""
    f, m = np.asarray(w[:3], float), np.asarray(w[3:], float)
    r0 = np.cross(f, m) / (f @ f)
    den = f[0] ** 2 + f[1] ** 2
    t = -(r0[0] * f[0] + r0[1] * f[1]) / den
    return (r0[2] + t * f[2]) * 1000 - ORIGIN_MM


MZ_TERMS = ("Fx<-Mz", "Fy<-Mz", "Fz<-Mz", "Mz*", "My<-Mz", "Mz<-My", "Mz*z")


def mz_correction(p, w):
    """Twist-moment (Mz) correction fitted on bent-finger presses (bent_check.py, sensor_calib.json "mz_correction").
    A bent finger puts the push beside the sensor axis, so Mz becomes large; this sensor then leaks Mz into the
    forces and reads Mz with a height-dependent gain. w: sensor-frame wrench after the force matrix, moment gain
    and origin shift, before the height table. Every term is ~0 for a straight finger pushed from the top (Mz ~ 0),
    except Mz<-My (a small lateral shift growing with height)."""
    w = np.array(w, float)  # always a copy
    if not p:
        return w
    mz, my = w[5], w[4]
    zl = 0.0
    if np.hypot(w[0], w[1]) > 0.5:
        zl = min(max((line_height_mm(w) + ORIGIN_MM) / 1000, 0.0), 0.25)  # line height from the moment origin (m)
    else:
        zl = p.get("z0_m", 0.13)
    w[0] += p.get("Fx<-Mz", 0.0) * mz
    w[1] += p.get("Fy<-Mz", 0.0) * mz
    w[2] += p.get("Fz<-Mz", 0.0) * mz
    w[4] += p.get("My<-Mz", 0.0) * mz
    w[5] = mz * (1 + p.get("Mz*", 0.0) + p.get("Mz*z", 0.0) * (zl - p.get("z0_m", 0.13))) + p.get("Mz<-My", 0.0) * my
    return w


def correction(table, w):
    """Height correction (mm) for sensor-frame wrench w: top/side tables blended by the push direction."""
    f = np.asarray(w[:3], float)
    z = line_height_mm(w)
    fx2, fy2 = f[0] ** 2, f[1] ** 2
    out, wsum = 0.0, 0.0
    for key, weight in (("top", fx2), ("side", fy2)):
        rows = table.get(key)
        if rows:
            zs, ds = np.array(rows, float).T
            out += weight * float(np.interp(z, zs, ds))
            wsum += weight
    return out / wsum if wsum > 0 else 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", required=True, choices=["left", "right"])
    ap.add_argument("--log")
    ap.add_argument("--anchor", type=float, default=191.4, help="weight-calibrated height (correction 0); 0 = none")
    ap.add_argument("--add", action="store_true")
    ap.add_argument("presses", nargs="+", help="PRESS:TRUE_MM")
    a = ap.parse_args()
    log = a.log or sorted(glob.glob(str(HERE / "logs" / "hand_contact_*.csv")))[-1]
    d = pd.read_csv(log)
    path = HAND / "sensor_calib.json"
    calib = json.loads(path.read_text())
    old = calib[a.side].get("height_table", {}) if a.add else {}
    rows = {"top": list(old.get("top", [])), "side": list(old.get("side", []))}
    rows = {k: [r for r in v if abs(r[0] - a.anchor) > 0.5] for k, v in rows.items()}
    print(f"{Path(log).name}, {a.side}:")
    for item in a.presses:
        p, true = item.split(":")
        g = d[(d.press == int(p)) & (d.side == a.side)]
        if g.empty:
            print(f"  누름 {p}: {a.side} 기록 없음, 건너뜀")
            continue
        s = g[g.F_N >= 0.6 * g.F_N.max()]
        w = s[["Fx_s", "Fy_s", "Fz_s", "Mx_s", "My_s", "Mz_s"]].median().values
        z = line_height_mm(w)
        pz = s.point_z_s.median()
        hit = pz if np.isfinite(pz) else z  # where the line meets the pressed face (oblique pen: not the axis)
        key = "top" if abs(w[0]) >= abs(w[1]) else "side"
        delta = float(true) - hit
        rows[key].append([round(z, 2), round(delta, 2)])
        print(f"  누름 {p:>4} {'위' if key == 'top' else '옆'}: 실제 {float(true):6.1f}, 찍힌 점 {hit:6.1f}, "
              f"힘선(축) {z:6.1f} → 보정 {delta:+5.1f} mm   (|F| {np.linalg.norm(w[:3]):.1f} N)")
    table = {}
    for key, r in rows.items():
        if not r:
            continue
        if a.anchor > 0:
            r.append([a.anchor, 0.0])
        r.sort()
        # same height twice: average
        merged = {}
        for z, dlt in r:
            merged.setdefault(round(z), []).append((z, dlt))
        table[key] = [[round(float(np.mean([z for z, _ in v])), 2), round(float(np.mean([x for _, x in v])), 2)]
                      for _, v in sorted(merged.items())]
        print(f"  {key} 표 (힘선 높이 mm → 보정 mm): " + ", ".join(f"{z:.0f}→{x:+.1f}" for z, x in table[key]))
    calib[a.side]["height_table"] = table
    path.write_text(json.dumps(calib, indent=1), encoding="utf-8")
    print(f"저장: {path} → 실행 중인 노드가 2초 안에 적용. 끄려면 {a.side} 의 height_table 항목을 지우세요.")


if __name__ == "__main__":
    main()
