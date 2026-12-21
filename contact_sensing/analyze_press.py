#!/usr/bin/env python3
"""Analyse a press recording from record_press.py: from which force is the contact point usable?

    python3 analyze_press.py ~/kotaiho/in_hand_project/data/press_XXXX.npz [--part cylinder|lshape] [--cutoff 15]

The contact estimate is recomputed from the raw wrench with the same steps as contact_node.py
(tare on the first second, part frame, 1st-order low-pass, ContactEstimator), at 50 Hz.

Presses may be at different places. Each press (|F| above 0.5 N) gets its own reference point:
the median estimate while that press is at >= 70 % of its peak force (peak >= 5 N needed).
"Error" is the distance from that reference, i.e. how far a lighter part of the same press wanders.
It is repeatability, not absolute accuracy (that needs calibration and a known point).
Writes <file>_report.png next to the data.
"""
import argparse
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from contact_estimator import ContactEstimator, load_config, rotation_sensor_from_part, wrench_to_part  # noqa: E402

BINS = [0.5, 1, 1.5, 2, 3, 4, 5, 7, 10, 15, 20, 30, 50, 200]
MIN_PEAK_N = 5.0
REF_FRACTION = 0.7


def make_estimator(cfg):
    """Same estimator set-up as contact_node.py."""
    mu = float(cfg.get("friction_coef", 1.0))
    est = ContactEstimator(cfg["mesh"], tuple(cfg["contact_regions"]), cfg["approx_tolerance_mm"] / 1000,
                           min_cos=1.0 / math.sqrt(1.0 + mu * mu))
    est.edge_band = float(cfg.get("edge_band_mm", 3.0)) / 1000
    est.edge_band_near_hole = float(cfg.get("edge_band_near_hole_mm", 1.0)) / 1000
    est.cylinder_edge_snap = cfg.get("edge_snap") == "cylinder"
    return est


def load(args):
    data = np.load(args.file, allow_pickle=False)
    part = args.part or str(data["part"]) or None
    with tempfile.NamedTemporaryFile("w", suffix=".json", dir=HERE, delete=True) as tmp:
        tmp.write(str(data["config"]))  # config saved with the recording; paths resolve against contact_sensing/
        tmp.flush()
        cfg = load_config(tmp.name, part)
    return data["wrench"], cfg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--part", help="override the part saved in the file")
    ap.add_argument("--cutoff", type=float, help="override filter_cutoff_hz")
    ap.add_argument("--tare-seconds", type=float, default=1.0)
    args = ap.parse_args()

    w, cfg = load(args)
    cutoff = args.cutoff or cfg["filter_cutoff_hz"]
    rot, p, sign = rotation_sensor_from_part(cfg), np.asarray(cfg["p_sensor_to_part_m"], float), cfg["wrench_sign"]
    est = make_estimator(cfg)
    names = est.region_names

    t = w[:, 0] - w[0, 0]
    raw = w[:, 1:]
    rate = (len(t) - 1) / max(t[-1], 1e-9)
    tare = t < args.tare_seconds
    offset = raw[tare].mean(0)
    x = raw - offset
    s = np.array([np.concatenate(wrench_to_part(r[:3], r[3:], rot, p, sign)) for r in x])
    filt = np.empty_like(s)
    filt[0] = s[0]
    for i in range(1, len(s)):
        dt = min(max(t[i] - t[i - 1], 0.0), 0.1)
        filt[i] = filt[i - 1] + (1 - math.exp(-2 * math.pi * cutoff * dt)) * (s[i] - filt[i - 1])
    fmag = np.linalg.norm(filt[:, :3], axis=1)

    # ---------- idle noise, detection threshold, drift ----------
    settle = int(0.2 * rate)
    idle_f = filt[tare][settle:]
    idle_mag = np.linalg.norm(idle_f[:, :3], axis=1)
    m_noise = np.linalg.norm(idle_f[:, 3:5].std(0)) * 1000  # mNm (filtered); divided by |F| [N] gives mm
    tail = (fmag < 0.5) & (t > t[-1] - 3) & (t > args.tare_seconds + 1)
    drift = np.linalg.norm(filt[tail, :3].mean(0)) if tail.sum() > 200 else float("nan")

    # ---------- estimates at 50 Hz ----------
    step = max(1, int(round(rate / 50)))
    idx = np.arange(0, len(t), step)
    idx = idx[(t[idx] >= args.tare_seconds) & (fmag[idx] >= BINS[0])]
    res = [est.estimate(filt[i, :3], filt[i, 3:]) for i in idx]
    fm = fmag[idx]
    pts = np.array([np.full(3, np.nan) if c.point is None else c.point for c in res]).reshape(-1, 3) * 1000
    region = np.array([c.region for c in res], int)
    status = np.array([c.status for c in res])
    amb = np.array([len(c.alternatives) > 0 for c in res], bool)
    fmom = np.array([abs(c.free_moment) for c in res]) * 1000
    found = np.isfinite(pts[:, 0])

    # ---------- presses: contiguous stretches with filtered |F| >= 0.5 N ----------
    above = np.concatenate([[False], fmag >= BINS[0], [False]]).astype(int)
    starts = np.flatnonzero(np.diff(above) == 1)
    ends = np.flatnonzero(np.diff(above) == -1)
    press_id = np.full(len(idx), -1)
    presses = []
    for a, b in zip(starts, ends):
        if t[b - 1] - t[a] < 0.1:
            continue
        sel = (idx >= a) & (idx < b)
        if not sel.any():
            continue
        peak = fmag[a:b].max()
        k = len(presses)
        press_id[sel] = k
        strong = sel & found & (fm >= REF_FRACTION * peak)
        has_ref = peak >= MIN_PEAK_N and strong.sum() >= 3
        i_peak = a + int(np.argmax(fmag[a:b]))
        presses.append(dict(
            t=t[i_peak], dur=t[b - 1] - t[a], peak=peak, dir=filt[i_peak, :3] / fmag[i_peak],
            ref=np.median(pts[strong], axis=0) if has_ref else None,
            reg=int(np.bincount(region[strong]).argmax()) if has_ref else 0,
            fmom=float(np.median(fmom[strong] / fm[strong])) if has_ref else np.nan,  # mm
            spread=float(np.linalg.norm(pts[strong].std(0))) if has_ref else np.nan))
    err = np.full(len(idx), np.nan)
    same = np.zeros(len(idx), bool)
    for k, pr in enumerate(presses):
        if pr["ref"] is not None:
            sel = press_id == k
            err[sel] = np.linalg.norm(pts[sel] - pr["ref"], axis=1)
            same[sel] = region[sel] == pr["reg"]
    used = np.isin(press_id, [k for k, pr in enumerate(presses) if pr["ref"] is not None])

    # ---------- report ----------
    print(f"파일 {Path(args.file).name}: {t[-1]:.1f} s, {rate:.0f} Hz, part={cfg.get('part')}, 필터 {cutoff:g} Hz")
    print(f"설정: yaw {cfg.get('yaw_deg')}°, p {cfg['p_sensor_to_part_m']} m, sign {sign}, "
          f"접촉 기준 on/off {cfg['force_on_N']}/{cfg['force_off_N']} N")
    print()
    print("[1] 무부하 잡음과 감지 한계 (처음 1초)")
    print(f"  원본 잡음 std: F {np.round(raw[tare].std(0)[:3], 3)} N, M {np.round(raw[tare].std(0)[3:] * 1000, 1)} mNm")
    print(f"  필터 후 |F|: 평균 {idle_mag.mean():.2f} N, 최대 {idle_mag.max():.2f} N -> 접촉 켜짐 기준은 "
          f"{idle_mag.max() * 1.5:.1f} N 이상 권장 (지금 {cfg['force_on_N']} N)")
    print(f"  필터 후 토크 잡음 {m_noise:.1f} mNm -> 이론 위치 흔들림 ≈ {m_noise:.0f} / |F| mm "
          f"(5 N: {m_noise / 5:.1f}, 10 N: {m_noise / 10:.1f}, 20 N: {m_noise / 20:.1f} mm)")
    print("  영점 드리프트 (끝 3초, 손 뗀 상태): "
          + (f"{drift:.2f} N" if np.isfinite(drift) else "측정 불가 (끝에 손 뗀 구간이 3초 없음)"))
    print()
    print(f"[2] 누름별 (기준점 = 그 누름에서 최대 힘의 {REF_FRACTION:.0%} 이상 구간의 중앙값, 최대 {MIN_PEAK_N:g} N 미만은 제외)")
    print(f"  {'#':>2} {'t[s]':>5} {'길이s':>5} {'최대N':>6} {'힘 방향(부품 좌표)':>20} {'기준점 x y z mm':>20} "
          f"{'면':>26} {'흔들림':>7} {'freeM/F':>7}")
    for k, pr in enumerate(presses):
        if pr["peak"] < 2:
            continue
        ref = "-" if pr["ref"] is None else str(np.round(pr["ref"], 0))
        print(f"  {k:2d} {pr['t']:5.1f} {pr['dur']:5.2f} {pr['peak']:6.1f} {str(np.round(pr['dir'], 2)):>20} {ref:>20} "
              f"{names.get(pr['reg'], '-'):>26} {pr['spread']:5.1f}mm {pr['fmom']:5.1f}mm")
    refs = [pr for pr in presses if pr["ref"] is not None]
    faces = {}
    for pr in refs:
        faces[names.get(pr["reg"], "?")] = faces.get(names.get(pr["reg"], "?"), 0) + 1
    print(f"  분석에 쓴 누름 {len(refs)}개: " + ", ".join(f"{k} {v}" for k, v in faces.items()))
    print(f"  check_sign(부호 반대) {np.mean(status == 'check_sign') * 100:.0f}%, "
          f"후보 여럿 {amb[used].mean() * 100 if used.any() else 0:.0f}%")
    print()
    print("[3] 힘 구간별 (모든 누름 합산, 오차 = 같은 누름 기준점까지 거리)")
    print(f"  {'|F| 구간 [N]':>13s} {'n':>5s} {'점 찾음':>7s} {'같은 면':>7s} {'오차 중앙':>9s} {'오차 p90':>9s} "
          f"{'이론':>7s} {'freeM/F':>8s}")
    table = []
    for lo, hi in zip(BINS[:-1], BINS[1:]):
        b = used & (fm >= lo) & (fm < hi)
        n = int(b.sum())
        if n < 5:
            continue
        bf = b & found
        hit = bf.sum() / n
        same_r = same[bf].mean() if bf.any() else 0.0
        med = np.nanmedian(err[bf]) if bf.any() else np.nan
        p90 = np.nanpercentile(err[bf], 90) if bf.any() else np.nan
        table.append((lo, hi, n, hit, same_r, med, p90))
        print(f"  {lo:5.1f} ~ {hi:5.1f} {n:5d} {hit * 100:6.0f}% {same_r * 100:6.0f}% {med:7.1f}mm {p90:7.1f}mm "
              f"{m_noise / math.sqrt(lo * hi):5.1f}mm {np.median(fmom[b] / fm[b]):6.1f}mm")
    print()
    print("[4] 결론: 이 힘 이상이면 (그 위 모든 구간에서) 점 찾음 95%, 같은 면 90%, 오차 p90 기준을 만족")
    for limit in (5.0, 3.0, 2.0, 1.0):
        start = next((r[0] for i, r in enumerate(table)
                      if all(q[3] >= 0.95 and q[4] >= 0.9 and q[6] <= limit for q in table[i:])), None)
        print(f"  오차 p90 <= {limit:g} mm: " + (f"{start:g} N 이상" if start is not None else "해당 없음"))
    print()
    print("※ 오차는 같은 누름 안의 반복성입니다. 실제 위치와의 절대 오차는 보정 후 표시한 점을 눌러 따로 확인해야 합니다.")
    print("※ freeM/F는 한 점 접촉이면 0에 가깝습니다. 큰 힘에서도 수 mm 이상이면 보정(중심, 축) 오차나 손가락 비틀림을 의심합니다.")

    try:
        import warnings
        warnings.filterwarnings("ignore")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(16, 4.4))
        ax[0].plot(t, np.linalg.norm(s[:, :3], axis=1), lw=0.4, color="0.75", label="|F| raw")
        ax[0].plot(t, fmag, lw=1, label=f"|F| filtered {cutoff:g} Hz")
        ax[0].axhline(cfg["force_on_N"], color="r", lw=0.8, ls="--", label=f"force_on {cfg['force_on_N']} N")
        ax[0].set(xlabel="time [s]", ylabel="N", title="force over time")
        ax[0].legend(fontsize=8)
        ok = used & found
        ax[1].scatter(fm[ok], np.maximum(err[ok], 0.05), s=4, c=np.where(same[ok], "tab:blue", "tab:red"))
        ff = np.linspace(BINS[0], max(fm.max(), 1), 200)
        ax[1].plot(ff, m_noise / ff, "k--", lw=1, label="filtered moment noise / |F|")
        ax[1].axhline(2, color="g", lw=0.8)
        ax[1].axhline(1, color="g", lw=0.8, ls=":")
        ax[1].set(xscale="log", yscale="log", xlabel="|F| [N]", ylabel="distance to the press's reference [mm]",
                  title="repeatability vs force (red = different face)")
        ax[1].legend(fontsize=8)
        sc = ax[2].scatter(pts[found, 0], pts[found, 2], s=4, c=fm[found], cmap="viridis")
        if refs:
            r = np.array([pr["ref"] for pr in refs])
            ax[2].plot(r[:, 0], r[:, 2], "r+", ms=9, label="press references")
            ax[2].legend(fontsize=8)
        ax[2].set(xlabel="x [mm]", ylabel="z [mm]", title="estimated points, side view (colour = |F|)")
        ax[2].set_aspect("equal", adjustable="datalim")
        fig.colorbar(sc, ax=ax[2], label="|F| [N]")
        fig.tight_layout()
        out = Path(args.file).with_name(Path(args.file).stem + "_report.png")
        fig.savefig(out, dpi=110)
        print(f"그래프: {out}")
    except Exception as exc:  # plotting is optional
        print(f"(그래프 생략: {exc})")


if __name__ == "__main__":
    main()
