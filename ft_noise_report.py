#!/usr/bin/env python3
"""Sensor noise per F/T sensor from the 1 s logs that ft_ros2_node.py writes (logs/ft_noise/).

Noise floor = the quietest 10% of 1 s windows (smallest force std): nothing pressing, nothing moving.
Std and peak-to-peak are of the raw samples (1 kHz, unfiltered). Median = all windows, for comparison.

    python3 ft_noise_report.py                    # all logs
    python3 ft_noise_report.py --day 20261211     # one day
    python3 ft_noise_report.py --by-day           # one line per sensor and day (drift over days)
    python3 ft_noise_report.py --raw can0_1kg     # raw sample CSV (time,fx,..,tz; ft_reader.py --csv)
"""
import argparse
import csv
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

from ft_noise_log import AXES, LOG_DIR

QUIET_FRACTION = 0.10


def load_logs(day):
    rows = defaultdict(list)  # label -> [(time, n, mean6, std6, pp6)]
    pattern = f"ft_noise_*_{day}.csv" if day else "ft_noise_*.csv"
    for path in sorted(LOG_DIR.glob(pattern)):
        with open(path, encoding="utf-8") as f:
            for r in csv.DictReader(f):
                try:
                    rows[r["label"]].append((float(r["time"]), int(r["n"]),
                                             [float(r[f"{a}_mean"]) for a in AXES],
                                             [float(r[f"{a}_std"]) for a in AXES],
                                             [float(r[f"{a}_pp"]) for a in AXES]))
                except (KeyError, ValueError):
                    continue  # a line cut off by a crash
    return rows


def windows_from_raw(path, window_s=1.0):
    a = np.loadtxt(path, delimiter=",", skiprows=1)
    t, w = a[:, 0], a[:, 1:7]
    out, start = [], 0
    for i in range(1, len(t) + 1):
        if i == len(t) or t[i] - t[start] >= window_s:
            seg = w[start:i]
            if len(seg) > 1:
                out.append((t[start], len(seg), seg.mean(0).tolist(), seg.std(0).tolist(),
                            (seg.max(0) - seg.min(0)).tolist()))
            start = i
    return out


def summarize(label, wins):
    t = np.array([x[0] for x in wins])
    n = np.array([x[1] for x in wins])
    std = np.array([x[3] for x in wins])
    pp = np.array([x[4] for x in wins])
    full = n >= 0.9 * np.median(n)  # skip windows cut short (start/stop, dropouts)
    std, pp = std[full], pp[full]
    if not len(std):
        return
    quiet = np.argsort(np.linalg.norm(std[:, :3], axis=1))[:max(1, int(len(std) * QUIET_FRACTION))]
    span = f"{time.strftime('%m-%d %H:%M', time.localtime(t.min()))} ~ {time.strftime('%m-%d %H:%M', time.localtime(t.max()))}"
    dur = f"{len(std) / 3600:.1f} h" if len(std) >= 3600 else f"{len(std) / 60:.0f} 분"
    print(f"[{label}] {span}, 1 s 구간 {len(std)}개 (약 {dur}), 평균 {np.median(n):.0f} Hz")
    q = lambda x: np.median(x[quiet], axis=0)
    m = lambda x: np.median(x, axis=0)
    print(f"  잡음 바닥 std  F[N]  {fmt(q(std)[:3], 3)}   M[mNm] {fmt(q(std)[3:] * 1000, 1)}")
    print(f"  잡음 바닥 p-p  F[N]  {fmt(q(pp)[:3], 2)}   M[mNm] {fmt(q(pp)[3:] * 1000, 0)}")
    print(f"  전체 중앙 std  F[N]  {fmt(m(std)[:3], 3)}   M[mNm] {fmt(m(std)[3:] * 1000, 1)}")


def fmt(v, digits):
    return " ".join(f"{x:7.{digits}f}" for x in v)


def main():
    p = argparse.ArgumentParser(description="F/T 센서별 잡음 요약 (logs/ft_noise)")
    p.add_argument("--day", help="YYYYMMDD 하루만")
    p.add_argument("--by-day", action="store_true", help="센서별, 날짜별로 나눠서")
    p.add_argument("--raw", nargs="+", help="원본 샘플 CSV (time,fx,fy,fz,tx,ty,tz)")
    args = p.parse_args()

    if args.raw:
        for path in args.raw:
            summarize(Path(path).name, windows_from_raw(path))
        return 0

    rows = load_logs(args.day)
    if not rows:
        print(f"{LOG_DIR} 에 기록이 없습니다. ft_ros2_node.py(launch)를 한 번 실행하면 쌓이기 시작합니다.", file=sys.stderr)
        return 1
    print(f"잡음 바닥 = 가장 조용한 {QUIET_FRACTION:.0%} 구간(누르지 않고 정지한 상태)의 중앙값, 원본(필터 전) 기준\n")
    for label in sorted(rows):
        wins = sorted(rows[label])
        if not args.by_day:
            summarize(label, wins)
            continue
        days = defaultdict(list)
        for x in wins:
            days[time.strftime("%Y%m%d", time.localtime(x[0]))].append(x)
        for day in sorted(days):
            summarize(f"{label} {day}", days[day])
    return 0


if __name__ == "__main__":
    sys.exit(main())
