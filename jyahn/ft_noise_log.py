"""Per-second F/T noise statistics, written while the sensor runs (used by ft_ros2_node.py).

Every 1 s window of raw samples becomes one CSV row: sample count, then mean, std and peak-to-peak of
fx fy fz [N] and tx ty tz [Nm]. Raw 1 kHz samples are not kept (about 1 GB/h for two sensors).
Files: logs/ft_noise/ft_noise_<label>_<YYYYMMDD>.csv (label = can0, can1 or ecan), appended across runs.
Summary later:  python3 ft_noise_report.py
"""
import time
from pathlib import Path

import numpy as np

AXES = ("fx", "fy", "fz", "tx", "ty", "tz")
HEADER = ["time", "label", "n"] + [f"{a}_{s}" for s in ("mean", "std", "pp") for a in AXES]
LOG_DIR = Path(__file__).resolve().parent / "logs" / "ft_noise"


class NoiseLogger:
    def __init__(self, label, directory=LOG_DIR, window_s=1.0):
        self.label = label
        self.directory = Path(directory)
        self.window_s = window_s
        self.samples = []
        self.window_start = None
        self.file = None
        self.path = None

    def add(self, w):
        """w: Wrench with .time (Unix s) and fx..tz."""
        if self.window_start is None:
            self.window_start = w.time
        elif w.time - self.window_start >= self.window_s:
            self.flush()
            self.window_start = w.time
        self.samples.append((w.fx, w.fy, w.fz, w.tx, w.ty, w.tz))

    def flush(self):
        if len(self.samples) < 2:
            self.samples = []
            return
        a = np.asarray(self.samples)
        self.samples = []
        self._open(self.window_start)
        cells = [f"{self.window_start:.3f}", self.label, str(len(a))]
        cells += [f"{v:.4f}" for v in a.mean(axis=0)]
        cells += [f"{v:.5f}" for v in a.std(axis=0)]
        cells += [f"{v:.4f}" for v in a.max(axis=0) - a.min(axis=0)]
        self.file.write(",".join(cells) + "\n")
        self.file.flush()

    def _open(self, t):
        path = self.directory / f"ft_noise_{self.label}_{time.strftime('%Y%m%d', time.localtime(t))}.csv"
        if path == self.path:
            return
        self.close_file()
        self.directory.mkdir(parents=True, exist_ok=True)
        new = not path.exists() or path.stat().st_size == 0
        self.file = open(path, "a", encoding="utf-8")
        if new:
            self.file.write(",".join(HEADER) + "\n")
        self.path = path

    def close_file(self):
        if self.file:
            self.file.close()
        self.file = self.path = None

    def close(self):
        self.flush()
        self.close_file()
