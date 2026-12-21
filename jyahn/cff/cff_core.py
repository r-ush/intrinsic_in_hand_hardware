#!/usr/bin/env python3
"""Particle filter for one contact on one finger (after ContactFlowFilter, Han & Kim, IEEE T-RO 2026). No ROS here.

A particle = one surface cell of cff_<side>.npz (mesh_prep.py). Every step (30 Hz), with the corrected wrench:
  0  pressed? |F| above 1.5 N starts, below 1.0 N ends (all particles are dropped)
  1  turn the cells to the present joint angles
  2  move: every particle goes to a nearby cell, Gaussian in the distance along the surface       (paper eq. 21)
  3  add new particles from the present wrench alone, where the force line enters the surface     (dual sampling;
     the paper uses a flow matching network here, one contact can be solved with the line)
  4  weigh: moved particles by how well a push at that cell explains the wrench (friction-cone QP, eq. 22-24),
            new particles by how close they are to the previous ones (eq. 32)
  5  draw 100 particles by weight
  6  contact point = mean of the densest group of particles
Not in the paper: if the moved particles explain the wrench much worse than the new ones for RESTART_FRAMES steps
in a row, the contact has jumped and the filter starts again from the new particles.

    pf = ContactParticleFilter(SurfaceMap("cff_left.npz"), sensor_origin_world)
    est = pf.step(force, moment, poses)     # world axes, moment about the sensor origin; None = not pressed
"""
import itertools
import json
import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

RESTART_FRAMES = 4
RESTART_ERROR = 12.0  # how much worse (QP error, in squared sigmas) counts as "does not explain"
GROUP_M = 0.008  # particles within this distance of the densest one belong to the estimate
LINE_M = 0.0015  # a force line hits a cell when it passes about this close to its centre (cells are ~2.5 mm wide)
MIN_COS = 0.05  # cells facing the push: n . F < -MIN_COS |F| (same as ContactEstimator)
SUBSETS = [list(itertools.combinations(range(4), k)) for k in (1, 2, 3)]


@dataclass
class Estimate:
    point: Optional[np.ndarray]  # world, m; None = pressed, but the force line misses the finger
    force: np.ndarray  # world, N: best push at that point
    link: int  # 0 fixed part, 1 link1, 2 link2, -1 none
    spread: float  # m, standard deviation of the particles around the point
    share: float  # 0..1, weight of the particles that agree on this point
    other: Optional[np.ndarray]  # next best place when share is low
    particles: np.ndarray  # (N, 3) world, m
    restarted: bool


class SurfaceMap:
    """Cells of one finger in the mesh-file pose, and a table for drawing a neighbour at random."""

    def __init__(self, path, move_m=0.003):
        with np.load(path) as f:
            self.pos, self.normal, self.area = f["cell_pos_m"], f["cell_normal"], f["cell_area_m2"]
            self.group = f["cell_group"].astype(int)
            self.ptr, self.idx, dist = f["nb_indptr"], f["nb_indices"], f["nb_dist_m"]
            self.meta = json.loads(str(f["meta"]))
        self.move_m = move_m
        # running sum over all neighbour entries: a neighbour of cell i is drawn by one look-up between ptr[i], ptr[i+1]
        self.cum = np.r_[0.0, np.cumsum(np.exp(-0.5 * (dist / move_m) ** 2) * self.area[self.idx])]
        a = np.where(np.abs(self.normal[:, [2]]) < 0.9, [[0.0, 0.0, 1.0]], [[1.0, 0.0, 0.0]])
        self.t1 = np.cross(self.normal, a)
        self.t1 /= np.linalg.norm(self.t1, axis=1, keepdims=True)
        self.t2 = np.cross(self.normal, self.t1)

    def move(self, cells, rng):
        lo, hi = self.cum[self.ptr[cells]], self.cum[self.ptr[cells + 1]]
        k = np.searchsorted(self.cum, lo + rng.random(len(cells)) * (hi - lo), side="right") - 1
        return self.idx[np.clip(k, self.ptr[cells], self.ptr[cells + 1] - 1)]


class ContactParticleFilter:
    def __init__(self, surface, origin, particles=100, new=64, alpha=0.5, friction=1.0, force_on=1.5, force_off=1.0,
                 sigma_f=(0.10, 0.03), sigma_m=(0.004, 0.0025), seed=0):
        """sigma_f = (N, share of |F|), sigma_m = (N m, m * |F|): how far the corrected wrench may be off. The second
        numbers stand for the calibration error (the force line is ~2.5 mm off in the team's press checks)."""
        self.s, self.origin = surface, np.asarray(origin, float)
        self.count, self.new = particles, new
        self.alpha, self.mu = alpha, friction
        self.on_n, self.off_n = force_on, force_off
        self.sigma_f, self.sigma_m = sigma_f, sigma_m
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reset(self):
        self.cells = None  # cell number of every particle
        self.pressed = False
        self.bad = 0

    # ---------- the pieces ----------
    def _turn(self, poses):
        """Cell centres (from the sensor origin) and normals in world axes at the present joint angles."""
        p, n = np.empty_like(self.s.pos), np.empty_like(self.s.pos)
        for g, (rot, t) in enumerate(poses):
            m = self.s.group == g
            p[m], n[m] = self.s.pos[m] @ rot.T + t - self.origin, self.s.normal[m] @ rot.T
        self.p, self.n = p, n
        self.rots = np.array([rot for rot, _ in poses])

    def _from_line(self, f, m, sf, sm):
        """New particles: shake the wrench, take a cell where each shaken force line enters the surface."""
        norm = np.linalg.norm(f)
        fk = f + sf * self.rng.standard_normal((self.new, 3))
        mk = m + sm * self.rng.standard_normal((self.new, 3))
        fn = np.linalg.norm(fk, axis=1, keepdims=True)
        u, r0 = fk / fn, np.cross(fk, mk) / fn ** 2
        facing = np.flatnonzero(self.n @ f < -MIN_COS * norm)
        # only the cells near the unshaken line can be hit
        near = np.linalg.norm(np.cross(self.p[facing] - np.cross(f, m) / norm ** 2, f / norm), axis=1)
        c = facing[near < 0.004 + 4 * (sm + 0.2 * sf) / norm]
        if not len(c):
            return c
        d = np.linalg.norm(np.cross(self.p[c][None] - r0[:, None], u[:, None]), axis=2)  # line k to cell j
        w = np.exp(-0.5 * (d / LINE_M) ** 2) * (d < 3 * LINE_M)
        cum = np.cumsum(w, axis=1)
        ok = cum[:, -1] > 0  # a line that misses the finger gives no particle
        pick = (cum[ok] < (self.rng.random(ok.sum()) * cum[ok, -1])[:, None]).sum(1)
        return c[np.minimum(pick, len(c) - 1)]

    def explain(self, cells, f, m, sf, sm):
        """Smallest squared error (in sigmas) of the wrench with one push inside the friction cone at each cell,
        and that push. min |W - Q x|^2, x >= 0 with 4 cone edges; the optimum uses at most 3 of them, so all
        groups of 1-3 edges are solved and the best valid one is taken."""
        rot = self.rots[self.s.group[cells]]
        t1 = np.einsum("kij,kj->ki", rot, self.s.t1[cells])
        t2 = np.einsum("kij,kj->ki", rot, self.s.t2[cells])
        n = self.n[cells]
        edges = np.stack([-n + self.mu * t1, -n - self.mu * t1, -n + self.mu * t2, -n - self.mu * t2], 1)  # K, 4, 3
        q = np.concatenate([edges / sf, np.cross(self.p[cells][:, None], edges) / sm], 2)  # K, 4, 6
        b = np.r_[f / sf, m / sm]
        gram, h = q @ q.transpose(0, 2, 1), q @ b
        err, x = np.full(len(cells), b @ b), np.zeros((len(cells), 4))
        row = np.arange(len(cells))
        for subsets in SUBSETS:
            s = np.array(subsets)
            hs = h[:, s]
            sol = np.linalg.solve(gram[:, s[:, :, None], s[:, None, :]], hs[..., None])[..., 0]
            e = np.where((sol >= 0).all(2), b @ b - (hs * sol).sum(2), np.inf)
            k = e.argmin(1)
            better = e[row, k] < err
            err[better] = e[row, k][better]
            x[better] = 0.0
            x[row[better][:, None], s[k[better]]] = sol[row[better], k[better]]
        return err, np.einsum("ki,kij->kj", x, edges)

    # ---------- one step ----------
    def step(self, force, moment, poses):
        f, m = np.asarray(force, float), np.asarray(moment, float)
        norm = float(np.linalg.norm(f))
        if norm <= (self.off_n if self.pressed else self.on_n):  # 0
            self.reset()
            return None
        self.pressed = True
        sf = math.hypot(self.sigma_f[0], self.sigma_f[1] * norm)
        sm = math.hypot(self.sigma_m[0], self.sigma_m[1] * norm)
        self._turn(poses)  # 1
        new = self._from_line(f, m, sf, sm)  # 3
        restarted = False
        if self.cells is None:
            if not len(new):
                return Estimate(None, f, -1, math.nan, 0.0, None, np.zeros((0, 3)), False)
            cells, w = new, np.ones(len(new))
            err, push = self.explain(cells, f, m, sf, sm)
        else:
            moved = self.s.move(self.cells, self.rng)  # 2
            cells = np.r_[moved, new]
            err, push = self.explain(cells, f, m, sf, sm)  # 4
            k = len(moved)
            # the part of the error that no cell can explain (calibration) is the same for all: compare from the best
            w = np.exp(-self.alpha * (err - err.min()))
            before = self.cells[self.rng.integers(len(self.cells), size=len(new))]
            d2 = ((self.p[new] - self.p[before]) ** 2).sum(1)
            w[k:] = np.exp(-0.5 * d2 / self.s.move_m ** 2)
            lost = len(new) and err[:k].min() > err[k:].min() + RESTART_ERROR
            self.bad = self.bad + 1 if lost else 0
            if self.bad >= RESTART_FRAMES or not w.sum() > 0:
                self.bad, restarted = 0, True
                cells, err, push, w = new, err[k:], push[k:], np.ones(len(new))
        w = w / w.sum()
        self.cells = cells[np.searchsorted(np.cumsum(w), (self.rng.random() + np.arange(self.count)) / self.count)
                           .clip(0, len(w) - 1)]  # 5
        return self._summary(cells, w, push, restarted)  # 6

    def _summary(self, cells, w, push, restarted):
        p, g = self.p[cells], self.s.group[cells]
        close = (np.linalg.norm(p[:, None] - p[None], axis=2) < GROUP_M) & (g[:, None] == g[None])
        best = int((close @ w).argmax())
        a = close[best]
        wa = w[a] / w[a].sum()
        point = wa @ p[a]
        spread = math.sqrt(wa @ ((p[a] - point) ** 2).sum(1))
        far = (np.linalg.norm(p - point, axis=1) > 2 * GROUP_M) | (g != g[best])
        other = None
        if w[far].sum() > 0.2:
            other = p[far][(close[np.ix_(far, far)] @ w[far]).argmax()] + self.origin
        return Estimate(point + self.origin, wa @ push[a], int(g[best]), spread, float(w[a].sum()), other,
                        self.p[self.cells] + self.origin, restarted)
