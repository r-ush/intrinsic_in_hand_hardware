#!/usr/bin/env python3
"""Finger mesh -> surface cells for the particle filter (one particle = one cell).

    python3 mesh_prep.py                 # both fingers: cff_left.npz, cff_right.npz, preview_<side>.png
    python3 mesh_prep.py --side left
Run once; again only when hand_part/contact_<side>.npz changes. No robot or ROS needed, nothing else is written.

The CAD triangles are very uneven (median edge 1.2 mm, longest 56 mm) and many are inside the assembly, so:
  1. sample points densely over all triangles
  2. keep the points that can be touched: seen from outside from at least --min-open of the directions in front of
     the surface, in at least one of several joint poses (a bracket hides different faces as the joint turns)
  3. group the kept points into even cells of about the area of a 3.6 mm triangle (the paper's mesh size)
  4. list, for every cell, the cells within --reach along the surface and their distance (for moving particles)
There is no remeshing library on this PC, so a cell is a small patch with a centre and a normal, not a triangle.

cff_<side>.npz (m; mesh-file pose, i.e. CAD joint angles; move with finger_link_poses like the contact mesh):
  cell_pos_m, cell_normal, cell_area_m2, cell_group (0 fixed, 1 link1, 2 link2), cell_open (0..1)
  nb_indptr, nb_indices, nb_dist_m      neighbours of cell i: indices[indptr[i]:indptr[i+1]] (CSR, includes i itself)
  surf_pos_m, surf_group, surf_cell     dense points; surf_cell = cell number, -1 = cannot be touched
  meta                                  json: parameters and sha256 of the source mesh
"""
import argparse
import hashlib
import json
import math
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree

from finger_kinematics import finger_link_poses

HERE = Path(__file__).resolve().parent
HAND = HERE.parent / "mujoco_robot" / "robotmeshes"
SAMPLE_M = 0.0005  # spacing of the dense points
PIXEL_M = 0.0007  # depth-image pixel of the visibility test (> SAMPLE_M, so that surfaces have no holes)
DIRECTIONS = 120
MAX_TILT_DEG = 75.0  # a push comes from within this angle of the surface normal
NORMAL_M = 0.002  # turning the normal by 1 rad counts like this much distance: cells do not wrap around edges
# (proximal, distal) joint angles [deg] for the visibility test; spread over the range in hand_calib.json
POSES_DEG = [(-80, -100), (-40, -50), (0, 0), (40, 50), (80, 100)]


def sample_triangles(tri, step):
    """Points on rows parallel to each triangle's longest edge, about `step` apart. -> points, triangle index, area."""
    edge = np.linalg.norm(tri[:, [1, 2, 0]] - tri, axis=2)
    k = edge.argmax(1)
    i = np.arange(len(tri))
    a, b, c = tri[i, k], tri[i, (k + 1) % 3], tri[i, (k + 2) % 3]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    length = edge.max(1)
    rows = np.maximum(np.ceil(2 * area / length / step), 1).astype(int)
    t_i = np.repeat(i, rows)
    r = np.arange(len(t_i)) - np.repeat(np.cumsum(rows) - rows, rows)
    s = (r + 0.5) / rows[t_i]  # 0 = longest edge, 1 = opposite corner
    cols = np.maximum(np.ceil(length[t_i] * (1 - s) / step), 1).astype(int)
    row_i = np.repeat(np.arange(len(t_i)), cols)
    q = np.arange(len(row_i)) - np.repeat(np.cumsum(cols) - cols, cols)
    u = ((q + 0.5) / cols[row_i])[:, None]
    s, ti = s[row_i][:, None], t_i[row_i]
    p = (1 - u) * (a[ti] + s * (c[ti] - a[ti])) + u * (b[ti] + s * (c[ti] - b[ti]))
    # area of each point: its row's share of the triangle, split evenly along the row
    ra = area[t_i] * (2 * (1 - (r + 0.5) / rows[t_i])) / rows[t_i]
    return p, ti, (ra / cols)[row_i]


def sphere_directions(n):
    k = np.arange(n) + 0.5
    z = 1 - 2 * k / n
    phi = k * math.pi * (1 + math.sqrt(5))
    return np.c_[np.sqrt(1 - z * z) * np.cos(phi), np.sqrt(1 - z * z) * np.sin(phi), z]


def open_fraction(job):
    """Share of the directions in front of each point from which it is seen (one joint pose)."""
    p, n, blockers = job
    solid = np.vstack([p, blockers])
    seen, total = np.zeros(len(p), np.float32), np.zeros(len(p), np.float32)
    cos_min = math.cos(math.radians(MAX_TILT_DEG))
    for d in sphere_directions(DIRECTIONS):
        x = np.cross(d, [0.0, 0.0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0.0, 0.0])
        x /= np.linalg.norm(x)
        uv = np.floor(solid @ np.c_[x, np.cross(d, x)] / PIXEL_M).astype(np.int64)
        uv -= uv.min(0)
        pix = uv[:, 0] * (uv[:, 1].max() + 1) + uv[:, 1]
        depth = solid @ d
        top = np.full(pix.max() + 1, -np.inf)
        np.maximum.at(top, pix, depth)
        cos = n @ d
        f = np.flatnonzero(cos > cos_min)
        slope = np.sqrt(np.maximum(1 - cos[f] ** 2, 0)) / cos[f]  # depth change of the surface itself inside a pixel
        total[f] += 1
        seen[f] += depth[f] >= top[pix[f]] - (0.0003 + 1.5 * PIXEL_M * slope)
    return seen / np.maximum(total, 1)


def visibility(p, n, group, finger, sensor):
    """Best open fraction of each point over POSES_DEG. The sensor hides the back of the adapter."""
    r = np.arange(-sensor["diameter_m"] / 2, sensor["diameter_m"] / 2, SAMPLE_M)
    yy, zz = (g.ravel() for g in np.meshgrid(r, r))
    inside = np.hypot(yy, zz) <= sensor["diameter_m"] / 2
    rot = np.array(sensor["R_world_from_sensor"])
    disc = np.array(sensor["tool_face_world_m"]) + np.c_[yy, zz, np.full(len(yy), -0.0005)][inside] @ rot.T
    jobs = []
    for q in POSES_DEG:
        pp, nn = p.copy(), n.copy()
        for g, (_, rot, t) in enumerate(finger_link_poses(finger, dict(zip(finger["motor_ids"], q))), start=1):
            m = group == g
            pp[m], nn[m] = p[m] @ rot.T + t, n[m] @ rot.T
        jobs.append((pp, nn, disc))
    with ProcessPoolExecutor(max_workers=len(jobs)) as pool:
        return np.max(list(pool.map(open_fraction, jobs)), axis=0)


def make_cells(p, n, area, cell_area, rng):
    """Even cells over the points: Poisson-disk start, then a few rounds of re-centring. -> centre index, cell of point."""
    x = np.c_[p, NORMAL_M * n]
    tree = cKDTree(x)
    radius = 0.85 * math.sqrt(cell_area * 2 / math.sqrt(3))  # below the hexagonal spacing of that cell area
    free = np.ones(len(x), bool)
    centres = []
    for i in rng.permutation(len(x)):
        if free[i]:
            centres.append(i)
            free[tree.query_ball_point(x[i], radius)] = False
    centres = np.array(centres)
    for _ in range(8):
        cell = cKDTree(x[centres]).query(x)[1]
        w = np.bincount(cell, area, len(centres))
        mean = np.stack([np.bincount(cell, area * x[:, k], len(centres)) for k in range(6)], 1) / w[:, None]
        # nearest own point to the mean, so that a centre always lies on the surface
        order = np.lexsort((((x - mean[cell]) ** 2).sum(1), cell))
        centres = order[np.r_[True, np.diff(cell[order]) > 0]]
    return centres, cKDTree(x[centres]).query(x)[1]


def neighbours(p, n, group, spacing, reach):
    """Distance along the surface between cells of the same link up to `reach` (CSR arrays)."""
    i, j = cKDTree(p).query_pairs(2.0 * spacing, output_type="ndarray").T
    ok = (group[i] == group[j]) & ((n[i] * n[j]).sum(1) > -0.3)  # not straight through a thin wall
    i, j = i[ok], j[ok]
    graph = coo_matrix((np.linalg.norm(p[i] - p[j], axis=1), (i, j)), shape=(len(p), len(p))).tocsr()
    ptr, idx, dist = [0], [], []
    for start in range(0, len(p), 500):
        d = dijkstra(graph, directed=False, indices=np.arange(start, min(start + 500, len(p))), limit=reach)
        for row in d:
            k = np.flatnonzero(np.isfinite(row))
            idx.append(k), dist.append(row[k]), ptr.append(ptr[-1] + len(k))
    pieces = connected_components(graph, directed=False)[1]
    return np.array(ptr), np.concatenate(idx).astype(np.int32), np.concatenate(dist).astype(np.float32), pieces


def preview(path, tri, normals, tri_group, p, n, cell, group, centre):
    """Before (CAD triangles) / after (cells), seen from two sides."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.collections import PolyCollection
    base = np.array([[0.65, 0.65, 0.65], [0.40, 0.62, 0.92], [0.96, 0.64, 0.35]])
    fig, axes = plt.subplots(2, 2, figsize=(18, 13))
    for row, view in zip(axes, ([0.35, -0.75, 0.6], [0.35, 0.75, 0.6])):
        v = np.array(view) / np.linalg.norm(view)
        r = np.cross([0, 0, 1.0], v)
        r /= np.linalg.norm(r)
        u = np.cross(v, r)
        light = (v + 0.5 * u - 0.3 * r) / np.linalg.norm(v + 0.5 * u - 0.3 * r)
        m = normals @ v > 0
        o = np.argsort((tri[m] @ v).mean(1))
        t, c = tri[m][o] * 1000, base[tri_group[m][o]] * (0.4 + 0.6 * np.clip(normals[m][o] @ light, 0, 1))[:, None]
        row[0].add_collection(PolyCollection(np.stack([t @ r, t @ u], -1), facecolors=c.clip(0, 1),
                                             edgecolors=(0, 0, 0, 0.7), linewidths=0.15))
        # after: nearest point per pixel, dark red where the surface was removed, a dot on every visible cell centre
        px = 0.0006
        ij = np.floor(np.c_[p @ r, p @ u] / px).astype(int)
        lo = ij.min(0)
        ij -= lo
        shape = ij.max(0) + 1
        flat = ij[:, 0] * shape[1] + ij[:, 1]
        order = np.lexsort((p @ v, flat))
        last = order[np.r_[np.diff(flat[order]) > 0, True]]
        col = base[group[last]]
        col[cell[last] < 0] = [0.55, 0.0, 0.0]
        col = col * (0.45 + 0.55 * np.clip(n[last] @ light, 0, 1))[:, None]
        img = np.ones((shape[0] * shape[1], 3))
        img[flat[last]] = col.clip(0, 1)
        ext = [lo[0] * px * 1000, (lo[0] + shape[0]) * px * 1000, lo[1] * px * 1000, (lo[1] + shape[1]) * px * 1000]
        row[1].imshow(img.reshape(*shape, 3).transpose(1, 0, 2), origin="lower", extent=ext)
        top = np.full(shape[0] * shape[1], -np.inf)
        top[flat[last]] = p[last] @ v
        dots = centre[(p[centre] @ v > top[flat[centre]] - 0.001) & (n[centre] @ v > 0)]
        row[1].scatter(p[dots] @ r * 1000, p[dots] @ u * 1000, s=2.5, c="black", linewidths=0)
        for ax in row:
            ax.set_xlim(ext[0] - 3, ext[1] + 3), ax.set_ylim(ext[2] - 3, ext[3] + 3)
            ax.set_aspect("equal"), ax.axis("off")
    axes[0, 0].set_title(f"Before: {len(tri):,} CAD triangles, uneven", fontsize=13)
    axes[0, 1].set_title(f"After: {cell.max() + 1:,} even cells (dot = cell centre, dark red = removed)", fontsize=13)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def build(side, a):
    t0 = time.time()
    src = HAND / f"contact_{side}.npz"
    hand = json.loads((HAND / "hand.json").read_text(encoding="utf-8"))
    with np.load(src) as mesh:
        tri = mesh["vertices_m"][mesh["faces"]]
        normals, tri_group = mesh["face_normals"], mesh["face_group"]
    p, ti, area = sample_triangles(tri, SAMPLE_M)
    n, group = normals[ti], tri_group[ti]
    print(f"[{side}] 삼각형 {len(tri):,}개 → 표면 점 {len(p):,}개 (넓이 {area.sum() * 1e4:.0f} cm²)", flush=True)
    open_ = visibility(p, n, group, hand["fingers"][side], hand["sensors"][side])
    keep = open_ >= a.min_open
    print(f"[{side}] 만질 수 있는 넓이 {area[keep].sum() * 1e4:.0f} cm² ({area[keep].sum() / area.sum() * 100:.0f}%), "
          f"나머지는 안쪽이라 뺌  ({time.time() - t0:.0f}초)", flush=True)

    cell_area = math.sqrt(3) / 4 * (a.edge_mm / 1000) ** 2
    rng = np.random.default_rng(0)
    surf_cell = np.full(len(p), -1, np.int32)
    centre = []
    for g in np.unique(group):  # links separately: a cell never spans two links
        k = np.flatnonzero(keep & (group == g))
        c, cell = make_cells(p[k], n[k], area[k], cell_area, rng)
        surf_cell[k] = cell + len(centre)
        centre.extend(k[c])
    centre = np.array(centre)
    on = surf_cell >= 0
    size = np.bincount(surf_cell[on], area[on], len(centre))
    spacing = math.sqrt(cell_area * 2 / math.sqrt(3))
    ptr, idx, dist, pieces = neighbours(p[centre], n[centre], group[centre], spacing, a.reach_mm / 1000)
    meta = {"source": src.name, "sha256": hashlib.sha256(src.read_bytes()).hexdigest(), "edge_mm": a.edge_mm,
            "min_open": a.min_open, "reach_mm": a.reach_mm, "poses_deg": POSES_DEG,
            "cad_deg": hand["fingers"][side]["cad_deg"], "made": time.ctime()}
    out = a.out / f"cff_{side}.npz"
    np.savez_compressed(out, cell_pos_m=p[centre], cell_normal=n[centre], cell_area_m2=size, cell_group=group[centre],
                        cell_open=open_[centre], nb_indptr=ptr, nb_indices=idx, nb_dist_m=dist,
                        surf_pos_m=p.astype(np.float32), surf_group=group.astype(np.int8), surf_cell=surf_cell,
                        meta=np.array(json.dumps(meta)))
    mm2 = size * 1e6
    print(f"[{side}] 칸 {len(centre):,}개 (고정부/링크1/링크2 {np.bincount(group[centre]).tolist()}), "
          f"칸 넓이 중앙값 {np.median(mm2):.1f} mm² (5~95%: {np.percentile(mm2, 5):.1f}~{np.percentile(mm2, 95):.1f})")
    big = np.bincount(pieces)
    print(f"[{side}] 이웃 표: 칸마다 {a.reach_mm:g} mm 안에 평균 {len(idx) / len(centre):.0f}칸, "
          f"이어진 덩어리 {len(big)}개 (가장 큰 것 {np.sort(big)[::-1][:5].tolist()})")
    preview(a.out / f"preview_{side}.png", tri, normals, tri_group, p, n, surf_cell, group, centre)
    print(f"[{side}] 저장: {out} ({out.stat().st_size / 1e6:.1f} MB), preview_{side}.png  ({time.time() - t0:.0f}초)",
          flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--side", choices=("left", "right", "both"), default="both")
    ap.add_argument("--edge-mm", type=float, default=3.6, help="cell area = triangle of this edge (paper: 3.6)")
    ap.add_argument("--min-open", type=float, default=0.15, help="touchable if seen from this share of directions")
    ap.add_argument("--reach-mm", type=float, default=25.0, help="neighbour table radius along the surface")
    ap.add_argument("--out", type=Path, default=HERE)
    a = ap.parse_args()
    for side in ("left", "right") if a.side == "both" else (a.side,):
        build(side, a)


if __name__ == "__main__":
    main()
