#!/usr/bin/env python3
"""final_1.stl (two-finger assembly) -> one finger on the AFT200, ready for contact_sensing.

python3 finger_part/build_finger_part.py                 # finger on the -Y side of final_1.stl (default)
python3 finger_part/build_finger_part.py --finger yp     # the other finger (+Y side)

Outputs in finger_part/finger_<ym|yp>/ :
  finger_base_m.stl, finger_link1_m.stl, finger_link2_m.stl
                           the three rigid groups on the sensor's tool side, part frame, metres  -> RViz
  sensor_base_m.stl        sensor body, base-side mount parts, cable connector                     -> RViz
  contact_surface_m.npz    outer surface of the finger with region and group per face              -> estimator
  contact_surface_m.stl    the same surface, for checking
  part_spec.json           frames, R_sensor_from_part, joints, masses

Rigid groups (from the CAD):
  0 base   adapter + bracket1 (fixed to the sensor)
  1 link1  motor1 body + link + motor2 body   (turns about the motor1 horn axis = joint 1, ID4)
  2 link2  bracket2 + fingertip               (turns about the motor2 horn axis = joint 2, ID3)
Joint angles follow finger_hw.py / finger_calib.json: 0 = finger straight up from the sensor,
+ = bending towards the other finger of final_1.stl.

Part frame: origin = centre of the sensor tool-side mating face, axes = final_1.stl axes, metres.
Sensor frame (assumed; the real sensor must be mounted to match):
  +Z  sensor axis, from the sensor towards the finger
  +Y  along the joint axes (so the finger bends in the sensor XZ plane)
  +X  the direction the fingertip moves for + joint angles (towards the other finger)
  origin 9.25 mm inside the sensor from the mating face (as for the D60 cylinder)
"""
import argparse
import json
import math
import multiprocessing as mp
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components, shortest_path
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / "final_1.stl"
SENSOR_ORIGIN_DEPTH_MM = 9.25
TOUCH_MM = 1.0  # parts closer than this belong to the same finger
# Major parts in kinematic order are named from their triangle count (final_1.stl export).
NAME_BY_TRIS = {1608: "adapter", 2924: "bracket", 5162: "motor", 1848: "link", 780: "fingertip", 456: "fingertip"}
GROUP_OF_REGION = {"adapter": 0, "bracket1": 0, "motor1": 1, "link": 1, "motor2": 1, "bracket2": 2, "fingertip": 2}
GROUP_NAMES = ["base", "link1", "link2"]
MOTOR_MASS_KG = 0.082  # XM430-W350
PRINT_DENSITY_KG_M3 = 1000.0  # other parts: rough guess (printed, partly hollow); refine by weighing
REC = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])


def read_stl(path):
    data = Path(path).read_bytes()
    count = int.from_bytes(data[80:84], "little")
    return np.frombuffer(data, dtype=REC, count=count, offset=84)["v"].astype(float)


def write_stl(path, tri, header=b"finger part frame, metres"):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-30
    rec = np.zeros(len(tri), dtype=REC)
    rec["normal"], rec["v"] = n, tri
    with open(path, "wb") as f:
        f.write(header.ljust(80, b" ")[:80])
        f.write(np.uint32(len(tri)).tobytes())
        f.write(rec.tobytes())


def unit(v):
    return v / np.linalg.norm(v)


def face_normals(tri):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    a = np.linalg.norm(n, axis=1)
    return n / (a[:, None] + 1e-30), a / 2


def components(tri):
    """Connected component label per triangle (shared vertices)."""
    _, inv = np.unique(np.round(tri.reshape(-1, 3), 4), axis=0, return_inverse=True)
    f = inv.ravel().reshape(-1, 3)
    n = f.max() + 1
    g = coo_matrix((np.ones(2 * len(f)), (np.r_[f[:, 0], f[:, 1]], np.r_[f[:, 1], f[:, 2]])), shape=(n, n))
    _, lab = connected_components(g, directed=False)
    return lab[f[:, 0]]


def touch_graph(tri, comp, ids, tol):
    pts = {c: np.unique(tri[comp == c].reshape(-1, 3), axis=0) for c in ids}
    trees = {c: cKDTree(pts[c]) for c in ids}
    lo = {c: pts[c].min(0) for c in ids}
    hi = {c: pts[c].max(0) for c in ids}
    idx = {c: k for k, c in enumerate(ids)}
    rows, cols = [], []
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            if np.any(lo[a] - tol > hi[b]) or np.any(lo[b] - tol > hi[a]):
                continue
            d, _ = trees[b].query(pts[a], distance_upper_bound=tol)
            if np.isfinite(d).any():
                rows.append(idx[a])
                cols.append(idx[b])
    n = len(ids)
    return coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(n, n)), idx


# ---------- visibility (which faces can be touched from outside) ----------
_TREE = None
_DIRS = None


def _init_worker(tri):
    global _TREE, _DIRS
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(tri.reshape(-1, 3), deep=True))
    cells = vtk.vtkCellArray()
    for k in range(len(tri)):
        cells.InsertNextCell(3, (3 * k, 3 * k + 1, 3 * k + 2))
    poly = vtk.vtkPolyData()
    poly.SetPoints(pts)
    poly.SetPolys(cells)
    _TREE = vtk.vtkOBBTree()
    _TREE.SetDataSet(poly)
    _TREE.BuildLocator()
    k = np.arange(96) + 0.5  # Fibonacci sphere
    phi, th = np.arccos(1 - 2 * k / 96), np.pi * (1 + 5 ** 0.5) * k
    _DIRS = np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]


def _visible(args):
    """A face is visible if a ray from it (its normal first, then the outward hemisphere) escapes."""
    import vtk
    centroids, normals = args
    out = np.zeros(len(centroids), bool)
    hit = vtk.vtkPoints()
    for k, (c, n) in enumerate(zip(centroids, normals)):
        start = c + 0.02 * n  # mm, off the face itself
        for d in np.vstack([n, _DIRS[_DIRS @ n > 0.1]]):
            if _TREE.IntersectWithLine(start, start + 600.0 * d, hit, None) == 0:
                out[k] = True
                break
    return out


def visible_faces(occluders, tri):
    n, area = face_normals(tri)
    c = tri.mean(1)
    chunks = np.array_split(np.arange(len(tri)), 64)
    with mp.get_context("fork").Pool(min(16, mp.cpu_count()), initializer=_init_worker, initargs=(occluders,)) as pool:
        parts = pool.map(_visible, [(c[i], n[i]) for i in chunks])
    return np.concatenate(parts) & (area > 1e-10)


# ---------- kinematics ----------
def dominant_dirs(tri, k=3):
    """k orthogonal directions carrying the most flat-face area (box-like parts)."""
    n, a = face_normals(tri)
    dirs, w = [], a.copy()
    for _ in range(k):
        d = np.linalg.eigh((n * w[:, None]).T @ n)[1][:, -1]
        for e in dirs:
            d = d - (d @ e) * e
        d = unit(d)
        dirs.append(d)
        w = a * np.prod([np.abs(n @ e) < 0.95 for e in dirs], axis=0)
    return np.array(dirs)


def motor_frame(tri, up):
    """XM430 in the assembly: (horn axis, long axis pointing 'up', horn centre) in the input units.
    The horn/idler axis is the 42.7 mm direction; the horn centre is 11.25 mm from one end of the 46.5 mm body,
    found from the small horn protrusion that sticks out on one side."""
    v = tri.reshape(-1, 3)
    dirs = dominant_dirs(tri)
    ext = np.array([np.ptp(v @ d) for d in dirs])
    axis = dirs[np.argmin(np.abs(ext - 42.7))]
    long_ = dirs[np.argmin(np.abs(ext - 46.5))]
    long_ = long_ if long_ @ up > 0 else -long_
    s = v @ axis
    lo, hi = s.min(), s.max()
    side = v[s < lo + 3.0] if (s < lo + 3.0).sum() < (s > hi - 3.0).sum() else v[s > hi - 3.0]
    # circle fit of the horn rim in the plane normal to the axis
    e1 = unit(np.cross(axis, long_)); e2 = np.cross(axis, e1)
    P = np.c_[side @ e1, side @ e2]
    sol = np.linalg.lstsq(np.c_[2 * P, np.ones(len(P))], (P ** 2).sum(1), rcond=None)[0]
    centre = sol[0] * e1 + sol[1] * e2 + ((v @ axis).mean()) * axis  # on the axis, at the body mid-plane
    return axis, long_, centre


def signed_angle(a, b, axis):
    """angle from a to b about axis (rad), using the components normal to axis."""
    a = a - (a @ axis) * axis
    b = b - (b @ axis) * axis
    return math.atan2(np.cross(a, b) @ axis, a @ b)


def closed_volume(tri):
    """(volume, centroid) of a closed triangle mesh (input units)."""
    v6 = np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2]))
    vol = v6.sum() / 6
    if abs(vol) < 1e-12:
        return 0.0, tri.reshape(-1, 3).mean(0)
    cen = (v6[:, None] * tri.sum(1)).sum(0) / (24 * vol)
    return abs(vol), cen


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stl", default=str(SOURCE))
    ap.add_argument("--finger", choices=["ym", "yp"], default="ym", help="finger whose sensor is on the -Y / +Y side")
    args = ap.parse_args()
    out_dir = HERE / f"finger_{args.finger}"
    out_dir.mkdir(exist_ok=True)

    tri_all = read_stl(args.stl)
    comp_all = components(tri_all)
    ids_all = np.unique(comp_all)
    g, idx = touch_graph(tri_all, comp_all, ids_all, TOUCH_MM)
    _, group_all = connected_components(g, directed=False)
    sensors = [c for c in ids_all if (comp_all == c).sum() == max(np.bincount(comp_all))]
    sensors.sort(key=lambda c: tri_all[comp_all == c].reshape(-1, 3).mean(0)[1])
    sensor = sensors[0] if args.finger == "ym" else sensors[-1]
    other_sensor = sensors[-1] if args.finger == "ym" else sensors[0]
    keep = group_all[[idx[c] for c in comp_all]] == group_all[idx[sensor]]
    tri, comp = tri_all[keep], comp_all[keep]
    ids = np.unique(comp)
    print(f"finger {args.finger}: {len(ids)} parts, {len(tri)} triangles, sensor component {sensor}")

    # ----- sensor axis and mating face -----
    s_tri = tri[comp == sensor]
    nu, area = face_normals(s_tri)
    axis = np.linalg.eigh((nu * area[:, None]).T @ nu)[1][:, -1]
    other = tri[comp != sensor].reshape(-1, 3) @ axis
    if np.median(other) > np.median(s_tri.reshape(-1, 3) @ axis):
        axis = -axis  # +axis: from the finger to the sensor
    z_sensor = -axis  # sensor +Z: towards the finger
    h_mate = (s_tri.reshape(-1, 3) @ axis).min()
    e1 = unit(np.cross(axis, [1.0, 0, 0])); e2 = np.cross(axis, e1)
    v = s_tri.reshape(-1, 3)
    P = np.c_[v @ e1, v @ e2]
    sol = np.linalg.lstsq(np.c_[2 * P, np.ones(len(P))], (P ** 2).sum(1), rcond=None)[0]
    radius = float(np.sqrt(sol[2] + sol[:2] @ sol[:2]))
    centre = sol[0] * e1 + sol[1] * e2 + h_mate * axis
    print(f"sensor axis {axis.round(4)}, body radius {radius:.2f} mm, mating face centre {centre.round(3)} mm")

    tool = [c for c in ids if c != sensor and (tri[comp == c].reshape(-1, 3) @ axis).max() <= h_mate + 0.05]
    base_side = [c for c in ids if c not in tool]

    def radial(c):
        q = tri[comp == c].reshape(-1, 3) - centre
        return np.linalg.norm(q - np.outer(q @ axis, axis), axis=1).max()
    connector = max(base_side, key=radial)

    # ----- regions: major parts along the chain; small parts join a major (below) -----
    tool_ids = np.array(tool)
    gt, idt = touch_graph(tri, comp, np.r_[sensor, tool_ids], TOUCH_MM)
    hops = shortest_path(gt, unweighted=True, directed=False, indices=0)
    diag = {c: np.linalg.norm(np.ptp(tri[comp == c].reshape(-1, 3), axis=0)) for c in tool}
    majors = sorted([c for c in tool if diag[c] > 45.0],
                    key=lambda c: (hops[idt[c]], -(tri[comp == c].mean(1) @ axis).mean()))
    names = [NAME_BY_TRIS.get(int((comp == c).sum()), f"part{c}") for c in majors]
    numbered, k = [], {}
    for nm in names:
        if names.count(nm) > 1 and nm != "fingertip":
            k[nm] = k.get(nm, 0) + 1
            nm = f"{nm}{k[nm]}"
        numbered.append(nm)
    region_names = list(dict.fromkeys(numbered))
    if set(region_names) != set(GROUP_OF_REGION):
        raise SystemExit(f"unexpected part layout {region_names}; update GROUP_OF_REGION")
    region_of = {c: region_names.index(nm) + 1 for c, nm in zip(majors, numbered)}
    group_of = {c: GROUP_OF_REGION[nm] for c, nm in zip(majors, numbered)}

    # Small parts: the rigid group whose orientation matches theirs (the groups differ by rotations about the
    # joint axes), then the nearest major part of that group. Symmetric parts (no clear match): nearest major.
    group_dirs = {gi: np.vstack([dominant_dirs(tri[comp == c]) for c in majors if group_of[c] == gi])
                  for gi in range(3)}
    major_trees = {c: cKDTree(tri[comp == c].reshape(-1, 3)) for c in majors}
    for c in tool:
        if c in region_of:
            continue
        n, a = face_normals(tri[comp == c])
        score = []
        for gi in range(3):
            match = np.abs(n @ group_dirs[gi].T).max(axis=1) > math.cos(math.radians(0.7))
            score.append((a * match).sum() / a.sum())
        order = np.argsort(score)[::-1]
        pts = tri[comp == c].reshape(-1, 3)
        cands = [m for m in majors if score[order[0]] - score[order[1]] < 0.05 or group_of[m] == order[0]]
        best = min(cands, key=lambda m: major_trees[m].query(pts)[0].min())
        region_of[c], group_of[c] = region_of[best], group_of[best]
    print("regions:", {nm: [int(c) for c in tool if region_of[c] == i + 1] for i, nm in enumerate(region_names)})
    print("groups :", {GROUP_NAMES[gi]: [int(c) for c in tool if group_of[c] == gi] for gi in range(3)})

    # ----- joints from the motor horns -----
    motor1 = majors[numbered.index("motor1")]
    motor2 = majors[numbered.index("motor2")]
    a1, long1, p1 = motor_frame(tri[comp == motor1], z_sensor)
    a2, long2, p2 = motor_frame(tri[comp == motor2], z_sensor)
    # + joint angle = fingertip moves towards the other finger
    q = tri_all[comp_all == other_sensor].reshape(-1, 3).mean(0) - tri[comp == sensor].reshape(-1, 3).mean(0)
    toward = unit(q - (q @ z_sensor) * z_sensor)
    a1 = a1 if np.cross(a1, z_sensor) @ toward > 0 else -a1
    a2 = a2 if a2 @ a1 > 0 else -a2
    # Straight pose: link1 (motor1 long axis) along sensor +Z; link2 along link1.
    theta1 = signed_angle(z_sensor, long1, a1)
    link2_tri = tri[np.isin(comp, [c for c in tool if group_of[c] == 2])]
    tip = link2_tri.reshape(-1, 3)
    far = tip[np.argsort(np.linalg.norm(np.cross(tip - p2, a2), axis=1))[-200:]].mean(0)  # far end of link2
    theta2 = signed_angle(long2, far - p2, a2)
    b2 = dominant_dirs(tri[comp == majors[numbered.index("bracket2")]])
    face_angles = sorted((math.degrees(signed_angle(long2, d, a2)) for d in b2 for d in (d, -d)
                          if abs(d @ a2) < 0.5), key=abs)
    print(f"joint1: axis {a1.round(4)} through {p1.round(2)} mm, CAD angle {math.degrees(theta1):.2f} deg")
    print(f"joint2: axis {a2.round(4)} through {p2.round(2)} mm, CAD angle {math.degrees(theta2):.2f} deg "
          f"(tip direction; bracket2 faces at {[round(x, 1) for x in face_angles]} deg)")

    # ----- sensor frame: Y along the joint axes, X = bending direction -----
    x_sensor = unit(np.cross(a1, z_sensor))
    x_sensor = unit(x_sensor - (x_sensor @ z_sensor) * z_sensor)
    y_sensor = np.cross(z_sensor, x_sensor)
    R = np.vstack([x_sensor, y_sensor, z_sensor])  # r_S = R r_B + p   (B axes = STL axes)
    p = [0.0, 0.0, SENSOR_ORIGIN_DEPTH_MM / 1000]
    print(f"joint axis in sensor frame: {(R @ a1).round(4)} (should be ~ +Y)")

    # ----- masses -----
    mass = np.zeros(3)
    moment = np.zeros((3, 3))
    for c in tool:
        vol, cen = closed_volume(tri[comp == c])
        m = MOTOR_MASS_KG if c in (motor1, motor2) else vol * 1e-9 * PRINT_DENSITY_KG_M3
        mass[group_of[c]] += m
        moment[group_of[c]] += m * cen
    com = moment / np.maximum(mass, 1e-12)[:, None]
    print("mass [g]:", dict(zip(GROUP_NAMES, (mass * 1000).round(1))))

    # ----- contact surface: per rigid group, faces visible from outside that group -----
    # (faces hidden only by another group can come into view when the joints move, so they are kept)
    to_part = lambda x: (x - centre) / 1000.0  # mm, STL frame -> m, part frame (same axes)
    surf, surf_region, surf_group = [], [], []
    for gi in range(3):
        mask = np.isin(comp, [c for c in tool if group_of[c] == gi])
        body = tri[mask]
        write_stl(out_dir / f"finger_{GROUP_NAMES[gi]}_m.stl", to_part(body))
        print(f"visibility test, {GROUP_NAMES[gi]}: {len(body)} faces ...", flush=True)
        vis = visible_faces(body, body)
        surf.append(body[vis])
        surf_region.append([region_of[c] for c in comp[mask][vis]])
        surf_group.append(np.full(vis.sum(), gi))
        print(f"  {vis.sum()} visible")
    surf = np.concatenate(surf)
    surf_region = np.concatenate(surf_region).astype(np.int32)
    surf_group = np.concatenate(surf_group).astype(np.int32)

    surf_m = to_part(surf)
    verts, inv = np.unique(np.round(surf_m.reshape(-1, 3), 9), axis=0, return_inverse=True)
    faces = inv.ravel().reshape(-1, 3)
    nrm, _ = face_normals(surf_m)
    np.savez_compressed(out_dir / "contact_surface_m.npz", vertices_m=verts, faces=faces, face_normals=nrm,
                        face_centroids_m=surf_m.mean(1), face_region=surf_region, face_group=surf_group,
                        region_names=np.array(region_names))
    write_stl(out_dir / "sensor_base_m.stl", to_part(tri[~np.isin(comp, tool)]))
    write_stl(out_dir / "contact_surface_m.stl", surf_m)
    for old in ("finger_body_m.stl",):
        (out_dir / old).unlink(missing_ok=True)

    spec = {
        "source": str(Path(args.stl).name),
        "finger": args.finger,
        "part_frame": {
            "origin": "centre of the AFT200 tool-side mating face (finger adapter side)",
            "axes": "same as final_1.stl",
            "unit": "m",
            "origin_in_source_mm": centre.round(4).tolist(),
        },
        "sensor_frame_assumed": {
            "z": "sensor axis, from the sensor towards the finger",
            "y": "along the joint axes",
            "x": "direction the fingertip moves for + joint angles (towards the other finger in final_1.stl)",
            "origin": f"{SENSOR_ORIGIN_DEPTH_MM} mm inside the sensor from the mating face",
        },
        "R_sensor_from_part": R.round(6).tolist(),
        "p_sensor_to_part_m": p,
        "sensor_body_radius_mm": round(radius, 2),
        "regions": {str(i + 1): nm for i, nm in enumerate(region_names)},
        "faces_by_region": {nm: int((surf_region == i + 1).sum()) for i, nm in enumerate(region_names)},
        "kinematics": {
            "groups": GROUP_NAMES,
            "group_parent_joint": [None, 0, 1],
            "joints": [
                {"name": "joint1", "motor_id": 4, "axis_part": a1.round(6).tolist(),
                 "point_part_m": to_part(p1).round(6).tolist(), "cad_angle_deg": round(math.degrees(theta1), 3)},
                {"name": "joint2", "motor_id": 3, "axis_part": a2.round(6).tolist(),
                 "point_part_m": to_part(p2).round(6).tolist(), "cad_angle_deg": round(math.degrees(theta2), 3)},
            ],
            "angle_convention": "deg; 0 = straight up from the sensor, + = bending towards sensor +X; "
                                "rotation of a group = (angle - cad_angle) about axis_part through point_part_m",
            "mass_kg": mass.round(5).tolist(),
            "com_part_m": to_part(com).round(6).tolist(),
            "mass_note": f"motors {MOTOR_MASS_KG} kg each, other parts {PRINT_DENSITY_KG_M3} kg/m^3 (guess)",
        },
        "parts": {"sensor": int(sensor), "connector": int(connector), "tool_side": [int(c) for c in tool],
                  "base_side": [int(c) for c in base_side],
                  "group_of_part": {str(int(c)): int(group_of[c]) for c in tool}},
    }
    (out_dir / "part_spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
    print(json.dumps({k: spec[k] for k in ("R_sensor_from_part", "faces_by_region")}, indent=1))
    print(json.dumps(spec["kinematics"], indent=1))
    print("written to", out_dir)


if __name__ == "__main__":
    main()
