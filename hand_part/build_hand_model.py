#!/usr/bin/env python3
"""Two-finger hand (L2_80_revised/stl/final_1.stl, mm, CAD frame) -> RViz display model.

World frame: the long leg of the L-plate lies on the RViz grid (z = 0), plate centred on the origin.
    world x = -CAD z (along the long leg), world y = CAD y, world z = CAD x (up)
The sensors stand on the short leg: sensor -X points up, sensor +Z (towards the finger) = world +x,
sensor +Y = world +y. Seen from +x (the RViz default camera): left (world -y) = can0, motors ID 1, 2;
right (world +y) = can1, motors ID 3, 4. Joint angles: 0 = finger straight along sensor +Z (world +x),
+ = bend towards the other finger.

    python3 build_hand_model.py      # writes hand_world_m.stl and hand.json next to this file
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "contact_sensing"))
from contact_estimator import load_stl_triangles  # noqa: E402

SRC = HERE.parent / "L2_80_revised (1)" / "L2_80_revised" / "stl" / "final_1.stl"  # 2026-11-25: 20 mm adapter
# world placement kept from the first hand model (sensors stay where they were; the plate is the same)
SHIFT_M = np.array([-0.09663, -0.0015, 0.14428])
# rows: world axes in CAD coordinates
R_WORLD_FROM_CAD = np.array([[0.0, 0.0, -1.0],
                             [0.0, 1.0, 0.0],
                             [1.0, 0.0, 0.0]])
# frame the link split below was written in (L-plate lying flat); only used to find parts and pivots
R_SPLIT_FROM_CAD = np.array([[0.0, 0.0, -1.0],
                             [0.0, 1.0, 0.0],
                             [1.0, 0.0, 0.0]])
# fitted from the mesh (mm): disc centre x, y; mounting face (against the plate) z, tool face z
SENSORS_CAD = {
    "left": {"centre": [-37.75, -57.85], "z_mount": 42.9, "z_tool": 23.37, "can": "can0", "motor_ids": [1, 2],
             "topic": "/aft200/wrench"},
    "right": {"centre": [-37.75, 62.15], "z_mount": 42.9, "z_tool": 23.37, "can": "can1", "motor_ids": [3, 4],
              "topic": "/aft200_2/wrench"},
}
# sensor axes in CAD (columns x, y, z): z = towards the finger (CAD -z), -x = up (CAD +x), y = z cross x = CAD +y
R_CAD_FROM_SENSOR = np.array([[-1.0, 0.0, 0.0],
                              [0.0, 1.0, 0.0],
                              [0.0, 0.0, -1.0]]).T


def write_stl(path, tri):
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
    rec = np.zeros(len(tri), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as f:
        f.write(b"hand_world_m".ljust(80, b" "))
        f.write(np.uint32(len(tri)).tobytes())
        f.write(rec.tobytes())


# which motor drives which joint (proximal = joint1, next to the sensor). Right finger = the earlier one-finger
# setup (ID4 lower/proximal, ID3 upper); left by analogy (ID2 proximal, ID1 distal): check by moving each motor.
JOINT_IDS = {"left": [2, 1], "right": [4, 3]}


def components(tri):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    key = np.round(tri.reshape(-1, 3) * 1e5).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel().reshape(-1, 3)
    n = inv.max() + 1
    g = coo_matrix((np.ones(2 * len(inv)), (np.r_[inv[:, 0], inv[:, 1]], np.r_[inv[:, 1], inv[:, 2]])), shape=(n, n))
    return connected_components(g, directed=False)[1][inv[:, 0]]


def split_links(w):
    """Group label per triangle: 0 base; 1/2 left link1/link2; 3/4 right link1/link2. Joint pivots (world m).

    Parts are connected mesh components. Per finger, by a part centre's distance from the sensor centre (in the
    x-y plane): up to the joint1 horn bracket -> base, from the distal motor's bracket on -> link2, between -> link1. Joint axes = motor horn
    centres (circle fit on the motor's underside), axis = world z.
    """
    lab = components(w)
    n = np.bincount(lab)
    group = np.zeros(len(w), int)
    pivots = {}
    biggest = int(np.argmax(n))
    for side, sgn, g1 in (("left", -1, 1), ("right", 1, 3)):
        motors = []
        for c in np.flatnonzero(n == 5162):  # the XM430 bodies
            if sgn * w[lab == c][:, :, 1].mean() > 0:
                motors.append(c)
        sc = np.array([w.reshape(-1, 3)[:, 0].min() + 0.02, sgn * 0.06])  # roughly the sensor centre (x-y)

        def dist(c):
            return float(np.linalg.norm(w[lab == c].reshape(-1, 3).mean(0)[:2] - sc))
        motors.sort(key=dist)
        piv = []
        for c in motors:
            p = w[lab == c].reshape(-1, 3)
            lo, hi = p.min(0), p.max(0)
            q = p[(p[:, 2] < lo[2] + 0.005) & (p[:, 0] > lo[0] + 0.002) & (p[:, 0] < hi[0] - 0.002)
                  & (p[:, 1] > lo[1] + 0.002) & (p[:, 1] < hi[1] - 0.002)]
            a = np.c_[2 * q[:, 0], 2 * q[:, 1], np.ones(len(q))]
            cx, cy, _ = np.linalg.lstsq(a, (q[:, :2] ** 2).sum(1), rcond=None)[0]
            piv.append([float(cx), float(cy), float((lo[2] + hi[2]) / 2)])
        pivots[side] = piv
        y1, y2 = (float(np.linalg.norm(np.array(p[:2]) - sc)) for p in piv)
        for c in np.unique(lab):
            if c == biggest:
                continue
            tri = lab == c
            cen = w[tri].reshape(-1, 3).mean(0)
            if sgn * cen[1] <= 0.015 or cen[0] < -0.105 + w.reshape(-1, 3)[:, 0].min() * 0:  # other side
                continue
            if w[tri][:, :, 0].max() < (w.reshape(-1, 3)[:, 0].min() + 0.055):  # sensor/adapter stack at the plate
                continue
            ay = float(np.linalg.norm(cen[:2] - sc))
            if c in motors:
                group[tri] = g1
            elif ay <= y1 + 0.001:
                group[tri] = 0
            elif ay < y2 - 0.006:
                group[tri] = g1
            else:
                group[tri] = g1 + 1
    return group, pivots


def volume_centroid(tri):
    """Centroid of the solid enclosed by triangles (signed tetrahedra; mesh-area centroid if not closed)."""
    vol = np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])) / 6
    if abs(vol.sum()) < 1e-12:
        area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        return (tri.mean(1) * area[:, None]).sum(0) / area.sum()
    return (tri.sum(1) / 4 * vol[:, None]).sum(0) / vol.sum()


def write_contact_mesh(path, tri, group):
    """Contact-search mesh in the world frame (CAD pose) for ContactEstimator: group 0 = parts bolted to the
    sensor, 1 = link1, 2 = link2."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    keep = np.linalg.norm(n, axis=1) > 1e-12
    tri, group, n = tri[keep], group[keep], n[keep]
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    np.savez(path, vertices_m=tri.reshape(-1, 3), faces=np.arange(3 * len(tri)).reshape(-1, 3), face_normals=n,
             face_centroids_m=tri.mean(1), face_region=np.ones(len(tri), np.int32), face_group=group.astype(np.int32),
             region_names=np.array(["finger"]))


def main():
    tri = load_stl_triangles(SRC) / 1000.0
    ws = tri @ R_SPLIT_FROM_CAD.T
    vs = ws.reshape(-1, 3)
    shift_s = SHIFT_M
    ws += shift_s
    group_s, pivots_s = split_links(ws)  # groups 1, 2: CAD -y finger; 3, 4: CAD +y finger
    w = tri @ R_WORLD_FROM_CAD.T
    v = w.reshape(-1, 3)
    shift = shift_s
    w += shift
    to_world = R_WORLD_FROM_CAD @ R_SPLIT_FROM_CAD.T
    write_stl(HERE / "hand_world_m.stl", w.astype(np.float32))
    names = ["base", "left_link1", "left_link2", "right_link1", "right_link2"]
    group = group_s  # 1, 2: world -y = left; 3, 4: world +y = right
    for g, nm in enumerate(names):
        write_stl(HERE / f"{nm}.stl", w[group == g].astype(np.float32))
    fingers = {}
    straight = np.array([1.0, 0.0, 0.0])  # sensor +Z
    for side, cad_side, sgn, g1 in (("left", "left", -1, 1), ("right", "right", 1, 3)):
        p1, p2 = (to_world @ (np.array(p) - shift_s) + shift for p in pivots_s[cad_side])
        inward = np.array([0.0, -sgn, 0.0])  # towards the other finger

        def angle(d):
            return math.degrees(math.atan2(d @ inward, d @ straight))
        def link_angle(g, piv, sel=None):  # main axis of the link's vertices (x-y), pointing away from its pivot
            q = w[group == g if sel is None else sel].reshape(-1, 3)[:, :2] - piv[:2]
            c = q.mean(0)
            d = np.linalg.svd(q - c, full_matrices=False)[2][0]
            d = d if d @ c > 0 else -d
            return angle(np.array([d[0], d[1], 0.0]))
        a1 = link_angle(g1, p1)
        # link2 by its horn bracket (same part on both fingers); the fingertips differ (one is bent), which
        # tilted the whole-link axis by ~7 deg
        lab = components(w)
        cnt = np.bincount(lab)
        brackets = [c for c in np.unique(lab[group == g1 + 1]) if cnt[c] == 2924]
        near = min(brackets, key=lambda c: np.linalg.norm(w[lab == c].reshape(-1, 3).mean(0)[:2] - p2[:2]))
        a2 = link_angle(None, p2, lab == near) - a1
        fingers[side] = {"links": [names[g1], names[g1 + 1]], "motor_ids": JOINT_IDS[side],
                         "pivots_world_m": [list(np.round(p1, 5)), list(np.round(p2, 5))],
                         # rotation axis so that + = bend towards the other finger
                         "axis_world": [0.0, 0.0, float(-sgn)],
                         "cad_deg": [round(a1, 2), round(a2, 2)]}

    # contact meshes: each finger with the parts between it and its sensor (everything beyond the tool face)
    lab = components(w)
    plate = int(np.argmax(np.bincount(lab)))
    spec = json.loads((HERE.parent / "finger_part" / "finger_ym" / "part_spec.json").read_text())["kinematics"]
    for side, sgn, g1 in (("left", -1, 1), ("right", 1, 3)):
        tool_x = (R_WORLD_FROM_CAD @ np.array([0.0, 0.0, SENSORS_CAD[side]["z_tool"] / 1000.0]) + shift)[0]
        fixed = np.zeros(len(w), bool)
        for c in np.unique(lab[group == 0]):
            sel = lab == c
            if c != plate and sgn * w[sel][:, :, 1].mean() > 0.015 and w[sel][:, :, 0].min() > tool_x - 0.0005:
                fixed |= sel & (group == 0)
        sub = np.where(fixed, 0, np.where(group == g1, 1, np.where(group == g1 + 1, 2, -1)))
        m = sub >= 0
        write_contact_mesh(HERE / f"contact_{side}.npz", w[m], sub[m])
        fingers[side]["contact_mesh"] = f"contact_{side}.npz"
        fingers[side]["mass_kg"] = spec["mass_kg"][1:]  # link1, link2 (same links as the one-finger setup)
        fingers[side]["com_world_m"] = [volume_centroid(w[group == g]).round(5).tolist() for g in (g1, g1 + 1)]
        print(f"  contact_{side}.npz: {m.sum()} faces ({fixed.sum()} fixed to the sensor)")

    sensors = {}
    for name, s in SENSORS_CAD.items():
        tool = np.array([*s["centre"], s["z_tool"]]) / 1000.0
        mount = np.array([*s["centre"], s["z_mount"]]) / 1000.0
        sensors[name] = {
            "can": s["can"], "motor_ids": s["motor_ids"], "topic": s["topic"],
            "tool_face_world_m": (R_WORLD_FROM_CAD @ tool + shift).round(5).tolist(),
            "mount_face_world_m": (R_WORLD_FROM_CAD @ mount + shift).round(5).tolist(),
            "R_world_from_sensor": (R_WORLD_FROM_CAD @ R_CAD_FROM_SENSOR).round(6).tolist(),
            "diameter_m": 0.0764,
            # moment origin of the sensor: 9.25 mm inside the tool face (one-finger p_sensor_to_part_m)
            "origin_world_m": (R_WORLD_FROM_CAD @ (tool + np.array([0.0, 0.0, 0.00925])) + shift).round(5).tolist(),
        }
    size = (v.max(0) - v.min(0)).round(4).tolist()
    (HERE / "hand.json").write_text(json.dumps({
        "source": str(SRC.relative_to(HERE.parent)), "mesh": "hand_world_m.stl", "size_world_m": size,
        "R_world_from_cad": R_WORLD_FROM_CAD.tolist(), "shift_m": shift.round(5).tolist(),
        "note": "long leg on the grid; sensor -X up, +Z = world +x; joint angle 0 = finger straight along sensor +Z, + = towards the other finger",
        "links": names, "fingers": fingers,
        "sensors": sensors}, indent=1), encoding="utf-8")
    print(f"{len(tri)} triangles, size {size} m -> hand_world_m.stl, hand.json")
    for name, s in sensors.items():
        print(f"  {name}: {s['can']} motors {s['motor_ids']} tool face at {s['tool_face_world_m']} m")
    for side, f in fingers.items():
        print(f"  {side} joints (IDs {f['motor_ids']}): pivots {f['pivots_world_m']} CAD angles {f['cad_deg']} deg")
    for g, nm in enumerate(names):
        print(f"  {nm}: {(group == g).sum()} triangles")


if __name__ == "__main__":
    main()
