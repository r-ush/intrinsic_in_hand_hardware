#!/usr/bin/env python3
"""Fit the finger model (finger_ym/) to heights measured on the real finger.

Measured with a ruler, finger straight, from the sensor top (mating) face, mm:
  adapter top 9, ID4 (lower, joint1) horn centre 41.6, ID3 (upper, joint2) horn centre 150, top 231.398.
The CAD gives 9, 37.0, 149.0, 230.5. Every vertex, joint point and centre of mass is moved along the finger
(sensor Z in the straight pose) by one piecewise-linear map through these pairs; sideways sizes are kept.
Rotations (joint axes, cad angles, R_sensor_from_part) do not change, only positions.

python3 warp_to_measured.py    # reads finger_ym_cad/ (original copy, made on first run), writes finger_ym/
"""
import json
import shutil
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "contact_sensing"))
from contact_estimator import load_config, load_stl_triangles, rotation_sensor_from_part  # noqa: E402
import contact_node as cn  # noqa: E402
from build_finger_part import write_stl  # noqa: E402

MEASURED_MM = {0.0: 0.0, 9.0: 9.0, "joint1": 41.6, "joint2": 150.0, "top": 231.398}


def main():
    out, src = HERE / "finger_ym", HERE / "finger_ym_cad"
    if not src.exists():
        shutil.copytree(out, src)
    cfg = load_config(HERE.parent / "contact_sensing" / "contact_config.json", "finger")
    rot = rotation_sensor_from_part(cfg)
    spec = json.loads((src / "part_spec.json").read_text(encoding="utf-8"))
    kin_spec = spec["kinematics"]

    def poses_for(joints):
        kin = {"joints": [(np.array(j["axis_part"]), np.array(j["point_part_m"]), j["cad_angle_deg"], j["name"])
                          for j in joints]}
        return cn.ContactNode.group_poses(types.SimpleNamespace(kin=kin), [0.0, 0.0])

    old = poses_for(kin_spec["joints"])

    def straight(v, g, poses):  # reference part frame -> straight pose, sensor axes, origin at the mating face
        r, t = poses[g]
        return (np.asarray(v) @ r.T + t) @ rot.T

    def unstraight(s, g, poses):
        r, t = poses[g]
        return ((np.asarray(s) @ rot) - t) @ r

    # CAD heights of the landmarks
    j_old = [straight(j["point_part_m"], k, old)[2] * 1000 for k, j in enumerate(kin_spec["joints"])]
    mesh = np.load(src / "contact_surface_m.npz")
    tops = [straight(mesh["vertices_m"][mesh["faces"][mesh["face_group"] == g]].reshape(-1, 3), g, old)[:, 2].max()
            for g in range(3)]
    top_old = max(tops) * 1000
    knots_old = [0.0, 9.0, j_old[0], j_old[1], top_old]
    knots_new = [0.0, 9.0, MEASURED_MM["joint1"], MEASURED_MM["joint2"], MEASURED_MM["top"]]
    print("CAD  mm:", np.round(knots_old, 1).tolist())
    print("real mm:", knots_new)

    def warp(s):
        s = np.array(s, float, ndmin=2)
        z = s[:, 2] * 1000
        lo, hi = knots_old[-2:], knots_new[-2:]
        znew = np.interp(z, knots_old, knots_new)
        above = z > knots_old[-1]  # extrapolate with the last segment's slope
        znew[above] = hi[1] + (z[above] - lo[1]) * (hi[1] - hi[0]) / (lo[1] - lo[0])
        s[:, 2] = znew / 1000
        return s

    # new joint points (each in its carrying group's reference frame, poses rebuilt in order)
    joints = [dict(j) for j in kin_spec["joints"]]
    for k in range(len(joints)):
        new_s = warp(straight(kin_spec["joints"][k]["point_part_m"], k, old))[0]
        joints[k]["point_part_m"] = unstraight(new_s, k, poses_for(joints)).round(6).tolist()
    new = poses_for(joints)

    def remap(v, g):
        return unstraight(warp(straight(v, g, old)), g, new)

    # contact surface
    verts = mesh["vertices_m"].copy()
    vg = np.full(len(verts), -1)
    for g in range(3):
        vg[mesh["faces"][mesh["face_group"] == g].ravel()] = g
    for g in range(3):
        verts[vg == g] = remap(mesh["vertices_m"][vg == g], g)
    tri = verts[mesh["faces"]]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
    arrays = {k: mesh[k] for k in mesh.files}
    arrays.update(vertices_m=verts, face_normals=n, face_centroids_m=tri.mean(axis=1))
    np.savez(out / "contact_surface_m.npz", **arrays)
    write_stl(out / "contact_surface_m.stl", tri)

    for g, name in enumerate(["finger_base_m.stl", "finger_link1_m.stl", "finger_link2_m.stl"]):
        t = load_stl_triangles(src / name)
        write_stl(out / name, remap(t.reshape(-1, 3), g).reshape(-1, 3, 3))

    kin_spec = dict(kin_spec, joints=joints)
    kin_spec["com_part_m"] = [remap(c, g)[0].round(6).tolist() for g, c in enumerate(kin_spec["com_part_m"])]
    spec["kinematics"] = kin_spec
    spec["measured_fit"] = {"cad_mm": np.round(knots_old, 2).tolist(), "measured_mm": knots_new,
                            "note": "warp_to_measured.py: positions along the finger mapped CAD -> measured"}
    (out / "part_spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")

    # check
    j_new = [straight(j["point_part_m"], k, new)[2] * 1000 for k, j in enumerate(joints)]
    top_new = max(straight(verts[mesh["faces"][mesh["face_group"] == g]].reshape(-1, 3), g, new)[:, 2].max()
                  for g in range(3)) * 1000
    print(f"check: joint1 {j_new[0]:.1f}, joint2 {j_new[1]:.1f}, top {top_new:.1f} mm, "
          f"joint distance {np.linalg.norm(straight(joints[1]['point_part_m'], 1, new) - straight(joints[0]['point_part_m'], 0, new)) * 1000:.1f} mm")


if __name__ == "__main__":
    main()
