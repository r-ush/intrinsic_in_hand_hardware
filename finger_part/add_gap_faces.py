#!/usr/bin/env python3
"""Add the faces inside the gap between the ID3 motor and the fingertip (inside bracket2) to the contact surface.

The visibility test in build_finger_part.py dropped most faces inside the U-bracket, but a pen tip reaches
them, so a press there found no surface and was shown elsewhere. This adds every face of link1/link2 whose
straight-pose height (from the sensor top) is in GAP_MM and that is not already a contact face.
Region of an added face = region of the nearest existing contact face of the same group.

python3 add_gap_faces.py      # run after warp_to_measured.py; edits finger_ym/contact_surface_m.npz/.stl
"""
import json
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "contact_sensing"))
from contact_estimator import load_config, load_stl_triangles, rotation_sensor_from_part  # noqa: E402
import contact_node as cn  # noqa: E402
from build_finger_part import write_stl  # noqa: E402

GAP_MM = (155.0, 185.0)


def main():
    out = HERE / "finger_ym"
    cfg = load_config(HERE.parent / "contact_sensing" / "contact_config.json", "finger")
    rot = rotation_sensor_from_part(cfg)
    spec = json.loads((out / "part_spec.json").read_text(encoding="utf-8"))["kinematics"]
    kin = {"joints": [(np.array(j["axis_part"]), np.array(j["point_part_m"]), j["cad_angle_deg"], j["name"])
                      for j in spec["joints"]]}
    poses = cn.ContactNode.group_poses(types.SimpleNamespace(kin=kin), [0.0, 0.0])
    mesh = np.load(out / "contact_surface_m.npz")
    arrays = {k: mesh[k] for k in mesh.files}
    if "gap_faces_added" in arrays:
        raise SystemExit("이미 추가되어 있습니다")
    verts, faces = arrays["vertices_m"], arrays["faces"]
    cent, region, group = arrays["face_centroids_m"], arrays["face_region"], arrays["face_group"]

    new_tri, new_reg, new_grp = [], [], []
    for g, name in ((1, "finger_link1_m.stl"), (2, "finger_link2_m.stl")):
        tri = load_stl_triangles(out / name)
        c = tri.mean(axis=1)
        r, t = poses[g]
        z = ((c @ r.T + t) @ rot.T)[:, 2] * 1000
        own = group == g
        sel = np.where((z >= GAP_MM[0]) & (z <= GAP_MM[1]))[0]
        for k in sel:
            dist = np.linalg.norm(cent[own] - c[k], axis=1)
            if dist.min() < 1e-6:
                continue  # already a contact face
            new_tri.append(tri[k])
            new_reg.append(region[own][dist.argmin()])
            new_grp.append(g)
    new_tri = np.array(new_tri)
    n = np.cross(new_tri[:, 1] - new_tri[:, 0], new_tri[:, 2] - new_tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
    base = len(verts)
    arrays.update(
        vertices_m=np.vstack([verts, new_tri.reshape(-1, 3)]),
        faces=np.vstack([faces, base + np.arange(3 * len(new_tri)).reshape(-1, 3)]),
        face_normals=np.vstack([arrays["face_normals"], n]),
        face_centroids_m=np.vstack([cent, new_tri.mean(axis=1)]),
        face_region=np.concatenate([region, new_reg]).astype(region.dtype),
        face_group=np.concatenate([group, new_grp]).astype(group.dtype),
        gap_faces_added=np.array(len(new_tri)),
    )
    np.savez(out / "contact_surface_m.npz", **arrays)
    write_stl(out / "contact_surface_m.stl", arrays["vertices_m"][arrays["faces"]])
    print(f"added {len(new_tri)} faces in {GAP_MM} mm (total {len(arrays['faces'])})")


if __name__ == "__main__":
    main()
