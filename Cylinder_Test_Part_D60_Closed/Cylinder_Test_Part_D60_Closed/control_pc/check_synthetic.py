"""Offline synthetic geometry/frame checks; no sensor access or robot control.

This checks mathematical consistency on the supplied mesh, not physical accuracy
or a faithful implementation/performance reproduction of the paper's search.
"""
from pathlib import Path
import json

import numpy as np

from inspect_mesh import load_contact_mesh, validate_transform, wrench_to_part, check_calibration

ROOT = Path(__file__).resolve().parent


def synthetic_checks():
    mesh = load_contact_mesh()
    vertices, faces, normals = mesh["vertices_m"], mesh["faces"], mesh["face_normals"]
    tri = vertices[faces]
    edge0 = tri[:, 1] - tri[:, 0]
    edge1 = tri[:, 2] - tri[:, 0]
    d00 = np.einsum("ij,ij->i", edge0, edge0)
    d01 = np.einsum("ij,ij->i", edge0, edge1)
    d11 = np.einsum("ij,ij->i", edge1, edge1)
    denom = d00 * d11 - d01**2
    assert np.all(denom > 1e-20)
    rng = np.random.default_rng(20261110)
    errors, multiplicities = [], []
    for region_id in (1, 2, 3):
        indices = np.flatnonzero(mesh["face_region"] == region_id)
        for face_id in rng.choice(indices, size=80, replace=True):
            weights = rng.uniform(0.2, 0.8, size=3)
            weights /= weights.sum()
            known_point = weights @ tri[face_id]
            normal = normals[face_id]
            tangent = np.cross(normal, [0.3, 0.7, 0.2])
            tangent /= np.linalg.norm(tangent)
            force = -10 * normal + 2 * tangent
            moment = np.cross(known_point, force)
            r0 = np.cross(force, moment) / np.dot(force, force)
            plane_denominator = normals @ force
            candidates = plane_denominator < -0.05 * np.linalg.norm(force)
            ids = np.flatnonzero(candidates)
            lambdas = np.einsum("ij,ij->i", normals[ids], tri[ids, 0] - r0) / plane_denominator[ids]
            intersections = r0 + lambdas[:, None] * force
            delta = intersections - tri[ids, 0]
            d20 = np.einsum("ij,ij->i", delta, edge0[ids])
            d21 = np.einsum("ij,ij->i", delta, edge1[ids])
            u = (d11[ids] * d20 - d01[ids] * d21) / denom[ids]
            v = (d00[ids] * d21 - d01[ids] * d20) / denom[ids]
            inside = (u > -1e-10) & (v > -1e-10) & (u + v < 1 + 1e-10)
            hits = ids[inside]
            hit_points = intersections[inside]
            assert int(face_id) in hits.tolist(), (region_id, face_id, hits)
            error = np.min(np.linalg.norm(hit_points - known_point, axis=1))
            assert error < 1e-9
            errors.append(error)
            multiplicities.append(len(hits))

    # Independent synthetic rigid-frame change, with nonzero translation and
    # a simultaneous force/moment sign reversal, checks the moment-shift sign.
    angle = 0.61
    rz = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
    ry = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])
    R = rz @ ry
    p = np.array([0.012, -0.009, 0.021])
    fB = np.array([-7.0, 3.0, -2.0])
    rB = np.array([0.03, 0.0, 0.04])
    mB = np.cross(rB, fB)
    fS = R @ fB
    mS = R @ mB + np.cross(p, fS)
    saved_fS, saved_mS = fS.copy(), mS.copy()
    out_f, out_m = wrench_to_part(fS, mS, R, p, 1)
    assert np.allclose(out_f, fB, atol=1e-12) and np.allclose(out_m, mB, atol=1e-12)
    flipped_f, flipped_m = -fS, -mS
    saved_flipped_f, saved_flipped_m = flipped_f.copy(), flipped_m.copy()
    out_f2, out_m2 = wrench_to_part(flipped_f, flipped_m, R, p, -1)
    assert np.allclose(out_f2, fB, atol=1e-12) and np.allclose(out_m2, mB, atol=1e-12)
    assert np.array_equal(fS, saved_fS) and np.array_equal(mS, saved_mS)
    assert np.array_equal(flipped_f, saved_flipped_f) and np.array_equal(flipped_m, saved_flipped_m)
    try:
        validate_transform(np.diag([1, 1, -1]), [0, 0, 0])
        raise AssertionError("Reflected coordinate system was accepted")
    except ValueError:
        pass
    config = json.loads((ROOT / "runtime_config.json").read_text(encoding="utf-8"))
    calibration_blocked = False
    try:
        check_calibration(config)
    except ValueError:
        calibration_blocked = True
    result = {
        "scope": "Synthetic numerical consistency only; no physical sensor, no target-PC real-time benchmark, no hardware accuracy claim.",
        "mesh_triangles": len(faces),
        "synthetic_point_contacts": len(errors),
        "contacts_per_region": 80,
        "known_face_recovered_in_all_trials": True,
        "max_numerical_reconstruction_error_m": float(max(errors)),
        "multiple_compressive_intersections_trials": int(np.sum(np.array(multiplicities) > 1)),
        "rigid_frame_rotation_and_moment_origin_shift": "passed",
        "reported_wrench_sign_reversal": "passed",
        "helper_preserves_input_arrays": True,
        "reflection_transform_rejected": True,
        "unconfigured_hardware_calibration_rejected": calibration_blocked,
    }
    return result


if __name__ == "__main__":
    print(json.dumps(synthetic_checks(), indent=2))
