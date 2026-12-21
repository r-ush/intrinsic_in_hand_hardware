"""Read-only mesh/metadata checks; requires only NumPy, no sensor or controller.

Run: python inspect_mesh.py
Optional: python inspect_mesh.py --check-calibration
"""
from pathlib import Path
import argparse
import hashlib
import json

import numpy as np

ROOT = Path(__file__).resolve().parent


def load_contact_mesh(directory=ROOT):
    directory = Path(directory)
    with np.load(directory / "contact_outer_surface_m.npz", allow_pickle=False) as data:
        mesh = {name: data[name].copy() for name in data.files}
    v, f, n, g, adj = (mesh[key] for key in ("vertices_m", "faces", "face_normals", "face_centroids_m", "face_neighbors"))
    assert str(mesh["units"]) == "m"
    assert str(mesh["frame_id"]) == "part_frame"
    assert v.ndim == 2 and v.shape[1] == 3
    assert f.ndim == 2 and f.shape[1] == 3 and f.dtype.kind in "iu"
    assert n.shape == g.shape == adj.shape == f.shape
    assert np.all(np.isfinite(v)) and np.all(np.isfinite(n))
    assert f.min() >= 0 and f.max() < len(v)
    assert np.all((adj >= -1) & (adj < len(f)))
    assert np.allclose(np.linalg.norm(n, axis=1), 1.0, atol=1e-9)
    tri = v[f]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    assert np.all(np.einsum("ij,ij->i", cross, n) > 0)
    assert np.allclose(g, tri.mean(axis=1), atol=1e-12)
    assert np.allclose(v.min(axis=0), [-0.03, -0.03, 0.0025], atol=1e-9)
    assert np.allclose(v.max(axis=0), [0.03, 0.03, 0.08], atol=1e-9)
    for i, face in enumerate(f):
        for j in range(3):
            neighbor = int(adj[i, j])
            if neighbor < 0:
                continue
            a, b = int(face[j]), int(face[(j + 1) % 3])
            other = f[neighbor]
            shared = [k for k in range(3) if int(other[k]) == b and int(other[(k + 1) % 3]) == a]
            assert len(shared) == 1 and adj[neighbor, shared[0]] == i
    return mesh


def verify_file_hashes(directory=ROOT):
    directory = Path(directory)
    manifest = directory / "SHA256SUMS.txt"
    if not manifest.exists():
        return 0
    count = 0
    lines = manifest.read_text(encoding="utf-8").splitlines()
    if not lines:
        raise ValueError("The checksum manifest is empty.")
    for line in lines:
        expected, name = line.split("  ", 1)
        actual = hashlib.sha256((directory / name).read_bytes()).hexdigest()
        if actual != expected:
            raise ValueError(f"Checksum mismatch: {name}. If you intentionally changed a local config, record the change and update the manifest.")
        count += 1
    return count


def validate_transform(R_sensor_from_part, p_sensor_to_part_origin_in_sensor_m):
    R = np.asarray(R_sensor_from_part, dtype=float)
    p = np.asarray(p_sensor_to_part_origin_in_sensor_m, dtype=float)
    if R.shape != (3, 3) or p.shape != (3,) or not np.all(np.isfinite(R)) or not np.all(np.isfinite(p)):
        raise ValueError("Supply measured finite 3x3 R and length-3 p in metres.")
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(R), 1.0, atol=1e-6):
        raise ValueError("R must be a right-handed orthonormal rotation.")
    return R, p


def wrench_to_part(force_sensor_N, torque_sensor_Nm, R_sensor_from_part,
                   p_sensor_to_part_origin_in_sensor_m, reported_wrench_sign_to_external_on_part):
    """Transform a bias/gravity-compensated wrench into the part frame.

    r_S = R_sensor_from_part @ r_B + p_S_to_B_in_S.
    F_B = R.T @ F_S; M_B = R.T @ (M_S - cross(p_S_to_B_in_S, F_S)).
    The sign must be measured: +1 or -1. No unconfirmed frame defaults.
    """
    R, p = validate_transform(R_sensor_from_part, p_sensor_to_part_origin_in_sensor_m)
    if reported_wrench_sign_to_external_on_part not in (-1, 1):
        raise ValueError("Confirm the reported wrench sign (+1 or -1) by a known push.")
    force = np.array(force_sensor_N, dtype=float, copy=True)
    torque = np.array(torque_sensor_Nm, dtype=float, copy=True)
    if force.shape != (3,) or torque.shape != (3,) or not np.all(np.isfinite(force)) or not np.all(np.isfinite(torque)):
        raise ValueError("Force and torque must each be a finite length-3 vector.")
    force *= reported_wrench_sign_to_external_on_part
    torque *= reported_wrench_sign_to_external_on_part
    return R.T @ force, R.T @ (torque - np.cross(p, force))


def check_calibration(config):
    required = ["sensor_frame_id", "R_sensor_from_part", "p_sensor_to_part_origin_in_sensor_m",
                "reported_wrench_sign_to_external_on_part", "measured_sample_rate_hz",
                "force_on_threshold_N", "force_off_threshold_N", "filter_type"]
    missing = [key for key in required if config.get(key) is None]
    if missing:
        raise ValueError("Hardware setup still required: " + ", ".join(missing))
    validate_transform(config["R_sensor_from_part"], config["p_sensor_to_part_origin_in_sensor_m"])
    assert config["reported_wrench_sign_to_external_on_part"] in (-1, 1)
    assert 0 <= config["force_off_threshold_N"] < config["force_on_threshold_N"]
    assert config["measured_sample_rate_hz"] > 0
    if config["calibration_status"] != "HARDWARE_CONFIRMED":
        raise ValueError("Set calibration_status to HARDWARE_CONFIRMED after checking the physical frame and known-contact trials.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-calibration", action="store_true")
    parser.add_argument("--skip-checksums", action="store_true", help="For a documented local edit of runtime_config.json or part_spec.json")
    args = parser.parse_args()
    if not args.skip_checksums:
        print("Verified file checksums:", verify_file_hashes())
    mesh = load_contact_mesh()
    spec = json.loads((ROOT / "part_spec.json").read_text(encoding="utf-8"))
    config = json.loads((ROOT / "runtime_config.json").read_text(encoding="utf-8"))
    print("Mesh OK:", len(mesh["vertices_m"]), "vertices,", len(mesh["faces"]), "triangles")
    print("Coordinates: metres; right-handed part_frame; face indices: zero-based")
    print("Regions:", spec["contact_mesh"]["triangles_by_region"])
    print("Bounds (m):", spec["contact_mesh"]["bounds_m"])
    print("Boundary neighbor: -1 (never use as a Python array index)")
    print("Sensor calibration:", config["calibration_status"])
    if args.check_calibration:
        check_calibration(config)
        print("Calibration fields are structurally complete; physical verification remains the operator's responsibility.")
    else:
        print("This command only checks local files; no live sensor I/O or robot control is included.")


if __name__ == "__main__":
    main()
