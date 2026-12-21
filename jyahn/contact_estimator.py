"""Locate a single point contact on a known surface mesh from a 6-axis wrench.

For one point contact with no free moment, M = c x F. The contact c lies on the wrench
axis r0 + t * F with r0 = F x M / |F|^2, at the triangle where that axis enters the part
(n . F < 0, F being the external force pushing on the part). This is the method of
intrinsic/intrinsic_force_sensing_arbitrarysurface, with a vectorised search over all
triangles in place of the neighbour walk.
"""
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

REGION_NAMES = {1: "outer_cylinder", 2: "top_fillet", 3: "top_plane"}
BARYCENTRIC_TOL = 1e-6


@dataclass(frozen=True)
class Contact:
    status: str  # "ok", "approx", "check_sign" or "none"
    point: Optional[np.ndarray]  # part frame, m
    face: int  # face index in the mesh file, -1 if none
    region: int  # 1, 2, 3, or 0 if none
    free_moment: float  # N*m along the force axis; near 0 for an ideal point contact
    axis_distance: float  # m from the wrench axis to the point; 0 for an exact hit
    # Other surface points the same wrench axis enters (concave parts such as the L-shape):
    # the wrench alone cannot tell them apart. Empty for a unique answer.
    alternatives: tuple = field(default=())


def load_config(path, part=None):
    """Config with the chosen part's entries (mesh, stl, contact_regions, ...) merged on top."""
    path = Path(path).resolve()
    cfg = json.loads(path.read_text(encoding="utf-8"))
    parts = cfg.pop("parts", None)
    if parts:
        name = part or cfg.get("part")
        if name not in parts:
            raise ValueError(f"part '{name}' is not one of {list(parts)} in {path}")
        cfg.update(parts[name])
        cfg["part"] = name
    for key in ("mesh", "stl"):
        cfg[key] = str((path.parent / cfg[key]).resolve())
    if cfg.get("kinematics"):
        cfg["kinematics"] = str((path.parent / cfg["kinematics"]).resolve())
    for item in cfg.get("display_meshes") or []:
        item["file"] = str((path.parent / item["file"]).resolve())
    return cfg


def rotation_sensor_from_part(cfg):
    """R in r_S = R r_B + p: Rz(yaw_deg) @ R_sensor_from_part (identity if not given)."""
    a = math.radians(cfg.get("yaw_deg", 0.0))
    rot = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    if cfg.get("R_sensor_from_part") is not None:
        rot = rot @ np.asarray(cfg["R_sensor_from_part"], float)
    if rot.shape != (3, 3) or not np.allclose(rot.T @ rot, np.eye(3), atol=1e-6) or np.linalg.det(rot) < 0:
        raise ValueError("R_sensor_from_part must be a proper rotation matrix")
    return rot


def wrench_to_part(force_s, moment_s, rot, p, sign):
    """Sensor-frame wrench to the part frame; p goes from the sensor origin to the part origin, in S."""
    force = sign * np.asarray(force_s, float)
    moment = sign * np.asarray(moment_s, float)
    return rot.T @ force, rot.T @ (moment - np.cross(p, force))


def load_stl_triangles(path):
    """Binary STL as an (N, 3, 3) array in the file's units."""
    data = Path(path).read_bytes()
    count = int.from_bytes(data[80:84], "little")
    if len(data) != 84 + 50 * count:
        raise ValueError(f"{path} is not a binary STL")
    record = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    return np.frombuffer(data, dtype=record, count=count, offset=84)["v"].astype(float)


class ContactEstimator:
    def __init__(self, mesh_path, regions=(1, 2, 3), approx_tolerance_m=0.004, min_cos=0.05):
        with np.load(mesh_path, allow_pickle=False) as mesh:
            vertices = mesh["vertices_m"]
            faces = mesh["faces"]
            normals = mesh["face_normals"]
            centroids = mesh["face_centroids_m"]
            region = mesh["face_region"]
            names = [str(n) for n in mesh["region_names"]] if "region_names" in mesh.files else []
            group = mesh["face_group"] if "face_group" in mesh.files else np.zeros(len(faces), int)
        self.region_names = {i + 1: n for i, n in enumerate(names)} or dict(REGION_NAMES)
        keep = np.flatnonzero(np.isin(region, regions))
        if keep.size == 0:
            raise ValueError(f"no faces in regions {regions}")
        tri = vertices[faces[keep]]
        self.face_ids = keep
        self.region = region[keep]
        self.group = group[keep]  # rigid body of each face (moving finger links); 0 for fixed parts
        # Faces in the mesh-file pose; set_group_poses() moves them, the edge dot products stay the same.
        self._ref = (tri[:, 0].copy(), tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0], normals[keep].copy(),
                     centroids[keep].copy())
        self.normals = normals[keep]
        self.centroids = centroids[keep]
        self.v0 = tri[:, 0]
        self.e0 = tri[:, 1] - tri[:, 0]
        self.e1 = tri[:, 2] - tri[:, 0]
        self.d00 = np.einsum("ij,ij->i", self.e0, self.e0)
        self.d01 = np.einsum("ij,ij->i", self.e0, self.e1)
        self.d11 = np.einsum("ij,ij->i", self.e1, self.e1)
        self.denom = self.d00 * self.d11 - self.d01**2
        self.approx_tolerance = approx_tolerance_m
        self.min_cos = min_cos
        self.edge_band = 0.003  # overwritten from contact_config.json by the node
        self.edge_band_near_hole = 0.001
        self.cylinder_edge_snap = False  # D60 cylinder only: label points near the top rim as the edge
        self.ambiguity_separation = 0.005  # m; other axis entries farther than this count as alternatives

    def set_group_poses(self, poses):
        """poses[g] = (R, t): faces of group g go from the mesh-file pose to R x + t (part frame)."""
        v0, e0, e1, n, c = self._ref
        self.v0, self.e0, self.e1 = v0.copy(), e0.copy(), e1.copy()
        self.normals, self.centroids = n.copy(), c.copy()
        for g, (rot, t) in enumerate(poses):
            m = self.group == g
            if not m.any():
                continue
            self.v0[m] = v0[m] @ rot.T + t
            self.e0[m] = e0[m] @ rot.T
            self.e1[m] = e1[m] @ rot.T
            self.normals[m] = n[m] @ rot.T
            self.centroids[m] = c[m] @ rot.T + t

    def _compressive(self, force):
        along = self.normals @ force
        return np.flatnonzero(along < -self.min_cos * np.linalg.norm(force)), along

    def _entry(self, r0, force):
        """(kept-face index, point) where r0 + t * force enters the part, or None."""
        hits = self._entries(r0, force)
        return None if hits is None else (hits[0][0], hits[0][1])

    def _entries(self, r0, force):
        """All (kept-face index, point) where the axis enters a candidate face, nearest first along F."""
        ids, along = self._compressive(force)
        if ids.size == 0:
            return None
        t = np.einsum("ij,ij->i", self.normals[ids], self.v0[ids] - r0) / along[ids]
        points = r0 + t[:, None] * force
        delta = points - self.v0[ids]
        d20 = np.einsum("ij,ij->i", delta, self.e0[ids])
        d21 = np.einsum("ij,ij->i", delta, self.e1[ids])
        u = (self.d11[ids] * d20 - self.d01[ids] * d21) / self.denom[ids]
        v = (self.d00[ids] * d21 - self.d01[ids] * d20) / self.denom[ids]
        inside = np.flatnonzero((u >= -BARYCENTRIC_TOL) & (v >= -BARYCENTRIC_TOL) & (u + v <= 1 + BARYCENTRIC_TOL))
        if inside.size == 0:
            return None
        order = inside[np.argsort(t[inside])]
        return [(ids[k], points[k]) for k in order]

    def estimate(self, force, moment):
        """Contact point in the part frame from a part-frame wrench (N, N*m)."""
        force = np.asarray(force, float)
        moment = np.asarray(moment, float)
        f2 = float(force @ force)
        if not math.isfinite(f2) or f2 <= 1e-12:
            return Contact("none", None, -1, 0, 0.0, math.inf)
        f_norm = math.sqrt(f2)
        r0 = np.cross(force, moment) / f2
        free_moment = float(moment @ force) / f_norm

        hits = self._entries(r0, force)
        if hits is not None:
            k, point = hits[0]
            region = int(self.region[k])
            alternatives = []
            for _, other in hits[1:]:
                if all(np.linalg.norm(other - q) > self.ambiguity_separation for q in [point, *alternatives]):
                    alternatives.append(other.copy())
            if not self.cylinder_edge_snap:
                return Contact("ok", point, int(self.face_ids[k]), region, free_moment, 0.0, tuple(alternatives))
            # 윗면 모서리 근처(EDGE_BAND 이내)에 찍히면 모서리로 표시
            EDGE_BAND = self.edge_band  # 옆면 쪽, 그리고 구멍에서 먼 윗면 쪽 (contact_config.json: edge_band_mm)
            TOP_BAND_NEAR_HOLE = self.edge_band_near_hole  # 구멍 근처 윗면 쪽 (edge_band_near_hole_mm)
            r = math.hypot(point[0], point[1])
            # 윗면 구멍 4개: 중심 반지름 15 mm, 0/90/180/270도 (CAD +X 기준)
            hole_dist = min(math.hypot(point[0] - hx, point[1] - hy)
                            for hx, hy in ((0.015, 0.0), (0.0, 0.015), (-0.015, 0.0), (0.0, -0.015)))
            TOP_BAND = TOP_BAND_NEAR_HOLE if hole_dist < 0.013 else EDGE_BAND
            if (region == 1 and point[2] > 0.080 - EDGE_BAND) or (region == 3 and r > 0.030 - TOP_BAND):
                region = 2
                point = point.copy()
                point[:2] *= 0.030 / max(r, 1e-9)
                point[2] = 0.080
            return Contact("ok", point, int(self.face_ids[k]), region, free_moment, 0.0, tuple(alternatives))
        # The axis only enters the part if the force direction is reversed: wrong wrench sign.
        if self._entry(r0, -force) is not None:
            return Contact("check_sign", None, -1, 0, free_moment, math.inf)

        # Axis passes just outside the searched surface (hole, edge, noise): nearest face centre.
        ids, _ = self._compressive(force)
        if ids.size:
            dist = np.linalg.norm(np.cross(self.centroids[ids] - r0, force), axis=1) / f_norm
            j = int(np.argmin(dist))
            if dist[j] <= self.approx_tolerance:
                k = ids[j]
                return Contact("approx", self.centroids[k].copy(), int(self.face_ids[k]), int(self.region[k]),
                               free_moment, float(dist[j]))
        return Contact("none", None, -1, 0, free_moment, math.inf)
