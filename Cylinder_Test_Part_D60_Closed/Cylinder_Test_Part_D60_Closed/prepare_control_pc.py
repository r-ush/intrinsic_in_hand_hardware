"""Create an SI-unit external contact mesh and a portable control-PC bundle.

Authoring dependencies: gmsh, numpy, trimesh, matplotlib.
The resulting runtime NPZ only requires NumPy to load.
"""

from collections import Counter, defaultdict
from pathlib import Path
import hashlib
import json
import shutil
import zipfile

import gmsh
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "control_pc"
NAME = "AFT200_cylinder_D60_H80_closed"
REGIONS = {1: "outer_cylinder", 2: "top_fillet", 3: "top_plane"}


def get_external_mesh():
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("General.NumThreads", 1)
        gmsh.model.occ.importShapes(str(ROOT / f"{NAME}.step"))
        gmsh.model.occ.synchronize()
        selected = []
        for dim, tag in gmsh.model.getEntities(2):
            kind = gmsh.model.getType(dim, tag)
            xmin, ymin, zmin, xmax, ymax, zmax = gmsh.model.getBoundingBox(dim, tag)
            if kind == "Cylinder" and abs(xmin + 30) < 1e-4 and abs(xmax - 30) < 1e-4 and zmax > 79:
                selected.append((tag, 1))
            elif kind == "Torus" and abs(zmin - 79.4) < 1e-4 and abs(zmax - 80) < 1e-4:
                selected.append((tag, 2))
            elif kind == "Plane" and abs(zmin - 80) < 1e-4 and abs(zmax - 80) < 1e-4 and xmax > 29:
                selected.append((tag, 3))
        assert Counter(r for _, r in selected) == {1: 1, 2: 1, 3: 1}, selected
        gmsh.option.setNumber("Mesh.ElementOrder", 1)
        gmsh.option.setNumber("Mesh.Algorithm", 6)
        gmsh.option.setNumber("Mesh.MeshSizeMin", 0.35)
        gmsh.option.setNumber("Mesh.MeshSizeMax", 2.5)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 8)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0)
        gmsh.model.mesh.setSize(gmsh.model.getEntities(0), 2.5)
        gmsh.model.mesh.generate(2)
        tags, xyz, _ = gmsh.model.mesh.getNodes()
        coords = dict(zip(tags.tolist(), np.asarray(xyz).reshape(-1, 3)))
        all_faces, region_ids = [], []
        for tag, region in sorted(selected, key=lambda q: q[1]):
            types, _, nodes_by_type = gmsh.model.mesh.getElements(2, tag)
            for element_type, nodes in zip(types, nodes_by_type):
                assert element_type == 2, element_type
                triangles = np.asarray(nodes).reshape(-1, 3)
                all_faces.extend(triangles.tolist())
                region_ids.extend([region] * len(triangles))
        used_tags = sorted(set(np.asarray(all_faces).ravel().tolist()))
        remap = {tag: i for i, tag in enumerate(used_tags)}
        vertices = np.array([coords[tag] for tag in used_tags], dtype=np.float64) * 0.001
        faces = np.array([[remap[tag] for tag in face] for face in all_faces], dtype=np.int32)
        regions = np.asarray(region_ids, dtype=np.uint8)
        tri = vertices[faces]
        centres = tri.mean(axis=1)
        cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        desired = np.zeros_like(cross)
        radial = np.linalg.norm(centres[:, :2], axis=1)
        for region in REGIONS:
            mask = regions == region
            if region == 1:
                desired[mask, :2] = centres[mask, :2]
            elif region == 2:
                desired[mask, :2] = centres[mask, :2] / radial[mask, None] * (radial[mask, None] - 0.0294)
                desired[mask, 2] = centres[mask, 2] - 0.0794
            else:
                desired[mask, 2] = 1
        reverse = np.einsum("ij,ij->i", cross, desired) < 0
        faces[reverse] = faces[reverse][:, [0, 2, 1]]
        return vertices, faces, regions
    finally:
        gmsh.finalize()


def adjacency_and_boundaries(faces):
    uses = defaultdict(list)
    for i, face in enumerate(faces):
        for j in range(3):
            a, b = int(face[j]), int(face[(j + 1) % 3])
            uses[tuple(sorted((a, b)))].append((i, j, a, b))
    neighbors = np.full(faces.shape, -1, dtype=np.int32)
    boundary = defaultdict(set)
    for edge, records in uses.items():
        assert len(records) <= 2, (edge, records)
        if len(records) == 2:
            (i, j, a, b), (k, l, c, d) = records
            assert a == d and b == c, (edge, records)
            neighbors[i, j], neighbors[k, l] = k, i
        else:
            a, b = edge
            boundary[a].add(b)
            boundary[b].add(a)
    assert all(len(v) == 2 for v in boundary.values())
    seen, loops = set(), 0
    for start in boundary:
        if start in seen:
            continue
        loops += 1
        stack = [start]
        while stack:
            vertex = stack.pop()
            if vertex not in seen:
                seen.add(vertex)
                stack.extend(boundary[vertex] - seen)
    return neighbors, loops, len(boundary)


def save_mesh(vertices, faces, regions):
    tri = vertices[faces]
    centres = tri.mean(axis=1)
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    lengths = np.linalg.norm(cross, axis=1)
    assert np.all(lengths > 1e-14)
    normals = cross / lengths[:, None]
    neighbors, loops, boundary_count = adjacency_and_boundaries(faces)
    assert loops == 5, loops  # Four tool openings and one omitted bottom.
    mesh = trimesh.Trimesh(vertices, faces, process=False)
    assert mesh.is_winding_consistent
    seen, stack = set(), [0]
    while stack:
        i = stack.pop()
        if i not in seen:
            seen.add(i)
            stack.extend(int(j) for j in neighbors[i] if j >= 0 and int(j) not in seen)
    assert len(seen) == len(faces)
    assert not mesh.is_watertight  # Expected for an external contact patch.
    mesh.export(OUT / "contact_outer_surface_m.stl")
    np.savez_compressed(
        OUT / "contact_outer_surface_m.npz",
        vertices_m=vertices, faces=faces, face_normals=normals,
        face_centroids_m=centres, face_neighbors=neighbors, face_region=regions,
        region_names=np.asarray([REGIONS[i] for i in sorted(REGIONS)]),
        units=np.asarray("m"), frame_id=np.asarray("part_frame"),
    )
    # Text arrays make the same indexed mesh directly readable in C++/MATLAB.
    np.savetxt(OUT / "vertices_m.csv", vertices, delimiter=",", fmt="%.16g", header="x_m,y_m,z_m", comments="")
    np.savetxt(OUT / "faces_zero_based.csv", faces, delimiter=",", fmt="%d", header="v0,v1,v2", comments="")
    np.savetxt(OUT / "normals.csv", normals, delimiter=",", fmt="%.16g", header="nx,ny,nz", comments="")
    np.savetxt(OUT / "neighbors_zero_based.csv", neighbors, delimiter=",", fmt="%d", header="edge01,edge12,edge20", comments="")
    np.savetxt(OUT / "face_region.csv", regions, delimiter=",", fmt="%d", header="region_id", comments="")
    edge_lengths = np.linalg.norm(tri - np.roll(tri, -1, axis=1), axis=2).ravel() * 1000
    deviations = []
    # Sampled chord errors to analytic nominal CAD surfaces, not physical accuracy.
    samples = [centres, (tri[:, 0] + tri[:, 1]) / 2, (tri[:, 1] + tri[:, 2]) / 2, (tri[:, 2] + tri[:, 0]) / 2]
    for sample in samples:
        r = np.linalg.norm(sample[:, :2], axis=1)
        deviation = np.zeros(len(faces))
        side = regions == 1
        fillet = regions == 2
        deviation[side] = np.abs(r[side] - 0.030)
        deviation[fillet] = np.abs(np.hypot(r[fillet] - 0.0294, sample[fillet, 2] - 0.0794) - 0.0006)
        deviations.append(deviation)
    stats = {
        "vertices": len(vertices), "triangles": len(faces),
        "triangles_by_region": {REGIONS[r]: int(np.sum(regions == r)) for r in REGIONS},
        "coordinate_unit": "m", "index_base": 0,
        "bounds_m": [vertices.min(axis=0).tolist(), vertices.max(axis=0).tolist()],
        "edge_length_mm_min_median_max": [float(np.min(edge_lengths)), float(np.median(edge_lengths)), float(np.max(edge_lengths))],
        "sampled_nominal_surface_deviation_max_mm": float(np.max(deviations) * 1000),
        "deviation_check": "At each triangle centroid and three edge midpoints; not a full Hausdorff bound or a physical accuracy claim.",
        "connected_components": 1, "boundary_loops": loops, "boundary_edges": boundary_count,
        "watertight": False, "outward_consistent_winding": True,
        "gmsh_authoring_version": gmsh.__version__,
        "gmsh_target_size_max_mm": 2.5,
        "face_neighbor_order": ["edge(v0,v1)", "edge(v1,v2)", "edge(v2,v0)"],
        "boundary_neighbor_sentinel": -1,
    }
    return stats


def preview_mesh(vertices, faces, regions):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(10, 8), dpi=170)
    ax = fig.add_subplot(projection="3d")
    colours = {1: "#2285aa", 2: "#f5ae46", 3: "#43a78b"}
    triangles = vertices[faces] * 1000
    face_colours = [colours[int(region)] for region in regions]
    collection = Poly3DCollection(triangles, facecolor=face_colours, edgecolor="#163347", linewidth=0.13, alpha=1.0)
    ax.add_collection3d(collection)
    ax.set(xlim=(-35, 35), ylim=(-35, 35), zlim=(0, 85), xlabel="part X (mm)", ylabel="part Y (mm)", zlabel="part Z (mm)")
    ax.set_box_aspect((70, 70, 85))
    ax.view_init(elev=29, azim=-58)
    ax.set_title(f"Contact candidate surface | {len(faces):,} triangles\nBlue: outer wall | Gold: rim fillet | Green: top plane", pad=16)
    fig.text(0.5, 0.025, "Access-hole interiors and bottom excluded. Data stored in metres; axes shown in mm.", ha="center", fontsize=10)
    fig.savefig(OUT / "contact_mesh_preview.png", bbox_inches="tight")
    plt.close(fig)


def write_spec(stats):
    source_verification = json.loads((ROOT / "verification.json").read_text(encoding="utf-8"))
    spec = {
        "schema_version": 1,
        "part_id": NAME,
        "nominal_geometry_mm": source_verification["parameters_mm"],
        "manufacturing_stl": {"filename": f"{NAME}.stl", "coordinate_unit": "mm", "triangles": source_verification["stl_triangles"], "watertight": True},
        "contact_mesh": {"filename": "contact_outer_surface_m.npz", **stats},
        "part_frame": {"origin": "Centre of the sensor mating plane", "z_axis": "Towards the top of the specimen", "x_axis": "From centre towards the CAD bolt hole at (+15 mm,0); physically mark this hole as +X", "y_axis": "Right-handed frame; +90 degrees from +X viewed from above (+Z side)", "unit": "m"},
        "mechanical_cad_placement_only": {"translation_mm": [0, 0, 9.25], "warning": "This is not a calibrated sensor wrench-origin offset."},
        "contact_regions": {str(k): v for k, v in REGIONS.items()},
        "excluded_surfaces": ["All tool-access-hole interiors and their entry chamfers", "Bottom, mounting pad, bolt seats, factory screw reliefs"],
        "initial_trial_region": {"region_id": 1, "height_range_m": [0.012, 0.078], "contact_model": "One compressive quasi-static point contact, negligible free contact moment"},
        "physical_measurements_to_record": {"printed_outer_diameter_mm": None, "printed_height_mm": None, "material": None, "layer_height_mm": None, "infill_percent": None, "mass_kg_if_pose_changes": None, "centre_of_mass_in_part_m_if_pose_changes": None},
        "verified": {"nominal_mesh_topology": True, "mechanical_cad_interference": True, "physical_print_dimensions": False, "calibrated_sensor_transform": False, "hardware_contact_accuracy": False, "target_pc_runtime_hz": False},
    }
    (OUT / "part_spec.json").write_text(json.dumps(spec, indent=2, ensure_ascii=False), encoding="utf-8")
    config = {
        "schema_version": 1,
        "mesh": "contact_outer_surface_m.npz",
        "units": {"position": "m", "force": "N", "torque": "N*m", "time": "s"},
        "calibration_status": "UNSET_REQUIRES_HARDWARE_CONFIRMATION",
        "channel_order_after_driver": ["Fx", "Fy", "Fz", "Mx", "My", "Mz"],
        "sensor_frame_id": None,
        "R_sensor_from_part": None,
        "p_sensor_to_part_origin_in_sensor_m": None,
        "reported_wrench_sign_to_external_on_part": None,
        "measured_sample_rate_hz": None,
        "force_on_threshold_N": None,
        "force_off_threshold_N": None,
        "filter_type": None,
        "filter_cutoff_hz": None,
        "initial_contact_region_ids": [1],
        "initial_contact_height_range_m": [0.012, 0.078],
        "gravity_handling": "Stationary fixed-pose tare for first trial; re-tare after changing pose. Moving tests require mass/COM and gravity/inertia compensation.",
        "notes": "Fill measured transform, sign, thresholds and acquisition/filter settings before hardware localisation. Never index a neighbor of -1; it means search boundary.",
    }
    (OUT / "runtime_config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")


def finalize_bundle():
    hashes = {}
    for path in sorted(OUT.rglob("*")):
        if path.is_file() and path.name != "SHA256SUMS.txt" and "__pycache__" not in path.parts:
            hashes[path.relative_to(OUT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    (OUT / "SHA256SUMS.txt").write_text("".join(f"{digest}  {name}\n" for name, digest in hashes.items()), encoding="utf-8")
    target = ROOT / "AFT200_D60_intrinsic_sensing_control_pc.zip"
    with zipfile.ZipFile(target, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(OUT.rglob("*")):
            if path.is_file() and "__pycache__" not in path.parts:
                archive.write(path, "AFT200_D60_control_pc/" + path.relative_to(OUT).as_posix())
    print(f"Bundle: {target} ({target.stat().st_size} bytes)")


def main():
    OUT.mkdir(exist_ok=True)
    vertices, faces, regions = get_external_mesh()
    stats = save_mesh(vertices, faces, regions)
    write_spec(stats)
    preview_mesh(vertices, faces, regions)
    for name in [f"{NAME}.stl", f"{NAME}.step", f"{NAME}_preview.png", "README_제작과_체결.md", "verification.json"]:
        shutil.copyfile(ROOT / name, OUT / name)
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    main()
