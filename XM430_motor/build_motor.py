"""Dynamixel XM430/XH430 motor CAD (with idler) from the ROBOTIS STEP file.

Input : ../XM,H-430_idler.stp  (ROBOTIS assembly: dummy body, 8x M2.5 bolts,
        8x spacer rings, cable cover; 18 solids)
Output: XM430_motor.step  single fused solid, mm
        XM430_motor.stl   mesh, mm
        XM430_motor_m.stl mesh, metres (URDF / simulation)
        XM430_motor_preview.png, motor_spec.json

Frame (unchanged from ROBOTIS file): origin on the horn rotation axis at the
body mid-plane, +Z towards the horn, -Z towards the idler, -Y towards the
cable side of the body. All lengths are mm.

Run with Python containing cadquery, numpy, matplotlib.
"""
from pathlib import Path
import json
import sys

import cadquery as cq
import numpy as np

OUT = Path(__file__).resolve().parent
SRC = OUT.parent / "XM,H-430_idler.stp"
NAME = "XM430_motor"


def load_solids(path):
    shape = cq.importers.importStep(str(path)).val()
    return shape.Solids()


def fuse(solids):
    body = solids[0]
    if len(solids) > 1:
        body = body.fuse(*solids[1:], glue=False).clean()
    return body


def scale_stl(src, dst, k):
    """Copy the mm mesh to metres so both STLs have identical triangles."""
    data = bytearray(src.read_bytes())
    if data[:5] == b"solid" and b"facet" in data[:400]:
        raise RuntimeError("expected binary STL")
    n = int.from_bytes(data[80:84], "little")
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    tris = np.frombuffer(bytes(data[84:84 + 50 * n]), dtype=rec).copy()
    tris["v"] *= k
    dst.write_bytes(bytes(data[:84]) + tris.tobytes())


def bbox(s):
    b = s.BoundingBox()
    return {"min": [b.xmin, b.ymin, b.zmin], "max": [b.xmax, b.ymax, b.zmax],
            "size": [b.xlen, b.ylen, b.zlen]}


def render(shape, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    v, t = shape.tessellate(0.1, 0.2)
    v = np.array([p.toTuple() for p in v])
    tri = v[np.array(t)]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    shade = 0.35 + 0.6 * np.abs(n @ np.array([0.4, -0.5, 0.77]))
    fig = plt.figure(figsize=(15, 5.5))
    views = [(25, -60, "horn side"), (-25, -60, "idler side"), (20, 120, "back")]
    c = (v.min(0) + v.max(0)) / 2
    r = (v.max(0) - v.min(0)).max() / 2
    for k, (el, az, title) in enumerate(views):
        ax = fig.add_subplot(1, 3, k + 1, projection="3d")
        ax.add_collection3d(Poly3DCollection(tri, facecolors=plt.cm.gray(shade), edgecolor="none"))
        ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
        ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
        ax.view_init(el, az); ax.set_title(title)
    plt.tight_layout()
    plt.savefig(path, dpi=90)


def main():
    solids = load_solids(SRC)
    body = fuse(solids)
    out_solids = body.Solids()
    if len(out_solids) == 1:
        body = out_solids[0]
    else:
        body = cq.Compound.makeCompound(out_solids)

    cq.exporters.export(body, str(OUT / f"{NAME}.step"))
    cq.exporters.export(body, str(OUT / f"{NAME}.stl"), tolerance=0.02, angularTolerance=0.1)
    scale_stl(OUT / f"{NAME}.stl", OUT / f"{NAME}_m.stl", 1e-3)

    spec = {
        "source": SRC.name,
        "units": "mm (STEP, XM430_motor.stl), m (XM430_motor_m.stl)",
        "frame": "origin on horn axis at body mid-plane; +Z horn, -Z idler",
        "input_solids": len(solids),
        "output_solids": len(out_solids),
        "valid": bool(body.isValid()),
        "volume_mm3": body.Volume(),
        "bbox_mm": bbox(body),
    }
    (OUT / "motor_spec.json").write_text(json.dumps(spec, indent=2))
    print(json.dumps(spec, indent=2))
    if "--no-preview" not in sys.argv:
        render(body, OUT / f"{NAME}_preview.png")


if __name__ == "__main__":
    main()
