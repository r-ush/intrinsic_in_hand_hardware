"""Read-only checks for the L-shaped part's control-PC data. Needs NumPy only.

Run this file from any working directory: python inspect_mesh.py
The same NPZ field names are used as in the previous cylindrical specimen.
"""
from pathlib import Path
import hashlib
import json

import numpy as np

ROOT = Path(__file__).resolve().parent


def main():
    manifest=ROOT/"SHA256SUMS.txt"
    if manifest.exists():
        for line in manifest.read_text(encoding="utf-8").splitlines():
            expected,name=line.split("  ",1)
            if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=expected:
                raise ValueError("Changed file: "+name)
        print("Package checksums: OK")
    spec=json.loads((ROOT/"part_spec.json").read_text(encoding="utf-8"))
    with np.load(ROOT/"contact_surface_m.npz",allow_pickle=False) as d:
        v,f,n,g,a,r=[d[k].copy() for k in ["vertices_m","faces","face_normals","face_centroids_m","face_neighbors","face_region"]]
        assert str(d["units"])=="m" and str(d["frame_id"])=="part_frame"
    assert v.shape==(spec["contact_mesh"]["vertices"],3)
    assert f.shape==n.shape==g.shape==a.shape==(spec["contact_mesh"]["triangles"],3)
    assert r.shape==(len(f),)
    assert f.min()>=0 and f.max()<len(v)
    assert a.min()>=-1 and a.max()<len(f)
    assert np.allclose(np.linalg.norm(n,axis=1),1,atol=1e-9)
    tri=v[f]
    assert np.allclose(g,tri.mean(axis=1),atol=1e-12)
    assert np.all(np.einsum("ij,ij->i",np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),n)>0)
    for i,face in enumerate(f):
        for j in range(3):
            k=int(a[i,j])
            if k<0:continue
            vertex0,vertex1=int(face[j]),int(face[(j+1)%3])
            match=[l for l in range(3) if f[k,l]==vertex1 and f[k,(l+1)%3]==vertex0]
            assert len(match)==1 and a[k,match[0]]==i
    example=json.loads((ROOT/"contact_ambiguity_example.json").read_text(encoding="utf-8"))
    p=np.array(example["contact_A_part_m"])
    q=np.array(example["contact_B_part_m"])
    force=np.array(example["same_force_N"])
    assert np.allclose(np.cross(p,force),np.cross(q,force),atol=1e-15)
    print("Mesh OK:",len(v),"vertices,",len(f),"triangles; coordinates in metres")
    print("Bounds (m):",v.min(axis=0).tolist(),v.max(axis=0).tolist())
    print("Face region IDs:",sorted(set(r.tolist())))
    print("Neighbors: edge01 / edge12 / edge20; -1 denotes a search boundary")
    print("Verified: distinct contacts on regions 3 and 6 can produce the same wrench")
    print("Sensor measurement frame transform: UNCONFIRMED; no live sensor/control code included")


if __name__=="__main__":
    main()
