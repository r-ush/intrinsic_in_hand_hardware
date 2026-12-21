"""One-piece L-profile AFT200 test part; CAD/STL coordinates are millimetres.

Authoring dependencies: cadquery, numpy, trimesh, vtk, gmsh.
The front view is along +Y, with +X to the right and +Z upwards.
"""
from collections import defaultdict
from pathlib import Path
import hashlib
import json
import math
import sys
import zipfile

import cadquery as cq
import gmsh
import numpy as np
import trimesh
import vtk
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

OUT = Path(__file__).resolve().parent
NAME = "AFT200_L_shape_W80_D50_H80"
SENSOR = OUT.parent / "AFT200-D80-C.STEP"
P = {
    "width_x": 80.0, "depth_y": 50.0, "height_z": 80.0,
    "horizontal_leg_thickness": 16.0, "vertical_leg_thickness": 16.0,
    "horizontal_top_z": 18.0, "inner_vertical_x": -24.0,
    "inner_root_radius": 3.0, "outer_edge_radius": 0.6,
    "mating_pad_diameter": 37.0, "mating_pad_height": 2.0,
    "bolt_pcd": 30.0, "clearance_hole_diameter": 5.5,
    "access_hole_diameter": 11.0, "bolt_seat_z": 6.0,
    "access_entry_chamfer": 0.4, "mating_pad_chamfer": 0.2,
    "factory_screw_relief_diameter": 7.2, "factory_screw_relief_depth": 0.4,
    "bolt_length": 12.0, "washer_thickness": 1.0,
    "driver_hex_across_flats": 4.0,
    "stl_linear_tolerance": 0.025, "stl_angular_tolerance_radians": 0.06,
}
BOLTS = [(15., 0.), (0., 15.), (-15., 0.), (0., -15.)]
FACTORY_SCREWS = [(x, y) for x in (-7.07, 7.07) for y in (-7.07, 7.07)]
REGIONS = {
    1: "front_y_negative", 2: "back_y_positive", 3: "outer_left_x_negative",
    4: "inner_upright_x_positive", 5: "upright_top_z_positive",
    6: "horizontal_top_z_positive", 7: "right_end_x_positive",
    8: "concave_root_R3", 9: "rounded_outer_edges_R0p6",
}


def build():
    half_width = P["width_x"] / 2
    bottom = P["mating_pad_height"]
    floor = bottom + P["horizontal_leg_thickness"]
    inner_x = -half_width + P["vertical_leg_thickness"]
    r = P["inner_root_radius"]
    profile = (
        cq.Workplane("XZ").moveTo(-half_width, bottom)
        .lineTo(half_width, bottom).lineTo(half_width, floor)
        .lineTo(inner_x + r, floor)
        .threePointArc((inner_x + r - r/math.sqrt(2), floor + r - r/math.sqrt(2)), (inner_x, floor + r))
        .lineTo(inner_x, P["height_z"]).lineTo(-half_width, P["height_z"]).close()
        .extrude(P["depth_y"] / 2, both=True)
    )
    body = profile.edges().fillet(P["outer_edge_radius"])
    pad = cq.Workplane("XY").circle(P["mating_pad_diameter"]/2).extrude(bottom)
    pad = pad.edges("<Z").chamfer(P["mating_pad_chamfer"])
    part = body.union(pad)
    bores = cq.Workplane("XY").workplane(offset=-1).pushPoints(BOLTS).circle(P["clearance_hole_diameter"]/2).extrude(P["bolt_seat_z"] + 2)
    wells = cq.Workplane("XY").workplane(offset=P["bolt_seat_z"]).pushPoints(BOLTS).circle(P["access_hole_diameter"]/2).extrude(P["height_z"] + 1)
    reliefs = cq.Workplane("XY").workplane(offset=-0.1).pushPoints(FACTORY_SCREWS).circle(P["factory_screw_relief_diameter"]/2).extrude(P["factory_screw_relief_depth"] + 0.1)
    part = part.cut(bores).cut(wells).cut(reliefs).clean()
    entry_edges = part.edges().filter(lambda e: e.geomType() == "CIRCLE" and abs(e.Center().z - floor) < 1e-6 and abs(e.radius() - 5.5) < 1e-6)
    assert entry_edges.size() == 4
    return entry_edges.chamfer(P["access_entry_chamfer"]).val()


def mesh_actor(shape, colour):
    vertices, faces = shape.tessellate(0.10, 0.12)
    points, cells = vtk.vtkPoints(), vtk.vtkCellArray()
    for vertex in vertices:
        points.InsertNextPoint(*vertex.toTuple())
    for face in faces:
        cells.InsertNextCell(3, face)
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(cells)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(poly)
    normals.SetFeatureAngle(45)
    normals.Update()
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(normals.GetOutput())
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().SetColor(*colour)
    actor.GetProperty().SetInterpolationToPhong()
    actor.GetProperty().SetSpecular(0.18)
    return actor


def text_actor(renderer, text, y, size=18):
    actor = vtk.vtkTextActor()
    actor.SetInput(text)
    actor.GetPositionCoordinate().SetCoordinateSystemToNormalizedViewport()
    actor.SetPosition(0.04, y)
    actor.GetTextProperty().SetFontFamilyToArial()
    actor.GetTextProperty().SetFontSize(size)
    actor.GetTextProperty().SetColor(0.10, 0.14, 0.19)
    renderer.AddViewProp(actor)


def render(part, sensor):
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetSize(2100, 1050)
    window.SetMultiSamples(8)
    for i in range(3):
        renderer = vtk.vtkRenderer()
        renderer.SetViewport(i/3, 0, (i+1)/3, 1)
        renderer.SetBackground(0.96, 0.97, 0.985)
        window.AddRenderer(renderer)
        if i == 0:
            renderer.AddActor(mesh_actor(part, (0.12, 0.49, 0.64)))
            position, focal, scale = (0, -240, 40), (0, 0, 40), 72
            title, subtitle = "FRONT VIEW / L PROFILE", "W 80 x H 80 | leg thickness 16 | inner R3 mm"
        elif i == 1:
            renderer.AddActor(mesh_actor(part, (0.12, 0.49, 0.64)))
            position, focal, scale = (150, -220, 175), (0, 0, 37), 82
            title, subtitle = "ONE-PIECE TEST SPECIMEN", "Depth 50 mm | four Dia 11 bolt-access holes"
        else:
            renderer.AddActor(mesh_actor(part.translate((0, 0, 9.25)), (0.12, 0.49, 0.64)))
            renderer.AddActor(mesh_actor(sensor, (0.33, 0.35, 0.39)))
            for x, y in BOLTS:
                washer = cq.Workplane("XY").workplane(offset=15.25).center(x,y).circle(5).circle(2.65).extrude(1).val()
                shaft = cq.Workplane("XY").workplane(offset=4.25).center(x,y).circle(2.5).extrude(12).val()
                head = cq.Workplane("XY").workplane(offset=16.25).center(x,y).circle(4.25).extrude(5).val()
                recess = cq.Workplane("XY").workplane(offset=18.75).center(x,y).polygon(6,4/math.cos(math.pi/6)).extrude(3).val()
                renderer.AddActor(mesh_actor(washer, (0.72,0.75,0.78)))
                renderer.AddActor(mesh_actor(shaft.fuse(head.cut(recess)), (0.77,0.79,0.82)))
            key = cq.Workplane("XY").workplane(offset=18.85).center(-15,0).polygon(6,4/math.cos(math.pi/6)).extrude(90).val()
            renderer.AddActor(mesh_actor(key,(0.89,0.59,0.16)))
            position, focal, scale = (155,-230,150),(0,0,43),90
            title, subtitle = "MOUNTED / STRAIGHT TOOL ACCESS", "AFT200 central output flange | 4 x M5 x 12"
        camera = renderer.GetActiveCamera()
        camera.SetPosition(*position)
        camera.SetFocalPoint(*focal)
        camera.SetViewUp(0,0,1)
        camera.ParallelProjectionOn()
        camera.SetParallelScale(scale)
        renderer.ResetCameraClippingRange()
        text_actor(renderer,title,0.95,22)
        text_actor(renderer,subtitle,0.905,16)
        text_actor(renderer,"mm | origin = centre of sensor mating plane",0.04,15)
    window.Render()
    capture = vtk.vtkWindowToImageFilter()
    capture.SetInput(window)
    capture.ReadFrontBufferOff()
    capture.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(OUT/f"{NAME}_preview.png"))
    writer.SetInputConnection(capture.GetOutputPort())
    writer.Write()
    window.Finalize()


def validate(part, sensor):
    assert part.isValid() and len(part.Solids()) == 1
    mesh = trimesh.load_mesh(OUT/f"{NAME}.stl",process=True)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.is_volume
    assert np.allclose(mesh.bounds,[[-40,-25,0],[40,25,80]],atol=0.02)
    assert len(trimesh.graph.connected_components(mesh.face_adjacency,nodes=np.arange(len(mesh.faces)))) == 1
    assert abs(mesh.volume/part.Volume()-1)<0.001
    mounted = part.translate((0,0,9.25))
    overlap = mounted.intersect(sensor).Volume()
    assert overlap < 1e-6
    housing = cq.Workplane("XY").circle(58).circle(19.3).extrude(3.5).translate((0,0,7.75)).val()
    assert mounted.intersect(housing).Volume()<1e-6
    for x,y in BOLTS:
        path=cq.Workplane("XY").workplane(offset=6.001).center(x,y).circle(5.25).extrude(100).val()
        assert part.intersect(path).Volume()<1e-6
    sensor_holes=[]
    for face in sensor.Faces():
        surface=BRepAdaptor_Surface(face.wrapped)
        if surface.GetType()==GeomAbs_Cylinder:
            cyl=surface.Cylinder()
            point=cyl.Axis().Location()
            direction=cyl.Axis().Direction()
            if abs(cyl.Radius()-2.1)<1e-6 and abs(direction.Z())>0.999 and math.hypot(point.X(),point.Y())<20:
                sensor_holes.append((round(point.X(),4),round(point.Y(),4)))
    assert sorted(set(sensor_holes))==sorted(BOLTS)
    result={
        "part_id":NAME,"parameters_mm":P,"cad_valid":True,"cad_solids":1,
        "stl_watertight":True,"stl_consistent_winding":True,"stl_components":1,
        "stl_triangles":len(mesh.faces),"stl_bounds_mm":mesh.bounds.tolist(),
        "cad_volume_mm3":part.Volume(),"sensor_intersection_volume_mm3":overlap,
        "output_flange_hole_centres_xy_mm":BOLTS,
        "bolt_and_washer_access_verified_diameter_mm":10.5,
        "bolt_nominal_thread_engagement_mm":5.0,
        "housing_nominal_axial_gap_mm":3.5,
        "mechanical_cad_placement_translation_mm":[0,0,9.25],
        "calibrated_sensor_frame_transform":"UNCONFIRMED",
        "physical_print_fit_stiffness_and_accuracy_verified":False,
    }
    (OUT/"verification.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    return result


def region_for_surface(tag):
    kind=gmsh.model.getType(2,tag)
    lo=np.array(gmsh.model.getBoundingBox(2,tag)[:3])
    hi=np.array(gmsh.model.getBoundingBox(2,tag)[3:])
    if hi[2]<=2.6001 or kind=="Cone":
        return None
    if kind=="Plane" and abs(lo[2]-6)<1e-4 and abs(hi[2]-6)<1e-4:
        return None
    # Axial user bolt bores: diameter 11 or 5.5, centred on PCD30.
    if kind=="Cylinder" and any(np.allclose((hi-lo)[:2],[d,d],atol=1e-4) for d in [11,5.5]) and hi[2]<19:
        return None
    if kind=="Plane":
        for axis,value,region in [(1,-25,1),(1,25,2),(0,-40,3),(0,-24,4),(2,80,5),(2,18,6),(0,40,7)]:
            if abs(lo[axis]-value)<1e-4 and abs(hi[axis]-value)<1e-4:
                return region
        raise ValueError(("Unexpected planar contact surface",tag,lo,hi))
    if kind=="Cylinder" and lo[0]>=-24.0001 and hi[0]<=-20.9999 and lo[2]>=17.9999 and hi[2]<=21.0001:
        return 8
    return 9


def prepare_contact_mesh(part):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.option.setNumber("General.NumThreads",1)
        gmsh.model.occ.importShapes(str(OUT/f"{NAME}.step"))
        gmsh.model.occ.synchronize()
        selected=[]
        for _,tag in gmsh.model.getEntities(2):
            region=region_for_surface(tag)
            if region:
                selected.append((tag,region))
        assert set(r for _,r in selected)==set(REGIONS)
        gmsh.option.setNumber("Mesh.MeshSizeMin",0.35)
        gmsh.option.setNumber("Mesh.MeshSizeMax",3.0)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",16)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary",0)
        gmsh.option.setNumber("Mesh.ElementOrder",1)
        gmsh.option.setNumber("Mesh.Algorithm",6)
        gmsh.model.mesh.setSize(gmsh.model.getEntities(0),3.0)
        volumes=gmsh.model.getEntities(3)
        assert len(volumes)==1
        gmsh.model.mesh.setOutwardOrientation(volumes[0][1])
        gmsh.model.mesh.generate(2)
        gmsh.model.mesh.setOutwardOrientation(volumes[0][1])
        node_tags,coords,_=gmsh.model.mesh.getNodes()
        lookup=dict(zip(node_tags.tolist(),np.array(coords).reshape(-1,3)))
        tagged_faces,regions=[],[]
        for tag,region in sorted(selected,key=lambda v:(v[1],v[0])):
            types,_,node_groups=gmsh.model.mesh.getElements(2,tag)
            for element_type,nodes in zip(types,node_groups):
                assert element_type==2
                triangles=np.array(nodes).reshape(-1,3)
                tagged_faces.extend(triangles.tolist())
                regions.extend([region]*len(triangles))
        used=sorted(set(np.array(tagged_faces).ravel().tolist()))
        remap={tag:i for i,tag in enumerate(used)}
        vertices=np.array([lookup[tag] for tag in used])*0.001
        faces=np.array([[remap[tag] for tag in face] for face in tagged_faces],dtype=np.int32)
        regions=np.array(regions,dtype=np.uint8)
    finally:
        gmsh.finalize()
    triangles=vertices[faces]
    centroids=triangles.mean(axis=1)
    crosses=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    norms=np.linalg.norm(crosses,axis=1)
    assert np.all(norms>1e-14)
    normals=crosses/norms[:,None]
    edges=defaultdict(list)
    for i,face in enumerate(faces):
        for j in range(3):
            a,b=int(face[j]),int(face[(j+1)%3])
            edges[tuple(sorted((a,b)))].append((i,j,a,b))
    neighbors=np.full(faces.shape,-1,dtype=np.int32)
    boundary=defaultdict(set)
    for edge,records in edges.items():
        assert len(records)<=2
        if len(records)==2:
            (i,j,a,b),(k,l,c,d)=records
            assert a==d and b==c
            neighbors[i,j],neighbors[k,l]=k,i
        else:
            a,b=edge
            boundary[a].add(b);boundary[b].add(a)
    assert all(len(v)==2 for v in boundary.values())
    seen,loops=set(),0
    for start in boundary:
        if start in seen:continue
        loops+=1
        stack=[start]
        while stack:
            p=stack.pop()
            if p not in seen:
                seen.add(p);stack.extend(boundary[p]-seen)
    assert loops==5,loops
    seen,stack=set(),[0]
    while stack:
        i=stack.pop()
        if i not in seen:
            seen.add(i);stack.extend(int(v) for v in neighbors[i] if v>=0 and int(v) not in seen)
    assert len(seen)==len(faces)
    mesh=trimesh.Trimesh(vertices,faces,process=False)
    assert mesh.is_winding_consistent and not mesh.is_watertight
    # Confirm the mesher's outward orientation against the actual CAD solid.
    solid=part.Solids()[0]
    sample_indices=np.unique(np.r_[np.linspace(0,len(faces)-1,400,dtype=int),[np.flatnonzero(regions==r)[0] for r in REGIONS]])
    for i in sample_indices:
        inward=(centroids[i]-0.00015*normals[i])*1000
        outward=(centroids[i]+0.00015*normals[i])*1000
        assert solid.isInside(tuple(inward),1e-6), ("Expected inside",i,regions[i],centroids[i].tolist(),normals[i].tolist())
        assert not solid.isInside(tuple(outward),1e-6), ("Expected outside",i,regions[i],centroids[i].tolist(),normals[i].tolist())
    np.savez_compressed(OUT/"contact_surface_m.npz",vertices_m=vertices,faces=faces,face_normals=normals,face_centroids_m=centroids,face_neighbors=neighbors,face_region=regions,region_names=np.array(list(REGIONS.values())),units=np.array("m"),frame_id=np.array("part_frame"))
    mesh.export(OUT/"contact_surface_m.stl")
    np.savetxt(OUT/"vertices_m.csv",vertices,delimiter=",",fmt="%.16g",header="x_m,y_m,z_m",comments="")
    np.savetxt(OUT/"faces_zero_based.csv",faces,delimiter=",",fmt="%d",header="v0,v1,v2",comments="")
    np.savetxt(OUT/"face_region.csv",regions,delimiter=",",fmt="%d",header="region_id",comments="")
    np.savetxt(OUT/"normals.csv",normals,delimiter=",",fmt="%.16g",header="nx,ny,nz",comments="")
    np.savetxt(OUT/"neighbors_zero_based.csv",neighbors,delimiter=",",fmt="%d",header="edge01,edge12,edge20",comments="")
    return {"vertices":len(vertices),"triangles":len(faces),"regions":{str(r):{"name":name,"triangles":int(np.sum(regions==r))} for r,name in REGIONS.items()},"unit":"m","index_base":0,"neighbor_order":["edge01","edge12","edge20"],"boundary_neighbor":-1,"boundary_loops":loops,"connected_components":1,"watertight":False,"cad_outward_normal_samples_verified":len(sample_indices)}


def ambiguity_example():
    a=np.array([-0.040,0,0.065])
    b=np.array([0.,0.,0.018])
    force=np.array([4.,0,-4.7])
    ma,mb=np.cross(a,force),np.cross(b,force)
    assert np.allclose(ma,mb,atol=1e-15)
    assert np.dot([-1,0,0],force)<0 and np.dot([0,0,1],force)<0
    result={"contact_A_part_m":a.tolist(),"contact_A_region":3,"contact_B_part_m":b.tolist(),"contact_B_region":6,"same_force_N":force.tolist(),"same_moment_about_part_origin_Nm":ma.tolist(),"both_compressive":True,"conclusion":"This concave shape can have multiple valid single-contact locations for the same wrench. Restrict the allowed face region, use prior/history with explicit assumptions, or report ambiguity. A first intersection is not proof of the true contact."}
    (OUT/"contact_ambiguity_example.json").write_text(json.dumps(result,indent=2),encoding="utf-8")


def finalize_bundle():
    files=[p for p in sorted(OUT.iterdir()) if p.is_file() and p.suffix!=".zip" and p.name!="SHA256SUMS.txt"]
    lines=[hashlib.sha256(p.read_bytes()).hexdigest()+"  "+p.name+"\n" for p in files]
    (OUT/"SHA256SUMS.txt").write_text("".join(lines),encoding="utf-8")
    target=OUT/"AFT200_L_shape_control_pc.zip"
    with zipfile.ZipFile(target,"w",compression=zipfile.ZIP_DEFLATED) as archive:
        for p in files+[OUT/"SHA256SUMS.txt"]:
            archive.write(p,"AFT200_L_shape/"+p.name)
    print("Bundle:",target.name,target.stat().st_size,"bytes")


def main():
    part=cq.importers.importStep(str(OUT/f"{NAME}.step")).val() if "--reuse-step" in sys.argv else build()
    cq.exporters.export(part,str(OUT/f"{NAME}.stl"),tolerance=P["stl_linear_tolerance"],angularTolerance=P["stl_angular_tolerance_radians"])
    cq.exporters.export(part,str(OUT/f"{NAME}.step"))
    # OCC spherical fillet poles can export exactly zero-area triangles in STL.
    # Remove only these degenerate facets, retaining all nonzero-area geometry.
    exported=trimesh.load_mesh(OUT/f"{NAME}.stl",process=True)
    exported.update_faces(exported.nondegenerate_faces())
    exported.remove_unreferenced_vertices()
    exported.export(OUT/f"{NAME}.stl")
    sensor=cq.importers.importStep(str(SENSOR)).val()
    verification=validate(part,sensor)
    render(part,sensor)
    mesh_stats=prepare_contact_mesh(part)
    ambiguity_example()
    spec={"part_id":NAME,"geometry_mm":P,"manufacturing_stl":{"file":f"{NAME}.stl","unit":"mm","triangles":verification["stl_triangles"]},"contact_mesh":{"file":"contact_surface_m.npz",**mesh_stats},"part_frame":{"origin":"Centre of sensor mating plane","front_view":"Camera at -Y, looking along +Y; +X right and +Z up","vertical_leg":"At negative X; horizontal leg extends towards +X","sensor_wrench_transform":"UNCONFIRMED; determine actual measurement origin and mounting rotation"},"required_sensor_frame_setup":{"R_sensor_from_part":None,"p_sensor_to_part_origin_in_sensor_m":None,"reported_wrench_sign_to_external_on_part":None,"sample_rate_hz":None,"filter":None,"force_on_threshold_N":None},"initial_trial":{"allowed_region_ids":[3],"example_point_part_m":[-0.04,0,0.05],"note":"Stationary fixed-pose tare; one compressive point contact. Expand tested face regions after checking frame and ambiguity."},"multi_solution_warning":"See contact_ambiguity_example.json for an exact two-location, same-wrench example.","physical_fit_load_and_sensing_accuracy_verified":False}
    (OUT/"part_spec.json").write_text(json.dumps(spec,indent=2),encoding="utf-8")
    print(json.dumps({"geometry":verification,"contact_mesh":mesh_stats},indent=2))
    finalize_bundle()


if __name__=="__main__":
    main()
