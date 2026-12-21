"""Closed-top D60 AFT200-D80-C test specimen. All lengths are mm.

Run with Python containing cadquery, trimesh, numpy and vtk.
STL origin: centre of the mating face; +Z points away from the sensor.
The sensor STEP coordinates are mechanical CAD coordinates, not a verified
calibrated force/torque reference frame.
"""

from pathlib import Path
import json
import math

import cadquery as cq
import numpy as np
import trimesh
import vtk
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane


OUT = Path(__file__).resolve().parent
SENSOR_STEP = OUT.parent / "AFT200-D80-C.STEP"
NAME = "AFT200_cylinder_D60_H80_closed"
P = {
    "outer_diameter": 60.0,
    "height_from_mating_plane": 80.0,
    "mating_pad_diameter": 37.0,
    "mating_pad_height": 2.0,
    "bolt_pcd": 30.0,
    "clearance_hole_diameter": 5.5,
    "access_well_diameter": 11.0,
    "bolt_seat_z": 6.0,
    "top_outer_fillet": 0.6,
    "access_entry_chamfer": 0.4,
    "base_outer_chamfer": 0.5,
    "mating_pad_chamfer": 0.2,
    "factory_screw_relief_diameter": 7.2,
    "factory_screw_relief_depth": 0.4,
    "bolt_length": 12.0,
    "washer_thickness": 1.0,
    "driver_hex_across_flats": 4.0,
    "recommended_usable_driver_length": 100.0,
    "stl_linear_tolerance": 0.025,
    "stl_angular_tolerance_radians": 0.06,
}
R_BOLT = P["bolt_pcd"] / 2
BOLTS = [(R_BOLT, 0.0), (0.0, R_BOLT), (-R_BOLT, 0.0), (0.0, -R_BOLT)]
FACTORY_SCREWS = [(x, y) for x in (-7.07, 7.07) for y in (-7.07, 7.07)]


def select_circles_at_z(workplane, z, radius):
    return workplane.edges().filter(
        lambda e: e.geomType() == "CIRCLE"
        and abs(e.Center().z - z) < 1e-6
        and abs(e.radius() - radius) < 1e-6
    )


def build():
    # Solid CAD cylinder with four straight access wells. There is no large
    # enclosed cavity, so printing does not require trapped internal supports.
    radius = P["outer_diameter"] / 2
    height = P["height_from_mating_plane"]
    pad_height = P["mating_pad_height"]
    seat = P["bolt_seat_z"]
    part = cq.Workplane("XY").workplane(offset=pad_height).circle(radius).extrude(height - pad_height)
    pad = cq.Workplane("XY").circle(P["mating_pad_diameter"] / 2).extrude(pad_height)
    part = part.union(pad)
    part = part.edges(">Z").fillet(P["top_outer_fillet"])
    part = select_circles_at_z(part, pad_height, radius).chamfer(P["base_outer_chamfer"])
    part = select_circles_at_z(part, 0, P["mating_pad_diameter"] / 2).chamfer(P["mating_pad_chamfer"])
    through = (
        cq.Workplane("XY").workplane(offset=-1)
        .pushPoints(BOLTS).circle(P["clearance_hole_diameter"] / 2).extrude(seat + 2)
    )
    seats = (
        cq.Workplane("XY").workplane(offset=seat)
        .pushPoints(BOLTS).circle(P["access_well_diameter"] / 2).extrude(height - seat + 2)
    )
    # Clearance over the four factory screw heads; these are not user fasteners.
    reliefs = (
        cq.Workplane("XY").workplane(offset=-0.1)
        .pushPoints(FACTORY_SCREWS).circle(P["factory_screw_relief_diameter"] / 2).extrude(P["factory_screw_relief_depth"] + 0.1)
    )
    part = part.cut(through).cut(seats).cut(reliefs).clean()
    return select_circles_at_z(part, height, P["access_well_diameter"] / 2).chamfer(P["access_entry_chamfer"])


def to_polydata(shape, tolerance=0.10):
    vertices, triangles = shape.tessellate(tolerance, 0.12)
    points = vtk.vtkPoints()
    for v in vertices:
        points.InsertNextPoint(*v.toTuple())
    cells = vtk.vtkCellArray()
    for tri in triangles:
        cells.InsertNextCell(3, tri)
    data = vtk.vtkPolyData()
    data.SetPoints(points)
    data.SetPolys(cells)
    normals = vtk.vtkPolyDataNormals()
    normals.SetInputData(data)
    normals.SetFeatureAngle(45)
    normals.Update()
    return normals.GetOutput()


def actor(shape, colour, opacity=1.0):
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(to_polydata(shape))
    obj = vtk.vtkActor()
    obj.SetMapper(mapper)
    prop = obj.GetProperty()
    prop.SetColor(*colour)
    prop.SetOpacity(opacity)
    prop.SetInterpolationToPhong()
    prop.SetSpecular(0.22)
    prop.SetSpecularPower(30)
    return obj


def add_text(renderer, text, x, y, size=21, colour=(0.10, 0.14, 0.19)):
    t = vtk.vtkTextActor()
    t.SetInput(text)
    t.GetPositionCoordinate().SetCoordinateSystemToNormalizedViewport()
    t.SetPosition(x / 600, y / 1100)
    t.GetTextProperty().SetFontFamilyToArial()
    t.GetTextProperty().SetFontSize(size)
    t.GetTextProperty().SetColor(*colour)
    renderer.AddViewProp(t)


def render(part, sensor):
    window = vtk.vtkRenderWindow()
    window.SetOffScreenRendering(1)
    window.SetSize(1800, 1100)
    window.SetMultiSamples(8)
    # Part, mounted assembly, and section with a reference long hex key.
    titles = ["CLOSED-TOP TEST SPECIMEN", "MOUNTED ON AFT200-D80-C", "SECTION / LONG HEX KEY"]
    subtitles = [
        "OD 60 | H 80 | 4 x Dia 11 top access holes",
        "Central output flange only; outer housing stays clear",
        "4 mm hex key | usable straight length 100 mm",
    ]
    for i in range(3):
        renderer = vtk.vtkRenderer()
        renderer.SetViewport(i / 3, 0, (i + 1) / 3, 1)
        renderer.SetBackground(0.96, 0.97, 0.985)
        window.AddRenderer(renderer)
        if i == 0:
            renderer.AddActor(actor(part, (0.12, 0.49, 0.64)))
            camera_position = (140, -185, 320)
            focal = (0, 0, 39)
        else:
            mounted = part.translate((0, 0, 9.25))
            if i == 2:
                # Retain y >= 0. The two X-axis fastener holes are bisected.
                halfspace = cq.Workplane("XY").box(200, 120, 240).translate((0, 60, 40)).val()
                mounted = mounted.intersect(halfspace)
                visible_sensor = sensor.intersect(halfspace)
            else:
                visible_sensor = sensor
            renderer.AddActor(actor(mounted, (0.12, 0.49, 0.64)))
            renderer.AddActor(actor(visible_sensor, (0.33, 0.35, 0.39)))
            # Reference hardware, shown only in preview; never included in STL.
            for x, y in BOLTS:
                washer_z = 9.25 + P["bolt_seat_z"]
                head_z = washer_z + P["washer_thickness"]
                washer = cq.Workplane("XY").workplane(offset=washer_z).center(x, y).circle(5).circle(2.65).extrude(P["washer_thickness"]).val()
                shaft = cq.Workplane("XY").workplane(offset=head_z - P["bolt_length"]).center(x, y).circle(2.5).extrude(P["bolt_length"]).val()
                head = cq.Workplane("XY").workplane(offset=head_z).center(x, y).circle(4.25).extrude(5).val()
                # Cosmetic hex recess provides an unambiguous assembly preview.
                hex_cut = cq.Workplane("XY").workplane(offset=head_z + 2.5).center(x, y).polygon(6, 4 / math.cos(math.pi / 6)).extrude(3).val()
                fastener = shaft.fuse(head.cut(hex_cut))
                if i == 2:
                    washer = washer.intersect(halfspace)
                    fastener = fastener.intersect(halfspace)
                renderer.AddActor(actor(washer, (0.72, 0.75, 0.78)))
                renderer.AddActor(actor(fastener, (0.77, 0.79, 0.82)))
            if i == 2:
                key = cq.Workplane("XY").workplane(offset=18.85).center(15, 0).polygon(6, 4 / math.cos(math.pi / 6)).extrude(100).val()
                renderer.AddActor(actor(key, (0.89, 0.59, 0.16)))
            camera_position = (135, -190, 205) if i == 1 else (0, -230, 115)
            focal = (0, 0, 38) if i == 1 else (0, 0, 51)
        camera = renderer.GetActiveCamera()
        camera.SetPosition(*camera_position)
        camera.SetFocalPoint(*focal)
        camera.SetViewUp(0, 0, 1)
        camera.ParallelProjectionOn()
        camera.SetParallelScale(96)
        renderer.ResetCameraClippingRange()
        add_text(renderer, titles[i], 24, 1050, 22)
        add_text(renderer, subtitles[i], 24, 1006, 15)
        add_text(renderer, "mm | STL origin = centre of sensor mating plane", 24, 42, 15)
    window.Render()
    image = vtk.vtkWindowToImageFilter()
    image.SetInput(window)
    image.SetScale(1)
    image.ReadFrontBufferOff()
    image.Update()
    writer = vtk.vtkPNGWriter()
    writer.SetFileName(str(OUT / f"{NAME}_preview.png"))
    writer.SetInputConnection(image.GetOutputPort())
    writer.Write()
    window.Finalize()


def inspect_interface(sensor):
    holes = []
    top_faces = []
    for face in sensor.Faces():
        a = BRepAdaptor_Surface(face.wrapped)
        if a.GetType() == GeomAbs_Cylinder:
            cy = a.Cylinder()
            axis = cy.Axis()
            p, d = axis.Location(), axis.Direction()
            if abs(d.Z()) > 0.999 and abs(cy.Radius() - 2.1) < 1e-5 and math.hypot(p.X(), p.Y()) < 20:
                holes.append((round(p.X(), 4), round(p.Y(), 4)))
        if a.GetType() == GeomAbs_Plane and abs(a.Plane().Axis().Direction().Z()) > 0.999:
            if abs(face.Center().z - 9.25) < 1e-5 and face.Area() > 500:
                top_faces.append(face.Area())
    unique_holes = sorted(set(holes))
    assert unique_holes == sorted(BOLTS), unique_holes
    assert len(top_faces) == 1
    return {"cad_thread_minor_radius": 2.1, "hole_centres_xy": unique_holes, "output_plane_cad_z": 9.25}


def validate(part, sensor):
    assert part.isValid()
    assert len(part.Solids()) == 1
    mesh = trimesh.load_mesh(OUT / f"{NAME}.stl", process=True)
    assert isinstance(mesh, trimesh.Trimesh)
    assert mesh.is_watertight
    assert mesh.is_winding_consistent
    assert mesh.is_volume
    components = mesh.split(only_watertight=False)
    assert len(components) == 1
    assert np.allclose(mesh.extents, [P["outer_diameter"], P["outer_diameter"], P["height_from_mating_plane"]], atol=0.02)
    assert np.allclose(mesh.bounds[0], [-P["outer_diameter"] / 2, -P["outer_diameter"] / 2, 0], atol=0.02)
    assert abs(mesh.volume / part.Volume() - 1) < 0.001
    # Actual assembly placement, including the user's complete sensor STEP.
    mounted = part.translate((0, 0, 9.25))
    overlap = mounted.intersect(sensor).Volume()
    assert overlap < 1e-6, overlap
    # All user contact must enter through the central output flange.
    housing_envelope = cq.Workplane("XY").circle(58).circle(19.3).extrude(3.5).translate((0, 0, 7.75)).val()
    assert mounted.intersect(housing_envelope).Volume() < 1e-6
    # Full-diameter washer/head insertion path, from each seat to above the top.
    for x, y in BOLTS:
        access = cq.Workplane("XY").workplane(offset=P["bolt_seat_z"] + 0.001).center(x, y).circle(5.25).extrude(P["height_from_mating_plane"]).val()
        assert part.intersect(access).Volume() < 1e-6
        key = cq.Workplane("XY").workplane(offset=P["bolt_seat_z"] + P["washer_thickness"] + 2.6).center(x, y).polygon(6, 4 / math.cos(math.pi / 6)).extrude(100).val()
        assert part.intersect(key).Volume() < 1e-6
    # The centre and most of the top remain capped; no open cup or hidden cavity.
    top_centre = cq.Workplane("XY").workplane(offset=P["height_from_mating_plane"] - 5).circle(8).extrude(4.5).val()
    assert abs(part.intersect(top_centre).Volume() - top_centre.Volume()) < 1e-5
    # M5x12 shaft starts 5 mm below the mating plane; drawing gives 6 mm thread depth.
    engagement = P["bolt_length"] - (P["bolt_seat_z"] + P["washer_thickness"])
    assert engagement == 5.0 and engagement < 6.0
    result = {
        "source_step": str(SENSOR_STEP),
        "parameters_mm": P,
        "interface_verified_from_step": inspect_interface(sensor),
        "source_drawing": "AFT FLYER_v2.pdf, page 3: tool side 4xM5, PCD30, tap depth6",
        "cad_valid": True,
        "cad_solids": 1,
        "stl_watertight": bool(mesh.is_watertight),
        "stl_consistent_winding": bool(mesh.is_winding_consistent),
        "stl_components": len(components),
        "stl_triangles": len(mesh.faces),
        "stl_bounds_mm": mesh.bounds.tolist(),
        "cad_volume_mm3": part.Volume(),
        "stl_volume_mm3": float(mesh.volume),
        "sensor_intersection_volume_mm3": overlap,
        "outer_housing_nominal_axial_clearance_mm": 3.5,
        "bolt_nominal_thread_engagement_mm": engagement,
        "bolt_access_verified": True,
        "washer_insertion_clearance_verified_diameter_mm": 10.5,
        "long_hex_key_path_verified": True,
        "closed_top_centre_verified": True,
        "large_enclosed_internal_cavity": False,
        "top_to_socket_bottom_mm": P["height_from_mating_plane"] - (P["bolt_seat_z"] + P["washer_thickness"] + 2.5),
        "part_to_sensor_mechanical_cad_translation_mm": [0, 0, 9.25],
        "force_torque_calibration_frame": "Not specified in input files; determine before contact localisation.",
        "physical_fit_or_load_test_performed": False,
    }
    (OUT / "verification.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))


def main():
    part = build().val()
    cq.exporters.export(part, str(OUT / f"{NAME}.stl"), tolerance=P["stl_linear_tolerance"], angularTolerance=P["stl_angular_tolerance_radians"])
    cq.exporters.export(part, str(OUT / f"{NAME}.step"))
    sensor = cq.importers.importStep(str(SENSOR_STEP)).val()
    validate(part, sensor)
    render(part, sensor)


if __name__ == "__main__":
    main()
