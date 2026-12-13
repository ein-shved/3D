"""Crop the current base without changing its socket or bridge geometry."""
from pathlib import Path
import json
import FreeCAD as App
import Part
import MeshPart


def build(doc):
    out = Path(__file__).parent / 'Sample-C1R1-C2R2'
    out.mkdir(exist_ok=True)
    source = doc.Body.Tip
    key = doc.Socket_C2_R2
    # Boundaries lie within the stock between apertures. The row cut follows
    # the stagger between C1 and C2 rather than nicking a neighbouring socket.
    right = 10.5
    row_limit = -10.41007811760345
    row_slope = -0.1344
    points = [App.Vector(-100, row_limit + row_slope * -100, -100),
              App.Vector(right, row_limit + row_slope * right, -100),
              App.Vector(right, 100, -100), App.Vector(-100, 100, -100)]
    crop = Part.Face(Part.makePolygon(points + [points[0]])).extrude(App.Vector(0, 0, 200))
    crop.Placement = key.Placement
    sample = source.Shape.common(crop).removeSplitter()
    sample.check(True)
    assert sample.isValid() and len(sample.Solids) == 1 and sample.isClosed()
    assert 0 < sample.Volume < source.Shape.Volume
    # Keep precisely the same build-plane normal as the complete base.
    normal = -doc.Socket_C4_R3.Placement.Rotation.multVec(App.Vector(1, 0, 0))
    rotation = App.Rotation(normal, App.Vector(0, 0, -1))
    sample.Placement = App.Placement(App.Vector(), rotation).multiply(sample.Placement)
    mesh = MeshPart.meshFromShape(Shape=sample, LinearDeflection=0.035,
                                  AngularDeflection=0.12, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    # Mesh bounds avoid the conservative transformed OCCT surface bounds.
    box = mesh.BoundBox
    shift = App.Vector(-box.XMin, -box.YMin, -box.ZMin)
    mesh.translate(*list(shift))
    sample.translate(shift)
    mesh.write(str(out / 'Base-C1R1-C2R2.stl'))
    sample.exportBrep(str(out / 'Base-C1R1-C2R2.brep'))
    report = dict(source_document=doc.Name, source_feature=source.Name,
                  sockets=['C1R1', 'C1R2', 'C2R1', 'C2R2'],
                  crop_frame='Socket_C2_R2', right_crop_x_mm=right,
                  row_crop_y_intercept_mm=row_limit, row_crop_slope=row_slope,
                  print_rotation_quaternion=list(rotation.Q), print_translation=list(shift),
                  volume_mm3=sample.Volume, facets=mesh.CountFacets,
                  dimensions_mm=[mesh.BoundBox.XLength, mesh.BoundBox.YLength, mesh.BoundBox.ZLength],
                  valid=True, single_solid=True, closed_mesh=True,
                  mesh_self_intersections=False, original_modified=False)
    (out / 'sample-report.json').write_text(json.dumps(report, indent=2) + '\n')
    return sample, report, out
