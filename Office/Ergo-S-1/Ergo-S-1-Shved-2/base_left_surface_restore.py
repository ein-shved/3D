"""Restore the native left surfaces, accepting the measured ~0.25-mm gap."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part

SOURCE = 'BaseLeftPlaneTrim'
FEATURE = 'BaseLeftSurfaceRestore'


def restored_faces(doc, shape):
    support = doc.BaseC1R4Wedge.Shape.Faces[35]
    normal = support.normalAt(0, 0)
    offset = normal.dot(support.CenterOfMass)
    planes = [i for i, f in enumerate(shape.Faces, 1)
              if isinstance(f.Surface, Part.Plane)
              and abs(abs(f.normalAt(0, 0).dot(normal))-1) < 1e-10
              and abs(normal.dot(f.CenterOfMass)-offset) < 1e-6]
    assert len(planes) == 1
    old_curve_center = doc.BaseLeftPlaneTrim.Shape.Faces[99].CenterOfMass
    curves = [(f.CenterOfMass-old_curve_center).Length for f in shape.Faces
              if isinstance(f.Surface, Part.OffsetSurface)]
    assert curves
    curve_index = min((i for i, f in enumerate(shape.Faces, 1)
                       if isinstance(f.Surface, Part.OffsetSurface)),
                      key=lambda i: (shape.Faces[i-1].CenterOfMass-old_curve_center).Length)
    return planes+[curve_index]


def rebuild_cache(root, doc):
    import MeshPart
    root = Path(root)
    refs = root/'Reference/Base-Left-Clearance-Restore'
    source = doc.getObject(SOURCE).Shape
    # This reference is the original extension before the conservative wrist
    # envelope cut. Recover only the stock removed by that envelope.
    uncleared = Part.read(str(refs/'UnclearedLanding.brep'))
    removed = uncleared.cut(doc.BasePrintLanding.Shape)
    previous = json.loads((root/'base-left-plane-trim-report.json').read_text())
    normal = App.Vector(*previous['plane_normal'])
    offset = previous['plane_offset']
    cutter = Part.makeBox(500, 500, 500, App.Vector(-250, -250, 0))
    cutter.Placement = App.Placement(normal*offset, App.Rotation(App.Vector(0, 0, 1), normal))
    fill = removed.cut(cutter).removeSplitter()
    result = source.fuse(fill).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.05,
                                 AngularDeflection=.16, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    gap = fill.distToShape(doc.WristBody.Shape)[0]
    assert abs(gap-.25) < .005, gap
    intersections = {name: abs(result.common(doc.getObject(name).Shape).Volume)
                     for name in ['WristBody', 'ThumbBody']}
    assert all(v < 1e-5 for v in intersections.values()), intersections
    assert abs(source.cut(result).Volume) < 1e-5
    assert max(normal.dot(v.Point)-offset for v in result.Vertexes) < 1e-5
    faces, edges = result.Faces, result.Edges
    landing = [i for i, f in enumerate(faces, 1)
               if isinstance(f.Surface, Part.Plane)
               and abs(abs(f.normalAt(0, 0).dot(normal))-1) < 1e-10
               and abs(normal.dot(f.CenterOfMass)-offset) < 1e-6]
    assert len(landing) == 1
    rounds = [f for f in source.Faces if isinstance(f.Surface, (Part.Cylinder, Part.Cone))]
    assert all(any(abs(g.Area-f.Area) < 1e-5 and (g.CenterOfMass-f.CenterOfMass).Length < 1e-5
                   for g in faces) for f in rounds)
    preserved = []
    for entry in previous['preserved_bridge_edges']:
        edge = source.Edges[entry['result_edge']-1]
        matches = [i for i, e in enumerate(edges, 1)
                   if abs(e.Length-edge.Length) < 1e-6
                   and (e.CenterOfMass-edge.CenterOfMass).Length < 1e-6]
        assert len(matches) == 1, entry['feature']
        vector = edges[matches[0]-1].Vertexes[1].Point-edges[matches[0]-1].Vertexes[0].Point
        vector.normalize()
        angle = math.degrees(math.asin(min(1, abs(normal.dot(vector)))))
        assert angle < 1e-8
        preserved.append(dict(feature=entry['feature'], result_edge=matches[0], angle_deg=angle))
    intrusion = abs(result.common(doc.AllSwitchCutouts.Shape).Volume)
    assert intrusion < 1e-5, intrusion
    report = dict(source=SOURCE, reference_uncleared='UnclearedLanding.brep',
                  source_faces=len(source.Faces), source_area=source.Area,
                  result_faces=len(faces), result_volume_mm3=result.Volume,
                  restored_volume_mm3=result.Volume-source.Volume,
                  local_wrist_gap_mm=gap, print_landing_face=landing[0],
                  plane_normal=tuple(normal), plane_offset=offset,
                  preserved_bridge_edges=preserved, preserved_round_faces=len(rounds),
                  socket_clearance_intrusion_mm3=intrusion,
                  assembly_intersections_mm3=intersections,
                  restored_faces=restored_faces(doc, result),
                  bop_checked=True, single_closed_solid=True, mesh_closed=True,
                  mesh_self_intersections=False, wrist_modified=False, thumb_modified=False,
                  sliced=False)
    result.exportBrep(str(refs/(FEATURE+'.brep')))
    (root/'base-left-surface-restore-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    import numpy as np
    root = Path(root)
    report = json.loads((root/'base-left-surface-restore-report.json').read_text())
    source = doc.getObject(SOURCE)
    assert len(source.Shape.Faces) == report['source_faces']
    assert abs(source.Shape.Area-report['source_area']) < .002
    shape = Part.read(str(root/'Reference/Base-Left-Clearance-Restore'/(FEATURE+'.brep')))
    # Measurement 1.1.4 cancels its application-wide transaction on Close.
    # Commit it first, then keep this edit in its own document transaction.
    App.closeActiveTransaction()
    doc.openTransaction('Restore continuous left surfaces')
    try:
        body = doc.Body
        obj = doc.getObject(FEATURE)
        if obj is None:
            obj = body.newObject('PartDesign::Feature', FEATURE)
        obj.Shape = shape
        obj.Label = 'База — восстановленные поверхности слева'
        for prop, kind, value in [
                ('Source', 'App::PropertyLink', source),
                ('LocalWristGap', 'App::PropertyLength', report['local_wrist_gap_mm']),
                ('RestoredVolume', 'App::PropertyVolume', report['restored_volume_mm3']),
                ('PlaneNormal', 'App::PropertyVector', App.Vector(*report['plane_normal'])),
                ('PlaneOffset', 'App::PropertyFloat', report['plane_offset']),
                ('BOPChecked', 'App::PropertyBool', True)]:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Left surface restoration')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
        centers = np.array([tuple(f.CenterOfMass) for f in source.Shape.Faces])
        materials = source.ViewObject.ShapeAppearance
        obj.ViewObject.ShapeAppearance = [materials[min(int(np.argmin(np.sum(
            (centers-np.array(tuple(f.CenterOfMass)))**2, axis=1))), len(materials)-1)]
            for f in shape.Faces]
        for prop in ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']:
            setattr(obj.ViewObject, prop, getattr(source.ViewObject, prop))
        obj.ViewObject.DisplayMode = 'Flat Lines'
        for feature in body.Group:
            if hasattr(feature, 'ViewObject'):
                feature.Visibility = False
        body.Tip = obj
        obj.Visibility = True
        body.Visibility = True
        obj.recompute()
        body.recompute()
        doc.commitTransaction()
    except Exception:
        doc.abortTransaction()
        raise
    return report
