"""Translate the base's print plane inward to the selected point, without tilt."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part

FEATURE = 'BaseLeftPlaneTrim'


def rebuild_cache(root, doc):
    import MeshPart
    root = Path(root)
    recipe = json.loads((root/'base-left-plane-trim.json').read_text())
    source = doc.getObject(recipe['source']).Shape
    bed = source.Faces[recipe['source_face']-1]
    normal = bed.normalAt(0, 0)
    normal.normalize()
    point = App.Vector(*recipe['point'])
    assert (source.Vertexes[recipe['source_vertex']-1].Point-point).Length < 1e-6
    old_offset = normal.dot(bed.CenterOfMass)
    offset = normal.dot(point)
    shift = old_offset-offset
    assert shift > 0
    cutter = Part.makeBox(500, 500, 500, App.Vector(-250, -250, 0))
    cutter.Placement = App.Placement(normal*offset, App.Rotation(App.Vector(0, 0, 1), normal))
    result = source.cut(cutter).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.05,
                                 AngularDeflection=.16, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    result_faces, result_edges = result.Faces, result.Edges
    landing = [i for i, f in enumerate(result_faces, 1)
               if isinstance(f.Surface, Part.Plane)
               and abs(abs(f.normalAt(0, 0).dot(normal))-1) < 1e-10
               and abs(normal.dot(f.CenterOfMass)-offset) < 1e-6]
    assert landing
    assert max(normal.dot(v.Point)-offset for v in result.Vertexes) < 1e-5
    rounds = [f for f in source.Faces if isinstance(f.Surface, (Part.Cylinder, Part.Cone))]
    assert all(any(abs(g.Area-f.Area) < 1e-5 and (g.CenterOfMass-f.CenterOfMass).Length < 1e-5
                   for g in result_faces) for f in rounds)
    # All previously constructed right bridge edges survive the left trim.
    previous_edges = []
    reports = sorted(root.glob('base-c[12356]-r[1-5]-wedge-report.json'))
    reports.append(root/'base-bridge-wedge-trial-report.json')
    for path in reports:
        data = json.loads(path.read_text())
        feature = data.get('feature_name', 'BaseBridgeWedgeTrial')
        edge = doc.getObject(feature).Shape.Edges[data['new_edge']-1]
        matches = [i for i, e in enumerate(result_edges, 1)
                   if abs(e.Length-edge.Length) < 1e-6
                   and (e.CenterOfMass-edge.CenterOfMass).Length < 1e-6]
        assert len(matches) == 1, (feature, matches)
        vector = edge.Vertexes[1].Point-edge.Vertexes[0].Point
        vector.normalize()
        angle = math.degrees(math.asin(min(1, abs(normal.dot(vector)))))
        assert angle < 1e-8
        previous_edges.append(dict(feature=feature, result_edge=matches[0], angle_deg=angle))
    walls = []
    for row in range(1, 5):
        pose = doc.getObject('Socket_C1_R%d' % row).Placement
        inv = pose.inverse()
        x = pose.Rotation.multVec(App.Vector(1, 0, 0))
        points = []
        for face in source.Faces:
            q = inv.multVec(face.CenterOfMass)
            if (abs(q.x+7) < 1e-5 and abs(q.y) < 9 and -3.1 < q.z < .1
                    and abs(abs(face.normalAt(0, 0).dot(x))-1) < 1e-8):
                points.extend(v.Point for v in face.Vertexes)
        assert points
        remaining = min((offset-normal.dot(p))/abs(normal.dot(x)) for p in points)
        assert remaining > 0, (row, remaining)
        walls.append(dict(socket='C1_R%d' % row, minimum_remaining_width_local_x_mm=remaining))
    intersections = {name: abs(result.common(doc.getObject(name).Shape).Volume)
                     for name in ['WristBody', 'ThumbBody']}
    assert all(v < 1e-5 for v in intersections.values()), intersections
    report = dict(source=recipe['source'], source_face=recipe['source_face'],
                  source_vertex=recipe['source_vertex'], point=tuple(point),
                  plane_normal=tuple(normal), plane_offset=offset,
                  inward_shift_mm=shift, rotation_deg=0,
                  source_faces=len(source.Faces), source_area=source.Area,
                  result_faces=len(result_faces), result_volume_mm3=result.Volume,
                  print_landing_faces=landing,
                  print_landing_face=max(landing, key=lambda i: result_faces[i-1].Area),
                  removed_volume_mm3=source.Volume-result.Volume,
                  remaining_wall_measurements=walls, preserved_bridge_edges=previous_edges,
                  preserved_round_faces=len(rounds), assembly_intersections_mm3=intersections,
                  bop_checked=True, single_closed_solid=True, mesh_closed=True,
                  mesh_self_intersections=False, wrist_modified=False, thumb_modified=False,
                  sliced=False)
    refs = root/'Reference/Base-Left-Plane-Trim'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/(FEATURE+'.brep')))
    (root/'base-left-plane-trim-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    import numpy as np
    root = Path(root)
    report = json.loads((root/'base-left-plane-trim-report.json').read_text())
    source = doc.getObject(report['source'])
    assert len(source.Shape.Faces) == report['source_faces']
    assert abs(source.Shape.Area-report['source_area']) < .002
    shape = Part.read(str(root/'Reference/Base-Left-Plane-Trim'/(FEATURE+'.brep')))
    body = doc.Body
    obj = doc.getObject(FEATURE)
    if obj is None:
        obj = body.newObject('PartDesign::Feature', FEATURE)
    obj.Shape = shape
    obj.Label = 'База — левая плоскость через выбранную точку'
    for prop, kind, value in [
            ('Source', 'App::PropertyLink', source),
            ('TargetPoint', 'App::PropertyVector', App.Vector(*report['point'])),
            ('SourceVertex', 'App::PropertyString', 'Vertex'+str(report['source_vertex'])),
            ('PlaneNormal', 'App::PropertyVector', App.Vector(*report['plane_normal'])),
            ('PlaneOffset', 'App::PropertyFloat', report['plane_offset']),
            ('InwardShift', 'App::PropertyLength', report['inward_shift_mm']),
            ('Rotation', 'App::PropertyAngle', 0),
            ('BOPChecked', 'App::PropertyBool', True)]:
        if prop not in obj.PropertiesList:
            obj.addProperty(kind, prop, 'Left plane trim')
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
    return report
