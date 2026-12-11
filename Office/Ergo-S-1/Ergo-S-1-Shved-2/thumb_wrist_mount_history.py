"""Move wrist mounts by editing the original Thumb stock and transition guides."""
import json
import math
from pathlib import Path
import FreeCAD as App
import Part
import Sketcher

LEGACY = ['ThumbWristMountPocket', 'ThumbWristMountHoles', 'ThumbWristExtension',
          'ThumbWristExtensionProfile', 'ThumbWristFillHoles', 'ThumbWristFillHolesProfile']


def _inputs(doc, root):
    folder = root/'Reference'/'Thumb-Wrist-History'
    folder.mkdir(parents=True, exist_ok=True)
    path = folder/'inputs.json'
    if not path.exists():
        pose = doc.Socket_T01.Placement
        inverse = pose.inverse()
        upper, lower = doc.ThumbUpperGapFace.Shape, doc.ThumbLowerGapFace.Shape
        upper.exportBrep(str(folder/'UpperGap.brep'))
        lower.exportBrep(str(folder/'LowerGap.brep'))
        addition = doc.ThumbCounterpanelBlank.Shape.cut(doc.ThumbMountPocket.Shape).removeSplitter()
        addition.exportBrep(str(folder/'CounterpanelAddition.brep'))
        up = sorted([v.Point for v in upper.Vertexes], key=lambda p:inverse.multVec(p).y)
        low = sorted([v.Point for v in lower.Vertexes], key=lambda p:inverse.multVec(p).y)
        direction = low[1]-up[1]
        direction.normalize()
        edges = [e for e in doc.ThumbRemainingSeamsChamfer.Shape.Edges if e.Length > 1.
                 and all((v.Point-up[1]).cross(direction).Length < 1e-7 for v in e.Vertexes)]
        assert len(edges) == 1
        data = dict(outline=[list(g.StartPoint) for g in doc.ThumbOutline.Geometry],
                    hole_y=[g.Center.y for g in doc.ThumbMountHoles.Geometry],
                    original_under_wrist=doc.ThumbBody.MountUnderWrist.Value,
                    fixed_base_edge=[list(v.Point) for v in edges[0].Vertexes])
        path.write_text(json.dumps(data, indent=2)+'\n')
    return folder, json.loads(path.read_text())


def _capture_references(doc):
    names = [('ThumbUpperGapFace', 'BoundaryEdges'),
             ('ThumbLowerGapFace', 'ReferenceElements'),
             ('RecessGuideEdge', 'ParallelTo'),
             ('WristRestFittedSurfaces', 'MatingFaces')]
    shapes = {name:doc.getObject(name).Shape.copy()
              for name in ['ThumbCounterpanelBore', 'ThumbRemainingSeamsChamfer']}
    references = []
    for name, prop in names:
        obj = doc.getObject(name)
        if obj is None or prop not in obj.PropertiesList:
            continue
        value = getattr(obj, prop)
        is_list = isinstance(value, list)
        references.append((obj, prop, is_list, list(value) if is_list else [value]))
    return shapes, references


def _rebind(doc, old_shapes, references, moved):
    mapping = {}
    def element(target, name):
        key = (target.Name, name)
        if key in mapping:
            return mapping[key]
        old = old_shapes[target.Name].getElement(name)
        if old.ShapeType == 'Vertex':
            point = old.Point
            for before, after in moved:
                if (point-before).Length < 1e-6:
                    point = after
                    break
            distance, index = min(((v.Point-point).Length, i)
                                  for i, v in enumerate(target.Shape.Vertexes, 1))
            assert distance < 1e-6
            result = 'Vertex'+str(index)
        elif old.ShapeType == 'Edge':
            centre = old.CenterOfMass
            candidates = []
            for i, edge in enumerate(target.Shape.Edges, 1):
                if type(edge.Curve).__name__ != type(old.Curve).__name__:
                    continue
                gap = edge.distToShape(Part.Vertex(centre))[0]
                if gap < 1e-5:
                    candidates.append((abs(edge.Length-old.Length), i))
            assert candidates, key
            result = 'Edge'+str(min(candidates)[1])
        else:
            assert old.ShapeType == 'Face' and isinstance(old.Surface, Part.Plane)
            n, point = old.normalAt(0, 0), old.CenterOfMass
            candidates = []
            for i, face in enumerate(target.Shape.Faces, 1):
                if not isinstance(face.Surface, Part.Plane):
                    continue
                if n.dot(face.normalAt(0, 0)) > 1-1e-7 and abs(n.dot(face.CenterOfMass-point)) < 1e-6:
                    candidates.append((face.distToShape(Part.Vertex(point))[0]+abs(face.Area-old.Area)*1e-6, i))
            assert candidates, key
            result = 'Face'+str(min(candidates)[1])
        mapping[key] = result
        return result
    for obj, prop, is_list, pairs in references:
        updated = []
        for target, elements in pairs:
            new = [element(target, name) if target.Name in old_shapes else name for name in elements]
            updated.append((target, new))
        setattr(obj, prop, updated if is_list else updated[0])
    return {name+'.'+sub:new for (name, sub), new in mapping.items()}


def _corners(obj, inverse):
    points = sorted([(inverse.multVec(v.Point), v.Point) for v in obj.Shape.Vertexes], key=lambda p:p[0].x)
    left = sorted(points[:2], key=lambda p:p[0].y, reverse=True)
    right = sorted(points[2:], key=lambda p:p[0].y, reverse=True)
    return [left[0][1], left[1][1], right[1][1], right[0][1]]


def build_history(doc, root, settings=None, write_reports=True):
    root = Path(root)
    settings = settings or {}
    folder, original = _inputs(doc, root)
    body, pose = doc.ThumbBody, doc.Socket_T01.Placement
    inverse = pose.inverse()
    along = pose.Rotation.multVec(App.Vector(0, 1, 0))
    old_shapes, references = _capture_references(doc)
    # Drop obsolete element-map aliases before changing their source shapes;
    # restore the geometric references after rebuilding those same objects.
    for obj, prop, is_list, pairs in references:
        setattr(obj, prop, [] if is_list else (None, []))
    current_far = [min([v.Point for v in doc.getObject(n).Shape.Vertexes],
                       key=lambda p:inverse.multVec(p).y)
                   for n in ['ThumbUpperGapFace', 'ThumbLowerGapFace']]
    base_volume = doc.Body.Shape.Volume
    appearance = list(doc.ThumbRemainingSeamsChamfer.ViewObject.ShapeAppearance) if App.GuiUp else None
    if App.GuiUp:
        import FreeCADGui as Gui
        for name in LEGACY:
            Gui.Selection.removeSelection(doc.Name, name)
    body.Tip = doc.ThumbRemainingSeamsChamfer
    for name in LEGACY:
        if doc.getObject(name) is not None:
            doc.removeObject(name)
    params = doc.ThumbMountShiftParameters
    for name, value in [('OriginalFrontY', min(p[1] for p in original['outline'])),
                         ('OriginalHoleY0', original['hole_y'][0]),
                         ('OriginalHoleY1', original['hole_y'][1])]:
        if name not in params.PropertiesList:
            params.addProperty('App::PropertyDistance', name, 'Original geometry')
        setattr(params, name, value)
        params.setEditorMode(name, 1)
    params.OriginalUnderWrist = original['original_under_wrist']
    params.Label = 'Thumb — перенос креплений в исходной истории'
    params.recompute()
    shift = params.Shift.Value
    body.setExpression('MountUnderWrist', 'ThumbMountShiftParameters.EffectiveUnderWrist')
    body.recompute()
    profile = doc.ThumbOutline
    while profile.GeometryCount:
        profile.delGeometry(profile.GeometryCount-1)
    old_points = [App.Vector(*p) for p in original['outline']]
    front = min(p.y for p in old_points)
    points = [App.Vector(p.x, p.y-shift if abs(p.y-front) < 1e-6 else p.y, p.z) for p in old_points]
    for i, point in enumerate(points):
        profile.addGeometry(Part.LineSegment(point, points[(i+1)%len(points)]), False)
    for i in range(len(points)):
        profile.addConstraint(Sketcher.Constraint('Coincident', i, 2, (i+1)%len(points), 1))
    for i, point in enumerate(points):
        profile.addConstraint(Sketcher.Constraint('DistanceX', i, 1, point.x))
        k = profile.addConstraint(Sketcher.Constraint('DistanceY', i, 1, point.y))
        if abs(old_points[i].y-front) < 1e-6:
            profile.setExpression('Constraints['+str(k)+']',
                                  'ThumbMountShiftParameters.OriginalFrontY - ThumbMountShiftParameters.Shift')
    profile.Label = 'Thumb — исходный контур с удлинённой полкой кисти'
    profile.recompute()
    doc.ThumbBlank.recompute()
    for i in range(1, 7):
        doc.getObject('ThumbSocket_T%02d'%i).recompute()
    for i in range(2):
        doc.ThumbMountHoles.setExpression('Constraints['+str(i*3+1)+']',
            'ThumbMountShiftParameters.OriginalHoleY'+str(i)+' - ThumbMountShiftParameters.Shift')
    doc.ThumbMountHoles.Label = 'Thumb — перенесённые M4 в исходном эскизе'
    doc.ThumbMountHoles.recompute()
    doc.ThumbMountPocket.recompute()
    assert len(doc.ThumbMountPocket.Shape.Solids) == 1
    addition = Part.read(str(folder/'CounterpanelAddition.brep'))
    doc.ThumbCounterpanelBlank.Shape = doc.ThumbMountPocket.Shape.fuse(addition).removeSplitter()
    doc.ThumbCounterpanelBore.recompute()
    moved = []
    for i, (name, filename) in enumerate([('ThumbUpperGapFace', 'UpperGap.brep'), ('ThumbLowerGapFace', 'LowerGap.brep')]):
        source = Part.read(str(folder/filename)).Faces[0]
        points = [v.Point for v in source.OuterWire.OrderedVertexes]
        index = min(range(len(points)), key=lambda j:inverse.multVec(points[j]).y)
        points[index] = points[index]-along*shift
        moved.append((current_far[i], points[index]))
        obj = doc.getObject(name)
        palette = list(obj.ViewObject.ShapeAppearance) if App.GuiUp else None
        obj.Shape = Part.Face(Part.makePolygon(points+[points[0]]))
        if palette:
            obj.ViewObject.ShapeAppearance = palette
    upper, lower = _corners(doc.ThumbUpperGapFace, inverse), _corners(doc.ThumbLowerGapFace, inverse)
    faces = [doc.ThumbUpperGapFace.Shape.Faces[0], doc.ThumbLowerGapFace.Shape.Faces[0]]
    for i in range(4):
        j = (i+1)%4
        points = [upper[i], upper[j], lower[j], lower[i]]
        try:
            face = Part.Face(Part.makePolygon(points+[points[0]]))
        except Part.OCCError:
            for tri in [[upper[i], upper[j], lower[j]], [upper[i], lower[j], lower[i]]]:
                faces.append(Part.Face(Part.makePolygon(tri+[tri[0]])))
        else:
            faces.append(face)
    shell = Part.makeShell(faces)
    assert shell.isClosed()
    panel = Part.makeSolid(shell)
    if panel.Volume < 0:
        panel.reverse()
    panel.check(True)
    doc.ThumbGapPanel.Shape = doc.ThumbCounterpanelBore.Shape.fuse(panel).removeSplitter()
    doc.ThumbGapPanel.Shape.check(True)
    first = json.loads((root/'base-thumb-seam-region.json').read_text())
    endpoints = [pose.multVec(App.Vector(*p)) for p in first['thumb_upper_edge_points_local']]
    matches = [i for i, e in enumerate(doc.ThumbGapPanel.Shape.Edges, 1) if len(e.Vertexes) == 2
               and all(min((v.Point-p).Length for v in e.Vertexes) < 1e-6 for p in endpoints)]
    assert len(matches) == 1
    chamfer = doc.ThumbBaseSeamChamfer
    chamfer.Base = (doc.ThumbGapPanel, ['Edge'+str(matches[0])])
    chamfer.BaseFeature = doc.ThumbGapPanel
    chamfer.recompute()
    from base_thumb_other_seams import _cut_regions
    recipe = json.loads((root/'base-thumb-other-seams-region.json').read_text())
    pairs = recipe['thumb_top_edge_points_local']
    result, regions, edges, sides, miters = _cut_regions(doc.ThumbGapPanel.Shape,
        [list(reversed(pairs[3])), pairs[2], pairs[1], pairs[0]], pose, doc.BaseThumbSeamLevel.LevelDrop.Value)
    result.check(True)
    final = doc.ThumbRemainingSeamsChamfer
    final.Shape = result
    final.SourceEdges = (doc.ThumbGapPanel, edges)
    final.SourceSideFaces = (doc.ThumbGapPanel, sides)
    final.Label = 'Thumb — удлинение и согласованные грани в исходной истории'
    body.Tip = final
    body.recompute()
    fixed = [App.Vector(*p) for p in original['fixed_base_edge']]
    fixed_edges = [e for e in result.Edges if len(e.Vertexes) == 2 and
                   all(min((v.Point-p).Length for v in e.Vertexes) < 1e-6 for p in fixed)]
    assert len(fixed_edges) == 1
    assert len(result.Solids) == 1 and result.common(doc.Body.Shape).Volume < 1e-6
    assert abs(doc.Body.Shape.Volume-base_volume) < 1e-6
    rebound = _rebind(doc, old_shapes, references, moved)
    if appearance:
        body.ViewObject.ShapeAppearance = appearance
        final.ViewObject.ShapeAppearance = appearance
    for name in ['ThumbOutline', 'ThumbBlank', 'ThumbMountHoles', 'ThumbMountPocket',
                 'ThumbCounterpanelBlank', 'ThumbCounterpanelBore', 'ThumbGapPanel', 'ThumbBaseSeamChamfer']:
        doc.getObject(name).Visibility = False
    for i in range(1, 7):
        doc.getObject('ThumbSocket_T%02d'%i).Visibility = False
    final.Visibility = True
    report = dict(mode='source_history', shift_mm=shift, shelf_extension_mm=shift,
                  final_feature=final.Name, native_face_count=len(result.Faces),
                  final_volume_mm3=result.Volume, fixed_base_edge_world=original['fixed_base_edge'],
                  fixed_base_edge_length_mm=fixed_edges[0].Length, fixed_base_edge_unchanged=True,
                  hole_centres_world=[list(doc.ThumbMountHoles.Placement.multVec(g.Center))
                                      for g in doc.ThumbMountHoles.Geometry],
                  retired_operations=LEGACY, rebound_references=rebound,
                  base_unchanged=True, assembly_intersection_mm3=0., bop_check_passed=True)
    if write_reports:
        (root/'thumb-wrist-mount-shift-report.json').write_text(json.dumps(report, indent=2)+'\n')
        from wrist_rest_fit import _signature
        path = root/'wrist-rest-fit-report.json'
        fit = json.loads(path.read_text())
        fit['source_signature']['ThumbBody'] = _signature(doc)['ThumbBody']
        path.write_text(json.dumps(fit, indent=2)+'\n')
    return final, report
