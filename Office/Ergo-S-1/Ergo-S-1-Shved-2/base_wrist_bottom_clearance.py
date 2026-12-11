"""Local Base corner trim against the wrist underside with a normal gap."""
import json
import numpy as np
import FreeCAD as App
import Part


def compute_clearance(base, underside, up, clearance=.3):
    floor = underside.copy()
    uv = floor.Surface.parameter(floor.CenterOfMass)
    if floor.normalAt(*uv).dot(up) > 0:
        floor.reverse()
    offset = floor.makeOffsetShape(clearance, .00001, join=2)
    offset.check(True)
    # Limit the cutting volume to the intersecting C1/wrist corner. The
    # resulting cut is comfortably inside these limits, so they add no walls.
    region_min = App.Vector(-5, 44, -10)
    region_max = App.Vector(45, 78, 55)
    region = Part.makeBox(50, 34, 65, region_min)
    tool = offset.extrude(up*100).common(region).removeSplitter()
    removed = base.common(tool)
    assert len(removed.Solids) == 1 and 0 < removed.Volume < base.Volume*.01
    points = [v.Point for v in removed.Vertexes]
    bounds = [(min(p[i] for p in points), max(p[i] for p in points)) for i in range(3)]
    assert all(region_min[i]+1 < lo < hi < region_max[i]-1
               for i, (lo, hi) in enumerate(bounds))
    result = base.cut(tool).removeSplitter()
    assert len(result.Solids) == 1 and result.Volume < base.Volume
    result.check(True)
    actual_gap = result.distToShape(underside)[0]
    assert actual_gap >= clearance-1e-5 and actual_gap < clearance+.001
    # Match unchanged faces once, keeping the per-face blue/gold palette.
    old_areas = np.array([f.Area for f in base.Faces])
    old_centres = np.array([tuple(f.CenterOfMass) for f in base.Faces])
    face_map = []
    for face in result.Faces:
        candidates = np.flatnonzero((abs(old_areas-face.Area) < 1e-6) &
            (np.linalg.norm(old_centres-np.array(tuple(face.CenterOfMass)), axis=1) < 1e-6))
        face_map.append(int(candidates[0]) if len(candidates) else None)
    report = dict(clearance_mm=clearance, actual_gap_mm=actual_gap,
                  original_volume_mm3=base.Volume, final_volume_mm3=result.Volume,
                  removed_volume_mm3=base.Volume-result.Volume,
                  solid_count=1, final_face_count=len(result.Faces),
                  removed_vertex_bounds=bounds, face_material_map=face_map,
                  unchanged_faces=sum(i is not None for i in face_map),
                  local_corner_only=True, bop_check_passed=True)
    return result, report


def apply_clearance(doc, shape, report):
    source = doc.BaseRemainingSeamsChamfer
    body = doc.Body
    obj = doc.getObject('BaseWristBottomClearance')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'BaseWristBottomClearance')
    material = None
    if App.GuiUp:
        old = list(source.ViewObject.ShapeAppearance)
        material = [old[min(i, len(old)-1)] if i is not None else old[0]
                    for i in report['face_material_map']]
    obj.BaseFeature = source
    obj.Label = 'Base — угол под кистью, зазор 0,3 мм'
    for name, kind, value in [
        ('SourceBase', 'App::PropertyLinkHidden', source),
        ('CuttingSurface', 'App::PropertyLinkSubHidden', (doc.WristBottom3mm, ['Face1'])),
        ('Clearance', 'App::PropertyLength', report['clearance_mm']),
        ('RemovedVolume', 'App::PropertyVolume', report['removed_volume_mm3']),
        ('ActualGap', 'App::PropertyLength', report['actual_gap_mm'])]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Wrist clearance')
        setattr(obj, name, value)
        obj.setEditorMode(name, 1)
    obj.Shape = shape
    body.Tip = obj
    obj.recompute()
    body.recompute()
    if material:
        body.ViewObject.ShapeAppearance = material
        obj.ViewObject.ShapeAppearance = material
        obj.ViewObject.LineColor = source.ViewObject.LineColor
        obj.ViewObject.LineWidth = source.ViewObject.LineWidth
        obj.ViewObject.Deviation = source.ViewObject.Deviation
    source.Visibility = False
    obj.Visibility = True
    assert abs(body.Shape.Volume-shape.Volume) < 1e-5
    return obj


def build_clearance(doc, root, settings):
    fit = json.loads((root/'wrist-rest-fit-report.json').read_text())
    up = App.Vector(*fit['front_round']['average_upper_plane_normal'])
    shape, report = compute_clearance(doc.BaseRemainingSeamsChamfer.Shape,
        doc.WristBottom3mm.Shape.Faces[0], up, settings.get('clearance_mm', .3))
    shape.exportBrep(str(root/'Reference'/'Base-Wrist-Bottom-Clearance.brep'))
    (root/'base-wrist-bottom-clearance-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return apply_clearance(doc, shape, report), report
