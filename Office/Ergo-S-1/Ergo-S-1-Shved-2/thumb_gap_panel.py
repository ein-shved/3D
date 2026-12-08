"""Join the approved upper/lower gap surfaces to the Thumb body."""
import json
import math
import FreeCAD as App
import Part
import MeshPart


def build_panel(doc, root):
    upper_guide = doc.ThumbUpperGapFace
    lower_guide = doc.ThumbLowerGapFace
    pose = doc.Socket_T01.Placement
    inverse = pose.inverse()
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    depth = doc.MainParameters.PlateDepth.Value
    baseline = doc.ThumbCounterpanelBore
    base_before = doc.Body.Shape.Volume

    def corners(obj):
        points = sorted([(inverse.multVec(v.Point), v.Point) for v in obj.Shape.Vertexes],
                        key=lambda item: item[0].x)
        assert len(points) == 4
        left = sorted(points[:2], key=lambda item: item[0].y, reverse=True)
        right = sorted(points[2:], key=lambda item: item[0].y, reverse=True)
        return [left[0][1], left[1][1], right[1][1], right[0][1]]

    upper, lower = corners(upper_guide), corners(lower_guide)
    assert max(abs(inverse.multVec(p).z) for p in upper) < 1e-7
    assert max(abs(inverse.multVec(p).z+depth) for p in lower) < 1e-7

    def planar_face(points):
        face = Part.Face(Part.makePolygon(points+[points[0]]))
        assert isinstance(face.Surface, Part.Plane)
        return face

    faces = [upper_guide.Shape.Faces[0].copy(), lower_guide.Shape.Faces[0].copy()]
    for i in range(4):
        j = (i+1) % 4
        try:
            side = planar_face([upper[i], upper[j], lower[j], lower[i]])
        except Part.OCCError:
            faces.extend([planar_face([upper[i], upper[j], lower[j]]),
                          planar_face([upper[i], lower[j], lower[i]])])
        else:
            faces.append(side)
    shell = Part.makeShell(faces)
    assert shell.isClosed()
    panel = Part.makeSolid(shell)
    if panel.Volume < 0:
        panel.reverse()
    assert panel.isValid() and len(panel.Solids) == 1
    assert panel.common(baseline.Shape).Volume < 1e-6
    contact_area = sum(f.common(baseline.Shape).Area for f in panel.Faces)
    assert contact_area > 1
    result = baseline.Shape.fuse(panel).removeSplitter()
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert baseline.Shape.cut(result).Volume < 1e-6
    assert result.common(doc.Body.Shape).Volume < 1e-6
    gap = panel.distToShape(doc.Body.Shape)[0]
    assert gap > 0
    guide_errors = {g.Name: abs(g.Shape.Area-g.Shape.common(result).Area)
                    for g in [upper_guide, lower_guide]}
    assert max(guide_errors.values()) < 1e-6

    feature = doc.getObject('ThumbGapPanel')
    if feature is None:
        feature = doc.ThumbBody.newObject('PartDesign::Feature', 'ThumbGapPanel')
        feature.addProperty('App::PropertyLinkListHidden', 'GuideFaces', 'Construction')
        feature.addProperty('App::PropertyLength', 'PlaneSeparation', 'Construction')
    feature.Label = 'Thumb — панель между базой и большим пальцем'
    feature.BaseFeature = baseline
    feature.GuideFaces = [upper_guide, lower_guide]
    feature.PlaneSeparation = depth
    feature.Shape = result
    doc.ThumbBody.Tip = feature
    doc.recompute()
    doc.ThumbBody.recompute()
    assert abs(doc.ThumbBody.Shape.Volume-result.Volume) < 1e-5
    assert abs(doc.Body.Shape.Volume-base_before) < 1e-6
    baseline.Visibility = False
    doc.BaseThumbGapGuides.Visibility = False
    feature.Visibility = True
    doc.ThumbBody.Visibility = True
    if feature.ViewObject is not None:
        feature.ViewObject.ShapeColor = (.73, .85, .79)
        feature.ViewObject.LineColor = (.2, .28, .25)
        feature.ViewObject.DisplayMode = 'Flat Lines'

    printed = result.copy()
    printed.Placement = pose.inverse().multiply(printed.Placement)
    bounds = printed.optimalBoundingBox()
    printed.translate(App.Vector(-bounds.XMin, -bounds.YMin, -bounds.ZMin))
    mesh = MeshPart.meshFromShape(Shape=printed, LinearDeflection=.07,
                                  AngularDeflection=math.radians(12), Relative=False)
    assert mesh.isSolid() and not mesh.hasNonManifolds()
    mesh.write(str(root/'ThumbPlate-print-flat.stl'))
    summary = {
        'body': doc.ThumbBody.Name, 'tip': feature.Name,
        'guides': [upper_guide.Name, lower_guide.Name],
        'panel_volume_mm3': panel.Volume, 'final_thumb_volume_mm3': result.Volume,
        'plane_separation_mm': depth, 'panel_face_count': len(panel.Faces),
        'contact_with_original_thumb_mm2': contact_area,
        'guide_area_errors_mm2': guide_errors,
        'minimum_panel_to_base_distance_mm': gap,
        'clearance_definition': 'Guide contours use in-plane offsets; no additional compensation for side-wall tilt.',
        'assembly_intersection_mm3': result.common(doc.Body.Shape).Volume,
        'removed_original_thumb_mm3': baseline.Shape.cut(result).Volume,
        'base_volume_change_mm3': doc.Body.Shape.Volume-base_before,
        'is_valid': result.isValid(), 'solid_count': len(result.Solids),
        'shell_count': len(result.Shells), 'closed_mesh': mesh.isSolid(),
        'print_bounds_mm': [bounds.XLength, bounds.YLength, bounds.ZLength],
        'sliced': False,
    }
    (root/'thumb-gap-panel-report.json').write_text(json.dumps(summary, indent=2)+'\n')
    plate_path = root/'thumb-plate-report.json'
    if plate_path.exists():
        plate = json.loads(plate_path.read_text())
        plate.update({'volume_mm3': result.Volume, 'tip': feature.Name,
                      'gap_panel_report': 'thumb-gap-panel-report.json',
                      'print_bounds_mm': summary['print_bounds_mm'], 'closed_mesh': True})
        plate_path.write_text(json.dumps(plate, indent=2)+'\n')
    if doc.getObject('ThumbBaseSeamChamfer') is not None:
        script = root/'base_thumb_seam_finish.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_finish'](doc, root)
        summary['final_thumb_tip'] = doc.ThumbBody.Tip.Name
        summary['final_thumb_volume_with_chamfer_mm3'] = doc.ThumbBody.Shape.Volume
        summary['seam_finish_report'] = 'base-thumb-seam-finish-report.json'
        (root/'thumb-gap-panel-report.json').write_text(json.dumps(summary, indent=2)+'\n')
    return summary
