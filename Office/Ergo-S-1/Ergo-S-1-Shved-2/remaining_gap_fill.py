"""Close the approved three upper/lower guide triangles and join to Base."""
import json
import FreeCAD as App
import Part


def build_fill(doc, root):
    triangles = [(1, 2, 3), (4, 2, 3), (5, 4, 3)]
    upper_names = ['BaseGapUpperGuideFace', 'BaseGapUpperGuideFace001', 'BaseGapUpperGuideFace002']
    lower_names = ['BaseGapLowerGuideFace', 'BaseGapLowerGuideFace001', 'BaseGapLowerGuideFace002']
    upper_guides = [doc.getObject(name) for name in upper_names]
    lower_guides = [doc.getObject(name) for name in lower_names]
    assert all(upper_guides+lower_guides)

    def labelled_points(guides):
        points = {}
        for guide, labels in zip(guides, triangles):
            assert len(guide.SourcePoints) == 3
            for label, point in zip(labels, guide.SourcePoints):
                assert min((v.Point-point).Length for v in guide.Shape.Vertexes) < 1e-7
                if label in points:
                    assert (points[label]-point).Length < 1e-7
                points[label] = App.Vector(point)
        return points

    top, bottom = labelled_points(upper_guides), labelled_points(lower_guides)
    baseline = doc.ManualRecessFill
    thumb_before = doc.ThumbBody.Shape.Volume

    def planar_face(points):
        face = Part.Face(Part.makePolygon(points+[points[0]]))
        assert face.isValid() and isinstance(face.Surface, Part.Plane)
        return face

    guides = upper_guides+lower_guides
    faces = [g.Shape.Faces[0].copy() for g in guides]
    for a, b in [(1, 2), (2, 4), (4, 5), (5, 3), (3, 1)]:
        try:
            side = planar_face([top[a], top[b], bottom[b], bottom[a]])
        except Part.OCCError:
            # Match the existing plate diagonal at 1-2, and the Thumb gap
            # panel's opposing side diagonal at 5-3.
            if (a, b) == (5, 3):
                split = [[top[a], top[b], bottom[b]], [top[a], bottom[b], bottom[a]]]
            else:
                split = [[top[a], top[b], bottom[a]], [top[b], bottom[b], bottom[a]]]
            faces.extend(planar_face(points) for points in split)
        else:
            faces.append(side)
    shell = Part.makeShell(faces)
    assert shell.isClosed()
    panel = Part.makeSolid(shell)
    if panel.Volume < 0:
        panel.reverse()
    assert panel.isValid() and len(panel.Solids) == 1
    result = baseline.Shape.fuse(panel).removeSplitter()
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    removed = baseline.Shape.cut(result).Volume
    intersection = result.common(doc.ThumbBody.Shape).Volume
    assert removed < 1e-6 and intersection < 1e-6
    gap = panel.distToShape(doc.ThumbBody.Shape)[0]
    assert gap > 0
    guide_errors = {g.Name: abs(g.Shape.Area-g.Shape.common(result).Area) for g in guides}
    assert max(guide_errors.values()) < 1e-6
    cutout_overlap = panel.common(doc.AllSwitchCutouts.Shape).Volume
    assert cutout_overlap < 1e-6
    holes = []
    normal = doc.WristBoltHoles.Placement.Rotation.multVec(App.Vector(0, 0, 1))
    for circle in doc.WristBoltHoles.Geometry:
        centre = doc.WristBoltHoles.Placement.multVec(circle.Center)
        tool = Part.makeCylinder(circle.Radius-.05, 7, centre+normal*2, -normal)
        blocked = tool.common(result).Volume
        assert blocked < 1e-6
        holes.append(blocked)

    feature = doc.getObject('BaseRemainingGapFill')
    if feature is None:
        feature = doc.Body.newObject('PartDesign::Feature', 'BaseRemainingGapFill')
        feature.addProperty('App::PropertyLinkListHidden', 'GuideFaces', 'Construction')
    feature.Label = 'Base — заполнение по трём верхним и трём нижним граням'
    feature.BaseFeature = baseline
    feature.GuideFaces = guides
    feature.Shape = result
    doc.Body.Tip = feature
    feature.recompute()
    doc.Body.recompute()
    assert abs(doc.Body.Shape.Volume-result.Volume) < 1e-5
    assert abs(doc.ThumbBody.Shape.Volume-thumb_before) < 1e-6
    if 'Visibility' in baseline.PropertiesList:
        baseline.Visibility = False
    if 'Visibility' in feature.PropertiesList:
        feature.Visibility = True
    if 'Visibility' in doc.RemainingGapGuides.PropertiesList:
        doc.RemainingGapGuides.Visibility = False
    doc.Body.Visibility = True

    # Store view materials as an ordinary hidden App property too, so a
    # headless save can preserve the yellow shelf in the new view provider.
    normal = doc.WristMountLayout.PlaneNormal
    height = doc.WristMountLayout.PlaneOffset.Value
    materials = []
    for face in result.Faces:
        shelf = (isinstance(face.Surface, Part.Plane)
                 and face.normalAt(0, 0).dot(normal) > 1-1e-8
                 and abs(normal.dot(face.CenterOfMass)-height) < 1e-6)
        material = App.Material()
        material.DiffuseColor = (.95, .85, .4) if shelf else (.72, .79, .87)
        materials.append(material)
    if 'SavedFaceAppearance' not in feature.PropertiesList:
        feature.addProperty('App::PropertyMaterialList', 'SavedFaceAppearance', 'Rendering', '', 4)
    feature.SavedFaceAppearance = materials
    if App.GuiUp and feature.ViewObject is not None:
        doc.RemainingGapGuides.Visibility = False
        feature.ViewObject.ShapeAppearance = materials
        feature.ViewObject.DisplayMode = 'Flat Lines'

    summary = {
        'tip': feature.Name, 'baseline': baseline.Name,
        'guide_faces': [g.Name for g in guides], 'closing_face_count': len(faces),
        'panel_volume_mm3': panel.Volume,
        'added_volume_mm3': result.Volume-baseline.Shape.Volume,
        'final_base_volume_mm3': result.Volume,
        'guide_area_errors_mm2': guide_errors,
        'minimum_panel_to_thumb_distance_mm': gap,
        'assembly_intersection_mm3': intersection,
        'removed_existing_base_mm3': removed,
        'switch_cutout_intersection_mm3': cutout_overlap,
        'blocked_wrist_hole_volumes_mm3': holes,
        'thumb_volume_change_mm3': doc.ThumbBody.Shape.Volume-thumb_before,
        'is_valid': result.isValid(), 'solid_count': len(result.Solids),
        'shell_count': len(result.Shells), 'sliced': False,
    }
    (root/'remaining-gap-fill-report.json').write_text(json.dumps(summary, indent=2)+'\n')
    return summary
