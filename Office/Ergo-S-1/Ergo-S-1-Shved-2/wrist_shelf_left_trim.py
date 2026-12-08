"""Trim the left shelf in the original side-face plane, preserving the whole Base."""
import json
import FreeCAD as App
import Part


def _extend_transition_edge(doc, shape, corner, shelf_normal, cut_normal):
    """Continue the selected transition edge up to the shelf's upper plane."""
    start = App.Vector(49.20510456146867, 74.9273798942803, 18.779565867125758)
    patches = [face for face in shape.Faces
               if isinstance(face.Surface, Part.Plane) and len(face.Vertexes) == 3
               and face.normalAt(0, 0).dot(shelf_normal) < -1+1e-8
               and face.Area < .2
               and any((v.Point-corner).Length < 1e-6 for v in face.Vertexes)]
    assert len(patches) == 1
    patch = patches[0]
    other_points = [v.Point for v in patch.Vertexes if (v.Point-corner).Length > 1e-6]
    cut_points = [p for p in other_points if abs(cut_normal.dot(p-corner)) < 1e-6]
    assert len(cut_points) == 1
    on_cut = cut_points[0]
    on_neighbour = next(p for p in other_points if (p-on_cut).Length > 1e-6)
    height = doc.WristMountLayout.PlaneOffset.Value

    def extend_to_top(point):
        direction = point-start
        parameter = (height-shelf_normal.dot(start))/shelf_normal.dot(direction)
        assert parameter > 1
        return start+direction*parameter

    end = extend_to_top(corner)
    vertices = [start, end, extend_to_top(on_neighbour), extend_to_top(on_cut)]
    faces = []
    for ids in [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]:
        points = [vertices[i] for i in ids]
        faces.append(Part.Face(Part.makePolygon(points+[points[0]])))
    tool = Part.makeSolid(Part.makeShell(faces))
    if tool.Volume < 0:
        tool.reverse()
    assert tool.isValid()
    trimmed = shape.cut(tool).removeSplitter()
    assert trimmed.isValid() and len(trimmed.Solids) == 1
    assert patch.common(trimmed).Area < 1e-6
    extended_edges = [edge for edge in trimmed.Edges
                      if len(edge.Vertexes) == 2
                      and all(min((v.Point-p).Length for v in edge.Vertexes) < 1e-6
                              for p in [start, end])]
    assert len(extended_edges) == 1
    return trimmed, {
        'start': list(start), 'old_end': list(corner), 'new_end': list(end),
        'extension_mm': (end-corner).Length,
        'total_length_mm': extended_edges[0].Length,
        'removed_shelf_material_mm3': shape.cut(trimmed).Volume,
        'removed_small_face_area_mm2': patch.Area,
    }


def build_trim(doc, root):
    source = doc.BaseSurfaceCleanup
    protected = doc.BaseFeature
    feature = doc.getObject('WristShelfLeftTrim')
    a = App.Vector(50.27585865403962, 64.81889797177016, 21.46874367125043)
    b = App.Vector(51.66673544177406, 62.491816935315335, 21.13615254783592)
    if feature is not None:
        a, b = feature.DirectionStart, feature.DirectionEnd
    direction = b-a
    direction.normalize()
    shelf_normal = App.Vector(doc.WristMountLayout.PlaneNormal)
    shelf_normal.normalize()
    assert abs(direction.dot(shelf_normal)) < 1e-7
    original = source.Shape
    reference_faces = [(i, face) for i, face in enumerate(original.Faces, 1)
                       if isinstance(face.Surface, Part.Plane)
                       and abs(face.normalAt(0, 0).dot(shelf_normal)) < 1-1e-8
                       and all(min((v.Point-p).Length for v in face.Vertexes) < 1e-6
                               for p in [a, b])]
    assert len(reference_faces) == 1
    reference_index, reference_face = reference_faces[0]
    cut_normal = reference_face.normalAt(0, 0)
    left_centre = doc.WristBoltHoles.Placement.multVec(doc.WristBoltHoles.Geometry[0].Center)
    right_centre = doc.WristBoltHoles.Placement.multVec(doc.WristBoltHoles.Geometry[1].Center)
    if cut_normal.dot(left_centre-a) < 0:
        cut_normal = -cut_normal
    assert cut_normal.dot(right_centre-a) < 0
    side_axis = cut_normal.cross(direction)
    side_axis.normalize()
    points = [a-direction*500-side_axis*500,
              a+direction*500-side_axis*500,
              a+direction*500+side_axis*500,
              a-direction*500+side_axis*500]
    half_space = Part.Face(Part.makePolygon(points+[points[0]])).extrude(cut_normal*1000)
    # The cut continues the existing side plane at the selected edge.
    # Preserve the entire pre-shelf Base: all column continuations and
    # their original endpoints remain intact. Only added shelf stock goes.
    kept = protected.Shape
    assert kept.cut(original).Volume < 1e-6
    result = original.cut(half_space).fuse(kept).removeSplitter()
    result, edge_extension = _extend_transition_edge(doc, result, a, shelf_normal, cut_normal)
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    preserved_loss = kept.cut(result).Volume
    added = result.cut(original).Volume
    assert preserved_loss < 1e-6 and added < 1e-6
    guides = ['WristUpperContinuation_C1', 'WristContinuation_C1',
              'WristUpperContinuation_C2', 'WristContinuation_C2']
    lost_areas = {name: doc.getObject(name).Shape.cut(result).Area for name in guides}
    assert max(lost_areas.values()) < 1e-6
    end_faces = [face for face in result.Faces
                 if isinstance(face.Surface, Part.Plane)
                 and face.normalAt(0, 0).dot(cut_normal) > 1-1e-8
                 and abs(cut_normal.dot(face.CenterOfMass-a)) < 1e-6]
    assert len(end_faces) == 1
    assert abs(result.BoundBox.XMin-original.BoundBox.XMin) < 1e-6
    assert result.common(doc.ThumbBody.Shape).Volume < 1e-6
    holes = []
    for circle, centre in zip(doc.WristBoltHoles.Geometry, [left_centre, right_centre]):
        bore = Part.makeCylinder(circle.Radius-.05, 3, centre, -shelf_normal)
        ring = Part.makeCylinder(circle.Radius+.15, 3, centre, -shelf_normal)
        assert result.common(bore).Volume < 1e-6
        holes.append(result.common(ring).Volume)
    assert holes[0] < 1e-6 and holes[1] > 1
    assert not any(face.Area < .02 and 45 < face.CenterOfMass.x < 55
                   and 59 < face.CenterOfMass.y < 70 for face in result.Faces)

    if feature is None:
        feature = doc.Body.newObject('PartDesign::Feature', 'WristShelfLeftTrim')
        feature.addProperty('App::PropertyVector', 'DirectionStart', 'Cut plane')
        feature.addProperty('App::PropertyVector', 'DirectionEnd', 'Cut plane')
        feature.addProperty('App::PropertyVector', 'CutPlaneNormal', 'Cut plane')
        feature.addProperty('App::PropertyLinkHidden', 'PreservedBase', 'Construction')
        feature.addProperty('App::PropertyLinkSubHidden', 'DirectionReference', 'Construction')
    feature.Label = 'Base — левая полка усечена, продолжения C1–C2 сохранены'
    if 'CutPlaneReference' not in feature.PropertiesList:
        feature.addProperty('App::PropertyLinkSubHidden', 'CutPlaneReference', 'Cut plane')
    if 'ExtendedEdgeStart' not in feature.PropertiesList:
        feature.addProperty('App::PropertyVector', 'ExtendedEdgeStart', 'Transition edge')
        feature.addProperty('App::PropertyVector', 'ExtendedEdgeEnd', 'Transition edge')
    if 'ContinuationLimit' in feature.PropertiesList:
        feature.removeProperty('ContinuationLimit')
    feature.BaseFeature = source
    feature.PreservedBase = protected
    if 'ContinuationsSource' in feature.PropertiesList:
        feature.ContinuationsSource = doc.BaseFeature
    feature.CutPlaneReference = (source, ['Face'+str(reference_index)])
    feature.ExtendedEdgeStart = App.Vector(*edge_extension['start'])
    feature.ExtendedEdgeEnd = App.Vector(*edge_extension['new_end'])
    feature.DirectionStart, feature.DirectionEnd = a, b
    feature.CutPlaneNormal = cut_normal
    matching = [i for i, edge in enumerate(original.Edges, 1)
                if len(edge.Vertexes) == 2
                and all(min((v.Point-p).Length for v in edge.Vertexes) < 1e-6 for p in [a, b])]
    if matching:
        feature.DirectionReference = (source, ['Edge'+str(matching[0])])
    feature.Shape = result
    doc.Body.Tip = feature
    feature.recompute()
    doc.Body.recompute()
    assert abs(doc.Body.Shape.Volume-result.Volume) < 1e-6
    source.Visibility = False
    feature.Visibility = True
    if App.GuiUp:
        height = doc.WristMountLayout.PlaneOffset.Value
        materials = []
        for face in result.Faces:
            cap = (isinstance(face.Surface, Part.Plane)
                   and face.normalAt(0, 0).dot(shelf_normal) > 1-1e-8
                   and abs(shelf_normal.dot(face.CenterOfMass)-height) < 1e-6)
            material = App.Material()
            material.DiffuseColor = (.95, .85, .4) if cap else (.72, .79, .87)
            materials.append(material)
        for obj in [feature, doc.Body]:
            obj.ViewObject.ShapeAppearance = materials
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Transparency = 0
            obj.ViewObject.Visibility = True
    report = {
        'tip': feature.Name, 'source': source.Name,
        'cut_line_start': list(a), 'cut_line_end': list(b),
        'cut_plane_normal': list(cut_normal),
        'cut_plane_mode': 'original_side_face',
        'cut_plane_reference': source.Name+'.Face'+str(reference_index),
        'transition_edge_extension': edge_extension,
        'cut_plane_perpendicular_to_shelf': abs(cut_normal.dot(shelf_normal)) < 1e-8,
        'preserved_base': protected.Name, 'preserved_base_removed_mm3': preserved_loss,
        'preserved_continuation_columns': [1, 2],
        'cut_end_face_count': len(end_faces),
        'cut_end_face_area_mm2': end_faces[0].Area,
        'lost_continuation_areas_mm2': lost_areas,
        'added_material_mm3': added,
        'initial_base_volume_mm3': original.Volume, 'final_base_volume_mm3': result.Volume,
        'left_hole_and_surrounding_shelf_removed': True,
        'right_hole_retained': True,
        'hole_surrounding_material_mm3': holes,
        'left_print_plane_unchanged': True,
        'valid': result.isValid(), 'solids': len(result.Solids),
        'shells': len(result.Shells), 'sliced': False,
    }
    if doc.getObject('WristC1BoltHole') is not None:
        script = root/'wrist_c1_bolt_hole.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_hole'](doc, root)
        report['final_body_tip'] = doc.Body.Tip.Name
        report['final_body_volume_mm3'] = doc.Body.Shape.Volume
        report['c1_bolt_hole_report'] = 'wrist-c1-bolt-hole-report.json'
    (root/'wrist-shelf-left-trim-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report
