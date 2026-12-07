"""Close the four manually approved recess faces and join them to Base."""
import json
import FreeCAD as App
import Part


def build_fill(doc, root):
    guides = [doc.RecessGuideFace, doc.RecessGuideFace001,
              doc.RecessGuideLowerFace, doc.RecessGuideLowerFace001]
    upper = [v.Point for v in guides[0].Shape.Vertexes]
    lower = [v.Point for v in guides[2].Shape.Vertexes]
    top = {'S': upper[0], 'A': upper[1], 'R': upper[2],
           'E': guides[1].Shape.Vertexes[0].Point}
    bottom = {'S': lower[0], 'A': lower[1], 'R': lower[2],
              'E': guides[3].Shape.Vertexes[0].Point}
    thicknesses = {key: (top[key]-bottom[key]).Length for key in top}
    assert all(abs(t-doc.MainParameters.PlateDepth.Value) < 1e-6 for t in thicknesses.values())
    feature = doc.getObject('ManualRecessFill')
    # These construction guides refer back to earlier features of Body.
    # Keep their provenance links outside the dependency graph so Body can
    # recompute when its wrist continuation changes.
    if feature is not None:
        for prop, kind in [('GuideFaces', 'App::PropertyLinkListHidden'),
                           ('ProjectionDirection', 'App::PropertyLinkHidden')]:
            if prop in feature.PropertiesList and feature.getTypeIdOfProperty(prop) != kind:
                value = getattr(feature, prop)
                feature.removeProperty(prop)
                feature.addProperty(kind, prop, 'Construction')
                setattr(feature, prop, value)
    projection_length = 0.
    projected_front = (feature is not None and 'ProjectFrontToUpperPlane' in feature.PropertiesList
                       and feature.ProjectFrontToUpperPlane)
    if projected_front:
        edge = feature.ProjectionDirection.Shape.Edges[0]
        direction = edge.Vertexes[1].Point-edge.Vertexes[0].Point
        direction.normalize()
        # The upper front triangle is A/E/a. Extend the lower E corner
        # along the selected guide direction until it reaches that plane.
        front_normal = (top['A']-top['E']).cross(bottom['A']-top['E'])
        front_normal.normalize()
        denominator = front_normal.dot(direction)
        assert abs(denominator) > 1e-8
        projection_length = front_normal.dot(top['E']-bottom['E'])/denominator
        assert projection_length >= 0
        bottom['E'] = bottom['E']+direction*projection_length
    thumb_before = doc.ThumbBody.Shape.Volume
    baseline = doc.OriginalBridgeCountersink

    def face(points):
        result = Part.Face(Part.makePolygon(points+[points[0]]))
        assert result.isValid() and isinstance(result.Surface, Part.Plane)
        return result

    faces = [g.Shape.Faces[0].copy() for g in guides]
    if projected_front:
        # The lower surface and the side by Thumb continue in their original
        # planes. The former two front triangles become one planar wall.
        faces[3] = face([bottom['E'], bottom['A'], bottom['S']])
    for a, b in [('A', 'R'), ('R', 'S'), ('S', 'E'), ('E', 'A')]:
        try:
            side = face([top[a], top[b], bottom[b], bottom[a]])
        except Part.OCCError:
            # At A-R this diagonal matches the existing bridge wall exactly.
            faces.extend([face([top[a], top[b], bottom[b]]),
                          face([top[a], bottom[b], bottom[a]])])
        else:
            faces.append(side)
    shell = Part.makeShell(faces)
    assert shell.isClosed()
    fill = Part.makeSolid(shell)
    if fill.Volume < 0:
        fill.reverse()
    assert fill.isValid() and len(fill.Solids) == 1
    untrimmed_volume = fill.Volume
    trim_keep = None
    trim_reference = None
    if feature is not None and 'TrimFrontToPlane' in feature.PropertiesList and feature.TrimFrontToPlane:
        trim_obj, trim_names = feature.FrontTrimPlane
        if 'FrontTrimNormal' in feature.PropertiesList:
            reference_normal = feature.FrontTrimNormal
            reference_point = feature.FrontTrimPoint
            matches = [(f.Area, i+1) for i, f in enumerate(trim_obj.Shape.Faces)
                       if isinstance(f.Surface, Part.Plane)
                       and f.normalAt(0, 0).dot(reference_normal) > 1-1e-8
                       and abs(reference_normal.dot(f.Vertexes[0].Point-reference_point)) < 1e-6]
            assert matches, 'The approved front trimming plane no longer exists.'
            trim_names = ['Face%d'%max(matches)[1]]
            feature.FrontTrimPlane = (trim_obj, trim_names)
        trim_face = trim_obj.Shape.getElement(trim_names[0])
        assert isinstance(trim_face.Surface, Part.Plane)
        trim_normal = trim_face.normalAt(0, 0)
        trim_origin = trim_face.Vertexes[0].Point
        trim_keep = Part.makeBox(500, 500, 500, App.Vector(-250, -250, -500))
        trim_keep.Placement = App.Placement(trim_origin, App.Rotation(App.Vector(0, 0, 1), trim_normal))
        fill = fill.common(trim_keep).removeSplitter()
        assert fill.isValid() and len(fill.Solids) == 1
        trim_reference = [trim_obj.Name, list(trim_names)]
    assert fill.common(baseline.Shape).Volume < 1e-6
    # The later gap panel uses the explicitly approved in-plane clearances.
    # Keep the older recess clearance check against its original Thumb mate.
    thumb_clearance_reference = (doc.ThumbCounterpanelBore.Shape
                                 if doc.getObject('ThumbGapPanel') is not None
                                 else doc.ThumbBody.Shape)
    gap = fill.distToShape(thumb_clearance_reference)[0]
    assert gap >= doc.OriginalBridgeParameters.AssemblyGap.Value-1e-5
    assert fill.common(doc.ThumbBody.Shape).Volume < 1e-6
    result = baseline.Shape.fuse(fill).removeSplitter()
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert baseline.Shape.cut(result).Volume < 1e-6
    assert result.common(doc.ThumbBody.Shape).Volume < 1e-6
    expected_guides = {g.Name: g.Shape.common(trim_keep) if trim_keep is not None else g.Shape for g in guides}
    match_errors = {name: abs(shape.Area-shape.common(result).Area) for name, shape in expected_guides.items()}
    assert max(match_errors.values()) < 1e-6
    bridge_report = json.loads((root/'original-bridge-report.json').read_text())
    centre = App.Vector(*bridge_report['centre_world'])
    axis = App.Vector(*bridge_report['axis_world'])
    bore = Part.makeCylinder(bridge_report['bore_mm']/2, 40, centre+axis*5, -axis)
    assert result.common(bore).Volume < 1e-6

    if feature is None:
        feature = doc.Body.newObject('PartDesign::Feature', 'ManualRecessFill')
        feature.addProperty('App::PropertyLinkListHidden', 'GuideFaces', 'Construction')
    feature.Label = 'Base — заполнение по четырём выбранным граням'
    feature.BaseFeature = baseline
    feature.GuideFaces = guides
    feature.Shape = result
    doc.Body.Tip = feature
    doc.recompute()
    doc.Body.recompute()
    assert feature.Shape.isValid() and len(feature.Shape.Solids) == 1
    assert abs(doc.Body.Shape.Volume-result.Volume) < 1e-5
    assert abs(doc.ThumbBody.Shape.Volume-thumb_before) < 1e-6
    baseline.Visibility = False
    doc.BaseThumbRecessGuides.Visibility = False
    feature.Visibility = True
    doc.Body.Visibility = True
    if feature.ViewObject is not None:
        wrist_normal = doc.WristMountLayout.PlaneNormal
        wrist_offset = doc.WristMountLayout.PlaneOffset.Value
        feature.ViewObject.DiffuseColor = [
            (.95, .85, .4) if (abs(wrist_normal.dot(f.CenterOfMass)-wrist_offset) < 1e-6
                               and f.normalAt(0, 0).dot(wrist_normal) > 1-1e-8)
            else (.72, .79, .87) for f in result.Faces]
        feature.ViewObject.DisplayMode = 'Flat Lines'
    summary = {
        'tip': feature.Name, 'guide_faces': [g.Name for g in guides],
        'closing_face_count': len(faces), 'added_volume_mm3': fill.Volume,
        'final_base_volume_mm3': result.Volume,
        'is_valid': result.isValid(), 'solid_count': len(result.Solids),
        'shell_count': len(result.Shells),
        'minimum_new_material_gap_to_thumb_mm': fill.distToShape(doc.ThumbBody.Shape)[0],
        'minimum_new_material_gap_to_original_thumb_mm': gap,
        'corner_thicknesses_mm': thicknesses, 'guide_area_errors_mm2': match_errors,
        'front_projected_to_upper_plane': projected_front,
        'front_projection_length_mm': projection_length,
        'projected_bottom_front_corner_world': list(bottom['E']),
        'front_trim_reference': trim_reference,
        'removed_by_front_trim_mm3': untrimmed_volume-fill.Volume,
        'retained_guide_areas_mm2': {name: shape.Area for name, shape in expected_guides.items()},
        'removed_existing_base_mm3': baseline.Shape.cut(result).Volume,
        'assembly_intersection_mm3': result.common(doc.ThumbBody.Shape).Volume,
        'thumb_volume_change_mm3': doc.ThumbBody.Shape.Volume-thumb_before,
        'sliced': False,
    }
    (root/'manual-recess-fill-report.json').write_text(json.dumps(summary, indent=2)+'\n')
    return summary
