"""Fill the selected wrist-side recess up to the adjacent front-wall plane."""
import json
import FreeCAD as App
import Part


def build_fill(doc, root):
    source = doc.OriginalBridgeCountersink
    params = doc.getObject('BaseThumbRecessParameters')
    if params is None:
        params = doc.addObject('App::FeaturePython', 'BaseThumbRecessParameters')
        params.Label = 'Base recess — front plane and thumb clearance'
        params.addProperty('App::PropertyLinkSubGlobal', 'RecessFaces', 'References')
        params.addProperty('App::PropertyLinkSubGlobal', 'FrontPlane', 'References')
        params.addProperty('App::PropertyLength', 'AssemblyGap', 'Dimensions')
        params.RecessFaces = (source, ['Face139', 'Face57', 'Face55'])
        params.FrontPlane = (source, ['Face13'])
        params.AssemblyGap = doc.OriginalBridgeParameters.AssemblyGap.Value
        params.setExpression('AssemblyGap', 'OriginalBridgeParameters.AssemblyGap')
    doc.recompute()
    assert params.AssemblyGap.Value > 0
    if 'AlignToThumbTop' not in params.PropertiesList:
        params.addProperty('App::PropertyBool', 'AlignToThumbTop', 'Dimensions',
                           'Limit the added material to the upper seating plane of Thumb.')
        params.AlignToThumbTop = True
    front_object, front_names = params.FrontPlane
    reference = front_object.Shape.getElement(front_names[0])
    normal = reference.normalAt(0, 0)
    origin = reference.Vertexes[0].Point
    assert isinstance(reference.Surface, Part.Plane)
    recess_object, recess_names = params.RecessFaces
    faces = [recess_object.Shape.getElement(name) for name in recess_names]
    assert all(isinstance(f.Surface, Part.Plane) for f in faces)
    thumb_before = doc.ThumbBody.Shape.Volume

    # Sweep the selected inward walls out to the approved exterior plane.
    # Their shared edges stay shared, so the recess closes without free fins.
    back_halfspace = Part.makeBox(500, 500, 500, App.Vector(-250, -250, -500))
    back_halfspace.Placement = App.Placement(origin, App.Rotation(App.Vector(0, 0, 1), normal))
    parts = [f.extrude(normal*30).common(back_halfspace) for f in faces]
    fill = parts[0].multiFuse(parts[1:]).removeSplitter()
    assert fill.isValid() and len(fill.Solids) == 1

    # Offset the whole plate outline, including its vertical/diagonal corner.
    # This leaves the same clearance around Thumb throughout the new wall.
    outline = doc.ThumbOutline.Shape.Wires[0]
    offset = outline.makeOffset2D(params.AssemblyGap.Value, 0, False, False, False)
    offset_face = Part.Face(offset.Wires[0])
    if offset_face.Area < Part.Face(outline).Area:
        offset = outline.makeOffset2D(-params.AssemblyGap.Value, 0, False, False, False)
        offset_face = Part.Face(offset.Wires[0])
    thumb_normal = doc.Socket_T01.Placement.Rotation.multVec(App.Vector(0, 0, 1))
    offset_face.translate(-thumb_normal*100)
    thumb_keepout = offset_face.extrude(thumb_normal*200)
    fill = fill.cut(thumb_keepout).removeSplitter()
    if params.AlignToThumbTop:
        top_limit = Part.makeBox(500, 500, 500, App.Vector(-250, -250, -500))
        top_limit.Placement = doc.Socket_T01.Placement
        fill = fill.common(top_limit).removeSplitter()
    addition = fill.cut(source.Shape).removeSplitter()
    result = source.Shape.fuse(fill).removeSplitter()
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert source.Shape.cut(result).Volume < 1e-6
    assert addition.common(doc.ThumbBody.Shape).Volume < 1e-6
    distance = addition.distToShape(doc.ThumbBody.Shape)[0]
    assert distance >= params.AssemblyGap.Value-1e-5
    inverse = doc.Socket_T01.Placement.inverse()
    maximum_top = max(inverse.multVec(v.Point).z for v in addition.Vertexes)
    if params.AlignToThumbTop:
        assert maximum_top < 1e-6
    front_faces = [f for f in addition.Faces
                   if abs(abs(f.normalAt(0, 0).dot(normal))-1) < 1e-8
                   and abs(normal.dot(f.Vertexes[0].Point-origin)) < 1e-6]
    assert front_faces and sum(f.Area for f in front_faces) > 1
    bridge_report = json.loads((root/'original-bridge-report.json').read_text())
    axis = App.Vector(*bridge_report['axis_world'])
    centre = App.Vector(*bridge_report['centre_world'])
    bore = Part.makeCylinder(bridge_report['bore_mm']/2, 40, centre+axis*5, -axis)
    assert result.common(bore).Volume < 1e-6

    feature = doc.getObject('OriginalBridgeRecessFill')
    if feature is None:
        feature = doc.Body.newObject('PartDesign::Feature', 'OriginalBridgeRecessFill')
        feature.addProperty('App::PropertyLink', 'Parameters', 'Construction')
    feature.Label = 'Base — wrist-side recess filled flush with front wall'
    feature.BaseFeature = source
    feature.Parameters = params
    feature.Shape = result
    doc.Body.Tip = feature
    doc.recompute()
    source.Visibility = False
    feature.Visibility = True
    doc.Body.Visibility = True
    if feature.ViewObject is not None:
        wrist_normal = doc.WristMountLayout.PlaneNormal
        wrist_offset = doc.WristMountLayout.PlaneOffset.Value
        colours = []
        for f in result.Faces:
            wrist = (abs(wrist_normal.dot(f.CenterOfMass)-wrist_offset) < 1e-6
                     and f.normalAt(0, 0).dot(wrist_normal) > 1-1e-8)
            colours.append((.95, .85, .4) if wrist else (.72, .79, .87))
        feature.ViewObject.DiffuseColor = colours
        feature.ViewObject.DisplayMode = 'Flat Lines'
    assert abs(doc.ThumbBody.Shape.Volume-thumb_before) < 1e-6
    summary = {
        'tip': feature.Name, 'recess_faces': list(recess_names), 'front_plane': front_names[0],
        'front_normal_world': list(normal), 'front_point_world': list(origin),
        'added_volume_mm3': addition.Volume, 'final_volume_mm3': result.Volume,
        'is_valid': result.isValid(), 'solid_count': len(result.Solids),
        'shell_count': len(result.Shells),
        'new_front_plane_area_mm2': sum(f.Area for f in front_faces),
        'new_material_minimum_gap_to_thumb_mm': distance,
        'align_to_thumb_top': params.AlignToThumbTop,
        'new_material_maximum_height_above_thumb_top_mm': maximum_top,
        'assembly_intersection_mm3': result.common(doc.ThumbBody.Shape).Volume,
        'removed_existing_base_mm3': source.Shape.cut(result).Volume,
        'sliced': False,
    }
    (root/'base-thumb-recess-fill.json').write_text(json.dumps(summary, indent=2)+'\n')
    return summary
