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
    if 'AlignToThumbTop' in params.PropertiesList:
        params.removeProperty('AlignToThumbTop')
    if 'PlateThickness' not in params.PropertiesList:
        params.addProperty('App::PropertyLength', 'PlateThickness', 'Dimensions',
                           'Separation of the two panel planes along the Thumb normal.')
        params.PlateThickness = doc.MainParameters.PlateDepth.Value
        params.setExpression('PlateThickness', 'MainParameters.PlateDepth')
    doc.recompute()
    front_object, front_names = params.FrontPlane
    reference = front_object.Shape.getElement(front_names[0])
    normal = reference.normalAt(0, 0)
    origin = reference.Vertexes[0].Point
    assert isinstance(reference.Surface, Part.Plane)
    recess_object, recess_names = params.RecessFaces
    faces = [recess_object.Shape.getElement(name) for name in recess_names]
    assert all(isinstance(f.Surface, Part.Plane) for f in faces)
    thumb_before = doc.ThumbBody.Shape.Volume

    # Construct the panel directly from six planes. Its upper face is in
    # the Thumb seating plane and its lower face is a full plate thickness
    # below it. The approved front plane and the selected left wall locate
    # their corners; no tall blank is subsequently truncated.
    pose = doc.Socket_T01.Placement
    inverse = pose.inverse()
    local_rotation = pose.Rotation.inverted()
    front_normal = local_rotation.multVec(normal)
    front_offset = front_normal.dot(inverse.multVec(origin))
    left = faces[1]
    left_normal = local_rotation.multVec(left.normalAt(0, 0))
    left_offset = left_normal.dot(inverse.multVec(left.Vertexes[0].Point))
    back_y = max(inverse.multVec(v.Point).y for v in faces[0].Vertexes)
    thumb_left_x = min(inverse.multVec(v.Point).x for v in doc.ThumbOutline.Shape.Vertexes)
    right_top_x = thumb_left_x-params.AssemblyGap.Value
    depth = params.PlateThickness.Value
    assert depth > 0
    right_bottom_x = right_top_x
    # The counterpanel below Thumb leans a little outside its original edge.
    # Locate the lower right corner at the same actual assembly clearance.
    def corner_gap(x):
        corner = Part.Vertex(pose.multVec(App.Vector(x, back_y, -depth)))
        return corner.distToShape(doc.ThumbBody.Shape)[0]
    if corner_gap(right_bottom_x) < params.AssemblyGap.Value:
        low = right_top_x-params.AssemblyGap.Value
        high = right_top_x
        assert corner_gap(low) >= params.AssemblyGap.Value
        for _ in range(28):
            mid = (low+high)/2
            if corner_gap(mid) >= params.AssemblyGap.Value+1e-8:
                low = mid
            else:
                high = mid
        right_bottom_x = low
    determinant = left_normal.x*front_normal.y-left_normal.y*front_normal.x
    assert abs(determinant) > 1e-6
    layers = []
    for z, right_x in [(0., right_top_x), (-depth, right_bottom_x)]:
        front_h = front_offset-front_normal.z*z
        left_h = left_offset-left_normal.z*z
        front_left_x = (left_h*front_normal.y-left_normal.y*front_h)/determinant
        front_left_y = (left_normal.x*front_h-left_h*front_normal.x)/determinant
        front_right_y = (front_h-front_normal.x*right_x)/front_normal.y
        back_left_x = (left_h-left_normal.y*back_y)/left_normal.x
        layers.append([App.Vector(front_left_x, front_left_y, z),
                       App.Vector(right_x, front_right_y, z),
                       App.Vector(right_x, back_y, z),
                       App.Vector(back_left_x, back_y, z)])
    world = [[pose.multVec(p) for p in layer] for layer in layers]
    def planar_face(points):
        face = Part.Face(Part.makePolygon(points+[points[0]]))
        assert isinstance(face.Surface, Part.Plane)
        return face
    panel_faces = [planar_face(world[0]), planar_face(list(reversed(world[1])))]
    for i in range(4):
        j = (i+1)%4
        panel_faces.append(planar_face([world[0][i], world[0][j], world[1][j], world[1][i]]))
    shell = Part.makeShell(panel_faces)
    assert shell.isClosed()
    fill = Part.makeSolid(shell)
    if fill.Volume < 0:
        fill.reverse()
    assert fill.isValid() and len(fill.Solids) == 1
    addition = fill.cut(source.Shape).removeSplitter()
    result = source.Shape.fuse(fill).removeSplitter()
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert source.Shape.cut(result).Volume < 1e-6
    assert addition.common(doc.ThumbBody.Shape).Volume < 1e-6
    distance = addition.distToShape(doc.ThumbBody.Shape)[0]
    assert distance >= params.AssemblyGap.Value-1e-5
    maximum_top = max(inverse.multVec(v.Point).z for v in addition.Vertexes)
    assert maximum_top < 1e-6
    assert all(abs(p.z) < 1e-8 for p in layers[0])
    assert all(abs(p.z+depth) < 1e-8 for p in layers[1])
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
        'construction': 'Six planar faces; upper and lower corner sets constructed at full panel thickness',
        'plate_thickness_mm': depth, 'panel_face_count': len(panel_faces),
        'panel_corner_layers_thumb_local': [[list(p) for p in layer] for layer in layers],
        'right_top_x_mm': right_top_x, 'right_bottom_x_mm': right_bottom_x,
        'new_material_maximum_height_above_thumb_top_mm': maximum_top,
        'assembly_intersection_mm3': result.common(doc.ThumbBody.Shape).Volume,
        'removed_existing_base_mm3': source.Shape.cut(result).Volume,
        'sliced': False,
    }
    (root/'base-thumb-recess-fill.json').write_text(json.dumps(summary, indent=2)+'\n')
    return summary
