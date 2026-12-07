"""Close the approved guide planes and join the counterpanel to Thumb."""
import json
import math
import FreeCAD as App
import Part
import Sketcher
import MeshPart


def build_counterpanel(doc, root):
    report = json.loads((root/'thumb-counterpanel-guides.json').read_text())
    source = json.loads((root/'base-thumb-original-guides.json').read_text())
    points = {k: App.Vector(*p) for k, p in source['layers']['Lower']['vertices_world'].items()}
    points['Q'] = App.Vector(*report['new_edge_world'][1])
    axis = App.Vector(*report['axis_world'])
    centre = App.Vector(*report['axis_point_world'])
    plane_point = App.Vector(*report['outside_plane_point_world'])
    lower_c = points['C']-axis*((points['C']-plane_point).dot(axis))
    lower_left = App.Vector(*report['underside_join_world']['L'])
    lower_right = App.Vector(*report['underside_join_world']['Q'])
    baseline = doc.ThumbMountPocket
    base_before = doc.Body.Shape.Volume

    def face(vertices):
        result = Part.Face(Part.makePolygon(vertices+[vertices[0]]))
        assert result.isValid() and isinstance(result.Surface, Part.Plane)
        return result

    faces = [face([points[k] for k in keys]) for keys in
             [('L', 'J', 'C'), ('J', 'D', 'C'), ('J', 'Q', 'D')]]
    faces += [
        face([lower_left, lower_right, lower_c]),
        face([points['C'], points['L'], lower_left, lower_c]),
        face([points['C'], points['D'], points['Q'], lower_right, lower_c]),
        face([points['L'], points['J'], points['Q'], lower_right, lower_left]),
    ]
    shell = Part.makeShell(faces)
    assert shell.isClosed()
    addition = Part.makeSolid(shell)
    if addition.Volume < 0:
        addition.reverse()
    assert addition.isValid() and len(addition.Solids) == 1
    raw_volume = addition.Volume

    thumb_normal = doc.Socket_T01.Placement.Rotation.multVec(App.Vector(0, 0, 1))
    tools = []
    for i in range(1, 7):
        profile = Part.Face(doc.getObject('ThumbCut_T%02d_Exit'%i).Shape.Wires[0])
        profile.translate(-thumb_normal*50)
        tools.append(profile.extrude(thumb_normal*100))
    socket_clearance = Part.makeCompound(tools)
    addition = addition.cut(socket_clearance).removeSplitter()
    # Remove the thin triangular tail left outside the first socket tool.
    # Only the new panel is trimmed; the switch plate stays intact.
    thumb_pose = doc.Socket_T01.Placement
    first_socket_end_y = max(thumb_pose.inverse().multVec(v.Point).y
                             for v in doc.ThumbCut_T01_Exit.Shape.Vertexes)
    fin_tool = Part.makeBox(500, 500, 500, App.Vector(-250, first_socket_end_y-500, -250))
    fin_tool.Placement = thumb_pose
    removed_fin_volume = addition.common(fin_tool).Volume
    addition = addition.cut(fin_tool).removeSplitter()
    assert addition.isValid() and len(addition.Solids) == 1
    assert addition.common(socket_clearance).Volume < 1e-6
    assert addition.common(doc.Body.Shape).Volume < 1e-6
    assert addition.common(baseline.Shape).Volume < 1e-6
    combined = baseline.Shape.fuse(addition).removeSplitter()
    assert combined.isValid() and len(combined.Solids) == len(combined.Shells) == 1

    blank = doc.getObject('ThumbCounterpanelBlank')
    if blank is None:
        blank = doc.ThumbBody.newObject('PartDesign::Feature', 'ThumbCounterpanelBlank')
    blank.Label = 'Thumb — joined mating panel, socket clearances'
    blank.BaseFeature = baseline
    if 'DraftParameters' not in blank.PropertiesList:
        blank.addProperty('App::PropertyLink', 'DraftParameters', 'Construction')
        blank.addProperty('App::PropertyString', 'Construction', 'Construction')
    blank.DraftParameters = doc.ThumbCounterpanelGuideParameters
    blank.Construction = 'Seven planar closing faces, underside socket clearances, fused to ThumbMountPocket.'
    blank.Shape = combined

    sketch = doc.getObject('ThumbCounterpanelBoreProfile')
    if sketch is None:
        sketch = doc.ThumbBody.newObject('Sketcher::SketchObject', 'ThumbCounterpanelBoreProfile')
    sketch.Label = 'Thumb mating panel — coaxial M3 bore'
    sketch.Placement = App.Placement(centre+axis, App.Rotation(App.Vector(0, 0, 1), axis))
    for index in reversed(range(sketch.GeometryCount)):
        sketch.delGeometry(index)
    radius = report['bore_mm']/2
    circle = sketch.addGeometry(Part.Circle(App.Vector(), App.Vector(0, 0, 1), radius), False)
    sketch.addConstraint(Sketcher.Constraint('Coincident', circle, 3, -1, 1))
    diameter = sketch.addConstraint(Sketcher.Constraint('Diameter', circle, radius*2))
    sketch.setExpression('Constraints[%d]'%diameter, 'OriginalBridgeParameters.BoreDiameter')
    pocket = doc.getObject('ThumbCounterpanelBore')
    if pocket is None:
        pocket = doc.ThumbBody.newObject('PartDesign::Pocket', 'ThumbCounterpanelBore')
    pocket.Label = 'Thumb mating panel — M3 through bore, external nut'
    pocket.BaseFeature = blank
    pocket.Profile = sketch
    pocket.Type = 'ThroughAll'
    pocket.Reversed = False
    pocket.Refine = True
    doc.ThumbBody.Tip = pocket
    doc.recompute()
    doc.ThumbBody.recompute()
    result = pocket.Shape
    assert abs(doc.ThumbBody.Shape.Volume-result.Volume) < 1e-5
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1, pocket.getStatusString()
    bore = Part.makeCylinder(radius, 40, centre+axis*5, -axis)
    expected = combined.cut(bore).removeSplitter()
    assert abs(result.Volume-expected.Volume) < 1e-4
    assert result.common(bore).Volume < 1e-6
    assert baseline.Shape.cut(result).Volume < 1e-6
    assert result.common(doc.Body.Shape).Volume < 1e-6
    assert abs(doc.Body.Shape.Volume-base_before) < 1e-6
    guide_faces = [doc.getObject('ThumbCounterContact%d'%i) for i in range(1, 4)]+[doc.ThumbCounterOutside1]
    match_errors = {obj.Name: abs(obj.Shape.Area-obj.Shape.common(result).Area) for obj in guide_faces}
    assert max(match_errors.values()) < 1e-5
    contact_area = sum(f.common(doc.Body.Shape).Area for f in result.Faces)
    assert contact_area > 100
    side_gap = doc.Body.Shape.distToShape(baseline.Shape)[0]
    assert side_gap >= doc.OriginalBridgeParameters.AssemblyGap.Value-1e-5

    for obj in [baseline, blank, sketch]:
        obj.Visibility = False
    doc.ThumbCounterpanelGuides.Visibility = False
    doc.ThumbBody.Visibility = True
    pocket.Visibility = True
    pocket.ViewObject.ShapeColor = (.73, .85, .79)
    pocket.ViewObject.LineColor = (.2, .28, .25)
    pocket.ViewObject.DisplayMode = 'Flat Lines'

    # Keep the existing thumb-local STL axes. The new panel protrudes below
    # the old flat underside; the filename does not imply a verified setup.
    printed = result.copy()
    printed.Placement = doc.Socket_T01.Placement.inverse().multiply(printed.Placement)
    bounds = printed.optimalBoundingBox()
    printed.translate(App.Vector(-bounds.XMin, -bounds.YMin, -bounds.ZMin))
    mesh = MeshPart.meshFromShape(Shape=printed, LinearDeflection=.07,
                                  AngularDeflection=math.radians(12), Relative=False)
    assert mesh.isSolid() and not mesh.hasNonManifolds()
    mesh.write(str(root/'ThumbPlate-print-flat.stl'))
    summary = {
        'body': doc.ThumbBody.Name, 'tip': pocket.Name,
        'raw_counterpanel_volume_mm3': raw_volume,
        'socket_trimmed_counterpanel_volume_mm3': addition.Volume,
        'removed_first_socket_fin_mm3': removed_fin_volume,
        'first_socket_end_trim_y_mm': first_socket_end_y,
        'baseline_volume_mm3': baseline.Shape.Volume, 'final_volume_mm3': result.Volume,
        'net_added_volume_mm3': result.Volume-baseline.Shape.Volume,
        'solid_count': len(result.Solids), 'shell_count': len(result.Shells),
        'is_valid': result.isValid(), 'closed_mesh': mesh.isSolid(),
        'assembly_intersection_mm3': result.common(doc.Body.Shape).Volume,
        'clamping_contact_area_mm2': contact_area,
        'side_gap_to_original_thumb_mm': side_gap,
        'material_removed_from_original_thumb_mm3': baseline.Shape.cut(result).Volume,
        'guide_face_area_errors_mm2': match_errors,
        'bore_mm': radius*2, 'bore_axis_world': list(axis),
        'nut': 'external ordinary M3 nut; no recess',
        'print_bounds_mm': [bounds.XLength, bounds.YLength, bounds.ZLength],
        'stl_axes': 'Thumb local XY; bounding box minimum at zero. Print orientation not reviewed.',
        'sliced': False,
    }
    (root/'thumb-counterpanel-solid-report.json').write_text(json.dumps(summary, indent=2)+'\n')
    plate_path = root/'thumb-plate-report.json'
    if plate_path.exists():
        plate_report = json.loads(plate_path.read_text())
        plate_report.update({
            'baseline_volume_mm3': baseline.Shape.Volume,
            'volume_mm3': result.Volume, 'tip': pocket.Name,
            'counterpanel_report': 'thumb-counterpanel-solid-report.json',
            'print_bounds_mm': summary['print_bounds_mm'],
            'print_orientation': summary['stl_axes'],
            'closed_mesh': True, 'sliced': False,
        })
        plate_path.write_text(json.dumps(plate_report, indent=2)+'\n')
    return summary
