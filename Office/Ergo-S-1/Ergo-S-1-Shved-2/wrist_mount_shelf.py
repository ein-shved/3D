"""Continuous wrist shelf, ending at the former ears; hole centres unchanged."""
import FreeCAD as App
import Part
import Sketcher


def build_mounts(doc):
    body = doc.Body
    previous_tip = body.Tip
    normal = doc.WristMountLayout.PlaneNormal
    height = doc.WristMountLayout.PlaneOffset.Value
    xaxis = App.Vector(1, 0, 0) - normal * normal.x
    xaxis.normalize()
    yaxis = normal.cross(xaxis)
    placement = App.Placement(normal * height, App.Rotation(xaxis, yaxis, normal, 'ZXY'))
    inverse = placement.inverse()

    profile = doc.getObject('WristFlangeProfile')
    if profile is None:
        profile = body.newObject('Sketcher::SketchObject', 'WristFlangeProfile')
    profile.Label = 'Wrist shelf — continuous outline'
    # The user's Sketch marks a direction only. Its geometry is preserved.
    if 'OutlineReference' in profile.PropertiesList:
        profile.removeProperty('OutlineReference')
    for prop, value, description in [
        ('FrontMargin', 6., 'Hole centre to the straight front edge, tangent to the former 6 mm ears.'),
        ('HoleOffset', 3., 'Hole centre beyond the original lower continuation edge; keeps the original mounting positions.')]:
        if prop not in profile.PropertiesList:
            profile.addProperty('App::PropertyLength', prop, 'Mounting shelf', description)
            setattr(profile, prop, value)
    for obsolete in ('EarRadius', 'RootBlend', 'RootOverlap'):
        if obsolete in profile.PropertiesList:
            profile.removeProperty(obsolete)
    margin = profile.FrontMargin.Value
    offset = profile.HoleOffset.Value
    assert margin > 2.25
    while profile.GeometryCount:
        profile.delGeometry(profile.GeometryCount - 1)
    profile.Placement = placement
    centres = []
    roots = []
    for column in (1, 4):
        guide = doc.getObject('WristContinuation_C%d' % column)
        ends = [v.Point for v in guide.Shape.Vertexes
                if abs(normal.dot(v.Point) - height) < 1e-6]
        assert len(ends) == 2
        ends.sort(key=lambda p: p.x)
        a, b = [inverse.multVec(p) for p in ends]
        tangent = b - a
        tangent.normalize()
        outward = App.Vector(tangent.y, -tangent.x, 0)
        midpoint = (a + b) * .5
        centre = midpoint + outward * offset
        centres.append(App.Vector(centre.x, centre.y, 0))
        roots.append({'column': column, 'centre_world': list(placement.multVec(centres[-1]))})

    # Continue the original left/right sides to one common external tangent
    # of the former circular ears. The rear edge follows the existing shelf.
    def guide_ends(name):
        points = [inverse.multVec(v.Point) for v in doc.getObject(name).Shape.Vertexes
                  if abs(normal.dot(v.Point)-height) < 1e-6]
        assert len(points) == 2
        points.sort(key=lambda p: p.x)
        return [App.Vector(p.x, p.y, 0) for p in points]

    left_back = guide_ends('WristUpperContinuation_C1')[0]
    left_front = guide_ends('WristContinuation_C1')[0]
    right_back = guide_ends('WristUpperContinuation_C4')[1]
    right_front = guide_ends('WristContinuation_C4')[1]
    along = centres[1]-centres[0]
    along.normalize()
    outward = App.Vector(along.y, -along.x, 0)
    front_anchor = centres[0]+outward*margin

    def intersect_side(back, front):
        direction = front-back
        denominator = outward.dot(direction)
        assert abs(denominator) > 1e-8
        return back+direction*(outward.dot(front_anchor-back)/denominator)

    new_left = intersect_side(left_back, left_front)
    new_right = intersect_side(right_back, right_front)
    cap = next(face for face in doc.BaseFeature.Shape.Faces
               if face.normalAt(0, 0).dot(normal) > 1-1e-8
               and abs(normal.dot(face.CenterOfMass)-height) < 1e-6)
    boundary = [inverse.multVec(v.Point) for v in cap.OuterWire.OrderedVertexes]
    boundary = [App.Vector(p.x, p.y, 0) for p in boundary]
    first = min(range(len(boundary)), key=lambda i: (boundary[i]-left_back).Length)
    last = min(range(len(boundary)), key=lambda i: (boundary[i]-right_back).Length)
    assert (boundary[first]-left_back).Length < 1e-6
    assert (boundary[last]-right_back).Length < 1e-6
    paths = []
    for step in (1, -1):
        path, i = [], first
        while True:
            path.append(boundary[i])
            if i == last:
                break
            i = (i+step) % len(boundary)
        paths.append(path)
    rear = max(paths, key=lambda path: sum(p.y for p in path)/len(path))
    outline = rear+[new_right, new_left]
    for i, point in enumerate(outline):
        index = profile.addGeometry(Part.LineSegment(point, outline[(i+1) % len(outline)]), False)
        profile.addConstraint(Sketcher.Constraint('Block', index))

    pad = doc.getObject('WristFlange')
    if pad is None:
        pad = body.newObject('PartDesign::Pad', 'WristFlange')
    pad.Label = 'Wrist shelf — panel thickness'
    pad.Profile = profile
    pad.setExpression('Length', 'MainParameters.PlateDepth')
    pad.Reversed = True
    pad.Refine = True
    doc.recompute()
    assert pad.Shape.isValid() and len(pad.Shape.Solids) == 1, pad.getStatusString()

    # A normal pad leans away from the original end planes. Construct its
    # lower outline at the same normal thickness, intersecting both ends
    # with the actual base planes instead. This also keeps the front and
    # rear side faces in their original planes.
    def end_plane(a, b):
        a, b = placement.multVec(a), placement.multVec(b)
        candidates = []
        for face in doc.BaseFeature.Shape.Faces:
            if not isinstance(face.Surface, Part.Plane):
                continue
            n = face.normalAt(0, 0)
            if abs(n.dot(normal)) > 1-1e-8:
                continue
            h = n.dot(face.CenterOfMass)
            if max(abs(n.dot(p)-h) for p in (a, b)) < 1e-6:
                candidates.append((face.Area, n, h))
        assert candidates, 'Original end plane not found.'
        _, n, h = max(candidates, key=lambda item: item[0])
        return n, h

    left_plane = end_plane(left_back, left_front)
    right_plane = end_plane(right_back, right_front)
    depth = pad.Length.Value
    bottom_placement = App.Placement(placement)
    bottom_placement.Base = placement.Base-normal*depth
    bottom_inverse = bottom_placement.inverse()
    lower_outline = [App.Vector(p) for p in outline]
    # End corners move along the adjacent front/rear edge, so those faces
    # also stay planar. The upper outline and mounting holes do not move.
    adjustments = [(0, 1, left_plane),
                   (len(outline)-1, len(outline)-2, left_plane),
                   (len(rear)-1, len(rear)-2, right_plane),
                   (len(rear), len(rear)+1, right_plane)]
    for index, neighbour, (n, h) in adjustments:
        point = bottom_placement.multVec(outline[index])
        direction = placement.Rotation.multVec(outline[neighbour]-outline[index])
        denominator = n.dot(direction)
        assert abs(denominator) > 1e-8
        point += direction*((h-n.dot(point))/denominator)
        local = bottom_inverse.multVec(point)
        lower_outline[index] = App.Vector(local.x, local.y, 0)
        assert abs(n.dot(point)-h) < 1e-7

    lower = doc.getObject('WristFlangeLowerProfile')
    if lower is None:
        lower = body.newObject('Sketcher::SketchObject', 'WristFlangeLowerProfile')
    lower.Label = 'Wrist shelf underside — aligned ends'
    while lower.GeometryCount:
        lower.delGeometry(lower.GeometryCount-1)
    lower.Placement = bottom_placement
    for i, point in enumerate(lower_outline):
        index = lower.addGeometry(Part.LineSegment(point, lower_outline[(i+1) % len(lower_outline)]), False)
        lower.addConstraint(Sketcher.Constraint('Block', index))
    aligned = doc.getObject('WristFlangeAligned')
    if aligned is not None and aligned.TypeId != 'PartDesign::Feature':
        # Replace the temporary ruled loft with analytic plane faces so
        # coincident end faces merge cleanly with the original base.
        if doc.getObject('WristBoltPocket'):
            doc.WristBoltPocket.BaseFeature = pad
        body.Tip = pad
        doc.removeObject(aligned.Name)
        aligned = None
    if aligned is None:
        aligned = body.newObject('PartDesign::Feature', 'WristFlangeAligned')
        aligned.addProperty('App::PropertyLink', 'Profile', 'Construction')
        aligned.addProperty('App::PropertyLinkList', 'Sections', 'Construction')
        aligned.addProperty('App::PropertyLength', 'Thickness', 'Construction')
    aligned.Label = 'Wrist shelf — aligned end planes'
    aligned.BaseFeature = pad
    aligned.Profile = profile
    aligned.Sections = [lower]
    aligned.setExpression('Thickness', 'MainParameters.PlateDepth')
    upper_points = [placement.multVec(p) for p in outline]
    lower_points = [bottom_placement.multVec(p) for p in lower_outline]
    top_face = Part.Face(Part.makePolygon(upper_points+[upper_points[0]]))
    bottom_face = Part.Face(Part.makePolygon(lower_points+[lower_points[0]]))
    winding = top_face.normalAt(0, 0).dot(normal)
    if winding < 0:
        top_face.reverse()
    if bottom_face.normalAt(0, 0).dot(normal) > 0:
        bottom_face.reverse()
    faces = [top_face, bottom_face]
    for i in range(len(upper_points)):
        j = (i+1) % len(upper_points)
        points = [upper_points[i], upper_points[j], lower_points[j], lower_points[i], upper_points[i]]
        face = Part.Face(Part.makePolygon(points))
        assert isinstance(face.Surface, Part.Plane)
        if winding > 0:
            face.reverse()
        faces.append(face)
    shelf = Part.makeSolid(Part.makeShell(faces))
    assert shelf.isValid() and shelf.Volume > 0
    aligned.Shape = pad.Shape.fuse(shelf).removeSplitter()
    doc.recompute()
    assert aligned.Shape.isValid() and len(aligned.Shape.Solids) == 1, aligned.getStatusString()

    holes = doc.getObject('WristBoltHoles')
    if holes is None:
        holes = body.newObject('Sketcher::SketchObject', 'WristBoltHoles')
    holes.Label = 'Two M4 clearance holes — diameter 4.5 mm'
    while holes.GeometryCount:
        holes.delGeometry(holes.GeometryCount-1)
    holes.Placement = placement
    for centre in centres:
        index = holes.addGeometry(Part.Circle(centre, App.Vector(0, 0, 1), 2.25), False)
        holes.addConstraint(Sketcher.Constraint('DistanceX', index, 3, centre.x))
        holes.addConstraint(Sketcher.Constraint('DistanceY', index, 3, centre.y))
        holes.addConstraint(Sketcher.Constraint('Diameter', index, 4.5))
    pocket = doc.getObject('WristBoltPocket')
    if pocket is None:
        pocket = body.newObject('PartDesign::Pocket', 'WristBoltPocket')
    pocket.Label = 'M4 through holes'
    pocket.BaseFeature = aligned
    pocket.Profile = holes
    pocket.setExpression('Length', 'MainParameters.PlateDepth')
    pocket.Reversed = False
    pocket.Refine = True
    body.Tip = pocket
    doc.recompute()
    assert pocket.Shape.isValid() and len(pocket.Shape.Solids) == 1, pocket.getStatusString()
    for ob in (doc.MainBase, doc.BaseFeature, profile, pad, lower, aligned, holes):
        ob.Visibility = False
    if doc.getObject('Sketch'):
        doc.Sketch.Visibility = False
    body.Visibility = True
    pocket.Visibility = True
    colours = []
    for face in pocket.Shape.Faces:
        u0, u1, v0, v1 = face.ParameterRange
        n = face.normalAt((u0+u1)/2, (v0+v1)/2)
        cap = n.dot(normal) > 1-1e-8 and abs(normal.dot(face.CenterOfMass)-height) < 1e-7
        colours.append((.95, .85, .4) if cap else (.72, .79, .87))
    pocket.ViewObject.DiffuseColor = colours
    pocket.ViewObject.DisplayMode = 'Flat Lines'
    if previous_tip and previous_tip.Name not in ('BaseFeature', 'WristFlange', 'WristBoltPocket'):
        body.Tip = previous_tip
        pocket.Visibility = False
        previous_tip.Visibility = True
        doc.recompute()
    return {'holes': roots, 'hole_diameter_mm': 4.5, 'front_margin_mm': margin,
            'thickness_mm': pad.Length.Value, 'front_edge_material_mm': margin-2.25,
            'continuous_shelf': True,
            'ends_aligned_to_base': True,
            'end_planes': [{'normal': list(n), 'offset': h} for n, h in (left_plane, right_plane)],
            'front_edge_world': [list(placement.multVec(p)) for p in (new_left, new_right)],
            'solid_count': len(pocket.Shape.Solids), 'shell_count': len(pocket.Shape.Shells),
            'valid': pocket.Shape.isValid(), 'base_volume_mm3': pocket.Shape.Volume,
            'added_volume_mm3': pocket.Shape.Volume-doc.MainBase.Shape.Volume,
            'left_print_plane_x': pocket.Shape.BoundBox.XMin, 'sliced': False}
