"""Independent planar thumb plate from the six original socket poses."""
import FreeCAD as App
import Part
import Sketcher


def convex_hull(points):
    points = sorted(set((round(p.x, 10), round(p.y, 10)) for p in points))

    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])

    lower, upper = [], []
    for p in points:
        while len(lower) > 1 and cross(lower[-2], lower[-1], p) <= 1e-8:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) > 1 and cross(upper[-2], upper[-1], p) <= 1e-8:
            upper.pop()
        upper.append(p)
    return [App.Vector(x, y, 0) for x, y in lower[:-1]+upper[:-1]]


def polygon_sketch(body, name, label, placement, points):
    doc = body.Document
    sketch = doc.getObject(name)
    if sketch is None:
        sketch = body.newObject('Sketcher::SketchObject', name)
    sketch.Label = label
    while sketch.GeometryCount:
        sketch.delGeometry(sketch.GeometryCount-1)
    sketch.Placement = placement
    for i, p in enumerate(points):
        index = sketch.addGeometry(Part.LineSegment(p, points[(i+1) % len(points)]), False)
        sketch.addConstraint(Sketcher.Constraint('Block', index))
    return sketch


def build_thumb(doc):
    params = doc.MainParameters
    opening = params.Opening.Value
    depth = params.PlateDepth.Value
    land = params.LatchLand.Value
    rim = params.ShelfWidth.Value
    extension = params.EndExtension.Value
    tool_top = params.ToolTop.Value
    tool_bottom = params.ToolBottom.Value
    assert depth > land > 0 and rim > 0
    # Extend the exposed latch ends as on the finger plate: the 45 degree
    # underside relief must finish before the outer edge of the stock.
    assert rim+extension > depth-land
    sockets = [doc.getObject('Socket_T%02d' % i) for i in range(1, 7)]
    placement = App.Placement(sockets[0].Placement)
    inverse = placement.inverse()
    normal = placement.Rotation.multVec(App.Vector(0, 0, 1))
    plane_error = max(abs(normal.dot(s.Placement.Base-placement.Base)) for s in sockets)
    normal_error = max((normal-s.Placement.Rotation.multVec(App.Vector(0, 0, 1))).Length for s in sockets)
    assert plane_error < 1e-6 and normal_error < 1e-8

    body = doc.getObject('ThumbBody')
    if body is None:
        body = doc.addObject('PartDesign::Body', 'ThumbBody')
    previous_tip = body.Tip
    body.Label = 'Thumb — большой палец'
    if 'SocketReferences' not in body.PropertiesList:
        body.addProperty('App::PropertyLinkList', 'SocketReferences', 'Layout')
    body.SocketReferences = sockets
    outer_points = []
    half_x = opening/2+rim
    half_y = opening/2+rim+extension
    for socket in sockets:
        for x, y in [(-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y)]:
            outer_points.append(inverse.multVec(socket.Placement.multVec(App.Vector(x, y, 0))))

    # Each part has its own mounting plane: continue the planar stock
    # toward the wrist, using the wrist outline only to locate the overlap.
    for prop, value, description in [
        ('MountHoleDiameter', 4.5, 'M4 through-hole diameter.'),
        ('MountEdgeMargin', 6., 'Mounting-hole centre to the front edge.'),
        ('MountUnderWrist', 6.3, 'Hole-centre depth inside the wrist footprint, measured in the thumb plane.')]:
        if prop not in body.PropertiesList:
            body.addProperty('App::PropertyLength', prop, 'Wrist mounting', description)
            setattr(body, prop, value)
    hole_diameter = body.MountHoleDiameter.Value
    edge_margin = body.MountEdgeMargin.Value
    under_wrist = body.MountUnderWrist.Value
    assert edge_margin > hole_diameter/2 and under_wrist > hole_diameter/2
    wrist_points = [inverse.multVec(v) for v in doc.WristRestContour.Shape.Wires[0].discretize(Deflection=.05)]
    wrist_points = [App.Vector(p.x, p.y, 0) for p in wrist_points]
    if (wrist_points[0]-wrist_points[-1]).Length > 1e-8:
        wrist_points.append(wrist_points[0])
    wrist_footprint = Part.Face(Part.makePolygon(wrist_points))
    mount_centres = []
    wrist_entries = []
    # Keep the holes apart, below the first and last thumb columns.
    for socket in (sockets[0], sockets[3]):
        x = inverse.multVec(socket.Placement.Base).x
        intersections = []
        for a, b in zip(wrist_points, wrist_points[1:]):
            if abs(b.x-a.x) < 1e-10:
                continue
            fraction = (x-a.x)/(b.x-a.x)
            if -1e-9 <= fraction <= 1+1e-9:
                y = a.y+fraction*(b.y-a.y)
                if y < -half_y:
                    intersections.append(y)
        assert intersections, 'Wrist footprint entry not found.'
        entry = max(intersections)
        centre = App.Vector(x, entry-under_wrist, 0)
        assert wrist_footprint.isInside(centre, 1e-6, True)
        assert Part.Vertex(centre).distToShape(wrist_footprint.OuterWire)[0] > hole_diameter/2
        mount_centres.append(centre)
        wrist_entries.append(entry)
    left = min(p.x for p in outer_points)
    right = max(p.x for p in outer_points)
    front = min(p.y for p in mount_centres)-edge_margin
    outer_points.extend([App.Vector(left, front, 0), App.Vector(right, front, 0)])
    outline = convex_hull(outer_points)
    profile = polygon_sketch(body, 'ThumbOutline', 'Thumb plate — outer contour', placement, outline)
    pad = doc.getObject('ThumbBlank')
    if pad is None:
        pad = body.newObject('PartDesign::Pad', 'ThumbBlank')
    pad.Label = 'Thumb stock — panel thickness'
    pad.Profile = profile
    pad.setExpression('Length', 'MainParameters.PlateDepth')
    pad.Reversed = True
    pad.Refine = True
    doc.recompute()
    assert pad.Shape.isValid() and len(pad.Shape.Solids) == 1, pad.getStatusString()
    previous = pad
    construction = [profile, pad]
    cuts = []
    socket_report = []
    for socket in sockets:
        key = socket.Name.removeprefix('Socket_')
        sections = []
        for label, z, half_open_y in [('Entry', tool_top, opening/2),
                                     ('Latch', -land, opening/2),
                                     ('BevelEnd', -depth, opening/2+depth-land),
                                     ('Exit', -tool_bottom, opening/2+depth-land)]:
            section_placement = App.Placement(socket.Placement)
            section_placement.Base = socket.Placement.multVec(App.Vector(0, 0, z))
            h = opening/2
            points = [App.Vector(-h, -half_open_y, 0), App.Vector(h, -half_open_y, 0),
                      App.Vector(h, half_open_y, 0), App.Vector(-h, half_open_y, 0)]
            section = polygon_sketch(body, 'ThumbCut_%s_%s' % (key, label),
                                     '%s — %s' % (key, label), section_placement, points)
            sections.append(section)
        cut = doc.getObject('ThumbSocket_'+key)
        if cut is None:
            cut = body.newObject('PartDesign::SubtractiveLoft', 'ThumbSocket_'+key)
        cut.Label = key+' — MX opening and latch relief'
        cut.BaseFeature = previous
        cut.Profile = sections[0]
        cut.Sections = sections[1:]
        cut.Ruled = True
        cut.Refine = True
        previous = cut
        cuts.append(cut)
        construction.extend(sections+[cut])
        doc.recompute()
        assert cut.Shape.isValid() and len(cut.Shape.Solids) == 1, cut.getStatusString()
        socket_report.append({'id': key, 'centre_world': list(socket.Placement.Base),
                              'position_in_thumb_plane_mm': list(inverse.multVec(socket.Placement.Base))})

    holes = doc.getObject('ThumbMountHoles')
    if holes is None:
        holes = body.newObject('Sketcher::SketchObject', 'ThumbMountHoles')
    holes.Label = 'Thumb wrist mount — two M4 clearance holes'
    while holes.GeometryCount:
        holes.delGeometry(holes.GeometryCount-1)
    holes.Placement = placement
    for centre in mount_centres:
        index = holes.addGeometry(Part.Circle(centre, App.Vector(0, 0, 1), hole_diameter/2), False)
        holes.addConstraint(Sketcher.Constraint('DistanceX', index, 3, centre.x))
        holes.addConstraint(Sketcher.Constraint('DistanceY', index, 3, centre.y))
        holes.addConstraint(Sketcher.Constraint('Diameter', index, hole_diameter))
    pocket = doc.getObject('ThumbMountPocket')
    if pocket is None:
        pocket = body.newObject('PartDesign::Pocket', 'ThumbMountPocket')
    pocket.Label = 'Thumb wrist mount — M4 through holes'
    pocket.BaseFeature = previous
    pocket.Profile = holes
    pocket.setExpression('Length', 'MainParameters.PlateDepth')
    pocket.Reversed = False
    pocket.Refine = True
    construction.extend([holes, pocket])
    body.Tip = pocket
    doc.recompute()
    assert pocket.Shape.isValid() and len(pocket.Shape.Solids) == 1, pocket.getStatusString()
    for obj in construction:
        obj.Visibility = False
    pocket.Visibility = True
    pocket.ViewObject.ShapeColor = (.73, .85, .79)
    pocket.ViewObject.LineColor = (.2, .28, .25)
    pocket.ViewObject.DisplayMode = 'Flat Lines'
    body.Visibility = True
    doc.ThumbContours.Visibility = False
    if previous_tip and previous_tip.Name not in ['ThumbBlank', 'ThumbMountPocket']+[c.Name for c in cuts]:
        body.Tip = previous_tip
        pocket.Visibility = False
        previous_tip.Visibility = True
        doc.recompute()

    shape = pocket.Shape
    # Verify the actual release geometry and continuous apertures against
    # the original local axes, not just the BRep validity flag.
    probes = 0
    for socket in sockets:
        for z in (-.1, -land+.05, -land-.1, -depth+.05):
            for x, y in [(0, 0), (opening/2-.05, 0), (-opening/2+.05, 0)]:
                assert not shape.isInside(socket.Placement.multVec(App.Vector(x, y, z)), 1e-6, False)
                probes += 1
        for sign in (-1, 1):
            assert shape.isInside(socket.Placement.multVec(App.Vector(0, sign*(opening/2+.15), -land+.1)), 1e-6, False)
            assert not shape.isInside(socket.Placement.multVec(App.Vector(0, sign*(opening/2+.15), -land-.3)), 1e-6, False)
            probes += 2
    assert len(shape.Shells) == 1
    mount_report = []
    for centre, entry in zip(mount_centres, wrist_entries):
        world = placement.multVec(centre)
        void = Part.makeCylinder(hole_diameter/2-.001, depth, world, -normal)
        ring = Part.makeCylinder(edge_margin, depth, world, -normal).cut(
            Part.makeCylinder(hole_diameter/2+.001, depth, world, -normal))
        assert void.common(shape).Volume < 1e-6
        assert ring.cut(shape).Volume < 1e-6
        mount_report.append({'centre_in_thumb_plane_mm': list(centre), 'centre_world': list(world),
                             'wrist_entry_y_mm': entry,
                             'wrist_outline_clearance_mm': Part.Vertex(centre).distToShape(wrist_footprint.OuterWire)[0]})
    return {'sockets': socket_report, 'socket_count': len(sockets), 'opening_mm': [opening, opening],
            'plate_thickness_mm': depth, 'latch_land_mm': land, 'underside_bevel_deg': 45,
            'minimum_side_rim_mm': rim, 'end_extension_mm': extension,
            'minimum_end_rim_after_bevel_mm': rim+extension-(depth-land),
            'bridge_sag_compensation_mm': 0, 'print_orientation': 'flat underside on bed',
            'coplanarity_error_mm': plane_error, 'normal_difference': normal_error,
            'outline_in_thumb_plane_mm': [list(p) for p in outline],
            'mounting': {'holes': mount_report, 'hole_diameter_mm': hole_diameter,
                         'edge_margin_mm': edge_margin, 'under_wrist_mm': under_wrist,
                         'front_y_mm': front, 'axis_world': list(normal),
                         'same_plane_as_thumb_sockets': True},
            'solid_count': len(shape.Solids), 'shell_count': len(shape.Shells),
            'valid': shape.isValid(), 'volume_mm3': shape.Volume, 'clearance_probe_count': probes,
            'intersection_with_main_body_mm3': shape.common(doc.Body.Shape).Volume,
            'sliced': False}
