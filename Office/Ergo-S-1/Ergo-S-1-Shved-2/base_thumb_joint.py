"""Clamped M4 joint: finger-base tongue below a heat-set boss on the thumb."""
import math
import FreeCAD as App
import Part
import Sketcher


def parameters(doc):
    obj = doc.getObject('BaseThumbJointParameters')
    if obj is None:
        obj = doc.addObject('App::FeaturePython', 'BaseThumbJointParameters')
        obj.Label = 'Base–thumb joint parameters'
    for prop, value in [('CentreX', 5.6), ('CentreY', 16.2), ('BossDiameter', 13.),
                        ('BossRootDiameter', 14.5), ('BossDepth', 7.),
                        ('SeatDepth', 5.7), ('SeatSmallDiameter', 5.74),
                        ('SeatMouthDiameter', 5.94), ('BaseThickness', 3.),
                        ('BoltDiameter', 4.5), ('BoltLength', 8.), ('RootOverlap', .4)]:
        if prop not in obj.PropertiesList:
            obj.addProperty('App::PropertyLength', prop, 'Dimensions')
            setattr(obj, prop, value)
    if 'InsertPart' not in obj.PropertiesList:
        obj.addProperty('App::PropertyString', 'InsertPart', 'Hardware')
        obj.InsertPart = 'McMaster 94180A351 / M4 x 0.7, installed length 4.7 mm'
        obj.addProperty('App::PropertyAngle', 'SeatIncludedAngle', 'Hardware')
        obj.SeatIncludedAngle = 8
        obj.addProperty('App::PropertyFloat', 'RootRibSlope', 'Dimensions')
        obj.RootRibSlope = .25
    return obj


def sketch(doc, body, name, label, placement, geometry):
    obj = doc.getObject(name)
    if obj is None:
        obj = body.newObject('Sketcher::SketchObject', name)
    obj.Label = label
    while obj.GeometryCount:
        obj.delGeometry(obj.GeometryCount-1)
    obj.Placement = placement
    for geom in geometry:
        index = obj.addGeometry(geom, False)
        obj.addConstraint(Sketcher.Constraint('Block', index))
    return obj


def build_joint(doc):
    par = parameters(doc)
    pose = App.Placement(doc.Socket_T01.Placement)
    inverse = pose.inverse()
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    cx, cy = par.CentreX.Value, par.CentreY.Value
    radius = par.BossDiameter.Value/2
    root_radius = par.BossRootDiameter.Value/2
    contact_z = -par.BossDepth.Value
    thickness = par.BaseThickness.Value
    bottom_z = contact_z-thickness
    plate_depth = doc.MainParameters.PlateDepth.Value
    assert 2*radius >= 12.7 and par.SeatDepth.Value >= 4.7+.77
    assert par.BossDepth.Value-par.SeatDepth.Value >= 1.
    bolt_penetration = par.BoltLength.Value-thickness
    assert 4. <= bolt_penetration <= par.SeatDepth.Value-.3

    def at_z(z):
        result = App.Placement(pose)
        result.Base = pose.multVec(App.Vector(0, 0, z))
        return result

    def circle(r):
        return Part.Circle(App.Vector(cx, cy, 0), App.Vector(0, 0, 1), r)

    # Follow the real perimeter in the C5-R5 / C6-R4 valley. Move the root
    # 0.4 mm into the stock, while staying outside the switch reliefs.
    hx = doc.MainParameters.TileWidth.Value/2
    overlap = par.RootOverlap.Value
    x_right = hx+doc.MainParameters.BridgeSag.Value-overlap
    c5, c54, c6 = doc.Socket_C5_R5, doc.Socket_C5_R4, doc.Socket_C6_R4
    anchors = [inverse.multVec(c5.Placement.multVec(App.Vector(x_right, 2, 0))),
               inverse.multVec(c5.Placement.multVec(App.Vector(x_right, hx, 0))),
               inverse.multVec(c54.Placement.multVec(App.Vector(x_right, -hx, 0))),
               inverse.multVec(c6.Placement.multVec(App.Vector(-hx+overlap, -hx-doc.MainParameters.EndExtension.Value+overlap, 0))),
               inverse.multVec(c6.Placement.multVec(App.Vector(-3, -hx-doc.MainParameters.EndExtension.Value+overlap, 0)))]
    roots = [App.Vector(p.x, p.y, contact_z) for p in anchors]
    centre = App.Vector(cx, cy, contact_z)

    def tangent_from(point, upper):
        dx, dy = point.x-cx, point.y-cy
        distance = math.hypot(dx, dy)
        angle = math.atan2(dy, dx)
        delta = math.acos(radius/distance)
        candidates = [App.Vector(cx+radius*math.cos(angle+s*delta), cy+radius*math.sin(angle+s*delta), contact_z) for s in (-1, 1)]
        return (max if upper else min)(candidates, key=lambda p: p.y)

    low = tangent_from(roots[0], False)
    high = tangent_from(roots[-1], True)
    edges = [Part.makeLine(a, b) for a, b in zip(roots, roots[1:])]
    edges += [Part.makeLine(roots[-1], high),
              Part.Arc(high, App.Vector(cx+radius, cy, contact_z), low).toShape(),
              Part.makeLine(low, roots[0])]
    tongue_face = Part.Face(Part.Wire(edges))
    raw_stock = tongue_face.extrude(App.Vector(0, 0, -9))
    # Keep a flat 3 mm bolt seat under the boss, with a deeper sloping
    # reinforcement only at the root where the keywell valley drops away.
    xmin = min(p.x for p in roots)-1
    xmax = cx+radius+1
    split = cx-radius
    ymin, ymax = min(p.y for p in roots+[low])-2, max(p.y for p in roots+[high])+2
    slope = par.RootRibSlope
    profile = [App.Vector(xmin, ymin, contact_z), App.Vector(xmax, ymin, contact_z),
               App.Vector(xmax, ymin, bottom_z), App.Vector(split, ymin, bottom_z),
               App.Vector(xmin, ymin, bottom_z+slope*(xmin-split))]
    limit = Part.Face(Part.makePolygon(profile+[profile[0]])).extrude(App.Vector(0, ymax-ymin, 0))
    tongue_local = raw_stock.common(limit).removeSplitter()
    assert tongue_local.isValid() and len(tongue_local.Solids) == 1
    tongue = tongue_local.copy()
    tongue.Placement = pose.multiply(tongue.Placement)
    tongue = tongue.cut(doc.AllSwitchCutouts.Shape).removeSplitter()
    # Keep the new root reinforcement outside the lower housings too.
    # Trim only the addition; the existing switch seats stay unchanged.
    for socket in (c5, c6):
        envelope = Part.makeBox(15.6,15.6,8.6,App.Vector(-7.8,-7.8,-11.6))
        envelope.Placement = socket.Placement.multiply(envelope.Placement)
        tongue = tongue.cut(envelope).removeSplitter()
    base_source = doc.WristBoltPocket
    thumb_source = doc.ThumbMountPocket

    main = doc.getObject('BaseThumbTab')
    if main is None:
        main = doc.Body.newObject('PartDesign::Feature', 'BaseThumbTab')
        main.addProperty('App::PropertyLink', 'JointParameters', 'Construction')
        main.addProperty('App::PropertyLinkList', 'RootSockets', 'Construction')
    main.Label = 'Base — reinforced tongue beneath thumb'
    main.BaseFeature = base_source
    main.JointParameters = par
    main.RootSockets = [c5, c54, c6]
    main.Shape = base_source.Shape.fuse(tongue).removeSplitter()
    doc.recompute()
    assert main.Shape.isValid() and len(main.Shape.Solids) == 1, 'Tongue must join the base.'
    hole_profile = sketch(doc, doc.Body, 'BaseThumbBoltProfile', 'Base–thumb — coaxial M4 bolt',
                          at_z(contact_z), [circle(par.BoltDiameter.Value/2)])
    bolt = doc.getObject('BaseThumbBoltHole')
    if bolt is None:
        bolt = doc.Body.newObject('PartDesign::Pocket', 'BaseThumbBoltHole')
    bolt.Label = 'Base–thumb — M4 clearance hole'
    bolt.BaseFeature = main
    bolt.Profile = hole_profile
    bolt.Length = thickness
    bolt.Reversed = False
    bolt.Refine = True

    # The insert is installed from the mating face before assembly. A
    # short flare joins its 13 mm boss to the existing planar thumb web.
    boss_sections = []
    for suffix, z, r in [('Contact', contact_z, radius), ('Shoulder', -plate_depth-1, radius),
                         ('Root', -plate_depth+.05, root_radius)]:
        boss_sections.append(sketch(doc, doc.ThumbBody, 'ThumbJointBoss_'+suffix,
                                    'Thumb insert boss — '+suffix, at_z(z), [circle(r)]))
    boss = doc.getObject('ThumbJointBoss')
    if boss is None:
        boss = doc.ThumbBody.newObject('PartDesign::AdditiveLoft', 'ThumbJointBoss')
    boss.Label = 'Thumb — M4 insert boss, 13 mm'
    boss.BaseFeature = thumb_source
    boss.Profile = boss_sections[0]
    boss.Sections = boss_sections[1:]
    boss.Ruled = True
    boss.Refine = True
    doc.recompute()
    assert boss.Shape.isValid() and len(boss.Shape.Solids) == 1
    small, mouth = par.SeatSmallDiameter.Value/2, par.SeatMouthDiameter.Value/2
    taper_length = (mouth-small)/math.tan(math.radians(par.SeatIncludedAngle.Value/2))
    seat_sections = []
    for suffix, z, r in [('Entry', contact_z-.05, mouth+.05*math.tan(math.radians(par.SeatIncludedAngle.Value/2))),
                         ('TaperEnd', contact_z+taper_length, small),
                         ('BlindEnd', contact_z+par.SeatDepth.Value, small)]:
        seat_sections.append(sketch(doc, doc.ThumbBody, 'ThumbInsertSeat_'+suffix,
                                    '94180A351 seat — '+suffix, at_z(z), [circle(r)]))
    seat = doc.getObject('ThumbJointInsertSeat')
    if seat is None:
        seat = doc.ThumbBody.newObject('PartDesign::SubtractiveLoft', 'ThumbJointInsertSeat')
    seat.Label = 'Thumb — blind heat-set seat for 94180A351'
    seat.BaseFeature = boss
    seat.Profile = seat_sections[0]
    seat.Sections = seat_sections[1:]
    seat.Ruled = True
    seat.Refine = True
    doc.Body.Tip = bolt
    doc.ThumbBody.Tip = seat
    doc.recompute()
    assert bolt.Shape.isValid() and len(bolt.Shape.Solids) == 1
    assert seat.Shape.isValid() and len(seat.Shape.Solids) == 1
    assert len(bolt.Shape.Shells) == len(seat.Shape.Shells) == 1
    assert bolt.Shape.common(seat.Shape).Volume < 1e-5
    # Verify a full annular, coincident clamping face, not just touching
    # points or a bolt spanning an unintentional assembly gap.
    contact_height = normal.dot(pose.multVec(centre))

    def contact_faces(shape):
        return [f for f in shape.Faces if isinstance(f.Surface, Part.Plane)
                and all(abs(normal.dot(v.Point)-contact_height) < 1e-6 for v in f.Vertexes)]

    contact_area = sum(a.common(b).Area for a in contact_faces(bolt.Shape) for b in contact_faces(seat.Shape))
    expected_contact = math.pi*(radius**2-mouth**2)
    assert abs(contact_area-expected_contact) < 1e-3, (contact_area, expected_contact)
    head = Part.makeCylinder(4.5, 15, pose.multVec(App.Vector(cx, cy, bottom_z)), -normal)
    assert head.common(bolt.Shape).Volume < 1e-5, 'Bolt head/tool access obstructed.'
    added_main = bolt.Shape.cut(base_source.Shape)
    added_thumb = seat.Shape.cut(thumb_source.Shape)
    clearance = []
    # Illustrative 15.6 mm envelopes above switch seating faces. Do not
    # turn this into a claim of compatibility with every switch/keycap.
    for socket in [doc.getObject('Socket_C5_R5'), doc.getObject('Socket_C6_R4')]+[doc.getObject('Socket_T%02d'%i) for i in range(1,7)]:
        envelope = Part.makeBox(15.6,15.6,11.6,App.Vector(-7.8,-7.8,0))
        envelope.Placement = socket.Placement.multiply(envelope.Placement)
        intersection = added_main.common(envelope).Volume+added_thumb.common(envelope).Volume
        lower = Part.makeBox(15.6,15.6,8.6,App.Vector(-7.8,-7.8,-11.6))
        lower.Placement = socket.Placement.multiply(lower.Placement)
        lower_intersection = added_main.common(lower).Volume+added_thumb.common(lower).Volume
        clearance.append({'socket': socket.Name, 'added_material_in_upper_envelope_mm3': intersection,
                          'added_material_in_lower_envelope_mm3': lower_intersection})
        assert intersection < 1e-5, (socket.Name, intersection)
        assert lower_intersection < 1e-5, (socket.Name, lower_intersection)
    for ob in [base_source, thumb_source, main, hole_profile, boss]+boss_sections+seat_sections:
        ob.Visibility = False
    bolt.Visibility = seat.Visibility = True
    doc.Body.Visibility = doc.ThumbBody.Visibility = True
    seat.ViewObject.ShapeColor = (.73,.85,.79)
    seat.ViewObject.DisplayMode = 'Flat Lines'
    colours = []
    wn = doc.WristMountLayout.PlaneNormal
    wh = doc.WristMountLayout.PlaneOffset.Value
    for f in bolt.Shape.Faces:
        cap = abs(wn.dot(f.CenterOfMass)-wh) < 1e-6 and f.normalAt(0,0).dot(wn) > 1-1e-8
        colours.append((.95,.85,.4) if cap else (.72,.79,.87))
    bolt.ViewObject.DiffuseColor = colours
    bolt.ViewObject.DisplayMode = 'Flat Lines'
    return {'insert': par.InsertPart, 'centre_in_thumb_plane_mm': [cx,cy],
            'axis_world': list(normal), 'contact_point_world': list(pose.multVec(centre)),
            'contact_z_in_thumb_plane_mm': contact_z, 'contact_area_mm2': contact_area,
            'boss_diameter_mm': 2*radius, 'boss_root_diameter_mm': 2*root_radius,
            'total_boss_depth_from_thumb_top_mm': par.BossDepth.Value,
            'insert_seat_depth_mm': par.SeatDepth.Value, 'insert_seat_small_diameter_mm': 2*small,
            'insert_seat_mouth_diameter_mm': 2*mouth, 'seat_taper_included_deg': par.SeatIncludedAngle.Value,
            'seat_taper_depth_mm': taper_length, 'roof_mm': par.BossDepth.Value-par.SeatDepth.Value,
            'base_bolt_diameter_mm': par.BoltDiameter.Value, 'base_bolt_seat_thickness_mm': thickness,
            'bolt': 'M4 x 8, head with a flat bearing surface; insert installed from the mating side',
            'bolt_penetration_past_contact_mm': bolt_penetration,
            'bolt_tip_to_blind_end_mm': par.SeatDepth.Value-bolt_penetration,
            'solid_counts': [len(bolt.Shape.Solids),len(seat.Shape.Solids)],
            'volumes_mm3': [bolt.Shape.Volume,seat.Shape.Volume],
            'assembly_intersection_mm3': bolt.Shape.common(seat.Shape).Volume,
            'switch_clearance_checks': clearance, 'sliced': False}


def export_prints(doc, root):
    import MeshPart
    results = {}
    transforms = [('MainBase-print-left.stl',doc.Body,App.Placement(App.Vector(),App.Rotation(App.Vector(0,1,0),-90))),
                  ('ThumbPlate-print-flat.stl',doc.ThumbBody,
                   App.Placement(App.Vector(),App.Rotation(App.Vector(1,0,0),180)).multiply(doc.Socket_T01.Placement.inverse()))]
    for filename, body, transform in transforms:
        printed = body.Shape.copy()
        printed.Placement = transform.multiply(printed.Placement)
        bounds = printed.optimalBoundingBox()
        printed.translate(App.Vector(-bounds.XMin,-bounds.YMin,-bounds.ZMin))
        mesh = MeshPart.meshFromShape(Shape=printed,LinearDeflection=.07,AngularDeflection=math.radians(12),Relative=False)
        assert mesh.isSolid() and not mesh.hasNonManifolds()
        mesh.write(str(root/filename))
        results[filename] = {'closed_mesh': True, 'print_bounds_mm': [bounds.XLength,bounds.YLength,bounds.ZLength]}
    return results
