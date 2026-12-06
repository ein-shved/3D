"""Clamped M4 joint in a continuous extension of the finger-base corner."""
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
                        ('BoltDiameter', 4.5), ('BoltLength', 8.)]:
        if prop not in obj.PropertiesList:
            obj.addProperty('App::PropertyLength', prop, 'Dimensions')
            setattr(obj, prop, value)
    if 'InsertPart' not in obj.PropertiesList:
        obj.addProperty('App::PropertyString', 'InsertPart', 'Hardware')
        obj.InsertPart = 'McMaster 94180A351 / M4 x 0.7, installed length 4.7 mm'
        obj.addProperty('App::PropertyAngle', 'SeatIncludedAngle', 'Hardware')
        obj.SeatIncludedAngle = 8
    if 'RootRibSlope' in obj.PropertiesList:
        obj.removeProperty('RootRibSlope')
    if 'RootOverlap' in obj.PropertiesList:
        obj.removeProperty('RootOverlap')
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


def triangulate_xy(indices, points):
    """Ear-clip a planar footprint; retain its actual 3D vertex heights."""
    ids = list(indices)
    area = sum(points[a].x*points[b].y-points[b].x*points[a].y
               for a,b in zip(ids,ids[1:]+ids[:1]))
    if area < 0:
        ids.reverse()

    def cross(a,b,c):
        return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x)

    triangles = []
    while len(ids) > 3:
        found = False
        for i,b in enumerate(ids):
            a,c = ids[i-1],ids[(i+1)%len(ids)]
            if cross(points[a],points[b],points[c]) < 1e-8:
                continue
            inside = False
            for other in ids:
                if other in (a,b,c):
                    continue
                p = points[other]
                if min(cross(points[a],points[b],p), cross(points[b],points[c],p),
                       cross(points[c],points[a],p)) >= -1e-8:
                    inside = True
                    break
            if inside:
                continue
            triangles.append([a,b,c])
            ids.pop(i)
            found = True
            break
        assert found, 'Corner continuation footprint cannot be triangulated.'
    triangles.append(ids)
    return triangles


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

    # Choose the existing outer corners of the C5/C6 stock. The planar
    # envelope between them fills the valley, instead of preserving its
    # zigzag as small intersecting triangles.
    hx = doc.MainParameters.TileWidth.Value/2
    overlap = 0.
    x_right = hx+doc.MainParameters.BridgeSag.Value-overlap
    c5, c54, c6 = doc.Socket_C5_R5, doc.Socket_C5_R4, doc.Socket_C6_R4
    root_specs = [(c5,x_right,-hx-doc.MainParameters.EndExtension.Value), (c5,x_right,hx), (c54,x_right,-hx),
                  (c6,-hx+overlap,-hx-doc.MainParameters.EndExtension.Value+overlap),
                  (c6,hx+doc.MainParameters.BridgeSag.Value,-hx-doc.MainParameters.EndExtension.Value+overlap)]
    tops = [inverse.multVec(s.Placement.multVec(App.Vector(x,y,0))) for s,x,y in root_specs]
    bottoms = [inverse.multVec(s.Placement.multVec(App.Vector(x,y,-plate_depth))) for s,x,y in root_specs]
    centre = App.Vector(cx, cy, contact_z)
    rectangle = [(cx-radius,cy-radius-.7), (cx-radius,cy+radius+2.),
                 (cx+radius,cy+radius+2.), (cx+radius,cy-radius-.7)]
    tops += [App.Vector(x,y,contact_z) for x,y in rectangle]
    bottoms += [App.Vector(x,y,bottom_z) for x,y in rectangle]
    from scipy.spatial import ConvexHull
    def convex_solid(points):
        hull = ConvexHull([[p.x,p.y,p.z] for p in points])
        faces = []
        for indices,equation in zip(hull.simplices,hull.equations):
            a,b,c = [points[i] for i in indices]
            outward = App.Vector(*equation[:3])
            if (b-a).cross(c-a).dot(outward) < 0:
                b,c = c,b
            faces.append(Part.Face(Part.makePolygon([a,b,c,a])))
        shell = Part.makeShell(faces)
        shell.sewShape()
        solid = Part.makeSolid(shell).removeSplitter()
        assert solid.isValid() and len(solid.Solids) == 1
        return solid
    transition = convex_solid(tops[:5]+bottoms[:5]+[tops[5],tops[6],bottoms[5],bottoms[6]])
    rear = convex_solid([tops[i] for i in [4,7,6]]+[bottoms[i] for i in [4,7,6]])
    cap = Part.Face(Part.makePolygon([tops[i] for i in [5,6,7,8,5]])).extrude(App.Vector(0,0,-thickness))
    contact_clearance = Part.makeBox(2*radius,2*radius+2.7,30,App.Vector(cx-radius,cy-radius-.7,contact_z))
    tongue_local = transition.fuse(rear).cut(contact_clearance).fuse(cap).removeSplitter()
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
    # Leave space for the thumb housings and for the plate itself. The
    # only intentional clamping contact is the insert boss below it.
    for i in range(1,7):
        socket = doc.getObject('Socket_T%02d'%i)
        envelope = Part.makeBox(15.6,15.6,8.6,App.Vector(-7.8,-7.8,-11.6))
        envelope.Placement = socket.Placement.multiply(envelope.Placement)
        tongue = tongue.cut(envelope).removeSplitter()
    clearance_pose = at_z(-plate_depth-.3)
    plate_face = Part.Face(doc.ThumbOutline.Shape.Wires[0]).copy()
    plate_face.Placement = clearance_pose.multiply(pose.inverse().multiply(plate_face.Placement))
    tongue = tongue.cut(plate_face.extrude(normal*20)).removeSplitter()
    base_source = doc.WristBoltPocket
    thumb_source = doc.ThumbMountPocket

    main = doc.getObject('BaseThumbTab')
    if main is None:
        main = doc.Body.newObject('PartDesign::Feature', 'BaseThumbTab')
    for prop,kind in [('JointParameters','App::PropertyLinkGlobal'),('RootSockets','App::PropertyLinkListGlobal')]:
        if prop in main.PropertiesList and main.getTypeIdOfProperty(prop) != kind:
            main.removeProperty(prop)
        if prop not in main.PropertiesList:
            main.addProperty(kind,prop,'Construction')
    main.Label = 'Base — continuous corner beneath thumb'
    main.BaseFeature = base_source
    main.JointParameters = par
    main.RootSockets = [c5, c54, c6]
    main.Shape = base_source.Shape.fuse(tongue).removeSplitter()
    doc.recompute()
    assert main.Shape.isValid() and len(main.Shape.Solids) == 1, 'Corner continuation must join the base.'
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
    return {'base_geometry': 'planar envelope of existing C5/C6 outer corners; valleys filled and coplanar faces merged',
            'insert': par.InsertPart, 'centre_in_thumb_plane_mm': [cx,cy],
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
