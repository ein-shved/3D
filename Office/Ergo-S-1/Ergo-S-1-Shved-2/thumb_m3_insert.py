"""Local underside boss and M3 heat-set seat for the Base--Thumb joint.

Rebuild with headless FreeCAD, then apply in the GUI to retain appearances.
The upstream guide cache is the source; the result never becomes its own input.
"""
from pathlib import Path
import json
import math

import FreeCAD as App
import Part


def signature(shape):
    return {'faces': len(shape.Faces), 'area': shape.Area, 'volume': shape.Volume}


def rebuild_cache(root):
    import MeshPart

    root = Path(root)
    recipe = json.loads((root/'thumb-m3-insert.json').read_text())
    p = recipe['parameters']
    source = Part.read(str(root/recipe['source_cache']))
    refs = root/'Reference/Thumb-M3-Insert'
    n = App.Vector(*recipe['axis'])
    old_mouth = App.Vector(*recipe['original_outside_plane_point'])
    mouth = old_mouth-n*p['extension']
    outside = next(f for f in source.Faces
                   if isinstance(f.Surface, Part.Plane)
                   and abs(abs(f.normalAt(0, 0).dot(n))-1) < 1e-8
                   and abs(n.dot(f.Vertexes[0].Point-old_mouth)) < 1e-6)
    # Growing the root into the original footprint avoids an exposed cap or
    # fin beyond the panel. Its two trimmed sides continue the panel contour.
    cone = Part.makeCone(p['mouth_boss_radius'], p['mouth_boss_radius']+p['extension'],
                          p['extension'], mouth, n)
    limit = Part.Face(outside.OuterWire).extrude(-n*p['extension'])
    addition = cone.common(limit).removeSplitter()
    keepout = Part.read(str(refs/'SocketKeepout.brep'))
    socket_overlap = addition.common(keepout).Volume
    assert abs(socket_overlap) < 1e-6
    boss = source.fuse(addition).removeSplitter()
    small, large = p['seat_small_diameter']/2, p['seat_mouth_diameter']/2
    slope = math.tan(math.radians(p['seat_included_angle']/2))
    taper = (large-small)/slope
    assert p['seat_depth'] > p['extension']
    assert p['seat_depth'] >= recipe['insert']['length']+.77
    seat = Part.makeCone(large+.05*slope, small, taper+.05, mouth-n*.05, n)
    seat = seat.fuse(Part.makeCylinder(small, p['seat_depth']-taper+.01,
                                      mouth+n*(taper-.01), n)).removeSplitter()
    # This counterbore opens directly into the original M3 clearance bore.
    # Do not recut that bore at an identical radius: coincident cylinder
    # surfaces can create invalid p-curves at its old entry.
    result = boss.cut(seat).removeSplitter()
    report = {'insert': recipe['insert'], 'parameters': p,
              'source': signature(source), 'axis': list(n), 'mouth': list(mouth),
              'taper_depth_mm': taper, 'socket_overlap_mm3': socket_overlap,
              'results': {}, 'assembly_intersections_mm3': {}, 'sliced': False}
    for name, shape in [('ThumbM3InsertBoss', boss), ('ThumbM3HeatSetSeat', result)]:
        shape.check(True)
        assert shape.isValid() and shape.isClosed() and len(shape.Solids) == 1
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.08,
                                      AngularDeflection=.25, Relative=False)
        assert mesh.isSolid() and not mesh.hasSelfIntersections()
        report['results'][name] = dict(signature(shape), bop_checked=True, closed=True,
                                       mesh_closed=True, mesh_self_intersections=False)
    for name, filename in recipe['assembly_checks'].items():
        other = Part.read(str(root/filename))
        volume = abs(result.common(other).Volume)
        assert volume < 1e-5, (name, volume)
        report['assembly_intersections_mm3'][name] = volume
    # Measure remaining stock around the continuing 3.4 mm bolt passage,
    # out to the full 5.56 mm installed insert diameter.
    u = n.cross(App.Vector(0, 0, 1))
    u.normalize()
    v = n.cross(u)
    roof = []
    for radius in [p['bolt_clearance']/2+.01, 2., small,
                   recipe['insert']['body_diameter']/2]:
        for i in range(72):
            angle = 2*math.pi*i/72
            point = mouth+n*p['seat_depth']+radius*(u*math.cos(angle)+v*math.sin(angle))
            assert source.isInside(point, 1e-6, True)
            hits = sorted(n.dot(z.Point-point) for z in
                          source.section(Part.makeLine(point, point+n*10)).Vertexes
                          if n.dot(z.Point-point) > 1e-6)
            assert hits
            roof.append(hits[0])
    report['minimum_axial_neck_around_bolt_mm'] = min(roof)
    assert min(roof) > 1.5
    # Exclude the open entry and the existing bolt void (including its
    # temporary cap at the root before the seat is cut) from exterior walls.
    outer = []
    radius = p['bolt_clearance']/2
    for f in boss.Faces:
        c = f.CenterOfMass
        radial = (c-mouth-n*n.dot(c-mouth)).Length
        entry = (isinstance(f.Surface, Part.Plane)
                 and abs(abs(f.normalAt(0, 0).dot(n))-1) < 1e-8
                 and abs(n.dot(f.Vertexes[0].Point-mouth)) < 1e-6)
        passage = (isinstance(f.Surface, Part.Cylinder)
                   and abs(f.Surface.Radius-radius) < 1e-6
                   and abs(abs(f.Surface.Axis.dot(n))-1) < 1e-8)
        cap = (isinstance(f.Surface, Part.Plane)
               and abs(n.dot(c-mouth)-p['extension']) < 1e-6
               and radial < 1e-6 and f.Area < math.pi*(radius+.001)**2)
        if not entry and not passage and not cap:
            outer.append(f)
    insert_envelope = Part.makeCylinder(recipe['insert']['body_diameter']/2,
                                        recipe['insert']['length'], mouth, n)
    wall = Part.makeCompound(outer).distToShape(insert_envelope)[0]
    assert wall > 2.
    report['minimum_wall_to_installed_insert_mm'] = wall
    pn = App.Vector(*recipe['print_plane']['normal'])
    aligned = result.copy()
    aligned.transformShape(App.Rotation(pn, App.Vector(0, 0, 1)).toMatrix())
    excess = aligned.BoundBox.ZMax-recipe['print_plane']['offset']
    assert excess < 1e-5
    report['maximum_above_print_plane_mm'] = max(0., excess)
    # Verify the passage is continuous, and only the counterbore removes
    # material from the original part. The contact against Base is retained.
    channel = Part.makeCylinder(radius-.01, 15, mouth-n*.01, n)
    assert abs(channel.common(result).Volume) < 1e-6
    assert abs(source.cut(result).cut(seat).Volume) < 1e-6
    head = App.Vector(*recipe['countersunk_head_plane_point'])
    span = n.dot(head-mouth)
    report['head_plane_to_insert_mouth_mm'] = span
    report['ideal_M3x8_thread_overlap_mm'] = min(recipe['insert']['length'],
                                                max(0., recipe['insert']['length']-(span-8.)))
    for name, shape in [('ThumbM3InsertBoss', boss), ('ThumbM3HeatSetSeat', result)]:
        shape.exportBrep(str(refs/(name+'.brep')))
    (root/'thumb-m3-insert-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'thumb-m3-insert-report.json').read_text())
    source = doc.getObject('ThumbWristLocators')
    actual, expected = signature(source.Shape), report['source']
    if (actual['faces'] != expected['faces']
            or abs(actual['area']-expected['area']) > .002
            or abs(actual['volume']-expected['volume']) > .02):
        raise RuntimeError('M3 insert source changed: ThumbWristLocators')
    body = doc.ThumbBody
    for name, label in [('ThumbM3InsertBoss', 'Thumb — местное коническое утолщение под M3'),
                        ('ThumbM3HeatSetSeat', 'Thumb — посадочное под термовставку M3')]:
        obj = doc.getObject(name)
        if obj is None:
            obj = body.newObject('PartDesign::Feature', name)
        shape = Part.read(str(root/'Reference/Thumb-M3-Insert'/(name+'.brep')))
        if App.GuiUp:
            style = source.ViewObject
            materials = list(style.ShapeAppearance)
            centers = [f.CenterOfMass for f in source.Shape.Faces]
            appearance = []
            for f in shape.Faces:
                c = f.CenterOfMass
                i = min(range(len(centers)), key=lambda j: (centers[j]-c).Length)
                appearance.append(materials[i] if len(materials) > 1 else materials[0])
        obj.Shape, obj.Label = shape, label
        props = [('Source', 'App::PropertyLink', source),
                 ('Recipe', 'App::PropertyString', 'thumb-m3-insert.json'),
                 ('InsertPart', 'App::PropertyString', report['insert']['part']),
                 ('Extension', 'App::PropertyLength', report['parameters']['extension']),
                 ('SeatDepth', 'App::PropertyLength', report['parameters']['seat_depth']),
                 ('SeatSmallDiameter', 'App::PropertyLength', report['parameters']['seat_small_diameter']),
                 ('SeatMouthDiameter', 'App::PropertyLength', report['parameters']['seat_mouth_diameter']),
                 ('SupportTaperAngle', 'App::PropertyAngle', 45),
                 ('BOPChecked', 'App::PropertyBool', True)]
        for prop, kind, value in props:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Thumb M3 insert')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
        obj.recompute()
        body.Tip = obj
        body.recompute()
        if App.GuiUp:
            for view in [body.ViewObject, obj.ViewObject]:
                view.ShapeAppearance = appearance
                view.LineColor = style.LineColor
                view.LineWidth = style.LineWidth
                view.Transparency = style.Transparency
                view.Deviation = style.Deviation
            source.Visibility = False
            obj.Visibility = True
            body.Visibility = True
        source = obj
    return report
