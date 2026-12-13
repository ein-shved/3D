"""Four wrist clamping lands and blind seats for the original M4 heat inserts.

Build in headless FreeCAD; apply in the GUI to preserve face appearances.
Uses the preceding guide cache, never its own output, to avoid accumulation.
"""
from pathlib import Path
import json
import math

import FreeCAD as App
import Part


def signature(shape):
    return {'faces': len(shape.Faces), 'area': shape.Area, 'volume': shape.Volume}


def build_seat(c, n, p, overrun=0):
    small, mouth = p['seat_small_diameter']/2, p['seat_mouth_diameter']/2
    slope = math.tan(math.radians(p['seat_taper_included_angle']/2))
    depth = (mouth-small)/slope
    assert 0 < depth < p['seat_depth']
    flare = Part.makeCone(mouth+overrun*slope, small, depth+overrun,
                          c-n*overrun, n)
    bore = Part.makeCylinder(small, p['seat_depth']-depth+.01,
                             c+n*(depth-.01), n)
    return flare.fuse(bore).removeSplitter()


def rebuild_cache(root):
    import MeshPart

    root = Path(root)
    recipe = json.loads((root/'wrist-insert-seats.json').read_text())
    p = recipe['parameters']
    baseline = root/recipe.get('source_cache', recipe['baseline'])
    source = Part.read(str(baseline/'WristBody.brep'))
    panels = {name: Part.read(str(baseline/(name+'.brep')))
              for name in ['Body', 'ThumbBody']}
    assert p['seat_depth'] >= recipe['insert']['length']+.77
    pads, tools = [], []
    for mount in recipe['mounts']:
        c, n = App.Vector(*mount['center']), App.Vector(*mount['normal'])
        h = p['assembly_gap']+p['embed']
        # Contact lies on the panel top. The whole visible root is tapered
        # at 45 degrees, growing into the existing wrist, without a belt.
        pads.append(Part.makeCone(p['contact_diameter']/2,
                                   p['contact_diameter']/2+h, h, c, n))
        tools.append(build_seat(c, n, p, .05))
    supports = source.fuse(pads[0].multiFuse(pads[1:])).removeSplitter()
    seats = supports.cut(tools[0].multiFuse(tools[1:])).removeSplitter()
    report = {'insert': recipe['insert'], 'parameters': p,
              'source': signature(source), 'mounts': [], 'results': {}}
    for name, shape in [('WristInsertSupports', supports), ('WristHeatSetSeats', seats)]:
        shape.check(True)
        assert shape.isValid() and shape.isClosed() and len(shape.Solids) == 1
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.08,
                                      AngularDeflection=.25, Relative=False)
        assert mesh.isSolid() and not mesh.hasSelfIntersections()
        report['results'][name] = dict(signature(shape), bop_checked=True,
                                       closed=True, mesh_closed=True,
                                       mesh_self_intersections=False)
    for i, mount in enumerate(recipe['mounts']):
        c, n = App.Vector(*mount['center']), App.Vector(*mount['normal'])
        nominal = build_seat(c, n, p)
        assert abs(nominal.cut(supports).Volume) < 1e-6
        assert abs(nominal.common(seats).Volume) < 1e-6
        outside = []
        for face in supports.Faces:
            mouth = (isinstance(face.Surface, Part.Plane)
                     and abs(abs(face.normalAt(0, 0).dot(n))-1) < 1e-8
                     and abs(n.dot(face.Vertexes[0].Point-c)) < .001)
            if not mouth:
                outside.append(face)
        wall = Part.makeCompound(outside).distToShape(nominal)[0]
        assert wall > 1.5, (mount['name'], wall)
        # Sample roof over the full insert OD, not just over the smaller bore.
        u = n.cross(App.Vector(0, 0, 1))
        u.normalize()
        v = n.cross(u)
        roof = []
        for radius in [0, recipe['insert']['body_diameter']/4,
                       recipe['insert']['body_diameter']/2]:
            for j in range(72 if radius else 1):
                angle = 2*math.pi*j/72
                point = c+n*p['seat_depth']+(u*math.cos(angle)+v*math.sin(angle))*radius
                assert supports.isInside(point, 1e-6, True)
                hits = sorted(n.dot(q.Point-point) for q in
                              source.section(Part.makeLine(point, point+n*30)).Vertexes
                              if n.dot(q.Point-point) > 1e-6)
                assert hits, mount['name']
                roof.append(hits[0])
        assert min(roof) > 1.5
        ring = Part.Face(Part.Wire([Part.makeCircle(p['contact_diameter']/2, c, n)]))
        ring = ring.cut(Part.Face(Part.Wire([Part.makeCircle(p['seat_mouth_diameter']/2, c, n)])))
        contact = ring.common(panels[mount['panel']]).Area
        assert abs(contact-ring.Area) < 1e-5, (mount['name'], contact, ring.Area)
        report['mounts'].append(dict(mount, minimum_wall_mm=wall,
                                     minimum_axial_roof_mm=min(roof),
                                     roof_radial_samples=3, roof_angular_samples=72,
                                     contact_area_mm2=contact))
    report['assembly_intersections_mm3'] = {}
    for name, panel in panels.items():
        volume = abs(panel.common(seats).Volume)
        assert volume < 1e-5, (name, volume)
        report['assembly_intersections_mm3'][name] = volume
    # All pre-existing alignment cavities stay geometrically unchanged.
    added = supports.cut(source)
    report['added_support_material_mm3'] = added.Volume
    report['removed_seat_material_mm3'] = supports.Volume-seats.Volume
    report['sliced'] = False
    refs = root/'Reference/Wrist-Insert-Seats'
    refs.mkdir(parents=True, exist_ok=True)
    for name, shape in [('WristInsertSupports', supports), ('WristHeatSetSeats', seats)]:
        shape.exportBrep(str(refs/(name+'.brep')))
    (root/'wrist-insert-seats-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-insert-seats-report.json').read_text())
    source = doc.getObject('WristAlignmentRecesses')
    actual, expected = signature(source.Shape), report['source']
    if (actual['faces'] != expected['faces']
            or abs(actual['area']-expected['area']) > .002
            or abs(actual['volume']-expected['volume']) > .02):
        raise RuntimeError('Insert seat cache source changed: WristAlignmentRecesses')
    body = doc.WristBody
    for name, label in [('WristInsertSupports', 'Кисть — конические площадки четырёх креплений'),
                        ('WristHeatSetSeats', 'Кисть — посадочные под M4 94180A351')]:
        obj = doc.getObject(name)
        if obj is None:
            obj = body.newObject('PartDesign::Feature', name)
        shape = Part.read(str(root/'Reference/Wrist-Insert-Seats'/(name+'.brep')))
        if App.GuiUp:
            style = source.ViewObject
            materials = list(style.ShapeAppearance)
            centers = [f.CenterOfMass for f in source.Shape.Faces]
            appearance = []
            for face in shape.Faces:
                c = face.CenterOfMass
                i = min(range(len(centers)), key=lambda j: (centers[j]-c).Length)
                appearance.append(materials[i] if len(materials) > 1 else materials[0])
        obj.Shape, obj.Label = shape, label
        props = [('Source', 'App::PropertyLink', source),
                 ('Recipe', 'App::PropertyString', 'wrist-insert-seats.json'),
                 ('InsertPart', 'App::PropertyString', report['insert']['part']),
                 ('InsertLength', 'App::PropertyLength', report['insert']['length']),
                 ('SeatDepth', 'App::PropertyLength', report['parameters']['seat_depth']),
                 ('SeatSmallDiameter', 'App::PropertyLength', report['parameters']['seat_small_diameter']),
                 ('SeatMouthDiameter', 'App::PropertyLength', report['parameters']['seat_mouth_diameter']),
                 ('SeatIncludedAngle', 'App::PropertyAngle', report['parameters']['seat_taper_included_angle']),
                 ('ContactDiameter', 'App::PropertyLength', report['parameters']['contact_diameter']),
                 ('SupportTaperAngle', 'App::PropertyAngle', 45),
                 ('BOPChecked', 'App::PropertyBool', True)]
        for prop, kind, value in props:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Wrist inserts')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
        obj.recompute()
        body.Tip = obj
        body.recompute()
        if App.GuiUp:
            for view in [obj.ViewObject, body.ViewObject]:
                view.ShapeAppearance = appearance
                view.LineColor = style.LineColor
                view.LineWidth = style.LineWidth
                view.Transparency = style.Transparency
                view.Deviation = style.Deviation
            source.Visibility = False
            obj.Visibility = True
            body.Visibility = True
        source = obj
    if doc.getObject('WristRearSkirt') is not None:
        from wrist_rear_skirt import apply_cached as apply_skirt
        apply_skirt(doc, root)
    return report
