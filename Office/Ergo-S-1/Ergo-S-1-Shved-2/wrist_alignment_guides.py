"""Conical wrist locators. Rebuild in headless FreeCAD, apply in the GUI.

Recipe dimensions are millimetres. Immutable pre-guide solids are retained in
Archive/Before-Wrist-Alignment-Guides; rebuilding never consumes its own output.
No insert pockets are cut here: the four M4 mounting regions stay reserved.
"""
from pathlib import Path
import json

import FreeCAD as App
import Part


SOURCES = {'Body': 'BaseWristBottomClearance',
           'ThumbBody': 'ThumbRemainingSeamsChamfer', 'WristBody': 'WristSolid'}
FEATURES = {'Body': 'BaseWristLocators', 'ThumbBody': 'ThumbWristLocators',
            'WristBody': 'WristAlignmentRecesses'}


def capsule_wire(c, n, d, radius, half):
    if not half:
        return Part.Wire([Part.makeCircle(radius, c, n)])
    t = n.cross(d)
    a, b = c-d*half+t*radius, c+d*half+t*radius
    cc, dd = c+d*half-t*radius, c-d*half-t*radius
    return Part.Wire([Part.makeLine(a, b),
                      Part.Arc(b, c+d*(half+radius), cc).toShape(),
                      Part.makeLine(cc, dd),
                      Part.Arc(dd, c-d*(half+radius), a).toShape()])


def taper(c, n, d, r1, r2, height, half=0):
    if not half:
        return Part.makeCone(r1, r2, height, c, n)
    return Part.makeLoft([capsule_wire(c, n, d, r1, half),
                          capsule_wire(c+n*height, n, d, r2, half)], True, True)


def signature(shape):
    return {'faces': len(shape.Faces), 'area': shape.Area, 'volume': shape.Volume}


def rebuild_cache(root):
    import MeshPart
    root = Path(root)
    recipe = json.loads((root/'wrist-alignment-guides.json').read_text())
    p = recipe['parameters']
    source = {name: Part.read(str(root/recipe['baseline']/(name+'.brep')))
              for name in SOURCES}
    additions = {name: [] for name in SOURCES}
    tools = {name: [] for name in SOURCES}
    records = []
    gap, embed = p['assembly_gap'], p['embed']
    r, height = p['cone_radius'], p['cone_height']
    assert 0 < height < r and p['stop_radius'] > r+p['radial_clearance']
    assert 0 < p['tip_clearance'] < r-height
    for locator in recipe['locators']:
        c, n = App.Vector(*locator['center']), App.Vector(*locator['normal'])
        mate = next(q for q in recipe['locators']
                    if q['panel'] == locator['panel'] and q['slot'] != locator['slot'])
        d = App.Vector(*mate['center'])-c
        d -= n*d.dot(n)
        d.normalize()
        half = p['slot_half_length'] if locator['slot'] else 0
        reversed_pair = locator.get('male_part', locator['panel']) == 'WristBody'
        male_part = 'WristBody' if reversed_pair else locator['panel']
        female_part = locator['panel'] if reversed_pair else 'WristBody'
        # Reverse the complete contact arrangement, not just the pin. The
        # reversed stop grows from the wrist underside down to the panel top.
        axis = -n if reversed_pair else n
        stop_root = c+n*gap if reversed_pair else c
        contact = c if reversed_pair else c+n*gap
        # Both root and locating cone have 45 degree slopes. Only the small
        # annular stop at the existing wrist contact plane is flat.
        stop = taper(stop_root-axis*embed, axis, d, p['stop_radius']+gap+embed,
                     p['stop_radius'], gap+embed, half)
        cone = Part.makeCone(r, r-height, height, contact, axis)
        male = stop.fuse(cone).removeSplitter()
        mouth = r+p['radial_clearance']
        depth = height+p['tip_clearance']
        cavity = taper(contact, axis, d, mouth, mouth-depth, depth, half)
        tool = taper(contact-axis*embed, axis, d, mouth+embed,
                     mouth-depth, depth+embed, half)
        male.check(True)
        cavity.check(True)
        assert abs(cavity.cut(source[female_part]).Volume) < 1e-6
        # Exclude only the contact underside: the distance to every other
        # original face measures the remaining roof or side wall.
        outer = []
        for face in source[female_part].Faces:
            contact_face = (isinstance(face.Surface, Part.Plane)
                       and abs(abs(face.normalAt(0, 0).dot(n))-1) < 1e-8
                       and abs(n.dot(face.Vertexes[0].Point-contact)) < .001)
            if not contact_face:
                outer.append(face)
        wall = Part.makeCompound(outer).distToShape(cavity)[0]
        assert wall > 1.2, (locator['name'], wall)
        additions[male_part].append(male)
        tools[female_part].append(tool)
        records.append(dict(locator, slot_direction=list(d), minimum_wall_mm=wall,
                            male_part=male_part, female_part=female_part,
                            pocket_depth_mm=depth))
    result = {}
    for name in SOURCES:
        shape = source[name]
        bosses, cutters = additions[name], tools[name]
        if bosses:
            shape = shape.fuse(bosses[0].multiFuse(bosses[1:])).removeSplitter()
        if cutters:
            shape = shape.cut(cutters[0].multiFuse(cutters[1:])).removeSplitter()
        result[name] = shape
    report = {'parameters': p, 'locators': records,
              'sources': {name: signature(s) for name, s in source.items()},
              'results': {}, 'intersections_mm3': {}}
    for name, shape in result.items():
        shape.check(True)
        assert shape.isValid() and shape.isClosed() and len(shape.Solids) == 1
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.08,
                                      AngularDeflection=.25, Relative=False)
        assert mesh.isSolid() and not mesh.hasSelfIntersections()
        if name != 'WristBody' and not tools[name]:
            assert abs(source[name].cut(shape).Volume) < 1e-5
        if name != 'WristBody' and not additions[name]:
            # A panel with reversed guides gains no material, preserving its
            # original flat printing surface.
            assert abs(shape.cut(source[name]).Volume) < 1e-5
        report['results'][name] = dict(signature(shape), bop_checked=True, closed=True,
                                       mesh_closed=True, mesh_self_intersections=False)
    for a, b in [('Body', 'ThumbBody'), ('Body', 'WristBody'), ('ThumbBody', 'WristBody')]:
        volume = abs(result[a].common(result[b]).Volume)
        assert volume < 1e-5, (a, b, volume)
        report['intersections_mm3'][a+' / '+b] = volume
    if tools['ThumbBody'] and not additions['ThumbBody']:
        thumb_locator = next(q for q in recipe['locators'] if q['panel'] == 'ThumbBody')
        n = App.Vector(*thumb_locator['normal'])
        plane = n.dot(App.Vector(*thumb_locator['center']))
        aligned = result['ThumbBody'].copy()
        aligned.transformShape(App.Rotation(n, App.Vector(0, 0, 1)).toMatrix())
        excess = aligned.BoundBox.ZMax-plane
        assert excess < 1e-5
        report['thumb_print_plane'] = {
            'normal': list(n), 'offset_mm': plane,
            'maximum_protrusion_mm': max(0., excess),
            'no_added_material_outside_original_body': True}
    removed = source['WristBody'].cut(result['WristBody'])
    added = result['WristBody'].cut(source['WristBody'])
    report['reserved_insert_regions'] = {}
    for bolt in recipe.get('reserved_mounts', []):
        envelope = Part.makeCylinder(bolt['reserve_radius'], bolt['reserve_depth'],
                                      App.Vector(*bolt['center']), App.Vector(*bolt['normal']))
        volume = abs(removed.common(envelope).Volume)+abs(added.common(envelope).Volume)
        assert volume < 1e-5
        report['reserved_insert_regions'][bolt['name']] = {
            'reserve_radius_mm': bolt['reserve_radius'],
            'reserve_depth_mm': bolt['reserve_depth'], 'removed_mm3': volume,
            'distance_to_recess_mm': removed.distToShape(envelope)[0]}
    refs = root/'Reference/Wrist-Alignment-Guides'
    refs.mkdir(parents=True, exist_ok=True)
    for name, shape in result.items():
        shape.exportBrep(str(refs/(name+'.brep')))
    (root/'wrist-alignment-guides-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-alignment-guides-report.json').read_text())
    # Refuse stale caches rather than silently erasing later panel edits.
    for name, source_name in SOURCES.items():
        actual = signature(doc.getObject(source_name).Shape)
        expected = report['sources'][name]
        if (actual['faces'] != expected['faces']
                or abs(actual['area']-expected['area']) > .002
                or abs(actual['volume']-expected['volume']) > .02):
            raise RuntimeError('Guide cache source changed: '+source_name)
    for name, source_name in SOURCES.items():
        body, source = doc.getObject(name), doc.getObject(source_name)
        shape = Part.read(str(root/'Reference/Wrist-Alignment-Guides'/(name+'.brep')))
        obj = doc.getObject(FEATURES[name])
        if obj is None:
            obj = body.newObject('PartDesign::Feature', FEATURES[name])
        if App.GuiUp:
            style = source.ViewObject
            old_materials = list(style.ShapeAppearance)
            centers = [f.CenterOfMass for f in source.Shape.Faces]
            materials = []
            for f in shape.Faces:
                center = f.CenterOfMass
                i = min(range(len(centers)), key=lambda j: (centers[j]-center).Length)
                materials.append(old_materials[i] if len(old_materials) > 1 else old_materials[0])
        obj.Shape = shape
        pins_here = any(p['male_part'] == name for p in report['locators'])
        pockets_here = any(p['female_part'] == name for p in report['locators'])
        kind = ('направляющие и ответные выборки' if pins_here and pockets_here
                else 'конические направляющие' if pins_here else 'ответные конические выборки')
        obj.Label = ('Кисть' if name == 'WristBody' else 'Base' if name == 'Body' else 'Thumb')+' — '+kind
        props = [('Source', 'App::PropertyLink', source),
                 ('Recipe', 'App::PropertyString', 'wrist-alignment-guides.json'),
                 ('GuideHeight', 'App::PropertyLength', report['parameters']['cone_height']),
                 ('RadialClearance', 'App::PropertyLength', report['parameters']['radial_clearance']),
                 ('TipClearance', 'App::PropertyLength', report['parameters']['tip_clearance']),
                 ('ReversedPanels', 'App::PropertyStringList',
                  sorted({p['panel'] for p in report['locators'] if p['male_part'] == 'WristBody'})),
                 ('TaperAngle', 'App::PropertyAngle', 45),
                 ('BOPChecked', 'App::PropertyBool', True)]
        for prop, kind, value in props:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Alignment guides')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
        obj.recompute()
        body.Tip = obj
        body.recompute()
        if App.GuiUp:
            for view in [obj.ViewObject, body.ViewObject]:
                view.ShapeAppearance = materials
                view.LineColor = style.LineColor
                view.LineWidth = style.LineWidth
                view.Transparency = style.Transparency
                view.Deviation = style.Deviation
            source.Visibility = False
            obj.Visibility = True
            body.Visibility = True
    if doc.getObject('WristHeatSetSeats') is not None:
        from wrist_insert_seats import apply_cached as apply_seats
        apply_seats(doc, root)
    if doc.getObject('ThumbM3HeatSetSeat') is not None:
        from thumb_m3_insert import apply_cached as apply_thumb_insert
        apply_thumb_insert(doc, root)
    return report
