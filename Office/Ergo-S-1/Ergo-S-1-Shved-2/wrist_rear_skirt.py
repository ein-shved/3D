"""Rear wrist skirt; build isolated from GUI, apply cached geometry with colors."""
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
    recipe = json.loads((root/'wrist-rear-skirt.json').read_text())
    p = recipe['parameters']
    source = Part.read(str(root/recipe['source_cache']))
    down = App.Vector(*recipe['height_vector'])
    height = down.Length
    up = -down
    up.normalize()
    edges = []
    for anchor in recipe['rim_edges']:
        a, b = App.Vector(*anchor['start']), App.Vector(*anchor['end'])
        def error(e):
            if len(e.Vertexes) != 2:
                return 1e9
            x, y = [v.Point for v in e.Vertexes]
            return min((x-a).Length+(y-b).Length, (y-a).Length+(x-b).Length)
        e = min(source.Edges, key=error)
        assert error(e) < .001
        c = e.Curve.copy()
        c.segment(e.FirstParameter, e.LastParameter)
        if (c.value(c.FirstParameter)-a).Length > (c.value(c.LastParameter)-a).Length:
            c.reverse()
        edges.append(c.toShape())
    lengths = [e.Length for e in edges]
    length = sum(lengths)
    rows = [[], [], [], []]
    parameters = []
    for k, edge in enumerate(edges):
        samples = max(30, math.ceil(edge.Length/p['station_spacing']))
        for j in range(samples+1):
            if k and not j:
                continue
            distance = edge.Length*j/samples
            t = edge.getParameterByLength(distance)
            point = edge.valueAt(t)
            inside = edge.tangentAt(t).cross(up)
            inside.normalize()
            station = sum(lengths[:k])+distance
            blend = max(0., min(1., (station-(length-p['fade_length']))/p['fade_length']))
            # Quintic fade has zero first and second derivatives at both ends.
            fade = 1-(10*blend**3-15*blend**4+6*blend**5)
            h = height*fade
            point += inside*p['recess']
            rows[0].append(point+up*p['root_embed'])
            rows[1].append(point+inside*p['thickness']+up*p['root_embed'])
            rows[2].append(point+inside*p['thickness']-up*h)
            rows[3].append(point-up*h)
            parameters.append(station/length)
    curves = []
    for points in rows:
        c = Part.BSplineCurve()
        c.interpolate(Points=points, Parameters=parameters)
        curves.append(c)
    boundaries = [c.toShape() for c in curves]
    faces = [Part.makeRuledSurface(boundaries[i], boundaries[(i+1)%4]) for i in range(4)]
    for j in [0, -1]:
        points = [row[j] for row in rows]
        faces.append(Part.Face(Part.makePolygon(points+[points[0]])))
    wall = Part.makeSolid(Part.makeShell(faces))
    if wall.Volume < 0:
        wall.reverse()
    wall.check(True)
    # Imported source edges already carry curve-on-surface fit tolerances up
    # to .025 mm. A .01 mm fuzzy union resolves near-coincident trim curves
    # without changing the existing supports; zero removed volume is checked.
    result = source.fuse(wall, p['union_tolerance']).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    removed = abs(source.cut(result).Volume)
    assert removed < 1e-6
    extra = result.cut(source)
    report = {'source': signature(source), 'result': signature(result),
              'parameters': p, 'height_mm': height, 'height_vector': list(down),
              'rim_length_mm': length, 'stations': len(parameters),
              'source_material_removed_mm3': removed,
              'added_material_mm3': extra.Volume,
              'left_end_cap_outside_source_mm2': faces[-1].cut(source).Area,
              'assembly': {}, 'bop_checked': True, 'closed': True, 'sliced': False}
    assert report['left_end_cap_outside_source_mm2'] < 1e-6
    widths = []
    for i in range(501):
        t = i/500
        across = boundaries[0].tangentAt(t).cross(up)
        across.normalize()
        widths.append((curves[1].value(t)-curves[0].value(t)).dot(across))
    assert min(widths) > p['thickness']-.01 and max(widths) < p['thickness']+.01
    report['measured_thickness_range_mm'] = [min(widths), max(widths)]
    for name, filename in recipe['assembly_checks'].items():
        other = Part.read(str(root/filename))
        overlap = abs(result.common(other).Volume)
        assert overlap < 1e-5
        report['assembly'][name] = {'overlap_mm3': overlap,
                                    'minimum_gap_to_added_material_mm': extra.distToShape(other)[0]}
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.08,
                                  AngularDeflection=.25, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    report.update(mesh_closed=True, mesh_self_intersections=False)
    refs = root/'Reference/Wrist-Rear-Skirt'
    refs.mkdir(parents=True, exist_ok=True)
    result.exportBrep(str(refs/'WristRearSkirt.brep'))
    wall.exportBrep(str(refs/'SkirtAddition.brep'))
    (root/'wrist-rear-skirt-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-rear-skirt-report.json').read_text())
    source = doc.getObject('WristHeatSetSeats')
    actual, expected = signature(source.Shape), report['source']
    if (actual['faces'] != expected['faces']
            or abs(actual['area']-expected['area']) > .002
            or abs(actual['volume']-expected['volume']) > .02):
        raise RuntimeError('Skirt cache source changed: WristHeatSetSeats')
    body = doc.WristBody
    obj = doc.getObject('WristRearSkirt')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristRearSkirt')
    shape = Part.read(str(root/'Reference/Wrist-Rear-Skirt/WristRearSkirt.brep'))
    if App.GuiUp:
        style = source.ViewObject
        materials = list(style.ShapeAppearance)
        centers = [f.CenterOfMass for f in source.Shape.Faces]
        appearance = []
        for face in shape.Faces:
            c = face.CenterOfMass
            i = min(range(len(centers)), key=lambda j: (centers[j]-c).Length)
            appearance.append(materials[i] if len(materials) > 1 else materials[0])
    obj.Shape = shape
    obj.Label = 'Кисть — задняя юбка 3 мм'
    props = [('Source', 'App::PropertyLink', source),
             ('Recipe', 'App::PropertyString', 'wrist-rear-skirt.json'),
             ('Height', 'App::PropertyLength', report['height_mm']),
             ('Thickness', 'App::PropertyLength', report['parameters']['thickness']),
             ('Recess', 'App::PropertyLength', report['parameters']['recess']),
             ('FadeLength', 'App::PropertyLength', report['parameters']['fade_length']),
             ('BOPChecked', 'App::PropertyBool', True)]
    for prop, kind, value in props:
        if prop not in obj.PropertiesList:
            obj.addProperty(kind, prop, 'Rear skirt')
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
        for old in body.Group:
            old.Visibility = old == obj
        body.Visibility = True
    return report
