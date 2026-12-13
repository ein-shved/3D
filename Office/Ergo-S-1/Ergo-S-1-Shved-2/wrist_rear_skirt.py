"""Wrist skirt built on the existing rim curves, with no outline displacement."""
from pathlib import Path
import json
import math

import FreeCAD as App
import Part
import numpy as np


def signature(shape):
    return {'faces': len(shape.Faces), 'area': shape.Area, 'volume': shape.Volume}


def find_edge(shape, anchor):
    a, b = App.Vector(*anchor['start']), App.Vector(*anchor['end'])
    def error(edge):
        if len(edge.Vertexes) != 2:
            return 1e9
        p, q = [v.Point for v in edge.Vertexes]
        return min((p-a).Length+(q-b).Length, (q-a).Length+(p-b).Length)
    edge = min(shape.Edges, key=error)
    assert error(edge) < .001
    return edge


def collocation(curve):
    """Use the native knot basis for new fields; never fit the outer rim."""
    assert not curve.isRational()
    degree, count = curve.Degree, curve.NbPoles
    knots = np.array([k for k, m in zip(curve.getKnots(), curve.getMultiplicities())
                      for _ in range(m)])
    parameters = np.array([sum(knots[i+1:i+degree+1])/degree for i in range(count)])
    matrix = np.zeros((count, count))
    for row, t in enumerate(parameters):
        span = count-1 if t >= knots[count] else max(
            degree, min(count-1, int(np.searchsorted(knots, t, side='right')-1)))
        values = np.zeros(degree+1)
        values[0] = 1.
        left, right = np.zeros(degree+1), np.zeros(degree+1)
        for j in range(1, degree+1):
            left[j], right[j] = t-knots[span+1-j], knots[span+j]-t
            saved = 0.
            for k in range(j):
                value = values[k]/(right[k+1]+left[j-k])
                values[k], saved = saved+right[k+1]*value, left[j-k]*value
            values[j] = saved
        matrix[row, span-degree:span+1] = values
    return parameters, matrix


def field_curve(template, matrix, points):
    poles = np.linalg.solve(matrix, np.array([tuple(p) for p in points]))
    curve = template.copy()
    for i, point in enumerate(poles, 1):
        curve.setPole(i, App.Vector(*point))
    return curve


def make_piece(curve, side, down, end_direction, embed, transition, previous=None):
    height = down.Length
    parameters, matrix = collocation(curve)
    targets = [[], [], []]
    for t in parameters:
        point = curve.value(float(t))
        normal = side.normalAt(*side.Surface.parameter(point))
        inside = -normal
        # Continue in the tangent plane of the existing outside surface.
        # The reference vector is kept exactly at the right mating end.
        displacement = down-normal*normal.dot(down)
        displacement *= height/displacement.Length
        offset = inside*3.
        if transition:
            x = max(0., min(1., (t-curve.FirstParameter)/(
                curve.LastParameter-curve.FirstParameter)/transition))
            weight = 1-(10*x**3-15*x**4+6*x**5)
            displacement = displacement*(1-weight)+down*weight
            displacement *= height/displacement.Length
            offset = inside*3.*(1-weight)+end_direction*3.*weight
            offset *= 3./offset.dot(inside)
        targets[0].append(point+offset-displacement*(embed/height))
        targets[1].append(point+displacement+offset)
        targets[2].append(point+displacement)
    if previous:
        for points, endpoint in zip(targets, previous[1:]):
            points[0] = endpoint
    curves = [curve]+[field_curve(curve, matrix, points) for points in targets]
    edges = [c.toShape() for c in curves]
    faces = [Part.makeRuledSurface(edges[i], edges[(i+1)%4]) for i in range(4)]
    for end in [0, -1]:
        points = [c.value(c.FirstParameter if end == 0 else c.LastParameter) for c in curves]
        faces.append(Part.Face(Part.makePolygon(points+[points[0]])))
    solid = Part.makeSolid(Part.makeShell(faces))
    if solid.Volume < 0:
        solid.reverse()
    solid.check(True)
    assert solid.isValid() and solid.isClosed() and len(solid.Solids) == 1
    return solid, curves


def shared_rim_report(source, result, pieces, source_edges, sides):
    from wrist_refine import same_support
    report = []
    for edge, side, piece in zip(source_edges[:2], sides[:2], pieces[:2]):
        old_faces = [f for f in result.Faces if same_support(f, side)]
        new_faces = [f for f in result.Faces if same_support(f, piece.Faces[3])]
        shared = [e for old in old_faces for new in new_faces for e in old.Edges
                  if any(e.isSame(q) for q in new.Edges)]
        assert shared, 'Outside skirt and original rim must have a common topological edge'
        chain = Part.makeCompound(shared)
        error = max(Part.Vertex(edge.valueAt(edge.FirstParameter+(
            edge.LastParameter-edge.FirstParameter)*i/200)).distToShape(chain)[0]
                    for i in range(201))
        assert error < 1e-5
        report.append({'source_edge': next(i+1 for i, q in enumerate(source.Edges) if q.isSame(edge)),
                       'shared_edges': [i+1 for i, q in enumerate(result.Edges)
                                        if any(q.isSame(e) for e in shared)],
                       'maximum_reference_curve_error_mm': error})
    return report


def end_line_report(result, line):
    a, b = [v.Point for v in line.Vertexes]
    direction = b-a
    length = direction.Length
    direction.normalize()
    def distance(point):
        return (point-a-direction*(point-a).dot(direction)).Length
    aligned = []
    for i, edge in enumerate(result.Edges, 1):
        if len(edge.Vertexes) != 2:
            continue
        points = [edge.valueAt(edge.FirstParameter+(edge.LastParameter-edge.FirstParameter)*j/4)
                  for j in range(5)]
        projections = [(p-a).dot(direction) for p in points]
        error = max(distance(p) for p in points)
        if error < 1e-6 and min(projections) > -1e-5 and max(projections) < length+1e-5:
            aligned.append((min(projections), max(projections), i, edge, error))
    aligned.sort(key=lambda x: x[0])
    assert aligned and abs(aligned[0][0]) < 1e-6 and abs(aligned[-1][1]-length) < 1e-6
    gaps = [max(0., aligned[i+1][0]-aligned[i][1]) for i in range(len(aligned)-1)]
    assert not gaps or max(gaps) < 1e-6
    for left, right in zip(aligned, aligned[1:]):
        assert any(p.isSame(q) for p in left[3].Vertexes for q in right[3].Vertexes)
    return {'edge_indices': [e[2] for e in aligned],
            'maximum_line_error_mm': max(e[4] for e in aligned),
            'maximum_join_gap_mm': max(gaps, default=0.), 'shared_vertices': True}


def rebuild_cache(root):
    import MeshPart
    root = Path(root)
    recipe = json.loads((root/'wrist-rear-skirt.json').read_text())
    assert recipe['version'] >= 3 and recipe['parameters']['thickness'] == 3.
    source = Part.read(str(root/recipe['source_cache']))
    down = App.Vector(*recipe['height_vector'])
    up = -down
    up.normalize()
    line = find_edge(source, recipe['right_mating_edge'])
    right = max([v.Point for v in line.Vertexes], key=lambda p: p.x)
    inward = min([v.Point for v in line.Vertexes], key=lambda p: p.x)-right
    inward.normalize()
    pieces, curvesets, source_edges, sides = [], [], [], []
    previous, previous_side = None, None
    for i, anchor in enumerate(recipe['rim_edges']):
        edge = find_edge(source, anchor)
        midpoint = edge.valueAt((edge.FirstParameter+edge.LastParameter)/2)
        adjacent = [f for f in source.Faces if any(e.isSame(edge) for e in f.Edges)]
        side = previous_side if previous_side is not None and any(
            e.isSame(edge) for e in previous_side.Edges) else min(
                adjacent, key=lambda f: abs(f.normalAt(*f.Surface.parameter(midpoint)).dot(up)))
        curve = edge.Curve.copy()
        curve.segment(edge.FirstParameter, edge.LastParameter)
        a = App.Vector(*anchor['start'])
        if (curve.value(curve.FirstParameter)-a).Length > (curve.value(curve.LastParameter)-a).Length:
            curve.reverse()
        if 'trim_length_mm' in anchor:
            curve.segment(curve.FirstParameter,
                          curve.toShape().getParameterByLength(anchor['trim_length_mm']))
        piece, curves = make_piece(curve, side, down, inward,
                                    recipe['parameters']['inner_root_embed'],
                                    recipe['parameters']['right_transition_fraction'] if i == 0 else 0.,
                                    previous)
        previous = [c.value(c.LastParameter) for c in curves]
        pieces.append(piece)
        curvesets.append(curves)
        source_edges.append(edge)
        sides.append(side)
        previous_side = side
    wall = pieces[0].multiFuse(pieces[1:])
    wall.check(True)
    result = source.fuse(wall, recipe['parameters']['union_tolerance']).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    removed = abs(source.cut(result).Volume)
    assert removed < 1e-6
    assert pieces[-1].Faces[5].cut(source).Area < 1e-6
    widths, heights = [], []
    for piece, curves in zip(pieces, curvesets):
        outer, inner = piece.Faces[3], piece.Faces[1]
        a, b, _, _ = outer.ParameterRange
        for i in range(101):
            t = a+(b-a)*i/100
            heights.append((curves[3].value(t)-curves[0].value(t)).Length)
            for v in [0., .25, .5, .75, 1.]:
                widths.append(abs((inner.Surface.value(t, 1-v)-outer.Surface.value(t, v)).dot(
                    outer.normalAt(t, v))))
    assert min(widths) > 2.99 and max(widths) < 3.01
    assert min(heights) > down.Length-.01 and max(heights) < down.Length+.01
    report = {'source': signature(source), 'result': signature(result),
              'parameters': recipe['parameters'], 'height_mm': down.Length,
              'height_range_mm': [min(heights), max(heights)], 'height_law': 'constant section height',
              'outline_displacement_mm': 0., 'native_rim_curves_reused': True,
              'shared_rim': shared_rim_report(source, result, pieces, source_edges, sides),
              'right_end_alignment': end_line_report(result, line),
              'measured_thickness_range_mm': [min(widths), max(widths)],
              'source_material_removed_mm3': removed,
              'left_end_cap_outside_source_mm2': pieces[-1].Faces[5].cut(source).Area,
              'assembly': {}, 'bop_checked': True, 'closed': True, 'sliced': False}
    for name, filename in recipe['assembly_checks'].items():
        other = Part.read(str(root/filename))
        overlap = abs(result.common(other).Volume)
        assert overlap < 1e-5
        report['assembly'][name] = {'overlap_mm3': overlap}
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.08,
                                  AngularDeflection=.25, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    report.update(mesh_closed=True, mesh_self_intersections=False)
    refs = root/'Reference/Wrist-Rear-Skirt'
    for i, piece in enumerate(pieces):
        piece.exportBrep(str(refs/('SkirtPiece'+str(i+1)+'.brep')))
    wall.exportBrep(str(refs/'SkirtAddition.brep'))
    result.exportBrep(str(refs/'WristRearSkirt.brep'))
    (root/'wrist-rear-skirt-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-rear-skirt-report.json').read_text())
    source, body = doc.WristHeatSetSeats, doc.WristBody
    actual, expected = signature(source.Shape), report['source']
    if (actual['faces'] != expected['faces'] or abs(actual['area']-expected['area']) > .002
            or abs(actual['volume']-expected['volume']) > .02):
        raise RuntimeError('Skirt cache source changed: WristHeatSetSeats')
    obj = doc.getObject('WristRearSkirt')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristRearSkirt')
    shape = Part.read(str(root/'Reference/Wrist-Rear-Skirt/WristRearSkirt.brep'))
    if App.GuiUp:
        style = source.ViewObject
        settings = {p: getattr(body.ViewObject, p) for p in
                    ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']}
        materials = list(style.ShapeAppearance)
        centers = [f.CenterOfMass for f in source.Shape.Faces]
        appearance = []
        for face in shape.Faces:
            point = face.CenterOfMass
            i = min(range(len(centers)), key=lambda j: (centers[j]-point).Length)
            appearance.append(materials[i] if len(materials) > 1 else materials[0])
    obj.Shape, obj.Label = shape, 'Кисть — юбка по исходной кромке, 3 мм'
    for obsolete in ['Recess', 'FadeLength']:
        if obsolete in obj.PropertiesList:
            obj.removeProperty(obsolete)
    props = [('Source', 'App::PropertyLink', source),
             ('Recipe', 'App::PropertyString', 'wrist-rear-skirt.json'),
             ('Height', 'App::PropertyLength', report['height_mm']),
             ('Thickness', 'App::PropertyLength', 3.),
             ('ConstantHeight', 'App::PropertyBool', True),
             ('SharedRim', 'App::PropertyBool', True),
             ('RightEndAligned', 'App::PropertyBool', True),
             ('LeftEnd', 'App::PropertyString', 'Intersection with descending wrist side'),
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
            for prop, value in settings.items():
                setattr(view, prop, value)
        for old in body.Group:
            old.Visibility = old == obj
        body.Visibility = True
    if doc.getObject('WristSkirtChamfers') is not None:
        from wrist_skirt_chamfers import apply_cached as apply_chamfers
        apply_chamfers(doc, root)
    return report
