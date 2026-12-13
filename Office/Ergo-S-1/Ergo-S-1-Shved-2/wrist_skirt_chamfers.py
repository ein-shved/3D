"""Equal-width skirt bevels, straight left runout, and a coherent C1 side skin."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part
from wrist_rear_skirt import collocation, field_curve, signature

WIDTH = 3. / (1. + math.sqrt(2.))
SETBACK = 3. / (2. + math.sqrt(2.))


def angle_factor(a, b):
    return 2*math.sin((math.pi-math.acos(max(-1., min(1., a.dot(b)))))/2)


def bevel_piece(piece):
    inside, bottom, outside = piece.Faces[1:4]
    template = outside.Surface.vIso(0.)
    ts, matrix = collocation(template)
    rows = [[], [], [], []]
    widths = []
    for t in ts:
        t = float(t)
        o, i = outside.Surface.value(t, 0), inside.Surface.value(t, 1)
        fo = angle_factor(outside.normalAt(t, 0), bottom.normalAt(t, 1))
        fi = angle_factor(inside.normalAt(t, 1), bottom.normalAt(t, 0))
        width = 3./(1.+1./fo+1./fi)
        do, di = width/fo, width/fi
        widths.append(width)
        to, ti = outside.Surface.tangent(t, 0)[0], inside.Surface.tangent(t, 1)[0]
        to.normalize()
        ti.normalize()
        def perpendicular(v, tangent):
            return (v-tangent*tangent.dot(v)).Length
        params = [do/perpendicular(outside.Surface.value(t, 1)-o, to),
                  1-di/perpendicular(inside.Surface.value(t, 0)-i, ti),
                  di/perpendicular(o-i, ti), 1-do/perpendicular(o-i, to)]
        for row, surface, v in zip(rows,
                [outside.Surface, inside.Surface, bottom.Surface, bottom.Surface], params):
            row.append(surface.value(t, v))
    os, ins, ib, ob = [field_curve(template, matrix, row).toShape() for row in rows]
    edges = [outside.Surface.vIso(1).toShape(), inside.Surface.vIso(0).toShape(),
             ins, ib, ob, os]
    faces = [Part.makeRuledSurface(edges[j], edges[(j+1)%6]) for j in range(6)]
    for end in [0, 1]:
        points = [e.valueAt(e.FirstParameter if end == 0 else e.LastParameter) for e in edges]
        faces.append(Part.Face(Part.makePolygon(points+[points[0]])))
    solid = Part.makeSolid(Part.makeShell(faces))
    if solid.Volume < 0:
        solid.reverse()
    solid.check(True)
    return solid, [min(widths), max(widths)]


def corner_frame(shape, edge, t):
    point, tangent = edge.valueAt(t), edge.tangentAt(t)
    faces = [f for f in shape.Faces if any(e.isSame(edge) for e in f.Edges)]
    assert len(faces) == 2
    n1, n2 = [f.normalAt(*f.Surface.parameter(point)) for f in faces]
    u, v = tangent.cross(n1), tangent.cross(n2)
    u.normalize()
    v.normalize()
    if u.dot(n2) > 0:
        u = -u
    if v.dot(n1) > 0:
        v = -v
    return point, tangent, u, v, WIDTH/angle_factor(n1, n2)


def continuation_tools(source):
    # These edge IDs belong to the signature-checked approved 92-face skirt.
    edge = source.Edges[119]
    point, tangent, u, v, d = corner_frame(source, edge,
                                         (edge.FirstParameter+edge.LastParameter)/2)
    if tangent.y < 0:
        tangent = -tangent
    start = min([edge.valueAt(edge.FirstParameter), edge.valueAt(edge.LastParameter)],
                key=lambda p:p.y)-tangent*3.
    points = [start-(u+v), start+u*(d+1)-v, start-u+v*(d+1)]
    left = Part.Face(Part.makePolygon(points+[points[0]])).extrude(tangent*60.)
    # Right continuation retains the native station basis and its planar end cuts.
    edge = source.Edges[11]
    curve = edge.Curve.copy()
    curve.segment(edge.FirstParameter, edge.LastParameter)
    ts, matrix = collocation(curve)
    rows = [[], [], []]
    for t in ts:
        p, tangent, u, v, d = corner_frame(source, edge, float(t))
        for row, point in zip(rows, [p-(u+v)*.4, p+u*(d+.4)-v*.4,
                                     p-u*.4+v*(d+.4)]):
            row.append(point)
    curves = [field_curve(curve, matrix, row) for row in rows]
    faces = [Part.makeRuledSurface(curves[i].toShape(), curves[(i+1)%3].toShape())
             for i in range(3)]
    caps = []
    for first in [True, False]:
        ps = [c.value(c.FirstParameter if first else c.LastParameter) for c in curves]
        caps.append(Part.Face(Part.makePolygon(ps+[ps[0]])))
    right = Part.makeSolid(Part.makeShell(faces+caps))
    if right.Volume < 0:
        right.reverse()
    ends = [cap.extrude(edge.tangentAt(t)*h) for cap, t, h in
            zip(caps, [edge.FirstParameter, edge.LastParameter], [-1.5, 1.5])]
    right = right.multiFuse(ends).removeSplitter()
    left.check(True)
    right.check(True)
    return left, right


def curve_part(edge):
    curve = edge.Curve
    if isinstance(curve, Part.BSplineCurve):
        curve = curve.copy()
        curve.segment(edge.FirstParameter, edge.LastParameter)
        return curve
    curve = Part.BSplineCurve()
    curve.buildFromPolesMultsKnots(
        [edge.valueAt(edge.FirstParameter), edge.valueAt(edge.LastParameter)],
        [2, 2], [0., 1.], False, 1)
    return curve


def greville(surface):
    knots = [k for k, m in zip(surface.getUKnots(), surface.getUMultiplicities())
             for _ in range(m)]
    degree = surface.UDegree
    return [(sum(knots[i+1:i+degree+1])/degree-knots[degree]) /
            (knots[-degree-1]-knots[degree]) for i in range(surface.NbUPoles)]


def coherent_left_side(shape):
    """Coons skin keeps all four outside boundaries; removes the zigzag seam."""
    from wrist_skin_cleanup import _join_curves
    # Guard the two supports before consuming their common seam.
    assert len(shape.Faces) == 105
    a, b = shape.Faces[85], shape.Faces[104]
    assert abs(a.Area-11.67452) < .002 and abs(b.Area-245.22102) < .002
    shared = [e for e in a.Edges if any(e.isSame(q) for q in b.Edges)]
    es = [e.copy() for f in [a, b] for e in f.Edges
          if not any(e.isSame(q) for q in shared)]
    assert len(es) == 7
    upper = _join_curves(curve_part(es[3]), curve_part(es[4])).toShape()
    c, d = curve_part(es[2]), curve_part(es[5])
    midpoint = (c.value(c.LastParameter)+d.value(d.FirstParameter))*.5
    assert (c.value(c.LastParameter)-d.value(d.FirstParameter)).Length < .00005
    c.setPole(c.NbPoles, midpoint)
    d.setPole(1, midpoint)
    lower = _join_curves(c, d).toShape()
    ru = Part.makeRuledSurface(upper, lower).Surface
    back = Part.makeLine(ru.value(ru.getUKnots()[-1], 0),
                         ru.value(ru.getUKnots()[-1], 1))
    rv = Part.makeRuledSurface(es[6], back).Surface
    uu, vv, up, vp = greville(ru), greville(rv), ru.getPoles(), rv.getPoles()
    assert (vp[0][0]-up[0][0]).Length < 1e-6
    p00, p01, p10, p11 = up[0][0], up[0][-1], up[-1][0], up[-1][-1]
    poles = [[up[i][0]*(1-v)+up[i][-1]*v+vp[j][0]*(1-u)+vp[j][-1]*u-
              (p00*((1-u)*(1-v))+p01*((1-u)*v)+p10*(u*(1-v))+p11*(u*v))
              for j, v in enumerate(vv)] for i, u in enumerate(uu)]
    surface = Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(poles, ru.getUMultiplicities(),
        rv.getUMultiplicities(), ru.getUKnots(), rv.getUKnots(),
        False, False, ru.UDegree, rv.UDegree)
    cuts = [surface.getUKnots()[0]] + [k for k, m in zip(
        surface.getUKnots()[1:-1], surface.getUMultiplicities()[1:-1])
        if m >= surface.UDegree] + [surface.getUKnots()[-1]]
    patches = []
    for lo, hi in zip(cuts, cuts[1:]):
        patch = surface.copy()
        patch.segment(lo, hi, surface.getVKnots()[0], surface.getVKnots()[-1])
        patches.append(patch.toShape())
    shell = Part.makeShell([f for i, f in enumerate(shape.Faces)
                           if i not in [85, 104]]+patches)
    shell.sewShape()
    result = Part.makeSolid(shell)
    if result.Volume < 0:
        result.reverse()
    # Remove sub-0.1 micron-span Boolean slivers, staying within the existing
    # vertex tolerance. These are not intentional geometric contour corners.
    tiny = [e for e in result.Edges if e.Length < .0001]
    result = result.removeShape(tiny)
    result.fix(.0001, 1e-7, .001)
    result.check(True)
    return result


def boundary_report(source, result):
    old_side = Part.makeCompound([source.Faces[73], source.Faces[91]])
    errors = []
    for face in result.Faces[-3:]:
        u0, u1, v0, v1 = face.ParameterRange
        for i in range(11):
            for j in range(11):
                point = face.Surface.value(u0+(u1-u0)*i/10, v0+(v1-v0)*j/10)
                errors.append(Part.Vertex(point).distToShape(old_side)[0])
    assert max(errors) < .005
    boundary = Part.makeCompound(result.Edges)
    rims = {}
    for number in [154, 195]:
        edge = source.Edges[number-1]
        error = max(Part.Vertex(edge.valueAt(edge.FirstParameter+
            (edge.LastParameter-edge.FirstParameter)*i/50)).distToShape(boundary)[0]
            for i in range(51))
        assert error < 1e-5
        rims[str(number)] = error
    return dict(outside_side_fit_sample_max_mm=max(errors),
                native_shared_rim_edge_error_mm=rims)


def rebuild_cache(root):
    import MeshPart
    root = Path(root)
    source = Part.read(str(root/'Reference/Wrist-Rear-Skirt/WristRearSkirt.brep'))
    assert len(source.Faces) == 92
    assert abs(source.Volume-55633.90624930169) < .02
    original = Part.read(str(root/'Reference/Wrist-Insert-Seats/WristHeatSetSeats.brep'))
    pieces, widths = [], []
    for i in [1, 2, 3]:
        piece = Part.read(str(root/'Reference/Wrist-Rear-Skirt'/('SkirtPiece'+str(i)+'.brep')))
        result, width = bevel_piece(piece)
        pieces.append(result)
        widths.extend(width)
    wall = pieces[0].multiFuse(pieces[1:]).removeSplitter()
    left, right = continuation_tools(source)
    result = original.cut(left).removeSplitter().cut(right.Solids[0]).removeSplitter()
    result = result.fuse(wall, .003).removeSplitter()
    result = coherent_left_side(result)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.04,
                                  AngularDeflection=.18, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    refs = root/'Reference/Wrist-Skirt-Chamfers'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/'WristSkirtChamfers.brep'))
    report = dict(source=signature(source), result=signature(result),
        nominal_setback_mm=SETBACK, face_width_range_mm=[min(widths), max(widths)],
        left_runout='Straight; no chamfer around the toe', left_step_removed=True,
        local_side_skin='Coons patch on the existing outer boundary',
        sliver_limit_mm=.0001, bop_checked=True, closed=True,
        mesh_closed=True, mesh_self_intersections=False, sliced=False)
    report.update(boundary_report(source, result))
    (root/'wrist-skirt-chamfers-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-skirt-chamfers-report.json').read_text())
    source, body = doc.WristRearSkirt, doc.WristBody
    actual, expected = signature(source.Shape), report['source']
    assert actual['faces'] == expected['faces'] and abs(actual['volume']-expected['volume']) < .02
    obj = doc.getObject('WristSkirtChamfers')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristSkirtChamfers')
    shape = Part.read(str(root/'Reference/Wrist-Skirt-Chamfers/WristSkirtChamfers.brep'))
    if App.GuiUp:
        settings = {p:getattr(body.ViewObject, p) for p in
                    ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']}
        materials = list(source.ViewObject.ShapeAppearance)
        centers = [f.CenterOfMass for f in source.Shape.Faces]
        appearance = [materials[min(range(len(centers)), key=lambda j:
            (centers[j]-f.CenterOfMass).Length)] if len(materials) > 1 else materials[0]
            for f in shape.Faces]
    obj.Shape, obj.Label = shape, 'Кисть — фаски юбки, прямой выход слева'
    for name, kind, value in [('Source', 'App::PropertyLink', source),
            ('NominalSetback', 'App::PropertyLength', SETBACK),
            ('FaceWidth', 'App::PropertyLength', WIDTH),
            ('BOPChecked', 'App::PropertyBool', True)]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Skirt chamfers')
        setattr(obj, name, value)
        obj.setEditorMode(name, 1)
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
    if doc.getObject('WristPlanarGreenSide') is not None:
        from wrist_planar_green import apply_cached as apply_planar_green
        apply_planar_green(doc, root)
    return report
