"""R1.27 rolling-sphere upper fillet with an open, straight left guide runout."""
from pathlib import Path
import json
import math
import subprocess
import tempfile
import FreeCAD as App
import Part
import numpy as np
from wrist_rear_skirt import collocation, signature

RADIUS = 1.27
ANGULAR_TOLERANCE = .01


def build_face(support, edges, reference):
    """Trim first, then fit pcurves jointly after the complete shell is sewn."""
    remaining = [edge.copy() for edge in edges]
    for edge in remaining:
        edge.fixTolerance(.005)
        if edge.Orientation == 'Reversed':
            edge.reverse()
    ordered = [remaining.pop(0)]
    tip = ordered[-1].valueAt(ordered[-1].LastParameter)
    while remaining:
        distance, index, reverse = min(
            ((tip-edge.valueAt(edge.LastParameter if reverse else edge.FirstParameter)).Length,
             index, reverse) for index, edge in enumerate(remaining)
            for reverse in [False, True])
        assert distance < .006
        edge = remaining.pop(index)
        tip = edge.valueAt(edge.FirstParameter if reverse else edge.LastParameter)
        if reverse:
            edge.reverse()
        ordered.append(edge)
    wire = Part.Wire(ordered)
    assert wire.isClosed()
    result = Part.Face(support, wire)
    result.fix(.001, .00001, .005)
    point = reference.CenterOfMass
    uv, old_uv = support.parameter(point), reference.Surface.parameter(point)
    if result.normalAt(*uv).dot(reference.normalAt(*old_uv)) < 0:
        result.reverse()
    return result


def side_support(source):
    """Keep the initial tangent and make the local end tangent to the datum."""
    from wrist_skin_cleanup import _face
    old, plane_face = source.Faces[32], source.Faces[31]
    plane = plane_face.Surface
    origin, normal = plane.Position, plane_face.normalAt(0, 0)
    surface = old.Surface.copy()
    assert surface.UDegree == 2 and surface.NbUPoles == 3
    full = [k for k, m in zip(surface.getVKnots(), surface.getVMultiplicities())
            for _ in range(m)]
    for j in range(surface.NbVPoles):
        if full[j+surface.VDegree+1] <= 16.55:
            continue
        a, b = surface.getPole(1, j+1), surface.getPole(2, j+1)
        direction = b-a
        scale = (origin-a).dot(normal)/direction.dot(normal)
        surface.setPole(2, j+1, a+direction*scale)
        c = surface.getPole(3, j+1)
        surface.setPole(3, j+1, plane.value(*plane.parameter(c)))
    return _face(surface, old.Edges, old)


class RollingFillet:
    def __init__(self, source):
        self.source = source
        self.faces = {i:source.Faces[i-1] for i in [35, 18, 52, 33, 32]}
        self.faces[33] = side_support(source)
        self.segments = []
        start = App.Vector(103.736936692987, 85.2105096595263, 40.6336663977712)
        for number, first, second in [(68, 35, 18), (116, 35, 52),
                                      (113, 33, 52), (110, 32, 52)]:
            edge = source.Edges[number-1]
            forward = ((edge.valueAt(edge.FirstParameter)-start).Length <
                       (edge.valueAt(edge.LastParameter)-start).Length)
            self.segments.append((edge, forward, first, second))
            start = edge.valueAt(edge.LastParameter if forward else edge.FirstParameter)
        self.lengths = [edge.Length for edge, _, _, _ in self.segments]
        self.offsets = np.cumsum([0.]+self.lengths)
        self.total = float(self.offsets[-1])
        self.ends = [self.station(0, 0.), self.station(3, self.lengths[-1])]

    def solve(self, first, second, point, tangent):
        surfaces = [first.Surface, second.Surface]
        normals = [f.normalAt(*f.Surface.parameter(point)) for f in [first, second]]
        center = point-(normals[0]+normals[1])*(RADIUS/(1+normals[0].dot(normals[1])))
        uv = np.array([v for surface, normal in zip(surfaces, normals)
                       for v in surface.parameter(center+normal*RADIUS)])
        def evaluate(x):
            points = [surface.value(float(x[k*2]), float(x[k*2+1]))
                      for k, surface in enumerate(surfaces)]
            ns = [face.normalAt(float(x[k*2]), float(x[k*2+1]))
                  for k, face in enumerate([first, second])]
            centers = [p-n*RADIUS for p, n in zip(points, ns)]
            residual = np.array([*tuple(centers[0]-centers[1]),
                ((centers[0]+centers[1])*.5-point).dot(tangent)])
            return residual, points, ns, centers
        scales = np.array([max(abs(b-a), 1.) for face in [first, second]
            for a, b in [(face.ParameterRange[0], face.ParameterRange[1]),
                         (face.ParameterRange[2], face.ParameterRange[3])]])
        for _ in range(25):
            residual, points, ns, centers = evaluate(uv)
            if np.linalg.norm(residual) < 1e-8:
                return points, ns, (centers[0]+centers[1])*.5, float(np.linalg.norm(residual))
            jacobian = np.zeros((4, 4))
            for j in range(4):
                h = 1e-6*scales[j]
                delta = np.zeros(4)
                delta[j] = h
                jacobian[:, j] = (evaluate(uv+delta)[0]-evaluate(uv-delta)[0])/(2*h)
            step = np.linalg.solve(jacobian, -residual)
            for fraction in [1., .5, .25, .125, .0625]:
                trial = uv+step*fraction
                if np.linalg.norm(evaluate(trial)[0]) < np.linalg.norm(residual):
                    uv = trial
                    break
            else:
                raise RuntimeError('Offset intersection did not converge')
        raise RuntimeError('Offset intersection iteration limit')

    def station(self, index, distance):
        edge, forward, primary, secondary = self.segments[index]
        u = edge.getParameterByLength(distance if forward else edge.Length-distance)
        point = edge.valueAt(u)
        tangent = edge.tangentAt(u)*(1 if forward else -1)
        pairs = [(primary, secondary)] + [(a, secondary) for a in [35, 33, 32] if a != primary]
        fallback = []
        for a, b in pairs:
            try:
                points, normals, center, error = self.solve(self.faces[a], self.faces[b], point, tangent)
                inside = [self.faces[k].isInside(p, .005, True) for k, p in zip([a, b], points)]
                gap = (center-point).Length
                if gap > RADIUS*4:
                    continue
                row = points, normals, center, error, (a, b), inside, point, tangent
                # The secondary surface continues across the existing window;
                # the final fillet is trimmed to the window's native walls.
                if inside[0]:
                    return row
                fallback.append((sum(not x for x in inside), gap, row))
            except Exception:
                continue
        if fallback:
            return min(fallback, key=lambda row:(row[0], row[1]))[2]
        raise RuntimeError('No valid rolling-sphere solution')

    def sample(self, distance):
        if distance < 0 or distance > self.total:
            index = 0 if distance < 0 else 1
            delta = distance if index == 0 else distance-self.total
            _, _, _, _, pair, inside, point, tangent = self.ends[index]
            point = point+tangent*delta
            pts, ns, center, error = self.solve(self.faces[pair[0]], self.faces[pair[1]], point, tangent)
            return pts, ns, center, error, pair, inside, point, tangent
        index = min(3, int(np.searchsorted(self.offsets, distance, side='right')-1))
        return self.station(index, float(distance-self.offsets[index]))

    def surface(self):
        breaks = list(np.linspace(-5., 0., 6))
        for j, length in enumerate(self.lengths):
            step = .7 if j < 2 else (.12 if j == 2 else .35)
            breaks.extend(list(self.offsets[j]+np.linspace(0, length,
                          int(np.ceil(length/step))+1))[1:])
        breaks.extend(list(np.linspace(self.total, self.total+5., 6))[1:])
        knots = sorted(set(float(t) for t in breaks))
        degree = 3
        mults = [4]+[1]*(len(knots)-2)+[4]
        count = sum(mults)-degree-1
        full = [k for k, m in zip(knots, mults) for _ in range(m)]
        greville = [sum(full[i+1:i+degree+1])/degree for i in range(count)]
        template = Part.BSplineCurve()
        template.buildFromPolesMultsKnots([App.Vector(t, 0, 0) for t in greville],
                                         mults, knots, False, degree)
        parameters, matrix = collocation(template)
        samples, errors = [], []
        for t in parameters:
            points, ns, center, error, *_ = self.sample(float(t))
            a, b = points
            dot = max(-1., min(1., ns[0].dot(ns[1])))
            weight = math.sqrt((1+dot)/2)
            middle = center+(ns[0]+ns[1])*(RADIUS/(1+dot))
            samples.append([[*tuple(a), 1.], [*(x*weight for x in middle), weight],
                            [*tuple(b), 1.]])
            errors.append(error)
        coefficients = np.linalg.solve(matrix, np.array(samples).reshape((count, 12))).reshape((count, 3, 4))
        weights = coefficients[:, :, 3]
        weights[:, 0], weights[:, 2] = 1., 1.
        poles = coefficients[:, :, :3]/weights[:, :, None]
        surface = Part.BSplineSurface()
        surface.buildFromPolesMultsKnots([[App.Vector(*p) for p in row] for row in poles],
            mults, [3, 3], knots, [0., 1.], False, False, degree, 2, weights.tolist())
        _, pairs, _ = surface.vIso(0).toShape().distToShape(self.source.Edges[110])
        point = min(pairs, key=lambda pair:pair[0].x)[0]
        green_u = surface.vIso(0).parameter(point)
        surface.insertUKnot(green_u, 2, 1e-10)
        full = [k for k, m in zip(surface.getUKnots(), surface.getUMultiplicities()) for _ in range(m)]
        plane = self.faces[32].Surface
        for i in range(surface.NbUPoles):
            if full[i+degree+1] > green_u+1e-10:
                for j in [1, 2]:
                    point = surface.getPole(i+1, j)
                    surface.setPole(i+1, j, plane.value(*plane.parameter(point)))
        radius_errors = []
        for u in np.linspace(knots[0], knots[-1], 301):
            curve = surface.uIso(float(u))
            circle = Part.Circle(curve.value(0), curve.value(.5), curve.value(1))
            radius_errors.append(abs(circle.Radius-RADIUS))
        assert max(radius_errors) < .001
        return surface, dict(profile_radius_max_error_mm=max(radius_errors),
                             offset_solver_max_error_mm=max(errors), green_contact_parameter=green_u)


def smooth_section(edge):
    points = edge.discretize(Number=301)
    lengths = [(a-b).Length for a, b in zip(points, points[1:])]
    curve = Part.BSplineCurve()
    curve.interpolate(Points=points, Parameters=list(np.cumsum([0.]+lengths)), Tolerance=1e-9)
    return curve.toShape()


def trim_skin(builder, surface):
    source = builder.source
    profiles = {}
    for number, lo, hi in [(19, -5., 8.), (17, 45., 80.),
                          (48, 45., 80.), (57, builder.total-8., builder.total+5.)]:
        patch = surface.copy()
        patch.segment(lo, hi, 0., 1.)
        section = patch.toShape().section(source.Faces[number-1])
        assert len(section.Edges) == 1
        profiles[number] = smooth_section(section.Edges[0])
    a, b = surface.vIso(0), surface.vIso(1)
    def endpoints(profile):
        return sorted([v.Point for v in profile.Vertexes], key=lambda p:surface.parameter(p)[1])
    ar, br = endpoints(profiles[19])
    al, bl = endpoints(profiles[57])
    hl, hc = sorted([v.Point for v in profiles[17].Vertexes], key=lambda p:p.x)
    hr = max([v.Point for v in profiles[48].Vertexes], key=lambda p:p.x)
    def crossing(number):
        distance, pairs, _ = a.toShape().distToShape(source.Edges[number-1])
        assert distance < .005
        return min(pairs, key=lambda pair:pair[0].x)[0]
    ams = crossing(114)
    green_u = next(k for k, m in zip(surface.getUKnots()[1:-1],
                    surface.getUMultiplicities()[1:-1]) if m == 2)
    asg = a.value(green_u)
    def part(curve, p, q):
        u, v = curve.parameter(p), curve.parameter(q)
        result = curve.copy()
        result.segment(min(u, v), max(u, v))
        return result.toShape()
    def shortened(number, point, old_corner):
        edge = source.Edges[number-1]
        curve = edge.Curve.copy()
        if isinstance(curve, Part.BSplineCurve):
            curve.segment(edge.FirstParameter, edge.LastParameter)
        far = max([v.Point for v in edge.Vertexes], key=lambda p:(p-old_corner).Length)
        return part(curve, point, far)
    right_corner = max([v.Point for v in source.Edges[67].Vertexes], key=lambda p:p.x)
    main_corner = min([v.Point for v in source.Edges[115].Vertexes], key=lambda p:p.x)
    green_corner = max([v.Point for v in source.Edges[110].Vertexes], key=lambda p:p.y)
    end_corner = max([v.Point for v in source.Edges[109].Vertexes], key=lambda p:p.y)
    divider = App.Vector(43., 80.8528875776789, 31.7230703441248)
    cylinder_corner = App.Vector(45.4747397110483, 80.8150790544018, 32.1677793855644)
    changes = {70:shortened(70, ar, right_corner), 69:shortened(69, br, right_corner),
        114:shortened(114, ams, main_corner), 111:shortened(111, asg, green_corner),
        109:shortened(109, al, end_corner), 159:shortened(159, bl, end_corner),
        53:shortened(53, hl, divider), 59:shortened(59, hc, cylinder_corner),
        65:shortened(65, hr, cylinder_corner)}
    plane = source.Faces[31].Surface
    green_curve = a.copy()
    green_curve.segment(a.parameter(asg), a.parameter(al))
    for i, point in enumerate(green_curve.getPoles(), 1):
        green_curve.setPole(i, plane.value(*plane.parameter(point)))
    a_roof, a_side, a_green = part(a, ar, ams), part(a, ams, asg), green_curve.toShape()
    b_right, b_left = part(b, br, hr), part(b, hl, bl)
    def rebuild(number, omitted, extra):
        original = source.Faces[number-1]
        reference = builder.faces[33] if number == 33 else original
        edges = []
        for edge in original.Edges:
            index = next(i+1 for i, q in enumerate(source.Edges) if q.isSame(edge))
            if index in omitted:
                continue
            if index in changes:
                edges.append(changes[index])
                continue
            try:
                edge.Curve
            except TypeError:
                continue  # Imported collapsed corner edge, not a geometric side.
            edges.append(edge)
        return build_face(reference.Surface, edges+extra, reference)
    changed = {
        35:rebuild(35, [68, 116], [a_roof]),
        33:rebuild(33, [113], [a_side]),
        32:rebuild(32, [110], [a_green]),
        18:rebuild(18, [68, 67, 60, 66], [b_right]),
        52:rebuild(52, [116, 113, 110, 67], [b_left]),
        17:rebuild(17, [60], [profiles[17]]),
        48:rebuild(48, [], [profiles[48]]),
        19:rebuild(19, [], [profiles[19]]),
        57:rebuild(57, [], [profiles[57]])}
    band = build_face(surface, [a_roof, a_side, a_green, profiles[57], b_left,
                      profiles[17], profiles[48], b_right, profiles[19]], surface.toShape())
    result = Part.makeSolid(Part.makeShell(
        [changed.get(i, face) for i, face in enumerate(source.Faces, 1)]+[band]))
    if result.Volume < 0:
        result.reverse()
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    return result, band


def tangent_report(source, result, fillet):
    from wrist_refine import same_support
    details = []
    for number in [35, 18, 52, 33, 32]:
        reference = side_support(source) if number == 33 else source.Faces[number-1]
        matches = [f for f in result.Faces if same_support(f, reference)]
        assert len(matches) == 1
        face = matches[0]
        edges = [e for e in face.Edges if any(e.isSame(q) for q in fillet.Edges)]
        angles = []
        for edge in edges:
            for i in range(101):
                point = edge.valueAt(edge.FirstParameter+(edge.LastParameter-edge.FirstParameter)*i/100)
                n1 = fillet.normalAt(*fillet.Surface.parameter(point))
                n2 = face.normalAt(*face.Surface.parameter(point))
                angles.append(math.acos(max(-1., min(1., n1.dot(n2)))))
        assert angles and max(angles) < ANGULAR_TOLERANCE
        details.append(dict(source_face=number, maximum_normal_angle_deg=math.degrees(max(angles))))
    return details


def rebuild_cache(root):
    import MeshPart
    from wrist_solid import compile_helper
    from wrist_skirt_seam_cleanup import green_report
    from wrist_refine import same_support
    root = Path(root)
    source = Part.read(str(root/'Reference/Wrist-Skirt-Seam-Cleanup/WristSkirtSeamCleanup.brep'))
    assert len(source.Faces) == 91
    builder = RollingFillet(source)
    surface, details = builder.surface()
    raw, band = trim_skin(builder, surface)
    datum_path = root/'Reference/Wrist-Planar-Green-Side/GreenPlane.brep'
    with tempfile.TemporaryDirectory(prefix='wrist-upper-round-') as work:
        work = Path(work)
        raw.exportBrep(str(work/'raw.brep'))
        binary = compile_helper(root, work, source='wrist_upper_round_occt.cpp')
        process = subprocess.run([str(binary), str(work/'raw.brep'), str(datum_path),
            str(work/'result.brep')], capture_output=True, text=True, check=True)
        result = Part.read(str(work/'result.brep'))
    result.check(True)
    assert len(result.Faces) == 92 and result.isValid() and result.isClosed() and len(result.Solids) == 1
    fillets = [(i+1, face) for i, face in enumerate(result.Faces) if same_support(face, band)]
    assert len(fillets) == 1
    fillet_id, fillet = fillets[0]
    tangency = tangent_report(source, result, fillet)
    green = green_report(result, Part.read(str(datum_path)).Faces[0])
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.035,
                                  AngularDeflection=.16, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    volumes = [MeshPart.meshFromShape(Shape=shape, LinearDeflection=.015,
               AngularDeflection=.12, Relative=False).Volume for shape in [source, result]]
    assert 0 < volumes[0]-volumes[1] < 150
    report = dict(source=signature(source), result=signature(result), radius_mm=RADIUS,
        source_edges=[68, 116, 113, 110], closed_loop=False,
        closed_loop_attempt='Native 15-edge contour rejected: invalid results',
        left_runout='Straight guide continues outward, terminates on the native side',
        fillet_face=fillet_id, angular_tolerance_rad=ANGULAR_TOLERANCE,
        tangent_contacts=tangency, green_plane=green,
        bop_checked=True, single_closed_solid=True, mesh_closed=True,
        mesh_self_intersections=False, sliced=False,
        reference_mesh_volume_mm3=volumes[0], result_mesh_volume_mm3=volumes[1],
        material_removed_mesh_mm3=volumes[0]-volumes[1], kernel_output=process.stdout, **details)
    refs = root/'Reference/Wrist-Upper-Round'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/'WristUpperRound.brep'))
    band.exportBrep(str(refs/'FilletBand.brep'))
    (root/'wrist-upper-round-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-upper-round-report.json').read_text())
    source, body = doc.WristSkirtSeamCleanup, doc.WristBody
    expected, actual = report['source'], signature(source.Shape)
    assert expected['faces'] == actual['faces'] and abs(expected['area']-actual['area']) < .002
    shape = Part.read(str(root/'Reference/Wrist-Upper-Round/WristUpperRound.brep'))
    obj = doc.getObject('WristUpperRound')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristUpperRound')
    if App.GuiUp:
        settings = {p:getattr(body.ViewObject, p) for p in
            ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']}
        materials = list(source.ViewObject.ShapeAppearance)
        centers = [face.CenterOfMass for face in source.Shape.Faces]
        appearance = [materials[min(range(len(centers)), key=lambda j:
            (centers[j]-face.CenterOfMass).Length)] if len(materials) > 1 else materials[0]
            for face in shape.Faces]
    obj.Shape, obj.Label = shape, 'Кисть — скругление R1,27 с открытым выходом слева'
    for name, kind, value in [('Source', 'App::PropertyLink', source),
            ('Radius', 'App::PropertyLength', RADIUS),
            ('ClosedLoop', 'App::PropertyBool', False),
            ('LeftRunout', 'App::PropertyString', report['left_runout']),
            ('BOPChecked', 'App::PropertyBool', True)]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Upper fillet')
        setattr(obj, name, value)
        obj.setEditorMode(name, 1)
    obj.recompute()
    body.Tip = obj
    body.recompute()
    if App.GuiUp:
        for view in [body.ViewObject, obj.ViewObject]:
            view.ShapeAppearance = appearance
            for name, value in settings.items():
                setattr(view, name, value)
        for old in body.Group:
            old.Visibility = old == obj
        body.Visibility = True
    if doc.getObject('WristContactPadTrim') is not None:
        from wrist_contact_pad_trim import apply_cached as apply_pad_trim
        apply_pad_trim(doc, root)
    return report
