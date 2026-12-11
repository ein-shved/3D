"""Continue the lower wrist skin around the front perimeter to the side rim."""
import FreeCAD as App
import Part
from wrist_skin_cleanup import _face, _pcurve, _curve_part


def _bottom_plane(base, offset):
    n = base.normalAt(0, 0)
    origin = base.Vertexes[0].Point+n*offset
    u = n.cross(App.Vector(1, 0, 0))
    u.normalize()
    v = n.cross(u)
    v.normalize()
    points = [origin+u*x+v*y for x, y in
              [(-300, -300), (300, -300), (300, 300), (-300, 300)]]
    return Part.Face(Part.makePolygon(points+[points[0]]))


def _clean_sources(original, rounded, bottom):
    # Regenerate the pcurves on the unchanged native support. The hidden
    # pre-red-plane source retains unused C0 knots in its old 3D edge curves.
    native = _face(original.Surface,
                   [_pcurve(original, e).toShape(original.Surface)
                    for e in original.Edges], original)
    # The historical corner sweep used a polyline section as its guide.
    # Replace that representation with a smooth curve before reusing it.
    s = rounded.Surface
    a, b, c, d = rounded.ParameterRange
    path = s.vIso(c)
    path.segment(a, min(b+10, path.LastParameter))
    guide = Part.BSplineCurve()
    guide.approximate(Points=path.getPoles(), DegMin=3, DegMax=8,
                      Tolerance=1e-6, Continuity='C2')
    guide.translate(path.value(a)-guide.value(guide.FirstParameter))
    contour = s.uIso(a)
    contour.segment(c, d)
    anchor = path.value(a)
    support = Part.BSplineSurface()
    support.buildFromPolesMultsKnots(
        [[p+o-anchor for o in contour.getPoles()] for p in guide.getPoles()],
        guide.getMultiplicities(), contour.getMultiplicities(),
        guide.getKnots(), contour.getKnots(), False, False,
        guide.Degree, contour.Degree,
        [[u*v for v in contour.getWeights()] for u in guide.getWeights()])
    shape = support.toShape().cut(bottom.extrude(bottom.normalAt(0, 0)*-500))
    assert len(shape.Faces) == 1
    corner = shape.Faces[0]
    if corner.normalAt(*support.parameter(corner.CenterOfMass)).dot(
            rounded.normalAt(*s.parameter(rounded.CenterOfMass))) < 0:
        corner.reverse()
    corner.check(True)
    return native, corner


def _boundary_curve(edge, start, end):
    points = edge.discretize(Number=301)
    if (points[0]-start).Length > (points[-1]-start).Length:
        points.reverse()
    c = Part.BSplineCurve()
    c.approximate(Points=points, DegMin=3, DegMax=5,
                  Tolerance=1e-5, Continuity='C2')
    c.setPole(1, start)
    c.setPole(c.NbPoles, end)
    knots = c.getKnots()
    c.setKnots([(k-knots[0])/(knots[-1]-knots[0]) for k in knots])
    return c


def _match(a, b):
    degree = max(a.Degree, b.Degree)
    a.increaseDegree(degree)
    b.increaseDegree(degree)
    knots = {}
    for curve in [a, b]:
        for k, m in zip(curve.getKnots(), curve.getMultiplicities()):
            key = next((x for x in knots if abs(x-k) < 1e-10), k)
            knots[key] = max(knots.get(key, 0), m)
    for curve in [a, b]:
        for k, m in sorted(knots.items()):
            current = next((mm for kk, mm in
                            zip(curve.getKnots(), curve.getMultiplicities())
                            if abs(kk-k) < 1e-10), 0)
            if m > current:
                curve.insertKnot(k, m-current, 1e-10)
    assert a.NbPoles == b.NbPoles
    return a, b


def _greville(curve):
    knots = [x for x, m in zip(curve.getKnots(), curve.getMultiplicities())
             for _ in range(m)]
    return [sum(knots[i+1:i+curve.Degree+1])/curve.Degree
            for i in range(curve.NbPoles)]


def _coons(top, bottom, end, side, A, B, C, D):
    c0, c1 = _match(_boundary_curve(top, A, B), _boundary_curve(bottom, D, C))
    d0, d1 = _match(_boundary_curve(end, A, D), _boundary_curve(side, B, C))
    # Coons blending in a common spline basis retains the four boundaries.
    # A pure green-plane patch would intersect the almost planar side rim.
    rows = []
    for i, u in enumerate(_greville(c0)):
        row = []
        for j, v in enumerate(_greville(d0)):
            bilinear = (A*((1-u)*(1-v))+B*(u*(1-v))+
                        D*((1-u)*v)+C*(u*v))
            row.append(c0.getPole(i+1)*(1-v)+c1.getPole(i+1)*v+
                       d0.getPole(j+1)*(1-u)+d1.getPole(j+1)*u-bilinear)
        rows.append(row)
    support = Part.BSplineSurface()
    support.buildFromPolesMultsKnots(
        rows, c0.getMultiplicities(), d0.getMultiplicities(),
        c0.getKnots(), d0.getKnots(), False, False, c0.Degree, d0.Degree)
    return support.toShape()


def compute_lower_perimeter(original, rounded, upper, side, green, base, offset=.325):
    bottom = _bottom_plane(base, offset)
    native, corner = _clean_sources(original, rounded, bottom)
    side_face = side.Faces[0]
    # The lower longitudinal boundary of the rounded side is U=1.
    side_bottom = min(side_face.Edges, key=lambda e:max(
        abs(side_face.Surface.parameter(p)[0]-1.)
        for p in e.discretize(Number=21)))
    crossings = side_bottom.section(bottom).Vertexes
    assert len(crossings) == 1
    C = crossings[0].Point
    n, origin = base.normalAt(0, 0), base.Vertexes[0].Point
    B = max([v.Point for v in side_bottom.Vertexes], key=lambda p:n.dot(p-origin))
    gnormal, gorigin = green.normalAt(0, 0), green.Vertexes[0].Point
    end = min(corner.Edges, key=lambda e:max(
        abs(gnormal.dot(p-gorigin)) for p in e.discretize(Number=51)))
    A, D = sorted([end.valueAt(end.FirstParameter), end.valueAt(end.LastParameter)],
                  key=lambda p:n.dot(p-origin), reverse=True)
    def endpoint_error(edge):
        p, q = edge.valueAt(edge.FirstParameter), edge.valueAt(edge.LastParameter)
        return min((p-A).Length+(q-B).Length, (q-A).Length+(p-B).Length)
    top = min(upper.Faces[0].Edges, key=endpoint_error)
    assert endpoint_error(top) < .006
    boundary = _curve_part(Part.makeCompound([side_bottom]), C, B)
    wall = _coons(top, Part.makeLine(D, C), end, boundary, A, B, C, D)
    if wall.normalAt(.5, .5).dot(gnormal) < 0:
        wall.reverse()
    wall.check(True)
    result = Part.makeShell(native.fuse(corner, .005).fuse(wall, .00001).Faces)
    assert len(result.Faces) == 3
    result.check(True)
    joint = result.fuse(side, .00001)
    assert len(joint.Faces) == 5
    joint.check(True)
    errors = []
    for f in result.Faces:
        for edge in f.Edges:
            error = max(abs(n.dot(p-origin)-offset) for p in edge.discretize(Number=51))
            if error < .001:
                errors.append(error)
    assert len(errors) >= 4 and max(errors) < .00001
    return result, dict(lower_perimeter_extended=True, lower_face_count=3,
                        bottom_plane_offset_mm=offset,
                        bottom_plane_max_error_mm=max(errors),
                        side_bottom_termination=list(C),
                        native_lower_support_preserved=True,
                        historical_polyline_guide_smoothed=True,
                        lower_side_joint_bop_checked=True)
