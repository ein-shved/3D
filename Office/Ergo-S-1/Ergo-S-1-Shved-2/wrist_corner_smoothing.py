"""Retrim the C1 upper/lower panels at their smooth native intersection.

The former split contour had an artificial five-degree tangent jump. Both
support surfaces remain unchanged; only their common trimming curve is rebuilt.
"""
import FreeCAD as App
import Part

TARGET = App.Vector(9.40407835779535, 101.565427094657, 16.7537135628909)
LOWER = 'WristLowerSideRedTrim'
UPPER = 'WristUpperClosedToRed'


def near_vertex(edge, point, tolerance=.003):
    return min((v.Point-point).Length for v in edge.Vertexes) < tolerance


def endpoints(edge):
    try:
        return edge.valueAt(edge.FirstParameter), edge.valueAt(edge.LastParameter)
    except Exception:
        return edge.Vertexes[0].Point, edge.Vertexes[-1].Point


def face_on_support(original, edges):
    remaining = [e.copy() for e in edges]
    ordered = []
    tip = endpoints(remaining[0])[0]
    while remaining:
        distance, i, reverse = min(
            ((endpoints(e)[1 if reverse else 0]-tip).Length, i, reverse)
            for i, e in enumerate(remaining) for reverse in [False, True])
        assert distance < .006
        edge = remaining.pop(i)
        tip = endpoints(edge)[0 if reverse else 1]
        if reverse:
            edge.reverse()
        ordered.append(edge)
    wire = Part.Wire(ordered)
    assert wire.isClosed()
    face = Part.Face(original.Surface, wire)
    face.fix(.00001, .000001, .002)
    uv = original.Surface.parameter(original.CenterOfMass)
    if face.normalAt(*uv).dot(original.normalAt(*uv)) < 0:
        face.reverse()
    # The new section has a measured fit finer than the existing assembly
    # tolerance. Sewing later recomputes each shared edge's actual tolerance.
    face.fixTolerance(.006)
    face.fixTolerance(1e-7, Part.Face)
    face.check(True)
    return face


def smooth_sources(shapes):
    lower = shapes[LOWER].Faces[0]
    upper = shapes[UPPER].Faces[0]
    old_lower = [e for e in lower.Edges if near_vertex(e, TARGET)]
    old_upper = [e for e in upper.Edges if near_vertex(e, TARGET)]
    assert len(old_lower) == len(old_upper) == 2
    ends = [v.Point for e in old_lower for v in e.Vertexes
            if (v.Point-TARGET).Length > .01]
    start, finish = sorted(ends, key=lambda p:p.x)
    section = lower.Surface.toShape().section(upper.Surface.toShape())
    candidates = []
    for edge in section.Edges:
        curve = edge.Curve.copy()
        a = curve.parameter(start)
        b = curve.parameter(finish)
        # A section may split one global polyline into multiple edges. Use
        # the whole underlying curve, retaining its exact terminal endpoint.
        if (curve.value(curve.LastParameter)-finish).Length < .005:
            b = curve.LastParameter
        error = ((curve.value(a)-start).Length+
                 (curve.value(b)-finish).Length)
        candidates.append((error, curve, a, b))
    error, curve, a, b = min(candidates, key=lambda value:value[0])
    assert error < .01
    curve.segment(min(a, b), max(a, b))
    if a > b:
        curve.reverse()
    smooth = Part.BSplineCurve()
    smooth.approximate(Points=curve.discretize(Number=1601),
                       DegMin=3, DegMax=8, Tolerance=.0001, Continuity='C2')
    smooth.setPole(1, start)
    smooth.setPole(smooth.NbPoles, finish)
    seam = smooth.toShape()
    seam.fixTolerance(.006)
    seam.check(True)
    fixed_lower = [e for e in lower.Edges
                   if not any(e.isSame(old) for old in old_lower)]
    fixed_upper = [e for e in upper.Edges
                   if not any(e.isSame(old) for old in old_upper)]
    # The original upper wire includes the little rounded corner in the
    # short edge. Reuse that unchanged corner from the lower neighbour.
    upper_ends = [v.Point for e in old_upper for v in e.Vertexes
                  if (v.Point-TARGET).Length > .01]
    outer = min(upper_ends, key=lambda p:p.x)
    extra = []
    if (outer-start).Length > .006:
        arcs = [e for face in shapes[LOWER].Faces[1:] for e in face.Edges
                if near_vertex(e, outer) and near_vertex(e, start)]
        assert arcs
        extra.append(min(arcs, key=lambda e:e.Length).copy())
    new_lower = face_on_support(lower, fixed_lower+[seam])
    new_upper = face_on_support(upper, fixed_upper+extra+[seam])
    changed = {
        LOWER:Part.makeShell([new_lower]+shapes[LOWER].Faces[1:]),
        UPPER:Part.makeShell([new_upper]+shapes[UPPER].Faces[1:])}
    for shape in changed.values():
        shape.sewShape()
        shape.check(True)
    report = dict(removed_vertex=list(TARGET), old_tangent_jump_deg=5.0312980479,
                  new_curve_continuity=smooth.Continuity,
                  new_curve_length_mm=seam.Length,
                  supports_unchanged=True, fitting_tolerance_mm=.0001,
                  source_features=[LOWER, UPPER])
    return changed, seam, report
