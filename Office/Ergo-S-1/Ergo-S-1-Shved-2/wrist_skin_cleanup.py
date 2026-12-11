"""Join the wrist side skin and continue its front patch to the green datum.

All trimming stays on the native supports. Knot reduction removes the old
side seam with less than 0.001 mm change, checked before accepting the result.
"""
import FreeCAD as App
import Part
import numpy as np


def merge_side_surfaces(shape):
    original, front, extension = shape.Faces
    old = original.Surface
    ext = extension.Surface
    ext.increaseDegree(old.UDegree, old.VDegree)
    p = np.array([[tuple(v) for v in row] for row in old.getPoles()])[:, ::-1, :]
    w = np.array(old.getWeights())[:, ::-1]
    kn = np.array(old.getVKnots())
    kn = kn[0] + kn[-1] - kn[::-1]
    mu = old.getVMultiplicities()[::-1]

    def build(poles, weights, vknots, vmults):
        s = Part.BSplineSurface()
        s.buildFromPolesMultsKnots(
            [[App.Vector(*v) for v in row] for row in poles],
            old.getUMultiplicities(), vmults, old.getUKnots(), list(vknots),
            False, False, old.UDegree, old.VDegree, weights.tolist())
        return s

    rev = build(p, w, kn, mu)
    speed_a = rev.uIso(0).getD1(float(kn[-1]))[1].Length
    first, last = ext.getVKnots()[0], ext.getVKnots()[-1]
    assert len(ext.getVKnots()) == 2
    speed_b = ext.uIso(0).getD1(first)[1].Length
    extw = np.array(ext.getWeights())
    old_dw = old.VDegree / (kn[-1] - kn[-2]) * (w[0, -1] - w[0, -2]) / w[0, -1]
    lam = 1 / (extw[0, 1] / extw[0, 0] -
               old_dw * speed_b * (last - first) / (speed_a * old.VDegree))
    extw *= np.array([lam**j for j in range(ext.NbVPoles)])[None, :]
    reparam = Part.BSplineSurface()
    reparam.buildFromPolesMultsKnots(
        ext.getPoles(), ext.getUMultiplicities(), ext.getVMultiplicities(),
        ext.getUKnots(), ext.getVKnots(), False, False,
        ext.UDegree, ext.VDegree, extw.tolist())
    ext = reparam
    scale = ext.uIso(0).getD1(first)[1].Length / speed_a
    p2 = np.array([[tuple(v) for v in row] for row in ext.getPoles()])
    w2 = np.array(ext.getWeights())
    ratios = w[:, -1] / w2[:, 0]
    assert np.ptp(ratios) < 1e-10
    w2 *= ratios[0]
    assert np.max(np.linalg.norm(p[:, -1] - p2[:, 0], axis=1)) < 1e-7
    poles = np.concatenate([p, p2[:, 1:]], axis=1)
    weights = np.concatenate([w, w2[:, 1:]], axis=1)
    vknots = list(kn) + [float(kn[-1] + (k-first)*scale) for k in ext.getVKnots()[1:]]
    vmults = list(mu[:-1]) + [old.VDegree] + ext.getVMultiplicities()[1:]
    surface = build(poles, weights, vknots, vmults)
    for tol in [1e-8, 1e-7, 1e-6, 1e-5, .0001, .001]:
        trial = surface.copy()
        if trial.removeVKnot(len(kn), old.VDegree-1, tol):
            surface = trial
            break
    else:
        raise ValueError('Side seam could not be reduced within 0.001 mm')
    errors = []
    for u in np.linspace(0, 1, 21):
        for v in np.linspace(kn[0], kn[-1], 61):
            errors.append((surface.value(float(u), float(v)) - rev.value(float(u), float(v))).Length)
        for v in np.linspace(first, last, 21):
            errors.append((surface.value(float(u), float(kn[-1]+(v-first)*scale)) - ext.value(float(u), float(v))).Length)
    assert max(errors) < .001
    merged = surface.toShape()
    if merged.normalAt(.5, float(kn[0])).dot(original.normalAt(.5, old.getVKnots()[-1])) < 0:
        merged.reverse()
    result = Part.makeShell([merged, front])
    result.sewShape()
    result.check(True)
    return result


def _pcurve(face, edge):
    c, a, b = face.curveOnSurface(edge)
    return c.toBSpline(a, b)


def _join_curves(a, b):
    a, b = a.copy(), b.copy()
    # Orient both curves through their closest endpoints.
    _, reverse_a, reverse_b = min(
        ((a.value(a.FirstParameter if ra else a.LastParameter) -
          b.value(b.LastParameter if rb else b.FirstParameter)).x**2 +
         (a.value(a.FirstParameter if ra else a.LastParameter) -
          b.value(b.LastParameter if rb else b.FirstParameter)).y**2, ra, rb)
        for ra in [False, True] for rb in [False, True])
    if reverse_a:
        a.reverse()
    if reverse_b:
        b.reverse()
    assert a.join(b)
    for i in reversed(range(2, len(a.getKnots()))):
        if a.getMultiplicities()[i-1] >= a.Degree:
            for tol in [1e-12, 1e-11, 1e-10, 1e-9, 1e-8, 1e-7, 1e-6, 1e-5]:
                if a.removeKnot(i, a.Degree-1, tol):
                    break
    return a


def _face(support, edges, normal_reference):
    remaining = [e.copy() for e in edges]
    for e in remaining:
        e.fixTolerance(.005)
        if e.Orientation == 'Reversed':
            e.reverse()
    ordered = [remaining.pop(0)]
    tip = ordered[-1].valueAt(ordered[-1].LastParameter)
    while remaining:
        dist, j, rev = min(
            ((tip-e.valueAt(e.LastParameter if rev else e.FirstParameter)).Length, j, rev)
            for j, e in enumerate(remaining) for rev in [False, True])
        assert dist < .006, ('Disconnected wrist boundary', dist)
        e = remaining.pop(j)
        tip = e.valueAt(e.FirstParameter if rev else e.LastParameter)
        if rev:
            e.reverse()
        ordered.append(e)
    wire = Part.Wire(ordered)
    assert wire.isClosed()
    result = Part.Face(support, wire)
    result.fix(.001, .00001, .005)
    uv = normal_reference.Surface.parameter(normal_reference.CenterOfMass)
    if result.normalAt(*uv).dot(normal_reference.normalAt(*uv)) < 0:
        result.reverse()
    result.check(True)
    return result


def clean_main_border(main):
    """Remove the remaining vertex above the former side-skin seam."""
    border = _join_curves(_pcurve(main, main.Edges[2]), _pcurve(main, main.Edges[3]))
    edges = [e for i, e in enumerate(main.Edges) if i not in [2, 3]]
    edges.append(border.toShape(main.Surface))
    return _face(main.Surface, edges, main)


def _on_support(edge, support):
    # Construct the pcurve explicitly at tight precision. Letting MakeFace
    # project a section using the assembly's 0.005 mm sewing tolerance can
    # create an inconsistent 3D curve/pcurve pair on the warped front patch.
    points = []
    for p in edge.discretize(Number=601):
        points.append(App.Base.Vector2d(*support.parameter(p)))
    pc = Part.Geom2d.BSplineCurve2d()
    pc.approximate(Points=points, DegMin=3, DegMax=8,
                   Tolerance=1e-9, Continuity='C2')
    return pc.toShape(support)


def _curve_part(section, p, q):
    candidates = []
    for e in section.Edges:
        c = e.Curve.copy()
        a, b = c.parameter(p), c.parameter(q)
        err = (c.value(a)-p).Length + (c.value(b)-q).Length
        if min(a, b) < e.FirstParameter-1e-5 or max(a, b) > e.LastParameter+1e-5:
            err += 100
        candidates.append((err, c, a, b))
    err, c, a, b = min(candidates, key=lambda x:x[0])
    assert err < .005, ('Section did not reach endpoints', err)
    c.segment(min(a, b), max(a, b))
    if c.Degree == 1:
        smooth = Part.BSplineCurve()
        smooth.approximate(Points=c.getPoles(), DegMin=3, DegMax=8,
                           Tolerance=.00001, Continuity='C2')
        c = smooth
    if a > b:
        c.reverse()
    return c.toShape()


def extend_front_to_green(upper, source_cap, green):
    cap, main = upper.Faces
    support = cap.Surface
    sharp_section = support.toShape().section(main.Surface.toShape())
    points = [v.Point for v in sharp_section.section(green).Vertexes]
    assert points
    tip = min(points, key=lambda p:(p-App.Vector(1.3, 80.6, 25.3)).Length)
    old_tip = App.Vector(43., 80.5814679137305, 32.3549242388458)
    foot = source_cap.Edges[7].valueAt(source_cap.Edges[7].FirstParameter)
    n = green.normalAt(0, 0)
    assert abs(n.dot(foot-green.Vertexes[0].Point)) < 1e-6
    sharp = _on_support(_curve_part(sharp_section, tip, old_tip), support)
    left = _on_support(_curve_part(support.toShape().section(green), foot, tip), support)
    bottom = _join_curves(_pcurve(source_cap, source_cap.Edges[7]),
                          _pcurve(source_cap, source_cap.Edges[0])).toShape(support)
    edges = [e for i, e in enumerate(cap.Edges) if i not in [0, 1, 7]]
    extended = _face(support, edges+[sharp, left, bottom], cap)
    assert extended.Area > cap.Area
    main = clean_main_border(main)
    fused = extended.fuse(main, .005)
    result = Part.makeShell(fused.Faces)
    assert len(result.Faces) == 2 and len(result.Shells) == 1
    result.check(True)
    return result, dict(front_original_area_mm2=cap.Area, front_area_mm2=extended.Area,
                        green_tip=list(tip), green_foot=list(foot),
                        green_border_max_error_mm=max(abs(n.dot(p-green.Vertexes[0].Point))
                           for p in left.discretize(Number=301)),
                        old_main_side_vertex_removed=True)


def continue_side_to_front(side, target, green, extent=8.):
    """Continue the rounded side skin and trim it at the front support.

    Translate its terminal profile without rotating it. A one millimetre C2
    guide transition settles the 0.23 degree outward tangent component into
    the green plane, keeping the continuation inside the target's boundary.
    Concatenating the supports removes the artificial extrusion seam.
    """
    original, front = side.Faces
    old = original.Surface
    u0, u1, v0, v1 = old.bounds()
    profile = old.vIso(v1)
    direction = old.uIso(u0).getD1(v1)[1]
    direction.normalize()
    n = green.normalAt(0, 0)
    normal_speed = n.dot(direction)
    parallel = direction - n*normal_speed
    transition = 1.
    assert extent > transition
    poles = [App.Vector(), direction*(transition/3),
             parallel*(2*transition/3)+n*(normal_speed*transition/3),
             parallel*transition+n*(normal_speed*transition/3)]
    guide = Part.BSplineCurve()
    guide.buildFromPolesMultsKnots(poles, [4, 4], [0., transition], False, 3)
    tail = Part.BSplineCurve()
    tail.buildFromPolesMultsKnots(
        [poles[-1], parallel*extent+n*(normal_speed*transition/3)],
        [2, 2], [transition, extent], False, 1)
    assert guide.join(tail)
    for i in reversed(range(2, len(guide.getKnots()))):
        assert any(guide.removeKnot(i, 1, tol) for tol in [1e-10, 1e-9, 1e-8])
    extension = Part.BSplineSurface()
    extension.buildFromPolesMultsKnots(
        [[p+o for p in guide.getPoles()] for o in profile.getPoles()],
        profile.getMultiplicities(), guide.getMultiplicities(),
        profile.getKnots(), guide.getKnots(), False, False,
        profile.Degree, guide.Degree,
        [[u*v for v in guide.getWeights()] for u in profile.getWeights()])
    extension.increaseDegree(old.UDegree, old.VDegree)
    p = np.array([[tuple(v) for v in row] for row in old.getPoles()])
    w = np.array(old.getWeights())
    kn, mu = old.getVKnots(), old.getVMultiplicities()
    p2 = np.array([[tuple(v) for v in row] for row in extension.getPoles()])
    w2 = np.array(extension.getWeights())
    assert max(np.ptp(w2, axis=1)) < 1e-10
    ratios = w[:, -1]/w2[:, 0]
    assert np.ptp(ratios) < 1e-10
    w2 *= ratios[0]
    assert np.max(np.linalg.norm(p[:, -1]-p2[:, 0], axis=1)) < 1e-7
    scale = extension.uIso(u0).getD1(0)[1].Length / old.uIso(u0).getD1(v1)[1].Length
    poles = np.concatenate([p, p2[:, 1:]], axis=1)
    weights = np.concatenate([w, w2[:, 1:]], axis=1)
    vknots = list(kn)+[float(v1+k*scale) for k in extension.getVKnots()[1:]]
    vmults = list(mu[:-1])+[old.VDegree]+extension.getVMultiplicities()[1:]
    support = Part.BSplineSurface()
    support.buildFromPolesMultsKnots(
        [[App.Vector(*v) for v in row] for row in poles],
        old.getUMultiplicities(), vmults, old.getUKnots(), vknots,
        False, False, old.UDegree, old.VDegree, weights.tolist())
    for tol in [1e-9, 1e-8, 1e-7, 1e-6, .00001, .0001, .001]:
        trial = support.copy()
        if trial.removeVKnot(len(kn), old.VDegree-1, tol):
            support = trial
            break
    else:
        raise ValueError('Unable to join side continuation smoothly')
    deviation = max(
        (support.value(float(u), float(v))-old.value(float(u), float(v))).Length
        for u in np.linspace(u0, u1, 31) for v in np.linspace(v0, v1, 101))
    assert deviation < .001
    whole = support.toShape()
    if whole.normalAt(.5, v0).dot(original.normalAt(.5, v0)) < 0:
        whole.reverse()
    whole.check(True)
    _, mapping = whole.generalFuse([target], .00001)
    reference = Part.Vertex(support.value(.5, (v0+v1)/2))
    pieces = [f for shape in mapping[0] for f in shape.Faces]
    trimmed = min(pieces, key=lambda f:f.distToShape(reference)[0])
    assert trimmed.Area > original.Area
    trimmed.check(True)
    contact = [(max(target.distToShape(Part.Vertex(p))[0]
                    for p in e.discretize(Number=101)), e) for e in trimmed.Edges]
    error, boundary = min(contact, key=lambda pair:pair[0])
    assert error < .00001
    result = Part.makeShell([trimmed, front])
    result.sewShape()
    result.check(True)
    assert len(result.Faces) == 2
    return result, dict(side_continued_to_front=True,
                        side_original_surface_deviation_mm=deviation,
                        side_front_contact_max_gap_mm=error,
                        side_front_contact_edge_length_mm=boundary.Length,
                        side_added_area_mm2=trimmed.Area-original.Area)


def trim_front_at_side(upper, side):
    """Discard the small outer front-skin flap beyond the side contact."""
    cap, main = upper.Faces
    _, mapping = cap.generalFuse([side.Faces[0]], .00001)
    pieces = [f for shape in mapping[0] for f in shape.Faces]
    assert len(pieces) == 2
    kept = max(pieces, key=lambda f:f.Area)
    removed = cap.Area-kept.Area
    assert 0 < removed < cap.Area*.05
    kept.check(True)
    result = Part.makeShell(kept.fuse(main, .005).Faces)
    assert len(result.Faces) == 2 and len(result.Shells) == 1
    result.check(True)
    joint = Part.makeShell(result.fuse(side, .005).Faces)
    assert len(joint.Faces) == 4 and len(joint.Shells) == 1
    joint.check(True)
    return result, dict(front_trimmed_at_side=True,
                        front_trimmed_area_mm2=kept.Area,
                        front_removed_flap_area_mm2=removed,
                        front_side_joint_checked=True)
