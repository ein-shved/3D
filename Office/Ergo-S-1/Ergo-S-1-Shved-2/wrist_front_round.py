"""Round the wrist perimeter with one surface using its tangent and normal frames."""
import math
import numpy as np
import FreeCAD as App
import Part


def build_round(main, side, settings):
    profile = side.Edges[settings['profile_edge']-1]
    radius = profile.Curve.Radius
    angle = profile.LastParameter-profile.FirstParameter
    ca, sa, th = math.cos(angle), math.sin(angle), math.tan(angle/2)
    start = profile.valueAt(profile.FirstParameter)
    np0 = (start-profile.Curve.Center)/radius
    dp0 = profile.tangentAt(profile.FirstParameter)
    current = start
    curves = []
    for i in settings['spine_edges']:
        edge = main.Edges[i-1]
        c = edge.Curve.copy()
        c.segment(edge.FirstParameter, edge.LastParameter)
        if (c.value(c.FirstParameter)-current).Length > (c.value(c.LastParameter)-current).Length:
            c.reverse()
        current = c.value(c.LastParameter)
        curves.append(c)
    curve = curves[0]
    for c in curves[1:]:
        assert curve.join(c)
    target = App.Vector(*settings['end_point'])
    end_error = (curve.value(curve.LastParameter)-target).Length
    assert end_error < 1e-4
    assert (curve.value(curve.FirstParameter)-start).Length < 1e-5
    degree = curve.Degree
    assert degree >= 4
    for knot in curve.getKnots()[1:-1]:
        curve.insertKnot(knot, degree, 1e-12)
    knots = curve.getKnots()
    poles = np.array([tuple(p) for p in curve.getPoles()])
    weights = np.array(curve.getWeights())
    edge = curve.toShape()
    begin, finish = knots[0], knots[-1]
    blend_end = begin+(finish-begin)*.12

    def base_frame(t):
        p = curve.value(t)
        tangent = edge.tangentAt(t)
        n = main.normalAt(*main.Surface.parameter(p))
        if n.dot(np0)<0: n=-n
        d = tangent.cross(n)
        d.normalize()
        n = d.cross(tangent)
        n.normalize()
        return p, n, d, tangent

    _, n0, d0, t0 = base_frame(begin)
    basis0 = np.array([tuple(n0), tuple(d0), tuple(t0)]).T
    rotation = basis0.T@np.array([tuple(np0), tuple(dp0), tuple(np0.cross(dp0))]).T
    assert np.linalg.norm(rotation-np.eye(3)) < .01

    def offsets(t):
        p, n, d, tangent = base_frame(t)
        basis = np.array([tuple(n), tuple(d), tuple(tangent)]).T
        fraction = min(1., max(0., (t-begin)/(blend_end-begin)))
        weight = 1-3*fraction*fraction+2*fraction**3
        matrix = np.eye(3)+(rotation-np.eye(3))*weight
        nn = basis@matrix[:, 0]
        nn /= np.linalg.norm(nn)
        dd = basis@matrix[:, 1]
        dd -= nn*np.dot(nn, dd)
        dd /= np.linalg.norm(dd)
        return np.array([radius*th*dd, radius*((ca-1)*nn+sa*dd)])

    def bernstein(t):
        return np.array([math.comb(degree, j)*t**j*(1-t)**(degree-j) for j in range(degree+1)])

    rows = [[], [], []]
    outweights = []
    errors = []
    for span, (a, b) in enumerate(zip(knots, knots[1:])):
        index = span*degree
        p = poles[index:index+degree+1]
        w = weights[index:index+degree+1]
        h = (b-a)*1e-3
        oa, ob = offsets(a), offsets(b)
        da = (-25*oa+48*offsets(a+h)-36*offsets(a+2*h)+16*offsets(a+3*h)-3*offsets(a+4*h))/(12*h)
        db = (25*ob-48*offsets(b-h)+36*offsets(b-2*h)-16*offsets(b-3*h)+3*offsets(b-4*h))/(12*h)
        controls = np.zeros((2, degree+1, 3))
        controls[:, 0] = oa
        controls[:, 1] = oa+da*((b-a)/degree)*(w[0]/w[1])
        controls[:, -1] = ob
        controls[:, -2] = ob-db*((b-a)/degree)*(w[-1]/w[-2])
        samples = np.linspace(0, 1, max(40, 4*degree))
        design = np.array([bernstein(t)*w/np.dot(bernstein(t), w) for t in samples])
        values = np.array([offsets(a+t*(b-a)) for t in samples])
        fixed = [0, 1, degree-1, degree]
        free = list(range(2, degree-1))
        for r in range(2):
            residual = values[:, r]-design[:, fixed]@controls[r, fixed]
            controls[r, free] = np.linalg.lstsq(design[:, free], residual, rcond=None)[0]
            errors.append(np.max(np.linalg.norm(design@controls[r]-values[:, r], axis=1)))
        first = 0 if span == 0 else 1
        rows[0].extend(p[first:])
        rows[1].extend((p+controls[0])[first:])
        rows[2].extend((p+controls[1])[first:])
        outweights.extend(w[first:])
    surface = Part.BSplineSurface()
    data = [[App.Vector(*point) for point in row] for row in rows]
    weighted = [[weight*scale for weight in outweights] for scale in [1., math.cos(angle/2), 1.]]
    surface.buildFromPolesMultsKnots(data, [3, 3], [degree+1]+[degree]*(len(knots)-2)+[degree+1],
                                    [0., 1.], knots, False, False, 2, degree, weighted)
    result = surface.toShape()
    assert result.isValid() and len(result.Faces) == 1
    assert max(errors) < 1e-5
    midpoint = profile.valueAt((profile.FirstParameter+profile.LastParameter)*.5)
    nside = side.normalAt(*side.Surface.parameter(midpoint))
    nsweep = result.normalAt(*result.Surface.parameter(midpoint))
    if nside.dot(nsweep) < 0:
        result.reverse()
    joint_angles = []
    for i, knot in enumerate(knots[1:-1], 1):
        h = min(knot-knots[i-1], knots[i+1]-knot)*1e-7
        for u in np.linspace(.05, .95, 9):
            a = result.normalAt(float(u), knot-h)
            b = result.normalAt(float(u), knot+h)
            joint_angles.append(math.degrees(math.acos(min(1., abs(a.dot(b))))))
    assert max(joint_angles) < .01
    upper_angles = []
    upper_gaps = []
    radius_errors = []
    for t in np.linspace(begin, finish, 150):
        t = float(t)
        point = surface.value(0, t)
        uv = main.Surface.parameter(point)
        upper_gaps.append((main.Surface.value(*uv)-point).Length)
        a = main.normalAt(*uv)
        b = result.normalAt(0, t)
        upper_angles.append(math.degrees(math.acos(min(1., abs(a.dot(b))))))
        circle = Part.Arc(point, surface.value(.5, t), surface.value(1, t)).toShape().Curve
        radius_errors.append(abs(circle.Radius-radius))
    assert max(upper_angles) < .01
    assert max(upper_gaps) < 1e-4
    assert max(radius_errors) < 1e-5
    contact_lengths = []
    for number in settings['spine_edges']:
        source = main.Edges[number-1]
        contact_length = sum(source.common(edge).Length for edge in result.Edges)
        assert abs(contact_length-source.Length) < 1e-5
        contact_lengths.append(contact_length)
    start_contact = sum(profile.common(edge).Length for edge in result.Edges)
    assert abs(start_contact-profile.Length) < 1e-5
    start_angles = []
    for point in profile.discretize(Number=7)[1:-1]:
        a = side.normalAt(*side.Surface.parameter(point))
        b = result.normalAt(*result.Surface.parameter(point))
        start_angles.append(math.degrees(math.acos(min(1., abs(a.dot(b))))))
    # The imported side approximates the exact circular profile; keep its
    # original geometry and its native approximation at the attachment.
    assert max(start_angles) < .5
    combined = Part.makeShell([side, result])
    combined.sewShape()
    assert combined.isValid() and len(combined.Faces) == 2 and len(combined.Shells) == 1
    assert not combined.Solids
    report = {
        'method': 'single rational surface from the perimeter tangent/normal frame',
        'profile_radius_mm': radius,
        'profile_arc_angle_deg': math.degrees(angle),
        'normal_depth_from_upper_tangent_mm': radius*(1-math.cos(angle)),
        'spine_length_mm': sum(contact_lengths),
        'new_face_count': 1,
        'combined_side_face_count': 2,
        'upper_contact_length_mm': sum(contact_lengths),
        'maximum_upper_gap_mm': max(upper_gaps),
        'maximum_upper_tangent_angle_deg': max(upper_angles),
        'maximum_internal_tangent_angle_deg': max(joint_angles),
        'maximum_profile_radius_error_mm': max(radius_errors),
        'maximum_frame_fit_error_mm': float(max(errors)),
        'original_side_start_angle_deg': max(start_angles),
        'original_side_preserved': True,
        'selected_end_point': list(target),
        'end_point_deviation_mm': end_error,
        'shell_valid': True,
    }
    return combined, report
