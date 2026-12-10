"""Bounded wrist transition: tangent round, gradual square side joint."""
import json
import math
import numpy as np
import FreeCAD as App
import Part
from pathlib import Path


def make_transition(shapes, cross_tangent_scale=.5, corner_only=False):
    namespace = {}
    helper = Path(__file__).with_name('wrist_side_transition.py')
    exec(compile(helper.read_text(), str(helper), 'exec'), namespace)
    hermite = namespace['hermite']
    interpolation_matrix = namespace['interpolation_matrix']
    side, upper, cap, lower, continuation, plane = shapes
    left = [side.Edges[1], continuation.Edges[0]]
    right = [cap.Edges[5], cap.Edges[6]]
    if corner_only:
        left, right = left[:1], right[:1]
    top = upper.Edges[7]
    bottom = lower.Edges[3]
    if corner_only:
        bottom = Part.makeLine(left[0].valueAt(left[0].LastParameter),
                               right[0].valueAt(right[0].LastParameter))
    n = np.array(tuple(plane.Faces[0].normalAt(0, 0)))
    h = float(n @ np.array(tuple(plane.Vertexes[0].Point)))
    llen = sum(e.Length for e in left)
    rlen = sum(e.Length for e in right)
    split_l, split_r = left[0].Length / llen, right[0].Length / rlen
    u = np.unique(np.r_[np.linspace(0, 1, 37), .0001, .0005, .001, .002, .005, .01, .02, .98, .99, .995, .998, .999, .9995, .9999])
    v = np.unique(np.r_[np.linspace(0, 1, 151), split_l, split_r,
                        split_r + np.linspace(-.25, .35, 301)/rlen,
                        [s + sign * d / rlen for s in [split_l, split_r]
                         for sign in [-1, 1]
                         for d in [.0005, .001, .002, .005, .01, .02, .05, .1, .2, .4, .8]
                         if 0 < s + sign * d / rlen < 1]])
    nu, nv = len(u), len(v)
    if corner_only:
        u = np.unique(np.r_[np.linspace(0, 1, 33), .001, .005, .01, .02, .98, .99, .995, .999])
        v = np.unique(np.r_[np.linspace(0, 1, 81), .001, .005, .995, .999])
        nu, nv = len(u), len(v)

    def chain(edges, support, values, total, split):
        points, tangents, normals = [], [], []
        for value in values:
            which = 0 if value <= split else 1
            edge = edges[which]
            length = min(edge.Length, max(0., value * total - (edges[0].Length if which else 0.)))
            t = edge.getParameterByLength(length)
            p = edge.valueAt(t)
            direction = edge.tangentAt(t)
            direction.normalize()
            points.append(tuple(p))
            tangents.append(tuple(direction * total))
            if support[which] is None:
                normals.append(n)
            else:
                face = support[which]
                uv = face.Surface.parameter(p)
                normals.append(tuple(face.normalAt(*uv)))
        return np.array(points), np.array(tangents), np.array(normals)

    L, Lp, Ln = chain(left, [side.Faces[0], None], v, llen, split_l)
    R, Rp, Rn = chain(right, [cap.Faces[0], cap.Faces[0]], v, rlen, split_r)
    T, Tp, Tn = [], [], []
    B, Bp = [], []
    target_parameter = bottom.getParameterByLength(bottom.Length * .5)
    end_parameter = bottom.FirstParameter
    span = end_parameter - target_parameter
    if corner_only:
        target_parameter, end_parameter = bottom.FirstParameter, bottom.LastParameter
        span = end_parameter-target_parameter
    for value in u:
        parameter = top.FirstParameter + value * (top.LastParameter - top.FirstParameter)
        p, tangent = top.Curve.getD1(float(parameter))
        uv = upper.Faces[0].Surface.parameter(p)
        T.append(tuple(p)); Tp.append(tuple(tangent * (top.LastParameter - top.FirstParameter)))
        Tn.append(tuple(upper.Faces[0].normalAt(*uv)))
        p, tangent = bottom.Curve.getD1(float(target_parameter + span * value))
        B.append(tuple(p)); Bp.append(tuple(tangent * span))
    T, Tp, Tn, B, Bp = map(np.array, [T, Tp, Tn, B, Bp])
    for values, derivatives, p0, p1 in [(T, Tp, L[0], R[0]), (B, Bp, L[-1], R[-1])]:
        d0, d1 = p0 - values[0], p1 - values[-1]
        values += (1-u)[:, None] * d0 + u[:, None] * d1
        derivatives += d1 - d0

    def field(values, normals, parameters, start, end):
        projected = values - normals * np.sum(values * normals, axis=1)[:, None]
        h0 = 2*parameters**3 - 3*parameters**2 + 1
        values = values + h0[:, None]*(start-projected[0]) + (1-h0)[:, None]*(end-projected[-1])
        projected = values - normals*np.sum(values*normals, axis=1)[:, None]
        projected[0], projected[-1] = start, end
        return projected

    chord = R-L
    if corner_only:
        # Follow the round initially; let its last portion blend into the flat
        # wall instead of enforcing tangency to the cap at the square joint.
        weight = np.clip((v-.60)/.40, 0., 1.)
        weight = weight**3*(10+weight*(-15+6*weight))
        Rn = (1-weight)[:, None]*Rn+weight[:, None]*n
        Rn /= np.linalg.norm(Rn, axis=1)[:, None]
    DL = field(chord, Ln, v, Tp[0], Bp[0])
    DR = field(chord, Rn, v, Tp[-1], Bp[-1])
    tangent = Rp / np.linalg.norm(Rp, axis=1)[:, None]
    transverse = np.cross(tangent, Rn)
    transverse /= np.linalg.norm(transverse, axis=1)[:, None]
    if np.dot(transverse[0], DR[0]) < 0:
        transverse = -transverse
    alpha = np.sum(DR*transverse, axis=1)
    DR += (np.maximum(alpha, .15)-alpha)[:, None]*transverse
    square = Rn - tangent * np.sum(Rn*tangent, axis=1)[:, None]
    square /= np.linalg.norm(square, axis=1)[:, None]
    square *= np.where(square@n < 0, -1., 1.)[:, None]
    square *= np.maximum(np.linalg.norm(chord, axis=1), 1.)[:, None]
    def smoothstep(x):
        x = np.clip(x, 0., 1.)
        return x*x*x*(10+x*(-15+6*x))
    weight = smoothstep((v-split_r)*rlen/3.)
    if corner_only:
        weight = np.zeros_like(v)
    DR = (1-weight)[:, None]*DR + weight[:, None]*square
    # At the last corner the two boundary curves themselves fix the plane.
    terminal = smoothstep((v-(1-.8/rlen))*rlen/.8)
    if corner_only:
        terminal = np.zeros_like(v)
    DR = (1-terminal)[:, None]*DR + terminal[:, None]*Bp[-1]
    DR[0], DR[-1] = Tp[-1], Bp[-1]
    # Boundary directions set G1 and the square joint. Their magnitudes are
    # independent shape controls: full chord speeds fold this narrow strip.
    # Shorter handles retain all boundary tangent planes and prevent that fold.
    assert 0 < cross_tangent_scale <= .75
    envelope = 1-np.exp(-(v/.05)**2)-np.exp(-((1-v)/.05)**2)
    scale = 1+(cross_tangent_scale-1)*envelope
    DL *= scale[:, None]
    DR *= scale[:, None]
    DT = field(B-T, Tn, u, Lp[0], Rp[0])
    DB = (1-u)[:, None]*Lp[-1] + u[:, None]*Rp[-1]
    DB -= (DB@n)[:, None]*n
    DLp, DRp = (np.gradient(a, v, axis=0, edge_order=2) for a in [DL, DR])
    DTp, DBp = (np.gradient(a, u, axis=0, edge_order=2) for a in [DT, DB])
    hu, hv = [np.array([hermite(float(x)) for x in values]) for values in [u, v]]
    lr = (hu[:, 0, None, None]*L[None, :, :] + hu[:, 1, None, None]*R[None, :, :]
          + hu[:, 2, None, None]*DL[None, :, :] + hu[:, 3, None, None]*DR[None, :, :])
    values = lr + (T-lr[:, 0])[:, None, :]*hv[None, :, 0, None] + (B-lr[:, -1])[:, None, :]*hv[None, :, 1, None]
    deriv0 = hu[:, 0, None]*Lp[0]+hu[:, 1, None]*Rp[0]+hu[:, 2, None]*DLp[0]+hu[:, 3, None]*DRp[0]
    deriv1 = hu[:, 0, None]*Lp[-1]+hu[:, 1, None]*Rp[-1]+hu[:, 2, None]*DLp[-1]+hu[:, 3, None]*DRp[-1]
    a = (u*(1-u))**2
    wt = np.divide(a[:, None], a[:, None]+v[None, :]**2, out=np.zeros((nu, nv)), where=(a[:, None]+v[None, :]**2)>0)
    wb = np.divide(a[:, None], a[:, None]+(1-v[None, :])**2, out=np.zeros((nu, nv)), where=(a[:, None]+(1-v[None, :])**2)>0)
    values += hv[None, :, 2, None]*wt[:, :, None]*(DT-deriv0)[:, None, :]
    values += hv[None, :, 3, None]*wb[:, :, None]*(DB-deriv1)[:, None, :]
    data = np.zeros((nu+2, nv+2, 3)); data[:nu, :nv] = values
    data[nu, :nv], data[nu+1, :nv] = DL, DR
    data[:nu, nv], data[:nu, nv+1] = DT, DB
    data[nu, nv] = (DLp[0]+DTp[0])/2
    data[nu+1, nv] = (DRp[0]+DTp[-1])/2
    data[nu, nv+1] = (DLp[-1]+DBp[0])/2
    data[nu+1, nv+1] = (DRp[-1]+DBp[-1])/2
    au, av = interpolation_matrix(u), interpolation_matrix(v)
    first = np.linalg.solve(au, data.reshape(nu+2, -1)).reshape(nu+2, nv+2, 3)
    poles = np.linalg.solve(av, first.transpose(1, 0, 2).reshape(nv+2, -1)).reshape(nv+2, nu+2, 3).transpose(1, 0, 2)
    excess = np.maximum(0., poles@n-h)
    poles -= excess[:, :, None]*n
    surface = Part.BSplineSurface()
    surface.buildFromPolesMultsKnots([[App.Vector(*p) for p in row] for row in poles],
                                   [4]+[1]*(nu-2)+[4], [4]+[1]*(nv-2)+[4],
                                   list(u), list(v), False, False, 3, 3)
    face = surface.toShape()
    face.check(True)
    report = dict(area_mm2=face.Area, valid=face.isValid(), bop_check='passed',
                  cross_tangent_scale=cross_tangent_scale,
                  maximum_green_control_excess_mm=float(np.max(poles@n-h)),
                  maximum_bound_correction_mm=float(excess.max()),
                  control_grid=[nu+2, nv+2], cap_transition_mm=3., terminal_blend_mm=.8)
    report['boundary_control_correction_mm'] = dict(left=float(excess[:2].max()), right=float(excess[-2:].max()), top=float(excess[:, :2].max()))
    checks = {}
    audit_v = np.unique(np.r_[v, (v[:-1]+v[1:])*.5])
    audit_l, _, audit_ln = chain(left, [side.Faces[0], None], audit_v, llen, split_l)
    audit_r, _, audit_rn = chain(right, [cap.Faces[0], cap.Faces[0]], audit_v, rlen, split_r)
    for key, points, normals, parameters in [('left', audit_l, audit_ln, audit_v), ('top', T, Tn, u), ('right', audit_r, audit_rn, audit_v)]:
        gaps, angles = [], []
        for i, t in enumerate(parameters):
            uv = (0., float(t)) if key=='left' else ((1., float(t)) if key=='right' else (float(t), 0.))
            p = surface.value(*uv)
            nn = face.normalAt(*uv)
            angle = math.degrees(math.asin(min(1., nn.cross(App.Vector(*normals[i])).Length)))
            gaps.append((p-App.Vector(*points[i])).Length); angles.append(angle)
        checks[key] = dict(maximum_gap_mm=max(gaps), maximum_tangent_error_deg=max(angles))
        if key=='right':
            if corner_only:
                checks[key]['rounded_tangent_error_deg'] = max(a for a, t in zip(angles, parameters) if t<=.6)
            else:
                checks[key]['rounded_tangent_error_deg'] = max(a for a, t in zip(angles, parameters) if t<split_r-1e-5)
                checks[key]['square_angle_range_deg'] = [min(a for a,t in zip(angles, parameters) if split_r+3./rlen<t<1-.8/rlen),
                                                         max(a for a,t in zip(angles, parameters) if split_r+3./rlen<t<1-.8/rlen)]
    report['continuity'] = checks
    return face, report


def build_transition(doc, root, settings, cached=None):
    names = settings['source_features']
    if cached is None:
        shape, report = make_transition([doc.getObject(name).Shape for name in names],
                                        settings.get('cross_tangent_scale', .5))
    else:
        shape, report = cached
    checks = report['continuity']
    assert shape.isValid() and len(shape.Faces) == 1
    shape.check(True)
    report['bop_check'] = 'passed'
    assert report['maximum_green_control_excess_mm'] < 1e-7
    assert max(c['maximum_gap_mm'] for c in checks.values()) < 1e-4
    assert checks['left']['maximum_tangent_error_deg'] < .1
    assert checks['top']['maximum_tangent_error_deg'] < .15
    assert checks['right']['rounded_tangent_error_deg'] < .1
    obj = doc.getObject('WristSideRelaxedTransition')
    if obj is None:
        obj = doc.addObject('Part::Feature', 'WristSideRelaxedTransition')
    for kind, prop in [('App::PropertyLinkList', 'SourceFeatures'),
                       ('App::PropertyLink', 'LimitPlane'),
                       ('App::PropertyLength', 'MaximumBoundaryGap'),
                       ('App::PropertyLength', 'CornerTransitionLength'),
                       ('App::PropertyLength', 'TerminalTransitionLength'),
                       ('App::PropertyAngle', 'RoundedTangentError')]:
        if prop not in obj.PropertiesList:
            obj.addProperty(kind, prop, 'Transition')
            obj.setEditorMode(prop, 1)
    obj.Label = 'Кисть — переход: плавное скругление и прямой угол'
    obj.Shape = shape
    obj.SourceFeatures = [doc.getObject(name) for name in names[:-1]]
    obj.LimitPlane = doc.getObject(names[-1])
    obj.MaximumBoundaryGap = max(c['maximum_gap_mm'] for c in checks.values())
    obj.CornerTransitionLength = report['cap_transition_mm']
    obj.TerminalTransitionLength = report['terminal_blend_mm']
    obj.RoundedTangentError = checks['right']['rounded_tangent_error_deg']
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    obj.Visibility = True
    doc.WristSidePlanarContinuation.Visibility = False
    if App.GuiUp:
        source = doc.WristRestCornerAdjusted.ViewObject
        obj.ViewObject.ShapeAppearance = source.ShapeAppearance
        obj.ViewObject.Transparency = source.Transparency
        obj.ViewObject.LineColor = source.LineColor
        obj.ViewObject.LineWidth = 1.5
        obj.ViewObject.Deviation = .025
    report.update(base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert min(report['base_gap_mm'], report['thumb_gap_mm']) >= .3-1e-6
    (root/'wrist-relaxed-transition-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return obj, report
