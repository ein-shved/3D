"""Rebuild the wrist perimeter from its upper skin and a normal-depth profile.

The conic cross sections share the upper tangent and finish parallel to the
average upper normal. The original left side finishes in a single plane.
"""
import math
import numpy as np
import FreeCAD as App
import Part


def average_plane(face):
    vertices, triangles = face.tessellate(.05)
    xyz = np.array([tuple(p) for p in vertices])
    area, first, second = 0., np.zeros(3), np.zeros((3, 3))
    for ids in triangles:
        tri = xyz[list(ids)]
        a = np.linalg.norm(np.cross(tri[1]-tri[0], tri[2]-tri[0]))/2
        s = tri.sum(axis=0)
        area += a
        first += a*s/3
        second += a*(np.outer(s, s)+tri.T@tri)/12
    center = first/area
    values, vectors = np.linalg.eigh(second/area-np.outer(center, center))
    normal = vectors[:, 0]
    if normal[2] < 0:
        normal = -normal
    return App.Vector(*center), App.Vector(*normal), math.sqrt(values[0])


def joined_curve(main, numbers, start=None):
    curves = []
    current = start
    for number in numbers:
        edge = main.Edges[number-1]
        curve = edge.Curve.copy()
        curve.segment(edge.FirstParameter, edge.LastParameter)
        if current is not None and (curve.value(curve.FirstParameter)-current).Length > (curve.value(curve.LastParameter)-current).Length:
            curve.reverse()
        current = curve.value(curve.LastParameter)
        curves.append(curve)
    result = curves[0]
    for curve in curves[1:]:
        assert result.join(curve)
    result.increaseDegree(max(8, result.Degree))
    return result


def build_round(main, old_side, settings):
    depth = settings['normal_depth_mm']
    width = settings.get('profile_width_mm', depth)
    center, up, plane_rms = average_plane(main)
    # Project the original side-plane normal into the average upper plane.
    outward = App.Vector(-1, 0, 0)
    outward -= up*outward.dot(up)
    outward.normalize()
    side_curve = joined_curve(main, [settings['side_upper_edge']])
    begin, finish = side_curve.FirstParameter, side_curve.LastParameter

    def frame(curve, t):
        p = curve.value(t)
        tangent = curve.getD1(t)[1]
        tangent.normalize()
        normal = main.normalAt(*main.Surface.parameter(p))
        if normal.dot(up) < 0:
            normal = -normal
        lateral = tangent.cross(normal)
        lateral.normalize()
        return p, lateral

    p, lateral = frame(side_curve, (begin+finish)/2)
    terminal_offset = outward.dot(p+lateral*width)
    front_start = side_curve.value(finish)
    front_curve = joined_curve(main, settings['spine_edges'], front_start)
    assert (front_curve.value(front_curve.LastParameter)-App.Vector(*settings['end_point'])).Length < 1e-4

    def plane_width(p, lateral):
        return (terminal_offset-outward.dot(p))/outward.dot(lateral)

    param = np.linspace(front_curve.FirstParameter, front_curve.LastParameter, 1001)
    samples = np.array([tuple(front_curve.value(float(t))) for t in param])
    distances = np.concatenate(([0.], np.cumsum(np.linalg.norm(np.diff(samples, axis=0), axis=1))))
    blend_start = front_curve.FirstParameter
    blend_end = float(np.interp(settings.get('width_blend_length_mm',8.),distances,param))
    for f in [.25,.5,.75,1.]:
        front_curve.insertKnot(blend_start+f*(blend_end-blend_start),1,1e-12)

    def lateral_offset(curve, t, is_side):
        p, lateral = frame(curve, t)
        if is_side:
            extent = plane_width(p, lateral)
        else:
            f = min(1., max(0., (t-blend_start)/(blend_end-blend_start)))
            blend = f**3*(10-15*f+6*f*f)
            extent = width if f == 1 else (1-blend)*plane_width(p, lateral)+blend*width
        assert extent > .1
        return np.array(tuple(lateral*extent))

    diagnostics = []

    def sweep(curve, is_side):
        degree = curve.Degree
        original_knots = curve.getKnots()
        # Local support for derivative matching at the old perimeter joins.
        # The source outline is G1 there, with jumps in its curvature.
        for i,knot in enumerate(original_knots[1:-1],1):
            h = min(knot-original_knots[i-1],original_knots[i+1]-knot)*.04
            curve.insertKnot(knot-h,1,1e-12)
            curve.insertKnot(knot+h,1,1e-12)
        for knot in curve.getKnots()[1:-1]:
            curve.insertKnot(knot, degree, 1e-12)
        knots = curve.getKnots()
        poles = np.array([tuple(p) for p in curve.getPoles()])
        weights = np.array(curve.getWeights())
        normal = np.array(tuple(up))
        side_normal = np.array(tuple(outward))
        rows = [[], [], []]
        outweights, fit_errors = [], []

        def bernstein(t):
            return np.array([math.comb(degree,j)*t**j*(1-t)**(degree-j) for j in range(degree+1)])

        def offset(t):
            return lateral_offset(curve, t, is_side)

        for span, (a, b) in enumerate(zip(knots, knots[1:])):
            index = span*degree
            p, w = poles[index:index+degree+1], weights[index:index+degree+1]
            h = (b-a)*1e-3
            oa, ob = offset(a), offset(b)
            da = (-25*oa+48*offset(a+h)-36*offset(a+2*h)+16*offset(a+3*h)-3*offset(a+4*h))/(12*h)
            db = (25*ob-48*offset(b-h)+36*offset(b-2*h)-16*offset(b-3*h)+3*offset(b-4*h))/(12*h)
            controls = np.zeros((degree+1, 3))
            controls[0], controls[-1] = oa, ob
            controls[1] = oa+da*((b-a)/degree)*(w[0]/w[1])
            controls[-2] = ob-db*((b-a)/degree)*(w[-1]/w[-2])
            ts = np.linspace(0, 1, max(50, 5*degree))
            design = np.array([bernstein(t)*w/np.dot(bernstein(t),w) for t in ts])
            values = np.array([offset(a+t*(b-a)) for t in ts])
            fixed, free = [0,1,degree-1,degree], list(range(2,degree-1))
            controls[free] = np.linalg.lstsq(design[:,free], values-design[:,fixed]@controls[fixed], rcond=None)[0]
            if is_side:
                # Enforce the single terminal plane exactly, also between samples.
                controls += (terminal_offset-(p+controls)@side_normal)[:,None]*side_normal
            fit_errors.append(float(np.max(np.linalg.norm(design@controls-values,axis=1))))
            bottom = controls-(depth+controls@normal)[:,None]*normal
            first = 0 if span == 0 else 1
            rows[0].extend(p[first:])
            rows[1].extend((p+controls)[first:])
            rows[2].extend((p+bottom)[first:])
            outweights.extend(w[first:])
        # Match the longitudinal derivatives of the conic control curve.
        # The upper row remains the exact original perimeter; the bottom row
        # follows algebraically, preserving depth and the terminal tangent.
        row0 = np.array(rows[0])
        offsets = np.array(rows[1])-row0
        for i,knot in enumerate(knots[1:-1],1):
            j = i*degree
            left = degree/(knot-knots[i-1])*(outweights[j-1]/outweights[j])
            right = degree/(knots[i+1]-knot)*(outweights[j+1]/outweights[j])
            derivative = ((offsets[j]-offsets[j-1])*left+
                          (offsets[j+1]-offsets[j])*right)/2
            offsets[j-1] = offsets[j]-derivative/left
            offsets[j+1] = offsets[j]+derivative/right
        rows[1] = row0+offsets
        rows[2] = rows[1]-(depth+offsets@normal)[:,None]*normal
        surface = Part.BSplineSurface()
        # A rational quadratic conic, with a circular-quarter weight; variable
        # horizontal and vertical extents make the general section elliptical.
        conic_weight = math.sqrt(.5)
        surface.buildFromPolesMultsKnots(
            [[App.Vector(*point) for point in row] for row in rows],
            [3,3], [degree+1]+[degree]*(len(knots)-2)+[degree+1],
            [0.,1.], knots, False, False, 2, degree,
            [[w*scale for w in outweights] for scale in [1.,conic_weight,1.]])
        result = surface.toShape()
        assert result.isValid() and len(result.Faces) == 1
        mid = (knots[0]+knots[-1])/2
        if result.normalAt(.5,mid).dot(outward if is_side else frame(curve,mid)[1]) < 0:
            result.reverse()
        middle_curve = Part.BSplineCurve()
        middle_curve.buildFromPolesMultsKnots(
            [App.Vector(*point) for point in rows[1]],
            [degree+1]+[degree]*(len(knots)-2)+[degree+1],knots,False,degree,outweights)
        upper_angles, terminal_angles, depths = [], [], []
        support_distances, final_fit_errors = [], []
        audit_parameters = sorted(set(list(np.linspace(knots[0],knots[-1],201))+
                                      [a+(b-a)*f for a,b in zip(knots,knots[1:]) for f in [0.,.25,.5,.75,1.]]))
        for t in audit_parameters:
            t = float(t)
            p = surface.value(0,t)
            upper_normal = main.normalAt(*main.Surface.parameter(p))
            upper_angles.append(math.degrees(math.asin(min(1.,upper_normal.cross(result.normalAt(0,t)).Length))))
            terminal_angles.append(math.degrees(math.asin(min(1.,abs(up.dot(result.normalAt(1,t)))))))
            depths.append((p-surface.value(1,t)).dot(up))
            final_fit_errors.append((middle_curve.value(t)-p-App.Vector(*offset(t))).Length)
            bottom = surface.value(1,t)
            nearest = main.Surface.value(*main.Surface.parameter(bottom))
            support_distances.append((bottom-nearest).Length)
        joint_angles = []
        for i,knot in enumerate(knots[1:-1],1):
            h = min(knot-knots[i-1],knots[i+1]-knot)*1e-7
            for u in [.1,.3,.5,.7,.9]:
                n1,n2 = result.normalAt(u,knot-h),result.normalAt(u,knot+h)
                joint_angles.append(math.degrees(math.asin(min(1.,n1.cross(n2).Length))))
        info = dict(max_frame_fit_error_mm=max(final_fit_errors),
                    max_upper_tangent_error_deg=max(upper_angles),
                    max_terminal_perpendicular_error_deg=max(terminal_angles),
                    min_normal_depth_mm=min(depths),max_normal_depth_mm=max(depths),
                    min_normal_distance_to_upper_support_mm=min(support_distances),
                    max_normal_distance_to_upper_support_mm=max(support_distances),
                    max_internal_tangent_error_deg=max(joint_angles,default=0.))
        assert max(final_fit_errors) < 1e-4, info
        assert max(upper_angles) < .02, info
        assert max(terminal_angles) < 1e-5, info
        assert max(joint_angles,default=0.) < .02, info
        assert max(abs(value-depth) for value in depths) < 1e-7
        diagnostics.append(info)
        return result, surface, knots

    side, ss, sk = sweep(side_curve, True)
    front, fs, fk = sweep(front_curve, False)
    seam_gaps, seam_angles = [], []
    for u in np.linspace(0,1,21):
        u = float(u)
        seam_gaps.append((ss.value(u,sk[-1])-fs.value(u,fk[0])).Length)
        seam_angles.append(math.degrees(math.asin(min(1.,side.normalAt(u,sk[-1]).cross(front.normalAt(u,fk[0])).Length))))
    assert max(seam_gaps) < 1e-5, seam_gaps
    assert max(seam_angles) < .05, seam_angles
    combined = Part.makeShell([side,front])
    combined.sewShape()
    assert combined.isValid() and len(combined.Faces)==2 and len(combined.Shells)==1
    contacts=[]
    for number in [settings['side_upper_edge']]+settings['spine_edges']:
        edge=main.Edges[number-1]
        length=sum(edge.common(other).Length for other in combined.Edges)
        assert abs(length-edge.Length) < 1e-4, (number,length,edge.Length)
        contacts.append(length)
    lower = ss.uIso(1).toShape()
    terminal_edge = min(range(1,len(side.Edges)+1),key=lambda i: abs(side.Edges[i-1].Length-lower.Length))
    report=dict(method='revised elliptical profile swept from unchanged upper perimeter',
                profile_radius_mm=None,profile_width_mm=width,normal_depth_mm=depth,
                average_upper_plane_center=list(center),average_upper_plane_normal=list(up),
                upper_plane_rms_mm=plane_rms,
                terminal_side_plane_normal=list(outward),terminal_side_plane_offset=terminal_offset,
                terminal_plane_angle_to_upper_deg=90.,side_terminal_edge_index=terminal_edge,
                side_upper_edge=settings['side_upper_edge'],
                original_side_preserved=False,new_face_count=1,combined_side_face_count=2,
                upper_contact_length_mm=sum(contacts),spine_length_mm=sum(contacts[1:]),
                maximum_side_front_gap_mm=max(seam_gaps),maximum_side_front_tangent_error_deg=max(seam_angles),
                normal_depth_from_upper_tangent_mm=depth,
                diagnostics=diagnostics,shell_valid=True)
    return combined, report
