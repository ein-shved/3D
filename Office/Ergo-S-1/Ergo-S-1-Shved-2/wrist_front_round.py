"""Continue the original rounded wrist side along the upper skin perimeter."""
import math
import FreeCAD as App
import Part


def _normal_angle(first, second, point):
    a = first.normalAt(*first.Surface.parameter(point))
    b = second.normalAt(*second.Surface.parameter(point))
    return math.degrees(math.acos(min(1., abs(a.dot(b)))))


def build_round(main, source_side, settings):
    profile = source_side.Edges[settings['profile_edge']-1]
    assert isinstance(profile.Curve, Part.Circle)
    edges = [main.Edges[number-1] for number in settings['spine_edges']]
    spine = Part.Wire(Part.__sortEdges__(edges))
    endpoints = spine.discretize(Number=2)
    contact = min((v.Point for v in profile.Vertexes),
                  key=lambda p: (p-endpoints[0]).Length+(p-endpoints[-1]).Length)
    # The selected arc's upper endpoint is the one lying on the spine.
    contact = min((v.Point for v in profile.Vertexes),
                  key=lambda p: min((p-endpoints[0]).Length, (p-endpoints[-1]).Length))
    if (endpoints[0]-contact).Length > (endpoints[-1]-contact).Length:
        spine.reverse()
    ends = spine.discretize(Number=2)
    target = App.Vector(*settings['end_point'])
    assert (ends[0]-contact).Length < 1e-5 and (ends[-1]-target).Length < 1e-5

    pipe = Part.BRepOffsetAPI.MakePipeShell(spine)
    assert pipe.setSpineSupport(main)
    pipe.setTolerance(1e-7, 1e-7, 1e-7)
    pipe.setMaxDegree(14)
    pipe.setMaxSegments(300)
    pipe.setForceApproxC1(True)
    pipe.setTransitionMode(0)
    pipe.add(Part.Wire([profile]), False, False)
    assert pipe.isReady()
    pipe.build()
    sweep = pipe.shape()
    assert sweep.isValid() and len(sweep.Faces) == len(edges) and not sweep.Solids
    first, last = pipe.firstShape(), pipe.lastShape()
    assert abs(profile.common(first).Length-profile.Length) < 1e-5
    assert min((v.Point-target).Length for v in last.Vertexes) < 1e-5

    midpoint = profile.valueAt((profile.FirstParameter+profile.LastParameter)*.5)
    nside = source_side.normalAt(*source_side.Surface.parameter(midpoint))
    nnew = sweep.Faces[0].normalAt(*sweep.Faces[0].Surface.parameter(midpoint))
    if nside.dot(nnew) < 0:
        sweep.reverse()

    contact_lengths = []
    upper_angles = []
    upper_gaps = []
    for edge in edges:
        lengths = [sum(edge.common(boundary).Length for boundary in face.Edges)
                   for face in sweep.Faces]
        index = max(range(len(lengths)), key=lambda i: lengths[i])
        assert abs(lengths[index]-edge.Length) < 1e-5
        contact_lengths.append(lengths[index])
        face = sweep.Faces[index]
        for point in edge.discretize(Number=7)[1:-1]:
            upper_angles.append(_normal_angle(main, face, point))
            upper_gaps.append(face.distToShape(Part.Vertex(point))[0])
    assert max(upper_angles) < .001
    assert max(upper_gaps) < 1e-5

    internal_angles = []
    for i, face in enumerate(sweep.Faces[:-1]):
        neighbor = sweep.Faces[i+1]
        shared = [a for a in face.Edges
                  if sum(a.common(b).Length for b in neighbor.Edges) > a.Length-.00001]
        assert len(shared) == 1
        for point in shared[0].discretize(Number=7)[1:-1]:
            internal_angles.append(_normal_angle(face, neighbor, point))
    assert max(internal_angles) < .001

    start_angles = [_normal_angle(source_side, sweep.Faces[0], point)
                    for point in profile.discretize(Number=7)[1:-1]]
    # The imported side is an approximation of the exact circular profile.
    # Preserve it and the exact selected circle rather than refitting its skin.
    assert max(start_angles) < .5
    combined = Part.makeShell([source_side]+list(sweep.Faces))
    combined.sewShape()
    assert combined.isValid() and len(combined.Shells) == 1 and not combined.Solids
    assert len(combined.Faces) == 1+len(edges)
    angle = abs(profile.LastParameter-profile.FirstParameter)
    report = {
        'profile_radius_mm': profile.Curve.Radius,
        'profile_arc_angle_deg': math.degrees(angle),
        'normal_depth_from_upper_tangent_mm': profile.Curve.Radius*(1-math.cos(angle)),
        'spine_length_mm': spine.Length,
        'new_face_count': len(sweep.Faces),
        'combined_side_face_count': len(combined.Faces),
        'upper_contact_length_mm': sum(contact_lengths),
        'maximum_upper_gap_mm': max(upper_gaps),
        'maximum_upper_tangent_angle_deg': max(upper_angles),
        'maximum_internal_tangent_angle_deg': max(internal_angles),
        'original_side_start_angle_deg': max(start_angles),
        'original_side_preserved': True,
        'selected_end_point': list(target),
        'shell_valid': True,
    }
    return combined, report
