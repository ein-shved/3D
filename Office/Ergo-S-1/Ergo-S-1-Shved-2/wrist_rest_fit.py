"""Trim the wrist tails and fit explicitly selected regions of the wrist skin."""
import json
import math
from pathlib import Path
import FreeCAD as App
import Part


def _signature(doc):
    result = {}
    for body in [doc.Body, doc.ThumbBody]:
        # Wrist fitting protects the original plate. The explicitly approved
        # final clearance trim is a separate descendant of that same plate.
        source = body.Tip
        if source.Name == 'BaseWristBottomClearance':
            source = source.SourceBase
        elif source.Name == 'ThumbWristMountPocket':
            source = source.SourceThumb
        shape = source.Shape
        box = shape.BoundBox
        result[body.Name] = {'tip': source.Name, 'volume': shape.Volume,
                             'faces': len(shape.Faces),
                             'bounds': [box.XMin, box.YMin, box.ZMin, box.XMax, box.YMax, box.ZMax]}
    return result


def _check_signature(doc, expected):
    actual = _signature(doc)
    for name in expected:
        a, b = actual[name], expected[name]
        assert a['tip'] == b['tip'] and a['faces'] == b['faces']
        assert abs(a['volume']-b['volume']) < 1e-5
        assert max(abs(x-y) for x, y in zip(a['bounds'], b['bounds'])) < 1e-6


def _safe_cut(surface, tool):
    if surface.isNull() or not surface.Faces:
        return surface
    if surface.distToShape(tool)[0] > 1e-6:
        return surface
    overlap = surface.common(tool).Area
    if overlap < 1e-9:
        return surface
    if overlap >= surface.Area-1e-7:
        return Part.Shape()
    return surface.cut(tool)


def _trim_tail(face, selected_edge, extend_last, keep):
    edge = max(face.Edges, key=lambda e: e.common(selected_edge).Length)
    assert edge.common(selected_edge).Length > selected_edge.Length-1e-4
    curve, first, last = face.curveOnSurface(edge)
    parameter = last if extend_last else first
    uv = curve.value(parameter)
    tangent = curve.tangent(parameter)*(1 if extend_last else -1)
    line = Part.Geom2d.Line2dSegment(uv, uv+tangent*2)
    crossings = []
    origin = face.Surface.value(uv.x, uv.y)
    for boundary in face.OuterWire.Edges:
        if boundary.isSame(edge):
            continue
        other, low, high = face.curveOnSurface(boundary)
        for point in line.intersectCC(other):
            delta = point-uv
            along = delta.x*tangent.x+delta.y*tangent.y
            parameter = other.parameter(point)
            distance = (face.Surface.value(point.x, point.y)-origin).Length
            if along > 1e-7 and distance > .05 and low-1e-7 <= parameter <= high+1e-7:
                crossings.append((along, point))
    assert crossings
    _, endpoint = min(crossings, key=lambda item: item[0])
    extension = Part.Geom2d.Line2dSegment(uv, endpoint).toShape(face.Surface)
    extension.fixTolerance(.001)
    split = Part.makeSplitShape(face, [(extension, face)])
    assert len(split[0]) == 1
    piece = split[0][0]
    complement = face.cut(piece)
    candidates = [piece, complement]
    kept = min(candidates, key=lambda p: p.CenterOfMass.y) if keep == 'front' else max(candidates, key=lambda p: p.Area)
    assert kept.isValid() and len(kept.Faces) == 1
    assert kept.cut(face).Area < 1e-5
    return kept.Faces[0], extension


def _extend_left_surface(face, upper_neighbor):
    """Continue the original bicubic surface to the outer wrist edge.

    The polynomial continuation preserves the original surface exactly.
    Its intersection with the upper wrist surface supplies their common seam.
    """
    source = face.Surface
    assert (source.UDegree, source.VDegree, source.NbUPoles, source.NbVPoles) == (3, 3, 4, 4)
    assert source.getVKnots() == [0., 1.]
    lo, hi = -.3, 1.
    poles = []
    for i in range(1, 5):
        p = [source.getPole(i, j) for j in range(1, 5)]

        def value(t):
            return p[0]*(1-t)**3+p[1]*(3*t*(1-t)**2)+p[2]*(3*t*t*(1-t))+p[3]*t**3

        def derivative(t):
            return (p[1]-p[0])*(3*(1-t)**2)+(p[2]-p[1])*(6*t*(1-t))+(p[3]-p[2])*(3*t*t)

        start, end = value(lo), value(hi)
        poles.append([start, start+derivative(lo)*((hi-lo)/3),
                      end-derivative(hi)*((hi-lo)/3), end])
    surface = Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(poles, source.getUMultiplicities(), [4, 4],
                                    source.getUKnots(), [lo, hi], False, False, 3, 3)
    for u in source.getUKnots()+[sum(source.getUKnots())*.5]:
        for v in [0., .5, 1.]:
            assert (source.value(u, v)-surface.value(u, v)).Length < 1e-8
    section = surface.toShape().section(upper_neighbor)
    original_top = face.Edges[5]
    existing = [edge for edge in section.Edges if edge.common(original_top).Length > original_top.Length-1e-5]
    extensions = [edge for edge in section.Edges if edge.common(original_top).Length < 1e-5]
    assert len(existing) == len(extensions) == 1
    extension = extensions[0]
    end = min((v.Point for v in extension.Vertexes), key=lambda point: point.x)
    _, v_end = surface.parameter(end)
    assert lo < v_end < 0
    full = surface.toShape(source.getUKnots()[0], source.getUKnots()[-1], v_end, 1.)
    top = Part.Wire(Part.__sortEdges__([extension, existing[0]]))
    split = Part.makeSplitShape(full, [(top, full)])
    assert len(split[0]) == 1
    piece = split[0][0]
    extended = max([piece, full.cut(piece)], key=lambda part: part.Area)
    assert extended.isValid() and len(extended.Faces) == 1
    split_upper = Part.makeSplitShape(upper_neighbor, [(extension, upper_neighbor)])
    assert len(split_upper[0]) == 1
    upper_piece = split_upper[0][0]
    trimmed_upper = min([upper_piece, upper_neighbor.cut(upper_piece)],
                        key=lambda part: part.CenterOfMass.y)
    assert trimmed_upper.isValid() and len(trimmed_upper.Faces) == 1
    preserved = [i+1 for i, edge in enumerate(extended.Edges)
                 if any(edge.common(seam).Length > seam.Length-1e-5 for seam in [extension, existing[0]])]
    assert len(preserved) == 2
    return extended.Faces[0], trimmed_upper.Faces[0], extension, preserved


def _continue_last_u_span(surface, new_end):
    """Extrapolate the last Bezier span without changing the existing surface."""
    original = surface
    source = surface.copy()
    knots = source.getUKnots()
    assert len(knots) == 3 and source.getUMultiplicities() == [4, 2, 4]
    source.insertUKnot(knots[1], 3, 1e-10)
    assert source.NbUPoles == 7
    scale = (new_end-knots[1])/(knots[2]-knots[1])
    columns = []
    for j in range(1, 5):
        p = [source.getPole(i, j) for i in range(4, 8)]
        end = p[0]*(1-scale)**3+p[1]*(3*scale*(1-scale)**2)+p[2]*(3*scale*scale*(1-scale))+p[3]*scale**3
        derivative = ((p[1]-p[0])*(3*(1-scale)**2)+(p[2]-p[1])*(6*scale*(1-scale))+
                      (p[3]-p[2])*(3*scale*scale))
        columns.append([p[0], p[0]+(p[1]-p[0])*scale, end-derivative*(scale/3), end])
    rows = [[source.getPole(i, j) for j in range(1, 5)] for i in range(1, 4)]
    rows.extend([[columns[j][i] for j in range(4)] for i in range(4)])
    result = Part.BSplineSurface()
    result.buildFromPolesMultsKnots(rows, [4, 3, 4], source.getVMultiplicities(),
                                   [knots[0], knots[1], new_end], source.getVKnots(),
                                   False, False, 3, 3)
    for u in knots:
        for v in [0., .5, 1.]:
            assert (result.value(u, v)-original.value(u, v)).Length < 1e-8
    return result


def _extend_right_surface(face, upper_neighbor, smooth_lower=False):
    """Continue the right wall, preserving its original lower and side edges."""
    source = face.Surface
    assert source.VDegree == 3 and source.NbVPoles == 4
    assert source.getVKnots() == [0., 1.]
    lo, hi = 0., 1.3
    poles = []
    for i in range(1, source.NbUPoles+1):
        p = [source.getPole(i, j) for j in range(1, 5)]

        def value(t):
            return p[0]*(1-t)**3+p[1]*(3*t*(1-t)**2)+p[2]*(3*t*t*(1-t))+p[3]*t**3

        def derivative(t):
            return (p[1]-p[0])*(3*(1-t)**2)+(p[2]-p[1])*(6*t*(1-t))+(p[3]-p[2])*(3*t*t)

        start, end = value(lo), value(hi)
        poles.append([start, start+derivative(lo)*((hi-lo)/3),
                      end-derivative(hi)*((hi-lo)/3), end])
    surface = Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(poles, source.getUMultiplicities(), [4, 4],
                                    source.getUKnots(), [lo, hi], False, False, source.UDegree, 3)
    for u in source.getUKnots():
        for v in [0., .5, 1.]:
            assert (source.value(u, v)-surface.value(u, v)).Length < 1e-8
    section = surface.toShape().section(upper_neighbor)
    old_top = face.Edges[4]
    existing = [edge for edge in section.Edges if edge.common(old_top).Length > old_top.Length-1e-5]
    extensions = [edge for edge in section.Edges if edge.common(old_top).Length < 1e-5]
    assert len(existing) == len(extensions) == 1
    extension = extensions[0]
    end = max((vertex.Point for vertex in extension.Vertexes), key=lambda point: point.x)
    u_end, v_end = surface.parameter(end)
    assert 1. < v_end < hi
    bottom_u = source.getUKnots()[-1]
    if smooth_lower:
        lower, first, last = face.curveOnSurface(face.Edges[2])
        parameter = min([first, last], key=lambda value: abs(lower.value(value).y-1.))
        start = lower.value(parameter)
        tangent = lower.tangent(parameter)
        assert abs(start.y-1.) < 1e-6 and abs(tangent.y) > 1e-9
        finish = App.Base.Vector2d(start.x+(v_end-start.y)*tangent.x/tangent.y, v_end)
        surface = _continue_last_u_span(surface, max(2.2, finish.x+.1))
        lower_extension = Part.Geom2d.Line2dSegment(start, finish).toShape(surface)
        bottom_u = finish.x
    else:
        lower_extension = surface.uIso(bottom_u).toShape(1., v_end)
    edges = list(face.Edges[:3])+[existing[0], extension]
    edges.extend([lower_extension,
                  surface.vIso(v_end).toShape(u_end, bottom_u)])
    extended = Part.Face(surface, Part.Wire(Part.__sortEdges__(edges)))
    if not extended.isValid():
        extended.fix(1e-7, 1e-7, .001)
    assert extended.isValid() and len(extended.Faces) == 1
    u_mid = sum([source.getUKnots()[0], bottom_u])*.5
    if extended.normalAt(u_mid, .5).dot(face.normalAt(u_mid, .5)) < 0:
        extended.reverse()
    assert face.cut(extended).Area < 1e-6
    split = Part.makeSplitShape(upper_neighbor, [(extension, upper_neighbor)])
    assert len(split[0]) == 1
    piece = split[0][0]
    trimmed_upper = max([piece, upper_neighbor.cut(piece)], key=lambda part: part.Area)
    assert trimmed_upper.isValid() and len(trimmed_upper.Faces) == 1
    return extended, trimmed_upper.Faces[0], extension


def _elliptic_front_contour(face, settings):
    """Lift an ellipse onto the wrist skin, tangent to the adjoining edges."""
    chain = [face.Edges[number-1] for number in settings['edge_chain']]
    old_edge = face.Edges[settings['straight_edge']-1]
    left, right = sorted([vertex.Point for vertex in old_edge.Vertexes], key=lambda point: point.x)
    assert abs(left.y-right.y) < 1e-5
    half_chord = (right.x-left.x)*.5
    bulge = settings['bulge_mm']
    slopes = []
    for point in [left, right]:
        neighbors = [edge for edge in chain if not edge.isSame(old_edge)
                     and any((vertex.Point-point).Length < 1e-5 for vertex in edge.Vertexes)]
        assert len(neighbors) == 1
        edge = neighbors[0]
        tangent = edge.tangentAt(edge.Curve.parameter(point))
        slopes.append(abs(tangent.y/tangent.x))

    # In coordinates x=(X-midX)/half_chord, y=(Y-frontY)/bulge,
    # endpoint positions and tangents give x²+Bxy+Cy²+Ey-1=0.
    # Requiring its lowest point at y=-1 fixes the remaining degree of freedom.
    ml, mr = [slope*half_chord/bulge for slope in slopes]
    b = 1/ml-1/mr
    e = -1/ml-1/mr
    c = 1+e+b*b/4
    determinant = c-b*b/4
    assert determinant > 0, 'This bulge cannot form an ellipse with the fixed endpoint tangents'
    cx, cy = b*e/(4*determinant), -e/(2*determinant)
    scale = 1-e*cy/2
    qxx, qxy, qyy = 1/half_chord**2, b/(2*half_chord*bulge), c/bulge**2
    discriminant = math.hypot(qxx-qyy, 2*qxy)
    small, large = (qxx+qyy-discriminant)/2, (qxx+qyy+discriminant)/2
    assert small > 0
    major, minor = math.sqrt(scale/small), math.sqrt(scale/large)
    axis = App.Vector(qyy-small, -qxy, 0)
    axis.normalize()
    other_axis = App.Vector(-axis.y, axis.x, 0)
    front_y = (left.y+right.y)*.5
    center = App.Vector((left.x+right.x)*.5+half_chord*cx, front_y+bulge*cy, 0)
    ellipse = Part.Ellipse(center+axis*major, center+other_axis*minor, center)
    first = ellipse.parameter(App.Vector(left.x, left.y, 0))
    last = ellipse.parameter(App.Vector(right.x, right.y, 0))
    while last < first:
        last += 2*math.pi
    arc = Part.ArcOfEllipse(ellipse, first, last).toShape()
    assert arc.valueAt((first+last)*.5).y < front_y
    actual_bulge = front_y-center.y+math.hypot(major*axis.y, minor*other_axis.y)
    assert abs(actual_bulge-bulge) < 1e-8
    lifted = face.Surface.toShape().makeParallelProjection(arc, App.Vector(0, 0, 1))
    assert lifted.isValid() and len(lifted.Edges) == 1
    edges = [edge for edge in face.Edges if not edge.isSame(old_edge)]+list(lifted.Edges)
    result = Part.Face(face.Surface, Part.Wire(Part.__sortEdges__(edges)))
    if not result.isValid():
        result.fix(1e-7, 1e-7, .001)
    assert result.isValid() and len(result.Faces) == len(result.Wires) == 1
    assert face.cut(result).Area < 1e-5
    angles = []
    for a, neighbor in zip(chain, chain[1:]):
        common = [vertex.Point for vertex in a.Vertexes
                  if any((vertex.Point-other.Point).Length < 1e-5 for other in neighbor.Vertexes)]
        assert len(common) == 1
        point = common[0]
        adjacent = [edge for edge in result.Edges
                    if any((vertex.Point-point).Length < 1e-5 for vertex in edge.Vertexes)]
        assert len(adjacent) == 2
        tangents = [edge.tangentAt(edge.Curve.parameter(point)) for edge in adjacent]
        angle = math.degrees(math.acos(min(1., abs(tangents[0].dot(tangents[1])))))
        assert angle < .001
        angles.append(angle)
    report = {'bulge_mm': actual_bulge, 'plan_major_radius_mm': major,
              'plan_minor_radius_mm': minor, 'plan_center': list(center),
              'plan_major_axis': list(axis), 'join_angles_deg': angles,
              'endpoints_preserved': True, 'lifted_onto_original_surface': True}
    return result, report, arc, lifted


def _face_clearance_tools(faces, gap, reference_surface):
    """Exact outward clearance bands, including the edges of finite planes."""
    edges = {}
    vertices = {}
    tools = []
    for face in faces:
        tools.append(face.extrude(face.normalAt(0, 0)*gap))
        for edge in face.Edges:
            if not isinstance(edge.Curve, Part.Line):
                # Remote bolt holes do not affect this wrist surface.
                assert reference_surface.distToShape(edge)[0] > gap+1e-6, 'A curved mating edge needs its own clearance tool'
                continue
            points = [vertex.Point for vertex in edge.Vertexes]
            key = tuple(sorted(tuple(round(value, 7) for value in point) for point in points))
            edges[key] = points
        for vertex in face.Vertexes:
            vertices[tuple(round(value, 7) for value in vertex.Point)] = vertex.Point
    for start, end in edges.values():
        tools.append(Part.makeCylinder(gap, (end-start).Length, start, end-start))
    for point in vertices.values():
        tools.append(Part.makeSphere(gap, point))
    assert all(tool.isValid() and len(tool.Solids) == 1 for tool in tools)
    return tools


def _retain_upper_component(shape, original, preserved):
    """Discard separated lower remnants while retaining the entire upper seam."""
    upper = [original.Edges[number-1] for number in preserved]
    candidates = [face for face in shape.Faces
                  if all(max(edge.common(seam).Length for edge in face.Edges) >= seam.Length-1e-6
                         for seam in upper)]
    assert len(candidates) == 1, 'Exactly one component must retain the full upper seam'
    return candidates[0]


def _primary_plane_profile(face, targets, gap, upper_edge, side_edges):
    """Continue the main mating planes across their small chamfers and gaps."""
    assert isinstance(face.Surface, Part.Plane)
    normal = face.normalAt(0, 0)
    source_plane = (normal, normal.dot(face.Vertexes[0].Point))
    planes = [(target.normalAt(0, 0),
               target.normalAt(0, 0).dot(target.Vertexes[0].Point)+gap)
              for target in targets]

    def intersect(a, b, c):
        na, ha = a
        nb, hb = b
        nc, hc = c
        determinant = na.dot(nb.cross(nc))
        assert abs(determinant) > 1e-9
        return (nb.cross(nc)*ha+nc.cross(na)*hb+na.cross(nb)*hc)/determinant

    def intersect_side(edge, plane):
        assert isinstance(edge.Curve, Part.Line)
        start, end = [vertex.Point for vertex in edge.Vertexes]
        n, h = plane
        parameter = (h-n.dot(start))/n.dot(end-start)
        assert 0 < parameter < 1
        return start+(end-start)*parameter

    upper = face.Edges[upper_edge-1]
    sides = [face.Edges[number-1] for number in side_edges]
    profile = [intersect_side(sides[0], planes[0])]
    profile.extend(intersect(source_plane, a, b) for a, b in zip(planes, planes[1:]))
    profile.append(intersect_side(sides[1], planes[-1]))
    ends = []
    for side in sides:
        candidates = [vertex.Point for vertex in upper.Vertexes if vertex.distToShape(side)[0] < 1e-6]
        assert len(candidates) == 1
        ends.append(candidates[0])
    edges = [upper.copy(), Part.makeLine(ends[0], profile[0]), Part.makeLine(profile[-1], ends[1])]
    edges.extend(Part.makeLine(a, b) for a, b in zip(profile, profile[1:]))
    result = Part.Face(face.Surface, Part.Wire(Part.__sortEdges__(edges)))
    if result.normalAt(0, 0).dot(normal) < 0:
        result.reverse()
    return result


def _fit_selected_region(doc, face, region, gap):
    """Retrim a complete face, preserving its surface and upper seam.

    The selected Base surfaces define its new lower boundary. A local offset
    shell handles changes of slope without extending distant planes across
    the entire wrist face. No caps are inserted into the removed areas.
    """
    result = face.copy()
    targets = []
    mating_faces = []
    preserved = region.get('preserved_edges', [region.get('preserved_edge')])
    finite_clearance = region['method'] == 'whole_surface_retrim_face_clearance'
    for reference in region['targets']:
        obj = doc.getObject(reference['feature'])
        target = obj.Shape.getElement(reference['face'])
        assert isinstance(target.Surface, Part.Plane)
        normal = target.normalAt(0, 0)
        assert normal.z > .5, 'The clearance half-space requires an upper Base face'
        mating_faces.append(target)
        targets.append(dict(reference, normal=list(normal),
                            plane_offset_mm=normal.dot(target.Vertexes[0].Point)+reference.get('gap_mm',gap)))
    if region['method'] == 'whole_surface_primary_profile':
        assert len(preserved) == 1
        result = _primary_plane_profile(face, mating_faces, gap, preserved[0], region['side_edges'])
        tools = []
    elif finite_clearance:
        for body in [doc.Body, doc.ThumbBody]:
            result = _retain_upper_component(_safe_cut(result, body.Shape), face, preserved)
        tools = _face_clearance_tools(mating_faces, gap, face)
    elif region['method'] == 'whole_surface_retrim_local_offset':
        shell = Part.makeShell(mating_faces)
        assert shell.isValid() and len(shell.Shells) == 1
        offset = shell.makeOffsetShape(gap, .0001, join=0)
        assert not offset.isNull() and offset.isValid()
        tools = []
        for boundary in offset.Faces:
            below = boundary.extrude(App.Vector(0, 0, -1000))
            assert below.isValid() and len(below.Solids) == 1
            tools.append(below)
    else:
        assert region['method'] == 'whole_surface_retrim'
        tools = []
        for target,reference in zip(mating_faces,region['targets']):
            normal = target.normalAt(0, 0)
            plane = Part.Plane(target.CenterOfMass + normal*reference.get('gap_mm',gap), normal)
            tools.append(plane.toShape(-1000, 1000, -1000, 1000).extrude(normal*-1000))
    for below in tools:
        result = _safe_cut(result, below)
        if finite_clearance:
            result = _retain_upper_component(result, face, preserved)
        assert result.isValid() and len(result.Faces) == 1, 'Keep a single complete wrist face'
    assert result.isValid() and len(result.Faces) == 1
    result = result.Faces[0]
    assert result.common(doc.Body.Shape).Area < 1e-7
    assert result.distToShape(doc.Body.Shape)[0] >= gap-1e-6
    assert result.common(doc.ThumbBody.Shape).Area < 1e-7
    assert result.distToShape(doc.ThumbBody.Shape)[0] >= gap-1e-6
    assert result.cut(face).Area < 1e-6
    for number in preserved:
        upper = face.Edges[number-1]
        assert max(edge.common(upper).Length for edge in result.Edges) >= upper.Length-1e-6
    for target in targets:
        mating = doc.getObject(target['feature']).Shape.getElement(target['face'])
        target['actual_gap_mm'] = result.distToShape(mating)[0]
        assert target['actual_gap_mm'] >= gap-1e-6
    return result, targets


def _audit_seams(trimmed, fitted, source_names, deferred=()):
    """Every retained part of an original shared seam must agree on both sides."""
    def disjoint(a, b):
        return (a.XMax < b.XMin-1e-5 or b.XMax < a.XMin-1e-5 or
                a.YMax < b.YMin-1e-5 or b.YMax < a.YMin-1e-5 or
                a.ZMax < b.ZMin-1e-5 or b.ZMax < a.ZMin-1e-5)

    seams = []
    for i, original in enumerate(trimmed):
        for j in range(i+1, len(trimmed)):
            if frozenset([source_names[i],source_names[j]]) in deferred:
                continue
            if disjoint(original.BoundBox, trimmed[j].BoundBox):
                continue
            shared = []
            for edge in original.Edges:
                for other in trimmed[j].Edges:
                    if disjoint(edge.BoundBox, other.BoundBox):
                        continue
                    overlap = edge.common(other)
                    if overlap.Length > .01:
                        shared.extend(overlap.Edges)
            if not shared:
                continue
            left = sum(segment.common(edge).Length for segment in shared for edge in fitted[i].Edges
                       if not disjoint(segment.BoundBox, edge.BoundBox))
            right = sum(segment.common(edge).Length for segment in shared for edge in fitted[j].Edges
                        if not disjoint(segment.BoundBox, edge.BoundBox))
            assert abs(left-right) < 1e-4, (source_names[i], source_names[j], left, right)
            seams.append({'source_faces': [source_names[i], source_names[j]],
                          'retained_length_mm': (left+right)*.5,
                          'length_mismatch_mm': abs(left-right)})
    assert seams, 'No reference seams were found'
    return seams


def compute_fit(doc, root):
    """Keep the approved tail trims and rebuild only explicitly recorded regions."""
    recipe = json.loads((root/'wrist-rest-surfaces-recipe.json').read_text())
    before = _signature(doc)
    group = doc.getObject('WristRestFittedSurfaces')
    gap = group.AssemblyGap.Value if group is not None else .3
    fit_recipe_path = root/'wrist-rest-fit-recipe.json'
    fit_recipe = json.loads(fit_recipe_path.read_text()) if fit_recipe_path.exists() else {'regions': []}
    faces = list(Part.read(str(root/recipe['snapshot'])).Faces)
    source_names = list(recipe['source_faces'])
    main_index = source_names.index(recipe['main_face'])
    left_index = source_names.index('Face2208')
    preserved_overrides = {}
    if fit_recipe.get('extend_left_surface'):
        index = source_names.index('Face3933')
        faces[index], faces[left_index], left_curve, preserved = _extend_left_surface(faces[index], faces[left_index])
        preserved_overrides['Face3933'] = preserved
    else:
        faces[left_index], left_curve = _trim_tail(
            faces[left_index], doc.WristRestSurface_Face2208.Shape.getElement('Edge10'), False, 'front')
    if fit_recipe.get('extend_right_surface'):
        index = source_names.index('Face3930')
        faces[index], faces[main_index], right_curve = _extend_right_surface(
            faces[index], faces[main_index], fit_recipe.get('continue_right_lower_tangent', False))
    else:
        faces[main_index], right_curve = _trim_tail(
            faces[main_index], doc.WristRestSurface_Face3930.Shape.getElement('Edge5'), True, 'largest')
    front_contour = None
    if fit_recipe.get('front_contour_ellipse'):
        faces[main_index], front_contour, ellipse, lifted = _elliptic_front_contour(
            faces[main_index], fit_recipe['front_contour_ellipse'])
        ellipse.exportBrep(str(root/'Reference'/'WristRest-Front-Ellipse-Plan.brep'))
        lifted.exportBrep(str(root/'Reference'/'WristRest-Front-Ellipse-On-Skin.brep'))
    removed = fit_recipe.get('removed_source_faces', [])
    kept = [(name, face) for name, face in zip(source_names, faces) if name not in removed]
    source_names = [name for name, face in kept]
    faces = [face for name, face in kept]
    main_index = source_names.index(recipe['main_face'])
    trimmed = Part.makeCompound(faces)
    trimmed.exportBrep(str(root/'Reference'/'WristRest-Trimmed-Surfaces.brep'))
    fitted_regions = {}
    targets = []
    for region in fit_recipe['regions']:
        region = dict(region)
        if region['source_face'] in preserved_overrides:
            region['preserved_edges'] = preserved_overrides[region['source_face']]
        index = source_names.index(region['source_face'])
        faces[index], references = _fit_selected_region(doc, faces[index], region, gap)
        fitted_regions[region['source_face']] = region
        targets.extend(references)
    front_round = None
    if fit_recipe.get('front_round'):
        settings = fit_recipe['front_round']
        index = source_names.index(settings['source_face'])
        script = root/('wrist_round_profile.py' if settings.get('normal_depth_mm') else 'wrist_front_round.py')
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        faces[index], front_round = namespace['build_round'](faces[main_index], faces[index], settings)
    side_plane_trim = None
    if fit_recipe.get('side_plane_trim'):
        assert front_round and front_round.get('terminal_side_plane_normal')
        script = root/'wrist_plane_trim.py'
        namespace = {}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        faces,side_plane_trim = namespace['trim_to_side_plane'](
            faces,source_names,front_round,fit_recipe['side_plane_trim'])
    combined = Part.makeCompound(faces)
    face_count = sum(len(shape.Faces) for shape in faces)
    assert combined.isValid() and len(combined.Faces) == face_count and not combined.Solids
    finalized = bool(fit_recipe.get('finalized'))
    deferred = [frozenset(['Face3933','Face2208'])] if fit_recipe.get('lower_contour_match',{}).get('enabled') else []
    seams = _audit_seams(trimmed.Faces, faces, source_names,deferred) if finalized else []
    reports = []
    snapshot_index = 0
    for index, face in enumerate(faces):
        reports.append({'source_face': source_names[index],
                        'snapshot_first_face': snapshot_index, 'face_count': len(face.Faces),
                        'shell': face.ShapeType == 'Shell',
                        'added_mating_faces': 0, 'area_mm2': face.Area,
                        'fit_method': fitted_regions[source_names[index]]['method'] if source_names[index] in fitted_regions else None,
                        'base_gap_mm': face.distToShape(doc.Body.Shape)[0],
                        'thumb_gap_mm': face.distToShape(doc.ThumbBody.Shape)[0]})
        snapshot_index += len(face.Faces)
    if finalized:
        assert all(surface['base_gap_mm'] >= gap-1e-6 and surface['thumb_gap_mm'] >= gap-1e-6
                   for surface in reports)
    combined.exportBrep(str(root/'Reference'/'WristRest-Fitted-Surfaces.brep'))
    Part.makeCompound([left_curve, right_curve]).exportBrep(
        str(root/'Reference'/'WristRest-Trim-Extensions.brep'))
    report = {
        'status': 'complete' if finalized else ('selected_regions_fitted' if fitted_regions else 'trim_only_pending_whole_face_rebuild'),
        'deferred_contour_seams': [sorted(pair) for pair in deferred],
        'all_surfaces_checked': finalized, 'seams': seams,
        'rejected_local_pocket_method_disabled': True,
        'snapshot': 'Reference/WristRest-Fitted-Surfaces.brep',
        'source_signature': before, 'assembly_gap_mm': gap,
        'left_extension_mm': left_curve.Length, 'right_extension_mm': right_curve.Length,
        'source_faces': source_names, 'main_index': main_index,
        'removed_source_faces': removed, 'left_surface_extended': bool(fit_recipe.get('extend_left_surface')),
        'right_surface_extended': bool(fit_recipe.get('extend_right_surface')),
        'right_lower_tangent_continued': bool(fit_recipe.get('continue_right_lower_tangent')),
        'front_contour_ellipse': front_contour,
        'front_round': front_round,
        'side_plane_trim': side_plane_trim,
        'surfaces': reports, 'targets': targets, 'fitted_source_surface_count': len(fitted_regions),
        'final_face_count': face_count, 'native_surfaces_only': True,
        'minimum_base_gap_mm': combined.distToShape(doc.Body.Shape)[0],
        'minimum_thumb_gap_mm': combined.distToShape(doc.ThumbBody.Shape)[0],
        'base_and_thumb_unchanged': True,
        'both_tail_cuts_follow_surface_extensions': True,
    }
    _check_signature(doc, before)
    (root/'wrist-rest-fit-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def build_fit(doc, root, recompute=True):
    if recompute:
        report = compute_fit(doc, root)
    else:
        report = json.loads((root/'wrist-rest-fit-report.json').read_text())
    _check_signature(doc, report['source_signature'])
    snapshot = Part.read(str(root/report['snapshot']))
    assert len(snapshot.Faces) == report['final_face_count']
    group = doc.getObject('WristRestFittedSurfaces')
    if group is None:
        group = doc.addObject('App::DocumentObjectGroup', 'WristRestFittedSurfaces')
        group.addProperty('App::PropertyLength', 'AssemblyGap', 'Fit')
        group.addProperty('App::PropertyLinkHidden', 'SourceSurfaces', 'Source')
        group.addProperty('App::PropertyLinkSubListHidden', 'MatingFaces', 'Fit')
    trimmed_only = report.get('status') == 'trim_only_pending_whole_face_rebuild'
    complete = report.get('status') == 'complete'
    group.Label = 'Кисть — поверхности с зазором 0,3 мм' if complete else ('Кисть — обрезанные поверхности' if trimmed_only else 'Кисть — обрезка и подгонка выбранных участков')
    if 'FitMode' not in group.PropertiesList:
        group.addProperty('App::PropertyString', 'FitMode', 'Fit')
    group.FitMode = 'Complete skin checked against Base and Thumb; shared seams verified' if complete else ('Trimmed original skin; whole-face reconstruction pending' if trimmed_only else 'Selected whole surfaces retrimmed to clearance planes')
    group.AssemblyGap = report['assembly_gap_mm']
    group.SourceSurfaces = doc.WristRestSurfaces
    references = {}
    for target in report['targets']:
        names = references.setdefault(target['feature'], [])
        if target['face'] not in names:
            names.append(target['face'])
    group.MatingFaces = [(doc.getObject(name), faces) for name, faces in references.items()]
    for source in report.get('removed_source_faces', []):
        obsolete = doc.getObject('WristRestFitted_'+source)
        if obsolete is not None:
            doc.removeObject(obsolete.Name)
    objects = []
    for index, surface in enumerate(report['surfaces']):
        main = index == report['main_index']
        name = 'WristRestFittedUpperSurface' if main else 'WristRestFitted_'+surface['source_face']
        obj = doc.getObject(name)
        if obj is None:
            obj = doc.addObject('Part::Feature', name)
            obj.addProperty('App::PropertyString', 'SourceFace', 'Source')
            obj.addProperty('App::PropertyLength', 'AssemblyGap', 'Fit')
        fitted = bool(surface.get('fit_method'))
        suffix = (' · согласовано' if fitted else ' · проверено') if complete else (' · зазор 0,3 мм' if fitted else ' · исходная обрезанная поверхность')
        obj.Label = 'Кисть — основная поверхность, хвост обрезан' if main else 'Кисть — '+surface['source_face']+suffix
        if report.get('front_round') and surface['source_face'] == 'Face3946':
            profile = report['front_round']
            if profile.get('normal_depth_mm'):
                obj.Label = 'Кисть — эллиптическая боковина, глубина 3 мм'
                for prop,kind in [('NormalDepth','App::PropertyLength'),
                                  ('ProfileWidth','App::PropertyLength'),
                                  ('AverageUpperNormal','App::PropertyVector')]:
                    if prop not in obj.PropertiesList:
                        obj.addProperty(kind,prop,'Profile')
                    obj.setEditorMode(prop,1)
                obj.NormalDepth = profile['normal_depth_mm']
                obj.ProfileWidth = profile['profile_width_mm']
                obj.AverageUpperNormal = App.Vector(*profile['average_upper_plane_normal'])
            else:
                radius = ('%.2f' % profile['profile_radius_mm']).replace('.', ',')
                obj.Label = 'Кисть — скруглённая боковина R'+radius
        obj.SourceFace = surface['source_face']
        obj.AssemblyGap = report['assembly_gap_mm']
        start, count = surface['snapshot_first_face'], surface['face_count']
        pieces = snapshot.Faces[start:start+count]
        if surface.get('shell'):
            obj.Shape = Part.makeShell(pieces)
        else:
            obj.Shape = pieces[0].copy() if count == 1 else Part.makeCompound(pieces)
        obj.recompute()
        assert obj.Shape.isValid() and len(obj.Shape.Solids) == 0
        obj.Visibility = True
        if App.GuiUp:
            material = App.Material()
            material.DiffuseColor = (.86, .73, .49) if main else (.94, .72, .42)
            obj.ViewObject.ShapeAppearance = [material]
            obj.ViewObject.Transparency = 30 if main else 20
            obj.ViewObject.LineColor = (.35, .26, .13)
            obj.ViewObject.LineWidth = 1.5
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Deviation = .1
        objects.append(obj)
    group.Group = objects
    doc.WristRestSurfaces.Visibility = False
    doc.WristRestContour.Visibility = False
    group.Visibility = True
    fit_settings = json.loads((root/'wrist-rest-fit-recipe.json').read_text())
    if fit_settings.get('side_extension',{}).get('enabled',True) and fit_settings.get('side_extension'):
        script=root/'wrist_side_extension.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_extension'](doc,root,fit_settings['side_extension'])
    if fit_settings.get('rear_curve_extension',{}).get('enabled',True) and fit_settings.get('rear_curve_extension'):
        script = root/'wrist_rear_curve.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_extension'](doc, root, fit_settings['rear_curve_extension'])
    elif doc.getObject('WristRearCurveExtension'):
        doc.WristRearCurveExtension.Visibility = False
        doc.WristRearCurveExtension.SourceEdge = None
        doc.WristRearCurveExtension.TargetEdge = None
    if fit_settings.get('side_tangent_plane'):
        script = root/'wrist_tangent_plane.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_plane'](doc,root)
    if fit_settings.get('contour_blend'):
        script=root/'wrist_contour_blend.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_contour'](doc,root,fit_settings['contour_blend'])
    if fit_settings.get('cap_corner_adjustment'):
        script=root/'wrist_cap_corner.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_corner'](doc,root,fit_settings['cap_corner_adjustment'])
    if fit_settings.get('lower_contour_match',{}).get('enabled',True) and fit_settings.get('lower_contour_match'):
        script=root/'wrist_lower_extrusion.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['apply_lower'](doc,root,fit_settings['lower_contour_match'],_fit_selected_region)
    if fit_settings.get('side_closing_edge',{}).get('enabled',True) and fit_settings.get('side_closing_edge'):
        script=root/'wrist_closing_edge.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_edge'](doc,fit_settings['side_closing_edge'])
    if fit_settings.get('side_transition',{}).get('enabled',True) and fit_settings.get('side_transition'):
        script=root/'wrist_side_transition.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_transition'](doc,root,fit_settings['side_transition'])
    elif doc.getObject('WristSideTransition'):
        doc.removeObject('WristSideTransition')
    if fit_settings.get('side_planar_continuation',{}).get('enabled',True) and fit_settings.get('side_planar_continuation'):
        script=root/'wrist_planar_continuation.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_continuation'](doc,root,fit_settings['side_planar_continuation'])
    if fit_settings.get('relaxed_side_transition',{}).get('enabled',True) and fit_settings.get('relaxed_side_transition'):
        script=root/'wrist_relaxed_transition.py'
        namespace={'__file__':str(script)}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_transition'](doc,root,fit_settings['relaxed_side_transition'])
    elif doc.getObject('WristSideRelaxedTransition'):
        doc.removeObject('WristSideRelaxedTransition')
    if fit_settings.get('fair_side_transition',{}).get('enabled',True) and fit_settings.get('fair_side_transition'):
        script=root/'wrist_fair_transition.py'
        namespace={'__file__':str(script)}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_transition'](doc,root,fit_settings['fair_side_transition'])
    elif doc.getObject('WristSideFairTransition'):
        doc.removeObject('WristSideFairTransition')
    if fit_settings.get('cap_upper_join'):
        script=root/'wrist_cap_upper_join.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_join'](doc,root,fit_settings['cap_upper_join'])
    if fit_settings.get('parallel_red_plane'):
        script=root/'wrist_parallel_red_plane.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_plane'](doc,root,fit_settings['parallel_red_plane'])
    if fit_settings.get('red_plane_trim'):
        script=root/'wrist_red_plane_trim.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_trim'](doc,root,fit_settings['red_plane_trim'])
    if fit_settings.get('upper_to_red'):
        script=root/'wrist_upper_to_red.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_extension'](doc,root,fit_settings['upper_to_red'])
    if fit_settings.get('cad_continuity'):
        script=root/'wrist_cad_continuity.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_heal'](doc,root,fit_settings['cad_continuity'])
    if fit_settings.get('side_track_extension',{}).get('enabled',True) and fit_settings.get('side_track_extension'):
        script=root/'wrist_side_track.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_extension'](doc,root,fit_settings['side_track_extension'])
    if fit_settings.get('sharp_wrist_junction',{}).get('enabled',False):
        script=root/'wrist_sharp_junction.py'
        namespace={}
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        namespace['build_junction'](doc,root,fit_settings['sharp_wrist_junction'])
    _check_signature(doc, report['source_signature'])
    return report
