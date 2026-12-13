"""Continuous skirt bands, no cap slivers, and no redundant seam vertices."""
from pathlib import Path
import json
import subprocess
import tempfile
import math
import FreeCAD as App
import Part
import numpy as np
from wrist_rear_skirt import signature

GROUPS = [[42, 41, 68], [43, 76, 67, 78, 77],
          [11, 44, 66], [45, 79, 65, 80, 85]]
ARTIFACTS = [77, 78, 80, 85]
DEGREE = 8


def input_sections(root, plane):
    from wrist_skirt_chamfers import bevel_piece
    data = []
    for number in [1, 2, 3]:
        piece = Part.read(str(root/'Reference/Wrist-Rear-Skirt'/('SkirtPiece'+str(number)+'.brep')))
        bevel, _ = bevel_piece(piece)
        inside, inner_bevel, bottom, outer_bevel = [bevel.Faces[k].Surface for k in [1, 2, 3, 4]]
        curves = [surface.vIso(v) for surface, v in
            [(inside, 0), (inside, 1), (inner_bevel, 1), (bottom, 1), (outer_bevel, 1)]]
        for curve in curves:
            curve.increaseDegree(DEGREE)
        template = curves[0]
        assert all(c.getKnots() == template.getKnots() and c.Degree == DEGREE for c in curves)
        grid = np.stack([np.array([tuple(p) for p in curve.getPoles()]) for curve in curves], axis=1)
        if number > 1:
            for i in range(len(grid)):
                point = App.Vector(*grid[i, -1])
                grid[i, -1] = tuple(plane.value(*plane.parameter(point)))
        data.append(dict(poles=grid, knots=template.getKnots(),
                         mults=template.getMultiplicities(), degree=DEGREE))
    return data


def endpoint_speed(section, first):
    points = section['poles'].mean(axis=1)
    knots = section['knots']
    if first:
        derivative = (points[1]-points[0])*DEGREE/(knots[1]-knots[0])
    else:
        derivative = (points[-1]-points[-2])*DEGREE/(knots[-1]-knots[-2])
    return np.linalg.norm(derivative)


def track_curve(master, column):
    curve = Part.BSplineCurve()
    curve.buildFromPolesMultsKnots(
        [master.getPole(i+1, column+1) for i in range(master.NbUPoles)],
        master.getUMultiplicities(), master.getUKnots(), False, DEGREE)
    return curve


def master_tracks(data, plane):
    original = [{**section, 'poles':section['poles'].copy()} for section in data]
    for a, b in zip(data, data[1:]):
        common = (a['poles'][-1]+b['poles'][0])*.5
        point = App.Vector(*common[-1])
        common[-1] = tuple(plane.value(*plane.parameter(point)))
        a['poles'][-1], b['poles'][0] = common, common
    poles = data[0]['poles']
    knots, mults = list(data[0]['knots']), list(data[0]['mults'])
    scales, offsets, joins = [1.], [0.], []
    for a, b in zip(data, data[1:]):
        scale = float(scales[-1]*endpoint_speed(b, True)/endpoint_speed(a, False))
        offset = knots[-1]-b['knots'][0]*scale
        joins.append(knots[-1])
        scales.append(scale)
        offsets.append(offset)
        poles = np.concatenate([poles, b['poles'][1:]], axis=0)
        knots += list(np.array(b['knots'][1:])*scale+offset)
        mults = mults[:-1]+[DEGREE]+b['mults'][1:]
    master = Part.BSplineSurface()
    master.buildFromPolesMultsKnots(
        [[App.Vector(*point) for point in row] for row in poles],
        mults, [5, 5], knots, [0., 1.], False, False, DEGREE, 4)
    tolerances = []
    for knot in joins:
        for tolerance in [1e-7, 1e-6, 1e-5, .0001, .001]:
            trial = master.copy()
            index = min(range(len(trial.getUKnots())),
                        key=lambda i:abs(trial.getUKnots()[i]-knot))+1
            if trial.removeUKnot(index, DEGREE-1, tolerance):
                master = trial
                tolerances.append(tolerance)
                break
        else:
            raise RuntimeError('Skirt join cannot be smoothed within 0.001 mm')
    # All control points influencing the straight side of the shoulder must
    # be in the datum, including the shared tangent at its beginning.
    full_knots = [k for k, m in zip(master.getUKnots(), master.getUMultiplicities())
                  for _ in range(m)]
    for i in range(master.NbUPoles):
        if full_knots[i+DEGREE+1] > joins[0]+1e-10:
            point = master.getPole(i+1, 5)
            master.setPole(i+1, 5, plane.value(*plane.parameter(point)))
    assert max(master.getUMultiplicities()[1:-1]) <= DEGREE-1
    error = 0.
    for section, scale, offset in zip(original, scales, offsets):
        for column in range(5):
            old = Part.BSplineCurve()
            old.buildFromPolesMultsKnots(
                [App.Vector(*row[column]) for row in section['poles']],
                section['mults'], section['knots'], False, DEGREE)
            new = track_curve(master, column)
            for t in np.linspace(old.FirstParameter, old.LastParameter, 201):
                error = max(error, (old.value(float(t))-new.value(float(t*scale+offset))).Length)
    assert error < .002
    return master, joins, dict(join_continuity='C1',
        knot_removal_tolerances_mm=tolerances, sampled_track_change_mm=error)


def strip_surface(master, column):
    surface = Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(
        [[master.getPole(i+1, column+1), master.getPole(i+1, column+2)]
         for i in range(master.NbUPoles)],
        master.getUMultiplicities(), [2, 2], master.getUKnots(), [0., 1.],
        False, False, DEGREE, 1)
    return surface


def boundary_replacements(source, master, joins):
    replacements = []
    for column, ids in [(1, [157, 154, 207]), (2, [63, 161, 205]),
                        (3, [65, 160, 202]), (4, [163]), (4, [219, 203])]:
        curve = track_curve(master, column)
        parameters = [curve.parameter(vertex.Point) for number in ids
                      for vertex in source.Edges[number-1].Vertexes]
        lo, hi = master.getUKnots()[0], max(parameters)
        if ids == [163]:
            hi = joins[0]
        elif ids == [219, 203]:
            lo = joins[0]
        curve.segment(max(lo, curve.FirstParameter), min(hi, curve.LastParameter))
        replacements.append((ids, curve.toShape()))
    shoulder = track_curve(master, 4).value(joins[0])
    top = max([v.Point for v in source.Edges[220].Vertexes],
              key=lambda point:(point-shoulder).Length)
    replacements.append(([221], Part.makeLine(top, shoulder)))
    return replacements


def replace_edges(source, edges, replacements):
    result, used = [], set()
    for edge in edges:
        number = next(i+1 for i, old in enumerate(source.Edges) if edge.isSame(old))
        for j, (ids, replacement) in enumerate(replacements):
            if number in ids:
                if j not in used:
                    result.append(replacement)
                    used.add(j)
                break
        else:
            result.append(edge)
    return result


def trimmed_face(surface, edges, reference):
    from wrist_skin_cleanup import _face
    face = _face(surface, edges, reference)
    point = reference.CenterOfMass
    uv, old_uv = surface.parameter(point), reference.Surface.parameter(point)
    if face.normalAt(*uv).dot(reference.normalAt(*old_uv)) < 0:
        face.reverse()
    return face


def build_skin(root, source, plane):
    master, joins, details = master_tracks(input_sections(root, plane), plane)
    replacements = boundary_replacements(source, master, joins)
    bands = []
    for column, ids in enumerate(GROUPS):
        old_faces = [source.Faces[i-1] for i in ids]
        edges = [edge for face in old_faces for edge in face.Edges
                 if sum(any(edge.isSame(q) for q in other.Edges) for other in old_faces) == 1]
        bands.append(trimmed_face(strip_surface(master, column),
                     replace_edges(source, edges, replacements), old_faces[0]))
    removed = {i for ids in GROUPS for i in ids}
    kept_ids = [i for i in range(1, len(source.Faces)+1) if i not in removed]
    faces = []
    for number in kept_ids:
        face = source.Faces[number-1]
        if number == 81:
            surface = Part.makeRuledSurface(replacements[3][1], source.Edges[171]).Surface
            face = trimmed_face(surface, replace_edges(source, face.Edges, replacements), face)
        elif number == 103:
            face = trimmed_face(face.Surface, replace_edges(source, face.Edges, replacements), face)
        faces.append(face)
    result = Part.makeSolid(Part.makeShell(faces+bands))
    if result.Volume < 0:
        result.reverse()
    assert result.isClosed() and result.isValid() and len(result.Solids) == 1
    eligible = [kept_ids.index(81)+1, kept_ids.index(103)+1] + list(
        range(len(kept_ids)+1, len(kept_ids)+5))
    vertices = []
    for number in eligible:
        for vertex in result.Faces[number-1].Vertexes:
            if not any(vertex.isSame(old) for old in vertices):
                vertices.append(vertex)
    return result, vertices, bands, details


def green_report(shape, datum):
    normal, origin = datum.normalAt(0, 0), datum.Surface.Position
    found = []
    for number, face in enumerate(shape.Faces, 1):
        if not isinstance(face.Surface, Part.Plane):
            continue
        if abs(face.normalAt(0, 0).dot(normal)) < 1-1e-12:
            continue
        if abs((face.Surface.Position-origin).dot(normal)) > 1e-8:
            continue
        points = [v.Point for v in face.Vertexes]
        points += [edge.valueAt(edge.FirstParameter+(edge.LastParameter-edge.FirstParameter)*i/30)
                   for edge in face.Edges for i in range(31)]
        error = max(abs((point-origin).dot(normal)) for point in points)
        assert error < 1e-8
        found.append(dict(face=number, surface='Plane', maximum_datum_error_mm=error))
    assert len(found) == 1
    return found[0]


def local_topology_report(source, result, bands, green):
    outside = min(range(1, len(result.Faces)+1), key=lambda i:
        (result.Faces[i-1].CenterOfMass-source.Faces[80].CenterOfMass).Length)
    face_ids = bands+[green['face'], outside]
    vertices = []
    for number in face_ids:
        for vertex in result.Faces[number-1].Vertexes:
            if not any(vertex.isSame(old) for old in vertices):
                vertices.append(vertex)
    redundant = []
    for vertex in vertices:
        edges = [edge for edge in result.Edges
                 if any(vertex.isSame(q) for q in edge.Vertexes)]
        if len(edges) != 2:
            continue
        owners = [[i for i, face in enumerate(result.Faces)
                   if any(edge.isSame(q) for q in face.Edges)] for edge in edges]
        if len(owners[0]) != 2 or owners[0] != owners[1]:
            continue
        tangents = []
        for edge in edges:
            t = min([edge.FirstParameter, edge.LastParameter],
                    key=lambda t:(edge.valueAt(t)-vertex.Point).Length)
            tangents.append(edge.tangentAt(t))
        angle = math.acos(min(1., abs(tangents[0].dot(tangents[1]))))
        if angle < .003:
            redundant.append(list(vertex.Point))
    assert not redundant
    native = source.Edges[171]
    rim = min(result.Edges, key=lambda edge:abs(edge.Length-native.Length)+
              (edge.CenterOfMass-native.CenterOfMass).Length)
    error = max((native.valueAt(native.FirstParameter+
        (native.LastParameter-native.FirstParameter)*i/100)-
        rim.valueAt(rim.FirstParameter+(rim.LastParameter-rim.FirstParameter)*i/100)).Length
        for i in range(101))
    assert error < 1e-8
    return dict(audited_skirt_faces=face_ids, remaining_redundant_points=redundant,
                native_upper_rim_curve_error_mm=error)


def rebuild_cache(root):
    import MeshPart
    from wrist_solid import compile_helper
    from wrist_refine import same_support
    root = Path(root)
    source = Part.read(str(root/'Reference/Wrist-Planar-Side-Refine/WristPlanarSideRefine.brep'))
    assert len(source.Faces) == 103 and isinstance(source.Faces[102].Surface, Part.Plane)
    assert all(source.Faces[i-1].Area < .0001 for i in ARTIFACTS)
    datum = Part.read(str(root/'Reference/Wrist-Planar-Green-Side/GreenPlane.brep')).Faces[0]
    raw, eligible, bands, details = build_skin(root, source, datum.Surface)
    with tempfile.TemporaryDirectory(prefix='wrist-skirt-seams-') as work:
        work = Path(work)
        raw.exportBrep(str(work/'raw.brep'))
        (work/'vertices.txt').write_text('\n'.join(' '.join(str(x) for x in v.Point)
                                                  for v in eligible)+'\n')
        binary = compile_helper(root, work, source='wrist_skirt_seams_occt.cpp')
        process = subprocess.run([str(binary), str(work/'raw.brep'),
            str(work/'vertices.txt'), str(work/'result.brep')],
            check=True, capture_output=True, text=True)
        result = Part.read(str(work/'result.brep'))
    assert len(result.Faces) == 91 and len(result.Solids) == 1
    assert result.isValid() and result.isClosed()
    result.check(True)
    assert not any(face.Area < .0001 for face in result.Faces)
    green = green_report(result, datum)
    joined = [[i+1 for i, face in enumerate(result.Faces) if same_support(face, band)]
              for band in bands]
    assert all(len(indices) == 1 for indices in joined)
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.04,
                                  AngularDeflection=.18, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    volumes = [MeshPart.meshFromShape(Shape=shape, LinearDeflection=.015,
               AngularDeflection=.12, Relative=False).Volume for shape in [source, result]]
    assert abs(volumes[1]-volumes[0]) < 2.
    report = dict(source=signature(source), result=signature(result),
        removed_artifact_faces=ARTIFACTS, joined_source_groups=GROUPS,
        joined_band_faces=[indices[0] for indices in joined],
        source_edges=len(source.Edges), result_edges=len(result.Edges),
        source_vertices=len(source.Vertexes), result_vertices=len(result.Vertexes),
        redundant_points_removed_after_band_join=len(raw.Vertexes)-len(result.Vertexes),
        green_plane=green, single_closed_solid=True, bop_checked=True,
        mesh_closed=True, mesh_self_intersections=False, sliced=False,
        reference_mesh_volume_mm3=volumes[0], result_mesh_volume_mm3=volumes[1],
        mesh_volume_change_mm3=volumes[1]-volumes[0], kernel_output=process.stdout, **details)
    report.update(local_topology_report(source, result, report['joined_band_faces'], green))
    refs = root/'Reference/Wrist-Skirt-Seam-Cleanup'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/'WristSkirtSeamCleanup.brep'))
    (root/'wrist-skirt-seam-cleanup-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-skirt-seam-cleanup-report.json').read_text())
    source, body = doc.WristPlanarSideRefine, doc.WristBody
    expected, actual = report['source'], signature(source.Shape)
    assert expected['faces'] == actual['faces'] and abs(expected['area']-actual['area']) < .002
    shape = Part.read(str(root/'Reference/Wrist-Skirt-Seam-Cleanup/WristSkirtSeamCleanup.brep'))
    obj = doc.getObject('WristSkirtSeamCleanup')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristSkirtSeamCleanup')
    if App.GuiUp:
        settings = {p:getattr(body.ViewObject, p) for p in
            ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']}
        materials = list(source.ViewObject.ShapeAppearance)
        centers = [face.CenterOfMass for face in source.Shape.Faces]
        appearance = [materials[min(range(len(centers)), key=lambda j:
            (centers[j]-face.CenterOfMass).Length)] if len(materials) > 1 else materials[0]
            for face in shape.Faces]
    obj.Shape, obj.Label = shape, 'Кисть — непрерывная юбка без паразитных стыков'
    for name, kind, value in [('Source', 'App::PropertyLink', source),
            ('RemovedArtifactFaces', 'App::PropertyString', ', '.join('Face'+str(i) for i in ARTIFACTS)),
            ('RemovedVertices', 'App::PropertyInteger', report['source_vertices']-report['result_vertices']),
            ('JoinedBandContinuity', 'App::PropertyString', 'C1'),
            ('BOPChecked', 'App::PropertyBool', True)]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Skirt seam cleanup')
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
    if doc.getObject('WristUpperRound') is not None:
        from wrist_upper_round import apply_cached as apply_upper_round
        apply_upper_round(doc, root)
    return report
