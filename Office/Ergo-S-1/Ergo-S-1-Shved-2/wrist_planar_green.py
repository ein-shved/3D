"""Replace the four selected side patches with analytic faces in the green datum."""
from pathlib import Path
import json
import subprocess
import tempfile
import FreeCAD as App
import Part
from wrist_rear_skirt import signature

FACES = [92, 104, 105, 106]


def projected_edges(source, plane):
    selected = [source.Faces[i-1] for i in FACES]
    changed = []
    for edge in source.Edges:
        if not any(any(edge.isSame(q) for q in face.Edges) for face in selected):
            continue
        curve = edge.Curve.copy()
        if isinstance(curve, Part.BSplineCurve):
            curve.segment(edge.FirstParameter, edge.LastParameter)
            for i, pole in enumerate(curve.getPoles(), 1):
                curve.setPole(i, plane.value(*plane.parameter(pole)))
            replacement = curve.toShape()
        elif isinstance(curve, Part.Line):
            a, b = [plane.value(*plane.parameter(edge.valueAt(t)))
                    for t in [edge.FirstParameter, edge.LastParameter]]
            replacement = Part.makeLine(a, b)
        else:
            raise RuntimeError('Unexpected side boundary type: '+type(curve).__name__)
        changed.append((edge, replacement))
    return changed


def projected_skin(source, plane):
    from wrist_skin_cleanup import _face
    changed = projected_edges(source, plane)
    def substitute(edge):
        for old, new in changed:
            if edge.isSame(old):
                result = new.copy()
                if edge.Orientation == 'Reversed':
                    result.reverse()
                return result
        try:
            edge.Curve
        except TypeError:
            # The imported C1 corner has a collapsed edge with one vertex
            # and only a pcurve. The rebuilt corner closes at a shared vertex.
            assert len(edge.Vertexes) == 1 and edge.Length < .004
            return None
        return edge.copy()
    faces, neighbours = [], []
    for number, face in enumerate(source.Faces, 1):
        touches = any(any(edge.isSame(old) for old, _ in changed) for edge in face.Edges)
        if not touches:
            faces.append(face)
            continue
        edges = [replacement for edge in face.Edges
                 if (replacement := substitute(edge)) is not None]
        support = plane if number in FACES else face.Surface
        faces.append(_face(support, edges, face))
        if number not in FACES:
            neighbours.append(number)
    result = Part.makeSolid(Part.makeShell(faces))
    if result.Volume < 0:
        result.reverse()
    assert result.isClosed() and result.isValid() and len(result.Solids) == 1
    return result, neighbours


def planar_report(shape, datum):
    origin, normal = datum.Surface.Position, datum.normalAt(0, 0)
    details = []
    for number in FACES:
        face = shape.Faces[number-1]
        assert isinstance(face.Surface, Part.Plane)
        assert abs(face.normalAt(0, 0).dot(normal)) > 1.-1e-12
        points = [v.Point for v in face.Vertexes]
        for edge in face.Edges:
            points.extend(edge.valueAt(edge.FirstParameter+
                (edge.LastParameter-edge.FirstParameter)*i/30) for i in range(31))
        error = max(abs((point-origin).dot(normal)) for point in points)
        assert error < 1e-8
        # All edges of each patch are shared with an adjacent face in the solid.
        for edge in face.Edges:
            assert sum(any(edge.isSame(q) for q in other.Edges)
                       for other in shape.Faces) == 2
        details.append(dict(face=number, surface='Plane', maximum_datum_error_mm=error))
    return details


def material_comparison(source, result):
    import MeshPart
    meshes = [MeshPart.meshFromShape(Shape=shape, LinearDeflection=.015,
              AngularDeflection=.12, Relative=False) for shape in [source, result]]
    volumes = [mesh.Volume for mesh in meshes]
    # Equal meshing settings avoid the parameterisation sensitivity of the
    # imported high-degree surfaces' default CAD volume quadrature.
    assert abs(volumes[1]-volumes[0]) < 2.
    return dict(reference_mesh_volume_mm3=volumes[0],
                result_mesh_volume_mm3=volumes[1],
                mesh_volume_change_mm3=volumes[1]-volumes[0])


def rebuild_cache(root):
    import MeshPart
    from wrist_solid import compile_helper
    root = Path(root)
    refs = root/'Reference/Wrist-Planar-Green-Side'
    refs.mkdir(exist_ok=True)
    source = Part.read(str(root/'Reference/Wrist-Skirt-Chamfers/WristSkirtChamfers.brep'))
    assert len(source.Faces) == 106 and abs(source.Volume-55425.461593599226) < .02
    datum = Part.read(str(refs/'GreenPlane.brep')).Faces[0]
    raw, neighbours = projected_skin(source, datum.Surface)
    with tempfile.TemporaryDirectory(prefix='wrist-planar-green-') as work:
        work = Path(work)
        raw.exportBrep(str(work/'raw.brep'))
        binary = compile_helper(root, work, source='wrist_planar_green_occt.cpp')
        process = subprocess.run([str(binary), str(work/'raw.brep'),
            str(refs/'GreenPlane.brep'), str(work/'result.brep')],
            capture_output=True, text=True, check=True)
        result = Part.read(str(work/'result.brep'))
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    details = planar_report(result, datum)
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.04,
                                  AngularDeflection=.18, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    report = dict(source=signature(source), result=signature(result),
        datum='WristSideTangentPlane', datum_origin=list(datum.Surface.Position),
        datum_normal=list(datum.normalAt(0, 0)), planar_faces=details,
        retrimmed_neighbour_faces=neighbours, single_closed_solid=True,
        bop_checked=True, mesh_closed=True, mesh_self_intersections=False,
        sliced=False, kernel_output=process.stdout)
    report.update(material_comparison(source, result))
    result.exportBrep(str(refs/'WristPlanarGreenSide.brep'))
    (root/'wrist-planar-green-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-planar-green-report.json').read_text())
    source, body, datum = doc.WristSkirtChamfers, doc.WristBody, doc.WristSideTangentPlane
    expected, actual = report['source'], signature(source.Shape)
    assert expected['faces'] == actual['faces'] and abs(expected['volume']-actual['volume']) < .02
    plane = datum.Shape.Faces[0]
    normal = App.Vector(*report['datum_normal'])
    assert abs(plane.normalAt(0, 0).dot(normal)) > 1.-1e-12
    assert abs((plane.Surface.Position-App.Vector(*report['datum_origin'])).dot(normal)) < 1e-8
    obj = doc.getObject('WristPlanarGreenSide')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristPlanarGreenSide')
    if App.GuiUp:
        settings = {p:getattr(body.ViewObject, p) for p in
            ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']}
        appearance = list(source.ViewObject.ShapeAppearance)
    obj.Shape = Part.read(str(root/'Reference/Wrist-Planar-Green-Side/WristPlanarGreenSide.brep'))
    obj.Label = 'Кисть — плоская боковина в зелёной плоскости'
    props = [('Source', 'App::PropertyLink', source),
             ('GreenDatum', 'App::PropertyLink', datum),
             ('PlanarFaces', 'App::PropertyString', ', '.join('Face'+str(i) for i in FACES)),
             ('BOPChecked', 'App::PropertyBool', True)]
    for name, kind, value in props:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Planar side')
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
    if doc.getObject('WristPlanarSideRefine') is not None:
        from wrist_planar_side_refine import apply_cached as apply_side_refine
        apply_side_refine(doc, root)
    return report
