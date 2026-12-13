"""Refit the wrist's C1-C2 mating planes to the current base, retaining its exterior."""
from pathlib import Path
import json
import math
import subprocess
import tempfile
import numpy as np
import FreeCAD as App
import Part

SOURCE = 'WristExtraBoltSeat'
BASE = 'BaseLeftSurfaceRestore'
FEATURE = 'WristUpdatedBaseFit'
TARGETS = {30, 67}
GAP = .3


def build_geometry(source, base):
    faces, edges = source.Faces, source.Edges
    support = base.Faces[35]
    normal = support.normalAt(0, 0)
    offset = normal.dot(support.CenterOfMass)+GAP
    plane = Part.Plane(normal*offset, normal)
    boundary = {e.hashCode() for i in TARGETS for e in faces[i-1].Edges}
    vertices = {v.hashCode(): v for i in TARGETS for v in faces[i-1].Vertexes}
    incident = {e.hashCode(): [i for i, f in enumerate(faces, 1)
                              if any(q.isSame(e) for q in f.Edges)] for e in edges}
    sections = {}

    def section(a, b):
        key = tuple(sorted([a, b]))
        if key not in sections:
            sections[key] = faces[a-1].Surface.intersectSS(faces[b-1].Surface)
        return sections[key]

    def curve_distance(curve, point):
        return (curve.value(curve.parameter(point))-point).Length

    moved, transverse_curves, moves = {}, {}, []
    for key, vertex in vertices.items():
        transverse = [e for e in edges if e.hashCode() not in boundary
                      and any(v.isSame(vertex) for v in e.Vertexes)]
        assert len(transverse) == 1
        edge = transverse[0]
        if isinstance(edge.Curve, Part.Line):
            a, b = [v.Point for v in edge.Vertexes]
            vector = b-a
            point = a+vector*((offset-normal.dot(a))/normal.dot(vector))
            curve = edge.Curve
        else:
            hits = []
            for candidate in section(*incident[edge.hashCode()]):
                points, _ = candidate.intersectCS(plane)
                for p in points:
                    q = App.Vector(p.X, p.Y, p.Z)
                    hits.append(((q-vertex.Point).Length, q, candidate))
            assert hits
            _, point, curve = min(hits, key=lambda a: a[0])
        moved[key] = point
        transverse_curves[edge.hashCode()] = curve
        moves.append(dict(old=tuple(vertex.Point), new=tuple(point),
                          distance_mm=(point-vertex.Point).Length))

    def destination(point):
        key = min(vertices, key=lambda k: (vertices[k].Point-point).Length)
        return moved[key] if (vertices[key].Point-point).Length < 1e-6 else point

    replacements, fits = {}, []
    for index, edge in enumerate(edges, 1):
        if not any(v.hashCode() in vertices for v in edge.Vertexes):
            replacements[edge.hashCode()] = edge
            continue
        a = destination(edge.valueAt(edge.FirstParameter))
        b = destination(edge.valueAt(edge.LastParameter))
        if edge.hashCode() in boundary:
            adjacent = [i for i in incident[edge.hashCode()] if i not in TARGETS]
            assert len(adjacent) == 1
            curves = faces[adjacent[0]-1].Surface.intersectSS(plane)
            assert curves
            curve = min(curves, key=lambda c: curve_distance(c, a)+curve_distance(c, b))
        else:
            curve = transverse_curves[edge.hashCode()]
        if type(curve).__name__ in ['ArcOfEllipse', 'ArcOfCircle']:
            curve = curve.toShape().Curve
        ta, tb = curve.parameter(a), curve.parameter(b)
        fit = max((curve.value(ta)-a).Length, (curve.value(tb)-b).Length)
        assert fit < .006
        limits = (min(ta, tb), max(ta, tb))
        if isinstance(curve, (Part.Ellipse, Part.Circle)):
            old_mid = edge.valueAt((edge.FirstParameter+edge.LastParameter)/2)
            limits = min([limits, (max(ta, tb), min(ta, tb)+2*math.pi)],
                         key=lambda ts: (curve.value((ts[0]+ts[1])/2)-old_mid).Length)
        replacement = curve.toShape(*limits)
        replacement.fixTolerance(max(edge.getTolerance(1), fit*1.01, 1e-6))
        replacements[edge.hashCode()] = replacement
        fits.append(dict(edge=index, endpoint_fit_error_mm=fit))

    def wire(old):
        if not any(v.hashCode() in vertices for v in old.Vertexes):
            return old
        remaining = [replacements[e.hashCode()].copy() for e in old.Edges]
        for e in remaining:
            if e.Orientation == 'Reversed':
                e.reverse()
        ordered = [remaining.pop(0)]
        tip = ordered[-1].valueAt(ordered[-1].LastParameter)
        while remaining:
            distance, index, reverse = min(
                ((tip-e.valueAt(e.LastParameter if rev else e.FirstParameter)).Length, j, rev)
                for j, e in enumerate(remaining) for rev in [False, True])
            assert distance < .006
            edge = remaining.pop(index)
            if reverse:
                edge.reverse()
            tip = edge.valueAt(edge.FirstParameter if reverse else edge.LastParameter)
            ordered.append(edge)
        new = Part.Wire(ordered)
        assert new.isClosed()
        return new

    rebuilt, modified = [], []
    for index, face in enumerate(faces, 1):
        if not any(v.hashCode() in vertices for v in face.Vertexes):
            rebuilt.append(face)
            continue
        wires = [wire(w) for w in face.Wires]
        new_support = plane if index in TARGETS else face.Surface
        new = Part.Face(new_support, wires[0] if len(wires) == 1 else wires)
        new.fix(1e-6, 1e-7, .006)
        assert new.isValid()
        if new.normalAt(0, 0).dot(face.normalAt(0, 0)) < 0:
            new.reverse()
        rebuilt.append(new)
        modified.append(index)
    shell = Part.makeShell(rebuilt)
    shell.sewShape()
    assert shell.isValid() and shell.isClosed()
    result = Part.makeSolid(shell)
    if result.Volume < 0:
        result.reverse()
    return result, dict(modified_faces=modified, vertex_moves=moves, edge_fits=fits)


def rebuild_cache(root, doc):
    import MeshPart
    from wrist_solid import compile_helper
    root = Path(root)
    source, base = doc.getObject(SOURCE).Shape, doc.getObject(BASE).Shape
    assert len(source.Faces) == 98 and len(base.Faces) == 617
    raw, details = build_geometry(source, base)
    refs = root/'Reference/Wrist-Updated-Base-Fit'
    refs.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='wrist-updated-base-') as work:
        work = Path(work)
        raw.exportBrep(str(work/'raw.brep'))
        binary = compile_helper(root, work, source='wrist_updated_base_fit_occt.cpp')
        process = subprocess.run([str(binary), str(work/'raw.brep'), str(work/'fixed.brep')],
                                 capture_output=True, text=True, check=True)
        result = Part.read(str(work/'fixed.brep'))
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    assert len(result.Faces) == 98
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.04,
                                 AngularDeflection=.18, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    intersections = {name: abs(result.common(doc.getObject(name).Shape).Volume)
                     for name in ['Body', 'ThumbBody']}
    assert all(v < 1e-5 for v in intersections.values()), intersections
    fit = []
    target = base.Faces[35]
    normal = target.normalAt(0, 0)
    for index in sorted(TARGETS):
        face = result.Faces[index-1]
        angle = math.degrees(math.asin(min(1, face.normalAt(0, 0).cross(normal).Length)))
        gap = normal.dot(face.CenterOfMass-target.CenterOfMass)
        assert angle < 1e-8 and abs(gap-GAP) < 1e-7
        fit.append(dict(wrist_face=index, base_face=36, angle_deg=angle, plane_gap_mm=gap))
    # The cylinder at 31 is the existing corner transition, retrimmed on the
    # same support. All actual fastener seats keep their old surfaces/areas.
    seats = [i for i, f in enumerate(source.Faces, 1)
             if i != 31 and isinstance(f.Surface, (Part.Cylinder, Part.Cone))]
    for index in seats:
        a, b = source.Faces[index-1], result.Faces[index-1]
        assert abs(a.Area-b.Area) < .002
        assert (a.CenterOfMass-b.CenterOfMass).Length < .002
    exterior = [1, 2, 18, 19, 20, 21, 34, 35, 40, 42, 65, 66]
    for index in exterior:
        a, b = source.Faces[index-1], result.Faces[index-1]
        if isinstance(a.Surface, Part.BSplineSurface):
            old_poles = np.array([[tuple(p) for p in row] for row in a.Surface.getPoles()])
            new_poles = np.array([[tuple(p) for p in row] for row in b.Surface.getPoles()])
            assert old_poles.shape == new_poles.shape
            assert np.max(np.abs(old_poles-new_poles)) < 1e-8
        assert abs(a.Area-b.Area) < .002
        assert (a.CenterOfMass-b.CenterOfMass).Length < .002
    restored_left_stock = base.cut(doc.BaseLeftPlaneTrim.Shape)
    left_gap = restored_left_stock.distToShape(result)[0]
    assert abs(left_gap-.25) < .005, left_gap
    curved_gap = base.Faces[84].distToShape(result)[0]
    assert abs(curved_gap-.3) < .005, curved_gap
    report = dict(source=SOURCE, base_reference=BASE,
                  source_faces=98, source_area=source.Area,
                  result_faces=98, result_volume_mm3=result.Volume,
                  local_c1_gap_mm=left_gap, restored_curved_surface_gap_mm=curved_gap, fits=fit,
                  preserved_fastener_faces=seats, preserved_exterior_faces=exterior,
                  assembly_intersections_mm3=intersections, native_supports_preserved=True,
                  outer_contour_changed=False, bop_checked=True, single_closed_solid=True,
                  mesh_closed=True, mesh_self_intersections=False,
                  base_modified=False, thumb_modified=False, sliced=False,
                  kernel_output=process.stdout.strip(), **details)
    result.exportBrep(str(refs/(FEATURE+'.brep')))
    (root/'wrist-updated-base-fit-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-updated-base-fit-report.json').read_text())
    source = doc.getObject(SOURCE)
    assert len(source.Shape.Faces) == 98 and abs(source.Shape.Area-report['source_area']) < .02
    shape = Part.read(str(root/'Reference/Wrist-Updated-Base-Fit'/(FEATURE+'.brep')))
    App.closeActiveTransaction()
    doc.openTransaction('Fit wrist mating planes to updated base')
    try:
        body = doc.WristBody
        obj = doc.getObject(FEATURE)
        if obj is None:
            obj = body.newObject('PartDesign::Feature', FEATURE)
        obj.Shape = shape
        obj.Label = 'Кисть — ответные поверхности по обновлённой базе'
        for prop, kind, value in [
                ('Source', 'App::PropertyLink', source),
                ('BaseReference', 'App::PropertyLinkGlobal', doc.getObject(BASE)),
                ('AssemblyGap', 'App::PropertyLength', GAP),
                ('LocalC1Gap', 'App::PropertyLength', report['local_c1_gap_mm']),
                ('OuterContourChanged', 'App::PropertyBool', False),
                ('BOPChecked', 'App::PropertyBool', True)]:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Updated base fit')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
        materials = source.ViewObject.ShapeAppearance
        obj.ViewObject.ShapeAppearance = [materials[min(i, len(materials)-1)] for i in range(98)]
        for prop in ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']:
            setattr(obj.ViewObject, prop, getattr(source.ViewObject, prop))
        obj.ViewObject.DisplayMode = 'Flat Lines'
        for feature in body.Group:
            if hasattr(feature, 'ViewObject'):
                feature.Visibility = False
        body.Tip = obj
        obj.Visibility = True
        body.Visibility = True
        obj.recompute()
        body.recompute()
        doc.commitTransaction()
    except Exception:
        doc.abortTransaction()
        raise
    return report
