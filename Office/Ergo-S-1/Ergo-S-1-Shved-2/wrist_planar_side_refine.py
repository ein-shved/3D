"""Refine the three coplanar seams; retain the then-selected bevel edge."""
from pathlib import Path
import json
import FreeCAD as App
import Part
from wrist_rear_skirt import signature


def rebuild_cache(root):
    import MeshPart
    root = Path(root)
    source = Part.read(str(root/'Reference/Wrist-Planar-Green-Side/WristPlanarGreenSide.brep'))
    assert len(source.Faces) == 106
    result = source.removeSplitter()
    assert len(result.Faces) == 103 and len(source.Edges)-len(result.Edges) == 3
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    result.check(True)
    keep = source.Edges[203]
    keep_id, kept = min(enumerate(result.Edges, 1), key=lambda q:
        abs(q[1].Length-keep.Length)+(q[1].CenterOfMass-keep.CenterOfMass).Length)
    assert kept.isSame(keep) and kept.isEqual(keep)
    error = max((keep.valueAt(keep.FirstParameter+
        (keep.LastParameter-keep.FirstParameter)*i/30)-
        kept.valueAt(kept.FirstParameter+
        (kept.LastParameter-kept.FirstParameter)*i/30)).Length for i in range(31))
    assert error < 1e-8 and abs(kept.Length-keep.Length) < 1e-8
    adjacent = [f for f in result.Faces if any(e.isSame(kept) for e in f.Edges)]
    assert len(adjacent) == 2
    point = kept.valueAt((kept.FirstParameter+kept.LastParameter)/2)
    normals = [f.normalAt(*f.Surface.parameter(point)) for f in adjacent]
    assert abs(normals[0].dot(normals[1])) < .1
    assert abs(source.Area-result.Area) < .001
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.04,
                                  AngularDeflection=.18, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    refs = root/'Reference/Wrist-Planar-Side-Refine'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/'WristPlanarSideRefine.brep'))
    report = dict(source=signature(source), result=signature(result),
        removed_source_edges=[238, 249, 250], preserved_source_edge=204,
        preserved_result_edge=keep_id, preserved_edge_curve_error_mm=error,
        preserved_edge_topology_unchanged=True,
        bop_checked=True, single_closed_solid=True, mesh_closed=True,
        mesh_self_intersections=False, sliced=False)
    (root/'wrist-planar-side-refine-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'wrist-planar-side-refine-report.json').read_text())
    source, body = doc.WristPlanarGreenSide, doc.WristBody
    actual, expected = signature(source.Shape), report['source']
    assert actual['faces'] == expected['faces'] and abs(actual['area']-expected['area']) < .002
    shape = Part.read(str(root/'Reference/Wrist-Planar-Side-Refine/WristPlanarSideRefine.brep'))
    obj = doc.getObject('WristPlanarSideRefine')
    if obj is None:
        obj = body.newObject('PartDesign::Feature', 'WristPlanarSideRefine')
    if App.GuiUp:
        settings = {p:getattr(body.ViewObject, p) for p in
            ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']}
        materials = list(source.ViewObject.ShapeAppearance)
        centers = [f.CenterOfMass for f in source.Shape.Faces]
        appearance = [materials[min(range(len(centers)), key=lambda j:
            (centers[j]-f.CenterOfMass).Length)] if len(materials) > 1 else materials[0]
            for f in shape.Faces]
    obj.Shape, obj.Label = shape, 'Кисть — единая плоская боковина без трёх швов'
    for name, kind, value in [('Source', 'App::PropertyLink', source),
            ('RemovedSourceEdges', 'App::PropertyString', 'Edge238, Edge249, Edge250'),
            ('PreservedEdge', 'App::PropertyString', 'Edge'+str(report['preserved_result_edge'])),
            ('BOPChecked', 'App::PropertyBool', True)]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Refine planar side')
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
    if doc.getObject('WristSkirtSeamCleanup') is not None:
        from wrist_skirt_seam_cleanup import apply_cached as apply_seam_cleanup
        apply_seam_cleanup(doc, root)
    return report
