"""Merge the two raised C1 rim patches into their large neighbouring plane."""
from pathlib import Path
import json
import math
import numpy as np
import FreeCAD as App
import Part

SOURCE = 'BaseLeftSurfaceRestore'
FEATURE = 'BaseLeftRimFlatten'


def rebuild_cache(root, doc):
    import MeshPart
    root = Path(root)
    source = doc.getObject(SOURCE).Shape
    faces, edges = source.Faces, source.Edges
    assert len(faces) == 617
    top, first, second, bed, front = [faces[i-1] for i in [608, 615, 617, 616, 131]]

    def common_vertex(*surfaces):
        found = [v for v in surfaces[0].Vertexes
                 if all(any(v.isSame(q) for q in f.Vertexes) for f in surfaces[1:])]
        assert len(found) == 1
        return found[0]

    corner = common_vertex(first, bed, front)
    redundant = common_vertex(first, second, bed)
    left = common_vertex(top, second, bed)
    right = common_vertex(top, first, front)
    normals = [f.normalAt(0, 0) for f in [top, bed, front]]
    offsets = [n.dot(f.CenterOfMass) for n, f in zip(normals, [top, bed, front])]
    new_corner = App.Vector(*np.linalg.solve(np.array([tuple(n) for n in normals]), offsets))
    assert (new_corner-corner.Point).Length < .5
    replacement = {}
    for edge in edges:
        if any(v.isSame(corner) for v in edge.Vertexes):
            assert isinstance(edge.Curve, Part.Line)
            a, b = [new_corner if v.isSame(corner) else v.Point for v in edge.Vertexes]
            replacement[edge.hashCode()] = Part.makeLine(a, b)
        else:
            replacement[edge.hashCode()] = edge
    front_edge = next(e for e in first.Edges
                      if any(v.isSame(corner) for v in e.Vertexes)
                      and any(v.isSame(right) for v in e.Vertexes))
    new_front_edge = replacement[front_edge.hashCode()]
    internal_top = {e.hashCode() for e in top.Edges
                    if any(any(e.isSame(q) for q in f.Edges) for f in [first, second])}
    assert len(internal_top) == 2
    old_side_edge = next(e for e in top.OuterWire.Edges
                         if e.hashCode() not in internal_top
                         and any(v.isSame(left) for v in e.Vertexes))
    rear = next(v for v in old_side_edge.Vertexes if not v.isSame(left))
    new_left_edge = Part.makeLine(rear.Point, new_corner)
    direction = new_corner-rear.Point
    assert max((p-rear.Point).cross(direction).Length/direction.Length
               for p in old_side_edge.discretize(Number=21)) < 1e-6

    def wire(parts):
        new = Part.Wire(Part.__sortEdges__(parts))
        assert new.isClosed()
        return new

    top_outer = wire([e for e in top.OuterWire.Edges
                      if e.hashCode() not in internal_top and not e.isSame(old_side_edge)]
                     +[new_left_edge, new_front_edge])
    top_wires = [top_outer]+[w for w in top.Wires if not w.isSame(top.OuterWire)]
    bed_wires = []
    for old_wire in bed.Wires:
        parts = [replacement[e.hashCode()] for e in old_wire.Edges
                 if not any(v.isSame(redundant) for v in e.Vertexes)
                 and not e.isSame(old_side_edge)]
        if len(parts) != len(old_wire.Edges):
            assert len(old_wire.Edges)-len(parts) == 3
            parts.append(new_left_edge)
        bed_wires.append(wire(parts))
    front_wires = [wire([replacement[e.hashCode()] for e in w.Edges]) for w in front.Wires]

    def face(old, wires):
        new = Part.Face(old.Surface, wires[0] if len(wires) == 1 else wires)
        new.fix(1e-6, 1e-7, .005)
        assert new.isValid()
        if new.normalAt(0, 0).dot(old.normalAt(0, 0)) < 0:
            new.reverse()
        return new

    replacements = {608: face(top, top_wires), 616: face(bed, bed_wires),
                    131: face(front, front_wires)}
    rebuilt = [replacements.get(i, f) for i, f in enumerate(faces, 1) if i not in [615, 617]]
    shell = Part.makeShell(rebuilt)
    shell.sewShape()
    assert shell.isClosed() and shell.isValid()
    result = Part.makeSolid(shell)
    if result.Volume < 0:
        result.reverse()
    result = result.removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids) == 1
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.05,
                                 AngularDeflection=.18, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    assert abs(result.cut(source).Volume) < 1e-5
    rounds = [f for f in faces if isinstance(f.Surface, (Part.Cylinder, Part.Cone))]
    assert all(any(abs(g.Area-f.Area) < 1e-5 and (g.CenterOfMass-f.CenterOfMass).Length < 1e-5
                   for g in result.Faces) for f in rounds)
    previous = json.loads((root/'base-left-surface-restore-report.json').read_text())
    final_edges = result.Edges
    preserved = []
    for entry in previous['preserved_bridge_edges']:
        edge = edges[entry['result_edge']-1]
        match = [i for i, e in enumerate(final_edges, 1)
                 if abs(e.Length-edge.Length) < 1e-6
                 and (e.CenterOfMass-edge.CenterOfMass).Length < 1e-6]
        assert len(match) == 1
        preserved.append(dict(feature=entry['feature'], result_edge=match[0]))
    def matching_plane(old, minimum_area=0):
        n = old.normalAt(0, 0)
        h = n.dot(old.CenterOfMass)
        found = [i for i, f in enumerate(result.Faces, 1)
                 if isinstance(f.Surface, Part.Plane) and f.Area > minimum_area
                 and abs(abs(f.normalAt(0, 0).dot(n))-1) < 1e-10
                 and abs(n.dot(f.CenterOfMass)-h) < 1e-6]
        assert len(found) == 1, found
        return found[0]
    top_index = matching_plane(top, 800)
    bed_index = matching_plane(bed)
    front_index = matching_plane(front)
    intersections = {name: abs(result.common(doc.getObject(name).Shape).Volume)
                     for name in ['WristBody', 'ThumbBody']}
    assert all(v < 1e-5 for v in intersections.values()), intersections
    report = dict(source=SOURCE, source_faces=len(faces), source_area=source.Area,
                  result_faces=len(result.Faces), result_volume_mm3=result.Volume,
                  merged_source_faces=[608, 615, 617], merged_top_face=top_index,
                  print_landing_face=bed_index, adjusted_front_face=front_index,
                  corner_old=tuple(corner.Point), corner_new=tuple(new_corner),
                  maximum_shave_mm=max(normals[0].dot(v.Point-top.CenterOfMass)
                                       for f in [first, second] for v in f.Vertexes),
                  removed_volume_mm3=source.Volume-result.Volume,
                  preserved_bridge_edges=preserved, preserved_round_faces=len(rounds),
                  assembly_intersections_mm3=intersections, print_plane_preserved=True,
                  wrist_modified=False, thumb_modified=False, bop_checked=True,
                  single_closed_solid=True, mesh_closed=True, mesh_self_intersections=False,
                  sliced=False)
    refs = root/'Reference/Base-Left-Rim-Flatten'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/(FEATURE+'.brep')))
    (root/'base-left-rim-flatten-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'base-left-rim-flatten-report.json').read_text())
    source = doc.getObject(SOURCE)
    assert len(source.Shape.Faces) == report['source_faces']
    assert abs(source.Shape.Area-report['source_area']) < .002
    shape = Part.read(str(root/'Reference/Base-Left-Rim-Flatten'/(FEATURE+'.brep')))
    App.closeActiveTransaction()
    doc.openTransaction('Flatten and merge left rim patches')
    try:
        body = doc.Body
        obj = doc.getObject(FEATURE)
        if obj is None:
            obj = body.newObject('PartDesign::Feature', FEATURE)
        obj.Shape = shape
        obj.Label = 'База — левая полка в единой плоскости'
        for prop, kind, value in [
                ('Source', 'App::PropertyLink', source),
                ('MaximumShave', 'App::PropertyLength', report['maximum_shave_mm']),
                ('PrintPlanePreserved', 'App::PropertyBool', True),
                ('BOPChecked', 'App::PropertyBool', True)]:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind, prop, 'Left rim flatten')
            setattr(obj, prop, value)
            obj.setEditorMode(prop, 1)
        centers = np.array([tuple(f.CenterOfMass) for f in source.Shape.Faces])
        materials = source.ViewObject.ShapeAppearance
        obj.ViewObject.ShapeAppearance = [materials[min(int(np.argmin(np.sum(
            (centers-np.array(tuple(f.CenterOfMass)))**2, axis=1))), len(materials)-1)]
            for f in shape.Faces]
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
