"""Extend the C1 landing to a plane parallel to the C4 right edges.

Keep the native neighbouring supports, including the curved rear transition.
Only their boundaries are extended; switch cavities are untouched.
"""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part

SOURCE = 'BaseC1R4Wedge'
FEATURE = 'BasePrintLanding'


def rebuild_cache(root, doc):
    import MeshPart
    root = Path(root)
    source = doc.getObject(SOURCE).Shape
    faces, edges, vertices = source.Faces, source.Edges, source.Vertexes
    landing = faces[81]
    old_normal = landing.normalAt(0, 0)
    assert isinstance(landing.Surface, Part.Plane)
    assert (old_normal-App.Vector(-1, 0, 0)).Length < 1e-8
    reference = doc.Socket_C4_R3.Placement
    direction = reference.Rotation.multVec(App.Vector(0, 1, 0))
    depth_direction = reference.Rotation.multVec(App.Vector(0, 0, 1))
    # All bridge-edge directions have zero local X in C4-R3. The landing
    # must contain BOTH local Y and Z, rather than only the reference edge.
    normal = reference.Rotation.multVec(App.Vector(-1, 0, 0))
    normal.normalize()
    # Put the plane outside every old boundary point, so no original stock
    # is shaved off. Rebuild the previous landing feature from its source.
    samples = [p for e in landing.Edges for p in e.discretize(Number=101)]
    offset = max(normal.dot(p) for p in samples)
    plane = Part.Plane(normal*offset, normal)
    selected_vertices = {v.hashCode(): v.Point for v in landing.Vertexes}
    selected_edges = {e.hashCode() for e in landing.Edges}
    curved_face = faces[37]
    assert isinstance(curved_face.Surface, Part.OffsetSurface)
    extended_curves = {}
    for edge_index, plane_index in [(127, 36), (146, 40)]:
        edge = edges[edge_index-1]
        curves = curved_face.Surface.intersectSS(faces[plane_index-1].Surface)
        assert len(curves) == 1
        extended_curves[edge.hashCode()] = curves[0]
    side_curves = curved_face.Surface.intersectSS(plane)
    assert len(side_curves) == 1
    extended_curves[edges[144].hashCode()] = side_curves[0]
    moved = {}
    for key, point in selected_vertices.items():
        transverse = [e for e in edges if e.hashCode() not in selected_edges
                      and any(v.hashCode() == key for v in e.Vertexes)]
        assert len(transverse) == 1, (point, len(transverse))
        edge = transverse[0]
        if isinstance(edge.Curve, Part.Line):
            a, b = [v.Point for v in edge.Vertexes]
            vec = b-a
            neighbors = [f for f in faces if any(e.isSame(edge) for e in f.Edges)]
            assert len(neighbors) == 2
            na, nb = [f.normalAt(0, 0) for f in neighbors]
            coplanar = (all(isinstance(f.Surface, Part.Plane) for f in neighbors)
                        and abs(abs(na.dot(nb))-1) < 1e-10)
            if coplanar:
                # This transverse edge is only a seam within one plane.
                # Extending its old direction can overshoot the new border;
                # move its endpoint within the same supporting plane instead.
                travel = normal-na*normal.dot(na)
                hit = point+travel*((offset-normal.dot(point))/normal.dot(travel))
            else:
                hit = a+vec*((offset-normal.dot(a))/normal.dot(vec))
        else:
            curve = extended_curves[edge.hashCode()]
            hits, segments = curve.intersectCS(plane)
            assert len(hits) == 1 and not segments
            hit = App.Vector(hits[0].X, hits[0].Y, hits[0].Z)
        assert abs(normal.dot(hit)-offset) < 1e-7
        assert old_normal.dot(hit-point) > -1e-6
        moved[key] = hit
    # All modified edges are shared by the rebuilt native faces.
    def destination(point):
        match = min(selected_vertices, key=lambda k: (point-selected_vertices[k]).Length)
        return moved[match] if (point-selected_vertices[match]).Length < 1e-6 else point

    edge_map = {}
    for edge in edges:
        if not any(v.hashCode() in moved for v in edge.Vertexes):
            edge_map[edge.hashCode()] = edge
            continue
        a = destination(edge.valueAt(edge.FirstParameter))
        b = destination(edge.valueAt(edge.LastParameter))
        if isinstance(edge.Curve, Part.Line):
            new = Part.makeLine(a, b)
        else:
            curve = extended_curves[edge.hashCode()]
            ta, tb = curve.parameter(a), curve.parameter(b)
            assert (curve.value(ta)-a).Length < 1e-6
            assert (curve.value(tb)-b).Length < 1e-6
            new = curve.toShape(min(ta, tb), max(ta, tb))
            if ta > tb:
                new.reverse()
        new.fixTolerance(max(edge.getTolerance(1), 1e-6))
        edge_map[edge.hashCode()] = new

    def wire(old):
        new = Part.Wire(Part.__sortEdges__([edge_map[e.hashCode()] for e in old.Edges]))
        assert new.isClosed()
        return new

    rebuilt = []
    modified = []
    for index, face in enumerate(faces, 1):
        if not any(v.hashCode() in moved for v in face.Vertexes):
            rebuilt.append(face)
            continue
        wires = [wire(w) for w in face.Wires]
        if index == 82:
            assert len(wires) == 1
            new = Part.Face(plane, wires[0])
        elif isinstance(face.Surface, Part.Plane):
            new = Part.makeFace(wires, 'Part::FaceMakerBullseye')
        else:
            assert index == 38 and len(wires) == 1
            new = Part.Face(face.Surface, wires[0])
            # Rebuild p-curves for the newly intersected 3D boundary on the
            # existing offset surface, within its native ~0.0002-mm tolerance.
            new.fix(1e-6, 1e-7, .001)
        assert new.isValid(), index
        if new.normalAt(0, 0).dot(face.normalAt(0, 0)) < 0:
            new.reverse()
        rebuilt.append(new)
        modified.append(index)
    shell = Part.makeShell(rebuilt)
    shell.sewShape()
    assert shell.isClosed() and shell.isValid()
    result = Part.makeSolid(shell)
    if result.Volume < 0:
        result.reverse()
    result.check(True)
    assert result.isValid() and len(result.Solids) == 1
    removed = abs(source.cut(result).Volume)
    assert removed < 1e-5, removed
    assert result.Volume > source.Volume
    mesh = MeshPart.meshFromShape(Shape=result, LinearDeflection=.05,
                                 AngularDeflection=.16, Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    intersections = {name: abs(result.common(doc.getObject(name).Shape).Volume)
                     for name in ['WristBody', 'ThumbBody']}
    assert all(v < 1e-5 for v in intersections.values()), intersections
    # Every unchanged face survives, including all socket walls and wedges.
    assert len(result.Faces) == len(faces)
    landing_matches = [i for i, f in enumerate(result.Faces, 1)
                       if isinstance(f.Surface, Part.Plane)
                       and abs(abs(f.normalAt(0, 0).dot(normal))-1) < 1e-10
                       and abs(normal.dot(f.CenterOfMass)-offset) < 1e-6]
    assert len(landing_matches) == 1
    checked_edges = []
    for edge_index in [944, 154, 467, 710, 131, 402, 470, 588, 571, 579]:
        edge = edges[edge_index-1]
        vector = edge.Vertexes[1].Point-edge.Vertexes[0].Point
        vector.normalize()
        angle = math.degrees(math.asin(min(1, abs(normal.dot(vector)))))
        assert angle < 1e-8, (edge_index, angle)
        matches = [i for i, e in enumerate(result.Edges, 1)
                   if abs(e.Length-edge.Length) < 1e-7
                   and (e.CenterOfMass-edge.CenterOfMass).Length < 1e-7]
        assert len(matches) == 1, (edge_index, matches)
        checked_edges.append(dict(source_edge=edge_index,
                                  result_edge=matches[0], angle_deg=angle))
    report = dict(source=SOURCE, feature=FEATURE, source_face=82,
                  landing_face=landing_matches[0],
                  plane_normal=tuple(normal), plane_offset=offset,
                  reference_socket='Socket_C4_R3',
                  alignment='parallel to the full right-wall plane of C4-R3',
                  rotation_deg=math.degrees(old_normal.getAngle(normal)),
                  edge_plane_angle_deg=math.degrees(math.asin(min(1, abs(normal.dot(direction))))),
                  depth_direction_plane_angle_deg=math.degrees(math.asin(min(1, abs(normal.dot(depth_direction))))),
                  checked_bridge_edges=checked_edges,
                  maximum_outward_growth_mm=max(old_normal.dot(moved[k]-p)
                                                for k, p in selected_vertices.items()),
                  added_volume_mm3=result.Volume-source.Volume,
                  removed_volume_mm3=removed, modified_faces=modified,
                  result_faces=len(result.Faces), result_volume_mm3=result.Volume,
                  assembly_intersections_mm3=intersections,
                  bop_checked=True, single_closed_solid=True,
                  mesh_closed=True, mesh_self_intersections=False,
                  wrist_modified=False, thumb_modified=False, sliced=False)
    refs = root/'Reference/Base-Print-Landing'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/(FEATURE+'.brep')))
    (root/'base-print-landing-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'base-print-landing-report.json').read_text())
    shape = Part.read(str(root/'Reference/Base-Print-Landing'/(FEATURE+'.brep')))
    source = doc.getObject(SOURCE)
    body = doc.Body
    obj = doc.getObject(FEATURE)
    if obj is None:
        obj = body.newObject('PartDesign::Feature', FEATURE)
    obj.Shape = shape
    obj.Label = 'База — печатная плоскость параллельно C4'
    props = [('Source', 'App::PropertyLink', source),
             ('ReferenceSocket', 'App::PropertyLinkGlobal', doc.Socket_C4_R3),
             ('PlaneNormal', 'App::PropertyVector', App.Vector(*report['plane_normal'])),
             ('PlaneOffset', 'App::PropertyFloat', report['plane_offset']),
             ('MaximumGrowth', 'App::PropertyLength', report['maximum_outward_growth_mm']),
             ('Rotation', 'App::PropertyAngle', report['rotation_deg']),
             ('EdgePlaneAngle', 'App::PropertyAngle', report['edge_plane_angle_deg']),
             ('BOPChecked', 'App::PropertyBool', True)]
    for prop, kind, value in props:
        if prop not in obj.PropertiesList:
            obj.addProperty(kind, prop, 'Print landing')
        setattr(obj, prop, value)
        obj.setEditorMode(prop, 1)
    for prop in ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']:
        setattr(obj.ViewObject, prop, getattr(source.ViewObject, prop))
    obj.ViewObject.ShapeColor = source.ViewObject.ShapeColor
    # Face order is unchanged by the shared-edge reconstruction.
    materials = source.ViewObject.ShapeAppearance
    obj.ViewObject.ShapeAppearance = [materials[min(i, len(materials)-1)]
                                      for i in range(len(shape.Faces))]
    obj.ViewObject.DisplayMode = 'Flat Lines'
    for feature in body.Group:
        if hasattr(feature, 'ViewObject'):
            feature.Visibility = False
    body.Tip = obj
    obj.Visibility = True
    body.Visibility = True
    obj.recompute()
    body.recompute()
    return report
