"""Extend the C1 landing to a plane parallel to the C4 right edges.

Keep the native stock and continue its neighbouring supports, including the
curved rear transition. Two planar triangles bridge the old landing seams.
Switch cavities are untouched; added stock clears the existing wrist.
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
    transverse_curves = {}
    for key, point in selected_vertices.items():
        transverse = [e for e in edges if e.hashCode() not in selected_edges
                      and any(v.hashCode() == key for v in e.Vertexes)]
        assert len(transverse) == 1, (point, len(transverse))
        edge = transverse[0]
        transverse_curves[key] = extended_curves.get(edge.hashCode(), edge.Curve)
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
            if old_normal.dot(hit-point) < -1e-6:
                # The narrow old landing triangles (80/98) meet the larger
                # stock planes at an angle. Preserve these old triangles and
                # bridge them outside the old body, rather than shaving them.
                support = max(neighbors, key=lambda f: f.Area)
                na = support.normalAt(0, 0)
                travel = normal-na*normal.dot(na)
                hit = point+travel*((offset-normal.dot(point))/normal.dot(travel))
        else:
            curve = extended_curves[edge.hashCode()]
            hits, segments = curve.intersectCS(plane)
            assert len(hits) == 1 and not segments
            hit = App.Vector(hits[0].X, hits[0].Y, hits[0].Z)
        assert abs(normal.dot(hit)-offset) < 1e-7
        assert old_normal.dot(hit-point) > -1e-6
        moved[key] = hit
    # Build only the added volume outside the old landing. Native surfaces
    # continue wherever possible; two small planar triangles bridge the old
    # top/bottom seams where continuing both supports would cut original stock.
    def destination(point):
        match = min(selected_vertices, key=lambda k: (point-selected_vertices[k]).Length)
        return moved[match] if (point-selected_vertices[match]).Length < 1e-6 else point

    edge_map = {}
    for edge in landing.Edges:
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

    connectors = {}
    for key, point in selected_vertices.items():
        hit = moved[key]
        if (hit-point).Length < 1e-7:
            connectors[key] = None
            continue
        curve = transverse_curves[key]
        if isinstance(curve, Part.Line):
            connectors[key] = Part.makeLine(point, hit)
        else:
            a, b = curve.parameter(point), curve.parameter(hit)
            connectors[key] = curve.toShape(min(a, b), max(a, b))
        connectors[key].fixTolerance(1e-6)
    outside = Part.Face(plane, wire(landing.OuterWire))
    if outside.normalAt(0, 0).dot(normal) < 0:
        outside.reverse()
    inside = landing.copy()
    inside.reverse()
    extension_faces = [inside, outside]
    modified = [82]
    transition_triangles = 0
    for edge in landing.Edges:
        neighbor_index, neighbor = next((i, f) for i, f in enumerate(faces, 1)
                                       if i != 82 and any(e.isSame(edge) for e in f.Edges))
        modified.append(neighbor_index)
        keys = [v.hashCode() for v in edge.Vertexes]
        a, b = [selected_vertices[k] for k in keys]
        aa, bb = [moved[k] for k in keys]
        boundary = [edge, edge_map[edge.hashCode()]]
        boundary.extend(connectors[k] for k in keys if connectors[k] is not None)
        outline = Part.Wire(Part.__sortEdges__(boundary))
        assert outline.isClosed()
        nn = neighbor.normalAt(0, 0)
        on_plane = (isinstance(neighbor.Surface, Part.Plane)
                    and max(abs(nn.dot(v.Point-neighbor.CenterOfMass))
                            for v in outline.Vertexes) < 1e-6)
        if on_plane:
            patches = [Part.makeFace(outline, 'Part::FaceMakerBullseye')]
        elif not isinstance(neighbor.Surface, Part.Plane):
            assert neighbor_index == 38
            patch = Part.Face(neighbor.Surface, outline)
            patch.fix(1e-6, 1e-7, .001)
            patches = [patch]
        else:
            # Keep one extension triangle in the old seam's supporting plane;
            # the other joins the continued main panel without an inward cut.
            if abs(nn.dot(bb-neighbor.CenterOfMass)) < 1e-6:
                polygons = [[a, b, bb], [a, bb, aa]]
            else:
                assert abs(nn.dot(aa-neighbor.CenterOfMass)) < 1e-6
                polygons = [[a, b, aa], [b, bb, aa]]
            patches = [Part.Face(Part.makePolygon(p+[p[0]])) for p in polygons]
            transition_triangles += 1
        for patch in patches:
            assert patch.isValid() and patch.Area > 1e-8, neighbor_index
            if patch.normalAt(0, 0).dot(nn) < 0:
                patch.reverse()
            extension_faces.append(patch)
    shell = Part.makeShell(extension_faces)
    shell.sewShape()
    assert shell.isClosed() and shell.isValid()
    extension = Part.makeSolid(shell)
    if extension.Volume < 0:
        extension.reverse()
    extension.check(True)
    # The new outward stock reaches the wrist's curved corner. Use a local,
    # conservative clearance envelope rather than modifying the wrist. The
    # full wrist has offset singularities at its small attachment details.
    wrist = doc.WristBody.Shape
    window = Part.makeBox(50, 65, 45, App.Vector(-35, 35, -5))
    wrist_local = wrist.common(window)
    assert abs(extension.common(wrist).cut(wrist_local).Volume) < 1e-5
    copies = [wrist_local]
    clearance_shift = .65
    for axis in [App.Vector(1, 0, 0), App.Vector(0, 1, 0), App.Vector(0, 0, 1)]:
        for sign in [1, -1]:
            copy = wrist_local.copy()
            copy.translate(axis*(sign*clearance_shift))
            copies.append(copy)
    clearance = copies[0].multiFuse(copies[1:]).removeSplitter()
    assert clearance.isValid()
    extension = extension.cut(clearance)
    extension.check(True)
    added_stock_wrist_gap = extension.distToShape(wrist)[0]
    assert added_stock_wrist_gap >= .3-1e-6, added_stock_wrist_gap
    result = source.fuse(extension).removeSplitter()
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
    intrusion = abs(result.common(doc.AllSwitchCutouts.Shape).Volume)
    assert intrusion < 1e-5, intrusion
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
                  additional_transition_triangles=transition_triangles,
                  added_stock_wrist_minimum_gap_mm=added_stock_wrist_gap,
                  wrist_clearance_envelope_axis_shift_mm=clearance_shift,
                  maximum_outward_growth_mm=max(old_normal.dot(moved[k]-p)
                                                for k, p in selected_vertices.items()),
                  added_volume_mm3=result.Volume-source.Volume,
                  removed_volume_mm3=removed, modified_faces=sorted(set(modified)),
                  socket_clearance_intrusion_mm3=intrusion,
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
             ('BridgeEdgesMaximumAngle', 'App::PropertyAngle',
              max(e['angle_deg'] for e in report['checked_bridge_edges'])),
             ('AddedStockWristClearance', 'App::PropertyLength',
              report['added_stock_wrist_minimum_gap_mm']),
             ('Alignment', 'App::PropertyString', 'C4-R3 local YZ plane'),
             ('BOPChecked', 'App::PropertyBool', True)]
    for prop, kind, value in props:
        if prop not in obj.PropertiesList:
            obj.addProperty(kind, prop, 'Print landing')
        setattr(obj, prop, value)
        obj.setEditorMode(prop, 1)
    for prop in ['LineColor', 'LineWidth', 'Transparency', 'Deviation', 'PointSize']:
        setattr(obj.ViewObject, prop, getattr(source.ViewObject, prop))
    obj.ViewObject.ShapeColor = source.ViewObject.ShapeColor
    # The union and refinement can reorder faces; preserve their appearance
    # using the nearest original supporting region, including new faces.
    import numpy as np
    centers = np.array([tuple(f.CenterOfMass) for f in source.Shape.Faces])
    mapping = [int(np.argmin(np.sum((centers-np.array(tuple(f.CenterOfMass)))**2, axis=1)))
               for f in shape.Faces]
    materials = source.ViewObject.ShapeAppearance
    obj.ViewObject.ShapeAppearance = [materials[min(i, len(materials)-1)] for i in mapping]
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
