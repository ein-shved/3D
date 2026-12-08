"""Replace the selected upper hump and matching lower recess with three facets."""
import json
import FreeCAD as App
import Part


def build_simplification(doc, root):
    recipe = json.loads((root/'roof-simplification-points.json').read_text())
    source = doc.BaseRemainingGapFill
    original = source.Shape
    point_sets = [[App.Vector(*p) for p in recipe[key]]
                  for key in ['upper_points', 'lower_points']]
    triangles = [(0, 1, 2), (0, 2, 3), (0, 3, 4)]
    old_ids, replacements, source_groups = [], [], []
    for key, points, sign in zip(['upper_centre', 'lower_centre'], point_sets, [1, -1]):
        centre = App.Vector(*recipe[key])
        ids = [i for i, face in enumerate(original.Faces, 1)
               if any((v.Point-centre).Length < 1e-6 for v in face.Vertexes)]
        assert len(ids) == 4
        for i in ids:
            for v in original.Faces[i-1].Vertexes:
                assert min((v.Point-p).Length for p in points+[centre]) < 1e-6
        source_groups.append(ids)
        old_ids.extend(ids)
        faces = []
        for triangle in triangles:
            corners = [points[i] for i in triangle]
            face = Part.Face(Part.makePolygon(corners+[corners[0]]))
            if face.normalAt(0, 0).z*sign < 0:
                face.reverse()
            faces.append(face)
        replacements.append(faces)
    kept = [f.copy() for i, f in enumerate(original.Faces, 1) if i not in old_ids]
    shell = Part.makeShell(kept+replacements[0]+replacements[1])
    assert shell.isClosed()
    result = Part.makeSolid(shell)
    if result.Volume < 0:
        result.reverse()
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert len(result.Faces) == len(original.Faces)-2
    thumb_collision = result.common(doc.ThumbBody.Shape).Volume
    switch_collision = result.common(doc.AllSwitchCutouts.Shape).Volume
    assert thumb_collision < 1e-6 and switch_collision < 1e-6

    # Sample material thickness along each new upper facet's inward normal.
    thickness = []
    edge_exit_distances = []
    underside = Part.makeCompound(replacements[1])
    for triangle, face in zip(triangles, replacements[0]):
        points = [point_sets[0][i] for i in triangle]
        normal = face.normalAt(0, 0)
        distances = []
        for i in range(1, 20):
            for j in range(1, 20-i):
                weights = [i/20, j/20, 1-(i+j)/20]
                point = sum((p*w for p, w in zip(points, weights)), App.Vector())
                ray = Part.makeLine(point-normal*.0001, point-normal*10)
                hits = [((v.Point-point).dot(-normal), v.Point)
                        for v in result.section(ray).Vertexes]
                hits = [h for h in hits if h[0] > .001]
                assert hits
                distance, exit_point = min(hits, key=lambda h: h[0])
                if underside.distToShape(Part.Vertex(exit_point))[0] < 1e-6:
                    distances.append(distance)
                else:
                    # Near an open perimeter this ray leaves through the side
                    # wall; it does not measure upper-to-lower panel thickness.
                    edge_exit_distances.append(distance)
        assert distances
        thickness.append(min(distances))
    assert min(thickness) > 2.3, thickness

    feature = doc.getObject('BaseRoofSimplified')
    if feature is None:
        feature = doc.Body.newObject('PartDesign::Feature', 'BaseRoofSimplified')
        for name in ['OriginalUpperFaces', 'OriginalLowerFaces']:
            feature.addProperty('App::PropertyLinkSubListHidden', name, 'Construction')
        for name in ['UpperContour', 'LowerContour']:
            feature.addProperty('App::PropertyVectorList', name, 'Construction')
    feature.Label = 'Base — переход без горба и нижней впадины'
    feature.BaseFeature = source
    feature.OriginalUpperFaces = [(source, ['Face'+str(i) for i in source_groups[0]])]
    feature.OriginalLowerFaces = [(source, ['Face'+str(i) for i in source_groups[1]])]
    feature.UpperContour, feature.LowerContour = point_sets
    feature.Shape = result
    doc.Body.Tip = feature
    feature.recompute()
    doc.Body.recompute()
    assert abs(doc.Body.Shape.Volume-result.Volume) < 1e-6
    source.Visibility = False
    feature.Visibility = True

    if App.GuiUp:
        normal = doc.WristMountLayout.PlaneNormal
        height = doc.WristMountLayout.PlaneOffset.Value
        materials = []
        for face in result.Faces:
            shelf = (isinstance(face.Surface, Part.Plane)
                     and face.normalAt(0, 0).dot(normal) > 1-1e-8
                     and abs(normal.dot(face.CenterOfMass)-height) < 1e-6)
            material = App.Material()
            material.DiffuseColor = (.95, .85, .4) if shelf else (.72, .79, .87)
            materials.append(material)
        for obj in [feature, doc.Body]:
            obj.ViewObject.ShapeAppearance = materials
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Transparency = 0
            obj.ViewObject.Visibility = True

    report = {
        'tip': feature.Name, 'source': source.Name,
        'replaced_upper_faces': source_groups[0],
        'replaced_lower_faces': source_groups[1],
        'upper_facet_count': 3, 'lower_facet_count': 3,
        'boundary_points_preserved': True,
        'triangles_zero_based': triangles,
        'initial_volume_mm3': original.Volume,
        'final_volume_mm3': result.Volume,
        'sampled_minimum_wall_thickness_per_facet_mm': thickness,
        'sampled_minimum_ray_distance_to_free_side_mm': min(edge_exit_distances) if edge_exit_distances else None,
        'thickness_grid_step': .05,
        'thumb_intersection_mm3': thumb_collision,
        'switch_cutout_intersection_mm3': switch_collision,
        'valid': result.isValid(), 'solids': len(result.Solids),
        'shells': len(result.Shells), 'sliced': False,
    }
    if doc.getObject('BaseSurfaceCleanup') is not None:
        script = root/'base_surface_cleanup.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_cleanup'](doc, root)
        report['final_body_tip'] = doc.Body.Tip.Name
        report['surface_cleanup_report'] = 'base-surface-cleanup-report.json'
    (root/'base-roof-simplification-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report
