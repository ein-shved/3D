"""Continuous planar seam chamfers with convex/concave corner miters."""
import json
import math
import FreeCAD as App
import Part
import MeshPart


def _halfspace(normal, offset, positive, vertical):
    normal = App.Vector(normal)
    normal.normalize()
    along = normal.cross(vertical)
    along.normalize()
    across = normal.cross(along)
    across.normalize()
    point = normal*offset
    corners = [point-along*500-across*500, point+along*500-across*500,
               point+along*500+across*500, point-along*500+across*500]
    return Part.Face(Part.makePolygon(corners+[corners[0]])).extrude(
        normal*(1000 if positive else -1000))


def _cut_regions(source, pairs, pose, drop, side_override=None):
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    inverse = pose.inverse()
    data, regions, edge_names, side_names = [], [], [], []
    for index, pair in enumerate(pairs):
        start, end = [pose.multVec(App.Vector(*p)) for p in pair]
        midpoint = (start+end)*.5
        if side_override is not None and index == len(pairs)-1:
            side_index, side = side_override
            edge_index = None
        else:
            matches = [(i, e) for i, e in enumerate(source.Edges, 1)
                       if e.Length > 1 and e.distToShape(Part.Vertex(midpoint))[0] < 1e-6]
            assert len(matches) == 1
            edge_index, edge = matches[0]
            faces = [f for f in source.Faces if any(e.isSame(edge) for e in f.Edges)]
            assert len(faces) == 2 and all(isinstance(f.Surface, Part.Plane) for f in faces)
            side = min(faces, key=lambda f: f.normalAt(0, 0).dot(normal))
            side_index = next(i for i, f in enumerate(source.Faces, 1) if f.isSame(side))
        side_normal = side.normalAt(0, 0)
        outward = side_normal-normal*side_normal.dot(normal)
        outward.normalize()
        # Account for the wall lean. The chamfer plane meets the existing
        # side at exactly -drop in the Thumb frame, on both components.
        side_shift = drop*side_normal.dot(normal)/side_normal.dot(outward)
        plane_offset = side_shift-drop
        tangent = end-start
        length = tangent.Length
        tangent.normalize()
        overlap, width, height = 2., 1., 2.
        origin = start-tangent*overlap
        corners = [origin-outward*width+normal*(plane_offset+width),
                   origin+outward*width+normal*(plane_offset-width),
                   origin+outward*width+normal*height,
                   origin-outward*width+normal*height]
        tool = Part.Face(Part.makePolygon(corners+[corners[0]])).extrude(tangent*(length+2*overlap))
        if tool.Volume < 0:
            tool.reverse()
        assert tool.isValid() and tool.Volume > 0
        bevel_normal = outward+normal
        bevel_normal.normalize()
        low_midpoint = midpoint+outward*side_shift-normal*drop
        orientation = -1 if normal.dot(tangent.cross(outward)) > 0 else 1
        data.append({'start': start, 'end': end, 'tangent': tangent,
                     'normal': bevel_normal, 'offset': bevel_normal.dot(low_midpoint),
                     'tool': tool, 'orientation': orientation, 'low_midpoint': low_midpoint})
        if edge_index is not None:
            edge_names.append('Edge'+str(edge_index))
        side_names.append('Face'+str(side_index))
        regions.append({
            'reference_edge': edge_index, 'reference_side_face': side_index,
            'edge_length_mm': length,
            'side_normal_local': list(inverse.Rotation.multVec(side_normal)),
            'side_shift_at_lower_edge_mm': side_shift,
            'lower_edge_height_mm': -drop, 'chamfer_angle_deg': 45,
            'lower_edge_midpoint_local': list(inverse.multVec(low_midpoint)),
        })

    miters = []
    for i in range(len(data)-1):
        first, second = data[i], data[i+1]
        assert (first['end']-second['start']).Length < 1e-6
        assert first['orientation'] == second['orientation']
        turn = normal.dot(first['tangent'].cross(second['tangent']))
        convex = turn*first['orientation'] > 0
        # Both bevel normals have the same vertical component. Their
        # equality plane is vertical and contains their intersection line.
        # At a convex corner use the stronger cut; at a concave corner use
        # the weaker one. This closes each pair without overlapping bites.
        delta = first['normal']-second['normal']
        offset = (first['offset']-second['offset'])/delta.Length
        delta.normalize()
        first['tool'] = first['tool'].common(_halfspace(delta, offset, convex, normal))
        second['tool'] = second['tool'].common(_halfspace(delta, offset, not convex, normal))
        miters.append({'corner_local': list(inverse.multVec(first['end'])),
                       'convex': convex, 'mode': 'plane_intersection'})

    result = source.copy()
    for region in data:
        result = result.cut(region['tool']).removeSplitter()
        assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    # A clean miter introduces bevel planes only, with no tool end-cap
    # planes or vertical notches left in the original surfaces.
    source_planes = [f for f in source.Faces if isinstance(f.Surface, Part.Plane)]
    unexpected = []
    for i, face in enumerate(result.Faces, 1):
        if not isinstance(face.Surface, Part.Plane):
            continue
        n, point = face.normalAt(0, 0), face.CenterOfMass
        original_plane = any(abs(n.dot(f.normalAt(0, 0))) > 1-1e-8
                             and abs(n.dot(point-f.CenterOfMass)) < 1e-6 for f in source_planes)
        bevel_plane = any(n.dot(r['normal']) > 1-1e-8
                          and abs(n.dot(point)-r['offset']) < 1e-6 for r in data)
        if not original_plane and not bevel_plane:
            unexpected.append(i)
    assert not unexpected, unexpected
    for region, summary in zip(data, regions):
        bevels = [f for f in result.Faces if isinstance(f.Surface, Part.Plane)
                  and f.normalAt(0, 0).dot(region['normal']) > 1-1e-8
                  and abs(region['normal'].dot(f.CenterOfMass)-region['offset']) < 1e-6]
        assert len(bevels) == 1
        assert bevels[0].distToShape(Part.Vertex(region['low_midpoint']))[0] < 1e-6
        summary['bevel_area_mm2'] = bevels[0].Area
    assert result.cut(source).Volume < 1e-6
    return result, regions, edge_names, side_names, miters


def build_remaining(doc, root):
    recipe = json.loads((root/'base-thumb-other-seams-region.json').read_text())
    first_recipe = json.loads((root/'base-thumb-seam-region.json').read_text())
    pose = doc.Socket_T01.Placement
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    drop = doc.BaseThumbSeamLevel.LevelDrop.Value
    base_source = doc.WristC1BoltHole
    thumb_source = doc.ThumbGapPanel
    bp, tp = recipe['base_top_edge_points_local'], recipe['thumb_top_edge_points_local']
    boundary = [App.Vector(*p) for p in first_recipe['base_boundary_points_world']]
    side_candidates = [(i, f) for i, f in enumerate(base_source.Shape.Faces, 1)
                       if isinstance(f.Surface, Part.Plane)
                       and all(f.distToShape(Part.Vertex(p))[0] < 1e-6 for p in boundary)]
    assert len(side_candidates) == 1
    side_index, side = side_candidates[0]
    inverse = pose.inverse()
    along = App.Vector(*tp[0][1])-App.Vector(*tp[0][0])
    along.normalize()
    end = max((inverse.multVec(v.Point) for v in side.Vertexes), key=lambda p: p.dot(along))
    base_pairs = [list(reversed(bp[2])), bp[1], bp[0],
                  [bp[0][1], [end.x, end.y, 0]]]
    thumb_pairs = [list(reversed(tp[3])), tp[2], tp[1], tp[0]]
    base, base_regions, base_edges, base_sides, base_miters = _cut_regions(
        base_source.Shape, base_pairs, pose, drop, (side_index, side))
    base_edges.extend(first_recipe['selected_base_edges'])
    thumb, thumb_regions, thumb_edges, thumb_sides, thumb_miters = _cut_regions(
        thumb_source.Shape, thumb_pairs, pose, drop)
    assert base.common(thumb).Volume < 1e-6

    features = []
    for body, name, label, source, shape, edges, sides in [
        (doc.Body, 'BaseRemainingSeamsChamfer', 'Base — согласованные фаски стыка с Thumb',
         base_source, base, base_edges, base_sides),
        (doc.ThumbBody, 'ThumbRemainingSeamsChamfer', 'Thumb — согласованные фаски стыка с Base',
         thumb_source, thumb, thumb_edges, thumb_sides),
    ]:
        feature = doc.getObject(name)
        if feature is None:
            feature = body.newObject('PartDesign::Feature', name)
            feature.addProperty('App::PropertyLinkSubHidden', 'SourceEdges', 'Construction')
            feature.addProperty('App::PropertyLength', 'ChamferHeight', 'Chamfer')
            feature.addProperty('App::PropertyAngle', 'ChamferAngle', 'Chamfer')
        feature.Label = label
        if 'SourceSideFaces' not in feature.PropertiesList:
            feature.addProperty('App::PropertyLinkSubHidden', 'SourceSideFaces', 'Construction')
            feature.addProperty('App::PropertyString', 'CornerMode', 'Chamfer')
        feature.BaseFeature = source
        feature.SourceEdges = (source, edges)
        feature.SourceSideFaces = (source, sides)
        feature.CornerMode = 'Planar miters; no overlapping corner cuts'
        feature.ChamferHeight = drop
        feature.ChamferAngle = 45
        feature.Shape = shape
        body.Tip = feature
        feature.recompute()
        body.recompute()
        assert abs(body.Shape.Volume-shape.Volume) < 1e-6
        source.Visibility = False
        feature.Visibility = True
        features.append(feature)

    doc.BaseThumbSeamLevel.Visibility = False
    doc.ThumbBaseSeamChamfer.Visibility = False

    if App.GuiUp:
        height = doc.WristMountLayout.PlaneOffset.Value
        materials = []
        for face in base.Faces:
            shelf = (isinstance(face.Surface, Part.Plane)
                     and face.normalAt(0, 0).dot(normal) > 1-1e-8
                     and abs(normal.dot(face.CenterOfMass)-height) < 1e-6)
            material = App.Material()
            material.DiffuseColor = (.95, .85, .4) if shelf else (.72, .79, .87)
            materials.append(material)
        for obj in [features[0], doc.Body]:
            obj.ViewObject.ShapeAppearance = materials
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Transparency = 0
            obj.ViewObject.Visibility = True
        green = App.Material()
        green.DiffuseColor = (.73, .85, .79)
        for obj in [features[1], doc.ThumbBody]:
            obj.ViewObject.ShapeAppearance = [green]
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Transparency = 0
            obj.ViewObject.Visibility = True

    printed_base = base.copy()
    printed_base.rotate(App.Vector(), App.Vector(0, 1, 0), -90)
    printed_thumb = thumb.copy()
    printed_thumb.Placement = pose.inverse().multiply(printed_thumb.Placement)
    meshes = {}
    for filename, shape in [('MainBase-print-left.stl', printed_base),
                            ('ThumbPlate-print-flat.stl', printed_thumb)]:
        bounds = shape.optimalBoundingBox()
        shape.translate(App.Vector(-bounds.XMin, -bounds.YMin, -bounds.ZMin))
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.07,
                                      AngularDeflection=math.radians(12), Relative=False)
        assert mesh.isSolid() and not mesh.hasNonManifolds()
        mesh.write(str(root/filename))
        meshes[filename] = {'closed': True, 'facets': mesh.CountFacets}
    report = {
        'base_tip': features[0].Name, 'thumb_tip': features[1].Name,
        'base_source': base_source.Name, 'thumb_source': thumb_source.Name,
        'seam_count': len(base_regions), 'additional_seam_count': len(base_regions)-1,
        'chamfer_height_mm': drop, 'chamfer_angle_deg': 45,
        'corner_mode': 'plane_intersection',
        'base_miters': base_miters, 'thumb_miters': thumb_miters,
        'unexpected_tool_end_faces': [],
        'base_regions': base_regions, 'thumb_regions': thumb_regions,
        'base_removed_material_mm3': base_source.Shape.cut(base).Volume,
        'thumb_removed_material_mm3': thumb_source.Shape.cut(thumb).Volume,
        'base_added_material_mm3': base.cut(base_source.Shape).Volume,
        'thumb_added_material_mm3': thumb.cut(thumb_source.Shape).Volume,
        'final_base_volume_mm3': base.Volume, 'final_thumb_volume_mm3': thumb.Volume,
        'assembly_intersection_mm3': base.common(thumb).Volume,
        'both_bodies_valid': True, 'one_solid_per_body': True,
        'meshes': meshes, 'sliced': False,
    }
    (root/'base-thumb-other-seams-report.json').write_text(json.dumps(report, indent=2)+'\n')
    plate_path = root/'thumb-plate-report.json'
    if plate_path.exists():
        plate = json.loads(plate_path.read_text())
        plate.update(volume_mm3=thumb.Volume, tip=features[1].Name,
                     other_seams_report='base-thumb-other-seams-report.json', closed_mesh=True)
        plate_path.write_text(json.dumps(plate, indent=2)+'\n')
    return report
