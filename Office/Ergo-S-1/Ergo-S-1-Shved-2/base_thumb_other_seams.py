"""Planar 45-degree cuts on the three remaining Base/Thumb interfaces."""
import json
import math
import FreeCAD as App
import Part
import MeshPart


def _cut_regions(reference, source, pairs, pose, drop):
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    inverse = pose.inverse()
    result = source.copy()
    regions = []
    edge_names = []
    for pair in pairs:
        start, end = [pose.multVec(App.Vector(*p)) for p in pair]
        midpoint = (start+end)*.5
        matches = [(i, e) for i, e in enumerate(reference.Edges, 1)
                   if e.Length > 1 and e.distToShape(Part.Vertex(midpoint))[0] < 1e-6]
        assert len(matches) == 1
        edge_index, edge = matches[0]
        faces = [f for f in reference.Faces if any(e.isSame(edge) for e in f.Edges)]
        assert len(faces) == 2 and all(isinstance(f.Surface, Part.Plane) for f in faces)
        side = min(faces, key=lambda f: f.normalAt(0, 0).dot(normal))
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
        overlap, width, height = .5, 1., 2.
        origin = start-tangent*overlap
        corners = [origin-outward*width+normal*(plane_offset+width),
                   origin+outward*width+normal*(plane_offset-width),
                   origin+outward*width+normal*height,
                   origin-outward*width+normal*height]
        tool = Part.Face(Part.makePolygon(corners+[corners[0]])).extrude(tangent*(length+2*overlap))
        if tool.Volume < 0:
            tool.reverse()
        assert tool.isValid() and tool.Volume > 0
        result = result.cut(tool).removeSplitter()
        assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
        bevel_normal = outward+normal
        bevel_normal.normalize()
        low_midpoint = midpoint+outward*side_shift-normal*drop
        bevels = [f for f in result.Faces if isinstance(f.Surface, Part.Plane)
                  and f.normalAt(0, 0).dot(bevel_normal) > 1-1e-8
                  and abs(bevel_normal.dot(f.CenterOfMass-low_midpoint)) < 1e-6]
        assert bevels
        assert min(f.distToShape(Part.Vertex(low_midpoint))[0] for f in bevels) < 1e-6
        edge_names.append('Edge'+str(edge_index))
        regions.append({
            'reference_edge': edge_index, 'edge_length_mm': edge.Length,
            'side_normal_local': list(inverse.Rotation.multVec(side_normal)),
            'side_shift_at_lower_edge_mm': side_shift,
            'lower_edge_height_mm': -drop, 'chamfer_angle_deg': 45,
            'lower_edge_midpoint_local': list(inverse.multVec(low_midpoint)),
        })
    assert result.cut(source).Volume < 1e-6
    return result, regions, edge_names


def build_remaining(doc, root):
    recipe = json.loads((root/'base-thumb-other-seams-region.json').read_text())
    pose = doc.Socket_T01.Placement
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    drop = doc.BaseThumbSeamLevel.LevelDrop.Value
    base_source = doc.BaseThumbSeamLevel
    thumb_source = doc.ThumbBaseSeamChamfer
    base, base_regions, base_edges = _cut_regions(
        base_source.Shape, base_source.Shape,
        recipe['base_top_edge_points_local'], pose, drop)
    thumb, thumb_regions, thumb_edges = _cut_regions(
        doc.ThumbGapPanel.Shape, thumb_source.Shape,
        recipe['thumb_top_edge_points_local'][1:], pose, drop)
    assert base.common(thumb).Volume < 1e-6

    features = []
    for body, name, label, source, reference, shape, edges in [
        (doc.Body, 'BaseRemainingSeamsChamfer', 'Base — фаски остальных стыков с Thumb',
         base_source, base_source, base, base_edges),
        (doc.ThumbBody, 'ThumbRemainingSeamsChamfer', 'Thumb — фаски остальных стыков с Base',
         thumb_source, doc.ThumbGapPanel, thumb, thumb_edges),
    ]:
        feature = doc.getObject(name)
        if feature is None:
            feature = body.newObject('PartDesign::Feature', name)
            feature.addProperty('App::PropertyLinkSubHidden', 'SourceEdges', 'Construction')
            feature.addProperty('App::PropertyLength', 'ChamferHeight', 'Chamfer')
            feature.addProperty('App::PropertyAngle', 'ChamferAngle', 'Chamfer')
        feature.Label = label
        feature.BaseFeature = source
        feature.SourceEdges = (reference, edges)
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
        'additional_seam_count': len(base_regions),
        'chamfer_height_mm': drop, 'chamfer_angle_deg': 45,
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
