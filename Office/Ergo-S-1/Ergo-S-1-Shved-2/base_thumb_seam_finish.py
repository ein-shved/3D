"""Level the selected Base seam and meet it with a 45-degree Thumb chamfer."""
import json
import math
import FreeCAD as App
import Part
import MeshPart


def build_finish(doc, root):
    recipe = json.loads((root/'base-thumb-seam-region.json').read_text())
    base_source = doc.getObject(recipe['base_source'])
    thumb_source = doc.getObject(recipe['thumb_source'])
    pose = doc.getObject(recipe['reference_frame']).Placement
    inverse = pose.inverse()
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    boundary = [App.Vector(*p) for p in recipe['base_boundary_points_world']]
    level = doc.getObject('BaseThumbSeamLevel')
    drop = level.LevelDrop.Value if level else recipe['level_drop_mm']
    width = level.SideStripDepth.Value if level else recipe['base_strip_depth_mm']
    assert drop > 0 and width > 0
    assert all(inverse.multVec(p).z >= -drop-1e-7 for p in boundary)
    side_faces = [(i, f) for i, f in enumerate(base_source.Shape.Faces, 1)
                  if isinstance(f.Surface, Part.Plane)
                  and all(f.distToShape(Part.Vertex(p))[0] < 1e-6 for p in boundary)]
    assert len(side_faces) == 1
    side_index, side = side_faces[0]
    outward = side.normalAt(0, 0)
    assert abs(outward.dot(normal)) < 1e-7
    strip = side.extrude(-outward*width)
    above = Part.makeBox(1000, 1000, 1000, App.Vector(-500, -500, -drop))
    above.Placement = pose.multiply(above.Placement)
    tool = strip.common(above)
    base = base_source.Shape.cut(tool).removeSplitter()
    assert base.isValid() and len(base.Solids) == len(base.Shells) == 1
    assert base.cut(base_source.Shape).Volume < 1e-6
    new_sides = [f for f in base.Faces
                 if isinstance(f.Surface, Part.Plane)
                 and f.normalAt(0, 0).dot(outward) > 1-1e-8
                 and abs(outward.dot(f.CenterOfMass-side.CenterOfMass)) < 1e-6]
    assert len(new_sides) == 1
    new_side = new_sides[0]
    top_vertices = [v.Point for v in new_side.Vertexes
                    if abs(inverse.multVec(v.Point).z+drop) < 1e-6]
    assert len(top_vertices) == 2
    assert abs(max(inverse.multVec(v.Point).z for v in new_side.Vertexes)+drop) < 1e-6
    caps = [f for f in base.Faces if isinstance(f.Surface, Part.Plane)
            and f.normalAt(0, 0).dot(normal) > 1-1e-8
            and abs(inverse.multVec(f.CenterOfMass).z+drop) < 1e-6]
    assert len(caps) == 1
    cap_depth = max(-outward.dot(v.Point-side.CenterOfMass) for v in caps[0].Vertexes)
    assert cap_depth < width-1e-5

    if level is None:
        level = doc.Body.newObject('PartDesign::Feature', 'BaseThumbSeamLevel')
        level.addProperty('App::PropertyLength', 'LevelDrop', 'Seam')
        level.addProperty('App::PropertyLength', 'SideStripDepth', 'Seam')
        level.addProperty('App::PropertyLinkSubHidden', 'SourceSideFace', 'Construction')
        level.addProperty('App::PropertyLinkHidden', 'PlaneReference', 'Construction')
    level.Label = 'Base — ровная кромка стыка с Thumb, −0,25 мм'
    level.BaseFeature = base_source
    level.LevelDrop, level.SideStripDepth = drop, width
    level.SourceSideFace = (base_source, ['Face'+str(side_index)])
    level.PlaneReference = doc.getObject(recipe['reference_frame'])
    level.Shape = base
    doc.Body.Tip = level
    level.recompute()
    doc.Body.recompute()
    assert abs(doc.Body.Shape.Volume-base.Volume) < 1e-6

    edge_points = [pose.multVec(App.Vector(*p)) for p in recipe['thumb_upper_edge_points_local']]
    edges = [i for i, edge in enumerate(thumb_source.Shape.Edges, 1)
             if len(edge.Vertexes) == 2
             and all(min((v.Point-p).Length for v in edge.Vertexes) < 1e-6 for p in edge_points)]
    assert len(edges) == 1
    chamfer = doc.getObject('ThumbBaseSeamChamfer')
    if chamfer is None:
        chamfer = doc.ThumbBody.newObject('PartDesign::Chamfer', 'ThumbBaseSeamChamfer')
    chamfer.Label = 'Thumb — фаска 0,25 × 45° до ровной кромки Base'
    chamfer.Base = (thumb_source, ['Edge'+str(edges[0])])
    chamfer.BaseFeature = thumb_source
    chamfer.ChamferType = 0  # Equal distances on orthogonal top/side faces.
    chamfer.UseAllEdges = False
    chamfer.Size = drop
    chamfer.Refine = True
    chamfer.recompute()
    doc.ThumbBody.Tip = chamfer
    doc.ThumbBody.recompute()
    thumb = chamfer.Shape
    assert thumb.isValid() and len(thumb.Solids) == len(thumb.Shells) == 1
    assert abs(doc.ThumbBody.Shape.Volume-thumb.Volume) < 1e-6
    assert thumb.cut(thumb_source.Shape).Volume < 1e-6
    assert base.common(thumb).Volume < 1e-6
    mate_sides = [f for f in thumb.Faces if isinstance(f.Surface, Part.Plane)
                  and f.normalAt(0, 0).dot(-outward) > 1-1e-8
                  and f.distToShape(new_side)[0] < .31
                  and abs(max(inverse.multVec(v.Point).z for v in f.Vertexes)+drop) < 1e-6]
    assert len(mate_sides) == 1
    seam_gap = new_side.distToShape(mate_sides[0])[0]
    assert abs(seam_gap-.3) < 1e-6
    bevel_normal = normal-outward
    bevel_normal.normalize()
    bevels = [(i, f) for i, f in enumerate(thumb.Faces, 1)
              if isinstance(f.Surface, Part.Plane)
              and f.normalAt(0, 0).dot(bevel_normal) > 1-1e-8]
    assert len(bevels) == 1
    bevel_index, bevel = bevels[0]
    bevel_heights = [inverse.multVec(v.Point).z for v in bevel.Vertexes]
    assert abs(min(bevel_heights)+drop) < 1e-6 and abs(max(bevel_heights)) < 1e-6
    base_source.Visibility = False
    thumb_source.Visibility = False
    level.Visibility = True
    chamfer.Visibility = True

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
        for obj in [level, doc.Body]:
            obj.ViewObject.ShapeAppearance = materials
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Transparency = 0
            obj.ViewObject.Visibility = True
        green = App.Material()
        green.DiffuseColor = (.73, .85, .79)
        for obj in [chamfer, doc.ThumbBody]:
            obj.ViewObject.ShapeAppearance = [green]
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Transparency = 0
            obj.ViewObject.Visibility = True

    print_base = base.copy()
    print_base.rotate(App.Vector(), App.Vector(0, 1, 0), -90)
    print_thumb = thumb.copy()
    print_thumb.Placement = inverse.multiply(print_thumb.Placement)
    meshes = {}
    for filename, shape in [('MainBase-print-left.stl', print_base),
                            ('ThumbPlate-print-flat.stl', print_thumb)]:
        bounds = shape.optimalBoundingBox()
        shape.translate(App.Vector(-bounds.XMin, -bounds.YMin, -bounds.ZMin))
        mesh = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.07,
                                      AngularDeflection=math.radians(12), Relative=False)
        assert mesh.isSolid() and not mesh.hasNonManifolds()
        mesh.write(str(root/filename))
        meshes[filename] = {'closed': True, 'facets': mesh.CountFacets}
    report = {
        'base_tip': level.Name, 'thumb_tip': chamfer.Name,
        'base_source': base_source.Name, 'thumb_source': thumb_source.Name,
        'base_source_side_face': side_index, 'thumb_source_edge': edges[0],
        'thumb_chamfer_face': bevel_index,
        'base_level_relative_to_thumb_top_mm': -drop,
        'thumb_chamfer_size_mm': drop, 'thumb_chamfer_angle_deg': 45,
        'straight_base_edge_length_mm': (top_vertices[1]-top_vertices[0]).Length,
        'base_flat_cap_area_mm2': caps[0].Area,
        'maximum_inward_base_trim_width_mm': cap_depth,
        'processed_seam_gap_mm': seam_gap,
        'base_removed_material_mm3': base_source.Shape.cut(base).Volume,
        'thumb_removed_material_mm3': thumb_source.Shape.cut(thumb).Volume,
        'final_base_volume_mm3': base.Volume, 'final_thumb_volume_mm3': thumb.Volume,
        'assembly_intersection_mm3': base.common(thumb).Volume,
        'both_bodies_valid': True, 'one_solid_per_body': True,
        'meshes': meshes, 'sliced': False,
    }
    (root/'base-thumb-seam-finish-report.json').write_text(json.dumps(report, indent=2)+'\n')
    plate_path = root/'thumb-plate-report.json'
    if plate_path.exists():
        plate = json.loads(plate_path.read_text())
        plate.update(volume_mm3=thumb.Volume, tip=chamfer.Name,
                     seam_finish_report='base-thumb-seam-finish-report.json', closed_mesh=True)
        plate_path.write_text(json.dumps(plate, indent=2)+'\n')
    if doc.getObject('BaseRemainingSeamsChamfer') is not None:
        script = root/'base_thumb_other_seams.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_remaining'](doc, root)
        report['final_base_tip'] = doc.Body.Tip.Name
        report['final_thumb_tip'] = doc.ThumbBody.Tip.Name
        report['other_seams_report'] = 'base-thumb-other-seams-report.json'
        (root/'base-thumb-seam-finish-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report
