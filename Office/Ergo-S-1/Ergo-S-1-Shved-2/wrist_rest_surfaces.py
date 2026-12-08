"""Restore the selected original wrist surfaces in the Shved-2 frame."""
import hashlib
import json
from collections import Counter
import FreeCAD as App
import Part


def build_surfaces(doc, root):
    recipe = json.loads((root/'wrist-rest-surfaces-recipe.json').read_text())
    snapshot = root/recipe['snapshot']
    assert hashlib.sha256(snapshot.read_bytes()).hexdigest() == recipe['snapshot_sha256']
    copied = Part.read(str(snapshot))
    assert copied.isValid() and len(copied.Solids) == 0
    assert len(copied.Faces) == len(recipe['source_faces']) == 17
    before = [(body, body.Tip, body.Shape.Volume, len(body.Shape.Faces))
              for body in [doc.Body, doc.ThumbBody]]
    contour = doc.getObject(recipe['existing_contour'])
    main_index = recipe['source_faces'].index(recipe['main_face'])
    main_face = copied.Faces[main_index]
    missing = contour.Shape.cut(main_face.OuterWire).Length
    extra = main_face.OuterWire.cut(contour.Shape).Length
    assert missing < 1e-6 and extra < 1e-6

    group = doc.getObject('WristRestSurfaces')
    if group is None:
        group = doc.addObject('App::DocumentObjectGroup', 'WristRestSurfaces')
        group.addProperty('App::PropertyString', 'SourceFile', 'Source')
        group.addProperty('App::PropertyString', 'SourceObject', 'Source')
        group.addProperty('App::PropertyStringList', 'SourceFaces', 'Source')
        group.addProperty('App::PropertyPlacement', 'SourceToProject', 'Source')
        group.addProperty('App::PropertyLinkHidden', 'ExistingContour', 'Source')
        group.addProperty('App::PropertyString', 'ReferenceSnapshot', 'Source')
    group.Label = 'Кисть — поверхности исходного корпуса'
    group.SourceFile = recipe['source_file']
    group.SourceObject = recipe['source_object']
    group.SourceFaces = recipe['source_faces']
    group.SourceToProject = App.Placement(App.Matrix(*recipe['source_to_project_matrix']))
    group.ExistingContour = contour
    group.ReferenceSnapshot = recipe['snapshot']
    sides = doc.getObject('WristRestSideSurfaces')
    if sides is None:
        sides = doc.addObject('App::DocumentObjectGroup', 'WristRestSideSurfaces')
    sides.Label = 'Кисть — боковые поверхности и переходы'

    secondary, objects, face_reports = [], [], []
    for index, (source_name, shape, reference) in enumerate(zip(
            recipe['source_faces'], copied.Faces, recipe['faces'])):
        main = index == main_index
        name = 'WristRestUpperSurface' if main else 'WristRestSurface_'+source_name
        obj = doc.getObject(name)
        if obj is None:
            obj = doc.addObject('Part::Feature', name)
            obj.addProperty('App::PropertyString', 'SourceFace', 'Source')
            obj.addProperty('App::PropertyString', 'SurfaceType', 'Source')
        obj.Label = 'Кисть — основная поверхность' if main else 'Кисть — '+source_name
        obj.SourceFace = source_name
        obj.SurfaceType = reference['surface_type']
        obj.Shape = shape.copy()
        obj.recompute()
        assert obj.Shape.isValid() and len(obj.Shape.Faces) == 1 and len(obj.Shape.Solids) == 0
        assert abs(obj.Shape.Area-reference['area_mm2']) < 1e-5
        obj.Visibility = True
        if App.GuiUp:
            material = App.Material()
            material.DiffuseColor = (.86, .73, .49) if main else (.94, .72, .42)
            obj.ViewObject.ShapeAppearance = [material]
            obj.ViewObject.Transparency = 30 if main else 20
            obj.ViewObject.LineColor = (.35, .26, .13)
            obj.ViewObject.LineWidth = 1.5
            obj.ViewObject.DisplayMode = 'Flat Lines'
            obj.ViewObject.Deviation = .1
            obj.ViewObject.AngularDeflection = 12
        if not main:
            secondary.append(obj)
        objects.append(obj)
        face_reports.append({'object': obj.Name, 'source_face': source_name,
                             'surface_type': obj.SurfaceType,
                             'area_mm2': obj.Shape.Area, 'valid': True})
    sides.Group = secondary
    group.Group = [objects[main_index], sides]
    sides.Visibility = True
    group.Visibility = True
    # The existing boundary remains the reference for the main curved face.
    contour.Visibility = False
    for body, tip, volume, face_count in before:
        assert body.Tip == tip and abs(body.Shape.Volume-volume) < 1e-6
        assert len(body.Shape.Faces) == face_count

    report = {
        'group': group.Name, 'source_file': recipe['source_file'],
        'source_object': recipe['source_object'],
        'source_faces': recipe['source_faces'],
        'face_count': len(objects), 'secondary_face_count': len(secondary),
        'surface_types': dict(Counter(o.SurfaceType for o in objects)),
        'main_surface': objects[main_index].Name,
        'existing_contour': contour.Name,
        'contour_missing_length_mm': missing, 'contour_extra_length_mm': extra,
        'source_snapshot': recipe['snapshot'], 'source_file_required_to_open_project': False,
        'native_surfaces_only': True, 'solid_count': 0,
        'base_and_thumb_unchanged': True, 'faces': face_reports,
    }
    (root/'wrist-rest-surfaces-report.json').write_text(json.dumps(report, indent=2)+'\n')
    if doc.getObject('WristRestFittedSurfaces') is not None:
        script = root/'wrist_rest_fit.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_fit'](doc, root)
        report['fitted_surfaces_group'] = 'WristRestFittedSurfaces'
    return report
