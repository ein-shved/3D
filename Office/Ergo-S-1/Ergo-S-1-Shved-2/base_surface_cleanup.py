"""Fill the tiny tetrahedral notch where the wrist shelf meets the Base."""
import json
import FreeCAD as App
import Part


def build_cleanup(doc, root):
    source = doc.BaseRoofSimplified
    points = [App.Vector(*p) for p in [
        (50.96404031327044, 63.66749872278232, 21.30418336427337),
        (51.10800817741762, 63.3941264535259, 21.28126588717481),
        (51.10912571847419, 63.397196872344146, 21.26445620376056),
        (51.123496357831, 63.40071223190313, 21.266053699975778),
    ]]
    original = source.Shape
    for point in points:
        assert min((v.Point-point).Length for v in original.Vertexes) < 1e-6
    faces = []
    for ids in [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]:
        corners = [points[i] for i in ids]
        faces.append(Part.Face(Part.makePolygon(corners+[corners[0]])))
    shell = Part.makeShell(faces)
    assert shell.isClosed()
    tool = Part.makeSolid(shell)
    if tool.Volume < 0:
        tool.reverse()
    assert tool.isValid() and tool.common(original).Volume < 1e-9
    result = original.fuse(tool).removeSplitter()
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert len(result.Faces) == len(original.Faces)-2
    removed = original.cut(result).Volume
    added = result.cut(original).Volume
    assert removed < 1e-9 and abs(added-tool.Volume) < 1e-9
    assert result.common(doc.ThumbBody.Shape).Volume < 1e-6
    assert result.common(doc.AllSwitchCutouts.Shape).Volume < 1e-6
    for face in result.Faces:
        assert not (face.Area < .003 and min((face.CenterOfMass-p).Length for p in points) < 1)

    feature = doc.getObject('BaseSurfaceCleanup')
    if feature is None:
        feature = doc.Body.newObject('PartDesign::Feature', 'BaseSurfaceCleanup')
        feature.addProperty('App::PropertyVectorList', 'RepairPoints', 'Construction')
    feature.Label = 'Base — устранение микровыщербины у полки'
    feature.BaseFeature = source
    feature.RepairPoints = points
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
        'repair_volume_mm3': tool.Volume,
        'added_material_mm3': added, 'removed_material_mm3': removed,
        'faces_before': len(original.Faces), 'faces_after': len(result.Faces),
        'valid': result.isValid(), 'solids': len(result.Solids),
        'final_base_volume_mm3': result.Volume, 'sliced': False,
    }
    if doc.getObject('WristShelfLeftTrim') is not None:
        script = root/'wrist_shelf_left_trim.py'
        namespace = {}
        exec(compile(script.read_text(), str(script), 'exec'), namespace)
        namespace['build_trim'](doc, root)
        report['final_body_tip'] = doc.Body.Tip.Name
        report['wrist_shelf_trim_report'] = 'wrist-shelf-left-trim-report.json'
    (root/'base-surface-cleanup-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report
