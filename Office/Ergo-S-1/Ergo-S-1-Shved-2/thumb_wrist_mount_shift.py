"""Native pads and pocket move both wrist screws and extend the Thumb shelf."""
import json
import FreeCAD as App
import Part
import Sketcher


def _object(doc, body, kind, name):
    obj = doc.getObject(name)
    return obj if obj is not None else body.newObject(kind, name)


def _hole_profile(doc, body, name, source, shifted):
    profile = _object(doc, body, 'Sketcher::SketchObject', name)
    profile.Placement = source.Placement
    if not profile.GeometryCount:
        for i, circle in enumerate(source.Geometry):
            centre = App.Vector(circle.Center)
            if shifted:
                centre.y -= doc.ThumbMountShiftParameters.Shift.Value
            index = profile.addGeometry(Part.Circle(centre, App.Vector(0, 0, 1), circle.Radius), False)
            constraints = [Sketcher.Constraint('DistanceX', index, 3, centre.x),
                           Sketcher.Constraint('DistanceY', index, 3, centre.y),
                           Sketcher.Constraint('Diameter', index, circle.Radius*2)]
            for j, constraint in enumerate(constraints):
                k = profile.addConstraint(constraint)
                expression = 'ThumbMountHoles.Constraints['+str(i*3+j)+']'
                if j == 1 and shifted:
                    expression += ' - ThumbMountShiftParameters.Shift'
                profile.setExpression('Constraints['+str(k)+']', expression)
    profile.recompute()
    return profile


def build_shift(doc, root, settings=None):
    settings = settings or {}
    body, source, source_holes = doc.ThumbBody, doc.ThumbRemainingSeamsChamfer, doc.ThumbMountHoles
    pose = source_holes.Placement
    depth = doc.MainParameters.PlateDepth.Value
    params = doc.getObject('ThumbMountShiftParameters')
    if params is None:
        params = doc.addObject('App::FeaturePython', 'ThumbMountShiftParameters')
        for name in ['Shift', 'OriginalUnderWrist', 'EffectiveUnderWrist']:
            params.addProperty('App::PropertyLength', name, 'Mounting')
        params.Shift = settings.get('shift_mm', 2.)
        params.setExpression('EffectiveUnderWrist', 'OriginalUnderWrist + Shift')
        for name in ['OriginalUnderWrist', 'EffectiveUnderWrist']:
            params.setEditorMode(name, 1)
    params.Label = 'Thumb — перенос креплений и удлинение полки'
    params.OriginalUnderWrist = body.MountUnderWrist.Value
    params.recompute()
    shift = params.Shift.Value
    assert 0 < shift <= 5.
    fill_profile = _hole_profile(doc, body, 'ThumbWristFillHolesProfile', source_holes, False)
    fill_profile.Label = 'Thumb — заполнение прежних отверстий кисти'
    filled = _object(doc, body, 'PartDesign::Pad', 'ThumbWristFillHoles')
    filled.Label = 'Thumb — прежние отверстия закрыты'
    filled.BaseFeature, filled.Profile = source, fill_profile
    filled.setExpression('Length', 'MainParameters.PlateDepth')
    filled.Reversed, filled.Refine = True, True
    filled.recompute()
    assert len(filled.Shape.Solids) == 1
    local = [pose.inverse().multVec(v.Point) for v in doc.ThumbOutline.Shape.Vertexes]
    front, left, right = min(p.y for p in local), min(p.x for p in local), max(p.x for p in local)
    profile = _object(doc, body, 'Sketcher::SketchObject', 'ThumbWristExtensionProfile')
    profile.Label = 'Thumb — удлинение полки под кисть'
    profile.Placement = pose
    if not profile.GeometryCount:
        points = [App.Vector(left, front, 0), App.Vector(right, front, 0),
                  App.Vector(right, front-shift, 0), App.Vector(left, front-shift, 0)]
        for i in range(4):
            profile.addGeometry(Part.LineSegment(points[i], points[(i+1)%4]), False)
        for i in range(4):
            profile.addConstraint(Sketcher.Constraint('Coincident', i, 2, (i+1)%4, 1))
        for i in [0, 2]:
            profile.addConstraint(Sketcher.Constraint('Horizontal', i))
        for i in [1, 3]:
            profile.addConstraint(Sketcher.Constraint('Vertical', i))
        profile.addConstraint(Sketcher.Constraint('DistanceX', 0, 1, left))
        profile.addConstraint(Sketcher.Constraint('DistanceY', 0, 1, front))
        profile.addConstraint(Sketcher.Constraint('Distance', 0, right-left))
        k = profile.addConstraint(Sketcher.Constraint('Distance', 1, shift))
        profile.setExpression('Constraints['+str(k)+']', 'ThumbMountShiftParameters.Shift')
    else:
        for k, value in [(8, left), (9, front), (10, right-left)]:
            profile.setDatum(k, App.Units.Quantity(str(value)+' mm'))
    profile.recompute()
    extended = _object(doc, body, 'PartDesign::Pad', 'ThumbWristExtension')
    extended.Label = 'Thumb — полка продлена под кисть'
    extended.BaseFeature, extended.Profile = filled, profile
    extended.setExpression('Length', 'MainParameters.PlateDepth')
    extended.Reversed, extended.Refine = True, True
    extended.recompute()
    assert len(extended.Shape.Solids) == 1
    holes = _hole_profile(doc, body, 'ThumbWristMountHoles', source_holes, True)
    holes.Label = 'Thumb — новые центры M4 дальше под кистью'
    pocket = _object(doc, body, 'PartDesign::Pocket', 'ThumbWristMountPocket')
    pocket.Label = 'Thumb — перенесённые отверстия кисти, Ø4,5 мм'
    pocket.BaseFeature, pocket.Profile = extended, holes
    pocket.setExpression('Length', 'MainParameters.PlateDepth')
    pocket.Reversed, pocket.Refine = False, True
    if 'SourceThumb' not in pocket.PropertiesList:
        pocket.addProperty('App::PropertyLinkHidden', 'SourceThumb', 'Mount shift')
    pocket.SourceThumb = source
    pocket.recompute()
    body.Tip = pocket
    body.recompute()
    shape = pocket.Shape
    assert len(shape.Solids) == 1
    shape.check(True)
    expected_gain = shift*(right-left)*depth
    assert abs(shape.Volume-source.Shape.Volume-expected_gain) < 1e-4
    assert shape.common(doc.Body.Shape).Volume < 1e-6
    normal = pose.Rotation.multVec(App.Vector(0, 0, 1))
    centres = []
    for circle in holes.Geometry:
        world = pose.multVec(circle.Center)
        probe = Part.makeCylinder(circle.Radius-.001, depth, world, -normal)
        assert probe.common(shape).Volume < 1e-6
        centres.append(dict(local=list(circle.Center), world=list(world),
                            centre_to_thumb_front_mm=circle.Center.y-(front-shift)))
    assert min(c['centre_to_thumb_front_mm'] for c in centres) >= 6.-1e-6
    if App.GuiUp:
        appearance = list(source.ViewObject.ShapeAppearance)
        body.ViewObject.ShapeAppearance = appearance
        for feature in [filled, extended, pocket]:
            feature.ViewObject.ShapeAppearance = appearance
            feature.ViewObject.LineColor = source.ViewObject.LineColor
            feature.ViewObject.LineWidth = source.ViewObject.LineWidth
            feature.ViewObject.Deviation = source.ViewObject.Deviation
    for feature in [source, fill_profile, filled, profile, extended, holes]:
        feature.Visibility = False
    pocket.Visibility = True
    report = dict(shift_mm=shift, extension_mm=shift, hole_diameter_mm=4.5,
                  effective_under_wrist_mm=params.EffectiveUnderWrist.Value,
                  hole_centres=centres, original_volume_mm3=source.Shape.Volume,
                  final_volume_mm3=shape.Volume, added_stock_mm3=expected_gain,
                  base_intersection_mm3=0., solid_count=1, bop_check_passed=True,
                  native_features=True, parameters_feature=params.Name,
                  hole_profile=holes.Name, final_feature=pocket.Name)
    (root/'thumb-wrist-mount-shift-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return pocket, report
