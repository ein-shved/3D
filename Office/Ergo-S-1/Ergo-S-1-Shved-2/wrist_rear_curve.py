"""Fair continuation of the rear wrist edge into the opposite straight edge."""
import json
import math
import FreeCAD as App
import Part


def make_extension(source, target, fraction):
    assert 0 < fraction < 1
    a, b = [vertex.Point for vertex in target.Vertexes]
    axis = b-a
    length = axis.Length
    axis.normalize()
    assert abs(target.Length-length) < 1e-6
    assert all((point-a).cross(axis).Length < 1e-6 for point in target.discretize(Number=9))
    parameter = min([source.FirstParameter, source.LastParameter],
                    key=lambda t: Part.Vertex(source.valueAt(t)).distToShape(target)[0])
    start = source.valueAt(parameter)
    tangent = source.tangentAt(parameter)
    if parameter == source.FirstParameter:
        tangent = -tangent
    end = a+(b-a)*fraction
    delta = end-start
    _, first, second = source.Curve.getD2(parameter)
    curvature = (second-first*(second.dot(first)/first.dot(first)))/first.dot(first)
    # Match the source's geometric curvature as well as its tangent.  The
    # endpoint direction is free: minimise squared third derivative with a
    # straightening (zero-curvature) end, rather than imposing a right angle.
    velocity = tangent*delta.Length
    acceleration = curvature*(delta.Length**2)
    c5 = (delta-velocity-acceleration/3)*(3/8)
    c4 = c5*(-5)
    c3 = -acceleration/6+c5*(20/3)
    coefficients = [start, velocity, acceleration/2, c3, c4, c5]
    poles = [sum((coefficients[k]*(math.comb(i,k)/math.comb(5,k))
                  for k in range(i+1)), App.Vector()) for i in range(6)]
    curve = Part.BSplineCurve()
    curve.buildFromPolesMultsKnots(poles, [6, 6], [0., 1.], False, 5)
    edge = curve.toShape()
    assert edge.isValid() and len(edge.Edges) == 1
    assert min(edge.tangentAt(i/100).dot(delta) for i in range(101)) > 0
    initial_angle = math.degrees(math.acos(min(1., edge.tangentAt(0).dot(tangent))))
    final_angle = math.degrees(math.acos(max(-1., min(1., edge.tangentAt(1).dot(axis)))))
    _, new_first, new_second = curve.getD2(0)
    new_curvature = (new_second-new_first*(new_second.dot(new_first)/new_first.dot(new_first)))/new_first.dot(new_first)
    curvature_error = (new_curvature-curvature).Length
    assert initial_angle < 1e-5 and curvature_error < 1e-9
    assert Part.Vertex(edge.valueAt(1)).distToShape(target)[0] < 1e-7
    report = {
        'method': 'minimum-jerk quintic; G2 at source, free endpoint direction, straightening end',
        'source_start_parameter': parameter,
        'source_connection_point': list(start),
        'target_point': list(end),
        'target_fraction': fraction,
        'control_points': [list(point) for point in poles],
        'length_mm': edge.Length,
        'source_tangent_angle_deg': initial_angle,
        'source_curvature_error_per_mm': curvature_error,
        'target_angle_deg': final_angle,
        'valid': True,
    }
    return edge, report


def build_extension(doc, root, settings):
    source_obj = doc.getObject(settings['source_feature'])
    target_obj = doc.getObject(settings['target_feature'])
    source = source_obj.Shape.getElement(settings['source_edge'])
    target = target_obj.Shape.getElement(settings['target_edge'])
    edge, report = make_extension(source, target, settings['target_fraction'])
    group = doc.getObject('WristRestDraft')
    if group is None:
        group = doc.addObject('App::DocumentObjectGroup', 'WristRestDraft')
    group.Label = 'Кисть — прикидочные рёбра'
    obj = doc.getObject('WristRearCurveExtension')
    if obj is None:
        obj = doc.addObject('Part::Feature', 'WristRearCurveExtension')
        obj.addProperty('App::PropertyLinkSubHidden', 'SourceEdge', 'Construction')
        obj.addProperty('App::PropertyLinkSubHidden', 'TargetEdge', 'Construction')
        obj.addProperty('App::PropertyFloat', 'TargetFraction', 'Measurements')
        obj.addProperty('App::PropertyLength', 'CurveLength', 'Measurements')
        obj.addProperty('App::PropertyAngle', 'SourceTangentAngle', 'Measurements')
        obj.addProperty('App::PropertyAngle', 'TargetAngle', 'Measurements')
        for name in ['TargetFraction', 'CurveLength', 'SourceTangentAngle', 'TargetAngle']:
            obj.setEditorMode(name, 1)
    obj.Label = 'Кисть — плавное продолжение к середине ребра'
    obj.Shape = edge
    obj.SourceEdge = (source_obj, [settings['source_edge']])
    obj.TargetEdge = (target_obj, [settings['target_edge']])
    obj.TargetFraction = report['target_fraction']
    obj.CurveLength = report['length_mm']
    obj.SourceTangentAngle = report['source_tangent_angle_deg']
    obj.TargetAngle = report['target_angle_deg']
    if obj not in group.Group:
        group.addObject(obj)
    obj.recompute()
    group.Visibility = True
    obj.Visibility = True
    if App.GuiUp:
        obj.ViewObject.LineColor = (.95, .45, .15)
        obj.ViewObject.LineWidth = 3.
        obj.ViewObject.PointSize = 5.
    report.update(source_feature=source_obj.Name, source_edge=settings['source_edge'],
                  target_feature=target_obj.Name, target_edge=settings['target_edge'])
    (root/'wrist-rear-curve-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return obj, report
