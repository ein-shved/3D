"""A tangent continuation of the approved side profile in the green plane."""
import json
import math
import FreeCAD as App
import Part


def build_continuation(doc, root, settings):
    source = doc.getObject(settings['source_feature'])
    target = doc.getObject(settings['target_feature'])
    incoming = source.Shape.getElement(settings['source_edge'])
    destination = target.Shape.getElement(settings['target_edge'])
    plane_obj = doc.getObject('WristSideTangentPlane')
    plane = plane_obj.Shape.Faces[0]
    normal = plane.normalAt(0, 0)
    normal.normalize()
    origin = plane.Vertexes[0].Point
    # The upper endpoint is fixed; continue from the opposite, lower end.
    ends = [incoming.FirstParameter, incoming.LastParameter]
    up = source.AverageUpperNormal
    parameter = min(ends, key=lambda u: incoming.valueAt(u).dot(up))
    start = incoming.valueAt(parameter)
    initial = incoming.tangentAt(parameter)
    if parameter == incoming.FirstParameter:
        initial = -initial
    initial.normalize()
    assert abs(initial.dot(normal)) < 1e-8
    initial -= normal * initial.dot(normal)
    initial.normalize()
    fraction = settings.get('target_fraction', .5)
    target_parameter = destination.getParameterByLength(destination.Length * fraction)
    end = destination.valueAt(target_parameter)
    chord = end - start
    final = normal.cross(destination.tangentAt(target_parameter))
    final.normalize()
    if final.dot(chord) < 0:
        final = -final
    # Minimum bending cubic endpoint speeds, constrained to avoid inflections.
    dot = initial.dot(final)
    rhs0, rhs1 = 3 * chord.dot(initial), 3 * chord.dot(final)
    speed0 = (2 * rhs0 - dot * rhs1) / (4 - dot * dot)
    speed1 = (2 * rhs1 - dot * rhs0) / (4 - dot * dot)
    cross = initial.cross(final).dot(normal)
    assert abs(cross) > 1e-6
    limit0 = 3 * abs(chord.cross(final).dot(normal) / cross)
    limit1 = 3 * abs(initial.cross(chord).dot(normal) / cross)
    speed0 = min(speed0, .9 * limit0)
    speed1 = min((rhs1 - dot * speed0) / 2, .9 * limit1)
    assert speed0 > 0 and speed1 > 0
    poles = [start, start + initial * speed0 / 3,
             end - final * speed1 / 3, end]
    curve = Part.BSplineCurve()
    curve.buildFromPolesMultsKnots(poles, [4, 4], [0., 1.], False, 3)
    shape = curve.toShape()
    maximum_plane_error = max(abs((p - origin).dot(normal)) for p in poles)
    signs = []
    for i in range(101):
        _, first, second = curve.getD2(i / 100)
        signs.append(first.cross(second).dot(normal))
    assert min(signs) * max(signs) > 0
    assert maximum_plane_error < 1e-7 and shape.isValid()
    obj = doc.getObject('WristSidePlanarContinuation')
    if obj is None:
        obj = doc.addObject('Part::Feature', 'WristSidePlanarContinuation')
        obj.addProperty('App::PropertyLinkSubHidden', 'SourceEdge', 'Source')
        obj.addProperty('App::PropertyLinkSubHidden', 'TargetEdge', 'Source')
        obj.addProperty('App::PropertyLink', 'ReferencePlane', 'Source')
        obj.addProperty('App::PropertyLength', 'Length', 'Measurements')
        obj.addProperty('App::PropertyFloat', 'TargetFraction', 'Measurements')
        obj.setEditorMode('Length', 1)
    obj.Label = 'Кисть — плавное продолжение в зелёной плоскости'
    obj.Shape = shape
    obj.SourceEdge = (source, [settings['source_edge']])
    obj.TargetEdge = (target, [settings['target_edge']])
    obj.ReferencePlane = plane_obj
    obj.Length = shape.Length
    obj.TargetFraction = fraction
    doc.WristRestDraft.addObject(obj)
    obj.recompute()
    obj.Visibility = True
    if App.GuiUp:
        obj.ViewObject.LineColor = (1., .35, .08)
        obj.ViewObject.LineWidth = 4.
        obj.ViewObject.PointSize = 5.
    report = {
        'length_mm': shape.Length,
        'start': list(start), 'end': list(end),
        'maximum_plane_error_mm': maximum_plane_error,
        'tangent_join_error_deg': math.degrees(initial.getAngle(curve.tangent(0)[0])),
        'target_angle_deg': math.degrees(final.getAngle(destination.tangentAt(target_parameter))),
        'target_fraction_by_length': fraction,
        'no_inflections': True,
    }
    (root / 'wrist-planar-continuation-report.json').write_text(json.dumps(report, indent=2) + '\n')
    return obj, report
