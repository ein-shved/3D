"""Construction plane containing the selected wrist edge and tangent to its skin."""
import json
import math
import FreeCAD as App
import Part


def build_plane(doc, root):
    source = doc.getObject('WristRestFitted_Face3946')
    face = source.Shape.getElement('Face1')
    edge_name = 'Edge2'
    fit_report = root/'wrist-rest-fit-report.json'
    if fit_report.exists():
        profile = json.loads(fit_report.read_text()).get('front_round',{})
        if profile and profile.get('normal_depth_mm'):
            edge_name = 'Edge'+str(profile['side_terminal_edge_index'])
    edge = source.Shape.getElement(edge_name)
    points = edge.discretize(Number=41)
    origin = points[0]
    along = points[-1]-origin
    along.normalize()
    normal = along.cross(points[len(points)//2]-origin)
    normal.normalize()
    across = normal.cross(along)
    across.normalize()
    deviations = [abs((point-origin).dot(normal)) for point in points]
    angles = []
    for point in points:
        uv = face.Surface.parameter(point)
        n = face.normalAt(*uv)
        angles.append(math.degrees(math.asin(min(1., n.cross(normal).Length))))
    assert max(deviations) < 1e-7
    assert max(angles) < .001
    length = max((point-origin).dot(along) for point in points)
    corners = [origin+along*u+across*v for u,v in
               [(-20.,-15.), (length+20.,-15.),
                (length+20.,15.), (-20.,15.)]]
    shape = Part.Face(Part.makePolygon(corners+[corners[0]]))
    assert shape.isValid()
    group = doc.getObject('WristRestDraft')
    if group is None:
        group = doc.addObject('App::DocumentObjectGroup', 'WristRestDraft')
        group.Label = 'Кисть — прикидочные рёбра'
    obj = doc.getObject('WristSideTangentPlane')
    if obj is None:
        obj = doc.addObject('Part::Feature', 'WristSideTangentPlane')
        obj.addProperty('App::PropertyLinkSubHidden', 'SourceFace', 'Construction')
        obj.addProperty('App::PropertyLinkSubHidden', 'ContainingEdge', 'Construction')
        obj.addProperty('App::PropertyLength', 'MaxEdgeDeviation', 'Measurements')
        obj.addProperty('App::PropertyAngle', 'MaxTangentDeviation', 'Measurements')
        for name in ['MaxEdgeDeviation', 'MaxTangentDeviation']:
            obj.setEditorMode(name, 1)
    obj.Label = 'Кисть — касательная плоскость вдоль бокового ребра'
    obj.Shape = shape
    obj.SourceFace = (source, ['Face1'])
    obj.ContainingEdge = (source, [edge_name])
    obj.MaxEdgeDeviation = max(deviations)
    obj.MaxTangentDeviation = max(angles)
    if obj not in group.Group:
        group.addObject(obj)
    obj.recompute()
    group.Visibility = True
    obj.Visibility = True
    if App.GuiUp:
        obj.ViewObject.ShapeColor = (.45, .8, .65)
        obj.ViewObject.LineColor = (.15, .55, .4)
        obj.ViewObject.Transparency = 70
        obj.ViewObject.LineWidth = 2.
    report = dict(source_face='WristRestFitted_Face3946.Face1',
                  containing_edge='WristRestFitted_Face3946.'+edge_name,
                  origin=list(origin), normal=list(normal),
                  max_edge_deviation_mm=max(deviations),
                  max_tangent_deviation_deg=max(angles),
                  corners=[list(point) for point in corners])
    (root/'wrist-tangent-plane-report.json').write_text(json.dumps(report, indent=2)+'\n')
    return obj, report


def build_opposite_plane(doc, root, settings):
    """Right-hand counterpart of the green datum at the outer rounded rim."""
    import numpy as np
    source = doc.getObject(settings.get('source_feature', 'WristRestFitted_Face3946'))
    face_number = settings.get('source_face', 2)
    face = source.Shape.Faces[face_number-1]
    u = settings.get('terminal_u', 1.)
    reference = App.Vector(*settings['upper_reference_point'])
    start = face.Surface.parameter(reference)[1]
    finish = face.ParameterRange[3]
    parameters = np.linspace(start, finish, 201)
    points = np.array([tuple(face.Surface.value(u, float(v))) for v in parameters])
    fit = json.loads((root/'wrist-rest-fit-report.json').read_text())
    up = np.array(fit['front_round']['average_upper_plane_normal'])
    initial_normal = np.array(tuple(face.normalAt(u, finish)))
    axis = np.cross(up, initial_normal)
    axis /= np.linalg.norm(axis)
    # Constrain the fit to planes perpendicular to the average upper support.
    origin = points.mean(axis=0)
    xy = np.stack([(points-origin)@axis, (points-origin)@initial_normal], axis=1)
    _, _, directions = np.linalg.svd(xy, full_matrices=False)
    normal = axis*directions[-1, 0]+initial_normal*directions[-1, 1]
    normal /= np.linalg.norm(normal)
    if normal@initial_normal < 0:
        normal = -normal
    deviations = abs((points-origin)@normal)
    angles = [math.degrees(math.asin(min(1., App.Vector(*normal).cross(
        face.normalAt(u, float(v))).Length))) for v in parameters]
    assert max(deviations) < .005 and max(angles) < .1
    along = points[-1]-points[0]
    along -= normal*(normal@along)
    along /= np.linalg.norm(along)
    across = np.cross(normal, along)
    lo, hi = min((points-origin)@along)-20., max((points-origin)@along)+20.
    corners = [App.Vector(*(origin+along*a+across*b)) for a, b in
               [(lo, -15.), (hi, -15.), (hi, 15.), (lo, 15.)]]
    shape = Part.Face(Part.makePolygon(corners+[corners[0]]))
    shape.check(True)
    curve = face.Surface.uIso(u)
    curve.segment(start, finish)
    group = doc.WristRestDraft
    edge = doc.getObject('WristOppositeSideDatumEdge')
    if edge is None:
        edge = doc.addObject('Part::Feature', 'WristOppositeSideDatumEdge')
        group.addObject(edge)
    edge.Label = 'Кисть — опорное ребро правой плоскости'
    edge.Shape = curve.toShape()
    edge.Visibility = False
    obj = doc.getObject('WristOppositeSideTangentPlane')
    if obj is None:
        obj = doc.addObject('Part::Feature', 'WristOppositeSideTangentPlane')
        group.addObject(obj)
    for name, kind in [('SourceFace', 'App::PropertyLinkSubHidden'),
                       ('ContainingEdge', 'App::PropertyLinkSubHidden'),
                       ('MaxEdgeDeviation', 'App::PropertyLength'),
                       ('MaxTangentDeviation', 'App::PropertyAngle'),
                       ('AngleToAverageUpper', 'App::PropertyAngle')]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Construction')
        obj.setEditorMode(name, 1)
    obj.Label = 'Кисть — правая зелёная касательная плоскость'
    obj.Shape = shape
    obj.SourceFace = (source, ['Face'+str(face_number)])
    obj.ContainingEdge = (edge, ['Edge1'])
    obj.MaxEdgeDeviation = float(max(deviations))
    obj.MaxTangentDeviation = max(angles)
    obj.AngleToAverageUpper = 90.
    obj.Visibility = True
    if App.GuiUp:
        reference = doc.WristSideTangentPlane.ViewObject
        obj.ViewObject.ShapeAppearance = list(reference.ShapeAppearance)
        obj.ViewObject.LineColor = reference.LineColor
        obj.ViewObject.LineWidth = reference.LineWidth
        obj.ViewObject.Transparency = reference.Transparency
    report = dict(source_face=source.Name+'.Face'+str(face_number),
                  edge_parameter_start=start, edge_parameter_end=finish,
                  origin=origin.tolist(), normal=normal.tolist(),
                  max_edge_deviation_mm=float(max(deviations)),
                  max_tangent_deviation_deg=max(angles),
                  angle_to_average_upper_deg=90.,
                  method='rim fit constrained perpendicular to average wrist support',
                  corners=[list(p) for p in corners])
    (root/'wrist-opposite-tangent-plane-report.json').write_text(
        json.dumps(report, indent=2)+'\n')
    return obj, report
