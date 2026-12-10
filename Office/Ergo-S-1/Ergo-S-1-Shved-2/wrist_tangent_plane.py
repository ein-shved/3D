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
