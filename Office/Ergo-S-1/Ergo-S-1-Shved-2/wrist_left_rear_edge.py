"""Left wrist boundary guide, parallel to the chord of the selected Base edge."""
from pathlib import Path
import json
import FreeCAD as App
import Part


def build_edge(doc, root, settings=None):
    settings = settings or {}
    index = settings.get('base_edge', 135)
    source = doc.BaseWristBottomClearance
    wall = doc.WristPanelRisingFaces
    target = doc.WristSideTangentPlane
    vi = min(range(len(wall.Shape.Vertexes)), key=lambda i:wall.Shape.Vertexes[i].Point.x)
    start = wall.Shape.Vertexes[vi].Point
    reference = source.Shape.Edges[index-1]
    a, b = [v.Point for v in reference.Vertexes]
    direction = b-a
    direction.normalize()
    plane = target.Shape.Faces[0]
    normal = plane.normalAt(0, 0)
    parameter = normal.dot(plane.Vertexes[0].Point-start)/normal.dot(direction)
    end = start+direction*parameter
    shape = Part.makeLine(start, end)
    shape.check(True)
    error = abs(normal.dot(end-plane.Vertexes[0].Point))
    assert error < 1e-8
    assert (end-start).cross(b-a).Length < 1e-8
    assert shape.distToShape(doc.Body.Shape)[0] > 0
    obj = doc.getObject('WristLeftRearEdge')
    if obj is None:
        obj = doc.addObject('Part::Feature', 'WristLeftRearEdge')
        doc.WristRestFittedSurfaces.addObject(obj)
    obj.Shape = shape
    obj.Label = 'Кисть — левое ребро до зелёной плоскости'
    for name, kind, value in [
        ('StartVertex', 'App::PropertyLinkSub', (wall, ['Vertex'+str(vi+1)])),
        ('ReferenceEdge', 'App::PropertyLinkSub', (source, ['Edge'+str(index)])),
        ('TargetPlane', 'App::PropertyLinkSub', (target, ['Face1'])),
        ('DirectionMethod', 'App::PropertyString', 'Chord of reference edge'),
        ('Length', 'App::PropertyLength', shape.Length)]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Wrist guide')
        setattr(obj, name, value)
        obj.setEditorMode(name, 1)
    obj.recompute()
    if App.GuiUp:
        obj.ViewObject.LineColor = doc.WristBottom3mm.ViewObject.LineColor
        obj.ViewObject.LineWidth = 2.
        obj.ViewObject.PointColor = obj.ViewObject.LineColor
    obj.Visibility = True
    report = dict(source_edge=index, direction_method='chord_of_reference_edge',
                  start=tuple(start), end=tuple(end), length_mm=shape.Length,
                  target_plane_error_mm=error, existing_faces_modified=False)
    (Path(root)/'wrist-left-rear-edge-report.json').write_text(
        json.dumps(report, indent=2)+'\n')
    return obj, report
