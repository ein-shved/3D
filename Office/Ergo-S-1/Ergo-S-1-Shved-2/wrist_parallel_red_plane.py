"""Red construction plane parallel to the green plane through an edge point."""
import json
import math
import FreeCAD as App


def build_plane(doc,root,settings):
    reference=doc.getObject(settings['reference_plane'])
    source=doc.getObject(settings['source_feature'])
    edge=source.Shape.getElement(settings['source_edge'])
    fraction=settings.get('point_fraction',.5)
    parameter=edge.getParameterByLength(edge.Length*fraction)
    point=edge.valueAt(parameter)
    face=reference.Shape.Faces[0]
    normal=face.normalAt(0,0)
    normal.normalize()
    offset=normal.dot(point-face.Vertexes[0].Point)
    shape=reference.Shape.copy()
    shape.translate(normal*offset)
    deviation=abs(normal.dot(point-shape.Vertexes[0].Point))
    other_normal=shape.Faces[0].normalAt(0,0)
    other_normal.normalize()
    parallel_error=math.degrees(math.asin(min(1.,normal.cross(other_normal).Length)))
    assert deviation<1e-7 and parallel_error<1e-7 and shape.isValid()
    assert shape.Faces[0].isInside(point,1e-6,True)
    obj=doc.getObject('WristParallelRedPlane')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristParallelRedPlane')
        obj.addProperty('App::PropertyLink','ReferencePlane','Construction')
        obj.addProperty('App::PropertyLinkSubHidden','SourceEdge','Construction')
        obj.addProperty('App::PropertyVector','ThroughPoint','Construction')
        obj.addProperty('App::PropertyFloat','PointFraction','Construction')
        obj.addProperty('App::PropertyLength','Separation','Measurements')
        obj.addProperty('App::PropertyLength','PointDeviation','Measurements')
        obj.addProperty('App::PropertyAngle','ParallelDeviation','Measurements')
        for name in ['ThroughPoint','PointFraction','Separation','PointDeviation','ParallelDeviation']:
            obj.setEditorMode(name,1)
    obj.Label='Кисть — красная параллельная плоскость через середину дуги'
    obj.Shape=shape
    obj.ReferencePlane=reference
    obj.SourceEdge=(source,[settings['source_edge']])
    obj.ThroughPoint=point
    obj.PointFraction=fraction
    obj.Separation=abs(offset)
    obj.PointDeviation=deviation
    obj.ParallelDeviation=parallel_error
    doc.WristRestDraft.addObject(obj)
    obj.recompute()
    obj.Visibility=True
    if App.GuiUp:
        obj.ViewObject.ShapeColor=(.95,.22,.20)
        obj.ViewObject.LineColor=(.75,.06,.05)
        obj.ViewObject.Transparency=70
        obj.ViewObject.LineWidth=2.
    report=dict(reference_plane=reference.Name,source_edge=source.Name+'.'+settings['source_edge'],
                point_fraction=fraction,through_point=list(point),normal=list(normal),
                signed_offset_mm=offset,parallel_error_deg=parallel_error,
                point_deviation_mm=deviation)
    (root/'wrist-parallel-red-plane-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
