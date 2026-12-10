"""Closing construction edge between the selected wrist vertices."""
import FreeCAD as App
import Part


def build_edge(doc,settings):
    a,b=settings['start'],settings['end']
    start_obj,end_obj=doc.getObject(a['feature']),doc.getObject(b['feature'])
    start=start_obj.Shape.getElement(a['vertex']).Point
    end=end_obj.Shape.getElement(b['vertex']).Point
    obj=doc.getObject('WristSideClosingEdge')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristSideClosingEdge')
        obj.addProperty('App::PropertyLinkSubHidden','StartVertex','Source')
        obj.addProperty('App::PropertyLinkSubHidden','EndVertex','Source')
        obj.addProperty('App::PropertyLength','Length','Measurements')
        obj.setEditorMode('Length',1)
    obj.Label='Кисть — замыкающее ребро бокового контура'
    if settings.get('tangent_curve'):
        plane=doc.WristSideTangentPlane.Shape.Faces[0]
        normal=plane.normalAt(0,0)
        support=doc.getObject(settings['start_support']['feature']).Shape.getElement(settings['start_support']['face'])
        support_normal=support.normalAt(*support.Surface.parameter(start))
        initial=support_normal.cross(normal)
        initial.normalize()
        edge=doc.getObject(settings['end_tangent']['feature']).Shape.getElement(settings['end_tangent']['edge'])
        t=min([edge.FirstParameter,edge.LastParameter],key=lambda t:(edge.valueAt(t)-end).Length)
        final=edge.tangentAt(t)
        final-=normal*final.dot(normal)
        final.normalize()
        delta=end-start
        if initial.dot(delta)<0: initial=-initial
        if final.dot(delta)<0: final=-final
        dot=initial.dot(final)
        rhs0,rhs1=3*delta.dot(initial),3*delta.dot(final)
        speed0=(2*rhs0-dot*rhs1)/(4-dot*dot)
        speed1=(2*rhs1-dot*rhs0)/(4-dot*dot)
        assert speed0>0 and speed1>0
        curve=Part.BSplineCurve()
        curve.buildFromPolesMultsKnots([start,start+initial*(speed0/3),
                                       end-final*(speed1/3),end],[4,4],[0.,1.],False,3)
        obj.Shape=curve.toShape()
    else:
        obj.Shape=Part.makeLine(start,end)
    obj.StartVertex=(start_obj,[a['vertex']])
    obj.EndVertex=(end_obj,[b['vertex']])
    obj.Length=obj.Shape.Length
    group=doc.getObject('WristRestDraft')
    if group is None:
        group=doc.addObject('App::DocumentObjectGroup','WristRestDraft')
        group.Label='Кисть — прикидочные рёбра'
    group.addObject(obj)
    obj.recompute()
    group.Visibility=True
    obj.Visibility=True
    if App.GuiUp:
        obj.ViewObject.LineColor=(.95,.45,.15)
        obj.ViewObject.LineWidth=3.
        obj.ViewObject.PointSize=5.
    return obj
