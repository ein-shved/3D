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
    obj.Shape=Part.makeLine(start,end)
    obj.StartVertex=(start_obj,[a['vertex']])
    obj.EndVertex=(end_obj,[b['vertex']])
    obj.Length=(end-start).Length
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
