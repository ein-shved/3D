"""Join the native side and upper round with a shared topological edge."""
import json
import FreeCAD as App
import Part


def build_join(doc,root,settings,cached=None):
    side=doc.getObject(settings['side_feature'])
    upper=doc.getObject(settings['upper_feature'])
    join_tolerance=settings.get('join_tolerance_mm',.001)
    curve_tolerance=settings.get('curve_tolerance_mm',.002)
    if cached is None:
        # Native surfaces miss each other by up to 0.0006 mm along this edge.
        # Fuzzy fuse merges that edge; a 0.002 mm BRep tolerance also covers
        # inherited curve/pcurve discrepancies elsewhere on the upper face.
        shape=side.Shape.copy().fuse(upper.Shape.copy(),join_tolerance)
        shape.limitTolerance(curve_tolerance)
    else:
        shape=cached
    assert shape.ShapeType=='Shell' and len(shape.Faces)==2
    assert shape.isValid()
    shape.check(True)
    shared=[edge for edge in shape.Edges
            if len(shape.ancestorsOfType(edge,Part.Face))==2]
    assert len(shared)==1 and 30.<shared[0].Length<31.
    assert len(shape.Edges)==len(side.Shape.Edges)+len(upper.Shape.Edges)-1
    obj=doc.getObject('WristSideUpperJoined')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristSideUpperJoined')
        obj.addProperty('App::PropertyLink','SideSource','Source')
        obj.addProperty('App::PropertyLink','UpperSource','Source')
        for prop in ['JoinTolerance','CurveTolerance','SharedEdgeLength']:
            obj.addProperty('App::PropertyLength',prop,'Seam')
            obj.setEditorMode(prop,1)
    obj.Label='Кисть — сомкнутые боковая грань и скругление над базой'
    obj.SideSource=side
    obj.UpperSource=upper
    obj.JoinTolerance=join_tolerance
    obj.CurveTolerance=curve_tolerance
    obj.SharedEdgeLength=shared[0].Length
    obj.Shape=shape
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    side.Visibility=False
    upper.Visibility=False
    obj.Visibility=True
    if App.GuiUp:
        obj.ViewObject.ShapeAppearance=[side.ViewObject.ShapeAppearance[0],
                                        upper.ViewObject.ShapeAppearance[0]]
        obj.ViewObject.Transparency=side.ViewObject.Transparency
        obj.ViewObject.LineColor=side.ViewObject.LineColor
        obj.ViewObject.LineWidth=1.5
        obj.ViewObject.Deviation=.025
    report=dict(method='two native surfaces, one shared BRep edge',
                original_side_feature=side.Name,original_upper_feature=upper.Name,
                join_tolerance_mm=join_tolerance,curve_tolerance_mm=curve_tolerance,
                face_count=len(shape.Faces),edge_count=len(shape.Edges),
                shared_edge_count=len(shared),shared_edge_length_mm=shared[0].Length,
                area_mm2=shape.Area,bop_check='passed',supports_preserved=True)
    (root/'wrist-cap-upper-join-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
