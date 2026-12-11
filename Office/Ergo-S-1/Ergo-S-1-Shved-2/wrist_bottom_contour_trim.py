"""Trim only the wrist underside at the approved rear panel contour.

Bounded curtains through the rising walls and the left guide split the
existing support surface. Retain the piece touching the long wrist rim.
"""
from pathlib import Path
import json
import FreeCAD as App
import Part
import BOPTools.SplitAPI as Split


def compute_trim(D):
    floor = D.WristBottom3mm.Shape.Faces[0]
    walls = D.WristPanelRisingFaces.Shape
    left = D.WristLeftRearEdge.Shape.Edges[0]
    N = D.Socket_T01.Placement.Rotation.multVec(App.Vector(0, 0, 1))
    tools=[]
    for i,f in enumerate(walls.Faces):
     n=f.normalAt(0,0);t=n.cross(N);t.normalize();o=f.Vertexes[0].Point
     xx=[t.dot(v.Point-o) for v in f.Vertexes];lo,hi=min(xx),max(xx)
     # The exterior right end extends just past the floor perimeter.
     if i==len(walls.Faces)-1:
      if t.x>0:hi+=.5
      else:lo-=.5
     pts=[o+t*x+N*y for x,y in [(lo,-60),(hi,-60),(hi,60),(lo,60)]]
     tools.append(Part.Face(Part.makePolygon(pts+[pts[0]])))
    a,b=[v.Point for v in left.Vertexes];t=b-a;t.normalize();b=b+t
    curtain=Part.makeLine(a,b).extrude(N*120);curtain.translate(-N*60);tools.append(curtain)
    result=Split.slice(floor,tools,'Split',tolerance=.00001)
    assert len(result.Faces)==2
    rim=max(floor.Edges,key=lambda e:e.Length)
    marker=rim.valueAt((rim.FirstParameter+rim.LastParameter)*.5)
    for f in result.Faces:f.check(True)
    keep=min(result.Faces,key=lambda f:Part.Vertex(marker).distToShape(f)[0]);keep.check(True)
    assert len(keep.Wires)==1 and len(keep.Edges)==11

    # The trim changes only the boundary, never the underlying surface.
    a, b = floor.Surface, keep.Surface
    assert a.getPoles() == b.getPoles()
    # Retain exactly the original external curves, only shortening ranges.
    retained=[]
    for i,edge in enumerate(keep.Edges,1):
        for j,source in enumerate(floor.Edges,1):
            error=max(Part.Vertex(p).distToShape(source)[0]
                      for p in edge.discretize(Number=31))
            if error<1e-8:
                assert edge.Curve.getPoles()==source.Curve.getPoles()
                vertex_error=max((v.Point-source.Curve.value(source.Curve.parameter(v.Point))).Length
                                 for v in edge.Vertexes)
                assert vertex_error<1e-8
                retained.append(dict(result_edge=i, source_edge=j,
                                     maximum_deviation_mm=error,
                                     source_curve_vertex_error_mm=vertex_error))
    assert len(retained)==2
    boundary_errors=[]
    for e in walls.Edges:
        if all(Part.Vertex(p).distToShape(floor)[0]<1e-4
               for p in e.discretize(Number=7)):
            boundary_errors.append(max(Part.Vertex(p).distToShape(keep.OuterWire)[0]
                                       for p in e.discretize(Number=31)))
    assert len(boundary_errors)==8 and max(boundary_errors)<1e-5
    report=dict(original_area_mm2=floor.Area, retained_area_mm2=keep.Area,
                original_face_count=1, final_face_count=1,
                boundary_edge_count=len(keep.Edges), wire_count=len(keep.Wires),
                maximum_wall_boundary_error_mm=max(boundary_errors),
                left_guide_projection_direction=tuple(N),
                support_surface_unchanged=True, original_perimeter_preserved=retained,
                panels_modified=False,
                rising_faces_modified=False, bop_check_passed=True)
    return keep, report


def apply_trim(doc, shape, report):
    source=doc.WristBottom3mm
    obj=doc.getObject('WristBottomPanelContourTrim')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristBottomPanelContourTrim')
        doc.WristRestFittedSurfaces.addObject(obj)
    style=source.ViewObject if App.GuiUp else None
    appearance=list(style.ShapeAppearance) if style else None
    obj.Shape=shape
    obj.Label='Кисть — низ подрезан по заднему контуру панелей'
    for name,kind,value in [
        ('SourceBottom','App::PropertyLink',source),
        ('RisingFaces','App::PropertyLink',doc.WristPanelRisingFaces),
        ('LeftGuide','App::PropertyLink',doc.WristLeftRearEdge),
        ('ProjectionDirection','App::PropertyVector',
         App.Vector(*report['left_guide_projection_direction']))]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind,name,'Contour trim')
        setattr(obj,name,value)
        obj.setEditorMode(name,1)
    obj.recompute()
    if appearance:
        obj.ViewObject.ShapeAppearance=appearance
        obj.ViewObject.LineColor=style.LineColor
        obj.ViewObject.LineWidth=style.LineWidth
        obj.ViewObject.Deviation=style.Deviation
    legacy=doc.getObject('WristBottomLeftEdgeFit')
    if legacy:legacy.Visibility=False
    source.Visibility=False
    doc.WristLeftRearEdge.Visibility=False
    obj.Visibility=True
    return obj


def build_trim(doc,root):
    root=Path(root)
    shape,report=compute_trim(doc)
    shape.exportBrep(str(root/'Reference'/'Wrist-Bottom-Panel-Contour-Trim.brep'))
    (root/'wrist-bottom-panel-contour-trim-report.json').write_text(
        json.dumps(report,indent=2)+'\n')
    return apply_trim(doc,shape,report),report
