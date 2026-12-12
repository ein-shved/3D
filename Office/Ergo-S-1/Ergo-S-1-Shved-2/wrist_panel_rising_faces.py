"""Wrist-owned ascending faces, mitred from panel contours to the underside.

The lower contour is translated along the shelf normal with no lateral shift.
Faces rise along that same normal. The first face tapers to one vertex.
Upper boundaries are sections of the existing underside; sources are untouched.
"""
from pathlib import Path
import json
import numpy as np
import FreeCAD as App
import Part
from wrist_skin_cleanup import _curve_part

SOURCES = [('BaseWristBottomClearance', [56, 55, 14, 47, 54, 53]),
           ('ThumbRemainingSeamsChamfer', [7, 3])]


def compute_faces(D, gap=.3, sources=None, extend_to_opposite_plane=False):
    sources = sources or SOURCES
    floor = D.WristBottom3mm.Shape.Faces[0]
    N = D.Socket_T01.Placement.Rotation.multVec(App.Vector(0, 0, 1))
    spec=[];prev=None
    for name,ids in sources:
     obj=D.getObject(name)
     for idx in ids:
      e=obj.Shape.Edges[idx-1];a=e.Vertexes[0].Point;b=e.Vertexes[-1].Point
      if prev is not None and (a-prev).Length>(b-prev).Length:a,b=b,a
      if prev is None and a.x>b.x:a,b=b,a
      tangent=b-a;tangent.normalize();prev=b
      n=tangent.cross(N);n.normalize()
      spec.append(dict(name=name,edge=idx,a=a,b=b,t=tangent,n=n,h=n.dot(a)))
    h=N.dot(spec[0]['a'])+gap
    corners=[]
    for i in range(len(spec)+1):
     if i==0:n1,h1=spec[0]['t'],spec[0]['t'].dot(spec[0]['a']);n2,h2=spec[0]['n'],spec[0]['h']
     elif i==len(spec):
      n1,h1=spec[-1]['n'],spec[-1]['h']
      if extend_to_opposite_plane:
       target=D.WristOppositeSideTangentPlane.Shape.Faces[0]
       n2=target.normalAt(0,0);h2=n2.dot(target.Vertexes[0].Point)
      else:n2,h2=spec[-1]['t'],spec[-1]['t'].dot(spec[-1]['b'])
     else:n1,h1=spec[i-1]['n'],spec[i-1]['h'];n2,h2=spec[i]['n'],spec[i]['h']
     bottom=App.Vector(*np.linalg.solve(np.array([tuple(n1),tuple(n2),tuple(N)]),np.array([h1,h2,h])))
     # Only the last endpoint is extrapolated to the opposite green plane.
     boundary=floor.Surface.toShape() if extend_to_opposite_plane and i==len(spec) else floor
     direction=n1.cross(n2);direction.normalize()
     if direction.dot(N)<0:direction=-direction
     hits=[v.Point for v in Part.makeLine(bottom-direction*10,bottom+direction*100).section(boundary).Vertexes]
     assert hits,i
     top=min(hits,key=lambda p:(p-bottom).Length)
     corners.append((bottom,top))
    # The first end meets the underside in one vertex. The original
    # height differs from the requested clearance by only 0.00154 mm.
    assert abs((corners[0][1]-corners[0][0]).dot(N)) < .01
    corners[0]=(corners[0][1],corners[0][1])
    faces=[];reports=[]
    for i,s in enumerate(spec):
     a,A=corners[i];b,B=corners[i+1]
     n=s['n'];t=s['t'];origin=s['a']
     pp=[origin+t*x+N*y for x,y in [(-200,-200),(300,-200),(300,300),(-200,300)]];plane=Part.Face(Part.makePolygon(pp+[pp[0]]))
     boundary=floor.Surface.toShape() if extend_to_opposite_plane and i==len(spec)-1 else floor
     sec=plane.section(boundary);top=_curve_part(sec,A,B)
     c=top.Curve.copy();c.segment(top.FirstParameter,top.LastParameter)
     if (c.value(c.FirstParameter)-A).Length>(c.value(c.LastParameter)-A).Length:c.reverse()
     c.setPole(1,A);c.setPole(c.NbPoles,B);top=c.toShape()
     edges=[Part.makeLine(a,b)]
     if (B-b).Length>1e-7:edges.append(Part.makeLine(b,B))
     edges.append(top)
     if (A-a).Length>1e-7:edges.append(Part.makeLine(A,a))
     for e in edges:e.fixTolerance(.00001)
     wire=Part.Wire(Part.__sortEdges__(edges));assert wire.isClosed()
     face=Part.Face(plane.Surface,wire);face.fix(.00001,.000001,.0001)
     if face.normalAt(0,0).dot(n)>0:face.reverse()
     face.check(True)
     bgap=face.distToShape(D.Body.Shape)[0];tgap=face.distToShape(D.ThumbBody.Shape)[0]
     assert min(bgap,tgap)>=gap-1e-6
     top_error=max(Part.Vertex(p).distToShape(boundary)[0] for p in top.discretize(Number=31))
     assert top_error<1e-4
     assert abs(face.normalAt(0,0).dot(N))<1e-8
     faces.append(face)
     reports.append(dict(source=s['name'],edge=s['edge'],area=face.Area,
                         edge_count=len(face.Edges),base_gap=bgap,thumb_gap=tgap,
                         top_fit_error_mm=top_error))
    shell=Part.makeShell(faces);shell.sewShape();shell.check(True);assert len(shell.Faces)==8 and len(shell.Shells)==1

    report = dict(clearance_mm=gap, clearance_direction=tuple(N),
                  clearance_mode='along_panel_normal', lateral_shift_mm=0.,
                  first_face_triangular=len(shell.Faces[0].Edges)==3, face_count=len(shell.Faces),
                  connected_shells=len(shell.Shells),
                  minimum_base_gap_mm=min(f['base_gap'] for f in reports),
                  minimum_thumb_gap_mm=min(f['thumb_gap'] for f in reports),
                  maximum_top_fit_error_mm=max(f['top_fit_error_mm'] for f in reports),
                  panels_modified=False, underside_modified=False,
                  bop_check_passed=True, faces=reports)
    if extend_to_opposite_plane:
        terminal=Part.makeLine(*corners[-1])
        target=D.WristOppositeSideTangentPlane.Shape.Faces[0]
        normal=target.normalAt(0,0)
        origin=target.Vertexes[0].Point
        residual=max(abs(normal.dot(v.Point-origin)) for v in terminal.Vertexes)
        assert residual<1e-7
        report.update(terminal_plane='WristOppositeSideTangentPlane',
                      terminal_plane_error_mm=residual,
                      terminal_edge_length_mm=terminal.Length,
                      bottom_extension_mm=(corners[-1][0]-(spec[-1]['b']+N*gap)).Length,
                      top_extrapolation_past_trim_mm=Part.Vertex(corners[-1][1]).distToShape(floor)[0])
    return shell, report


def apply_faces(doc, shape, report):
    obj = doc.getObject('WristPanelRisingFaces')
    if obj is None:
        obj = doc.addObject('Part::Feature', 'WristPanelRisingFaces')
        doc.WristRestFittedSurfaces.addObject(obj)
    style = doc.WristBottom3mm.ViewObject if App.GuiUp else None
    appearance = list(style.ShapeAppearance) if style else None
    obj.Shape = shape
    obj.Label = 'Кисть — восходящие грани от панелей, зазор 0,3 мм'
    for name, kind, value in [
        ('PanelContours', 'App::PropertyLinkSubList',
         [(doc.getObject(n), ['Edge'+str(i) for i in ids]) for n, ids in SOURCES]),
        ('Underside', 'App::PropertyLinkSub', (doc.WristBottom3mm, ['Face1'])),
        ('Clearance', 'App::PropertyLength', report['clearance_mm']),
        ('ActualBaseGap', 'App::PropertyLength', report['minimum_base_gap_mm']),
        ('ActualThumbGap', 'App::PropertyLength', report['minimum_thumb_gap_mm'])]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind, name, 'Wrist faces')
        setattr(obj, name, value)
        obj.setEditorMode(name, 1)
    if report.get('terminal_plane'):
        if 'TerminalPlane' not in obj.PropertiesList:
            obj.addProperty('App::PropertyLinkSub', 'TerminalPlane', 'Wrist faces')
        obj.TerminalPlane=(doc.getObject(report['terminal_plane']), ['Face1'])
        obj.setEditorMode('TerminalPlane', 1)
    obj.recompute()
    if appearance:
        obj.ViewObject.ShapeAppearance = appearance
        obj.ViewObject.LineColor = style.LineColor
        obj.ViewObject.LineWidth = style.LineWidth
        obj.ViewObject.Deviation = .03
    obj.Visibility = True
    return obj


def build_faces(doc, root, settings=None):
    root = Path(root)
    settings = settings or {}
    shape, report = compute_faces(doc, settings.get('clearance_mm', .3),
                                  extend_to_opposite_plane=settings.get('extend_to_opposite_plane', False))
    shape.exportBrep(str(root/'Reference'/'Wrist-Panel-Rising-Faces.brep'))
    (root/'wrist-panel-rising-faces-report.json').write_text(
        json.dumps(report, indent=2)+'\n')
    obj = apply_faces(doc, shape, report)
    if settings.get('left_extension_edge', {}).get('enabled', False):
        from wrist_left_rear_edge import build_edge
        build_edge(doc, root, settings['left_extension_edge'])
    if settings.get('trim_bottom_to_contour', False):
        from wrist_bottom_contour_trim import build_trim
        build_trim(doc, root)
    if settings.get('fit_bottom_to_left_edge', False):
        from wrist_bottom_left_edge_fit import build_fit
        build_fit(doc, root)
    if settings.get('align_side_to_bottom', False):
        from wrist_side_bottom_alignment import build_alignment
        build_alignment(doc, root)
    if settings.get('mating_skin', {}).get('enabled', False):
        from wrist_panel_mating_skin import apply_cached
        apply_cached(doc, root)
    return obj, report
