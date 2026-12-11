"""Wrist-owned ascending faces, mitred from panel contours to the underside.

Each plane follows the adjacent panel side face with a normal clearance.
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


def compute_faces(D, gap=.3, sources=None):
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
      adjacent=[(i,f) for i,f in enumerate(obj.Shape.Faces,1) if any(x.isSame(e) for x in f.Edges)]
      side=[(i,f) for i,f in adjacent if abs(f.normalAt(*f.Surface.parameter(e.CenterOfMass)).dot(N))<1-1e-6]
      assert len(side)==1
      fi,face=side[0];assert isinstance(face.Surface,Part.Plane)
      n=face.normalAt(0,0);h=n.dot(a)+gap
      spec.append(dict(name=name,edge=idx,face=fi,a=a,b=b,t=tangent,n=n,h=h))
    h=N.dot(spec[0]['a']);assert max(abs(N.dot(s['a'])-h) for s in spec)<1e-6
    corners=[];constraints=[]
    for i in range(len(spec)+1):
     if i==0:n1,h1=spec[0]['t'],spec[0]['t'].dot(spec[0]['a']);n2,h2=spec[0]['n'],spec[0]['h']
     elif i==len(spec):n1,h1=spec[-1]['n'],spec[-1]['h'];n2,h2=spec[-1]['t'],spec[-1]['t'].dot(spec[-1]['b'])
     else:n1,h1=spec[i-1]['n'],spec[i-1]['h'];n2,h2=spec[i]['n'],spec[i]['h']
     bottom=App.Vector(*np.linalg.solve(np.array([tuple(n1),tuple(n2),tuple(N)]),np.array([h1,h2,h])))
     direction=n1.cross(n2);direction.normalize()
     if direction.dot(N)<0:direction=-direction
     line=Part.makeLine(bottom-direction*.1,bottom+direction*100)
     hits=[v.Point for v in line.section(floor).Vertexes if direction.dot(v.Point-bottom)>-1e-5]
     assert hits, i
     top=min(hits,key=lambda p:(p-bottom).Length)
     corners.append((bottom,top))
    faces=[];reports=[]
    for i,s in enumerate(spec):
     a,A=corners[i];b,B=corners[i+1]
     t=b-a;t.normalize();v=s['n'].cross(t);v.normalize()
     pp=[a+t*x+v*y for x,y in [(-200,-200),(300,-200),(300,300),(-200,300)]];plane=Part.Face(Part.makePolygon(pp+[pp[0]]))
     sec=plane.section(floor)
     top=_curve_part(sec,A,B)
     c=top.Curve.copy();c.segment(top.FirstParameter,top.LastParameter)
     if (c.value(c.FirstParameter)-A).Length>(c.value(c.LastParameter)-A).Length:c.reverse()
     c.setPole(1,A);c.setPole(c.NbPoles,B);top=c.toShape()
     # The smooth section stays in the supporting plane.
     edges=[Part.makeLine(a,b),Part.makeLine(b,B),top,Part.makeLine(A,a)]
     for e in edges:e.fixTolerance(.00001)
     wire=Part.Wire(Part.__sortEdges__(edges));assert wire.isClosed()
     face=Part.Face(plane.Surface,wire);face.fix(.00001,.000001,.0001)
     if face.normalAt(0,0).dot(s['n'])>0:face.reverse()
     face.check(True)
     bgap=face.distToShape(D.Body.Shape)[0];tgap=face.distToShape(D.ThumbBody.Shape)[0]
     assert min(bgap,tgap)>=gap-1e-6
     top_error=max(Part.Vertex(p).distToShape(floor)[0] for p in top.discretize(Number=31))
     assert top_error<1e-4
     faces.append(face);reports.append(dict(source=s['name'],edge=s['edge'],side_face=s['face'],area=face.Area,base_gap=bgap,thumb_gap=tgap,top_fit_error_mm=top_error))
    shell=Part.makeShell(faces);shell.sewShape();shell.check(True);assert len(shell.Faces)==len(sources[0][1])+len(sources[1][1]) and len(shell.Shells)==1

    report = dict(clearance_mm=gap, face_count=len(shell.Faces),
                  connected_shells=len(shell.Shells),
                  minimum_base_gap_mm=min(f['base_gap'] for f in reports),
                  minimum_thumb_gap_mm=min(f['thumb_gap'] for f in reports),
                  maximum_top_fit_error_mm=max(f['top_fit_error_mm'] for f in reports),
                  panels_modified=False, underside_modified=False,
                  bop_check_passed=True, faces=reports)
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
    shape, report = compute_faces(doc, settings.get('clearance_mm', .3))
    shape.exportBrep(str(root/'Reference'/'Wrist-Panel-Rising-Faces.brep'))
    (root/'wrist-panel-rising-faces-report.json').write_text(
        json.dumps(report, indent=2)+'\n')
    return apply_faces(doc, shape, report), report
