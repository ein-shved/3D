"""Local smooth underside correction to retain the approved straight left edge.

Only poles in a compact parameter region may move, along the panel normal.
The straight guide and the approved other boundaries constrain the fit.
"""
from pathlib import Path
import json
import FreeCAD as App
import Part
import numpy as np
from scipy.interpolate import BSpline


def compute_fit(D):
    old=D.WristBottomPanelContourTrim.Shape.Faces[0];surface=old.Surface.copy();original=surface.copy()
    N=D.Socket_T01.Placement.Rotation.multVec(App.Vector(0,0,1));line=D.WristLeftRearEdge.Shape.Edges[0]
    for t in np.arange(1.791,1.811,.001):surface.insertUKnot(float(t),1,1e-12)
    for t in np.arange(1.740,1.774,.0015):surface.insertVKnot(float(t),1,1e-12)
    nu,nv=surface.NbUPoles,surface.NbVPoles
    ku=np.repeat(surface.getUKnots(),surface.getUMultiplicities());kv=np.repeat(surface.getVKnots(),surface.getVMultiplicities());weights=np.array(surface.getWeights())
    active=np.array([i*nv+j for i in range(nu) for j in range(nv)
                     if ku[i]>=1.788 and ku[i+4]<=1.814 and kv[j]>=1.735])
    def project(p):
     u,v=original.parameter(p)
     for _ in range(12):
      x=original.value(u,v)
      tu=(original.value(u+1e-7,v)-original.value(u-1e-7,v))/2e-7
      tv=(original.value(u,v+1e-7)-original.value(u,v-1e-7))/2e-7
      du,dv,h=np.linalg.solve(np.array([tuple(tu),tuple(tv),tuple(N)]).T,np.array(tuple(p-x)))
      u+=float(du);v+=float(dv)
      if abs(du)+abs(dv)<1e-13:break
     return (u,v),N.dot(p-original.value(u,v))
    def basis(uv):
     uv=np.array(uv)
     U=BSpline.design_matrix(uv[:,0],ku,3).toarray();V=BSpline.design_matrix(uv[:,1],kv,3).toarray()
     B=np.einsum('pi,pj,ij->pij',U,V,weights).reshape(len(uv),-1);B/=B.sum(axis=1)[:,None]
     return B[:,active]
    linepts=line.discretize(Number=101);lineuv,hh=zip(*[project(p) for p in linepts]);A=basis(lineuv);hh=np.array(hh)
    fixed=[]
    for i,e in enumerate(old.Edges,1):
     if i==10:continue
     for p in e.discretize(Number=max(11,int(e.Length*10))):
      if i==11 and p.y>46:continue
      fixed.append(p)
    uv=[project(p)[0] for p in fixed];F=basis(uv)
    rows=np.max(abs(F),axis=1)>1e-15;F=F[rows]
    # Smooth control displacements and zero them outside the local patch.
    lookup={int(x):j for j,x in enumerate(active)};P=[]
    for idx in active:
     i,j=divmod(int(idx),nv)
     for di,dj in [(1,0),(0,1)]:
      if i+2*di>=nu or j+2*dj>=nv:continue
      row=np.zeros(len(active))
      for k,coef in [(0,1),(1,-2),(2,1)]:
       pos=(i+k*di)*nv+j+k*dj
       if pos in lookup:row[lookup[pos]]=coef
      if np.any(row):P.append(row)
    P=np.array(P)
    # Encourage a compact, monotone decay away from the straight boundary.
    grid=np.array([(u,v) for u in np.linspace(1.788,1.814,45)
                   for v in np.linspace(1.735,kv[-1],45)])
    G=basis(grid)
    p0=line.Vertexes[0].Point;delta=line.Vertexes[-1].Point-p0
    transverse=delta-N*delta.dot(N);length2=transverse.dot(transverse)
    targets=[]
    for u,v in grid:
     p=original.value(float(u),float(v));rel=p-p0;rel-=N*rel.dot(N)
     fraction=max(0.,min(1.,rel.dot(transverse)/length2))
     distance=(rel-transverse*fraction).Length
     height=np.interp(fraction,np.linspace(0,1,len(hh)),hh)
     targets.append(height*np.exp(-(distance/4.)**2))
    mat=np.vstack([A*100000,F*100000,G*5,P*.1,np.eye(len(active))*.001])
    rhs=np.concatenate([hh*100000,np.zeros(len(F)),np.array(targets)*5,np.zeros(len(P)+len(active))])
    coeff=np.linalg.lstsq(mat,rhs,rcond=1e-12)[0]
    for idx,c in zip(active,coeff):
     i,j=divmod(int(idx),nv);surface.setPole(i+1,j+1,surface.getPole(i+1,j+1)+N*float(c))
    fit=surface.toShape();fit.check(True)
    errs=[Part.Vertex(p).distToShape(fit)[0] for p in line.discretize(Number=201)]
    # Map the approved trimming curves in UV onto the locally corrected surface.
    edges=[]
    for i,e in enumerate(old.Edges,1):
     c,s,placement,a,b=e.curveOnSurface(0)
     try:new=c.toShape(surface,a,b)
     except TypeError:
      cc=c.copy();cc.segment(a,b);new=cc.toShape(surface)
     edges.append(new)
    # Existing mapped curves retain their UV definitions on the new support.
    uvcurve=Part.Geom2d.BSplineCurve2d()
    uvcurve.interpolate(Points=[App.Base.Vector2d(*uv) for uv in lineuv],Tolerance=1e-12)
    edges[9]=uvcurve.toShape(surface)
    curve,_,_,a,b=old.Edges[10].curveOnSurface(0)
    curve=curve.copy();curve.segment(a,b)
    q=App.Base.Vector2d(*lineuv[-1])
    # The neighbouring outer side now ends at the original guide endpoint.
    first=curve.value(curve.FirstParameter);last=curve.value(curve.LastParameter)
    if (first.x-q.x)**2+(first.y-q.y)**2 < (last.x-q.x)**2+(last.y-q.y)**2:curve.setPole(1,q)
    else:curve.setPole(curve.NbPoles,q)
    edges[10]=curve.toShape(surface)
    for e in edges:e.fixTolerance(.00001)
    wire=Part.Wire(edges)
    assert wire.isClosed() and len(wire.Edges)==11
    face=Part.Face(surface,wire);face.check(True)
    assert len(face.Wires)==1
    maxline=max(Part.Vertex(p).distToShape(face.OuterWire)[0] for p in line.discretize(Number=201))
    sample=[]
    for u in np.linspace(*old.ParameterRange[:2],101):
     for v in np.linspace(*old.ParameterRange[2:],101):
      p=original.value(u,v)
      if old.isInside(p,1e-6,True):sample.append((surface.value(u,v)-p).dot(N))
    fixed_errors=[]
    for i in range(9):
     err=max(Part.Vertex(p).distToShape(face)[0] for p in old.Edges[i].discretize(Number=21))
     fixed_errors.append(err)

    assert maxline<1e-5 and max(fixed_errors)<1e-5
    assert max(abs(min(sample)),abs(max(sample)))<.15
    report=dict(method='local rational B-spline pole correction along panel normal',
                guide_unchanged=True, panels_modified=False,
                rising_faces_modified=False, final_face_count=1,
                boundary_edge_count=len(face.Edges), wire_count=len(face.Wires),
                maximum_guide_gap_mm=maxline,
                maximum_other_boundary_gap_mm=max(fixed_errors),
                displacement_min_mm=min(sample),
                displacement_max_mm=max(max(sample),max(hh)),
                control_poles=surface.NbUPoles*surface.NbVPoles,
                active_control_poles=len(active), bop_check_passed=True)
    return face, report


def apply_fit(doc,shape,report):
    source=doc.WristBottomPanelContourTrim
    obj=doc.getObject('WristBottomLeftEdgeFit')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristBottomLeftEdgeFit')
        doc.WristRestFittedSurfaces.addObject(obj)
    style=source.ViewObject if App.GuiUp else None
    appearance=list(style.ShapeAppearance) if style else None
    obj.Shape=shape
    obj.Label='Кисть — низ локально согласован с прямым левым ребром'
    for name,kind,value in [
        ('SourceBottom','App::PropertyLink',source),
        ('StraightGuide','App::PropertyLinkSub',(doc.WristLeftRearEdge,['Edge1'])),
        ('GuideGap','App::PropertyLength',report['maximum_guide_gap_mm'])]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind,name,'Left edge fit')
        setattr(obj,name,value)
        obj.setEditorMode(name,1)
    obj.recompute()
    if appearance:
        obj.ViewObject.ShapeAppearance=appearance
        obj.ViewObject.LineColor=style.LineColor
        obj.ViewObject.LineWidth=style.LineWidth
        obj.ViewObject.Deviation=style.Deviation
    source.Visibility=False
    obj.Visibility=True
    return obj


def build_fit(doc,root):
    root=Path(root)
    shape,report=compute_fit(doc)
    shape.exportBrep(str(root/'Reference'/'Wrist-Bottom-Left-Edge-Fit.brep'))
    (root/'wrist-bottom-left-edge-fit-report.json').write_text(
        json.dumps(report,indent=2)+'\n')
    return apply_fit(doc,shape,report),report
