"""Remove the transverse wrist fillet by continuing its native neighbours.

The two front spline patches are joined above the former cutout opening.
Existing cutout walls are retrimmed to the front, not extended to the main
support. A closed cylinder section is traversed on its original short side.
"""
import FreeCAD as App
import Part
import json
import math
import numpy as np
from wrist_surface_extrapolation import extend_uv


def compute_junction(D,r,settings):
    fit=json.loads((r/'wrist-rest-fit-report.json').read_text())
    snapshot=Part.read(str(r/fit['snapshot']))
    entries={entry['source_face']:entry for entry in fit['surfaces']}
    def baseline(name):
        return snapshot.Faces[entries[name]['snapshot_first_face']]
    M=baseline('Face2198')
    F={2208:D.WristSideUpperRedTrim.Shape.Faces[0]}
    F.update({key:baseline('Face'+str(key)) for key in [3931,3924,3939,3928]})
    support={}
    a,b,c,d=M.ParameterRange
    s=M.Surface.copy();s.segment(a-.005,b+.005,c-.005,d+.005)
    support['M']=s.toShape()
    for key,f in F.items():
        s=f.Surface;typ=type(s).__name__;a,b,c,d=f.ParameterRange
        if typ=='BSplineSurface':
            x0,x1,y0,y1=s.bounds()
            s=extend_uv(s,umin=x0-.04,umax=x1+.04,vmin=y0-.15,vmax=y1+.15)
            support[key]=s.toShape()
        else:
            support[key]=s.toShape(a-.4 if typ=='Cylinder' else a-20,
                                  b+.4 if typ=='Cylinder' else b+20,c-20,d+20)
    # The front loft has two native patches. Restore their upper bridge over the
    # old rounded band; the cutout walls terminate on the front, not on the main.
    def plane_at_x(x):
     p=[App.Vector(x,y,z) for y,z in [(-100,-100),(200,-100),(200,200),(-100,200)]]
     return Part.Face(Part.makePolygon(p+[p[0]]))
    def points_intersection(a,b,near=None):
     pts=[v.Point for v in a.section(b).Vertexes]
     assert pts,('no crossing',a.BoundBox,b.BoundBox)
     return min(pts,key=lambda p:(p-near).Length) if near else pts[0]
    def sec(a,b):return support[a].section(support[b])
    def curve_part(shape,p,q,label):
     candidates=[]
     for edge in shape.Edges:
      try:
       ca,cb=edge.Curve.parameter(p),edge.Curve.parameter(q)
       err=(edge.Curve.value(ca)-p).Length+(edge.Curve.value(cb)-q).Length
       low,high=sorted([ca,cb])
       if low<edge.FirstParameter-1e-6 or high>edge.LastParameter+1e-6:err+=100
       candidates.append((err,edge,ca,cb))
      except Exception:pass
     assert candidates,label
     err,e,a,b=min(candidates,key=lambda item:item[0]);assert err<.006,(label,err,p,q)
     cc=e.Curve.copy()
     if type(cc).__name__=='BSplineCurve':
      cc.segment(min(a,b),max(a,b))
      if cc.Degree==1:
       fitted=Part.BSplineCurve();fitted.approximate(Points=cc.getPoles(),DegMin=3,DegMax=8,Tolerance=.00001,Continuity='C2');cc=fitted
      for kk in reversed(range(2,len(cc.getKnots()))):
       if cc.getMultiplicities()[kk-1]>=cc.Degree:
        assert any(cc.removeKnot(kk,cc.Degree-1,tol) for tol in [1e-8,1e-7,1e-6,.00001,.0001]),('C0 section',label,kk)
      edge=cc.toShape()
     else:edge=cc.toShape(min(a,b),max(a,b))
     if a>b:edge.reverse()
     edge.fixTolerance(.001)
     return edge
    # Reconstruct the native planar left side of the main surface.
    left=M.Edges[3];pts=np.array([tuple(p) for p in left.discretize(Number=301)]);_,_,vv=np.linalg.svd(pts-pts.mean(axis=0),full_matrices=False);ln=App.Vector(*vv[-1]);origin=App.Vector(*pts.mean(axis=0));lu=App.Vector(0,1,0);lu-=ln*lu.dot(ln);lu.normalize();lv=ln.cross(lu);corners=[origin+lu*x+lv*y for x,y in [(-200,-200),(200,-200),(200,200),(-200,200)]];support['Left']=Part.Face(Part.makePolygon(corners+[corners[0]]));support['Div']=plane_at_x(settings.get('front_patch_divider_x_mm',43.))
    support['Red']=D.WristParallelRedPlane.Shape.Faces[0]
    sharpLeft=sec('M',2208);sharpMid=sec('M',3939)
    PL=points_intersection(sharpLeft,support['Red'],App.Vector(4,81,26));PR=points_intersection(sharpMid,support[3928],App.Vector(104,85,41));SL=points_intersection(sharpLeft,support['Div']);SR=points_intersection(sharpMid,support['Div'])
    pfl=sec(2208,3931);pfm=sec(3939,3931);DL=points_intersection(pfl,support['Div']);DR=points_intersection(pfm,support['Div'])
    pface=F[3931];generator=pface.Edges[2];gp=generator.Vertexes[0].Point;gq=generator.Vertexes[-1].Point;gd=gq-gp;gd.normalize();assert abs((gq-gp).Length-generator.Length)<1e-7
    line=Part.makeLine(gp-gd*100,gq+gd*100);PC=points_intersection(line,support[3939],gq)
    # section-derived edges shared by the new faces
    edges={}
    edges['sharpL']=curve_part(sharpLeft,PL,SL,'sharpL');edges['sharpR']=curve_part(sharpMid,SR,PR,'sharpR')
    leftOld=M.Edges[3].Vertexes[0].Point;rightOld=App.Vector(104.340614913234,84.8002604152915,40.6161572127927)
    # Continue the main side tangentially to the front's existing cutting
    # plane. Its offset from the old side plane is only eight micrometres.
    # This avoids a separate connector and the resulting false corner below.
    uv0=App.Base.Vector2d(*support['M'].Surface.parameter(leftOld))
    uv1=App.Base.Vector2d(*support['M'].Surface.parameter(PL))
    pc,pa,pb=M.curveOnSurface(M.Edges[3])
    da,db=pc.value(pa)-uv0,pc.value(pb)-uv0
    t=pa if math.hypot(da.x,da.y)<math.hypot(db.x,db.y) else pb
    tangent=pc.tangent(t)
    delta=uv1-uv0
    if tangent.x*delta.x+tangent.y*delta.y<0:tangent=-tangent
    chord=math.hypot(delta.x,delta.y)
    pc=Part.Geom2d.BSplineCurve2d()
    pc.buildFromPolesMultsKnots([uv0,uv0+tangent*(chord/3),
                                uv1-tangent*(chord/3),uv1],
                               [4,4],[0.,1.],False,3)
    edges['mainL']=pc.toShape(support['M'].Surface)
    edges['mainR']=curve_part(sec('M',3928),rightOld,PR,'mainR')
    cap=F[2208];mid=F[3939]
    Pold=App.Vector(34.14517738761615,80.98289570248413,30.126532135240673);Bleft=App.Vector(4.242490340967343,80.92987964623046,25.31318955902043)
    # One continuous intersection replaces both the old border and the short
    # UV-line connector; the latter bent laterally despite its small size.
    front_end=App.Vector(5.808079370543781,101.81117657287413,16.551401938009448)
    edges['frontL']=curve_part(sec(2208,'Red'),front_end,PL,'frontL')
    edges['divL']=curve_part(sec(2208,'Div'),SL,DL,'divL');edges['divR']=curve_part(sec(3939,'Div'),SR,DR,'divR')
    edges['planeL']=curve_part(pfl,Pold,DL,'planeL');edges['planeR']=curve_part(pfm,DR,PC,'planeR')
    CB=App.Vector(49.800475870935,82.2875935210342,29.94804500236)
    fullcyl=F[3924].Surface.toShape(0,2*math.pi,F[3924].ParameterRange[2]-100,F[3924].ParameterRange[3]+100)
    cfs=support[3939].section(fullcyl)
    longedge=max(cfs.Edges,key=lambda e:e.Length);shortedge=min(cfs.Edges,key=lambda e:e.Length)
    # Select the short route across the native cylinder seam, not the opposite
    # side of the closed section loop.
    head=curve_part(Part.makeCompound([longedge]),PC,longedge.valueAt(longedge.FirstParameter),'cylinderHead')
    midarc=curve_part(Part.makeCompound([shortedge]),shortedge.valueAt(shortedge.LastParameter),shortedge.valueAt(shortedge.FirstParameter),'cylinderMiddle')
    tail=curve_part(Part.makeCompound([longedge]),longedge.valueAt(longedge.LastParameter),CB,'cylinderTail')
    pathpts=[]
    for ee,begin in [(head,PC),(midarc,head.valueAt(head.FirstParameter)),(tail,CB)]:
     pp=ee.discretize(Number=151)
     if pathpts and (pp[0]-pathpts[-1]).Length>(pp[-1]-pathpts[-1]).Length:pp=list(reversed(pp))
     elif not pathpts and (pp[0]-PC).Length>(pp[-1]-PC).Length:pp=list(reversed(pp))
     pathpts.extend(pp if not pathpts else pp[1:])
    cc=Part.BSplineCurve();cc.approximate(Points=pathpts,DegMin=3,DegMax=8,Tolerance=.00001,Continuity='C2');edges['cylinderFront']=cc.toShape()
    
    PB=App.Vector(50.7722251779204,69.6695998935162,22.3892034615293);edges['generator']=Part.makeLine(PB,PC)
    MB=App.Vector(102.71395269188599,85.22245014225979,40.02231345256555);edges['frontR']=curve_part(sec(3939,3928),MB,PR,'frontR')
    # Rebuild with the original fixed boundaries plus only the replacement edges.
    def build_face(key,omit,extra):
     original=M if key=='M' else F[key]
     wireedges=[]
     for i,e in enumerate(original.Edges,1):
      if i in omit:continue
      pc,aa,bb=original.curveOnSurface(e)
      if type(pc).__name__ in ['Line2d','Line2dSegment']:
       cc=Part.Geom2d.BSplineCurve2d();cc.buildFromPolesMultsKnots([pc.value(aa),pc.value(bb)],[2,2],[aa,bb],False,1);pc=cc
      elif hasattr(pc,'segment'):pc=pc.copy();pc.segment(aa,bb)
      else:pc=pc.toBSpline(aa,bb)
      fresh=pc.toShape(support[key].Surface)
      if fresh.Orientation!=e.Orientation:fresh.reverse()
      wireedges.append(fresh)
     wireedges += [edges[k].copy() for k in extra]
     for e in wireedges:e.fixTolerance(.005)
     for e in wireedges:
      if e.Orientation=='Reversed':e.reverse()
     ordered=[wireedges.pop(0)];tip=ordered[-1].valueAt(ordered[-1].LastParameter)
     while wireedges:
      dist,j,rev=min(((tip-e.valueAt(e.LastParameter if rev else e.FirstParameter)).Length,j,rev) for j,e in enumerate(wireedges) for rev in [False,True])
      assert dist<.006,('wire disconnected',key,dist,tip)
      e=wireedges.pop(j)
      tip=e.valueAt(e.FirstParameter if rev else e.LastParameter)
      if rev:e.reverse()
      ordered.append(e)
     wire=Part.Wire(ordered);assert wire.isClosed()
     face=Part.Face(support[key].Surface,wire);face.fix(.001,.00001,.005)
     assert face.isValid(), key
     uv=original.Surface.parameter(original.CenterOfMass)
     if face.normalAt(*uv).dot(original.normalAt(*uv))<0:face.reverse()
     face.check(True)
     return face
    new={}
    new['M']=build_face('M',[5],['mainL','sharpL','sharpR','mainR'])
    new[2208]=build_face(2208,[5,6,7],['frontL','sharpL','divL','planeL'])
    new[3939]=build_face(3939,[6,7,8,9],['cylinderFront','planeR','divR','sharpR','frontR'])
    new[3931]=build_face(3931,[2,3],['planeL','planeR','generator'])
    new[3924]=build_face(3924,[1,2,6],['cylinderFront','generator'])
    # Find the right wall's former cross-fillet boundary.
    right=F[3928];omit=[i for i,e in enumerate(right.Edges,1) if abs(e.Length-1.8271175909163413)<.01]
    new[3928]=build_face(3928,omit,['mainR','frontR'])
    return new,edges,fit,snapshot
