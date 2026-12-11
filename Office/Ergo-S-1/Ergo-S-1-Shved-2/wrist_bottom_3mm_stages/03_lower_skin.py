import FreeCAD as App,Part

def face_on_surface(support,edges,normal_reference,start=None):
 arrays=[];point=start
 for e in edges:
  pp=e.discretize(Number=max(101,int(e.Length*5)))
  if point is not None and (pp[0]-point).Length>(pp[-1]-point).Length:pp.reverse()
  uv=[App.Base.Vector2d(*support.parameter(p)) for p in pp]
  arrays.append(uv);point=pp[-1]
 for i,uv in enumerate(arrays):
  nxt=arrays[(i+1)%len(arrays)];p,q=uv[-1],nxt[0]
  assert (support.value(p.x,p.y)-support.value(q.x,q.y)).Length<.02
  mean=(p+q)*.5;uv[-1]=mean;nxt[0]=mean
 pcs=[]
 for uv in arrays:
  c=Part.Geom2d.BSplineCurve2d();c.interpolate(Points=uv,Tolerance=1e-12);pcs.append(c)
 wire=Part.Wire([c.toShape(support) for c in pcs]);assert wire.isClosed()
 f=Part.Face(support,wire)
 uv=support.parameter(normal_reference.CenterOfMass)
 if f.normalAt(*uv).dot(normal_reference.normalAt(*normal_reference.Surface.parameter(normal_reference.CenterOfMass)))<0:f.reverse()
 f.check(True);return f

import FreeCAD as App,Part,sys,numpy as np
from wrist_skin_cleanup import _curve_part
m=Part.read(asset('wrist-bottom-main-support.brep')).Faces[0];left=Part.read(asset('wrist-bottom-left-support.brep')).Faces[0];mid=Part.read(asset('wrist-bottom-middle-support.brep')).Faces[0]
def ends(shape):
 pp=[v.Point for e in shape.Edges for v in e.Vertexes]
 return [p for p in pp if sum((q-p).Length<.001 for q in pp)==1]
def smooth_section(shape):
 if len(shape.Edges)==1:return shape
 remaining=list(shape.Edges);points=[];tip=ends(shape)[0]
 while remaining:
  dist,i,rev=min(((e.valueAt(e.LastParameter if rev else e.FirstParameter)-tip).Length,i,rev) for i,e in enumerate(remaining) for rev in [False,True]);assert dist<.005
  e=remaining.pop(i);pp=e.discretize(Number=max(51,int(e.Length*30)))
  if rev:pp.reverse()
  points.extend(pp if not points else pp[1:]);tip=pp[-1]
 curve=Part.BSplineCurve();curve.approximate(Points=points,DegMin=3,DegMax=8,Tolerance=1e-5,Continuity='C2');curve.setPole(1,points[0]);curve.setPole(curve.NbPoles,points[-1]);return Part.makeCompound([curve.toShape()])
def sec(a,b):return smooth_section(a.section(b))
def part(shape,p,q):return _curve_part(shape,p,q)
def cross(a,b):
 pp=a.section(b).Vertexes;assert len(pp)==1;return pp[0].Point
def commonpoint(a,b):
 _,p,q=min(((p-q).Length,p,q) for p in ends(a) for q in ends(b));assert(p-q).Length<.005;return(p+q)*.5
walls={key:D.getObject('WristRestFitted_Face'+key).Shape for key in ['3930','3929','3928','3927','3926','3925','3923','3924','3931','3932']}
ms={key:sec(m,w) for key,w in walls.items() if key in ['3930','3929','3928','3924','3931','3932']}
ml=sec(m,left);mr=sec(m,mid)
side=D.WristRestFitted_Face3946.Shape;lr=side.Edges[2];fr=side.Edges[6]
Q=cross(lr,left);TL=cross(ml,walls['3932']);TM=cross(mr,walls['3924']);P=cross(mr,walls['3928'])
J31=commonpoint(ms['3932'],ms['3931']);J46=commonpoint(ms['3931'],ms['3924']);J105=commonpoint(ms['3930'],ms['3929']);J103=commonpoint(ms['3929'],ms['3928'])
A=lr.Vertexes[0].Point;B=fr.Vertexes[-1].Point
route=[part(Part.makeCompound([lr]),A,Q),part(ml,Q,TL),part(ms['3932'],TL,J31),part(ms['3931'],J31,J46),part(ms['3924'],J46,TM),part(mr,TM,P),part(ms['3928'],P,J103),part(ms['3929'],J103,J105),part(ms['3930'],J105,B),fr]
main=face_on_surface(m.Surface,route,m,A);main.exportBrep(asset('wrist-bottom-main-final.brep'));print('MAIN',main.Area,len(main.Edges),flush=True)
# Left underside meets the first small cylinder, rather than the divider.
keys=['3932','low0','low1','low2'];sections={'3932':sec(left,walls['3932'])}
for i in range(3):sections['low'+str(i)]=sec(left,D.WristLowerSideRedTrim.Shape.Faces[i])
jj=[commonpoint(sections[a],sections[b]) for a,b in zip(keys,keys[1:])]
route=[part(ml,Q,TL)];prev=TL
for key,finish in zip(keys,jj+[Q]):route.append(part(sections[key],prev,finish));prev=finish
lf=face_on_surface(left.Surface,route,left,Q);lf.exportBrep(asset('wrist-bottom-left-final.brep'));print('LEFT',lf.Area,len(lf.Edges),flush=True)
# Middle underside ends on the other cylinder around the matrix cutout.
keys=['3928','3927','3926','3925','3923','3924'];sections={key:sec(mid,walls[key]) for key in keys}
jj=[commonpoint(sections[a],sections[b]) for a,b in zip(keys,keys[1:])]
route=[part(mr,TM,P)];prev=P
for key,finish in zip(keys,jj+[TM]):route.append(part(sections[key],prev,finish));prev=finish
rf=face_on_surface(mid.Surface,route,mid,TM);rf.exportBrep(asset('wrist-bottom-middle-final.brep'));print('MIDDLE',rf.Area,len(rf.Edges),flush=True)
# All lower faces must point down/outwards.
for face in [main,lf,rf]:
 uv=face.Surface.parameter(face.CenterOfMass)
 if face.normalAt(*uv).dot(up)>0:face.reverse()
result=main.fuse(lf,.005).fuse(rf,.005);result=Part.makeShell(result.Faces);result.check(True)
print('SKIN',len(result.Faces),len(result.Shells),len(result.Edges),flush=True);result.exportBrep(asset('wrist-bottom-3mm-skin.brep'))
