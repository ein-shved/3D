import FreeCAD as App,Part

def projected_boundary(support,edges,normal_reference,start=None):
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
# Use the approved support and internal intersection boundaries, but retain
# the actual neighbour curves at both outer sides. Projecting these two
# curves would generate independent, visibly different external borders.
projected=projected_boundary(m.Surface,route,m,A)
parameter=lr.Curve.parameter(Q)
source_left=lr.Curve.toShape(lr.FirstParameter,parameter)
source_rear=fr.Curve.toShape(fr.FirstParameter,fr.LastParameter)
point=source_left.Vertexes[-1].Point
rear_end=fr.valueAt(fr.LastParameter)
boundary=[source_left]
for i in range(1,len(projected.Edges)-1):
 edge=projected.Edges[i]
 endpoint=(max((v.Point for v in edge.Vertexes),key=lambda p:(p-point).Length)
           if i<len(projected.Edges)-2 else rear_end)
 curve=edge.Curve.copy();curve.segment(edge.FirstParameter,edge.LastParameter)
 if (curve.value(curve.FirstParameter)-point).Length>(curve.value(curve.LastParameter)-point).Length:
  curve.reverse()
 curve.setPole(1,point);curve.setPole(curve.NbPoles,endpoint)
 boundary.append(curve.toShape());point=endpoint
source_rear.reverse();boundary.append(source_rear)
# The geometric border is the exact existing 3-D curve. This tolerance
# covers the pcurve fitting of that border onto the approved support.
fit_tolerance=.025
for edge in boundary:edge.fixTolerance(fit_tolerance)
wire=Part.Wire(boundary);assert wire.isClosed() and len(wire.Edges)==10
main=Part.Face(m.Surface,wire)
main.fix(.00001,.000001,fit_tolerance);main.fixTolerance(fit_tolerance)
# Keep support intersections precise; the larger fitting tolerance is local
# to boundary edges, not the underlying face.
main.fixTolerance(1e-7,Part.Face)
uv=m.Surface.parameter(m.CenterOfMass)
if main.normalAt(*uv).dot(m.normalAt(*uv))<0:main.reverse()
main.check(True)
# Do not accept a newly projected copy as a substitute for the source curve.
assert main.Edges[0].Curve.getPoles()==lr.Curve.getPoles()
assert main.Edges[-1].Curve.getPoles()==fr.Curve.getPoles()
for vertex in main.Edges[0].Vertexes:
 p=vertex.Point;parameter=lr.Curve.parameter(p)
 assert (p-lr.Curve.value(parameter)).Length<1e-8
main.exportBrep(asset('wrist-bottom-main-final.brep'))
print('MAIN',main.Area,len(main.Edges),'existing outer curves retained',flush=True)
