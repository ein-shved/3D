import FreeCAD as App,Part,numpy as np,json,sys
from pathlib import Path
from shapely.geometry import Polygon
from shapely.ops import unary_union
from shapely import make_valid
ROOT=Path(root)
if 'D' not in globals():
 D=App.openDocument(str(ROOT/'Archive/Before-Wrist-Panel-Mating-Skin/Ergo-S-1-Shved-2.FCStd'))
N=D.Socket_T01.Placement.Rotation.multVec(App.Vector(0,0,1));U=App.Vector(1,0,0)-N*N.x;U.normalize();V=N.cross(U)
def uv(p):return np.array([p.dot(U),p.dot(V)])
def xyz(p,h=0.):return U*float(p[0])+V*float(p[1])+N*float(h)
def chain(spec,start):
 out=[];p=start
 for name,i in spec:
  e=D.getObject(name).Shape.Edges[i-1];pp=e.discretize(Number=max(3,int(e.Length*3)))
  if (pp[0]-p).Length>(pp[-1]-p).Length:pp.reverse()
  assert (pp[0]-p).Length<.03,(name,i,(pp[0]-p).Length)
  out.extend(pp if not out else pp[1:]);p=pp[-1]
 return out
tr=D.WristBottomPanelContourTrim.Shape
rear=chain([('WristBottomPanelContourTrim',i) for i in [10,9,8,7,6,5,4,3,2]],tr.Edges[10].Vertexes[-1].Point)
frontspec=[('WristLowerSideRedTrim',i) for i in [13,9,2,3,4]]
for suffix,ids in [('3932',[4,3]),('3931',[11,10,9,8,7,6,5]),('3924',[3,4]),('3923',[3]),('3925',[2]),('3926',[11,10,9,8,7,6,5,4,3]),('3927',[2,1,6]),('3928',[5]),('3929',[6,5]),('3930',[5,4])]:frontspec += [('WristRestFitted_Face'+suffix,i) for i in ids]
front=chain(frontspec,D.WristLowerSideRedTrim.Shape.Edges[12].Vertexes[-1].Point)
region=Polygon([uv(p) for p in rear]+[uv(p) for p in reversed(front)])
assert region.is_valid
mask=region.buffer(1.,join_style='mitre')
