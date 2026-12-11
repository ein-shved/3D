import FreeCAD as App,Part,numpy as np,sys,json
from scipy.interpolate import BSpline
main=D.WristUpperClosedToRed.Shape.Faces[1]
s=main.Surface.copy();s.translate(up*-3);s.increaseDegree(3,3)
a,b,c,d=s.bounds()
for t in np.linspace(a,b,18)[1:-1]:s.insertUKnot(float(t),1,1e-12)
for t in np.linspace(c,d,18)[1:-1]:s.insertVKnot(float(t),1,1e-12)
weights=np.array(s.getWeights());nv=s.NbVPoles
ku=np.repeat(s.getUKnots(),s.getUMultiplicities());kv=np.repeat(s.getVKnots(),s.getVMultiplicities())
def basis(uv):
 u=BSpline.design_matrix(np.array(uv)[:,0],ku,3).toarray();v=BSpline.design_matrix(np.array(uv)[:,1],kv,3).toarray()
 A=np.einsum('pi,pj,ij->pij',u,v,weights).reshape(len(uv),-1);A/=A.sum(axis=1)[:,None];return A
def project(p):
 u,v=s.parameter(p)
 for _ in range(10):
  x=s.value(u,v);tu=(s.value(u+1e-7,v)-s.value(u-1e-7,v))/2e-7;tv=(s.value(u,v+1e-7)-s.value(u,v-1e-7))/2e-7;delta=p-x
  mat=np.array([tuple(tu),tuple(tv),tuple(up)]).T
  du,dv,h=np.linalg.solve(mat,np.array(tuple(delta)))
  u+=float(du);v+=float(dv)
  if abs(du)+abs(dv)<1e-12:break
 return (u,v),up.dot(p-s.value(u,v))
points=[]
for i in [2,6]:
 edge=D.WristRestFitted_Face3946.Shape.Edges[i];points+=edge.discretize(Number=int(edge.Length*3)+2)
uv,hh=zip(*[project(p) for p in points]);uv=np.array(uv);hh=np.array(hh)
print('BOUNDARY',len(points),'height corrections',hh.min(),hh.max(),'uv bounds',uv.min(axis=0),uv.max(axis=0),flush=True)
inside=np.array([(u,v) for u in np.linspace(a,b,18) for v in np.linspace(c,d,18)])
A=basis(uv);I=basis(inside)
# Smooth the control displacement field while keeping the perimeter fixed.
penalty=[]
for i in range(s.NbUPoles):
 for j in range(s.NbVPoles):
  for di,dj in [(1,0),(0,1)]:
   if i+2*di<s.NbUPoles and j+2*dj<s.NbVPoles:
    row=np.zeros(s.NbUPoles*nv);row[i*nv+j]=1;row[(i+di)*nv+j+dj]=-2;row[(i+2*di)*nv+j+2*dj]=1;penalty.append(row)
P=np.array(penalty)
coeff=np.linalg.lstsq(np.vstack([A*300,I*2,P*4]),np.concatenate([hh*300,np.concatenate([np.full(len(I),.15)*2,np.zeros(len(P))])]),rcond=None)[0]
print('RESIDUAL',max(abs(A@coeff-hh)),'CONTROL',coeff.min(),coeff.max(),flush=True)
for i in range(s.NbUPoles):
 for j in range(s.NbVPoles):s.setPole(i+1,j+1,s.getPole(i+1,j+1)+up*float(coeff[i*nv+j]))
f=s.toShape()
if f.normalAt((a+b)/2,(c+d)/2).dot(up)>0:f.reverse()
f.check(True);f.exportBrep(asset('wrist-bottom-main-support.brep'))
errs=[Part.Vertex(p).distToShape(f)[0] for p in points[::5]];print('RIM MAX GAP',max(errs),flush=True)
