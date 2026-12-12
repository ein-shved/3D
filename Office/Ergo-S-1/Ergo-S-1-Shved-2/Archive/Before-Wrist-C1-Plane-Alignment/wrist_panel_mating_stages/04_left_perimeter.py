exec(stage('_context.py'))
sys.path.insert(0,str(ROOT))
from wrist_skin_cleanup import _face,_pcurve
terrain=Part.read(str(WORK/'wrist-terrain-solid.brep'))
def samepoints(e,v):return min((p.Point-v).Length for p in e.Vertexes)<1e-5
def extended_wall(f,bottomids):
 bottom=[f.Edges[i] for i in bottomids]
 vv=[v.Point for e in bottom for v in e.Vertexes]
 ends=[p for p in vv if sum((p-q).Length<1e-5 for q in vv)==1]
 assert len(ends)==2,(len(ends),bottomids)
 fixed=[e for i,e in enumerate(f.Edges) if i not in bottomids]
 pcs=[_pcurve(f,e) for e in fixed];edges=[pc.toShape(f.Surface) for pc in pcs];newuv=[]
 for point in ends:
  near=[e for e in fixed if samepoints(e,point)];assert len(near)==1
  e=near[0];pc,a,b=f.curveOnSurface(e)
  if (f.Surface.value(pc.value(a).x,pc.value(a).y)-point).Length<(f.Surface.value(pc.value(b).x,pc.value(b).y)-point).Length:
   t=a;other=b;direction=-1
  else:t=b;other=a;direction=1
  uv0=pc.value(t);uv1=pc.value(other);vec=uv0-uv1
  # Side seams of the native strip supports are straight in UV.
  err=max(abs((pc.value(a+(b-a)*k/20)-uv0).x*vec.y-(pc.value(a+(b-a)*k/20)-uv0).y*vec.x)/(vec.x**2+vec.y**2)**.5 for k in range(21))
  print('SIDE',type(f.Surface).__name__,err,flush=True)
  assert err<.002
  # Continue the seam to a disposable contour several mm below the terrain.
  scale=.002
  while scale<20:
   q=uv0+vec*scale;p=f.Surface.value(q.x,q.y)
   if (p-point).dot(N)<-.15:break
   scale*=1.5
  assert scale<20,('no down seam',point)
  uv2=uv0+vec*scale;newuv.append(uv2)
  line=Part.Geom2d.Line2dSegment(uv0,uv2);edges.append(line.toShape(f.Surface));pcs.append(line.toBSpline())
 line=Part.Geom2d.Line2dSegment(*newuv);edges.append(line.toShape(f.Surface));pcs.append(line.toBSpline())
 
 for e in edges:e.fixTolerance(1e-6)
 extended=Part.Face(f.Surface,Part.Wire(Part.__sortEdges__(edges)))


 endpoints=[(i,k,pc.getPole(k)) for i,pc in enumerate(pcs) for k in [1,pc.NbPoles]]
 for i,k,q in endpoints:
  p=f.Surface.value(q.x,q.y)
  cluster=[v for j,l,v in endpoints if (f.Surface.value(v.x,v.y)-p).Length<.003]
  assert len(cluster)==2,('cluster',len(cluster))
  v=(cluster[0]+cluster[1])*.5;pcs[i].setPole(k,v)
 extended=Part.Face(f.Surface,Part.Wire(Part.__sortEdges__([pc.toShape(f.Surface) for pc in pcs])))
 extended.fix(1e-6,1e-7,1e-5)
 if extended.normalAt(*f.Surface.parameter(f.CenterOfMass)).dot(f.normalAt(*f.Surface.parameter(f.CenterOfMass)))<0:extended.reverse()
 extended.fixTolerance(.001)
 extended.check(True)
 result=extended.cut(terrain)
 result.check(True)
 assert len(result.Faces)==1,('cutfaces',len(result.Faces),result.Area)
 return result
outputs={}
for name in dict.fromkeys(n for n,i in frontspec if 'LowerSide' in n):
 shape=D.getObject(name).Shape;allbottom=[shape.Edges[i-1] for n,i in frontspec if n==name];ff=[]
 for f in shape.Faces[:1]:
  ids=[i for i,e in enumerate(f.Edges) if any(e.isSame(ee) for ee in allbottom)]
  if not ids:ff.append(f.copy());continue
  result=extended_wall(f,ids);ff.extend(result.Faces)
 result=Part.makeCompound(ff) if len(ff)>1 else ff[0]
 result.check(True);result.exportBrep(str(WORK/'mating-')+name+'.brep');outputs[name]=result
 print('WALL',name,'areas',shape.Area,result.Area,'gap',result.distToShape(D.BaseWristBottomClearance.Shape)[0],result.distToShape(D.ThumbRemainingSeamsChamfer.Shape)[0],flush=True)


from wrist_lower_perimeter import compute_lower_perimeter
native=Part.read(str(WORK/'mating-WristLowerSideRedTrim.brep')).Faces[0]
result,lower_report=compute_lower_perimeter(native,D.WristRestRoundedLowerPatch.Shape.Faces[0],D.WristUpperClosedToRed.Shape,D.WristRestFitted_Face3946.Shape,D.WristSideTangentPlane.Shape.Faces[0],D.BaseWristBottomClearance.Shape.Faces[90],.3)
result.exportBrep(str(WORK/'mating-WristLowerSideRedTrim.brep'))
