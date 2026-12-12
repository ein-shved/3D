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
 edges=[_pcurve(f,e).toShape(f.Surface) for e in fixed];newuv=[]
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
   if (p-point).dot(N)<(-.3 if isinstance(f.Surface,Part.BSplineSurface) else -2.):break
   scale*=1.5
  assert scale<20,('no down seam',point)
  uv2=uv0+vec*scale;newuv.append(uv2)
  line=Part.Geom2d.Line2dSegment(uv0,uv2);edges.append(line.toShape(f.Surface))
 edges.append(Part.Geom2d.Line2dSegment(*newuv).toShape(f.Surface))
 extended=_face(f.Surface,edges,f);extended.check(True)
 result=extended.cut(terrain)
 result.check(True)
 assert len(result.Faces)==1,('cutfaces',len(result.Faces),result.Area)
 return result
outputs={}
for name in dict.fromkeys(n for n,i in frontspec if 'LowerSide' not in n and n[-4:] not in ['3923','3925','3928']):
 shape=D.getObject(name).Shape;allbottom=[shape.Edges[i-1] for n,i in frontspec if n==name];ff=[]
 for f in shape.Faces:
  ids=[i for i,e in enumerate(f.Edges) if any(e.isSame(ee) for ee in allbottom)]
  if not ids:ff.append(f.copy());continue
  result=extended_wall(f,ids);ff.extend(result.Faces)
 result=Part.makeCompound(ff) if len(ff)>1 else ff[0]
 result.check(True);result.exportBrep(str(WORK/'mating-')+name+'.brep');outputs[name]=result
 print('WALL',name,'areas',shape.Area,result.Area,'gap',result.distToShape(D.BaseWristBottomClearance.Shape)[0],result.distToShape(D.ThumbRemainingSeamsChamfer.Shape)[0],flush=True)
Path(str(WORK/'wrist-mating-wall-names.json')).write_text(json.dumps(list(outputs)))
