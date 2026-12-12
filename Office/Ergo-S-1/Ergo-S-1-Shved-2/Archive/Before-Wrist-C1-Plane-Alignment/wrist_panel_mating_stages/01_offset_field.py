exec(stage('_context.py'))
from shapely import wkt
from shapely.geometry import LineString,Point
from shapely.ops import polygonize
import time
start=time.time();raw=json.loads(Path(str(WORK/'wrist-main-cells-all-adjusted.json')).read_text())
groups=[dict(g,field=np.array(g['field']),n=App.Vector(*g['n']),poly=wkt.loads(g['polygon'])) for g in raw if not any(x[0]=='BaseWristBottomClearance' and x[1]==84 for x in g['sources'])]

f=D.BaseWristBottomClearance.Shape.Faces[90];n=f.normalAt(0,0);h=n.dot(f.Vertexes[0].Point)+.3
field=np.array([-n.dot(U)/n.dot(N),-n.dot(V)/n.dot(N),h/n.dot(N)])
groups.append(dict(sources=[['BaseWristBottomClearance',91]],n=n,h=h,field=field,poly=Polygon()))
new=np.array([g['field'] for g in groups]);old=new.copy()
for i,g in enumerate(groups):old[i,2]-=.3/g['n'].dot(N)
def wire_points(w):
 out=[];tip=w.OrderedVertexes[0].Point
 for e in w.OrderedEdges:
  pp=e.discretize(Number=2 if isinstance(e.Curve,Part.Line) else max(4,int(e.Length*5)))
  if (pp[0]-tip).Length>(pp[-1]-tip).Length:pp.reverse()
  assert (pp[0]-tip).Length<1e-5
  tip=pp[-1]
  out.extend(pp if not out else pp[1:])
 return [uv(p) for p in out]
domains=[]
for g in groups:
 pp=[]
 for name,idx in g['sources']:
  f=D.getObject(name).Shape.Faces[idx-1]
  if name.startswith('Base'):
   h0=g['h']-.3;normal=g['n']
   candidates=[ff for ff in D.BaseRemainingSeamsChamfer.Shape.Faces
               if isinstance(ff.Surface,Part.Plane) and
               ff.normalAt(0,0).dot(normal)>1-1e-9 and
               abs(normal.dot(ff.Vertexes[0].Point)-h0)<1e-6]
   if candidates:f=max(candidates,key=lambda x:x.Area)
  outer=make_valid(Polygon(wire_points(f.OuterWire)))
  for w in f.Wires:
   if w.isSame(f.OuterWire):continue
   bolt=all(isinstance(e.Curve,Part.Circle) and abs(e.Curve.Radius-2.25)<1e-6 for e in w.Edges)
   if not bolt:outer=outer.difference(make_valid(Polygon([uv(p) for p in w.discretize(Number=100)])))
  pp.append(outer)
 domains.append(unary_union(pp))
flat=domains[0];bridge=flat.buffer(.8,join_style='mitre').buffer(-.8,join_style='mitre').difference(flat)
def order_cells(coeff):
 lines=[mask.boundary]
 for i,a in enumerate(coeff):
  for b in coeff[:i]:
   diff=a-b;normal=diff[:2];length=np.linalg.norm(normal)
   if length<1e-10:continue
   center=-normal*diff[2]/length**2;t=np.array([-normal[1],normal[0]])/length
   line=LineString([center-t*2000,center+t*2000]).intersection(mask)
   if not line.is_empty:lines.append(line)
 return [p for p in polygonize(unary_union(lines)) if p.area>1e-10 and mask.covers(p.representative_point())]
originalcells=order_cells(old);print('ORIGINAL_ORDER_CELLS',len(originalcells),flush=True)
samples=[];terms=set()
for cell in originalcells:
 p=cell.representative_point();q=np.array([p.x,p.y,1.]);values=old@q
 active=[i for i,domain in enumerate(domains) if i<21 and domain.covers(p)]
 if bridge.covers(p):active.append(0)
 if not active:continue
 chosen=max(active,key=lambda i:values[i])
 subset=tuple(i for i,v in enumerate(values) if i<21 and v>=values[chosen]-1e-8)
 terms.add(subset);samples.append((q,chosen))
# A min over a superset is redundant under an outer maximum.
terms=sorted(terms,key=lambda x:(len(x),x));reduced=[]
for term in terms:
 if not any(set(t).issubset(term) for t in reduced):reduced.append(term)
reduced += [tuple(21 if i==6 else i for i in t) for t in reduced if 6 in t]
# Omit the edge chamfers bordering the panel split: continue their
# parent flat / C6 mating planes across the gap.
aliases={5:0,12:18,19:0,20:0}
reduced=sorted(set(tuple(sorted(set(aliases.get(i,i) for i in t))) for t in reduced))
# Retain the raised C6 patch, bounded by its two neighbouring ramps.
reduced.append((11,15,18))
print('TERMS',len(terms),'REDUCED',len(reduced),flush=True)
def evaluate(q,coeff):
 vv=coeff@q;minima=[min(((vv[i],i) for i in term)) for term in reduced]
 return max(minima)
errors=[]
for q,i in samples:errors.append(evaluate(q,old)[0]-(old@q)[i])
print('ORIGINAL_FIT_ERRORS',min(errors),max(errors),'over .01',sum(x>.01 for x in errors),flush=True)
parts=[[] for g in groups];newcells=order_cells(new);print('NEW_ORDER_CELLS',len(newcells),flush=True)
for cell in newcells:
 p=cell.representative_point();height,i=evaluate(np.array([p.x,p.y,1.]),new);parts[i].append(cell)
for g,pp in zip(groups,parts):g['result']=unary_union(pp)
seams=[]
for i,g in enumerate(groups):
 if g['result'].is_empty:continue
 for j,h in enumerate(groups[:i]):
  if h['result'].is_empty:continue
  border=g['result'].boundary.intersection(h['result'].boundary)
  if border.is_empty or border.length<1e-5:continue
  diff=g['field']-h['field'];points=[]
  for line in border.geoms if hasattr(border,'geoms') else [border]:
   if line.geom_type=='LineString':points+=list(line.coords)
  jump=max((abs(diff[:2]@np.array(p)+diff[2]) for p in points),default=0)
  if jump>1e-6:seams.append((i,j,border.length,jump))
print('SEAMS',seams,flush=True)
Path(str(WORK/'wrist-lattice-final.json')).write_text(json.dumps(dict(groups=[dict(field=list(g['field']),polygon=g['result'].wkt,sources=g['sources'],n=tuple(g['n']),h=g['h']) for g in groups],terms=reduced,original_fit_max=max(errors),seams=seams)))
print('OWNERS',[(i,g['sources'],g['result'].intersection(region).area) for i,g in enumerate(groups) if not g['result'].is_empty],flush=True)
print('DONE',time.time()-start,flush=True)
