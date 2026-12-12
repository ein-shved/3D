exec(stage('_context.py'))
terrain=Part.read(str(WORK/'wrist-terrain-shell.brep'));objects={}
for name in dict.fromkeys(n for n,i in frontspec):
 p=Path(str(WORK/'mating-')+name+'.brep');objects[name]=Part.read(str(p)) if p.exists() else D.getObject(name).Shape.copy()
frontedges=[]
for name,shape in objects.items():
 edges=[]
 for e in shape.Edges:
  ds=[Part.Vertex(p).distToShape(terrain)[0] for p in e.discretize(Number=11)]
  if max(ds)<.0002:edges.append(e)
 print('FRONTEDGES',name,len(edges),sum(e.Length for e in edges),'old',sum(D.getObject(n).Shape.Edges[i-1].Length for n,i in frontspec if n==name),flush=True)
 frontedges.extend(edges)
# Sort the whole front contour left to right with exact native curves.
remaining=list(frontedges);ordered=[];tip=App.Vector(1.5679216923262533,63.28127503972553,19.055249119349035)
while remaining:
 dist,k,rev=min(((e.valueAt(e.LastParameter if rev else e.FirstParameter)-tip).Length,k,rev) for k,e in enumerate(remaining) for rev in [False,True])

 assert dist<.003
 e=remaining.pop(k).copy()
 if rev:e.reverse()
 ordered.append(e);tip=e.valueAt(e.FirstParameter if rev else e.LastParameter) if False else e.Vertexes[-1].Point
 # valueAt ignores orientation.
 tip=ordered[-1].valueAt(ordered[-1].FirstParameter if rev else ordered[-1].LastParameter)
Part.makeCompound(ordered).exportBrep(str(WORK/'wrist-mating-front-edges.brep'))
print('FRONTCHAIN',len(ordered),'end',tuple(tip),flush=True)
