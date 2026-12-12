exec(stage('_context.py'))
from shapely import wkt
raw=json.loads(Path(str(WORK/'wrist-lattice-final.json')).read_text())['groups']
faces=[];owners=[]
for i,g in enumerate(raw):
 geom=wkt.loads(g['polygon']).simplify(1e-7,preserve_topology=True)
 if geom.is_empty:continue
 for poly in geom.geoms if hasattr(geom,'geoms') else [geom]:
  if poly.area<1e-7:continue
  field=np.array(g['field']);rings=[]
  for ring in [poly.exterior]+list(poly.interiors):
   pp=[xyz(p,float(field[:2]@np.array(p)+field[2])) for p in list(ring.coords)[:-1]]
   rings.append(Part.Wire(Part.makePolygon(pp+[pp[0]]).Edges))
  face=Part.Face(rings)
  if face.normalAt(0,0).dot(N)<0:face.reverse()
  face.check(True);faces.append(face);owners.append(i)
shell=Part.makeShell(faces);shell.sewShape();shell.check(True)
free=[e for e in shell.Edges if sum(any(e.isSame(ee) for ee in f.Edges) for f in shell.Faces)==1]
print('TOP',len(faces),len(shell.Shells),'free',len(free),'valid',shell.isValid(),flush=True)
# Close the oversized height-field below the lowest possible keyboard surface.
walls=[];bottomedges=[]
for e in free:
 a,b=[v.Point for v in e.Vertexes];pa=a-N*(a.dot(N)+100);pb=b-N*(b.dot(N)+100)
 w=Part.makePolygon([a,b,pb,pa,a]);walls.append(Part.Face(w));bottomedges.append(Part.makeLine(pa,pb))
bottomwire=Part.Wire(Part.__sortEdges__(bottomedges));bottom=Part.Face(bottomwire)
closed=Part.makeShell(faces+walls+[bottom]);closed.sewShape();closed.check(True)
print('CLOSED',closed.isClosed(),len(closed.Shells),flush=True)
solid=Part.makeSolid(closed);solid=solid.removeSplitter();solid.check(True)
print('SOLID',solid.isValid(),solid.Volume,len(solid.Faces),flush=True)
solid.exportBrep(str(WORK/'wrist-terrain-solid.brep'));shell.exportBrep(str(WORK/'wrist-terrain-shell.brep'))
Path(str(WORK/'wrist-terrain-owners.json')).write_text(json.dumps(owners))
