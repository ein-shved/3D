exec(stage('_context.py'))
sys.path.insert(0,str(ROOT));from wrist_skin_cleanup import _curve_part
frontshape=Part.read(str(WORK/'wrist-mating-front-edges.brep'));frontedges=frontshape.Edges
C=App.Vector(1.5679216923262533,63.28127503972553,19.055249119349035)
R=App.Vector(163.73500247977762,32.678931749681055,26.50288453830284)
left=_curve_part(Part.makeCompound([D.WristRestFitted_Face3946.Shape.Edges[2]]),rear[0],C)

rearedges=[D.WristBottomPanelContourTrim.Shape.Edges[9]]
p=D.WristPanelRisingFaces.Shape.Faces[0].Edges[0].Vertexes[0].Point
q=min((v.Point for v in rearedges[0].Vertexes),key=lambda q:(q-p).Length)
if (q-p).Length>1e-6:rearedges.append(Part.makeLine(q,p))
rearedges += [f.Edges[0] for f in D.WristPanelRisingFaces.Shape.Faces]
right=Part.makeLine(D.WristPanelRisingFaces.Shape.Faces[-1].Edges[0].Vertexes[-1].Point,R)
def projected(e):
 ne=e.toNurbs().Edges[0];c=ne.Curve.copy();c.segment(ne.FirstParameter,ne.LastParameter)
 for i,p in enumerate(c.getPoles(),1):c.setPole(i,p-N*(p.dot(N)+100))
 return c.toShape()
edges=[projected(e) for e in rearedges+frontedges+[left,right]]
curves=[e.Curve.copy() for e in edges]
ends=[(i,k,c.getPole(k)) for i,c in enumerate(curves) for k in [1,c.NbPoles]]
for i,k,p in ends:
 pp=[q for j,l,q in ends if (p-q).Length<.002];assert len(pp)==2
 curves[i].setPole(k,(pp[0]+pp[1])*.5)
edges=[c.toShape() for c in curves]
wire=Part.Wire(Part.__sortEdges__(edges));assert wire.isClosed() and len(wire.Edges)==len(edges)
footprint=Part.Face(wire);footprint.fix(1e-7,1e-7,1e-6);footprint.check(True)
prism=footprint.extrude(N*200);prism.check(True)
terrain=Part.read(str(WORK/'wrist-terrain-solid.brep'))
oldfloor=D.WristBottom3mm.Shape.Faces[0].Surface.toShape()
above=oldfloor.extrude(N*100);above.check(True)
capped=terrain.cut(above);capped.check(True);print('CAPPED',len(capped.Faces),flush=True)
clipped=capped.common(prism,.0002).removeSplitter();print('TINY',[(e.Length,e.getTolerance(1)) for e in clipped.Edges if e.Length<.001]);print('CLIPPED',len(clipped.Solids),len(clipped.Faces),flush=True)
faces=[]
for f in clipped.Faces:
 n=f.normalAt(*f.Surface.parameter(f.CenterOfMass))
 if n.dot(N)>.05:faces.append(f)
new=Part.makeShell(faces);new.sewShape();new.check(True)
print('SKIN',len(new.Faces),len(new.Shells),new.Area,flush=True)
for name in ['BaseWristBottomClearance','ThumbRemainingSeamsChamfer']:
 print('GAP',name,new.distToShape(D.getObject(name).Shape)[0],flush=True)
new.exportBrep(str(WORK/'wrist-mating-skin.brep'))
