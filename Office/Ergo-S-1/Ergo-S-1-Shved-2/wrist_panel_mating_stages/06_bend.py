exec(stage('_context.py'));sys.path.insert(0,str(ROOT));from wrist_skin_cleanup import _face,_curve_part,_on_support,_pcurve
f=D.WristRestFitted_Face3929.Shape.Faces[0];support=f.Surface
section=support.toShape().section(Part.read(str(WORK/'wrist-terrain-shell.brep')));assert len(section.Edges)==1
c=Part.BSplineCurve();c.approximate(Points=section.Edges[0].discretize(Number=301),DegMin=3,DegMax=6,Tolerance=1e-6,Continuity='C2');section=Part.makeCompound([_on_support(c.toShape(),support)])
R=max([v.Point for v in section.Vertexes],key=lambda p:p.x)
A=f.Edges[3].Vertexes[0].Point;u,v=support.parameter(R)
seam=Part.makeCompound([support.uIso(u).toShape()])
right=_on_support(_curve_part(seam,A,R),support)
result=_face(support,[_pcurve(f,f.Edges[i]).toShape(support) for i in [0,1,2,6]]+[right]+section.Edges,f)
result.exportBrep(str(WORK/'mating-WristRestFitted_Face3929.brep'));print('BEND',result.Area)
