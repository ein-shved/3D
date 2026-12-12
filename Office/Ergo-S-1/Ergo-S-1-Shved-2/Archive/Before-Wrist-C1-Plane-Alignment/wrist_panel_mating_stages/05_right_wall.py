exec(stage('_context.py'));sys.path.insert(0,str(ROOT));from wrist_skin_cleanup import _face,_curve_part,_on_support
f=Part.read(str(WORK/'mating-WristRestFitted_Face3930.brep')).Faces[0];support=f.Surface
seam=support.toShape().section(D.WristOppositeSideTangentPlane.Shape)
plane=Part.Plane(N*9.4711283054196,N).toShape(-400,400,-400,400)
vv=seam.section(plane).Vertexes;assert len(vv)==1
R=vv[0].Point;A=f.Edges[1].Vertexes[-1].Point;L=f.Edges[5].Vertexes[0].Point
right=_on_support(_curve_part(seam,A,R),support)
section=support.toShape().section(plane)
bottom=_on_support(_curve_part(section,L,R),support)
result=_face(support,[f.Edges[i] for i in [0,1,6,7,8,9]]+[right,bottom],f)
print('RIGHT',result.Area,result.distToShape(D.ThumbRemainingSeamsChamfer.Shape)[0]);result.exportBrep(str(WORK/'mating-WristRestFitted_Face3930.brep'))
