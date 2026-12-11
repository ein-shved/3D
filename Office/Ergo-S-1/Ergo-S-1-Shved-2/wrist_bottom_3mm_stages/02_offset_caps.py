import FreeCAD as App,Part,numpy as np,json
main=Part.read(asset('wrist-bottom-main-support.brep'))
for name,source in [('left',D.WristUpperClosedToRed.Shape.Faces[0]),('middle',D.WristRestFitted_Face3939.Shape.Faces[0])]:
 a,b,c,d=source.ParameterRange
 pts=[]
 for u in np.linspace(a-.003,b+.003,25):
  row=[]
  for v in np.linspace(c-.01,d+.01,25):
   p=source.Surface.value(float(u),float(v));n=source.normalAt(float(u),float(v))
   row.append(p-n*3)
  pts.append(row)
 s=Part.BSplineSurface();s.interpolate(pts);f=s.toShape()
 print('CAP',name,s.NbUPoles,s.NbVPoles,f.BoundBox,flush=True)
 try:f.check(True);print('BOP GOOD',name,flush=True)
 except Exception as x:print('BOP BAD',name,str(x),flush=True)
 f.exportBrep(asset('wrist-bottom-')+name+'-support.brep')
 sec=f.section(main);print('SECTION',name,[(e.Length,[tuple(v.Point) for v in e.Vertexes]) for e in sec.Edges],flush=True)
