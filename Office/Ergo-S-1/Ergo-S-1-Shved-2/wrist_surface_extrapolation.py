import FreeCAD as App,Part

def extend_v(surface,low=None,high=None):
 s=surface.copy()
 assert s.VDegree==3 and not s.isVRational() and not s.isURational()
 for side,end in [('low',low),('high',high)]:
  knots=s.getVKnots();mult=s.getVMultiplicities()
  if end is None or (side=='low' and end>=knots[0]) or (side=='high' and end<=knots[-1]):continue
  internal=1 if side=='low' else len(knots)-2
  oldmult=mult[internal]
  if len(knots)>2:s.insertVKnot(knots[internal],3,1e-12)
  knots=s.getVKnots();degree=3
  a,b=(knots[0],knots[1]) if side=='low' else (knots[-2],knots[-1])
  ta=(end-a)/(b-a) if side=='low' else 0.
  tb=1. if side=='low' else (end-a)/(b-a)
  rows=[]
  for i in range(1,s.NbUPoles+1):
   row=[s.getPole(i,j) for j in range(1,s.NbVPoles+1)];p=row[:4] if side=='low' else row[-4:]
   def value(t):return p[0]*(1-t)**3+p[1]*3*t*(1-t)**2+p[2]*3*t*t*(1-t)+p[3]*t**3
   def der(t):return (p[1]-p[0])*3*(1-t)**2+(p[2]-p[1])*6*t*(1-t)+(p[3]-p[2])*3*t*t
   first,last=value(ta),value(tb);patch=[first,first+der(ta)*((tb-ta)/3),last-der(tb)*((tb-ta)/3),last]
   rows.append(patch+row[4:] if side=='low' else row[:-4]+patch)
  knots[0 if side=='low' else -1]=end
  out=Part.BSplineSurface();out.buildFromPolesMultsKnots(rows,s.getUMultiplicities(),s.getVMultiplicities(),s.getUKnots(),knots,False,False,s.UDegree,3)
  if len(knots)>2:assert out.removeVKnot(2 if side=='low' else len(knots)-1,oldmult,1e-8)
  s=out
 return s

def transpose(s):
 out=Part.BSplineSurface();p=s.getPoles();out.buildFromPolesMultsKnots([[p[i][j] for i in range(len(p))] for j in range(len(p[0]))],s.getVMultiplicities(),s.getUMultiplicities(),s.getVKnots(),s.getUKnots(),False,False,s.VDegree,s.UDegree)
 return out

def extend_uv(s,umin=None,umax=None,vmin=None,vmax=None):
 s=extend_v(s,vmin,vmax)
 if umin is not None or umax is not None:s=transpose(extend_v(transpose(s),umin,umax))
 return s
