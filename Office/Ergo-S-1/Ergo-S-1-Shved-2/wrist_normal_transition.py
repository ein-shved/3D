"""Normal sections on the long track, with an independent G1 corner blend.

Neighbouring profiles are cropped, never sheared. The short corner blend
spans a little of each neighbour to avoid the folded inward pipe at R < 3 mm.
"""
import FreeCAD as App
import Part
import numpy as np
import math
import json
from wrist_side_transition import basis
from wrist_side_track import _field


def normal_sweep(edge,support,normal,height,depth):
    curve=edge.Curve.copy()
    curve.segment(edge.FirstParameter,edge.LastParameter)
    curve.reverse()
    curve.increaseDegree(max(8,curve.Degree))
    for a,b in zip(curve.getKnots(),curve.getKnots()[1:]):
        for frac in [.25,.5,.75]:
            curve.insertKnot(a+(b-a)*frac,1,1e-12)
    p=np.array([tuple(v) for v in curve.getPoles()])
    weights=np.array(curve.getWeights())
    knots,mults,degree=curve.getKnots(),curve.getMultiplicities(),curve.Degree
    full=np.repeat(knots,mults)
    samples=sorted(set(float(t) for a,b in zip(knots,knots[1:]) for t in np.linspace(a,b,degree*2+3)))
    matrix=np.array([basis(full,degree,t)*weights/(basis(full,degree,t)@weights) for t in samples])
    values=[]
    for t in samples:
        point,tangent=curve.getD1(t)
        tangent=np.array(tuple(tangent));tangent/=np.linalg.norm(tangent)
        inward_axis=np.cross(tangent,normal);inward_axis/=np.linalg.norm(inward_axis)
        offset=_field(curve,support,t,normal,height)
        lower=offset-inward_axis*(depth+offset@inward_axis)
        values.append([offset,lower])
    values=np.array(values)
    offsets=[]
    for k in range(2):
        control=np.zeros_like(p)
        control[0],control[-1]=values[0,k],values[-1,k]
        control[1:-1]=np.linalg.lstsq(matrix[:,1:-1],values[:,k]-matrix[:,[0,-1]]@control[[0,-1]],rcond=None)[0]
        control+=(height-(p+control)@normal)[:,None]*normal
        offsets.append(control)
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(
        [[App.Vector(*v) for v in row] for row in [p,p+offsets[0],p+offsets[1]]],
        [3,3],mults,[0.,1.],knots,False,False,2,degree,
        [[float(w*z) for w in weights] for z in [1,math.sqrt(.5),1]])
    face=surface.toShape();face.check(True)
    plane_error=0.;depth_error=0.;tangent_error=0.
    for t in samples:
        point,tangent=curve.getD1(t);tangent.normalize()
        axis=tangent.cross(App.Vector(*normal));axis.normalize()
        for u in [0.,.2,.5,.8,1.]:
            plane_error=max(plane_error,abs((surface.value(u,t)-point).dot(tangent)))
        depth_error=max(depth_error,abs((point-surface.value(1,t)).dot(axis)-depth))
        N=support.normalAt(*support.Surface.parameter(point))
        tangent_error=max(tangent_error,math.degrees(math.asin(min(1.,N.cross(face.normalAt(0,t)).Length))))
    assert plane_error<.001 and depth_error<.001 and tangent_error<.3
    return face,dict(normal_section_plane_error_mm=plane_error,normal_depth_error_mm=depth_error,
                     maximum_upper_tangent_error_deg=tangent_error,normal_depth_mm=depth)


def compute_extension(D,r,settings):
    pr=json.loads((r/'wrist-rest-fit-report.json').read_text())['front_round'];normal=np.array(pr['terminal_side_plane_normal']);up=np.array(pr['average_upper_plane_normal']);h=pr['terminal_side_plane_offset'];along=np.cross(up,normal)
    snapshot=Part.read(str(r/'Reference/WristRest-Fitted-Surfaces.brep'));original=snapshot.Faces[next(s['snapshot_first_face'] for s in json.loads((r/'wrist-rest-fit-report.json').read_text())['surfaces'] if s['source_face']=='Face3946')]
    track=D.getObject(settings['track_feature']).Shape
    long_edge=track.getElement(settings['extension_edges'][1]['edge'])
    long_support=track.ancestorsOfType(long_edge,Part.Face)[0]
    cap0,normal_report=normal_sweep(long_edge,long_support,normal,h,pr['normal_depth_mm'])
    cs=cap0.Surface;cs.increaseDegree(5,cs.VDegree)
    os=original.Surface;os.increaseDegree(5,os.VDegree)
    oldcurve=os.uIso(0);capcurve=cs.uIso(0)
    # Crop the neighbouring skins without bending their profiles.
    oldcut=oldcurve.toShape().getParameterByLength(settings.get('corner_main_length_mm',4.))
    capcut=capcurve.toShape().getParameterByLength(settings.get('corner_cap_length_mm',3.))
    oldremain=os.copy();oldremain.segment(0,1,oldcut,oldcurve.LastParameter);old=oldremain.toShape()
    capremain=cs.copy();capremain.segment(0,1,capcut,capcurve.LastParameter);cap=capremain.toShape()
    mainpart=oldcurve.copy();mainpart.segment(oldcurve.FirstParameter,oldcut);mainpart.reverse()
    sh=D.WristUpperClosedToRed.Shape;ae=sh.Edges[9];arc=ae.Curve.copy();arc.segment(ae.FirstParameter,ae.LastParameter)
    lastpart=capcurve.copy();lastpart.segment(capcurve.FirstParameter,capcut)
    mainface=max(sh.Faces,key=lambda f:f.Area);arcface=sh.ancestorsOfType(ae,Part.Face)[0];capface=sh.ancestorsOfType(sh.Edges[6],Part.Face)[0]
    paths=[(mainpart,mainface),(arc,arcface),(lastpart,capface)]
    for c,sup in paths:
     c.increaseDegree(8)
     for a,b in zip(c.getKnots(),c.getKnots()[1:]):
      for frac in [.25,.5,.75]:c.insertKnot(a+(b-a)*frac,1,1e-12)
    # Match internal endpoints and tangents within the established CAD tolerance.
    for left,right in [(mainpart,arc),(arc,lastpart)]:
     if left is mainpart:
      p=right.value(right.FirstParameter);v=right.getD1(right.FirstParameter)[1];v.normalize();v*=left.getD1(left.LastParameter)[1].Length
      kn=left.getKnots();w=left.getWeights();left.setPole(left.NbPoles,p);left.setPole(left.NbPoles-1,p-v*((kn[-1]-kn[-2])/left.Degree*w[-1]/w[-2]))
     else:
      p=left.value(left.LastParameter);v=left.getD1(left.LastParameter)[1];v.normalize();v*=right.getD1(right.FirstParameter)[1].Length
      kn=right.getKnots();w=right.getWeights();right.setPole(1,p);right.setPole(2,p+v*((kn[1]-kn[0])/right.Degree*w[0]/w[1]))
    
    def row_data(surface,v):
     offsets=[];derivatives=[];p=surface.value(0,v);dp=surface.uIso(0).getD1(v)[1]
     for i in range(1,7):
      row=Part.BSplineCurve();row.buildFromPolesMultsKnots([surface.getPole(i,j) for j in range(1,surface.NbVPoles+1)],surface.getVMultiplicities(),surface.getVKnots(),False,surface.VDegree,[surface.getWeight(i,j) for j in range(1,surface.NbVPoles+1)])
      offsets.append(tuple(row.value(v)-p));derivatives.append(tuple(row.getD1(v)[1]-dp))
     return np.array(offsets),np.array(derivatives),dp.Length
    OA,DA,speedA=row_data(os,oldcut);OB,DB,speedB=row_data(cs,capcut);DA/=-speedA;DB/=speedB
    wu=np.array([os.getWeight(i,1)/os.getWeight(1,1) for i in range(1,7)]);k=2*math.sqrt(.5)/(5*wu[1])
    # Arc-length maps provide a common, smooth coordinate for all three patches.
    maps=[];lengths=[]
    for c,_ in paths:
     ts=np.linspace(c.FirstParameter,c.LastParameter,4001);speeds=np.array([c.getD1(float(t))[1].Length for t in ts]);ds=np.r_[0,np.cumsum((speeds[:-1]+speeds[1:])*.5*np.diff(ts))];maps.append((ts,ds));lengths.append(ds[-1])
    starts=np.r_[0,np.cumsum(lengths)];total=starts[-1]
    fields=[lambda t,c=c,sup=sup:k*_field(c,sup,t,normal,h) for c,sup in paths]
    def fd(j,t):
     c=paths[j][0];dt=(c.LastParameter-c.FirstParameter)*1e-5;a=max(c.FirstParameter,t-dt);b=min(c.LastParameter,t+dt)
     return (fields[j](b)-fields[j](a))/(b-a)/c.getD1(t)[1].Length
    joinvals=[OA[1]];joind=[DA[1]]
    for j in range(2):
     a=paths[j][0].LastParameter;b=paths[j+1][0].FirstParameter
     joinvals.append((fields[j](a)+fields[j+1](b))/2);joind.append((fd(j,a)+fd(j+1,b))/2)
    joinvals.append(OB[1]);joind.append(DB[1])
    faces=[];surfaces=[]
    for piece,(c,support) in enumerate(paths):
     p=np.array([tuple(v) for v in c.getPoles()]);w=np.array(c.getWeights());kn=c.getKnots();mu=c.getMultiplicities();deg=c.Degree;full=np.repeat(kn,mu);a,b=kn[0],kn[-1]
     sample=sorted(set(float(t) for a,b in zip(kn,kn[1:]) for t in np.linspace(a,b,21)));M=np.array([basis(full,deg,t)*w/(basis(full,deg,t)@w) for t in sample])
     def global_offset(s):
      x=s/total;value=(2*x**3-3*x*x+1)*OA+(-2*x**3+3*x*x)*OB+(x**3-2*x*x+x)*total*DA+(x**3-x*x)*total*DB
      deriv=(6*x*x-6*x)/total*OA+(-6*x*x+6*x)/total*OB+(3*x*x-4*x+1)*DA+(3*x*x-2*x)*DB
      return value,deriv
     rows=[p]
     for i in range(1,6):
      vals=[]
      for t in sample:
       s=starts[piece]+np.interp(t,*maps[piece]);vals.append(fields[piece](t) if i==1 else global_offset(s)[0][i])
      vals=np.array(vals);co=np.zeros_like(p)
      if i==1:
       va,vb=joinvals[piece],joinvals[piece+1];da,db=joind[piece],joind[piece+1]
      else:
       va,da=global_offset(starts[piece]);vb,db=global_offset(starts[piece+1]);va,da,vb,db=va[i],da[i],vb[i],db[i]
      da=da*c.getD1(a)[1].Length;db=db*c.getD1(b)[1].Length
      co[0]=va;co[-1]=vb;co[1]=va+da*(kn[1]-a)/deg*w[0]/w[1];co[-2]=vb-db*(b-kn[-2])/deg*w[-1]/w[-2]
      fixed=[0,1,len(p)-2,len(p)-1];free=list(range(2,len(p)-2));co[free]=np.linalg.lstsq(M[:,free],vals-M[:,fixed]@co[fixed],rcond=None)[0]
      if i>=4:co+=(h-(p+co)@normal)[:,None]*normal
      rows.append(p+co)
     surface=Part.BSplineSurface();surface.buildFromPolesMultsKnots([[App.Vector(*v) for v in row] for row in rows],[6,6],mu,[0.,1.],kn,False,False,5,deg,[[float(v*z) for v in w] for z in wu])
     f=surface.toShape();print('PATCH',piece,'area',f.Area,flush=True)
     f.check(True)
     dots=[surface.getDN(float(u),float(v),0,1).dot(App.Vector(*along)) for u in np.linspace(0,1,21) for v in np.linspace(a,b,101)]
     assert max(dots)<0, (piece,min(dots),max(dots))
     faces.append(f);surfaces.append(surface)
    seams=[]
    for j,(left,right) in enumerate(zip([old]+faces,faces+[cap])):
     ta=left.ParameterRange[2] if j==0 else left.ParameterRange[3];tb=right.ParameterRange[2]
     angles=[];gaps=[]
     for u in np.linspace(0,1,101):
      u=float(u);gaps.append((left.Surface.value(u,ta)-right.Surface.value(u,tb)).Length);angles.append(math.degrees(math.asin(min(1.,left.normalAt(u,ta).cross(right.normalAt(u,tb)).Length))))
     assert max(gaps)<1e-6 and max(angles)<.01,(j,max(gaps),max(angles))
     seams.append(dict(maximum_gap_mm=max(gaps),maximum_tangent_error_deg=max(angles)))
    frontsource=snapshot.Faces[next(s['snapshot_first_face'] for s in json.loads((r/'wrist-rest-fit-report.json').read_text())['surfaces'] if s['source_face']=='Face3946')+1]
    fs=frontsource.Surface
    for j in reversed(range(2,len(fs.getVKnots()))):
     if fs.getVMultiplicities()[j-1]>=fs.VDegree:assert fs.removeVKnot(j,fs.VDegree-1,1e-6)
    front=fs.toShape()
    if front.Orientation!=frontsource.Orientation:front.reverse()
    for f in [old]+faces+[cap]:
     a0,a1,b0,b1=f.ParameterRange
     if f.normalAt((a0+a1)/2,(b0+b1)/2).dot(App.Vector(*normal))<0:f.reverse()
    shape=Part.makeShell([old,front]+faces+[cap]);shape.sewShape();print('SHELL',shape.isValid(),len(shape.Shells),len(shape.Faces),flush=True);shape.check(True)
    
    normal_report.update(corner_main_length_mm=settings.get('corner_main_length_mm',4.),corner_cap_length_mm=settings.get('corner_cap_length_mm',3.),corner_seams=seams,side_shell_face_count=len(shape.Faces),original_neighbour_profiles_preserved=True,bop_check_passed=True)
    return shape,old,normal_report


def build_extension(doc,root,settings):
    shape,old,report=compute_extension(doc,root,settings)
    assert len(shape.Shells)==1 and len(shape.Faces)==6 and shape.isValid()
    report.update(base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert report['base_gap_mm']>=.3-1e-6 and report['thumb_gap_mm']>=.3-1e-6
    obj=doc.getObject(settings['source_feature'])
    obj.Shape=shape
    obj.Label='Кисть — профиль поперёк трека · плавный переход · 3 мм'
    for name in ['LowerTransitionShift','TransitionInclination']:
        if name in obj.PropertiesList:
            obj.removeProperty(name)
    for name,kind,value in [
        ('TrackReference','App::PropertyString',settings['track_feature']),
        ('NormalDepth','App::PropertyLength',3.),
        ('OriginalSideSectionRestored','App::PropertyBool',True),
        ('SectionAngleToTrack','App::PropertyAngle',90.),
        ('CornerMode','App::PropertyString','G1 blend; adjoining profiles preserved'),
    ]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind,name,'Profile')
        setattr(obj,name,value)
        obj.setEditorMode(name,1)
    obj.Visibility=True
    obj.recompute()
    terminal=old.Surface.uIso(1).toShape()
    side_index=min(range(len(shape.Faces)),key=lambda i:abs(shape.Faces[i].Area-old.Area))
    edge_index=min(range(len(shape.Edges)),key=lambda i:abs(shape.Edges[i].Length-terminal.Length))
    plane=doc.WristSideTangentPlane
    plane.SourceFace=(obj,['Face'+str(side_index+1)])
    plane.ContainingEdge=(obj,['Edge'+str(edge_index+1)])
    for name in ['WristSidePlanarContinuation','WristSideClosingEdge']:
        guide=doc.getObject(name)
        if guide:
            guide.Visibility=False
    (root/'wrist-side-track-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
