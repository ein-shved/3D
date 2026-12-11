"""Remove the transverse wrist fillet by continuing its native neighbours.

The two front spline patches are joined above the former cutout opening.
Existing cutout walls are retrimmed to the front, not extended to the main
support. A closed cylinder section is traversed on its original short side.
"""
import FreeCAD as App
import Part
import json
import math
import numpy as np
from wrist_surface_extrapolation import extend_uv
from wrist_skin_cleanup import merge_side_surfaces, extend_front_to_green, clean_main_border, continue_side_to_front, trim_front_at_side
from wrist_lower_perimeter import compute_lower_perimeter


def compute_junction(D,r,settings):
    fit=json.loads((r/'wrist-rest-fit-report.json').read_text())
    snapshot=Part.read(str(r/fit['snapshot']))
    entries={entry['source_face']:entry for entry in fit['surfaces']}
    def baseline(name):
        return snapshot.Faces[entries[name]['snapshot_first_face']]
    M=baseline('Face2198')
    F={2208:D.WristSideUpperRedTrim.Shape.Faces[0]}
    F.update({key:baseline('Face'+str(key)) for key in [3931,3924,3939,3928]})
    support={}
    a,b,c,d=M.ParameterRange
    s=M.Surface.copy();s.segment(a-.005,b+.005,c-.005,d+.005)
    support['M']=s.toShape()
    for key,f in F.items():
        s=f.Surface;typ=type(s).__name__;a,b,c,d=f.ParameterRange
        if typ=='BSplineSurface':
            x0,x1,y0,y1=s.bounds()
            s=extend_uv(s,umin=x0-.04,umax=x1+.04,vmin=y0-.15,vmax=y1+.15)
            support[key]=s.toShape()
        else:
            support[key]=s.toShape(a-.4 if typ=='Cylinder' else a-20,
                                  b+.4 if typ=='Cylinder' else b+20,c-20,d+20)
    # The front loft has two native patches. Restore their upper bridge over the
    # old rounded band; the cutout walls terminate on the front, not on the main.
    def plane_at_x(x):
     p=[App.Vector(x,y,z) for y,z in [(-100,-100),(200,-100),(200,200),(-100,200)]]
     return Part.Face(Part.makePolygon(p+[p[0]]))
    def points_intersection(a,b,near=None):
     pts=[v.Point for v in a.section(b).Vertexes]
     assert pts,('no crossing',a.BoundBox,b.BoundBox)
     return min(pts,key=lambda p:(p-near).Length) if near else pts[0]
    def sec(a,b):return support[a].section(support[b])
    def curve_part(shape,p,q,label):
     candidates=[]
     for edge in shape.Edges:
      try:
       ca,cb=edge.Curve.parameter(p),edge.Curve.parameter(q)
       err=(edge.Curve.value(ca)-p).Length+(edge.Curve.value(cb)-q).Length
       low,high=sorted([ca,cb])
       if low<edge.FirstParameter-1e-6 or high>edge.LastParameter+1e-6:err+=100
       candidates.append((err,edge,ca,cb))
      except Exception:pass
     assert candidates,label
     err,e,a,b=min(candidates,key=lambda item:item[0]);assert err<.006,(label,err,p,q)
     cc=e.Curve.copy()
     if type(cc).__name__=='BSplineCurve':
      cc.segment(min(a,b),max(a,b))
      if cc.Degree==1:
       fitted=Part.BSplineCurve();fitted.approximate(Points=cc.getPoles(),DegMin=3,DegMax=8,Tolerance=.00001,Continuity='C2');cc=fitted
      for kk in reversed(range(2,len(cc.getKnots()))):
       if cc.getMultiplicities()[kk-1]>=cc.Degree:
        assert any(cc.removeKnot(kk,cc.Degree-1,tol) for tol in [1e-8,1e-7,1e-6,.00001,.0001]),('C0 section',label,kk)
      edge=cc.toShape()
     else:edge=cc.toShape(min(a,b),max(a,b))
     if a>b:edge.reverse()
     edge.fixTolerance(.001)
     return edge
    # Reconstruct the native planar left side of the main surface.
    left=M.Edges[3];pts=np.array([tuple(p) for p in left.discretize(Number=301)]);_,_,vv=np.linalg.svd(pts-pts.mean(axis=0),full_matrices=False);ln=App.Vector(*vv[-1]);origin=App.Vector(*pts.mean(axis=0));lu=App.Vector(0,1,0);lu-=ln*lu.dot(ln);lu.normalize();lv=ln.cross(lu);corners=[origin+lu*x+lv*y for x,y in [(-200,-200),(200,-200),(200,200),(-200,200)]];support['Left']=Part.Face(Part.makePolygon(corners+[corners[0]]));support['Div']=plane_at_x(settings.get('front_patch_divider_x_mm',43.))
    support['Red']=D.WristParallelRedPlane.Shape.Faces[0]
    sharpLeft=sec('M',2208);sharpMid=sec('M',3939)
    PL=points_intersection(sharpLeft,support['Red'],App.Vector(4,81,26));PR=points_intersection(sharpMid,support[3928],App.Vector(104,85,41));SL=points_intersection(sharpLeft,support['Div']);SR=points_intersection(sharpMid,support['Div'])
    pfl=sec(2208,3931);pfm=sec(3939,3931);DL=points_intersection(pfl,support['Div']);DR=points_intersection(pfm,support['Div'])
    pface=F[3931];generator=pface.Edges[2];gp=generator.Vertexes[0].Point;gq=generator.Vertexes[-1].Point;gd=gq-gp;gd.normalize();assert abs((gq-gp).Length-generator.Length)<1e-7
    line=Part.makeLine(gp-gd*100,gq+gd*100);PC=points_intersection(line,support[3939],gq)
    # section-derived edges shared by the new faces
    edges={}
    edges['sharpL']=curve_part(sharpLeft,PL,SL,'sharpL');edges['sharpR']=curve_part(sharpMid,SR,PR,'sharpR')
    leftOld=M.Edges[3].Vertexes[0].Point;rightOld=App.Vector(104.340614913234,84.8002604152915,40.6161572127927)
    # Continue the main side tangentially to the front's existing cutting
    # plane. Its offset from the old side plane is only eight micrometres.
    # This avoids a separate connector and the resulting false corner below.
    uv0=App.Base.Vector2d(*support['M'].Surface.parameter(leftOld))
    uv1=App.Base.Vector2d(*support['M'].Surface.parameter(PL))
    pc,pa,pb=M.curveOnSurface(M.Edges[3])
    da,db=pc.value(pa)-uv0,pc.value(pb)-uv0
    t=pa if math.hypot(da.x,da.y)<math.hypot(db.x,db.y) else pb
    tangent=pc.tangent(t)
    delta=uv1-uv0
    if tangent.x*delta.x+tangent.y*delta.y<0:tangent=-tangent
    chord=math.hypot(delta.x,delta.y)
    pc=Part.Geom2d.BSplineCurve2d()
    pc.buildFromPolesMultsKnots([uv0,uv0+tangent*(chord/3),
                                uv1-tangent*(chord/3),uv1],
                               [4,4],[0.,1.],False,3)
    edges['mainL']=pc.toShape(support['M'].Surface)
    edges['mainR']=curve_part(sec('M',3928),rightOld,PR,'mainR')
    cap=F[2208];mid=F[3939]
    Pold=App.Vector(34.14517738761615,80.98289570248413,30.126532135240673);Bleft=App.Vector(4.242490340967343,80.92987964623046,25.31318955902043)
    # One continuous intersection replaces both the old border and the short
    # UV-line connector; the latter bent laterally despite its small size.
    front_end=App.Vector(5.808079370543781,101.81117657287413,16.551401938009448)
    edges['frontL']=curve_part(sec(2208,'Red'),front_end,PL,'frontL')
    edges['divL']=curve_part(sec(2208,'Div'),SL,DL,'divL');edges['divR']=curve_part(sec(3939,'Div'),SR,DR,'divR')
    edges['planeL']=curve_part(pfl,Pold,DL,'planeL');edges['planeR']=curve_part(pfm,DR,PC,'planeR')
    CB=App.Vector(49.800475870935,82.2875935210342,29.94804500236)
    fullcyl=F[3924].Surface.toShape(0,2*math.pi,F[3924].ParameterRange[2]-100,F[3924].ParameterRange[3]+100)
    cfs=support[3939].section(fullcyl)
    longedge=max(cfs.Edges,key=lambda e:e.Length);shortedge=min(cfs.Edges,key=lambda e:e.Length)
    # Select the short route across the native cylinder seam, not the opposite
    # side of the closed section loop.
    head=curve_part(Part.makeCompound([longedge]),PC,longedge.valueAt(longedge.FirstParameter),'cylinderHead')
    midarc=curve_part(Part.makeCompound([shortedge]),shortedge.valueAt(shortedge.LastParameter),shortedge.valueAt(shortedge.FirstParameter),'cylinderMiddle')
    tail=curve_part(Part.makeCompound([longedge]),longedge.valueAt(longedge.LastParameter),CB,'cylinderTail')
    pathpts=[]
    for ee,begin in [(head,PC),(midarc,head.valueAt(head.FirstParameter)),(tail,CB)]:
     pp=ee.discretize(Number=151)
     if pathpts and (pp[0]-pathpts[-1]).Length>(pp[-1]-pathpts[-1]).Length:pp=list(reversed(pp))
     elif not pathpts and (pp[0]-PC).Length>(pp[-1]-PC).Length:pp=list(reversed(pp))
     pathpts.extend(pp if not pathpts else pp[1:])
    cc=Part.BSplineCurve();cc.approximate(Points=pathpts,DegMin=3,DegMax=8,Tolerance=.00001,Continuity='C2');edges['cylinderFront']=cc.toShape()
    
    PB=App.Vector(50.7722251779204,69.6695998935162,22.3892034615293);edges['generator']=Part.makeLine(PB,PC)
    MB=App.Vector(102.71395269188599,85.22245014225979,40.02231345256555);edges['frontR']=curve_part(sec(3939,3928),MB,PR,'frontR')
    # Rebuild with the original fixed boundaries plus only the replacement edges.
    def build_face(key,omit,extra):
     original=M if key=='M' else F[key]
     wireedges=[]
     for i,e in enumerate(original.Edges,1):
      if i in omit:continue
      pc,aa,bb=original.curveOnSurface(e)
      if type(pc).__name__ in ['Line2d','Line2dSegment']:
       cc=Part.Geom2d.BSplineCurve2d();cc.buildFromPolesMultsKnots([pc.value(aa),pc.value(bb)],[2,2],[aa,bb],False,1);pc=cc
      elif hasattr(pc,'segment'):pc=pc.copy();pc.segment(aa,bb)
      else:pc=pc.toBSpline(aa,bb)
      fresh=pc.toShape(support[key].Surface)
      if fresh.Orientation!=e.Orientation:fresh.reverse()
      wireedges.append(fresh)
     wireedges += [edges[k].copy() for k in extra]
     for e in wireedges:e.fixTolerance(.005)
     for e in wireedges:
      if e.Orientation=='Reversed':e.reverse()
     ordered=[wireedges.pop(0)];tip=ordered[-1].valueAt(ordered[-1].LastParameter)
     while wireedges:
      dist,j,rev=min(((tip-e.valueAt(e.LastParameter if rev else e.FirstParameter)).Length,j,rev) for j,e in enumerate(wireedges) for rev in [False,True])
      assert dist<.006,('wire disconnected',key,dist,tip)
      e=wireedges.pop(j)
      tip=e.valueAt(e.FirstParameter if rev else e.LastParameter)
      if rev:e.reverse()
      ordered.append(e)
     wire=Part.Wire(ordered);assert wire.isClosed()
     face=Part.Face(support[key].Surface,wire);face.fix(.001,.00001,.005)
     assert face.isValid(), key
     uv=original.Surface.parameter(original.CenterOfMass)
     if face.normalAt(*uv).dot(original.normalAt(*uv))<0:face.reverse()
     face.check(True)
     return face
    new={}
    new['M']=build_face('M',[5],['mainL','sharpL','sharpR','mainR'])
    new[2208]=build_face(2208,[5,6,7],['frontL','sharpL','divL','planeL'])
    new[3939]=build_face(3939,[6,7,8,9],['cylinderFront','planeR','divR','sharpR','frontR'])
    new[3931]=build_face(3931,[2,3],['planeL','planeR','generator'])
    new[3924]=build_face(3924,[1,2,6],['cylinderFront','generator'])
    # Find the right wall's former cross-fillet boundary.
    right=F[3928];omit=[i for i,e in enumerate(right.Edges,1) if abs(e.Length-1.8271175909163413)<.01]
    new[3928]=build_face(3928,omit,['mainR','frontR'])
    return new,edges,fit,snapshot


def side_to_sharp(snapshot,fit,guide_edge,refine=False):
    entry=next(v for v in fit['surfaces'] if v['source_face']=='Face3946')
    original,front=snapshot.Faces[entry['snapshot_first_face']:entry['snapshot_first_face']+2]
    profile=original.Surface.vIso(original.ParameterRange[2])
    guide=guide_edge.Curve.copy()
    guide.segment(guide_edge.FirstParameter,guide_edge.LastParameter)
    anchor=profile.value(profile.FirstParameter)
    if (guide.value(guide.FirstParameter)-anchor).Length>(guide.value(guide.LastParameter)-anchor).Length:
        guide.reverse()
    guide.translate(anchor-guide.value(guide.FirstParameter))
    rows=[[p+o-anchor for p in guide.getPoles()] for o in profile.getPoles()]
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(
        rows,profile.getMultiplicities(),guide.getMultiplicities(),
        profile.getKnots(),guide.getKnots(),False,False,profile.Degree,guide.Degree,
        [[u*v for v in guide.getWeights()] for u in profile.getWeights()])
    side=surface.toShape()
    if side.normalAt(.5,(guide.FirstParameter+guide.LastParameter)/2).x>0:
        side.reverse()
    fs=front.Surface
    for i in reversed(range(2,len(fs.getVKnots()))):
        if fs.getVMultiplicities()[i-1]>=fs.VDegree:
            assert fs.removeVKnot(i,fs.VDegree-1,1e-6)
    clean=fs.toShape()
    if clean.Orientation!=front.Orientation:
        clean.reverse()
    result=Part.makeShell([original,clean,side])
    result.sewShape()
    result.check(True)
    if refine:
        result=merge_side_surfaces(result)
    return result,guide.value(guide.LastParameter),original


def build_junction(doc,root,settings):
    new,edges,fit,snapshot=compute_junction(doc,root,settings)
    tolerance=settings.get('working_tolerance_mm',.005)
    upper=new[2208].fuse(new['M'],tolerance)
    upper=Part.makeShell(upper.Faces)
    assert len(upper.Faces)==2 and len(upper.Shells)==1
    upper.check(True)
    cleanup_report={}
    if settings.get('extend_front_to_green',False):
        upper,cleanup_report=extend_front_to_green(
            upper,doc.WristRestCornerAdjusted.Shape.Faces[0],
            doc.WristSideTangentPlane.Shape.Faces[0])
    elif settings.get('refine_side_seam',False):
        upper=Part.makeShell(new[2208].fuse(clean_main_border(new['M']),tolerance).Faces)
        upper.check(True)
    side,stop,original_side=side_to_sharp(snapshot,fit,edges['mainL'],
                                        settings.get('refine_side_seam',False))
    if settings.get('continue_side_to_front',False):
        assert settings.get('refine_side_seam',False) and settings.get('extend_front_to_green',False)
        side,side_report=continue_side_to_front(side,upper.Faces[0],
            doc.WristSideTangentPlane.Shape.Faces[0],settings.get('side_extension_extent_mm',8.))
        cleanup_report.update(side_report)
    if settings.get('trim_front_at_side',False):
        assert settings.get('continue_side_to_front',False)
        upper,trim_report=trim_front_at_side(upper,side)
        cleanup_report.update(trim_report)
    lower_shape=None
    lower_settings=settings.get('lower_perimeter',{})
    if lower_settings.get('enabled',False):
        base=doc.getObject(lower_settings['base_feature']).Shape.getElement(lower_settings['base_face'])
        lower_shape,lower_report=compute_lower_perimeter(
            doc.WristRestFitted_Face3933.Shape.Faces[0],
            doc.WristRestRoundedLowerPatch.Shape.Faces[0],upper,side,
            doc.WristSideTangentPlane.Shape.Faces[0],base,
            lower_settings.get('bottom_offset_mm',.325))
        lower_report['base_gap_mm']=lower_shape.distToShape(doc.Body.Shape)[0]
        assert lower_report['base_gap_mm']>=.3-1e-6
        cleanup_report['lower_perimeter']=lower_report
    critical=upper
    for key in [3939,3931,3924,3928]:
        critical=critical.fuse(new[key],tolerance)
    critical=Part.makeShell(critical.Faces)
    assert len(critical.Faces)==6 and len(critical.Shells)==1
    critical.check(True)
    base_gap=critical.distToShape(doc.Body.Shape)[0]
    thumb_gap=critical.distToShape(doc.ThumbBody.Shape)[0]
    assert min(base_gap,thumb_gap)>=.3-1e-6
    sharp_refs=[edges['sharpL'],edges['sharpR']]
    indices=[]
    for reference in sharp_refs:
        index=min(range(len(upper.Edges)),key=lambda i:abs(upper.Edges[i].Length-reference.Length)+
                  (upper.Edges[i].CenterOfMass-reference.CenterOfMass).Length)
        assert abs(upper.Edges[index].Length-reference.Length)<.01
        indices.append(index+1)
    angles=[]
    for key,edge in zip([2208,3939],sharp_refs):
        for p in edge.discretize(Number=101):
            a=new['M'].normalAt(*new['M'].Surface.parameter(p))
            b=new[key].normalAt(*new[key].Surface.parameter(p))
            angles.append(math.degrees(math.acos(min(1.,abs(a.dot(b))))))
    report=dict(method='native-surface continuation and retrimming; transverse fillet removed',
                fillet_source='WristRestFitted_Face3940',fillet_in_active_skin=False,
                upper_face_count=2,connected_critical_face_count=6,
                sharp_edge_indices=indices,sharp_crease_length_mm=sum(e.Length for e in sharp_refs),
                minimum_plane_angle_deg=min(angles),maximum_plane_angle_deg=max(angles),
                front_border_continuity=edges['frontL'].Curve.Continuity,
                former_corner_connector_removed=True,base_gap_mm=base_gap,thumb_gap_mm=thumb_gap,
                working_tolerance_mm=tolerance,bop_check_passed=True,
                rebuilt_neighbours=['Face3939','Face3931','Face3924','Face3928'])
    report.update(cleanup_report)
    report['side_seam_refined']=settings.get('refine_side_seam',False)
    report['front_extended_to_green']=settings.get('extend_front_to_green',False)
    obj=doc.WristUpperClosedToRed
    appearance=None
    if App.GuiUp:
        appearance=[obj.ViewObject.ShapeAppearance[0],
                    doc.WristRestFittedUpperSurface.ViewObject.ShapeAppearance[0]]
    obj.Shape=upper
    obj.Label='Кисть — острый стык опоры и фигурной поверхности'
    for name,kind,value in [('SharpJunction','App::PropertyBool',True),
                             ('SharpCreaseLength','App::PropertyLength',report['sharp_crease_length_mm'])]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind,name,'Junction')
        setattr(obj,name,value)
        obj.setEditorMode(name,1)
    obj.Visibility=True
    obj.recompute()
    if appearance:
        obj.ViewObject.ShapeAppearance=appearance
    for key in [3939,3931,3924,3928]:
        neighbour=doc.getObject('WristRestFitted_Face'+str(key))
        neighbour.Shape=new[key]
        neighbour.Label='Кисть — Face'+str(key)+' · острый стык'
        neighbour.recompute()
    side_obj=doc.WristRestFitted_Face3946
    side_appearance=list(side_obj.ViewObject.ShapeAppearance) if App.GuiUp else None
    side_obj.Shape=side
    side_obj.Label='Кисть — единая боковая поверхность' if settings.get('refine_side_seam',False) else 'Кисть — боковой профиль доведён до острого стыка'
    if side_appearance:
        side_obj.ViewObject.ShapeAppearance=side_appearance
    if 'ProfileStopPoint' in side_obj.PropertiesList:
        side_obj.ProfileStopPoint=stop
    side_obj.recompute()
    terminal=(side.Faces[0] if settings.get('refine_side_seam',False) else original_side).Surface.uIso(1).toShape()
    idx=min(range(len(side.Edges)),key=lambda i:abs(side.Edges[i].Length-terminal.Length)+
            (side.Edges[i].CenterOfMass-terminal.CenterOfMass).Length)
    doc.WristSideTangentPlane.SourceFace=(side_obj,['Face1'])
    doc.WristSideTangentPlane.ContainingEdge=(side_obj,['Edge'+str(idx+1)])
    doc.WristRestFittedUpperSurface.Visibility=False
    doc.WristRestFitted_Face3940.Visibility=False
    if lower_shape is not None:
        lower_obj=doc.WristLowerSideRedTrim
        lower_appearance=list(lower_obj.ViewObject.ShapeAppearance) if App.GuiUp else None
        lower_obj.Shape=lower_shape
        lower_obj.Label='Кисть — нижняя грань по периметру до боковины'
        if lower_appearance:
            lower_obj.ViewObject.ShapeAppearance=lower_appearance
        lower_obj.recompute()
    if settings.get('opposite_tangent_plane',{}).get('enabled',False):
        from wrist_tangent_plane import build_opposite_plane
        _,plane_report=build_opposite_plane(doc,root,settings['opposite_tangent_plane'])
        report['opposite_tangent_plane']=plane_report
    if settings.get('right_wall_to_plane',{}).get('enabled',False):
        from wrist_right_wall import apply_right_wall
        _,right_report=apply_right_wall(doc,root,settings['right_wall_to_plane'],
                                        upper,side,fit,snapshot)
        report['right_wall_to_plane']=right_report
    if settings.get('bottom_3mm',{}).get('enabled',False):
        from wrist_bottom_3mm import apply_bottom
        _,bottom_report=apply_bottom(doc,root)
        report['bottom_3mm']=bottom_report
    if settings.get('base_bottom_clearance',{}).get('enabled',False):
        from base_wrist_bottom_clearance import build_clearance
        _,base_report=build_clearance(doc,root,settings['base_bottom_clearance'])
        report['base_bottom_clearance']=base_report
    if settings.get('thumb_wrist_mount_shift',{}).get('enabled',False):
        from thumb_wrist_mount_shift import build_shift
        _,thumb_mount_report=build_shift(doc,root,settings['thumb_wrist_mount_shift'])
        report['thumb_wrist_mount_shift']=thumb_mount_report
    if settings.get('panel_rising_faces',{}).get('enabled',False):
        from wrist_panel_rising_faces import build_faces
        _,rising_report=build_faces(doc,root,settings['panel_rising_faces'])
        report['panel_rising_faces']=rising_report
    (root/'wrist-sharp-junction-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
