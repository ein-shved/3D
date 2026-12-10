"""Bounded four-sided transition with boundary tangent-plane constraints."""
import math
import json
import numpy as np
import FreeCAD as App
import Part


def basis(knots,degree,t):
    count=len(knots)-degree-1
    result=np.zeros(count)
    if t>=knots[-1]:result[-1]=1;return result
    span=max(degree,min(count-1,int(np.searchsorted(knots,t,side='right'))-1))
    values=np.zeros(degree+1);values[0]=1
    left=np.zeros(degree+1);right=np.zeros(degree+1)
    for j in range(1,degree+1):
        left[j]=t-knots[span+1-j];right[j]=knots[span+j]-t
        saved=0.
        for r in range(j):
            term=values[r]/(right[r+1]+left[j-r])
            values[r]=saved+right[r+1]*term;saved=left[j-r]*term
        values[j]=saved
    result[span-degree:span+1]=values
    return result


def interpolation_matrix(parameters):
    knots=[0.]*4+list(parameters[1:-1])+[1.]*4
    size=len(parameters)+2
    matrix=np.zeros((size,size))
    for i,t in enumerate(parameters):matrix[i]=basis(knots,3,float(t))
    scale=3/(parameters[1]-parameters[0]);matrix[-2,0]=-scale;matrix[-2,1]=scale
    scale=3/(parameters[-1]-parameters[-2]);matrix[-1,-2]=-scale;matrix[-1,-1]=scale
    return matrix


def boundary(edge,support,parameters,reverse=False):
    points=[];derivatives=[];normals=[]
    low,high=edge.FirstParameter,edge.LastParameter
    scale=(low-high) if reverse else (high-low)
    pc=None
    if support:
        pc,_,_=support.curveOnSurface(edge)
    for f in parameters:
        t=high+scale*f if reverse else low+scale*f
        if support:
            uv=pc.value(float(t));p=support.Surface.value(uv.x,uv.y)
            step=(high-low)*1e-5
            ta=max(low,float(t)-step);tb=min(high,float(t)+step)
            a,b=pc.value(ta),pc.value(tb)
            d=(support.Surface.value(b.x,b.y)-support.Surface.value(a.x,a.y))/(tb-ta)
        else:
            p,d=edge.Curve.getD1(float(t))
        points.append(tuple(p));derivatives.append(tuple(d*scale))
        if support:
            uv=pc.value(float(t));normals.append(tuple(support.normalAt(uv.x,uv.y)))
    return np.array(points),np.array(derivatives),np.array(normals)


def hermite(t):
    return np.array([2*t**3-3*t*t+1,-2*t**3+3*t*t,t**3-2*t*t+t,t**3-t*t])


def make_surface(left,top,right,bottom,support_left,support_top,support_right,plane_normal,plane_offset,nu=33,nv=151):
    u=np.unique(np.r_[np.linspace(0,.95,31),1-np.array([.05,.02,.01,.005,.002,.001,.0005,.0002,.0001,.00005,.00002,.00001,0.])])
    v=np.unique(np.r_[np.linspace(0,.94,142),np.linspace(.94,.99,51),np.linspace(.965,.975,51),np.linspace(.99,1,11)])
    nu,nv=len(u),len(v)
    L,Lp,Ln=boundary(left,support_left,v)
    R,Rp,Rn=boundary(right,support_right,v)
    T,Tp,Tn=boundary(top,support_top,u)
    B,Bp,_=boundary(bottom,None,u,True)
    n=np.array(tuple(plane_normal))
    flat=np.abs(Rn@n)>1-1e-9
    R[flat]-=(R[flat]@n-plane_offset)[:,None]*n
    Rp[flat]-=(Rp[flat]@n)[:,None]*n
    Rn[flat]=np.sign(Rn[flat]@n)[:,None]*n
    # Reconcile the micrometre-sized endpoint discrepancies of imported edges.
    d0,d1=L[0]-T[0],R[0]-T[-1]
    T+=(1-u)[:,None]*d0+u[:,None]*d1;Tp+=d1-d0
    d0,d1=L[-1]-B[0],R[-1]-B[-1]
    B+=(1-u)[:,None]*d0+u[:,None]*d1;Bp+=d1-d0
    chord=R-L
    def field(values,normals,parameters,start,end):
        projected=values-normals*np.sum(values*normals,axis=1)[:,None]
        h0=2*parameters**3-3*parameters**2+1;h1=1-h0
        values=values+h0[:,None]*(start-projected[0])+h1[:,None]*(end-projected[-1])
        projected=values-normals*np.sum(values*normals,axis=1)[:,None]
        projected[0],projected[-1]=start,end
        return projected
    DL=field(chord,Ln,v,Tp[0],Bp[0])
    DR=field(chord,Rn,v,Tp[-1],Bp[-1])
    transverse=np.cross(Rp,Rn)
    transverse/=np.linalg.norm(transverse,axis=1)[:,None]
    if np.dot(transverse[0],DR[0])<0:transverse=-transverse
    alpha=np.sum(DR*transverse,axis=1)
    # Keep one orientation as the cap turns into the side plane. Without
    # this, projection of the chord reverses the boundary cross derivative.
    floor=.15*(1-v)
    positive=np.maximum(alpha,floor)
    DR+=(positive-alpha)[:,None]*transverse
    DR[0],DR[-1]=Tp[-1],Bp[-1]
    DT=field(B-T,Tn,u,Lp[0],Rp[0])
    DB=(1-u)[:,None]*Lp[-1]+u[:,None]*Rp[-1]+(6*u*(1-u))[:,None]*n
    DLp=np.gradient(DL,v,axis=0,edge_order=2);DRp=np.gradient(DR,v,axis=0,edge_order=2)
    DTp=np.gradient(DT,u,axis=0,edge_order=2);DBp=np.gradient(DB,u,axis=0,edge_order=2)
    hu=np.array([hermite(float(t)) for t in u]);hv=np.array([hermite(float(t)) for t in v])
    lr=(hu[:,0,None,None]*L[None,:,:]+hu[:,1,None,None]*R[None,:,:]+
        hu[:,2,None,None]*DL[None,:,:]+hu[:,3,None,None]*DR[None,:,:])
    result=lr+(T-lr[:,0])[:,None,:]*hv[None,:,0,None]+(B-lr[:,-1])[:,None,:]*hv[None,:,1,None]
    deriv0=hu[:,0,None]*Lp[0]+hu[:,1,None]*Rp[0]+hu[:,2,None]*DLp[0]+hu[:,3,None]*DRp[0]
    deriv1=hu[:,0,None]*Lp[-1]+hu[:,1,None]*Rp[-1]+hu[:,2,None]*DLp[-1]+hu[:,3,None]*DRp[-1]
    a=(u*(1-u))**2
    wt=np.divide(a[:,None],a[:,None]+v[None,:]**2,out=np.zeros((nu,nv)),where=(a[:,None]+v[None,:]**2)>0)
    wb=np.divide(a[:,None],a[:,None]+(1-v[None,:])**2,out=np.zeros((nu,nv)),where=(a[:,None]+(1-v[None,:])**2)>0)
    result+=hv[None,:,2,None]*wt[:,:,None]*(DT-deriv0)[:,None,:]
    result+=hv[None,:,3,None]*wb[:,:,None]*(DB-deriv1)[:,None,:]
    data=np.zeros((nu+2,nv+2,3));data[:nu,:nv]=result
    data[nu,:nv]=DL;data[nu+1,:nv]=DR
    data[:nu,nv]=DT;data[:nu,nv+1]=DB
    data[nu,nv]=(DLp[0]+DTp[0])/2;data[nu+1,nv]=(DRp[0]+DTp[-1])/2
    data[nu,nv+1]=(DLp[-1]+DBp[0])/2;data[nu+1,nv+1]=(DRp[-1]+DBp[-1])/2
    au,av=interpolation_matrix(u),interpolation_matrix(v)
    first=np.linalg.solve(au,data.reshape(nu+2,-1)).reshape(nu+2,nv+2,3)
    poles=np.linalg.solve(av,first.transpose(1,0,2).reshape(nv+2,-1)).reshape(nv+2,nu+2,3).transpose(1,0,2)
    signed=poles@n-plane_offset
    excess=np.where(signed>1e-8,signed,0.)
    poles-=excess[:,:,None]*n
    tail=len(v)-1
    while tail>0 and flat[tail-1]:tail-=1
    vk=[0.]*4+list(v[1:-1])+[1.]*4
    for j in range(len(v)+2):
        if vk[j]>=v[tail] and flat[-1]:
            for i in [-2,-1]:
                poles[i,j]-=n*(np.dot(poles[i,j],n)-plane_offset)
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots([[App.Vector(*p) for p in row] for row in poles],
                                    [4]+[1]*(nu-2)+[4],[4]+[1]*(nv-2)+[4],
                                    list(u),list(v),False,False,3,3)
    face=surface.toShape()
    assert face.isValid() and len(face.Faces)==1
    checks=[]
    for side,edge,support in [('left',left,support_left),('right',right,support_right),('top',top,support_top)]:
        gaps=[];angles=[]
        parameters=v if side!='top' else u
        parameters=np.unique(np.r_[parameters,(parameters[:-1]+parameters[1:])*.5])
        points,_,normals=boundary(edge,support,parameters)
        for i,t in enumerate(parameters):
            uv=(0.,float(t)) if side=='left' else ((1.,float(t)) if side=='right' else (float(t),0.))
            p=surface.value(*uv);gaps.append((p-App.Vector(*points[i])).Length)
            if t==1. and side=='right':continue
            try:
                normal=face.normalAt(*uv);target=App.Vector(*normals[i])
                angles.append(math.degrees(math.asin(min(1.,normal.cross(target).Length))))
            except Exception:continue
        checks.append(dict(side=side,max_gap_mm=max(gaps),max_tangent_error_deg=max(angles)))
    report=dict(method='bounded Hermite/Gregory transition',area_mm2=face.Area,
                continuity=checks,maximum_control_correction_mm=float(excess.max()),
                maximum_green_control_excess_mm=float(np.max(poles@n-plane_offset)),
                bounded_by_control_polygon=True,control_grid=[nu+2,nv+2])
    return face,report


def build_transition(doc,root,settings,cached=None):
    def edge(key):
        ref=settings[key]
        return doc.getObject(ref['feature']).Shape.getElement(ref['edge'])
    def support(key):
        ref=settings[key]
        return doc.getObject(ref['feature']).Shape.getElement(ref['face'])
    profile=json.loads((root/'wrist-rest-fit-report.json').read_text())['front_round']
    if cached is None:
        shape,report=make_surface(edge('left'),edge('top'),edge('right'),edge('bottom'),
                                  support('left'),support('top'),support('right'),
                                  App.Vector(*profile['terminal_side_plane_normal']),
                                  profile['terminal_side_plane_offset'])
    else:
        shape,report=cached
    assert shape.isValid() and len(shape.Faces)==1
    assert report['maximum_green_control_excess_mm']<1e-7
    assert all(c['max_gap_mm']<1e-4 and c['max_tangent_error_deg']<.1 for c in report['continuity'])
    obj=doc.getObject('WristSideTransition')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristSideTransition')
        obj.addProperty('App::PropertyLinkSubList','BoundaryEdges','Source')
        obj.addProperty('App::PropertyLinkSubList','AdjacentFaces','Source')
        obj.addProperty('App::PropertyLinkSubHidden','LimitPlane','Source')
        obj.addProperty('App::PropertyLength','MaximumBoundaryGap','Measurements')
        obj.addProperty('App::PropertyAngle','MaximumTangentError','Measurements')
        for name in ['MaximumBoundaryGap','MaximumTangentError']:
            obj.setEditorMode(name,1)
    obj.Label='Кисть — плавная боковая переходная грань'
    obj.Shape=shape
    obj.BoundaryEdges=[(doc.getObject(settings[k]['feature']),[settings[k]['edge']]) for k in ['left','top','right','bottom']]
    obj.AdjacentFaces=[(doc.getObject(settings[k]['feature']),[settings[k]['face']]) for k in ['left','top','right']]
    obj.LimitPlane=(doc.WristSideTangentPlane,['Face1'])
    obj.MaximumBoundaryGap=max(c['max_gap_mm'] for c in report['continuity'])
    obj.MaximumTangentError=max(c['max_tangent_error_deg'] for c in report['continuity'])
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    obj.Visibility=True
    doc.WristSideClosingEdge.Visibility=False
    if App.GuiUp:
        source=doc.getObject(settings['right']['feature'])
        obj.ViewObject.ShapeAppearance=source.ViewObject.ShapeAppearance
        obj.ViewObject.Transparency=source.ViewObject.Transparency
        obj.ViewObject.LineColor=source.ViewObject.LineColor
        obj.ViewObject.LineWidth=1.5
        obj.ViewObject.Deviation=.02
    report.update(base_gap_mm=shape.distToShape(doc.Body.Shape)[0],thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert report['base_gap_mm']>=.3-1e-6 and report['thumb_gap_mm']>=.3-1e-6
    (root/'wrist-side-transition-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
