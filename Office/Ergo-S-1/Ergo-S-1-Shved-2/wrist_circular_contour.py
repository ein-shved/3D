"""Circle-based contours measured in a local physical tangent plane."""
import math
import numpy as np
import FreeCAD as App
import Part

V2=App.Base.Vector2d


def circular_join(surface,incoming,outgoing,guess,radius=None,locked_incoming=None,
                  reference_normal=None,refinements=4):
    # Project onto a physical local tangent plane, rather than treating the
    # highly anisotropic surface UV coordinates as Euclidean millimetres.
    uv=incoming.value(locked_incoming if locked_incoming is not None else guess[0])
    origin=surface.value(uv.x,uv.y)
    normal=reference_normal if reference_normal is not None else surface.normal(uv.x,uv.y)
    normal.normalize()

    def point(c,t):
        uv=c.value(float(t))
        return surface.value(uv.x,uv.y)

    initial=point(incoming,guess[0])
    other=point(outgoing,guess[1])
    xaxis=other-initial
    xaxis-=normal*xaxis.dot(normal)
    xaxis.normalize()
    yaxis=normal.cross(xaxis)
    yaxis.normalize()

    def xy(p):
        p=p-origin
        return np.array([p.dot(xaxis),p.dot(yaxis)])

    def evaluate(c,t):
        uv=c.value(float(t));d=c.tangent(float(t))
        h=1e-6
        derivative=surface.value(uv.x+h*d.x,uv.y+h*d.y)-surface.value(uv.x-h*d.x,uv.y-h*d.y)
        d=np.array([derivative.dot(xaxis),derivative.dot(yaxis)])
        d/=np.linalg.norm(d)
        return xy(point(c,t)),d

    _,di=evaluate(incoming,guess[0]);_,do=evaluate(outgoing,guess[1])
    sign=1. if np.linalg.det(np.array([di,do]))>0 else -1.

    def left(d):
        return sign*np.array([-d[1],d[0]])

    def unpack(x):
        if locked_incoming is not None:
            return locked_incoming,x[0],x[1]
        return x[0],x[1],radius

    def equation(x):
        a,b,r=unpack(x)
        pi,di=evaluate(incoming,a)
        po,do=evaluate(outgoing,b)
        return pi+r*left(di)-po-r*left(do)

    x=np.array([guess[1],guess[2]] if locked_incoming is not None else guess[:2],dtype=float)
    for iteration in range(40):
        residual=equation(x)
        if np.linalg.norm(residual)<1e-10:
            break
        jacobian=np.zeros((2,2))
        for j in range(2):
            h=max(abs(x[j])*1e-6,1e-7)
            plus=x.copy();minus=x.copy();plus[j]+=h;minus[j]-=h
            jacobian[:,j]=(equation(plus)-equation(minus))/(2*h)
        step=np.linalg.solve(jacobian,residual)
        scale=1.
        while scale>1/1024:
            trial=x-step*scale
            try:
                acceptable=np.linalg.norm(equation(trial))<np.linalg.norm(residual)
            except Exception:
                acceptable=False
            if acceptable:
                x=trial
                break
            scale*=.5
        else:
            raise RuntimeError(('Circle tangent solver stalled',x,residual))
    assert np.linalg.norm(equation(x))<1e-7,equation(x)
    ti,to,r=unpack(x)
    assert r>.1
    pi,di=evaluate(incoming,ti)
    po,do=evaluate(outgoing,to)
    center=pi+r*left(di)
    a0=math.atan2(pi[1]-center[1],pi[0]-center[0])
    a1=math.atan2(po[1]-center[1],po[0]-center[0])
    angle=(a1-a0)%(2*math.pi) if sign>0 else -((a0-a1)%(2*math.pi))
    assert abs(angle)<math.pi,angle
    start=incoming.value(ti);end=outgoing.value(to)

    def lift(target,guess_uv):
        uv=np.array([guess_uv.x,guess_uv.y],dtype=float)
        for _ in range(20):
            p=surface.value(*uv)
            residual=xy(p)-target
            if np.linalg.norm(residual)<1e-11:
                return V2(*uv)
            jacobian=np.zeros((2,2))
            for j in range(2):
                d=np.zeros(2);d[j]=1e-6
                jacobian[:,j]=(xy(surface.value(*(uv+d)))-xy(surface.value(*(uv-d))))/2e-6
            uv-=np.linalg.solve(jacobian,residual)
        assert np.linalg.norm(residual)<1e-8
        return V2(*uv)

    ts=np.linspace(0,1,301)
    points=[]
    for t in ts:
        a=a0+angle*t
        target=center+r*np.array([math.cos(a),math.sin(a)])
        points.append(lift(target,start*(1-t)+end*t))
    points[0],points[-1]=start,end
    spatial=np.array([tuple(surface.value(p.x,p.y)) for p in points])
    _,vectors=np.linalg.eigh(np.cov(spatial.T))
    fitted_normal=App.Vector(*vectors[:,0])
    if fitted_normal.dot(normal)<0:
        fitted_normal=-fitted_normal
    if refinements and fitted_normal.cross(normal).Length>1e-6:
        return circular_join(surface,incoming,outgoing,[ti,to,r],radius,locked_incoming,
                             fitted_normal,refinements-1)
    def endpoint_derivative(uv,a):
        z=np.array([uv.x,uv.y])
        jacobian=np.zeros((2,2))
        for j in range(2):
            d=np.zeros(2);d[j]=1e-6
            jacobian[:,j]=(xy(surface.value(*(z+d)))-xy(surface.value(*(z-d))))/2e-6
        return V2(*np.linalg.solve(jacobian,r*angle*np.array([-math.sin(a),math.cos(a)])))
    arc=Part.Geom2d.BSplineCurve2d()
    arc.interpolate(Points=points,Parameters=list(ts),Tolerance=1e-10)
    knots=arc.getKnots()
    arc.setPole(2,start+endpoint_derivative(start,a0)*((knots[1]-knots[0])/arc.Degree))
    arc.setPole(arc.NbPoles-1,end-endpoint_derivative(end,a0+angle)*((knots[-1]-knots[-2])/arc.Degree))
    errors=[]
    for t in np.linspace(0,1,501):
        p=point(arc,float(t))
        errors.append(abs(np.linalg.norm(xy(p)-center)-r))
    assert max(errors)<1e-5,max(errors)
    return arc,ti,to,dict(radius_mm=float(r),angle_deg=math.degrees(abs(angle)),
                         max_projected_radius_error_mm=max(errors),
                         reference_plane_normal=list(normal),reference_plane_origin=list(origin),
                         circle_center_xy=center.tolist())


def elliptic_join(surface,incoming,outgoing,ti,to,reference_normal=None,refinements=4):
    """Quarter ellipse measured in millimetres and lifted onto the native skin."""
    start=incoming.value(ti);end=outgoing.value(to)
    origin=surface.value(start.x,start.y)
    normal=reference_normal if reference_normal is not None else surface.normal(start.x,start.y)
    normal.normalize()
    xaxis=surface.value(end.x,end.y)-origin
    xaxis-=normal*xaxis.dot(normal);xaxis.normalize()
    yaxis=normal.cross(xaxis);yaxis.normalize()
    def xy(p):
        p=p-origin
        return np.array([p.dot(xaxis),p.dot(yaxis)])
    def evaluate(c,t):
        uv=c.value(t);d=c.tangent(t);step=1e-6
        dp=surface.value(uv.x+d.x*step,uv.y+d.y*step)-surface.value(uv.x-d.x*step,uv.y-d.y*step)
        tangent=np.array([dp.dot(xaxis),dp.dot(yaxis)])
        tangent/=np.linalg.norm(tangent)
        return xy(surface.value(uv.x,uv.y)),tangent
    p0,d0=evaluate(incoming,ti);p2,d1=evaluate(outgoing,to)
    a,b=np.linalg.solve(np.column_stack([d0,d1]),p2-p0)
    assert a>0 and b>0
    p1=p0+d0*a
    weight=math.sqrt(.5)
    def target(t):
        b0,b1,b2=(1-t)**2,2*weight*t*(1-t),t*t
        return (b0*p0+b1*p1+b2*p2)/(b0+b1+b2)
    def jacobian(z):
        result=np.zeros((2,2))
        for j in range(2):
            d=np.zeros(2);d[j]=1e-6
            result[:,j]=(xy(surface.value(*(z+d)))-xy(surface.value(*(z-d))))/2e-6
        return result
    def lift(point,guess):
        uv=np.array([guess.x,guess.y])
        for _ in range(25):
            residual=xy(surface.value(*uv))-point
            if np.linalg.norm(residual)<1e-11:
                return V2(*uv)
            uv-=np.linalg.solve(jacobian(uv),residual)
        assert np.linalg.norm(residual)<1e-8
        return V2(*uv)
    ts=np.linspace(0,1,301)
    points=[lift(target(float(t)),start*(1-t)+end*t) for t in ts]
    points[0],points[-1]=start,end
    spatial=np.array([tuple(surface.value(p.x,p.y)) for p in points])
    _,vectors=np.linalg.eigh(np.cov(spatial.T))
    fitted=App.Vector(*vectors[:,0])
    if fitted.dot(normal)<0:fitted=-fitted
    if refinements and fitted.cross(normal).Length>1e-6:
        return elliptic_join(surface,incoming,outgoing,ti,to,fitted,refinements-1)
    arc=Part.Geom2d.BSplineCurve2d()
    arc.interpolate(Points=points,Parameters=list(ts),Tolerance=1e-10)
    knots=arc.getKnots()
    start_d=V2(*np.linalg.solve(jacobian(np.array([start.x,start.y])),2*weight*(p1-p0)))
    end_d=V2(*np.linalg.solve(jacobian(np.array([end.x,end.y])),2*weight*(p2-p1)))
    arc.setPole(2,start+start_d*((knots[1]-knots[0])/arc.Degree))
    arc.setPole(arc.NbPoles-1,end-end_d*((knots[-1]-knots[-2])/arc.Degree))
    errors=[]
    for t in np.linspace(0,1,1001):
        uv=arc.value(float(t))
        errors.append(float(np.linalg.norm(xy(surface.value(uv.x,uv.y))-target(t))))
    assert max(errors)<1e-5,max(errors)
    center=p0+p2-p1
    axes=np.linalg.svd(np.column_stack([p0-center,p2-center]),compute_uv=False)
    return arc,dict(reference_plane_normal=list(normal),reference_plane_origin=list(origin),
                    projected_control_xy=[p0.tolist(),p1.tolist(),p2.tolist()],
                    weights=[1.,weight,1.],semi_axes_mm=axes.tolist(),
                    max_projected_ellipse_error_mm=max(errors))
