"""Exact polynomial shear of a rational side surface; upper edge stays fixed."""
import math
import numpy as np
import FreeCAD as App
import Part
from wrist_side_extension import elevation


def smooth_fade(t):
    t = min(1.,max(0.,t))
    return 1-t*t*t*(10-15*t+6*t*t)


def incline(face, delta, fade=None, band=None, upper_alignment=None):
    """Add delta*u^3*fade(v) using exact homogeneous Bernstein products.

    fade is one global quintic polynomial on the active interval. The short
    transition uses constant displacement; the main side can have a finite
    active band. This preserves the original rational surface exactly at u=0.
    """
    native = face.Surface
    u0,u1,v0,v1 = face.ParameterRange
    assert abs(u0)<1e-10 and abs(u1-1)<1e-10 and native.UDegree==2
    native.segment(u0,u1,v0,v1)
    if band is not None:
        native.insertVKnot(band,native.VDegree,1e-12)
    for knot in native.getVKnots()[1:-1]:
        native.insertVKnot(knot,native.VDegree,1e-12)
    knots=native.getVKnots();q=native.VDegree
    eu,ev=elevation(2,3),elevation(q,5)
    # Bernstein interpolation recovers the degree-five fade exactly per span.
    ts=np.linspace(0,1,6)
    bern=np.array([[math.comb(5,i)*t**i*(1-t)**(5-i) for i in range(6)] for t in ts])
    parts=[];allweights=[]
    for a,b in zip(knots,knots[1:]):
        piece=native.copy();piece.segment(u0,u1,a,b)
        p=np.array([[tuple(v) for v in row] for row in piece.getPoles()]);w=np.array(piece.getWeights())
        neww=eu@w@ev.T
        num=np.einsum('ki,ijc,lj->klc',eu,p*w[:,:,None],ev)
        values=np.array([1. if fade is None else fade(a+t*(b-a)) for t in ts])
        av=np.linalg.solve(bern,values)
        product=np.zeros_like(neww)
        alignment=np.zeros_like(neww)
        for i in range(3):
            ui=i+3
            uscale=math.comb(2,i)/math.comb(5,ui)
            for j in range(q+1):
                for k in range(6):
                    product[ui,j+k]+=uscale*w[i,j]*math.comb(q,j)*math.comb(5,k)/math.comb(q+5,j+k)*av[k]
        if upper_alignment is not None:
            for i in range(3):
                for j in range(q+1):
                    for g in [0,1]:
                        for k in range(6):
                            alignment[i+g,j+k]+=(math.comb(2,i)*math.comb(3,g)/math.comb(5,i+g)*
                                w[i,j]*math.comb(q,j)*math.comb(5,k)/math.comb(q+5,j+k)*av[k])
        num+=product[:,:,None]*np.array(tuple(delta))
        if upper_alignment is not None:
            num+=alignment[:,:,None]*np.array(tuple(upper_alignment))
        first=0 if not parts else 1
        parts.append((num/neww[:,:,None])[:,first:]);allweights.append(neww[:,first:])
    poles=np.concatenate(parts,axis=1);weights=np.concatenate(allweights,axis=1)
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots([[App.Vector(*v) for v in row] for row in poles],
                                    [6,6],[q+6]+[q+5]*(len(knots)-2)+[q+6],
                                    [u0,u1],knots,False,False,5,q+5,weights.tolist())
    # The source and the fade are at least C1; remove artificial Bezier seams.
    for i in reversed(range(2,len(surface.getVKnots()))):
        assert surface.removeVKnot(i,q+4,1e-6)
    result=surface.toShape()
    if result.Orientation!=face.Orientation:result.reverse()
    result.check(True)
    error=0.
    for t in np.linspace(v0,v1,101):
        t=float(t)
        for u in [0.,.2,.5,.8,1.]:
            expected=face.Surface.value(u,t)+delta*(u**3)*(1. if fade is None else fade(t))
            if upper_alignment is not None:
                expected+=upper_alignment*(1-3*u*u+2*u*u*u)*(1. if fade is None else fade(t))
            error=max(error,(surface.value(u,t)-expected).Length)
    assert error<1e-7,error
    return result,error


def incline_transition(old,new,normal,up,depth,blend_length):
    """Incline the short transition along the supporting bend's bisector."""
    normal=App.Vector(*normal);up=App.Vector(*up)
    along=up.cross(normal);along.normalize()
    # Along the top of the short transition, the side surface matches the
    # supporting rounded face, hence its normal supplies the bend direction.
    short=new[0];a,b=short.ParameterRange[2:]
    support_normal=short.normalAt(0,b)
    if support_normal.dot(up)<0:support_normal=-support_normal
    theta=math.atan2(-support_normal.dot(along),support_normal.dot(up))
    shift=depth*math.tan(theta/2)
    assert 0<shift<depth
    delta=along*shift
    va,vb=old.ParameterRange[2:]
    length=old.Surface.uIso(0).toShape().Length
    band=va+(vb-va)*min(.8,blend_length/length)
    changed,err0=incline(old,delta,lambda v:smooth_fade((v-va)/(band-va)),band)
    arc,err1=incline(new[0],delta)
    ca,cb=new[1].ParameterRange[2:]
    # Fade across the full sloping panel rather than introducing a new join.
    cap,err2=incline(new[1],delta,lambda v:smooth_fade((v-ca)/(cb-ca)))
    return changed,[arc,cap],dict(lower_transition_shift_mm=shift,
                                section_inclination_deg=math.degrees(math.atan2(shift,depth)),
                                shift_direction=list(along),blend_length_mm=blend_length,
                                maximum_exact_shear_error_mm=max(err0,err1,err2))
