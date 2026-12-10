"""Rebuild the lower connecting skin from the approved upper contour."""
import math
import json
import numpy as np
import FreeCAD as App
import Part


def build_surface(source,upper,profile,settings):
    curves=[]
    current=upper.Edges[settings['upper_edges'][0]-1].Vertexes[0].Point
    original_edges=[]
    for index in settings['upper_edges']:
        edge=upper.Edges[index-1]
        c=edge.Curve.copy()
        c.segment(edge.FirstParameter,edge.LastParameter)
        if (c.value(c.FirstParameter)-current).Length>(c.value(c.LastParameter)-current).Length:
            c.reverse()
        current=c.value(c.LastParameter)
        curves.append(c)
        original_edges.append(edge)
    curve=curves[0]
    for c in curves[1:]:
        assert curve.join(c)
    degree=curve.Degree
    for knot in curve.getKnots()[1:-1]:
        curve.insertKnot(knot,degree,1e-12)
    knots=curve.getKnots()
    poles=np.array([tuple(p) for p in curve.getPoles()])
    weights=np.array(curve.getWeights())
    native=source.Surface
    lo,hi=native.getUKnots()[0],native.getUKnots()[-1]
    normal=App.Vector(*profile['terminal_side_plane_normal'])
    start=curve.value(curve.FirstParameter)
    extent=settings.get('generator_extent',1.6)
    blend=settings.get('generator_blend_mm',5.)

    def offset(t):
        p=curve.value(t)
        _,v=native.parameter(p)
        direction=(native.value(hi,v)-native.value(lo,v))/(hi-lo)
        fraction=min(1.,(p-start).Length/blend)
        weight=1-fraction**3*(10-15*fraction+6*fraction*fraction)
        direction-=normal*(direction.dot(normal)*weight)
        return np.array(tuple(direction*extent))

    controls=[]
    errors=[]
    for span,(a,b) in enumerate(zip(knots,knots[1:])):
        index=span*degree
        p,w=poles[index:index+degree+1],weights[index:index+degree+1]
        h=(b-a)*1e-3
        oa,ob=offset(a),offset(b)
        da=(-25*oa+48*offset(a+h)-36*offset(a+2*h)+16*offset(a+3*h)-3*offset(a+4*h))/(12*h)
        db=(25*ob-48*offset(b-h)+36*offset(b-2*h)-16*offset(b-3*h)+3*offset(b-4*h))/(12*h)
        c=np.zeros((degree+1,3))
        c[0],c[-1]=oa,ob
        c[1]=oa+da*(b-a)/degree*w[0]/w[1]
        c[-2]=ob-db*(b-a)/degree*w[-1]/w[-2]
        ts=np.linspace(0,1,max(60,4*degree))
        def bernstein(t):
            return np.array([math.comb(degree,j)*t**j*(1-t)**(degree-j) for j in range(degree+1)])
        design=np.array([bernstein(t)*w/np.dot(bernstein(t),w) for t in ts])
        values=np.array([offset(a+t*(b-a)) for t in ts])
        fixed=[0,1,degree-1,degree]
        free=list(range(2,degree-1))
        c[free]=np.linalg.lstsq(design[:,free],values-design[:,fixed]@c[fixed],rcond=None)[0]
        errors.append(float(np.max(np.linalg.norm(design@c-values,axis=1))))
        controls.extend(c if span==0 else c[1:])
    controls=np.array(controls)
    for i,knot in enumerate(knots[1:-1],1):
        j=i*degree
        left=degree/(knot-knots[i-1])*weights[j-1]/weights[j]
        right=degree/(knots[i+1]-knot)*weights[j+1]/weights[j]
        speed_left=np.linalg.norm((poles[j]-poles[j-1])*left)
        speed_right=np.linalg.norm((poles[j+1]-poles[j])*right)
        derivative=((controls[j]-controls[j-1])*left/speed_left+
                    (controls[j+1]-controls[j])*right/speed_right)/2
        controls[j-1]=controls[j]-derivative*speed_left/left
        controls[j+1]=controls[j]+derivative*speed_right/right
    # Keep the entire left boundary in the same green plane, exactly.
    n=np.array(tuple(normal))
    controls[0]-=n*np.dot(n,controls[0])
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(
        [[App.Vector(*p) for p in row] for row in [poles,poles+controls]],
        [2,2],[degree+1]+[degree]*(len(knots)-2)+[degree+1],
        [0.,1.],knots,False,False,1,degree,[list(weights),list(weights)])
    face=surface.toShape()
    assert face.isValid() and len(face.Faces)==1
    mid=(knots[0]+knots[-1])/2
    p=surface.value(.5,mid)
    if face.normalAt(.5,mid).dot(source.normalAt(*source.Surface.parameter(p)))<0:
        face.reverse()
    top=max(range(1,5),key=lambda i: sum(face.Edges[i-1].common(e).Length for e in original_edges))
    contact=sum(face.Edges[top-1].common(e).Length for e in original_edges)
    assert abs(contact-sum(e.Length for e in original_edges))<1e-4
    return face,dict(method='single ruled surface from the rounded upper contour',
                     upper_contact_length_mm=contact,upper_edge_index=top,
                     generator_frame_fit_error_mm=max(errors),surface_degree=[1,degree],
                     face_count=1)


def build_lower(doc,root,settings,fit_region):
    source=doc.getObject(settings['source_feature'])
    upper=doc.getObject(settings['upper_feature'])
    baseline=json.loads((root/'wrist-rest-fit-report.json').read_text())
    face,report=build_surface(source.Shape.Faces[0],upper.Shape.Faces[0],
                              baseline['front_round'],settings)
    region=dict(fit_region)
    region['preserved_edges']=[report['upper_edge_index']]
    shape,targets=fit_region['fit_function'](doc,face,region,.3)
    report.update(area_mm2=shape.Area,targets=targets,
                  base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    return shape,report
