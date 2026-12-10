"""Edit the connecting face's contour in its own surface coordinates."""
import math
import json
import numpy as np
import FreeCAD as App
import Part

V2 = App.Base.Vector2d


def blend_face(face, profile, settings):
    surface = face.Surface
    normal = App.Vector(*profile['terminal_side_plane_normal'])
    plane_offset = profile['terminal_side_plane_offset']
    curves = []
    for edge in face.Edges[:6]:
        c,a,b = face.curveOnSurface(edge)
        curves.append((c.copy(),a,b))

    def value(uv):
        return surface.value(uv.x,uv.y)

    def residual(uv):
        return normal.dot(value(uv))-plane_offset

    def plane_root(c,t):
        for _ in range(20):
            f = residual(c.value(t))
            if abs(f)<1e-12:
                break
            h = max(1e-7,abs(c.LastParameter-c.FirstParameter)*1e-6)
            derivative = (residual(c.value(t+h))-residual(c.value(t-h)))/(2*h)
            t -= f/derivative
        assert abs(residual(c.value(t))) < 1e-8
        return t,c.value(t)

    c1,a1,b1 = curves[0]
    c6,a6,b6 = curves[5]
    a1,corner = plane_root(c1,a1)
    a6,junction = plane_root(c6,a6)
    c1.segment(a1,b1)
    c6.segment(a6,b6)
    curves[0] = (c1,a1,b1)
    curves[5] = (c6,a6,b6)

    def solve_v(u,guess):
        for _ in range(20):
            f = residual(V2(u,guess))
            if abs(f)<1e-12:
                break
            h=1e-6
            derivative=(residual(V2(u,guess+h))-residual(V2(u,guess-h)))/(2*h)
            guess-=f/derivative
        assert abs(residual(V2(u,guess)))<1e-8
        return guess

    def plane_tangent(uv):
        h=1e-6
        fu=(residual(V2(uv.x+h,uv.y))-residual(V2(uv.x-h,uv.y)))/(2*h)
        fv=(residual(V2(uv.x,uv.y+h))-residual(V2(uv.x,uv.y-h)))/(2*h)
        return V2(1.,-fu/fv)

    samples=[]
    parameters=np.linspace(junction.x,corner.x,301)
    for i,u in enumerate(parameters):
        f=i/(len(parameters)-1)
        samples.append(V2(float(u),solve_v(float(u),junction.y*(1-f)+corner.y*f)))
    samples[0],samples[-1]=junction,corner
    straight = Part.Geom2d.BSplineCurve2d()
    straight.interpolate(Points=samples,Parameters=list(parameters),Tolerance=1e-10,
                         InitialTangent=plane_tangent(junction),FinalTangent=plane_tangent(corner))

    # Keep the original connector, changing its first derivative smoothly over
    # a short stretch of its existing C2 spline instead of adding a small arc.
    tangent = -straight.tangent(straight.FirstParameter)
    tangent.normalize()
    poles=c6.getPoles()
    handle=math.hypot(poles[1].x-poles[0].x,poles[1].y-poles[0].y)
    desired=junction+tangent*handle
    delta=desired-poles[1]
    knots=c6.getKnots()
    mults=c6.getMultiplicities()
    expanded=[k for k,m in zip(knots,mults) for _ in range(m)]
    greville=[sum(expanded[i+1:i+1+c6.Degree])/c6.Degree for i in range(len(poles))]
    span=min((b6-a6)*.5,settings.get('tangent_blend_parameter',.12))
    first_distance=greville[1]-a6
    for i in range(1,len(poles)-1):
        distance=greville[i]-a6
        f=distance/span
        if f>=1:
            break
        weight=(distance/first_distance)*(1-f)**3/(1-first_distance/span)**3
        c6.setPole(i+1,poles[i]+delta*weight)
    c6.setPole(1,junction)
    c6.setPole(2,desired)

    # Remove small imported pcurve endpoint discrepancies before making edges.
    ordered=[curves[i][0] for i in [0,1,2,3]]
    for c,a,b in curves[1:4]:
        c.segment(a,b)
    c5,a5,b5=curves[4]
    c5.segment(a5,b5)
    c5.reverse()
    c6.reverse()
    ordered.extend([c5,c6,straight])
    for i in range(len(ordered)-1):
        end=ordered[i].value(ordered[i].LastParameter)
        ordered[i+1].setPole(1,end)
    ordered[-1].setPole(ordered[-1].NbPoles,ordered[0].value(ordered[0].FirstParameter))

    def tangent3(c,t):
        uv=c.value(t);d=c.tangent(t)
        h=1e-5
        v=value(uv+d*h)-value(uv-d*h)
        v.normalize()
        return v

    radius=settings.get('radius_mm',2.)
    incoming=ordered[-1]
    outgoing=ordered[0]
    ti=tangent3(incoming,incoming.LastParameter)
    to=tangent3(outgoing,outgoing.FirstParameter)
    turn=math.acos(max(-1.,min(1.,ti.dot(to))))
    setback=radius*math.tan(turn/2)

    def at_distance(c,distance,from_end=False):
        ts=np.linspace(c.FirstParameter,c.LastParameter,2001)
        points=np.array([tuple(value(c.value(float(t)))) for t in ts])
        lengths=np.concatenate(([0.],np.cumsum(np.linalg.norm(np.diff(points,axis=0),axis=1))))
        target=lengths[-1]-distance if from_end else distance
        assert .05 < target < lengths[-1]-.05
        return float(np.interp(target,lengths,ts))

    incoming_end=at_distance(incoming,setback,True)
    outgoing_start=at_distance(outgoing,setback)
    s=incoming.value(incoming_end)
    t=outgoing.value(outgoing_start)
    di=incoming.tangent(incoming_end)
    do=outgoing.tangent(outgoing_start)
    matrix=np.array([[di.x,-do.x],[di.y,-do.y]])
    coeff=np.linalg.solve(matrix,np.array([t.x-s.x,t.y-s.y]))
    assert coeff[0]>0 and coeff[1]<0
    control=s+di*float(coeff[0])
    arc=Part.Geom2d.BSplineCurve2d()
    arc.buildFromPolesMultsKnots([s,control,t],[3,3],[0.,1.],False,2,[1.,math.cos(turn/2),1.])
    incoming.segment(incoming.FirstParameter,incoming_end)
    outgoing.segment(outgoing_start,outgoing.LastParameter)
    ordered.append(arc)
    edges=[c.toShape(surface) for c in ordered]
    wire=Part.Wire(edges)
    result=Part.Face(surface,wire)
    if result.normalAt(*result.Surface.parameter(result.CenterOfMass)).dot(face.normalAt(*face.Surface.parameter(result.CenterOfMass)))<0:
        result.reverse()
    assert result.isValid() and len(result.Faces)==1
    tangent_angles=[]
    for i,j in [(5,6),(6,7),(7,0)]:
        a,b=ordered[i],ordered[j]
        n1,n2=tangent3(a,a.LastParameter),tangent3(b,b.FirstParameter)
        tangent_angles.append(math.degrees(math.asin(min(1.,n1.cross(n2).Length))))
    plane_errors=[abs(residual(incoming.value(float(t)))) for t in np.linspace(incoming.FirstParameter,incoming.LastParameter,501)]
    assert max(tangent_angles)<.001,tangent_angles
    assert max(plane_errors)<1e-5,max(plane_errors)
    report=dict(method='same supporting surface; C2 spline connector and tangent conic corner',
                radius_mm=radius,corner_setback_mm=setback,
                max_tangent_error_deg=max(tangent_angles),
                max_plane_deviation_mm=max(plane_errors),
                original_area_mm2=face.Area,area_mm2=result.Area,
                face_count=1,support_surface_preserved=True,
                corner_original_point=list(value(corner)),
                rounded_edge_points=[list(value(s)),list(value(t))])
    return result,report


def build_contour(doc,root,settings):
    source=doc.getObject(settings['source_feature'])
    baseline=json.loads((root/'wrist-rest-fit-report.json').read_text())
    shape,report=blend_face(source.Shape.Faces[0],baseline['front_round'],settings)
    obj=doc.getObject('WristRestContourBlend')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristRestContourBlend')
        obj.addProperty('App::PropertyLinkSubHidden','SourceFace','Source')
        obj.addProperty('App::PropertyLength','NominalRadius','Contour')
        obj.addProperty('App::PropertyAngle','MaxTangentError','Measurements')
        obj.addProperty('App::PropertyLength','MaxPlaneDeviation','Measurements')
        for name in ['NominalRadius','MaxTangentError','MaxPlaneDeviation']:
            obj.setEditorMode(name,1)
    obj.Label='Кисть — касательный контур и скругление 2 мм'
    obj.SourceFace=(source,['Face1'])
    obj.Shape=shape
    obj.NominalRadius=report['radius_mm']
    obj.MaxTangentError=report['max_tangent_error_deg']
    obj.MaxPlaneDeviation=report['max_plane_deviation_mm']
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    source.Visibility=False
    obj.Visibility=True
    if App.GuiUp:
        obj.ViewObject.ShapeAppearance=source.ViewObject.ShapeAppearance
        obj.ViewObject.Transparency=source.ViewObject.Transparency
        obj.ViewObject.LineColor=source.ViewObject.LineColor
        obj.ViewObject.LineWidth=source.ViewObject.LineWidth
        obj.ViewObject.Deviation=.1
    report.update(source_feature=source.Name,
                  neighbor_joint_rebuilt=False,
                  base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert report['base_gap_mm']>=.3-1e-6 and report['thumb_gap_mm']>=.3-1e-6
    (root/'wrist-contour-blend-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
