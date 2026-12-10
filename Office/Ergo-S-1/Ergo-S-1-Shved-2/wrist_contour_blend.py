"""Edit the connecting face's contour in its own surface coordinates."""
import math
import json
import numpy as np
import FreeCAD as App
import Part

V2 = App.Base.Vector2d


def blend_face(face, profile, settings, circular_join):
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
    green_start=max(surface.getUKnots()[0]+1e-6,junction.x-.02)
    parameters=np.linspace(green_start,corner.x,501)
    for i,u in enumerate(parameters):
        f=i/(len(parameters)-1)
        samples.append(V2(float(u),solve_v(float(u),junction.y*(1-f)+corner.y*f)))
    samples[-1]=corner
    straight = Part.Geom2d.BSplineCurve2d()
    straight.interpolate(Points=samples,Parameters=list(parameters),Tolerance=1e-10)
    knots=straight.getKnots()
    straight.setPole(2,samples[0]+plane_tangent(samples[0])*((knots[1]-knots[0])/straight.Degree))
    straight.setPole(straight.NbPoles-1,corner-plane_tangent(corner)*((knots[-1]-knots[-2])/straight.Degree))

    # Remove small imported pcurve endpoint discrepancies before making edges.
    ordered=[curves[i][0] for i in [0,1,2,3]]
    for c,a,b in curves[1:4]:
        c.segment(a,b)
    c5,a5,b5=curves[4]
    c5.segment(a5,b5)
    c5.reverse()
    connector,_,green_parameter,connector_report=circular_join(
        surface,c5,straight,[c5.LastParameter,junction.x,3.],
        locked_incoming=c5.LastParameter)
    assert straight.FirstParameter<green_parameter<straight.LastParameter
    straight.segment(green_parameter,straight.LastParameter)
    ordered.extend([c5,connector,straight])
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
    arc,incoming_end,outgoing_start,corner_report=circular_join(
        surface,incoming,outgoing,[incoming_end,outgoing_start],radius=radius)
    s=incoming.value(incoming_end)
    t=outgoing.value(outgoing_start)
    incoming.segment(incoming.FirstParameter,incoming_end)
    outgoing.segment(outgoing_start,outgoing.LastParameter)
    ordered.append(arc)
    ellipse_report=None
    if settings.get('elliptic_side'):
        fraction=settings['elliptic_side'].get('straight_length_fraction',1/3)
        assert 0 < fraction < 1
        green=ordered[6]
        original_green=green.toShape(surface)
        original_length=original_green.Length
        cut=original_green.getParameterByLength(original_length*(1-fraction))
        start=ordered[4].value(ordered[4].LastParameter)
        finish=green.value(cut)
        t0=ordered[4].tangent(ordered[4].LastParameter)
        t1=green.tangent(cut)
        d0,d1=np.linalg.solve([[t0.x,t1.x],[t0.y,t1.y]],
                             [finish.x-start.x,finish.y-start.y])
        assert d0>0 and d1>0
        control=start+t0*float(d0)
        ellipse=Part.Geom2d.BSplineCurve2d()
        # Affine quarter ellipse in the native UV coordinates. Mapping it
        # onto the unchanged curved skin preserves both endpoint tangencies.
        ellipse.buildFromPolesMultsKnots([start,control,finish],[3,3],[0.,1.],
                                         False,2,[1.,math.sqrt(.5),1.])
        ordered[5]=ellipse
        green.segment(cut,green.LastParameter)
        retained_length=green.toShape(surface).Length
        assert abs(retained_length-original_length*fraction)<1e-6
        ellipse_report=dict(method='quarter ellipse on the native supporting surface',
                            straight_length_fraction=fraction,
                            original_straight_length_mm=original_length,
                            retained_straight_length_mm=retained_length,
                            ellipse_length_mm=ellipse.toShape(surface).Length,
                            fixed_end=list(value(green.value(green.LastParameter))),
                            new_junction=list(value(finish)),
                            uv_poles=[[p.x,p.y] for p in [start,control,finish]],
                            weights=[1.,math.sqrt(.5),1.])
    edges=[c.toShape(surface) for c in ordered]
    wire=Part.Wire(edges)
    result=Part.Face(surface,wire)
    if result.normalAt(*result.Surface.parameter(result.CenterOfMass)).dot(face.normalAt(*face.Surface.parameter(result.CenterOfMass)))<0:
        result.reverse()
    assert result.isValid() and len(result.Faces)==1
    tangent_angles=[]
    for i,j in [(4,5),(5,6),(6,7),(7,0)]:
        a,b=ordered[i],ordered[j]
        n1,n2=tangent3(a,a.LastParameter),tangent3(b,b.FirstParameter)
        tangent_angles.append(math.degrees(math.asin(min(1.,n1.cross(n2).Length))))
    plane_errors=[abs(residual(incoming.value(float(t)))) for t in np.linspace(incoming.FirstParameter,incoming.LastParameter,501)]
    assert max(tangent_angles)<.001,tangent_angles
    assert max(plane_errors)<1e-5,max(plane_errors)
    report=dict(method='same supporting surface; physical circular arcs projected onto the skin',
                radius_mm=radius,corner_setback_mm=setback,
                max_tangent_error_deg=max(tangent_angles),
                max_plane_deviation_mm=max(plane_errors),
                original_area_mm2=face.Area,area_mm2=result.Area,
                face_count=1,support_surface_preserved=True,
                corner_original_point=list(value(corner)),
                connector_circle=connector_report,corner_circle=corner_report,
                rounded_edge_points=[list(value(s)),list(value(t))])
    if ellipse_report:
        result.check(True)
        report['method']='native curved skin; tangent elliptic side contour'
        report['connector_circle']=None
        report['connector_ellipse']=ellipse_report
    return result,report


def build_contour(doc,root,settings):
    source=doc.getObject(settings['source_feature'])
    baseline=json.loads((root/'wrist-rest-fit-report.json').read_text())
    namespace={}
    script=root/'wrist_circular_contour.py'
    exec(compile(script.read_text(),str(script),'exec'),namespace)
    shape,report=blend_face(source.Shape.Faces[0],baseline['front_round'],settings,namespace['circular_join'])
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
    if settings.get('elliptic_side'):
        obj.Label='Кисть — эллиптический переход и укороченная прямая'
        for prop,kind in [('SideStraightFraction','App::PropertyFloat'),
                          ('SideStraightLength','App::PropertyLength'),
                          ('OriginalSideStraightLength','App::PropertyLength')]:
            if prop not in obj.PropertiesList:
                obj.addProperty(kind,prop,'Contour')
                obj.setEditorMode(prop,1)
        ellipse=report['connector_ellipse']
        obj.SideStraightFraction=ellipse['straight_length_fraction']
        obj.SideStraightLength=ellipse['retained_straight_length_mm']
        obj.OriginalSideStraightLength=ellipse['original_straight_length_mm']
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
        obj.ViewObject.Deviation=.02
    report.update(source_feature=source.Name,
                  neighbor_joint_rebuilt=False,
                  base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert report['base_gap_mm']>=.3-1e-6 and report['thumb_gap_mm']>=.3-1e-6
    (root/'wrist-contour-blend-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
