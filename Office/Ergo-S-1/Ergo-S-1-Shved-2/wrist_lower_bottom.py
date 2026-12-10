"""Round the change between two clearance planes on the existing lower skin."""
import math
import numpy as np
import FreeCAD as App
import Part

V2=App.Base.Vector2d


def smooth_bottom(doc,face,settings):
    point=App.Vector(*settings['point'])
    corner=min(face.Vertexes,key=lambda vertex:(vertex.Point-point).Length).Point
    assert (corner-point).Length<1e-4
    edges=[edge for edge in face.Edges if any((v.Point-corner).Length<1e-5 for v in edge.Vertexes)]
    assert len(edges)==2
    ends=[v.Point for edge in edges for v in edge.Vertexes if (v.Point-corner).Length>1e-5]
    surface=face.Surface
    endpoints=sorted([surface.parameter(p) for p in ends],key=lambda uv:uv[1])
    va,vb=endpoints[0][1],endpoints[1][1]
    u0,u1=surface.getUKnots()[0],surface.getUKnots()[-1]
    relief=settings.get('relief_mm',.05)
    planes=[]
    for number in [41,90]:
        target=doc.BaseRemainingSeamsChamfer.Shape.Faces[number-1]
        n=target.normalAt(0,0)
        planes.append((n,n.dot(target.Vertexes[0].Point)+.3))

    def boundary(v):
        start=surface.value(u0,v)
        direction=(surface.value(u1,v)-start)/(u1-u0)
        candidates=[]
        for normal,height in planes:
            assert normal.dot(direction)<0
            candidates.append(u0+(height-normal.dot(start))/normal.dot(direction))
        a,b=candidates
        width=6*relief/direction.Length
        h=max(1-abs(a-b)/width,0.)
        return min(a,b)-width*h**3/6

    parameters=np.linspace(va,vb,801)
    points=[V2(boundary(float(v)),float(v)) for v in parameters]
    points[0],points[-1]=V2(*endpoints[0]),V2(*endpoints[1])
    curve=Part.Geom2d.BSplineCurve2d()
    curve.interpolate(Points=points,Parameters=list(parameters),Tolerance=1e-10)
    knots=curve.getKnots()
    def derivative(v):
        h=1e-6
        return V2((boundary(v+h)-boundary(v-h))/(2*h),1.)
    curve.setPole(2,points[0]+derivative(va)*((knots[1]-knots[0])/curve.Degree))
    curve.setPole(curve.NbPoles-1,points[-1]-derivative(vb)*((knots[-1]-knots[-2])/curve.Degree))
    replacement=curve.toShape(surface)
    retained=[]
    for edge in face.Edges:
        if any(edge.isSame(old) for old in edges):
            continue
        pc,a,b=face.curveOnSurface(edge)
        start,end=pc.value(a),pc.value(b)
        ps=surface.value(start.x,start.y)
        pe=surface.value(end.x,end.y)
        vs=min(edge.Vertexes,key=lambda vertex:(vertex.Point-ps).Length).Point
        ve=min(edge.Vertexes,key=lambda vertex:(vertex.Point-pe).Length).Point
        start,end=V2(*surface.parameter(vs)),V2(*surface.parameter(ve))
        if isinstance(pc,Part.Geom2d.BSplineCurve2d):
            pc=pc.copy()
            pc.segment(a,b)
            pc.setPole(1,start)
            pc.setPole(pc.NbPoles,end)
        else:
            pc=Part.Geom2d.BSplineCurve2d()
            pc.buildFromPolesMultsKnots([start,end],[2,2],[0.,1.],False,1)
        retained.append(pc.toShape(surface))
    result=Part.Face(surface,Part.Wire(Part.__sortEdges__(retained+[replacement])))
    # Attach/reconcile pcurves copied from imported edges to the common support.
    result.fix(.0001,.00001,.001)
    p=result.CenterOfMass
    if result.normalAt(*surface.parameter(p)).dot(face.normalAt(*surface.parameter(p)))<0:
        result.reverse()
    assert result.isValid() and len(result.Faces)==1
    assert 0<face.Area-result.Area<1.
    assert result.cut(face).Area<1e-5
    signed=[]
    for t in np.linspace(va,vb,1601):
        uv=curve.value(float(t));p=surface.value(uv.x,uv.y)
        signed.extend(normal.dot(p)-height for normal,height in planes)
    assert min(signed)>-1e-6,min(signed)
    gap=result.distToShape(doc.Body.Shape)[0]
    assert gap>=.3-1e-6,gap
    return result,dict(method='C2 transition between clearance boundaries on unchanged surface',
                       original_point=list(corner),maximum_relief_mm=relief,
                       area_removed_mm2=face.Area-result.Area,
                       old_bottom_edge_count=2,new_bottom_edge_count=1,
                       minimum_clearance_excess_mm=min(signed),base_gap_mm=gap,
                       support_surface_preserved=True)
