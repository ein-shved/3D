"""Continue the native upper rounding and terminate it on the red plane."""
import json
import FreeCAD as App
import Part


def extend_first_v_span(original,extra):
    assert original.VDegree==3
    assert not original.isURational() and not original.isVRational()
    source=original.copy()
    knots=source.getVKnots()
    old_multiplicity=source.getVMultiplicities()[1]
    source.insertVKnot(knots[1],3,1e-10)
    new_min=knots[0]-extra
    a=(new_min-knots[0])/(knots[1]-knots[0])
    rows=[]
    for i in range(1,source.NbUPoles+1):
        poles=[source.getPole(i,j) for j in range(1,source.NbVPoles+1)]
        p=poles[:4]
        def value(t):
            return p[0]*(1-t)**3+p[1]*3*t*(1-t)**2+p[2]*3*t*t*(1-t)+p[3]*t**3
        def derivative(t):
            return (p[1]-p[0])*3*(1-t)**2+(p[2]-p[1])*6*t*(1-t)+(p[3]-p[2])*3*t*t
        start=value(a)
        end=p[3]
        rows.append([start,start+derivative(a)*((1-a)/3),
                     end-derivative(1)*((1-a)/3),end]+poles[4:])
    vknots=source.getVKnots()
    vknots[0]=new_min
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(rows,source.getUMultiplicities(),source.getVMultiplicities(),
                                    source.getUKnots(),vknots,False,False,source.UDegree,3)
    assert surface.removeVKnot(2,old_multiplicity,1e-10)
    uk=original.getUKnots()
    errors=[(surface.value(uk[0]+(uk[-1]-uk[0])*i/10,knots[0]+(knots[-1]-knots[0])*j/20)
             -original.value(uk[0]+(uk[-1]-uk[0])*i/10,knots[0]+(knots[-1]-knots[0])*j/20)).Length
            for i in range(11) for j in range(21)]
    assert max(errors)<1e-8
    return surface,new_min,max(errors)


def compute_extension(doc,settings):
    source=doc.getObject(settings['source_feature'])
    face_index=settings.get('face_index',2)-1
    face=source.Shape.Faces[face_index]
    assert len(face.Edges)==9
    surface,new_min,error=extend_first_v_span(face.Surface,settings.get('extra_v_parameter',.02))
    def line(a,b):
        curve=Part.Geom2d.BSplineCurve2d()
        curve.buildFromPolesMultsKnots([a,b],[2,2],[0.,1.],False,1)
        return curve
    fresh=[]
    for original in face.OuterWire.OrderedEdges:
        curve,a,b=face.curveOnSurface(original)
        start,end=curve.value(a),curve.value(b)
        if original.isSame(face.Edges[6]):
            curve=line(start,App.Base.Vector2d(end.x,new_min))
        elif original.isSame(face.Edges[7]):
            curve=line(App.Base.Vector2d(start.x,new_min),App.Base.Vector2d(end.x,new_min))
        elif original.isSame(face.Edges[8]):
            curve=line(start,App.Base.Vector2d(end.x,new_min))
        elif type(curve).__name__=='Line2d':
            curve=line(start,end)
        else:
            curve=curve.copy()
            curve.segment(a,b)
        edge=curve.toShape(surface)
        edge.limitTolerance(.002)
        if original.Orientation=='Reversed':
            edge.reverse()
        fresh.append(edge)
    extended=Part.Face(surface,Part.Wire(fresh))
    uv=face.Surface.parameter(face.CenterOfMass)
    if extended.normalAt(*uv).dot(face.normalAt(*uv))<0:
        extended.reverse()
    extended.check(True)
    plane=doc.getObject(settings['plane_feature'])
    anchor=plane.ThroughPoint
    normal=plane.Shape.Faces[0].normalAt(0,0)
    normal.normalize()
    keep=-normal
    u=plane.Shape.Vertexes[1].Point-plane.Shape.Vertexes[0].Point
    u-=normal*u.dot(normal)
    u.normalize()
    v=keep.cross(u)
    points=[anchor+u*x+v*y for x,y in [(-500,-500),(500,-500),(500,500),(-500,500)]]
    keeper=Part.Face(Part.makePolygon(points+[points[0]])).extrude(keep*500)
    trimmed=extended.common(keeper)
    assert len(trimmed.Faces)==1 and trimmed.isValid()
    selected=trimmed.Faces[0]
    selected.check(True)
    plane_edges=[e for e in selected.Edges if
                 max(abs(normal.dot(p-anchor)) for p in e.discretize(Number=101))<2e-6]
    assert len(plane_edges)==1
    boundary_error=max(abs(normal.dot(p-anchor)) for p in plane_edges[0].discretize(Number=501))
    others=[f for i,f in enumerate(source.Shape.Faces) if i!=face_index]
    assert len(others)==1
    shape=others[0].fuse(selected,.001)
    shape.limitTolerance(.002)
    assert shape.ShapeType=='Shell' and len(shape.Faces)==2 and shape.isValid()
    shape.check(True)
    shared=[e for e in shape.Edges if len(shape.ancestorsOfType(e,Part.Face))==2]
    assert len(shared)==2
    report=dict(method='exact cubic span continuation, terminated on the red plane',
                original_face_area_mm2=face.Area,extended_face_area_mm2=selected.Area,
                original_surface_max_error_mm=error,red_boundary_error_mm=boundary_error,
                red_boundary_length_mm=plane_edges[0].Length,
                shared_edge_lengths_mm=[e.Length for e in shared],
                face_count=len(shape.Faces),bop_check='passed')
    return shape,report


def build_extension(doc,root,settings,cached=None):
    shape,report=compute_extension(doc,settings) if cached is None else cached
    shape.check(True)
    source=doc.getObject(settings['source_feature'])
    obj=doc.getObject('WristUpperClosedToRed')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristUpperClosedToRed')
        obj.addProperty('App::PropertyLink','Source','Source')
        obj.addProperty('App::PropertyLink','TargetPlane','Source')
        obj.addProperty('App::PropertyString','ExtendedFace','Source')
        obj.addProperty('App::PropertyLength','OriginalSurfaceError','Measurements')
        obj.addProperty('App::PropertyLength','BoundaryPlaneError','Measurements')
        obj.setEditorMode('OriginalSurfaceError',1)
        obj.setEditorMode('BoundaryPlaneError',1)
    obj.Label='Кисть — верхнее скругление доведено до красной плоскости'
    obj.Source=source
    obj.TargetPlane=doc.getObject(settings['plane_feature'])
    obj.ExtendedFace='Face'+str(settings.get('face_index',2))
    obj.OriginalSurfaceError=report['original_surface_max_error_mm']
    obj.BoundaryPlaneError=report['red_boundary_error_mm']
    obj.Shape=shape
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    source.Visibility=False
    obj.Visibility=True
    if App.GuiUp:
        obj.ViewObject.ShapeAppearance=source.ViewObject.ShapeAppearance
        obj.ViewObject.Transparency=source.ViewObject.Transparency
        obj.ViewObject.LineColor=source.ViewObject.LineColor
        obj.ViewObject.LineWidth=1.5
        obj.ViewObject.Deviation=.025
    (root/'wrist-upper-to-red-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
