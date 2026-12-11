"""Heal the upper wrist seams using explicit, small CAD working tolerances."""
import json
import math
import FreeCAD as App
import Part


def compact_face(face,tolerance):
    surface=face.Surface
    original=surface.copy()
    surface.segment(*face.ParameterRange)
    edges=[]
    for edge in face.OuterWire.OrderedEdges:
        curve,a,b=face.curveOnSurface(edge)
        if type(curve).__name__=='Line2d':
            line=Part.Geom2d.BSplineCurve2d()
            line.buildFromPolesMultsKnots([curve.value(a),curve.value(b)],[2,2],[a,b],False,1)
            curve=line
        else:
            curve=curve.copy();curve.segment(a,b)
        fresh=curve.toShape(surface)
        fresh.limitTolerance(tolerance)
        if edge.Orientation=='Reversed':fresh.reverse()
        edges.append(fresh)
    result=Part.Face(surface,Part.Wire(edges))
    uv=original.parameter(face.CenterOfMass)
    if result.normalAt(*uv).dot(face.normalAt(*uv))<0:result.reverse()
    assert abs(result.Area-face.Area)<1e-6
    result.check(True)
    a,b,c,d=face.ParameterRange
    error=max((surface.value(a+(b-a)*i/10,c+(d-c)*j/10)-original.value(a+(b-a)*i/10,c+(d-c)*j/10)).Length
              for i in range(11) for j in range(11))
    assert error<1e-8
    return result,error


def build_heal(doc,root,settings):
    obj=doc.getObject(settings['rounded_feature'])
    main=doc.getObject(settings['main_feature'])
    tolerance=settings.get('fusion_tolerance_mm',.005)
    rounded=obj.Shape
    if len(rounded.Faces)!=2:
        script=root/'wrist_upper_to_red.py';ns={}
        exec(compile(script.read_text(),str(script),'exec'),ns)
        recipe=json.loads((root/'wrist-rest-fit-recipe.json').read_text())
        rounded,_=ns['compute_extension'](doc,recipe['upper_to_red'])
    compact,error=compact_face(main.Shape.Faces[0],tolerance)
    joined=rounded.copy().fuse(compact,tolerance)
    joined.limitTolerance(tolerance)
    joined=Part.makeShell(joined.Faces)
    assert len(joined.Faces)==3 and joined.isValid()
    joined.check(True)
    expected=[main.Shape.Edges[3].Length,1.25813445665,22.729513956]
    chain=[min(joined.Edges,key=lambda e:abs(e.Length-length)) for length in expected]
    wire=Part.Wire(Part.__sortEdges__(chain))
    assert wire.isValid() and len(wire.Edges)==3 and len(wire.Vertexes)==4
    joints=[]
    for a,b in zip(chain,chain[1:]):
        common=[v for v in a.Vertexes if any(v.isSame(w) for w in b.Vertexes)]
        assert len(common)==1
        _,ta,tb=min(((a.valueAt(ta)-b.valueAt(tb)).Length,ta,tb)
                    for ta in [a.FirstParameter,a.LastParameter] for tb in [b.FirstParameter,b.LastParameter])
        angle=math.degrees(math.acos(min(1.,abs(a.tangentAt(ta).dot(b.tangentAt(tb))))))
        gap=(a.valueAt(ta)-b.valueAt(tb)).Length
        assert gap<=common[0].Tolerance and angle<=settings['angular_tolerance_deg']
        joints.append(dict(shared_topological_vertex=True,vertex_tolerance_mm=common[0].Tolerance,
                           curve_endpoint_gap_mm=gap,tangent_angle_deg=angle))
    assert max(v.Tolerance for v in joined.Vertexes)<=settings['maximum_vertex_tolerance_mm']
    report=dict(method='native-surface compaction and tolerance-based topological sewing',
                surface_change_mm=error,face_count=3,wire_connected=True,
                fusion_tolerance_mm=tolerance,angular_tolerance_deg=settings['angular_tolerance_deg'],
                joints=joints,bop_check='passed',chain_edge_indices=[next(i+1 for i,e in enumerate(joined.Edges) if e.isSame(c)) for c in chain])
    appearance=None
    if App.GuiUp:
        old=obj.ViewObject.ShapeAppearance
        appearance=[old[0],old[min(1,len(old)-1)],main.ViewObject.ShapeAppearance[0]]
    obj.Shape=joined
    if 'MainSource' not in obj.PropertiesList:
        obj.addProperty('App::PropertyLink','MainSource','Source')
        obj.addProperty('App::PropertyLength','WorkingLinearTolerance','Seam')
        obj.addProperty('App::PropertyAngle','WorkingAngularTolerance','Seam')
        obj.addProperty('App::PropertyBool','ConnectedEdgeChain','Seam')
    obj.MainSource=main
    obj.WorkingLinearTolerance=settings['maximum_vertex_tolerance_mm']
    obj.WorkingAngularTolerance=settings['angular_tolerance_deg']
    obj.ConnectedEdgeChain=True
    obj.Label='Кисть — сшитая верхняя оболочка'
    obj.recompute()
    main.Visibility=False
    obj.Visibility=True
    if appearance:obj.ViewObject.ShapeAppearance=appearance
    (root/'wrist-cad-continuity-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
