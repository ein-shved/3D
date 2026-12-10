"""Short rounded transition tangent to a truly planar long side wall."""
import json
import math
import FreeCAD as App
import Part


def make_transition(doc, root, settings):
    script=root/'wrist_relaxed_transition.py'
    namespace={'__file__':str(script)}
    exec(compile(script.read_text(),str(script),'exec'),namespace)
    names=settings['source_features']
    shapes=[doc.getObject(name).Shape for name in names]
    rounded,report=namespace['make_transition'](shapes,corner_only=True)
    side,upper,cap,lower,continuation,plane=shapes
    q=continuation.Edges[0].valueAt(continuation.Edges[0].FirstParameter)
    s=cap.Edges[5].valueAt(cap.Edges[5].LastParameter)
    def seam_score(edge):
        a=edge.valueAt(edge.FirstParameter);b=edge.valueAt(edge.LastParameter)
        return min((a-q).Length+(b-s).Length,(a-s).Length+(b-q).Length)
    seam=min(rounded.Edges,key=seam_score)
    assert seam_score(seam)<1e-6
    low=lower.Edges[3]
    end=low.getParameterByLength(low.Length*.5)
    # The guide is a sampled polyline. Smooth it below 0.00001 mm error so
    # its many artificial C0 knots do not enter the planar face boundary.
    for count in [17,33,65,129]:
        curve=Part.BSplineCurve()
        parameters=[i/(count-1) for i in range(count)]
        points=[low.valueAt(low.FirstParameter+(end-low.FirstParameter)*u) for u in parameters]
        curve.interpolate(Points=points,Parameters=parameters)
        fit_error=max((curve.value(i/1000)-low.valueAt(low.FirstParameter+(end-low.FirstParameter)*i/1000)).Length for i in range(1001))
        if fit_error<1e-5:
            break
    assert fit_error<1e-5
    trim=curve.toShape()
    wire=Part.Wire(Part.__sortEdges__([seam,continuation.Edges[0],cap.Edges[6],trim]))
    wall=Part.Face(wire)
    assert isinstance(wall.Surface,Part.Plane)
    shell=Part.makeShell([rounded,wall])
    shell.check(True)
    normal=plane.Faces[0].normalAt(0,0)
    plane_origin=plane.Vertexes[0].Point
    wall_error=max(abs(normal.dot(v.Point-plane_origin)) for v in wall.Vertexes)
    assert wall_error<1e-7
    seam_error=[]
    for i in range(41):
        p=seam.valueAt(seam.FirstParameter+(seam.LastParameter-seam.FirstParameter)*i/40)
        nn=rounded.normalAt(*rounded.Surface.parameter(p))
        seam_error.append(math.degrees(math.asin(min(1.,nn.cross(normal).Length))))
    assert max(seam_error)<.02
    joint_angles=[]
    edge=cap.Edges[6];face=cap.Faces[0]
    for i in range(21):
        p=edge.valueAt(edge.FirstParameter+(edge.LastParameter-edge.FirstParameter)*i/20)
        nn=face.normalAt(*face.Surface.parameter(p))
        joint_angles.append(math.degrees(math.acos(min(1.,abs(nn.dot(normal))))))
    report.update(method='short rounded patch and planar green-plane wall',
                  area_mm2=shell.Area,rounded_area_mm2=rounded.Area,wall_area_mm2=wall.Area,
                  face_count=len(shell.Faces),edge_count=len(shell.Edges),
                  shared_seam_length_mm=seam.Length,shared_seam_tangent_error_deg=max(seam_error),
                  wall_plane_error_mm=wall_error,wall_cap_angle_range_deg=[min(joint_angles),max(joint_angles)],
                  lower_boundary_fit_error_mm=fit_error,
                  cap_transition_mm=cap.Edges[5].Length*.4,terminal_blend_mm=0.,
                  original_cap_restored=True,bop_check='passed')
    return shell,report


def build_transition(doc,root,settings,cached=None):
    shape,report=make_transition(doc,root,settings) if cached is None else cached
    shape.check(True)
    assert shape.isValid() and len(shape.Faces)==2
    obj=doc.getObject('WristSideFairTransition')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristSideFairTransition')
        obj.addProperty('App::PropertyLinkList','SourceFeatures','Source')
        obj.addProperty('App::PropertyAngle','SeamTangentError','Measurements')
        obj.addProperty('App::PropertyLength','WallPlaneError','Measurements')
        obj.setEditorMode('SeamTangentError',1)
        obj.setEditorMode('WallPlaneError',1)
    obj.Label='Кисть — короткое скругление и ровная боковая стенка'
    obj.Shape=shape
    obj.SourceFeatures=[doc.getObject(name) for name in settings['source_features']]
    obj.SeamTangentError=report['shared_seam_tangent_error_deg']
    obj.WallPlaneError=report['wall_plane_error_mm']
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    obj.Visibility=True
    doc.WristSidePlanarContinuation.Visibility=False
    if App.GuiUp:
        obj.ViewObject.ShapeAppearance=doc.WristRestCornerAdjusted.ViewObject.ShapeAppearance
        obj.ViewObject.Transparency=0
        obj.ViewObject.LineColor=(.35,.26,.13)
        obj.ViewObject.LineWidth=1.5
        obj.ViewObject.Deviation=.025
    report.update(base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert min(report['base_gap_mm'],report['thumb_gap_mm'])>=.3-1e-6
    (root/'wrist-fair-transition-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
