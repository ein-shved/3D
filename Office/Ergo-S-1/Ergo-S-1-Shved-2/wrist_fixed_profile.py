"""Translate the unchanged native side profile to the penultimate track point.

This is a tensor sum of the native profile and the short track curve. Every
section is a rigid translation of the source; no frame rotation or shear is
introduced. The existing CAD-tolerance start discrepancy is reconciled by a
constant translation of the guide, leaving the model's upper track untouched.
"""
import json
import math
import numpy as np
import FreeCAD as App
import Part


def build_extension(doc,root,settings):
    fit=json.loads((root/'wrist-rest-fit-report.json').read_text())
    entry=next(s for s in fit['surfaces'] if s['source_face']=='Face3946')
    snapshot=Part.read(str(root/fit['snapshot']))
    old,sourcefront=snapshot.Faces[entry['snapshot_first_face']:entry['snapshot_first_face']+2]
    profile=old.Surface.vIso(old.ParameterRange[2])
    anchor=profile.value(profile.FirstParameter)
    offsets=[point-anchor for point in profile.getPoles()]
    track=doc.getObject(settings['track_feature']).Shape.getElement(settings['extension_edges'][0]['edge'])
    path=track.Curve.copy()
    path.segment(track.FirstParameter,track.LastParameter)
    if settings['extension_edges'][0].get('reverse'):
        path.reverse()
    alignment=anchor-path.value(path.FirstParameter)
    assert alignment.Length<.006
    path.translate(alignment)
    rows=[[point+offset for point in path.getPoles()] for offset in offsets]
    weights=[[u*v for v in path.getWeights()] for u in profile.getWeights()]
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(
        rows,profile.getMultiplicities(),path.getMultiplicities(),
        profile.getKnots(),path.getKnots(),False,False,profile.Degree,path.Degree,weights)
    face=surface.toShape()
    normal=App.Vector(*fit['front_round']['terminal_side_plane_normal'])
    if face.normalAt(.5,(path.FirstParameter+path.LastParameter)/2).dot(normal)<0:
        face.reverse()
    face.check(True)
    # Clean redundant native front knots without changing the existing front.
    frontsurface=sourcefront.Surface
    for i in reversed(range(2,len(frontsurface.getVKnots()))):
        if frontsurface.getVMultiplicities()[i-1]>=frontsurface.VDegree:
            assert frontsurface.removeVKnot(i,frontsurface.VDegree-1,1e-6)
    front=frontsurface.toShape()
    if front.Orientation!=sourcefront.Orientation:
        front.reverse()
    shape=Part.makeShell([old,front,face])
    shape.sewShape()
    assert shape.isValid() and len(shape.Shells)==1 and len(shape.Faces)==3
    shape.check(True)
    deformation=0.;depth_error=0.;gaps=[];angles=[]
    up=App.Vector(*fit['front_round']['average_upper_plane_normal'])
    depth=fit['front_round']['normal_depth_mm']
    for t in np.linspace(path.FirstParameter,path.LastParameter,51):
        t=float(t)
        translation=path.value(t)-anchor
        for u in np.linspace(profile.FirstParameter,profile.LastParameter,31):
            u=float(u)
            deformation=max(deformation,(surface.value(u,t)-profile.value(u)-translation).Length)
        depth_error=max(depth_error,abs((surface.value(0,t)-surface.value(1,t)).dot(up)-depth))
    for u in np.linspace(0,1,101):
        u=float(u)
        gaps.append((old.Surface.value(u,old.ParameterRange[2])-surface.value(u,path.FirstParameter)).Length)
        angles.append(math.degrees(math.asin(min(1.,old.normalAt(u,old.ParameterRange[2]).cross(face.normalAt(u,path.FirstParameter)).Length))))
    assert deformation<1e-8 and depth_error<1e-8
    assert max(gaps)<1e-6 and max(angles)<.3
    report=dict(method='rigid translation of the original profile; fixed world orientation',
                stop_before_long_descent=True,original_side_and_front_preserved=True,
                profile_rotation_deg=0.,maximum_profile_deformation_mm=deformation,
                normal_depth_mm=depth,maximum_normal_depth_error_mm=depth_error,
                upper_track_alignment_mm=alignment.Length,
                end_point=list(surface.value(0,path.LastParameter)),
                maximum_join_gap_mm=max(gaps),maximum_join_tangent_error_deg=max(angles),
                side_shell_face_count=3,bop_check_passed=True,
                base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert report['base_gap_mm']>=.3-1e-6 and report['thumb_gap_mm']>=.3-1e-6
    obj=doc.getObject(settings['source_feature'])
    obj.Shape=shape
    obj.Label='Кисть — неизменный профиль до конца короткого скругления'
    for name in ['SectionAngleToTrack','CornerMode','LowerTransitionShift','TransitionInclination']:
        if name in obj.PropertiesList:
            obj.removeProperty(name)
    for name,kind,value in [
        ('TrackReference','App::PropertyString',settings['track_feature']),
        ('NormalDepth','App::PropertyLength',depth),
        ('OriginalSideSectionRestored','App::PropertyBool',True),
        ('FixedProfileOrientation','App::PropertyBool',True),
        ('ProfileStopPoint','App::PropertyVector',surface.value(0,path.LastParameter)),
    ]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind,name,'Profile')
        setattr(obj,name,value)
        obj.setEditorMode(name,1)
    obj.Visibility=True
    obj.recompute()
    terminal=old.Surface.uIso(1).toShape()
    edge_index=min(range(len(shape.Edges)),key=lambda i:abs(shape.Edges[i].Length-terminal.Length))
    side_index=min(range(len(shape.Faces)),key=lambda i:abs(shape.Faces[i].Area-old.Area))
    doc.WristSideTangentPlane.SourceFace=(obj,['Face'+str(side_index+1)])
    doc.WristSideTangentPlane.ContainingEdge=(obj,['Edge'+str(edge_index+1)])
    for name in ['WristSidePlanarContinuation','WristSideClosingEdge']:
        guide=doc.getObject(name)
        if guide:
            guide.Visibility=False
    (root/'wrist-side-track-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
