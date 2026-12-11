"""Restore the original side section and carry it along the approved upper track.

The upper row is the exact track curve. Quadratic conic cross sections keep
3 mm depth along the average upper normal and finish in the green plane.
The track reference is textual: a document link would create a dependency
cycle through the construction planes derived from the original side.
"""
import json
import math
import numpy as np
import FreeCAD as App
import Part
from wrist_side_transition import basis


def _field(curve, support, t, normal, offset):
    p, tangent = curve.getD1(t)
    n = support.normalAt(*support.Surface.parameter(p))
    lateral = np.array(tuple(tangent.cross(n)))
    lateral /= np.linalg.norm(lateral)
    if lateral @ normal < 0:
        lateral = -lateral
    return lateral * ((offset-normal @ np.array(tuple(p)))/(normal @ lateral))


def _derivative(curve, field, t):
    a, b = curve.FirstParameter, curve.LastParameter
    dt = (b-a)*1e-5
    if t == a:
        return (field(t+dt)-field(t))/dt
    if t == b:
        return (field(t)-field(t-dt))/dt
    return (field(t+dt)-field(t-dt))/(2*dt)


def _sweep(curve, support, normal, offset, up, depth, start, end, da, db):
    poles = np.array([tuple(p) for p in curve.getPoles()])
    weights = np.array(curve.getWeights())
    knots, mults, degree = curve.getKnots(), curve.getMultiplicities(), curve.Degree
    full = np.repeat(knots, mults)
    samples = sorted(set(float(t) for a,b in zip(knots,knots[1:])
                         for t in np.linspace(a,b,2*degree+3)))
    matrix = []
    for t in samples:
        row = basis(full,degree,t)*weights
        matrix.append(row/row.sum())
    matrix = np.array(matrix)
    values = np.array([_field(curve,support,t,normal,offset) for t in samples])
    controls = np.zeros_like(poles)
    controls[0], controls[-1] = start, end
    controls[1] = start+da*(knots[1]-knots[0])/degree*weights[0]/weights[1]
    controls[-2] = end-db*(knots[-1]-knots[-2])/degree*weights[-1]/weights[-2]
    fixed = [0,1,len(poles)-2,len(poles)-1]
    free = list(range(2,len(poles)-2))
    controls[free] = np.linalg.lstsq(matrix[:,free],values-matrix[:,fixed]@controls[fixed],rcond=None)[0]
    # This coefficient identity constrains the whole lower curve, not samples.
    controls += (offset-(poles+controls)@normal)[:,None]*normal
    rows = [poles,poles+controls,poles+controls-(depth+controls@up)[:,None]*up]
    surface = Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(
        [[App.Vector(*p) for p in row] for row in rows],
        [3,3],mults,[0.,1.],knots,False,False,2,degree,
        [[float(w*scale) for w in weights] for scale in [1.,math.sqrt(.5),1.]])
    face = surface.toShape()
    if face.normalAt(.5,(knots[0]+knots[-1])/2).dot(App.Vector(*normal)) < 0:
        face.reverse()
    face.check(True)
    angles, depths, plane_errors = [], [], []
    for t in samples:
        p = surface.value(0,t)
        n = support.normalAt(*support.Surface.parameter(p))
        angles.append(math.degrees(math.asin(min(1.,n.cross(face.normalAt(0,t)).Length))))
        q = surface.value(1,t)
        depths.append((p-q).dot(App.Vector(*up)))
        plane_errors.append(abs(np.array(tuple(q))@normal-offset))
    info = dict(area_mm2=face.Area,max_upper_tangent_error_deg=max(angles),
                minimum_normal_depth_mm=min(depths),maximum_normal_depth_mm=max(depths),
                maximum_green_plane_error_mm=max(plane_errors))
    assert max(angles)<.3, info
    assert max(abs(d-depth) for d in depths)<1e-7, info
    assert max(plane_errors)<1e-7, info
    return face,info


def build_extension(doc, root, settings):
    if settings.get('fixed_profile_to_penultimate'):
        from wrist_fixed_profile import build_extension as build_fixed
        return build_fixed(doc,root,settings)
    if settings.get('normal_sections_with_corner'):
        from wrist_normal_transition import build_extension as build_normal
        return build_normal(doc,root,settings)
    profile = json.loads((root/'wrist-rest-fit-report.json').read_text())['front_round']
    normal = np.array(profile['terminal_side_plane_normal'])
    up = np.array(profile['average_upper_plane_normal'])
    offset = profile['terminal_side_plane_offset']
    depth = profile['normal_depth_mm']
    snapshot = Part.read(str(root/'Reference/WristRest-Fitted-Surfaces.brep'))
    entry = next(s for s in json.loads((root/'wrist-rest-fit-report.json').read_text())['surfaces']
                 if s['source_face']=='Face3946')
    old, front = snapshot.Faces[entry['snapshot_first_face']:entry['snapshot_first_face']+2]
    # Remove redundant C0 knot multiplicities without moving the old front.
    fs = front.Surface
    for i in reversed(range(2,len(fs.getVKnots()))):
        if fs.getVMultiplicities()[i-1]>=fs.VDegree:
            assert fs.removeVKnot(i,fs.VDegree-1,1e-6)
    clean_front = fs.toShape()
    if clean_front.Orientation != front.Orientation:
        clean_front.reverse()
    clean_front.check(True)
    track = doc.getObject(settings['track_feature']).Shape
    paths = []
    for ref in settings['extension_edges']:
        edge = track.getElement(ref['edge'])
        curve = edge.Curve.copy()
        curve.segment(edge.FirstParameter,edge.LastParameter)
        if ref.get('reverse'):
            curve.reverse()
        paths.append((curve,track.ancestorsOfType(edge,Part.Face)[0]))
    s = old.Surface
    start = np.array(tuple(s.getPole(2,1)-s.getPole(1,1)))
    p0 = np.array(tuple(paths[0][0].value(paths[0][0].FirstParameter)))
    start += normal*(offset-normal@p0-normal@start)
    middle = Part.BSplineCurve()
    middle.buildFromPolesMultsKnots(
        [s.getPole(2,j) for j in range(1,s.NbVPoles+1)],s.getVMultiplicities(),s.getVKnots(),
        False,s.VDegree,[s.getWeight(2,j) for j in range(1,s.NbVPoles+1)])
    top = s.uIso(0)
    a = old.ParameterRange[2]
    ds = -np.array(tuple(middle.getD1(a)[1]-top.getD1(a)[1]))/top.getD1(a)[1].Length
    ds -= normal*(normal@ds)
    c0,f0 = paths[0]
    c1,f1 = paths[1]
    field0 = lambda t:_field(c0,f0,t,normal,offset)
    field1 = lambda t:_field(c1,f1,t,normal,offset)
    join = (field0(c0.LastParameter)+field1(c1.FirstParameter))/2
    dj = (_derivative(c0,field0,c0.LastParameter)/c0.getD1(c0.LastParameter)[1].Length+
          _derivative(c1,field1,c1.FirstParameter)/c1.getD1(c1.FirstParameter)[1].Length)/2
    new, diagnostics = [], []
    for i,(c,f) in enumerate(paths):
        a,b = c.FirstParameter,c.LastParameter
        da = (ds if i==0 else dj)*c.getD1(a)[1].Length
        db = dj*c.getD1(b)[1].Length if i==0 else _derivative(c1,field1,b)
        face,info = _sweep(c,f,normal,offset,up,depth,
                          start if i==0 else join,join if i==0 else field1(b),da,db)
        new.append(face)
        diagnostics.append(info)
    inclination = None
    if settings.get('inclined_transition'):
        from wrist_inclined_track import incline_transition
        old,new,inclination = incline_transition(old,new,normal,up,depth,
                                                settings['inclined_transition'].get('blend_length_mm',12.))
        # Audit the final inclined surfaces, rather than reporting the source
        # sweep measurements as if they were the result after the shear.
        for face,info in zip(new,diagnostics):
            a,b=face.ParameterRange[2:]
            depths=[];plane_errors=[]
            for t in np.linspace(a,b,151):
                t=float(t)
                p,q=face.Surface.value(0,t),face.Surface.value(1,t)
                depths.append((p-q).dot(App.Vector(*up)))
                plane_errors.append(abs(np.array(tuple(q))@normal-offset))
            assert max(abs(d-depth) for d in depths)<1e-7
            assert max(plane_errors)<1e-7
            info.update(area_mm2=face.Area,minimum_normal_depth_mm=min(depths),
                        maximum_normal_depth_mm=max(depths),
                        maximum_green_plane_error_mm=max(plane_errors))
    seams = []
    for fa,fb,va,vb in [(old,new[0],old.ParameterRange[2],new[0].ParameterRange[2]),
                         (new[0],new[1],new[0].ParameterRange[3],new[1].ParameterRange[2])]:
        gaps,angles = [],[]
        for u in np.linspace(0,1,51):
            u=float(u)
            gaps.append((fa.Surface.value(u,va)-fb.Surface.value(u,vb)).Length)
            angles.append(math.degrees(math.asin(min(1.,fa.normalAt(u,va).cross(fb.normalAt(u,vb)).Length))))
        seams.append(dict(maximum_gap_mm=max(gaps),maximum_tangent_error_deg=max(angles)))
    assert all(s['maximum_gap_mm']<.006 and s['maximum_tangent_error_deg']<.3 for s in seams),seams
    combined = old
    for face in [clean_front]+new:
        combined = combined.fuse(face,.006)
    combined = Part.makeShell(combined.Faces)
    assert combined.isValid() and len(combined.Faces)==4 and len(combined.Shells)==1
    combined.check(True)
    obj = doc.getObject(settings['source_feature'])
    obj.Shape = combined
    obj.Label = 'Кисть — боковина вдоль плавного трека · 3 мм'
    for name,kind,value in [('TrackReference','App::PropertyString',settings['track_feature']),
                             ('NormalDepth','App::PropertyLength',depth),
                             ('OriginalSideSectionRestored','App::PropertyBool',True)]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind,name,'Profile')
        setattr(obj,name,value)
        obj.setEditorMode(name,1)
    obj.Visibility = True
    if inclination:
        for name,kind,value in [('LowerTransitionShift','App::PropertyLength',inclination['lower_transition_shift_mm']),
                                ('TransitionInclination','App::PropertyAngle',inclination['section_inclination_deg'])]:
            if name not in obj.PropertiesList:
                obj.addProperty(kind,name,'Profile')
            setattr(obj,name,value)
            obj.setEditorMode(name,1)
    obj.recompute()
    # Refresh the persistent subelement names after the shell gained two faces.
    # The original terminal edge and side support remain geometrically intact.
    side_index = min(range(len(combined.Faces)),key=lambda i:abs(combined.Faces[i].Area-old.Area))
    terminal = old.Surface.uIso(1).toShape()
    edge_index = min(range(len(combined.Edges)),key=lambda i:abs(combined.Edges[i].Length-terminal.Length))
    plane = doc.getObject('WristSideTangentPlane')
    plane.SourceFace = (obj,['Face'+str(side_index+1)])
    plane.ContainingEdge = (obj,['Edge'+str(edge_index+1)])
    for name in ['WristSidePlanarContinuation','WristSideClosingEdge']:
        guide = doc.getObject(name)
        if guide:
            guide.Visibility = False
    report = dict(original_side_section_restored=True,normal_depth_mm=depth,
                  extension_track=settings['extension_edges'],new_face_count=2,side_shell_face_count=4,
                  seams=seams,sweeps=diagnostics,valid=True,bop_check_passed=True,
                  inclination=inclination,
                  base_gap_mm=combined.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=combined.distToShape(doc.ThumbBody.Shape)[0])
    assert report['base_gap_mm']>=.3-1e-6 and report['thumb_gap_mm']>=.3-1e-6,report
    (root/'wrist-side-track-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
