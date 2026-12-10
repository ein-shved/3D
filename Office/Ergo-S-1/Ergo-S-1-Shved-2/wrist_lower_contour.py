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
    original=source.Shape.Faces[0]
    arc=upper.Shape.Edges[settings['upper_edges'][0]-1]
    end=arc.valueAt(arc.LastParameter)
    u_cut,v_cut=original.Surface.parameter(end)
    native=original.Surface
    u0,u1=native.getUKnots()[0],native.getUKnots()[-1]
    v1=native.getVKnots()[-1]
    window=native.toShape(u0,u1,v_cut,v1)
    trimmed=original.common(window)
    assert trimmed.isValid() and len(trimmed.Faces)==1
    trimmed=trimmed.Faces[0]
    assert original.Area-trimmed.Area < original.Area*.2
    patch_settings=dict(settings)
    patch_settings['generator_blend_mm']=(arc.valueAt(arc.FirstParameter)-end).Length
    face,report=build_surface(original,upper.Shape.Faces[0],
                              baseline['front_round'],patch_settings)
    region=dict(fit_region)
    region['preserved_edges']=[report['upper_edge_index']]
    shape,targets=fit_region['fit_function'](doc,face,region,.3)
    n=App.Vector(*baseline['front_round']['terminal_side_plane_normal'])
    origin=n*baseline['front_round']['terminal_side_plane_offset']
    up=App.Vector(*baseline['front_round']['average_upper_plane_normal'])
    across=n.cross(up)
    points=[origin+up*a+across*b for a,b in [(-300,-300),(300,-300),(300,300),(-300,300)]]
    tool=Part.Face(Part.makePolygon(points+[points[0]])).extrude(n*600)
    shape=shape.cut(tool)
    assert shape.isValid() and len(shape.Faces)==1
    shape=shape.Faces[0]
    actual_contact=sum(e.common(arc).Length for e in shape.Edges)
    assert abs(actual_contact-arc.Length)<1e-5
    candidate_pairs=[(a,b) for a in shape.Edges for b in trimmed.Edges
                     if (a.CenterOfMass-b.CenterOfMass).Length<.01 and abs(a.Length-b.Length)<.01]
    assert len(candidate_pairs)==1,len(candidate_pairs)
    patch_edge,original_edge=candidate_pairs[0]
    def distances(a,b):
        return [Part.Vertex(p).distToShape(b)[0] for p in a.discretize(Number=31)]
    seam_error=max(distances(patch_edge,original_edge)+distances(original_edge,patch_edge))
    angles=[]
    for point in patch_edge.discretize(Number=11):
        a=shape.normalAt(*shape.Surface.parameter(point))
        b=trimmed.normalAt(*trimmed.Surface.parameter(point))
        angles.append(math.degrees(math.asin(min(1.,a.cross(b).Length))))
    assert seam_error<1e-5,seam_error
    assert max(angles)<.01,angles
    report.update(method='original surface shortened; one new ruled patch below the rounded corner',
                  original_support_preserved=True,trim_v_parameter=v_cut,
                  retained_original_area_mm2=trimmed.Area,
                  new_patch_area_mm2=shape.Area,targets=targets,
                  max_join_gap_mm=seam_error,max_join_tangent_error_deg=max(angles),
                  base_gap_mm=shape.distToShape(doc.Body.Shape)[0],
                  thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    return trimmed,shape,report


def apply_lower(doc,root,settings,fit_function):
    recipe=json.loads((root/'wrist-rest-fit-recipe.json').read_text())
    region=dict(next(r for r in recipe['regions'] if r['source_face']=='Face3933'))
    region['fit_function']=fit_function
    trimmed,patch,report=build_lower(doc,root,settings,region)
    source=doc.getObject(settings['source_feature'])
    upper=doc.getObject(settings['upper_feature'])
    source.Shape=trimmed
    source.recompute()
    obj=doc.getObject('WristRestRoundedLowerPatch')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristRestRoundedLowerPatch')
        obj.addProperty('App::PropertyLinkSubHidden','UpperContour','Source')
        obj.addProperty('App::PropertyLinkHidden','OriginalSide','Source')
        obj.addProperty('App::PropertyLength','JoinGap','Measurements')
        obj.addProperty('App::PropertyAngle','JoinTangentError','Measurements')
        for name in ['JoinGap','JoinTangentError']:
            obj.setEditorMode(name,1)
    obj.Label='Кисть — нижняя грань под скруглением'
    obj.UpperContour=(upper,['Edge'+str(settings['upper_edges'][0])])
    obj.OriginalSide=source
    obj.Shape=patch
    obj.JoinGap=report['max_join_gap_mm']
    obj.JoinTangentError=report['max_join_tangent_error_deg']
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    source.Visibility=True
    obj.Visibility=True
    if App.GuiUp:
        obj.ViewObject.ShapeAppearance=source.ViewObject.ShapeAppearance
        obj.ViewObject.Transparency=source.ViewObject.Transparency
        obj.ViewObject.LineColor=source.ViewObject.LineColor
        obj.ViewObject.LineWidth=source.ViewObject.LineWidth
        obj.ViewObject.Deviation=.02
    report.update(source_feature=source.Name,upper_feature=upper.Name,new_feature=obj.Name)
    (root/'wrist-lower-contour-report.json').write_text(json.dumps(report,indent=2)+'\n')
    path=root/'wrist-contour-blend-report.json'
    contour=json.loads(path.read_text())
    contour.update(neighbor_joint_rebuilt=True,lower_contour_report='wrist-lower-contour-report.json')
    path.write_text(json.dumps(contour,indent=2)+'\n')
    return obj,report
