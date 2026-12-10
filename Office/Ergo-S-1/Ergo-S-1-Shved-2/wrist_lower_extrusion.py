"""Shorten the native lower face and extrude just the approved corner arc."""
import json
import math
import FreeCAD as App
import Part


def make_lower(original,upper,region,fit_function,doc):
    arc=upper.Edges[7]
    native=original.Surface
    u,v=native.parameter(arc.valueAt(arc.LastParameter))
    u0,u1=native.getUKnots()[0],native.getUKnots()[-1]
    window=native.toShape(u0,u1,v,native.getVKnots()[-1])
    shortened=original.common(window)
    assert shortened.isValid() and len(shortened.Faces)==1
    shortened=shortened.Faces[0]
    direction=(native.value(u1,v)-native.value(u0,v))/(u1-u0)
    extrusion=arc.extrude(direction*1.6)
    assert extrusion.isValid() and len(extrusion.Faces)==1
    face=extrusion.Faces[0]
    midpoint=face.CenterOfMass
    if face.normalAt(*face.Surface.parameter(midpoint)).dot(original.normalAt(*native.parameter(midpoint)))<0:
        face.reverse()
    top=max(range(1,len(face.Edges)+1),key=lambda i:face.Edges[i-1].common(arc).Length)
    recipe=dict(region)
    recipe['preserved_edges']=[top]
    patch,targets=fit_function(doc,face,recipe,.3)
    contacts=sum(edge.common(arc).Length for edge in patch.Edges)
    assert abs(contacts-arc.Length)<1e-5
    candidates=[(a,b) for a in patch.Edges for b in shortened.Edges
                if abs(a.Length-b.Length)<.001 and (a.CenterOfMass-b.CenterOfMass).Length<.001]
    assert len(candidates)==1,len(candidates)
    a,b=candidates[0]
    gaps=[Part.Vertex(p).distToShape(other)[0]
          for edge,other in [(a,b),(b,a)] for p in edge.discretize(Number=31)]
    angles=[]
    for p in a.discretize(Number=11):
        n1=patch.normalAt(*patch.Surface.parameter(p))
        n2=shortened.normalAt(*native.parameter(p))
        angles.append(math.degrees(math.asin(min(1.,n1.cross(n2).Length))))
    assert max(gaps)<1e-5,max(gaps)
    # The imported cap/side seam has about a quarter degree of tangent error.
    assert max(angles)<.5,max(angles)
    report=dict(method='native face shortened; one constant-direction extrusion of the upper arc',
                original_support_preserved=True,trim_v_parameter=v,
                retained_original_area_mm2=shortened.Area,new_patch_area_mm2=patch.Area,
                extrusion_direction=list(direction),upper_contact_length_mm=contacts,
                max_join_gap_mm=max(gaps),max_join_tangent_error_deg=max(angles),
                base_gap_mm=patch.distToShape(doc.Body.Shape)[0],
                thumb_gap_mm=patch.distToShape(doc.ThumbBody.Shape)[0],targets=targets)
    return shortened,patch,report


def apply_lower(doc,root,settings,fit_function,cached=None):
    recipe=json.loads((root/'wrist-rest-fit-recipe.json').read_text())
    region=next(r for r in recipe['regions'] if r['source_face']=='Face3933')
    source=doc.getObject(settings['source_feature'])
    upper=doc.getObject(settings['upper_feature'])
    if cached is not None:
        shortened,patch,report=cached
    elif settings.get('side_edges_parallel_to_green'):
        namespace={}
        script=root/'wrist_lower_parallel.py'
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        baseline=json.loads((root/'wrist-rest-fit-report.json').read_text())
        shortened,patch,report=namespace['make_lower'](
            source.Shape.Faces[0],upper.Shape.Faces[0],region,fit_function,doc,baseline['front_round'])
    else:
        shortened,patch,report=make_lower(source.Shape.Faces[0],upper.Shape.Faces[0],region,fit_function,doc)
    if settings.get('bottom_transition'):
        namespace={}
        script=root/'wrist_lower_bottom.py'
        exec(compile(script.read_text(),str(script),'exec'),namespace)
        shortened,transition=namespace['smooth_bottom'](doc,shortened,settings['bottom_transition'])
        report['bottom_transition']=transition
        report['retained_original_area_mm2']=shortened.Area
    seam_gaps=[Part.Vertex(p).distToShape(shortened)[0]
               for number in [1,2] for p in upper.Shape.Edges[number-1].discretize(Number=31)]
    # The imported cap and side support surfaces differ by about 0.01 mm
    # along their original intersection, despite looser native edge tolerances.
    assert max(seam_gaps)<.02,max(seam_gaps)
    report['maximum_remaining_upper_seam_gap_mm']=max(seam_gaps)
    obj=doc.getObject('WristRestRoundedLowerPatch')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristRestRoundedLowerPatch')
    for name,kind,group in [('UpperContour','App::PropertyLinkSubHidden','Source'),
                            ('OriginalSide','App::PropertyLinkHidden','Source'),
                            ('JoinGap','App::PropertyLength','Measurements'),
                            ('JoinTangentError','App::PropertyAngle','Measurements')]:
        if name not in obj.PropertiesList:
            obj.addProperty(kind,name,group)
    obj.setEditorMode('JoinGap',1)
    obj.setEditorMode('JoinTangentError',1)
    obj.Label='Кисть — нижняя грань под скруглением'
    obj.UpperContour=(upper,['Edge8'])
    obj.OriginalSide=source
    obj.Shape=patch
    obj.JoinGap=report['max_join_gap_mm']
    obj.JoinTangentError=report['max_join_tangent_error_deg']
    source.Shape=shortened
    source.recompute()
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    obj.Visibility=True
    source.Visibility=True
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
