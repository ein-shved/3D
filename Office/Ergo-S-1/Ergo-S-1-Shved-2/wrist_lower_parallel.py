"""Sweep the approved rounded corner between planes parallel to the side plane."""
import math
import FreeCAD as App
import Part


def make_lower(original,upper,region,fit_function,doc,reference):
    arc=upper.Edges[7]
    start,end=arc.valueAt(arc.FirstParameter),arc.valueAt(arc.LastParameter)
    normal=App.Vector(*reference['terminal_side_plane_normal'])
    up=App.Vector(*reference['average_upper_plane_normal'])
    green_offset=reference['terminal_side_plane_offset']
    offset=normal.dot(end)
    assert abs(normal.dot(start)-green_offset)<1e-6
    origin=normal*offset
    across=normal.cross(up)
    points=[origin+up*a+across*b for a,b in [(-300,-300),(300,-300),(300,300),(-300,300)]]
    plane=Part.Face(Part.makePolygon(points+[points[0]]))
    shortened=original.cut(plane.extrude(normal*600))
    assert shortened.isValid() and len(shortened.Faces)==1
    shortened=shortened.Faces[0]
    native=original.Surface
    u0,u1=native.getUKnots()[0],native.getUKnots()[-1]
    # The imported bicubic is linear in U. Continue that exact ruled support
    # below the eventual base cut, so both sides can end on the Face41 plane.
    assert native.NbUPoles==4 and not native.isURational() and not native.isVRational()
    extended_end=u1+.5
    rows=[[],[]]
    for j in range(1,native.NbVPoles+1):
        a,b=native.getPole(1,j),native.getPole(4,j)
        for i in [2,3]:
            assert (native.getPole(i,j)-(a+(b-a)*((i-1)/3))).Length<1e-8
        rows[0].append(a)
        rows[1].append(a+(b-a)*((extended_end-u0)/(u1-u0)))
    extension=Part.BSplineSurface()
    extension.buildFromPolesMultsKnots(rows,[2,2],native.getVMultiplicities(),
                                     [u0,extended_end],native.getVKnots(),False,False,1,native.VDegree)
    section=extension.toShape().section(plane)
    assert section.Edges
    edge=min(section.Edges,key=lambda edge:Part.Vertex(end).distToShape(edge)[0])
    assert Part.Vertex(end).distToShape(edge)[0]<1e-5
    path=edge.Curve.copy()
    if not isinstance(path,Part.BSplineCurve):
        path=edge.toNurbs().Edges[0].Curve.copy()
    parameter=path.parameter(end)
    finish=min([edge.FirstParameter,edge.LastParameter],key=lambda t:path.value(t).z)
    assert path.value(finish).z<end.z-8
    path.segment(min(parameter,finish),max(parameter,finish))
    if (path.value(path.FirstParameter)-end).Length>(path.value(path.LastParameter)-end).Length:
        path.reverse()
    delta=end-path.value(path.FirstParameter)
    for i,pole in enumerate(path.getPoles(),1):
        path.setPole(i,pole+delta)
    contour=arc.Curve.copy()
    contour.segment(arc.FirstParameter,arc.LastParameter)
    weights=[[a*b for b in contour.getWeights()] for a in path.getWeights()]
    poles=[[a+b-end for b in contour.getPoles()] for a in path.getPoles()]
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots(poles,path.getMultiplicities(),contour.getMultiplicities(),
                                    path.getKnots(),contour.getKnots(),False,False,
                                    path.Degree,contour.Degree,weights)
    face=surface.toShape()
    assert face.isValid() and len(face.Faces)==1
    center=face.CenterOfMass
    if face.normalAt(*face.Surface.parameter(center)).dot(original.normalAt(*native.parameter(center)))<0:
        face.reverse()
    top=max(range(1,len(face.Edges)+1),key=lambda i:face.Edges[i-1].common(arc).Length)
    fitting=dict(region)
    fitting['preserved_edges']=[top]
    patch,targets=fit_function(doc,face,fitting,.3)
    contact=sum(edge.common(arc).Length for edge in patch.Edges)
    assert abs(contact-arc.Length)<1e-5
    candidates=[(a,b) for a in patch.Edges for b in shortened.Edges
                if abs(a.Length-b.Length)<.001 and (a.CenterOfMass-b.CenterOfMass).Length<.001]
    assert len(candidates)==1,len(candidates)
    a,b=candidates[0]
    gaps=[Part.Vertex(p).distToShape(other)[0]
          for edge,other in [(a,b),(b,a)] for p in edge.discretize(Number=31)]
    angles=[]
    for p in a.discretize(Number=21):
        na=patch.normalAt(*patch.Surface.parameter(p))
        nb=shortened.normalAt(*native.parameter(p))
        angles.append(math.degrees(math.asin(min(1.,na.cross(nb).Length))))
    assert max(gaps)<1e-5,max(gaps)
    sides=[]
    for offset_value in [green_offset,offset]:
        choices=[]
        for i,edge in enumerate(patch.Edges,1):
            error=max(abs(normal.dot(p)-offset_value) for p in edge.discretize(Number=51))
            if error<1e-5:
                choices.append((edge.Length,i,error))
        assert choices,(offset_value,[(e.Length) for e in patch.Edges])
        _,number,error=max(choices)
        sides.append(dict(edge=number,plane_offset_mm=offset_value,max_plane_error_mm=error))
    report=dict(method='unchanged upper arc swept along the native parallel-plane intersection',
                original_support_preserved=True,retained_original_area_mm2=shortened.Area,
                new_patch_area_mm2=patch.Area,upper_contact_length_mm=contact,
                max_join_gap_mm=max(gaps),max_join_tangent_error_deg=max(angles),
                side_plane_normal=list(normal),side_planes=sides,
                green_plane_offset_mm=green_offset,
                parallel_plane_offset_from_green_mm=offset-green_offset,
                targets=targets,base_gap_mm=patch.distToShape(doc.Body.Shape)[0],
                thumb_gap_mm=patch.distToShape(doc.ThumbBody.Shape)[0])
    return shortened,patch,report
