"""Extend the existing side to the approved swept rear profile.

The original transverse section is retained in both depth and side-plane
coordinates. A cubic shift across the section fades C2 along the side.
"""
import math
import json
import numpy as np
import FreeCAD as App
import Part


def elevation(degree,extra):
    result=np.zeros((degree+extra+1,degree+1))
    for k in range(degree+extra+1):
        for i in range(degree+1):
            if 0<=k-i<=extra:
                result[k,i]=math.comb(degree,i)*math.comb(extra,k-i)/math.comb(degree+extra,k)
    return result


def extend_side(shell,target,up,normal,height,blend_length):
    original,front=shell.Faces
    native=original.Surface
    assert native.UDegree==2 and native.VDegree==8
    assert len(native.getUKnots())==len(native.getVKnots())==2
    u0,u1=native.getUKnots();v0,v1=native.getVKnots()
    curve=target.Curve.copy()
    curve.segment(target.FirstParameter,target.LastParameter)
    if (curve.value(curve.FirstParameter)-native.value(u0,v0)).Length>1e-5:curve.reverse()
    start,end=curve.value(curve.FirstParameter),curve.value(curve.LastParameter)
    delta=end-native.value(u1,v0)
    assert (start-native.value(u0,v0)).Length<1e-6
    assert abs(delta.dot(up))<1e-7 and abs(delta.dot(normal))<1e-7
    for i in range(101):
        t=i/100
        expected=native.value(u0+(u1-u0)*t,v0)+delta*t**3
        assert (curve.value(curve.FirstParameter+(curve.LastParameter-curve.FirstParameter)*t)-expected).Length<1e-6
    length=native.uIso(u0).toShape().Length
    band=v0+(v1-v0)*min(.8,blend_length/length)
    eu,ev=elevation(2,3),elevation(8,5)
    parts=[];weights=[]
    for a,b,active in [(v0,band,True),(band,v1,False)]:
        piece=native.copy();piece.segment(u0,u1,a,b)
        p=np.array([[tuple(point) for point in row] for row in piece.getPoles()])
        w=np.array(piece.getWeights())
        assert p.shape==(3,9,3)
        neww=eu@w@ev.T
        numerator=np.einsum('ki,ijc,lj->klc',eu,p*w[:,:,None],ev)
        if active:
            product=np.zeros((6,14))
            for i in range(3):
                for j in range(9):
                    for q in range(3):
                        k,l=i+3,j+q
                        scale=(math.comb(2,i)/math.comb(5,k)*
                               math.comb(8,j)*math.comb(5,q)/math.comb(13,l))
                        product[k,l]+=scale*w[i,j]
            numerator+=product[:,:,None]*np.array(tuple(delta))
        parts.append(numerator/neww[:,:,None]);weights.append(neww)
    poles=np.concatenate([parts[0],parts[1][:,1:]],axis=1)
    weights=np.concatenate([weights[0],weights[1][:,1:]],axis=1)
    surface=Part.BSplineSurface()
    surface.buildFromPolesMultsKnots([[App.Vector(*point) for point in row] for row in poles],
                                    [6,6],[14,13,14],[u0,u1],[v0,band,v1],False,False,5,13,weights.tolist())
    side=surface.toShape()
    if side.normalAt((u0+u1)/2,(v0+v1)/2).dot(original.normalAt((u0+u1)/2,(v0+v1)/2))<0:
        side.reverse()
    assert side.isValid() and len(side.Faces)==1
    errors=[];depth_errors=[]
    for i in range(101):
        t=i/100
        errors.append((surface.value(u0+(u1-u0)*t,v0)-curve.value(curve.FirstParameter+(curve.LastParameter-curve.FirstParameter)*t)).Length)
        v=v0+(v1-v0)*t
        before=(native.value(u0,v)-native.value(u1,v)).dot(up)
        after=(surface.value(u0,v)-surface.value(u1,v)).dot(up)
        depth_errors.append(abs(after-before))
    assert max(errors)<1e-6
    assert max(depth_errors)<1e-7
    front_gaps=[];front_angles=[]
    for i in range(51):
        u=u0+(u1-u0)*i/50
        point=surface.value(u,v1)
        front_gaps.append((point-native.value(u,v1)).Length)
        a=side.normalAt(u,v1);b=original.normalAt(u,v1)
        front_angles.append(math.degrees(math.asin(min(1.,a.cross(b).Length))))
    assert max(front_gaps)<1e-7 and max(front_angles)<1e-5
    combined=Part.makeShell([side,front.copy()]);combined.sewShape()
    assert combined.isValid() and len(combined.Faces)==2
    report=dict(method='same side section; C2 longitudinal extension to the approved boundary',
                extension_mm=delta.Length,extension_direction=list(delta),blend_length_mm=blend_length,
                old_side_area_mm2=original.Area,new_side_area_mm2=side.Area,
                maximum_boundary_error_mm=max(errors),maximum_depth_change_mm=max(depth_errors),
                maximum_front_seam_error_mm=max(front_gaps),maximum_front_tangent_change_deg=max(front_angles),
                one_extended_side_face=True,front_round_preserved=True)
    return combined,report


def build_extension(doc,root,settings,cached=None):
    source=doc.getObject(settings['source_feature'])
    if cached is None:
        target=Part.read(str(root/settings['boundary_snapshot'])).Edges[0]
        profile=json.loads((root/'wrist-rest-fit-report.json').read_text())['front_round']
        shape,report=extend_side(source.Shape,target,App.Vector(*profile['average_upper_plane_normal']),
                                  App.Vector(*profile['terminal_side_plane_normal']),
                                  profile['terminal_side_plane_offset'],settings.get('blend_length_mm',12.))
    else:
        shape,report=cached
    assert shape.isValid() and len(shape.Faces)==2
    report.update(base_gap_mm=shape.distToShape(doc.Body.Shape)[0],thumb_gap_mm=shape.distToShape(doc.ThumbBody.Shape)[0])
    assert report['base_gap_mm']>=.3-1e-6 and report['thumb_gap_mm']>=.3-1e-6
    source.Shape=shape
    if 'BoundarySnapshot' not in source.PropertiesList:
        source.addProperty('App::PropertyString','BoundarySnapshot','Extension')
        source.addProperty('App::PropertyLength','SideExtension','Extension')
        source.setEditorMode('SideExtension',1)
    source.BoundarySnapshot=settings['boundary_snapshot']
    preview=doc.getObject('WristSideSofterEdgePreview')
    if preview:
        preview.Visibility=False
    source.SideExtension=report['extension_mm']
    source.recompute()
    source.Visibility=True
    (root/'wrist-side-extension-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return source,report
