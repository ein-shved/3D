"""Local, bounded tangency of the cap corner to its green side plane.

Only the normal coordinate changes: g_new = g_old * (1 - bump_u*bump_v).
The spline bumps stay in [0,1], so this cannot move the cap past the plane.
Products are formed exactly in Bernstein form, not by point projection.
"""
import math
import json
import numpy as np
import FreeCAD as App
import Part


def bump(knots,mults,degree,position):
    expanded=[k for k,m in zip(knots,mults) for _ in range(m)]
    count=len(expanded)-degree-1
    active=[i for i in range(count) if expanded[i]<=position<=expanded[i+degree+1]]
    poles=[]
    for i in range(count):
        distance=min(abs(i-j) for j in active)
        weight=1. if distance==0 else 0.
        poles.append(App.Vector(weight,0,0))
    curve=Part.BSplineCurve()
    curve.buildFromPolesMultsKnots(poles,mults,knots,False,degree)
    return curve


def adjust_cap(face,normal,height,corner):
    surface=face.Surface.copy()
    us,vs=surface.parameter(corner)
    bounds=face.ParameterRange
    uk,vk=surface.getUKnots(),surface.getVKnots()
    surface.segment(max(uk[0],bounds[0]-.001),min(uk[-1],bounds[1]+.001),
                    max(vk[0],bounds[2]-.001),min(vk[-1],bounds[3]+.001))
    assert surface.UDegree==3 and surface.VDegree==3
    assert not surface.isURational() and not surface.isVRational()
    # Fine, local spans around the corner; the rest of the cap is unchanged.
    for offset in [-.018,-.012,-.008,-.004,0,.004,.008,.012,.018]:
        t=us+offset
        if surface.getUKnots()[0]<t<surface.getUKnots()[-1]:surface.insertUKnot(t,1,1e-12)
    for offset in [-.004,-.003,-.002,-.001,0,.001,.002,.003,.004]:
        t=vs+offset
        if surface.getVKnots()[0]<t<surface.getVKnots()[-1]:surface.insertVKnot(t,1,1e-12)
    wu=bump(surface.getUKnots(),surface.getUMultiplicities(),3,us)
    wv=bump(surface.getVKnots(),surface.getVMultiplicities(),3,vs)
    for t in surface.getUKnots()[1:-1]:
        surface.insertUKnot(t,3,1e-12);wu.insertKnot(t,3,1e-12)
    for t in surface.getVKnots()[1:-1]:
        surface.insertVKnot(t,3,1e-12);wv.insertKnot(t,3,1e-12)
    ku,kv=surface.getUKnots(),surface.getVKnots()
    original=np.array([[tuple(p) for p in row] for row in surface.getPoles()])
    bu=np.array([p.x for p in wu.getPoles()]);bv=np.array([p.x for p in wv.getPoles()])
    n=np.array(tuple(normal))
    elevated=np.zeros((7,4))
    for k in range(7):
        for i in range(4):
            if 0<=k-i<=3:elevated[k,i]=math.comb(3,i)*math.comb(3,k-i)/math.comb(6,k)
    result=np.zeros((6*(len(ku)-1)+1,6*(len(kv)-1)+1,3))
    shift_bound=0.
    for a in range(len(ku)-1):
        for b in range(len(kv)-1):
            p=original[3*a:3*a+4,3*b:3*b+4]
            g=p@n-height
            product=np.zeros((7,7))
            for i in range(4):
                for j in range(4):
                    for x in range(4):
                        for y in range(4):
                            k,l=i+x,j+y
                            scale=(math.comb(3,i)*math.comb(3,x)/math.comb(6,k)*
                                   math.comb(3,j)*math.comb(3,y)/math.comb(6,l))
                            product[k,l]+=scale*g[i,j]*bu[3*a+x]*bv[3*b+y]
            patch=np.einsum('ki,ijc,lj->klc',elevated,p,elevated)-product[:,:,None]*n
            shift_bound=max(shift_bound,float(np.abs(product).max()))
            result[6*a:6*a+7,6*b:6*b+7]=patch
    modified=Part.BSplineSurface()
    modified.buildFromPolesMultsKnots(
        [[App.Vector(*p) for p in row] for row in result],
        [7]+[6]*(len(ku)-2)+[7],[7]+[6]*(len(kv)-2)+[7],
        ku,kv,False,False,6,6)
    edges=[]
    for edge in face.Edges:
        pc,a,b=face.curveOnSurface(edge)
        shape=pc.toShape(modified,a,b)
        if edge.Orientation=='Reversed':shape.reverse()
        edges.append(shape)
    output=Part.Face(modified,Part.Wire(edges))
    output.fix(.0001,.00001,.001)
    assert output.isValid() and len(output.Faces)==1
    uv=modified.parameter(corner)
    assert (modified.value(*uv)-corner).Length<1e-5
    report=dict(method='exact local compression toward the side plane',
                green_plane_normal=list(normal),green_plane_offset_mm=height,
                corner=list(corner),corner_displacement_mm=(modified.value(*uv)-corner).Length,
                original_area_mm2=face.Area,area_mm2=output.Area,
                maximum_displacement_bound_mm=shift_bound,
                bounds_preserved_by_nonnegative_spline_product=True)
    return output,report


def build_corner(doc,root,settings,cached=None):
    source=doc.getObject(settings['source_feature'])
    corner=source.Shape.getElement(settings['corner']).Point
    profile=json.loads((root/'wrist-rest-fit-report.json').read_text())['front_round']
    normal=App.Vector(*profile['terminal_side_plane_normal'])
    if settings.get('native_corner'):
        shape=source.Shape.copy()
        report=dict(method='original rounded cap; obsolete local flattening removed',
                    native_corner=True,area_mm2=shape.Area)
    elif cached is None:
        shape,report=adjust_cap(source.Shape.Faces[0],normal,profile['terminal_side_plane_offset'],corner)
    else:
        shape,report=cached
    obj=doc.getObject('WristRestCornerAdjusted')
    if obj is None:
        obj=doc.addObject('Part::Feature','WristRestCornerAdjusted')
        obj.addProperty('App::PropertyLinkSubHidden','SourceFace','Source')
    obj.Label='Кисть — локальный переход у бокового угла'
    if settings.get('native_corner'):
        obj.Label='Кисть — боковая грань без локальной деформации'
    obj.SourceFace=(source,['Face1'])
    obj.Shape=shape
    obj.recompute()
    doc.WristRestFittedSurfaces.addObject(obj)
    source.Visibility=False
    obj.Visibility=True
    if App.GuiUp:
        obj.ViewObject.ShapeAppearance=source.ViewObject.ShapeAppearance
        obj.ViewObject.Transparency=source.ViewObject.Transparency
        obj.ViewObject.LineColor=source.ViewObject.LineColor
        obj.ViewObject.LineWidth=source.ViewObject.LineWidth
        obj.ViewObject.Deviation=.02
    (root/'wrist-cap-corner-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return obj,report
