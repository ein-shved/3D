"""Align the rounded side boundary with the corrected wrist underside.

The shared portion uses the exact underside 3-D edge. Keep both original
rounded support surfaces and blend the unshared tail back tangentially.
"""
from pathlib import Path
import json
import FreeCAD as App
import Part
import numpy as np


def compute_alignment(D, source):
    old=source;f1,f2=old.Faces;s=f1.Surface
    floor=D.WristBottomLeftEdgeFit.Shape.Faces[0];common0=floor.Edges[10]
    A,B=[v.Point for v in common0.Vertexes]
    C=f1.Edges[2].Vertexes[-1].Point
    upper=f1.Edges[0].copy();far=f1.Edges[1].copy()
    # Strip pcurves belonging to the floor, retaining exactly its 3-D boundary.
    c=common0.Curve.copy();c.segment(common0.FirstParameter,common0.LastParameter);common=c.toShape()
    # Move only the shared end of the short cross-profile at the far wrist rim.
    e=f1.Edges[3];c=e.Curve.copy();c.segment(e.FirstParameter,e.LastParameter)
    if (c.value(c.FirstParameter)-A).Length<(c.value(c.LastParameter)-A).Length:c.reverse()
    c.setPole(c.NbPoles,A);cross=c.toShape()
    # Blend the unshared tail back to its original position, keeping a tangent join.
    u0,v0=s.parameter(B);h=1e-4
    p0=common0.valueAt(common0.LastParameter-h);um,vm=s.parameter(p0);du=(u0-um)/(v0-vm)
    vEnd=s.parameter(C)[1];vBlend=min(v0+.7,vEnd)
    points=[];params=np.linspace(v0,vEnd,121)
    for v in params:
     if v<vBlend:
      x=(v-v0)/(vBlend-v0);dt=vBlend-v0
      u=(2*x**3-3*x**2+1)*u0+(x**3-2*x**2+x)*dt*du+(-2*x**3+3*x**2)*1.
     else:u=1.
     points.append(s.value(float(u),float(v)))
    points[0]=B;points[-1]=C
    tailcurve=Part.BSplineCurve();tailcurve.interpolate(Points=points,Parameters=list(params),
     InitialTangent=common0.tangentAt(common0.LastParameter),
     FinalTangent=f1.Edges[2].tangentAt(f1.Edges[2].LastParameter),Tolerance=1e-9)
    tail=tailcurve.toShape()
    # Preserve the side supports; the original side used up to 6.65 micron
    # tolerances. An 8 micron modelling tolerance covers the new pcurves.
    TOL=max(.008,max(e.getTolerance(2) for e in f1.Edges))
    for e in [common,tail,cross]:e.fixTolerance(TOL)
    wire=Part.Wire([upper,far,tail,common,cross])
    new1=Part.Face(s,wire)
    new1.fix(.00001,.000001,TOL);new1.fixTolerance(TOL);new1.check(True)
    # The same short cross-profile is shared with the long rounded rear side.
    back=f2.Edges[2];cc=back.Curve.copy();cc.segment(back.FirstParameter,back.LastParameter)
    if (cc.value(cc.FirstParameter)-A).Length>(cc.value(cc.LastParameter)-A).Length:cc.reverse()
    cc.setPole(1,A);backnew=cc.toShape();backnew.fixTolerance(TOL)
    wire2=Part.Wire([f2.Edges[0].copy(),f2.Edges[1].copy(),backnew,cross])
    new2=Part.Face(f2.Surface,wire2);new2.fix(.00001,.000001,TOL);new2.fixTolerance(TOL);new2.check(True)
    result=Part.makeShell([new1,new2]);result.sewShape();result.check(True)

    candidates=[(i,e) for i,e in enumerate(result.Edges,1)
                if abs(e.Length-common0.Length)<1e-6]
    assert len(candidates)==1
    index,shared=candidates[0]
    forward=max(Part.Vertex(p).distToShape(shared)[0]
                for p in common0.discretize(Number=301))
    backward=max(Part.Vertex(p).distToShape(common0)[0]
                 for p in shared.discretize(Number=301))
    assert max(forward,backward)<1e-8
    tangent_error=(common0.tangentAt(common0.LastParameter)-
                   tail.tangentAt(tail.FirstParameter)).Length
    assert tangent_error<1e-8
    assert len(result.Faces)==2 and len(result.Shells)==1
    report=dict(floor_edge=11, side_shared_edge=index,
                shared_length_mm=shared.Length,
                floor_to_side_edge_max_gap_mm=forward,
                side_to_floor_edge_max_gap_mm=backward,
                tail_tangent_error=tangent_error,
                side_support_surfaces_unchanged=True,
                face_count=2, modelling_tolerance_mm=TOL,
                bottom_surface_modified=False, panels_modified=False,
                bop_check_passed=True)
    return result,report


def apply_alignment(doc,shape,report):
    obj=doc.WristRestFitted_Face3946
    appearance=list(obj.ViewObject.ShapeAppearance) if App.GuiUp else None
    obj.Shape=shape
    obj.Label='Кисть — округлая боковина, нижний край согласован с низом'
    # The lower edge now consists of the common wrist span and a smooth tail.
    if 'BottomBoundary' not in obj.PropertiesList:
        obj.addProperty('App::PropertyLinkSub','BottomBoundary','Bottom alignment')
    obj.BottomBoundary=(doc.WristBottomLeftEdgeFit,['Edge11'])
    obj.setEditorMode('BottomBoundary',1)
    obj.recompute()
    if appearance:
        obj.ViewObject.ShapeAppearance=appearance
    obj.Visibility=True
    return obj


def build_alignment(doc,root):
    root=Path(root)
    path=root/'Reference'/'Wrist-Side-Bottom-Alignment-Source.brep'
    if not path.exists():doc.WristRestFitted_Face3946.Shape.exportBrep(str(path))
    shape,report=compute_alignment(doc,Part.read(str(path)))
    shape.exportBrep(str(root/'Reference'/'Wrist-Side-Bottom-Aligned.brep'))
    (root/'wrist-side-bottom-alignment-report.json').write_text(
        json.dumps(report,indent=2)+'\n')
    return apply_alignment(doc,shape,report),report
