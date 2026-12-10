"""Trim only selected wrist faces on the anatomical C1 side of the red plane."""
import json
import FreeCAD as App
import Part


def checked_face(face):
    try:
        face.check(True)
        return face,False
    except ValueError as exc:
        if 'SelfIntersect' in str(exc):
            raise
    # Some imported faces have a coarse 3D polyline and inconsistent 3D
    # curves. Recreate those curves from their pcurves on the same surface.
    surface=face.Surface
    edges=[]
    for original in face.OuterWire.OrderedEdges:
        curve,a,b=face.curveOnSurface(original)
        if type(curve).__name__=='Line2d':
            segment=Part.Geom2d.BSplineCurve2d()
            segment.buildFromPolesMultsKnots([curve.value(a),curve.value(b)],
                                             [2,2],[a,b],False,1)
            curve=segment
        else:
            curve=curve.copy()
            curve.segment(a,b)
        edge=curve.toShape(surface)
        edge.limitTolerance(.025)
        if original.Orientation=='Reversed':
            edge.reverse()
        edges.append(edge)
    result=Part.Face(surface,Part.Wire(edges))
    uv=surface.parameter(face.CenterOfMass)
    if result.normalAt(*uv).dot(face.normalAt(*uv))<0:
        result.reverse()
    assert abs(result.Area-face.Area)<1e-6
    for tolerance in [1e-6,1e-5,1e-4,.001,.005,.01,.025]:
        candidate=result.copy()
        candidate.limitTolerance(0.,tolerance)
        try:
            candidate.check(True)
            return candidate,True
        except ValueError:
            continue
    raise RuntimeError('Cannot repair the native boundary representation')


def compute_trim(doc,settings):
    plane=doc.getObject(settings['plane_feature'])
    anchor=plane.ThroughPoint
    normal=plane.Shape.Faces[0].normalAt(0,0)
    normal.normalize()
    keep_normal=normal*settings['keep_sign']
    # Anatomical left is the C1 side; retain the main keyboard and thumb side.
    assert keep_normal.dot(doc.Body.Shape.Solids[0].CenterOfMass-anchor)>0
    assert keep_normal.dot(doc.ThumbBody.Shape.Solids[0].CenterOfMass-anchor)>0
    u=plane.Shape.Vertexes[1].Point-plane.Shape.Vertexes[0].Point
    u-=normal*u.dot(normal)
    u.normalize()
    v=keep_normal.cross(u)
    span=500.
    corners=[anchor+u*a+v*b for a,b in
             [(-span,-span),(span,-span),(span,span),(-span,span)]]
    keeper=Part.Face(Part.makePolygon(corners+[corners[0]])).extrude(keep_normal*span)
    outputs=[]
    reports=[]
    for target in settings['targets']:
        source=doc.getObject(target['source_feature'])
        selected=set(target['faces'])
        faces=[]
        face_reports=[]
        for i,face in enumerate(source.Shape.Faces,1):
            name='Face'+str(i)
            if name not in selected:
                faces.append(face)
                continue
            cut=face.common(keeper)
            kept=[]
            repaired=False
            minimum=0.
            for piece in cut.Faces:
                piece,fixed=checked_face(piece)
                repaired|=fixed
                minimum=min(minimum,min(keep_normal.dot(p-anchor)
                            for edge in piece.Edges for p in edge.discretize(Number=101)))
                kept.append(piece)
            assert minimum>-2e-6
            area=sum(f.Area for f in kept)
            faces.extend(kept)
            face_reports.append(dict(source_face=name,original_area_mm2=face.Area,
                                     kept_area_mm2=area,removed_area_mm2=face.Area-area,
                                     minimum_kept_side_offset_mm=minimum,
                                     native_boundary_representation_rebuilt=repaired,
                                     support_surface_preserved=True))
        if len(faces)>1:
            shape=Part.makeShell(faces)
        elif faces:
            shape=faces[0]
        else:
            shape=Part.Shape()
        if faces:
            assert shape.isValid()
            shape.check(True)
        outputs.append((target,shape))
        reports.append(dict(source_feature=source.Name,output_feature=target['output_feature'],
                            result_empty=not bool(faces),faces=face_reports))
    return outputs,dict(plane_feature=plane.Name,keep_sign=settings['keep_sign'],
                        removed_side='C1 / little-finger side, along the hand toward the keys',
                        targets=reports,bop_check='passed')


def build_trim(doc,root,settings,cached=None):
    outputs,report=compute_trim(doc,settings) if cached is None else cached
    objects=[]
    for target,shape in outputs:
        source=doc.getObject(target['source_feature'])
        obj=doc.getObject(target['output_feature'])
        if shape.isNull():
            if obj:
                doc.removeObject(obj.Name)
            source.Visibility=False
            continue
        if obj is None:
            obj=doc.addObject('Part::Feature',target['output_feature'])
            obj.addProperty('App::PropertyLink','Source','Source')
            obj.addProperty('App::PropertyStringList','SelectedFaces','Source')
            obj.addProperty('App::PropertyLink','CuttingPlane','Source')
        obj.Label=target['label']
        obj.Source=source
        obj.SelectedFaces=target['faces']
        obj.CuttingPlane=doc.getObject(settings['plane_feature'])
        obj.Shape=shape
        obj.recompute()
        doc.WristRestFittedSurfaces.addObject(obj)
        source.Visibility=False
        obj.Visibility=True
        if App.GuiUp:
            obj.ViewObject.ShapeAppearance=source.ViewObject.ShapeAppearance
            obj.ViewObject.Transparency=source.ViewObject.Transparency
            obj.ViewObject.LineColor=source.ViewObject.LineColor
            obj.ViewObject.LineWidth=1.5
            obj.ViewObject.Deviation=.025
        objects.append(obj)
    (root/'wrist-red-plane-trim-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return objects,report
