"""One-socket trial: outward wedge on C3_R1, parallel to the C4 right walls."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part

TARGET = 'C3_R1'
REFERENCE = 'C4_R3'


def rebuild_cache(root, doc, target=TARGET, source_name='BaseExtraWristBolt',
                  feature_name='BaseBridgeWedgeTrial', reference=REFERENCE,
                  cache_name='Base-Bridge-Wedge-Trial',
                  report_name='base-bridge-wedge-trial-report.json',
                  through_stock=False, prismatic=False, anchor_local=None):
    import MeshPart
    root = Path(root)
    source = doc.getObject(source_name).Shape
    pose = doc.getObject('Socket_'+target).Placement
    inv = pose.inverse()
    x = pose.Rotation.multVec(App.Vector(1,0,0))
    ref = doc.getObject('Socket_'+reference).Placement
    m = ref.Rotation.multVec(App.Vector(1,0,0))
    socket_normal=pose.Rotation.multVec(App.Vector(0,0,1))
    if prismatic:
        # Match the edge direction in the reference projection, while keeping
        # the cutting face perpendicular to the socket's seating planes.
        m-=socket_normal*m.dot(socket_normal)
        m.normalize()
    original_faces = []
    for f in source.Faces:
        q = inv.multVec(f.CenterOfMass)
        if (abs(q.x-7.3)<1e-6 and abs(q.y)<9 and -3.1<q.z<.1
                and abs(abs(f.normalAt(0,0).dot(x))-1)<1e-8):
            assert all(abs(inv.multVec(v.Point).x-7.3)<1e-5 for v in f.Vertexes)
            # The imported loft patch is planar but represented as a spline.
            # Use its exact polygon to avoid a degenerate spline-prism boolean.
            points = [v.Point for v in f.OuterWire.OrderedVertexes]
            original_faces.append(Part.Face(Part.makePolygon(points+[points[0]])))
    assert len(original_faces)==2
    prism_anchor=App.Vector(*(anchor_local or (7.3,7,0)))
    offset = (m.dot(pose.multVec(prism_anchor)) if prismatic else
              max(m.dot(v.Point) for f in original_faces for v in f.Vertexes))
    center = pose.multVec(App.Vector(7.3,0,-1.5))
    anchor = center+m*(offset-m.dot(center))
    halfbox = Part.makeBox(80,80,40,App.Vector(-40,-40,-40))
    halfbox.Placement = App.Placement(anchor,App.Rotation(App.Vector(0,0,1),m))
    if through_stock:
        # Carry the same aligning plane through the actual transition stock;
        # stopping at the nominal 3-mm underside would leave a triangular ledge.
        points=[pose.multVec(App.Vector(7.3,y,z)) for y,z in
            [(-7,3),(7,3),(7,-1.5),(8.5,-3),(8.5,-20),(-8.5,-20),(-8.5,-3),(-7,-1.5)]]
        profile=Part.Face(Part.makePolygon(points+[points[0]]))
        tool=profile.extrude(x*8).common(halfbox).removeSplitter()
    else:
        wedges = [f.extrude(x*3).common(halfbox).Solids[0] for f in original_faces]
        tool = wedges[0].fuse(wedges[1]).removeSplitter()
    tool.check(True)
    result = source.cut(tool).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids)==1
    mesh = MeshPart.meshFromShape(Shape=result,LinearDeflection=.05,
                                  AngularDeflection=.16,Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    faces = [(i,f) for i,f in enumerate(result.Faces,1)
        if isinstance(f.Surface,Part.Plane)
        and abs(abs(f.normalAt(0,0).dot(m))-1)<1e-9
        and abs(m.dot(f.CenterOfMass)-offset)<1e-6
        and (f.CenterOfMass-center).Length<12]
    assert len(faces)==1
    face_id, face = faces[0]
    edges = [e for e in face.Edges if len(e.Vertexes)==2
             and all(abs(inv.multVec(v.Point).z)<1e-5 for v in e.Vertexes)]
    assert len(edges)==1
    edge = edges[0]
    edge_id = next(i for i,e in enumerate(result.Edges,1) if e.isSame(edge))
    direction = edge.Vertexes[-1].Point-edge.Vertexes[0].Point
    direction.normalize()
    n = ref.Rotation.multVec(App.Vector(0,0,1))
    projected = direction-n*direction.dot(n)
    projected.normalize()
    ry = ref.Rotation.multVec(App.Vector(0,1,0))
    angle = math.degrees(math.atan2(projected.cross(ry).Length,abs(projected.dot(ry))))
    assert angle<1e-8
    report = dict(target=target,reference=reference,source_name=source_name,
        feature_name=feature_name,source_faces=len(source.Faces),
        source_area=source.Area,result_faces=len(result.Faces),new_face=face_id,
        new_edge=edge_id,projection_angle_deg=angle,
        maximum_upper_contour_cut_mm=max(inv.multVec(v.Point).x-7.3 for v in edge.Vertexes),
        maximum_cut_mm=max(inv.multVec(v.Point).x-7.3 for v in face.Vertexes),
        removed_material_mm3=source.Volume-result.Volume,
        through_actual_stock=through_stock,
        prismatic=prismatic,cut_normal_world=tuple(m),
        cut_normal_socket=tuple(pose.Rotation.inverted().multVec(m)),
        angle_to_socket_plane_deg=math.degrees(math.atan2(m.cross(socket_normal).Length,abs(m.dot(socket_normal)))),
        anchor_local=tuple(prism_anchor) if prismatic else None,
        bop_checked=True,single_closed_solid=True,mesh_closed=True,
        mesh_self_intersections=False,sliced=False)
    refs = root/'Reference'/cache_name
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/(feature_name+'.brep')))
    tool.exportBrep(str(refs/'Wedge.brep'))
    (root/report_name).write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc, root, target=TARGET, source_name='BaseExtraWristBolt',
                 feature_name='BaseBridgeWedgeTrial', reference=REFERENCE,
                 cache_name='Base-Bridge-Wedge-Trial',
                 report_name='base-bridge-wedge-trial-report.json'):
    root = Path(root)
    report = json.loads((root/report_name).read_text())
    body, source = doc.Body,doc.getObject(source_name)
    assert len(source.Shape.Faces)==report['source_faces']
    assert abs(source.Shape.Area-report['source_area'])<.002
    shape = Part.read(str(root/'Reference'/cache_name/(feature_name+'.brep')))
    if App.GuiUp:
        import numpy as np
        settings = {k:getattr(body.ViewObject,k) for k in
            ['LineColor','LineWidth','Transparency','Deviation','PointSize']}
        materials = list(source.ViewObject.ShapeAppearance)
        centers = np.array([tuple(f.CenterOfMass) for f in source.Shape.Faces])
        targets = np.array([tuple(f.CenterOfMass) for f in shape.Faces])
        nearest = np.square(targets[:,None,:]-centers[None,:,:]).sum(axis=2).argmin(axis=1)
        appearance = [materials[min(int(i),len(materials)-1)] if len(materials)>1 else materials[0] for i in nearest]
    obj = doc.getObject(feature_name)
    if obj is None:
        obj = body.newObject('PartDesign::Feature',feature_name)
    obj.Shape,obj.Label = shape,'Проба — клиновидный срез '+target+' по направлению C4'
    for prop,kind,value in [('Source','App::PropertyLink',source),
            ('TargetSocket','App::PropertyLinkGlobal',doc.getObject('Socket_'+target)),
            ('ReferenceSocket','App::PropertyLinkGlobal',doc.getObject('Socket_'+reference)),
            ('ProjectionAngle','App::PropertyAngle',report['projection_angle_deg']),
            ('ThroughActualStock','App::PropertyBool',report.get('through_actual_stock',False)),
            ('Prismatic','App::PropertyBool',report.get('prismatic',False)),
            ('BOPChecked','App::PropertyBool',True)]:
        if prop in obj.PropertiesList and kind=='App::PropertyLinkGlobal' and obj.getTypeIdOfProperty(prop)!=kind:
            obj.removeProperty(prop)
        if prop not in obj.PropertiesList:obj.addProperty(kind,prop,'Wedge trial')
        setattr(obj,prop,value)
        obj.setEditorMode(prop,1)
    obj.recompute()
    body.Tip=obj
    body.recompute()
    if App.GuiUp:
        for view in [body.ViewObject,obj.ViewObject]:
            view.ShapeAppearance=appearance
            for key,value in settings.items():setattr(view,key,value)
        for old in body.Group:old.Visibility=old==obj
    if feature_name=='BaseBridgeWedgeTrial' and doc.getObject('BaseC1RightRims') is not None:
        from base_c1_right_rims import apply_cached as apply_c1_rims
        apply_c1_rims(doc,root)
    return report
