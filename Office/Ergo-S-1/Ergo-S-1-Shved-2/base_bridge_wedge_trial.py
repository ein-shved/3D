"""One-socket trial: outward wedge on C3_R1, parallel to the C4 right walls."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part

TARGET = 'C3_R1'
REFERENCE = 'C4_R3'


def rebuild_cache(root, doc):
    import MeshPart
    root = Path(root)
    source = doc.BaseExtraWristBolt.Shape
    pose = doc.getObject('Socket_'+TARGET).Placement
    inv = pose.inverse()
    x = pose.Rotation.multVec(App.Vector(1,0,0))
    ref = doc.getObject('Socket_'+REFERENCE).Placement
    m = ref.Rotation.multVec(App.Vector(1,0,0))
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
    offset = max(m.dot(v.Point) for f in original_faces for v in f.Vertexes)
    center = pose.multVec(App.Vector(7.3,0,-1.5))
    anchor = center+m*(offset-m.dot(center))
    halfbox = Part.makeBox(80,80,40,App.Vector(-40,-40,-40))
    halfbox.Placement = App.Placement(anchor,App.Rotation(App.Vector(0,0,1),m))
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
    report = dict(target=TARGET,reference=REFERENCE,source_faces=len(source.Faces),
        source_area=source.Area,result_faces=len(result.Faces),new_face=face_id,
        new_edge=edge_id,projection_angle_deg=angle,
        maximum_upper_contour_cut_mm=max(inv.multVec(v.Point).x-7.3 for v in edge.Vertexes),
        maximum_cut_mm=max(inv.multVec(v.Point).x-7.3 for v in face.Vertexes),
        removed_material_mm3=source.Volume-result.Volume,
        bop_checked=True,single_closed_solid=True,mesh_closed=True,
        mesh_self_intersections=False,sliced=False)
    refs = root/'Reference/Base-Bridge-Wedge-Trial'
    refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/'BaseBridgeWedgeTrial.brep'))
    tool.exportBrep(str(refs/'Wedge.brep'))
    (root/'base-bridge-wedge-trial-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc, root):
    root = Path(root)
    report = json.loads((root/'base-bridge-wedge-trial-report.json').read_text())
    body, source = doc.Body,doc.BaseExtraWristBolt
    assert len(source.Shape.Faces)==report['source_faces']
    assert abs(source.Shape.Area-report['source_area'])<.002
    shape = Part.read(str(root/'Reference/Base-Bridge-Wedge-Trial/BaseBridgeWedgeTrial.brep'))
    if App.GuiUp:
        settings = {k:getattr(body.ViewObject,k) for k in
            ['LineColor','LineWidth','Transparency','Deviation','PointSize']}
        materials = list(source.ViewObject.ShapeAppearance)
        centers = [f.CenterOfMass for f in source.Shape.Faces]
        appearance = [materials[min(range(len(centers)),key=lambda j:
            (centers[j]-f.CenterOfMass).Length)] if len(materials)>1 else materials[0]
            for f in shape.Faces]
    obj = doc.getObject('BaseBridgeWedgeTrial')
    if obj is None:
        obj = body.newObject('PartDesign::Feature','BaseBridgeWedgeTrial')
    obj.Shape,obj.Label = shape,'Проба — клиновидный срез C3_R1 по направлению C4'
    for prop,kind,value in [('Source','App::PropertyLink',source),
            ('TargetSocket','App::PropertyLink',doc.getObject('Socket_'+TARGET)),
            ('ReferenceSocket','App::PropertyLink',doc.getObject('Socket_'+REFERENCE)),
            ('ProjectionAngle','App::PropertyAngle',report['projection_angle_deg']),
            ('BOPChecked','App::PropertyBool',True)]:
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
    if doc.getObject('BaseBridgeWedges') is not None:
        from base_bridge_wedges import apply_cached as apply_all_wedges
        apply_all_wedges(doc,root)
    return report
