"""C1_R1 right-wall notch: front parallel to the bed, rear at 45 degrees.

Front/back follow the user, not the camera: fingers point forward, wrist back.
The intended printing bed is parallel to the reference C4 right walls.
"""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part
import base_bridge_wedge_trial as trial

PARAMETERS=dict(target='C1_R1',source_name='BaseBridgeWedgeTrial',
    feature_name='BaseC1R1Wedge45',reference='C4_R3',
    cache_name='Base-C1-R1-Wedge-45',report_name='base-c1-r1-wedge-45-report.json')


def rebuild_cache(root,doc):
    import MeshPart
    root=Path(root)
    # Rebuild C1 from the untouched socket, retaining the original C3 trial.
    source=doc.BaseBridgeWedgeTrial.Shape
    pose=doc.Socket_C1_R1.Placement;inv=pose.inverse();rot=pose.Rotation
    ref=doc.Socket_C4_R3.Placement
    m=ref.Rotation.multVec(App.Vector(1,0,0))
    forward=rot.multVec(App.Vector(0,1,0))
    x=rot.multVec(App.Vector(1,0,0))
    across=forward-m*forward.dot(m);across.normalize()
    rear_normal=across-m;rear_normal.normalize()
    front_anchor=pose.multVec(App.Vector(7.3,7,0))
    rear_anchor=pose.multVec(App.Vector(7.3,-7,0))
    def halfbox(axis,offset):
        center=pose.multVec(App.Vector(7.3,0,-3))
        origin=center+axis*(offset-axis.dot(center))
        box=Part.makeBox(100,100,50,App.Vector(-50,-50,-50))
        box.Placement=App.Placement(origin,App.Rotation(App.Vector(0,0,1),axis))
        return box
    # Carry the opening/latch profile through the actual stock, not just 3 mm.
    points=[pose.multVec(App.Vector(7.3,y,z)) for y,z in
            [(-7,3),(7,3),(7,-1.5),(8.5,-3),(8.5,-20),(-8.5,-20),(-8.5,-3),(-7,-1.5)]]
    profile=Part.Face(Part.makePolygon(points+[points[0]]))
    tool=profile.extrude(x*8)
    tool=tool.common(halfbox(m,m.dot(front_anchor))).common(
        halfbox(-rear_normal,-rear_normal.dot(rear_anchor))).removeSplitter()
    tool.check(True)
    result=source.cut(tool).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids)==1
    mesh=MeshPart.meshFromShape(Shape=result,LinearDeflection=.05,
                              AngularDeflection=.16,Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    def find_face(normal,anchor):
        matches=[(i,f) for i,f in enumerate(result.Faces,1)
            if isinstance(f.Surface,Part.Plane) and
            abs(abs(f.normalAt(0,0).dot(normal))-1)<1e-9 and
            abs(normal.dot(f.CenterOfMass-anchor))<1e-6]
        assert len(matches)==1
        return matches[0]
    front_id,front=find_face(m,front_anchor)
    rear_id,rear=find_face(rear_normal,rear_anchor)
    shared=[e for e in front.Edges if any(e.isSame(ee) for ee in rear.Edges)]
    assert len(shared)==1
    shared_id=next(i for i,e in enumerate(result.Edges,1) if e.isSame(shared[0]))
    def top_edges(face):
        return [i for i,e in enumerate(result.Edges,1) if
            any(e.isSame(ee) for ee in face.Edges) and len(e.Vertexes)==2 and
            all(abs(inv.multVec(v.Point).z)<1e-5 for v in e.Vertexes)]
    front_edges,rear_edges=top_edges(front),top_edges(rear)
    assert front_edges and rear_edges
    def angle(normal):
        return math.degrees(math.atan2(normal.cross(m).Length,abs(normal.dot(m))))
    assert angle(front.normalAt(0,0))<1e-8
    assert abs(angle(rear.normalAt(0,0))-45)<1e-8
    report=dict(target='C1_R1',reference='C4_R3',source_name='BaseBridgeWedgeTrial',
        source_faces=len(source.Faces),source_area=source.Area,
        result_faces=len(result.Faces),front_face=front_id,rear_face=rear_id,
        front_top_edges=front_edges,rear_top_edges=rear_edges,
        common_edge=shared_id,normal_front=tuple(m),normal_rear=tuple(rear_normal),
        front_anchor=tuple(front_anchor),rear_anchor=tuple(rear_anchor),
        front_angle_deg=angle(front.normalAt(0,0)),rear_angle_deg=angle(rear.normalAt(0,0)),
        projection_angle_deg=0,removed_mm3=source.Volume-result.Volume,
        direction_convention='front=toward fingertips, rear=toward wrist',
        no_added_material=True,bop_checked=True,single_closed_solid=True,
        mesh_closed=True,mesh_self_intersections=False,sliced=False)
    refs=root/'Reference'/PARAMETERS['cache_name'];refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/(PARAMETERS['feature_name']+'.brep')))
    tool.exportBrep(str(refs/'Wedge45.brep'))
    (root/PARAMETERS['report_name']).write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc,root):
    report=trial.apply_cached(doc,root,**PARAMETERS)
    obj=doc.BaseC1R1Wedge45
    obj.Label='C1_R1 — передняя грань 0°, задняя 45° к столу печати'
    for prop,value in [('FrontAngle',report['front_angle_deg']),
                       ('RearAngle',report['rear_angle_deg']),
                       ('OverhangAngle',report['rear_angle_deg'])]:
        if prop not in obj.PropertiesList:
            obj.addProperty('App::PropertyAngle',prop,'Wedge trial')
        setattr(obj,prop,value);obj.setEditorMode(prop,1)
    return report
