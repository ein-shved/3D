"""Meet the C1_R1 alignment cut with a 45-degree underside relief."""
from pathlib import Path
import json
import math
import FreeCAD as App
import Part
import base_bridge_wedge_trial as trial

PARAMETERS=dict(target='C1_R1',source_name='BaseC1R1Wedge',
    feature_name='BaseC1R1Wedge45',reference='C4_R3',
    cache_name='Base-C1-R1-Wedge-45',report_name='base-c1-r1-wedge-45-report.json')


def rebuild_cache(root,doc):
    import MeshPart
    root=Path(root)
    source=doc.BaseC1R1Wedge.Shape
    pose=doc.Socket_C1_R1.Placement;inv=pose.inverse();rot=pose.Rotation
    reference=doc.Socket_C4_R3.Placement
    m=reference.Rotation.multVec(App.Vector(1,0,0))
    n=rot.multVec(App.Vector(0,0,1));x=rot.multVec(App.Vector(1,0,0))
    previous=json.loads((root/'base-c1-r1-wedge-report.json').read_text())
    ceiling=source.Faces[previous['new_face']-1]
    ledges=[]
    for i,face in enumerate(source.Faces,1):
        q=inv.multVec(face.CenterOfMass)
        if (isinstance(face.Surface,Part.Plane) and face.normalAt(0,0).dot(n)>.999999
                and abs(q.z+3)<1e-5 and q.x>8.49 and abs(q.y)<9):
            shared=[e for e in ceiling.Edges if any(e.isSame(ee) for ee in face.Edges)]
            if shared:ledges.append((i,face,shared))
    assert len(ledges)==1 and len(ledges[0][2])==1
    anchor=ledges[0][2][0].CenterOfMass
    transverse=n-m*n.dot(m);transverse.normalize()
    normal=transverse-m;normal.normalize()
    assert normal.dot(n)>0
    def halfbox(axis,offset):
        center=pose.multVec(App.Vector(7.3,0,-3))
        origin=center+axis*(offset-axis.dot(center))
        box=Part.makeBox(100,100,50,App.Vector(-50,-50,-50))
        box.Placement=App.Placement(origin,App.Rotation(App.Vector(0,0,1),axis))
        return box
    # Continue the original latch-clearance profile below the nominal plate.
    # Its end is determined by the 45-degree plane, not by a fixed Z depth.
    points=[pose.multVec(App.Vector(7.3,y,z)) for y,z in
            [(-7,3),(7,3),(7,-1.5),(8.5,-3),(8.5,-20),(-8.5,-20),(-8.5,-3),(-7,-1.5)]]
    profile=Part.Face(Part.makePolygon(points+[points[0]]))
    tool=profile.extrude(x*8)
    offset=m.dot(ceiling.Vertexes[0].Point)
    tool=tool.common(halfbox(m,offset)).common(
        halfbox(-normal,-normal.dot(anchor))).removeSplitter()
    tool.check(True)
    result=source.cut(tool).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids)==1
    mesh=MeshPart.meshFromShape(Shape=result,LinearDeflection=.05,
                              AngularDeflection=.16,Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    upper=source.Edges[previous['new_edge']-1]
    edges=[(i,e) for i,e in enumerate(result.Edges,1)
           if abs(e.Length-upper.Length)<1e-6 and
           (e.CenterOfMass-upper.CenterOfMass).Length<1e-6]
    assert len(edges)==1
    assert all(min((v.Point-w.Point).Length for w in upper.Vertexes)<1e-6
               for v in edges[0][1].Vertexes)
    faces=[(i,f) for i,f in enumerate(result.Faces,1)
           if isinstance(f.Surface,Part.Plane) and
           abs(abs(f.normalAt(0,0).dot(normal))-1)<1e-9 and
           abs(normal.dot(f.CenterOfMass-anchor))<1e-6]
    assert len(faces)==1
    for f in result.Faces:
        q=inv.multVec(f.CenterOfMass)
        assert not (isinstance(f.Surface,Part.Plane) and f.normalAt(0,0).dot(n)>.999999
                    and abs(q.z+3)<1e-5 and q.x>8.49 and abs(q.y)<9)
    report=dict(target='C1_R1',reference='C4_R3',source_faces=len(source.Faces),
        source_area=source.Area,result_faces=len(result.Faces),
        new_face_45=faces[0][0],new_top_edge=edges[0][0],
        projection_angle_deg=previous['projection_angle_deg'],
        overhang_angle_deg=math.degrees(math.acos(abs(normal.dot(m)))),
        normal_45=tuple(normal),anchor=tuple(anchor),removed_ledge_face=ledges[0][0],
        upper_edge_preserved=True,removed_additional_mm3=source.Volume-result.Volume,
        bop_checked=True,single_closed_solid=True,mesh_closed=True,
        mesh_self_intersections=False,sliced=False)
    refs=root/'Reference'/PARAMETERS['cache_name'];refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/(PARAMETERS['feature_name']+'.brep')))
    tool.exportBrep(str(refs/'Wedge45.brep'))
    (root/PARAMETERS['report_name']).write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc,root):
    report=trial.apply_cached(doc,root,**PARAMETERS)
    obj=doc.BaseC1R1Wedge45
    obj.Label='C1_R1 — встречная нижняя грань 45°'
    if 'OverhangAngle' not in obj.PropertiesList:
        obj.addProperty('App::PropertyAngle','OverhangAngle','Wedge trial')
    obj.OverhangAngle=report['overhang_angle_deg']
    obj.setEditorMode('OverhangAngle',1)
    return report
