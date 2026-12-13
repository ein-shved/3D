"""Prismatic C1_R1 cut anchored at the lower front corner of the opening."""
from pathlib import Path
import json
import FreeCAD as App
import Part
import base_bridge_wedge_trial as trial

PARAMETERS=dict(target='C1_R1',source_name='BaseC1RightRims',
    feature_name='BaseC1R1Wedge',reference='C4_R3',
    cache_name='Base-C1-R1-Wedge',report_name='base-c1-r1-wedge-report.json')
ANCHOR=(7.3,8.5,-3.)


def rebuild_cache(root,doc):
    report=trial.rebuild_cache(root,doc,through_stock=True,prismatic=True,
                               anchor_local=ANCHOR,**PARAMETERS)
    root=Path(root)
    shape=Part.read(str(root/'Reference'/PARAMETERS['cache_name']/(PARAMETERS['feature_name']+'.brep')))
    pose=doc.Socket_C1_R1.Placement;inv=pose.inverse()
    point=pose.multVec(App.Vector(*ANCHOR))
    vertices=[(i,v) for i,v in enumerate(shape.Vertexes,1) if (v.Point-point).Length<1e-6]
    assert len(vertices)==1
    width=doc.BaseC1RightRims.C1R1RightRimWidth.Value
    outer_x=7.3+width
    edges=[]
    for i,edge in enumerate(shape.Edges,1):
        if len(edge.Vertexes)!=2:continue
        points=[inv.multVec(v.Point) for v in edge.Vertexes]
        if (all(abs(p.x-outer_x)<1e-5 and abs(p.z+3)<1e-5 for p in points)
                and min(p.y for p in points)<8.5<max(p.y for p in points)):
            edges.append((i,edge))
    assert len(edges)==1
    measured=vertices[0][1].distToShape(edges[0][1])[0]
    assert abs(measured-width)<1e-6
    assert abs(report['angle_to_socket_plane_deg']-90)<1e-8
    source=doc.BaseC1RightRims.Shape
    oldreport=json.loads((root/'base-c1-right-rims-report.json').read_text())
    old=source.Edges[oldreport['preserved_c3_trial_edge']-1]
    match=[i for i,e in enumerate(shape.Edges,1) if abs(e.Length-old.Length)<1e-7
           and (e.CenterOfMass-old.CenterOfMass).Length<1e-7]
    assert len(match)==1
    normal=pose.Rotation.multVec(App.Vector(0,0,1))
    upper=[(i,f) for i,f in enumerate(shape.Faces,1) if isinstance(f.Surface,Part.Plane)
        and abs(abs(f.normalAt(0,0).dot(normal))-1)<1e-9
        and abs(inv.multVec(f.CenterOfMass).z)<1e-5
        and (f.CenterOfMass-pose.Base).Length<12]
    assert len(upper)==1 and len(upper[0][1].Wires)==2
    collisions={name:abs(shape.common(doc.getObject(name).Shape).Volume)
                for name in ['WristBody','ThumbBody']}
    assert all(v<1e-5 for v in collisions.values())
    report.update(from_bottom=True,front_bottom_measurement_vertex=vertices[0][0],
        front_bottom_measurement_edge=edges[0][0],front_bottom_rim_mm=measured,
        lower_anchor_preserved=True,preserved_c3_trial_edge=match[0],
        upper_frame_closed=True,assembly_intersections_mm3=collisions,
        minimum_nominal_lower_rear_rim_mm=width-(17*abs(report['cut_normal_socket'][1]/report['cut_normal_socket'][0])))
    (root/PARAMETERS['report_name']).write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc,root,cascade=True):
    report=trial.apply_cached(doc,root,**PARAMETERS)
    obj=doc.BaseC1R1Wedge
    obj.Label='C1_R1 — призматический клин от нижней точки вверх'
    for prop,kind,value in [('CutAngleToSocketPlanes','App::PropertyAngle',report['angle_to_socket_plane_deg']),
            ('FixedFrontBottomRim','App::PropertyLength',report['front_bottom_rim_mm']),
            ('FromBottom','App::PropertyBool',True),
            ('AnchorLocal','App::PropertyVector',App.Vector(*ANCHOR))]:
        if prop not in obj.PropertiesList:obj.addProperty(kind,prop,'Wedge trial')
        setattr(obj,prop,value);obj.setEditorMode(prop,1)
    if cascade and doc.getObject('BaseC1R2Wedge') is not None:
        from base_c1_column_wedges import apply_cached as apply_remaining
        apply_remaining(doc,root,apply_first=False)
    return report
