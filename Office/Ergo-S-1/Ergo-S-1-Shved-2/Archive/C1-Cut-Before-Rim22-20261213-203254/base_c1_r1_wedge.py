"""Extrude the C1_R1 triangular cut perpendicular to its seating planes."""
from pathlib import Path
import json
import FreeCAD as App
import Part
import base_bridge_wedge_trial as trial

PARAMETERS=dict(target='C1_R1',source_name='BaseC1RightRims',
    feature_name='BaseC1R1Wedge',reference='C4_R3',
    cache_name='Base-C1-R1-Wedge',report_name='base-c1-r1-wedge-report.json')


def rebuild_cache(root,doc):
    report=trial.rebuild_cache(root,doc,through_stock=True,prismatic=True,**PARAMETERS)
    root=Path(root)
    shape=Part.read(str(root/'Reference'/PARAMETERS['cache_name']/(PARAMETERS['feature_name']+'.brep')))
    pose=doc.Socket_C1_R1.Placement;inv=pose.inverse()
    point=pose.multVec(App.Vector(7.3,8.5,-3))
    vertices=[(i,v) for i,v in enumerate(shape.Vertexes,1) if (v.Point-point).Length<1e-6]
    assert len(vertices)==1
    outer_x=7.3+doc.BaseC1RightRims.RightRimWidth.Value
    edges=[]
    for i,edge in enumerate(shape.Edges,1):
        if len(edge.Vertexes)!=2:continue
        points=[inv.multVec(v.Point) for v in edge.Vertexes]
        if (all(abs(p.x-outer_x)<1e-5 and abs(p.z+3)<1e-5 for p in points)
                and min(p.y for p in points)<8.5<max(p.y for p in points)):
            edges.append((i,edge))
    assert len(edges)==1
    width=vertices[0][1].distToShape(edges[0][1])[0]
    assert abs(width-doc.BaseC1RightRims.RightRimWidth.Value)<1e-6
    assert abs(report['angle_to_socket_plane_deg']-90)<1e-8
    report.update(front_bottom_measurement_vertex=vertices[0][0],
        front_bottom_measurement_edge=edges[0][0],front_bottom_rim_mm=width,
        fixed_front_bottom_point_preserved=True)
    (root/PARAMETERS['report_name']).write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc,root):
    report=trial.apply_cached(doc,root,**PARAMETERS)
    obj=doc.BaseC1R1Wedge
    obj.Label='C1_R1 — призматический клин, перпендикулярно плоскости сокета'
    for prop,value in [('CutAngleToSocketPlanes',report['angle_to_socket_plane_deg']),
                       ('FixedFrontBottomRim',report['front_bottom_rim_mm'])]:
        if prop not in obj.PropertiesList:
            obj.addProperty('App::PropertyAngle' if prop=='CutAngleToSocketPlanes' else 'App::PropertyLength',prop,'Wedge trial')
        setattr(obj,prop,value);obj.setEditorMode(prop,1)
    return report
