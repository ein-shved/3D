"""Rebuild the C1 right stock boundaries and their shared neighbouring faces.

No added blocks and no changes to socket placements, openings, Thumb or wrist.
Only the selected stock vertices and their native planar faces are rebuilt.
"""
from pathlib import Path
import json
import numpy as np
import FreeCAD as App
import Part


def signature(shape):
    return dict(faces=len(shape.Faces),area=shape.Area,volume=shape.Volume)


def rebuild_cache(root,doc,config_name='base-c1-right-rims.json',
                  cache_name='Base-C1-Right-Rims',feature_name='BaseC1RightRims',
                  report_name='base-c1-right-rims-report.json'):
    import MeshPart
    root=Path(root)
    p=json.loads((root/config_name).read_text())
    source=doc.getObject(p['source']).Shape
    vertices,edges,faces=source.Vertexes,source.Edges,source.Faces
    keys=[doc.getObject('Socket_C%d_R%d'%(p['column'],i)) for i in range(1,5)]
    def rim(key):return p.get('right_rim_overrides',{}).get(key.Label,p['right_rim'])
    anchors=[]
    for vertex in vertices:
        for row,key in enumerate(keys,1):
            q=key.Placement.inverse().multVec(vertex.Point)
            ymin=-p['half_patch_y']-p['join_overlap_allowance']-(p['terminal_extension'] if row==4 else 0)
            ymax=p['half_patch_y']+p['join_overlap_allowance']+(p['terminal_extension'] if row==1 else 0)
            if (abs(q.x-p['original_right_boundary'])<1e-5 and
                    (abs(q.z)<1e-5 or abs(q.z+p['plate_depth'])<1e-5) and ymin<=q.y<=ymax):
                shift=key.Placement.Rotation.multVec(App.Vector(rim(key)-p['original_rim'],0,0))
                anchors.append((vertex.Point,shift));break
    assert len(anchors)==16
    moved={};cluster_count=0;maximum_cluster_distance=0
    for vertex in vertices:
        distance,point,shift=min(((vertex.Point-a).Length,a,shift) for a,shift in anchors)
        if distance<p['junction_cleanup_radius']:
            moved[vertex.hashCode()]=point+shift
            if distance>1e-6:
                cluster_count+=1;maximum_cluster_distance=max(maximum_cluster_distance,distance)
    def pointkey(point):return tuple(round(x,7) for x in point)
    point_map={pointkey(v.Point):moved[v.hashCode()] for v in vertices if v.hashCode() in moved}
    def dest(point):return point_map.get(pointkey(point),point)
    affected_ids={i for i,f in enumerate(faces,1) if any(v.hashCode() in moved for v in f.Vertexes)}
    affected_edges={e.hashCode() for i,f in enumerate(faces,1) if i in affected_ids for e in f.Edges}
    edge_map={};line_map={}
    for edge in edges:
        h=edge.hashCode()
        if h not in affected_edges or len(edge.Vertexes)!=2:
            edge_map[h]=edge;continue
        first,last=edge.valueAt(edge.FirstParameter),edge.valueAt(edge.LastParameter)
        chord=last-first
        straight=(chord.Length>1e-8 and max((q-first).cross(chord).Length/chord.Length
                  for q in edge.discretize(Number=7))<1e-7)
        if not straight:
            assert not any(v.hashCode() in moved for v in edge.Vertexes)
            edge_map[h]=edge;continue
        vv=sorted(edge.Vertexes,key=lambda v:(v.Point-first).Length)
        a,b=dest(vv[0].Point),dest(vv[1].Point)
        if (a-b).Length<1e-7:edge_map[h]=None;continue
        linekey=tuple(sorted([pointkey(a),pointkey(b)]))
        if linekey not in line_map:
            line_map[linekey]=Part.makeLine(a,b)
            line_map[linekey].fixTolerance(max(edge.getTolerance(1),1e-6))
        edge_map[h]=line_map[linekey]
    def make_wire(old):
        remaining=[]
        for edge in old.Edges:
            new=edge_map[edge.hashCode()]
            if new is not None:
                new=new.copy()
                if new.Orientation=='Reversed':new.reverse()
                remaining.append(new)
        assert remaining
        ordered=[remaining.pop(0)]
        tip=ordered[-1].valueAt(ordered[-1].LastParameter)
        while remaining:
            distance,index,reverse=min(((tip-e.valueAt(e.LastParameter if rev else e.FirstParameter)).Length,i,rev)
                for i,e in enumerate(remaining) for rev in [False,True])
            assert distance<.005,distance
            edge=remaining.pop(index)
            tip=edge.valueAt(edge.FirstParameter if reverse else edge.LastParameter)
            if reverse:edge.reverse()
            ordered.append(edge)
        wire=Part.Wire(ordered)
        assert wire.isClosed()
        return wire
    newfaces=[];mapping=[];removed=[];triangulated=[]
    for i,face in enumerate(faces,1):
        if i not in affected_ids:
            newfaces.append(face);mapping.append(i);continue
        assert isinstance(face.Surface,Part.Plane),(i,face.Surface)
        points=np.array([tuple(dest(v.Point)) for v in face.Vertexes])
        center=points.mean(0);_,values,axes=np.linalg.svd(points-center)
        if values[1]<1e-7:removed.append(i);continue
        deviation=max(abs((points-center)@axes[-1]))
        if deviation>=1e-6:
            assert p.get('triangulate_nonplanar_faces',False),(i,deviation)
            assert len(face.Wires)==1 and len(face.Vertexes)==4,i
            corners=[dest(v.Point) for v in face.OuterWire.OrderedVertexes]
            options=[[(0,1,2),(0,2,3)],[(0,1,3),(1,2,3)]]
            def quality(tris):
                # Avoid leaving a tiny corner triangle next to a long seam.
                return min((corners[b]-corners[a]).cross(corners[c]-corners[a]).Length/
                           max((corners[a]-corners[b]).Length**2,
                               (corners[b]-corners[c]).Length**2,
                               (corners[c]-corners[a]).Length**2)
                           for a,b,c in tris)
            chosen=max(options,key=quality)
            for indices in chosen:
                pts=[corners[j] for j in indices]
                rebuilt=Part.Face(Part.makePolygon(pts+[pts[0]]))
                if rebuilt.normalAt(0,0).dot(face.normalAt(0,0))<0:rebuilt.reverse()
                rebuilt.check(True)
                newfaces.append(rebuilt);mapping.append(i)
            triangulated.append(i)
            continue
        shape=Part.makeFace([make_wire(w) for w in face.Wires],'Part::FaceMakerBullseye')
        assert len(shape.Faces)==1
        rebuilt=shape.Faces[0]
        if rebuilt.normalAt(0,0).dot(face.normalAt(0,0))<0:rebuilt.reverse()
        rebuilt.check(True)
        newfaces.append(rebuilt);mapping.append(i)
    shell=Part.makeShell(newfaces);shell.sewShape()
    assert shell.isClosed() and shell.isValid()
    result=Part.makeSolid(shell)
    if result.Volume<0:result.reverse()
    result.check(True)
    assert len(result.Solids)==1 and result.isValid()
    mesh=MeshPart.meshFromShape(Shape=result,LinearDeflection=.05,AngularDeflection=.16,Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    # Each cell has the same 3-mm thickness and a new right rim boundary.
    for key in keys:
        boundary=p['opening_right_boundary']+rim(key)
        inv=key.Placement.inverse()
        points=[inv.multVec(v.Point) for v in result.Vertexes]
        border=[q for q in points if abs(q.x-boundary)<1e-5 and
                (abs(q.z)<1e-5 or abs(q.z+p['plate_depth'])<1e-5) and abs(q.y)<9.31]
        assert len(border)>=4,key.Name
    rounds=[f for f in faces if isinstance(f.Surface,(Part.Cylinder,Part.Cone))]
    assert all(any(abs(g.Area-f.Area)<1e-5 and (g.CenterOfMass-f.CenterOfMass).Length<1e-5
               for g in result.Faces) for f in rounds)
    trial_report=json.loads((root/'base-bridge-wedge-trial-report.json').read_text())
    old_edge=doc.BaseBridgeWedgeTrial.Shape.Edges[trial_report['new_edge']-1]
    matches=[i for i,e in enumerate(result.Edges,1) if abs(e.Length-old_edge.Length)<1e-7
             and (e.CenterOfMass-old_edge.CenterOfMass).Length<1e-7]
    assert len(matches)==1
    intersections={name:abs(result.common(doc.getObject(name).Shape).Volume)
                   for name in ['WristBody','ThumbBody']}
    assert all(v<1e-5 for v in intersections.values()),intersections
    intrusion=abs(result.common(doc.AllSwitchCutouts.Shape).Volume)
    assert intrusion<1e-5,intrusion
    report=dict(parameters=p,source=signature(source),result=signature(result),
        source_face_mapping=mapping,affected_faces=sorted(affected_ids),collapsed_faces=removed,
        triangulated_neighbor_faces=triangulated,
        master_corners=len(anchors),moved_vertices=len(moved),junction_vertices_merged=cluster_count,
        maximum_old_junction_offset_mm=maximum_cluster_distance,
        preserved_round_faces=len(rounds),preserved_c3_trial_edge=matches[0],
        socket_clearance_intrusion_mm3=intrusion,assembly_intersections_mm3=intersections,
        volume_change_mm3=result.Volume-source.Volume,wrist_modified=False,thumb_modified=False,
        bop_checked=True,single_closed_solid=True,mesh_closed=True,mesh_self_intersections=False,sliced=False)
    refs=root/'Reference'/cache_name;refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/(feature_name+'.brep')))
    (root/report_name).write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc,root,cascade=True,cache_name='Base-C1-Right-Rims',
                 feature_name='BaseC1RightRims',report_name='base-c1-right-rims-report.json'):
    root=Path(root)
    report=json.loads((root/report_name).read_text())
    column=report['parameters']['column']
    body,source=doc.Body,doc.getObject(report['parameters']['source'])
    assert len(source.Shape.Faces)==report['source']['faces']
    assert abs(source.Shape.Area-report['source']['area'])<.002
    shape=Part.read(str(root/'Reference'/cache_name/(feature_name+'.brep')))
    if App.GuiUp:
        settings={k:getattr(body.ViewObject,k) for k in
            ['LineColor','LineWidth','Transparency','Deviation','PointSize']}
        materials=list(source.ViewObject.ShapeAppearance)
        appearance=[materials[min(i-1,len(materials)-1)] if len(materials)>1 else materials[0]
                    for i in report['source_face_mapping']]
    obj=doc.getObject(feature_name)
    if obj is None:obj=body.newObject('PartDesign::Feature',feature_name)
    obj.Shape=shape
    obj.Label='База — правые полки всего C%d %s мм, согласованные грани'%(column,str(report['parameters']['right_rim']).replace('.',','))
    for prop,kind,value in [('Source','App::PropertyLink',source),
            ('RightRimWidth','App::PropertyLength',report['parameters']['right_rim']),
            ('PreviousRightRimWidth','App::PropertyLength',report['parameters']['original_rim']),
            ('C%dR1RightRimWidth'%column,'App::PropertyLength',report['parameters'].get('right_rim_overrides',{}).get('C%d_R1'%column,report['parameters']['right_rim'])),
            ('WristModified','App::PropertyBool',False),('BOPChecked','App::PropertyBool',True)]:
        if prop not in obj.PropertiesList:obj.addProperty(kind,prop,'C1 rims')
        setattr(obj,prop,value);obj.setEditorMode(prop,1)
    obj.recompute();body.Tip=obj;body.recompute()
    if App.GuiUp:
        for view in [body.ViewObject,obj.ViewObject]:
            view.ShapeAppearance=appearance
            for key,value in settings.items():setattr(view,key,value)
        for old in body.Group:old.Visibility=old==obj
    if cascade and column==1 and doc.getObject('BaseC1R1Wedge') is not None:
        from base_c1_r1_wedge import apply_cached as apply_c1_wedge
        apply_c1_wedge(doc,root)
    return report
