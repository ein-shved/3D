"""Finish C1 after widening all right rims: bottom-anchored normal cuts."""
from pathlib import Path
import json
import FreeCAD as App
import Part
import base_bridge_wedge_trial as trial


def parameters(row,source_name):
    return dict(target='C1_R'+str(row),source_name=source_name,
        feature_name='BaseC1R%dWedge'%row,reference='C4_R3',
        cache_name='Base-C1-Column-Wedges',
        report_name='base-c1-r%d-wedge-report.json'%row)


def rebuild_cache(root,doc):
    import base_c1_right_rims
    import base_c1_r1_wedge
    root=Path(root)
    base_c1_right_rims.apply_cached(doc,root,cascade=False)
    first=base_c1_r1_wedge.rebuild_cache(root,doc)
    base_c1_r1_wedge.apply_cached(doc,root,cascade=False)
    stock=doc.BaseC1RightRims.Shape
    reference=doc.Socket_C4_R3.Placement
    ref_x=reference.Rotation.multVec(App.Vector(1,0,0))
    steps=[];source_name='BaseC1R1Wedge'
    for row in [2,3,4]:
        key='C1_R'+str(row);pose=doc.getObject('Socket_'+key).Placement
        inv=pose.inverse();normal=pose.Rotation.multVec(App.Vector(0,0,1))
        x=pose.Rotation.multVec(App.Vector(1,0,0))
        cutter=ref_x-normal*ref_x.dot(normal);cutter.normalize()
        local=pose.Rotation.inverted().multVec(cutter)
        slope=local.y/local.x
        if abs(slope)<1e-8:
            steps.append(dict(socket=key,row=row,cut=False,reason='already aligned in projection',slope=slope))
            continue
        candidates=[]
        for face in stock.Faces:
            q=inv.multVec(face.CenterOfMass)
            if (abs(q.x-7.3)<1e-6 and abs(q.y)<9 and -3.1<q.z<.1
                    and abs(abs(face.normalAt(0,0).dot(x))-1)<1e-8):
                candidates.extend(inv.multVec(v.Point) for v in face.Vertexes
                                  if inv.multVec(v.Point).z<=-1.5+1e-5)
        assert candidates
        side=1 if slope>0 else -1
        lower=[q for q in candidates if abs(q.z+3)<1e-5]
        assert lower,key
        anchor=max(lower,key=lambda q:(side*q.y,-q.z))
        kw=parameters(row,source_name)
        cut=trial.rebuild_cache(root,doc,through_stock=True,prismatic=True,
                                anchor_local=tuple(anchor),**kw)
        trial.apply_cached(doc,root,**kw)
        shape=doc.getObject(kw['feature_name']).Shape
        point=pose.multVec(anchor)
        matches=[(i,v) for i,v in enumerate(shape.Vertexes,1) if (v.Point-point).Length<1e-5]
        assert matches,(key,anchor)
        expected_outer=point+x*2.2
        outer=[]
        for i,edge in enumerate(shape.Edges,1):
            if len(edge.Vertexes)!=2:continue
            coords=[inv.multVec(v.Point) for v in edge.Vertexes]
            if all(abs(q.x-9.5)<1e-5 for q in coords):
                distance=edge.distToShape(Part.Vertex(expected_outer))[0]
                if distance<.005:outer.append((distance,i,edge))
        assert outer,key
        _,edge_id,edge=min(outer,key=lambda a:a[0])
        width=matches[0][1].distToShape(edge)[0]
        assert abs(width-2.2)<1e-5,(key,width)
        cut.update(lower_anchor_preserved=True,fixed_end_rim_mm=width,
            anchor_end='front' if side>0 else 'rear',
            measurement_vertex=matches[0][0],measurement_edge=edge_id)
        (root/kw['report_name']).write_text(json.dumps(cut,indent=2)+'\n')
        steps.append(dict(socket=key,row=row,cut=True,parameters=kw,
                          anchor_local=tuple(anchor),anchor_end=cut['anchor_end'],
                          fixed_end_rim_mm=width,maximum_cut_mm=cut['maximum_cut_mm']))
        source_name=kw['feature_name']
        print('CUT',key,'anchor',tuple(anchor),'rim',width,'max cut',cut['maximum_cut_mm'],flush=True)
    final=doc.getObject(source_name).Shape
    stock_report=json.loads((root/'base-c1-right-rims-report.json').read_text())
    c3=stock.Edges[stock_report['preserved_c3_trial_edge']-1]
    c3_matches=[i for i,e in enumerate(final.Edges,1) if abs(e.Length-c3.Length)<1e-7
                and (e.CenterOfMass-c3.CenterOfMass).Length<1e-7]
    assert len(c3_matches)==1
    round_faces=[f for f in stock.Faces if isinstance(f.Surface,(Part.Cylinder,Part.Cone))]
    assert all(any(abs(g.Area-f.Area)<1e-5 and (g.CenterOfMass-f.CenterOfMass).Length<1e-5
               for g in final.Faces) for f in round_faces)
    intersections={name:abs(final.common(doc.getObject(name).Shape).Volume)
                   for name in ['WristBody','ThumbBody']}
    assert all(v<1e-5 for v in intersections.values()),intersections
    report=dict(rim_width_mm=2.2,reference='C4_R3',first_cut=first,
        steps=steps,final_feature=source_name,final_faces=len(final.Faces),
        preserved_c3_trial_edge=c3_matches[0],preserved_round_faces=len(round_faces),
        assembly_intersections_mm3=intersections,wrist_modified=False,thumb_modified=False,sliced=False)
    (root/'base-c1-column-wedges-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc,root,apply_first=True):
    import base_c1_r1_wedge
    root=Path(root)
    report=json.loads((root/'base-c1-column-wedges-report.json').read_text())
    if apply_first:base_c1_r1_wedge.apply_cached(doc,root,cascade=False)
    for step in report['steps']:
        if not step['cut']:continue
        trial.apply_cached(doc,root,**step['parameters'])
        obj=doc.getObject(step['parameters']['feature_name'])
        obj.Label=step['socket']+' — призматический клин от нижней точки'
        props=[('FromBottom','App::PropertyBool',True),
               ('AnchorLocal','App::PropertyVector',App.Vector(*step['anchor_local'])),
               ('FixedEndRim','App::PropertyLength',step['fixed_end_rim_mm'])]
        for prop,kind,value in props:
            if prop not in obj.PropertiesList:obj.addProperty(kind,prop,'Wedge trial')
            setattr(obj,prop,value);obj.setEditorMode(prop,1)
    return report
