"""Align all right socket walls to C4 and reinforce their outer stock.

Rebuild with headless FreeCAD, then apply in the GUI to preserve appearances.
The immutable pre-wedge feature is used to avoid accumulating additions.
"""
from pathlib import Path
import json
import math
import subprocess
import tempfile
import FreeCAD as App
import Part


def signature(shape):
    return dict(faces=len(shape.Faces),area=shape.Area,volume=shape.Volume)


def right_faces(shape,pose,wall_x,depth):
    inv=pose.inverse()
    x=pose.Rotation.multVec(App.Vector(1,0,0))
    result=[]
    for face in shape.Faces:
        q=inv.multVec(face.CenterOfMass)
        if (abs(q.x-wall_x)<1e-6 and abs(q.y)<9 and -depth-.1<q.z<.1
                and abs(abs(face.normalAt(0,0).dot(x))-1)<1e-8):
            assert all(abs(inv.multVec(v.Point).x-wall_x)<1e-5 for v in face.Vertexes)
            points=[v.Point for v in face.OuterWire.OrderedVertexes]
            result.append(Part.Face(Part.makePolygon(points+[points[0]])))
    return result


def halfbox(center,normal,offset):
    anchor=center+normal*(offset-normal.dot(center))
    box=Part.makeBox(80,80,40,App.Vector(-40,-40,-40))
    box.Placement=App.Placement(anchor,App.Rotation(App.Vector(0,0,1),normal))
    return box


def rebuild_cache(root,doc):
    import MeshPart
    root=Path(root)
    p=json.loads((root/'base-bridge-wedges.json').read_text())
    original=doc.getObject(p['geometry_source']).Shape
    history=doc.getObject(p['history_source']).Shape
    ref=doc.getObject('Socket_'+p['reference_socket']).Placement
    m=ref.Rotation.multVec(App.Vector(1,0,0))
    n=ref.Rotation.multVec(App.Vector(0,0,1))
    ry=ref.Rotation.multVec(App.Vector(0,1,0))
    keys={o.Label:o for o in doc.Objects if o.Name.startswith('Socket_C')}
    bands=[];tools=[];records=[]
    for key,obj in sorted(keys.items()):
        if key.startswith('C%d_'%p['reference_column']):continue
        pose=obj.Placement
        x=pose.Rotation.multVec(App.Vector(1,0,0))
        faces=right_faces(original,pose,p['right_wall_x'],p['plate_depth'])
        assert len(faces)==2,(key,len(faces))
        offset=max(m.dot(v.Point) for f in faces for v in f.Vertexes)
        center=pose.multVec(App.Vector(p['right_wall_x'],0,-p['plate_depth']/2))
        clip=halfbox(center,m,offset)
        wedges=[f.extrude(x*5).common(clip).Solids[0] for f in faces]
        tool=wedges[0].fuse(wedges[1]).removeSplitter()
        tool.check(True)
        tools.append(tool)
        col,row=key.split('_');row=int(row[1:])
        last=max(int(k.split('_R')[1]) for k in keys if k.startswith(col+'_'))
        ymin=-max(p['minimum_half_rim_footprint_y'],p['original_half_patch_y']+
                  (p['terminal_extension'] if row==last else 0))
        ymax=max(p['minimum_half_rim_footprint_y'],p['original_half_patch_y']+
                 (p['terminal_extension'] if row==1 else 0))
        band=Part.makeBox(6,ymax-ymin,p['plate_depth'],
            App.Vector(p['right_wall_x'],ymin,-p['plate_depth']))
        band.Placement=pose
        band=band.common(halfbox(center,m,offset+p['rim_width']*m.dot(x)))
        bands.append(band)
        maximum=max((offset-m.dot(v.Point))/m.dot(x) for f in faces for v in f.Vertexes)
        records.append(dict(socket=key,wall_plane_offset_mm=offset,
                            maximum_cut_mm=maximum))
    print('Building reinforced stock for',len(records),'sockets',flush=True)
    # Do not let an enlarged rim occupy any neighbouring switch clearance.
    stock_additions=Part.makeCompound(bands).cut(doc.AllSwitchCutouts.Shape)
    stock=original.fuse(stock_additions).removeSplitter()
    result=stock.cut(Part.makeCompound(tools)).removeSplitter()
    result.check(True)
    assert result.isValid() and result.isClosed() and len(result.Solids)==1
    mesh=MeshPart.meshFromShape(Shape=result,LinearDeflection=.05,
                              AngularDeflection=.16,Relative=False)
    assert mesh.isSolid() and not mesh.hasSelfIntersections()
    # Locate the complete new ceiling edge in each switch's top plane.
    for record in records:
        pose=keys[record['socket']].Placement;inv=pose.inverse()
        center=pose.multVec(App.Vector(p['right_wall_x'],0,-p['plate_depth']/2))
        faces=[(i,f) for i,f in enumerate(result.Faces,1)
            if isinstance(f.Surface,Part.Plane)
            and abs(abs(f.normalAt(0,0).dot(m))-1)<1e-9
            and abs(m.dot(f.CenterOfMass)-record['wall_plane_offset_mm'])<1e-6
            and (f.CenterOfMass-center).Length<12]
        edges=[];angles=[]
        for i,face in faces:
            for edge in face.Edges:
                if len(edge.Vertexes)!=2:continue
                pts=[inv.multVec(v.Point) for v in edge.Vertexes]
                if all(abs(q.z)<1e-5 for q in pts) and abs(pts[0].y-pts[1].y)>1:
                    direction=edge.Vertexes[-1].Point-edge.Vertexes[0].Point
                    direction.normalize()
                    v=direction-n*direction.dot(n);v.normalize()
                    angle=math.degrees(math.atan2(v.cross(ry).Length,abs(v.dot(ry))))
                    assert angle<1e-8,(record['socket'],angle)
                    angles.append(angle)
                    edges.append(next(j for j,e in enumerate(result.Edges,1) if e.isSame(edge)))
        assert edges,record['socket']
        record.update(right_faces=[i for i,f in faces],top_edges=edges,
                      maximum_projection_angle_deg=max(angles))
    # Preserve the existing round bolt holes, countersink and conical locators.
    round_faces=[f for f in original.Faces if isinstance(f.Surface,(Part.Cylinder,Part.Cone))]
    for old in round_faces:
        assert any(abs(f.Area-old.Area)<1e-5 and
            (f.CenterOfMass-old.CenterOfMass).Length<1e-5 for f in result.Faces)
    plain=Part.read(str(root/'Reference/Base-Bridge-Wedges-Review/CutsOnly.brep'))
    added=result.cut(plain).removeSplitter()
    intersections={name:abs(added.common(doc.getObject(name).Shape).Volume)
                   for name in ['WristBody','ThumbBody']}
    assert all(v<1e-5 for v in intersections.values()),intersections
    occupied=abs(added.common(doc.AllSwitchCutouts.Shape).Volume)
    assert occupied<1e-5,occupied
    report=dict(parameters=p,source=signature(history),geometry_source=signature(original),
        result=signature(result),sockets=records,changed_sockets=len(records),
        unchanged_reference_sockets=len(keys)-len(records),
        added_rim_material_mm3=added.Volume,added_intersections_mm3=intersections,
        added_material_in_original_switch_clearances_mm3=occupied,
        preserved_round_faces=len(round_faces),bop_checked=True,
        single_closed_solid=True,mesh_closed=True,mesh_self_intersections=False,sliced=False)
    refs=root/'Reference/Base-Bridge-Wedges';refs.mkdir(exist_ok=True)
    result.exportBrep(str(refs/'BaseBridgeWedges.brep'))
    added.exportBrep(str(refs/'AddedRimMaterial.brep'))
    Part.makeCompound(tools).exportBrep(str(refs/'Wedges.brep'))
    (root/'base-bridge-wedges-report.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


def apply_cached(doc,root):
    root=Path(root)
    report=json.loads((root/'base-bridge-wedges-report.json').read_text())
    p=report['parameters'];body=doc.Body
    source=doc.getObject(p['history_source'])
    expected=report['source']
    assert len(source.Shape.Faces)==expected['faces']
    assert abs(source.Shape.Area-expected['area'])<.002
    geometry_source=doc.getObject(p['geometry_source'])
    assert len(geometry_source.Shape.Faces)==report['geometry_source']['faces']
    assert abs(geometry_source.Shape.Area-report['geometry_source']['area'])<.002
    shape=Part.read(str(root/'Reference/Base-Bridge-Wedges/BaseBridgeWedges.brep'))
    if App.GuiUp:
        settings={k:getattr(body.ViewObject,k) for k in
            ['LineColor','LineWidth','Transparency','Deviation','PointSize']}
        materials=list(source.ViewObject.ShapeAppearance)
        centers=[f.CenterOfMass for f in source.Shape.Faces]
        appearance=[materials[min(range(len(centers)),key=lambda j:
            (centers[j]-f.CenterOfMass).Length)] if len(materials)>1 else materials[0]
            for f in shape.Faces]
    obj=doc.getObject('BaseBridgeWedges')
    if obj is None:obj=body.newObject('PartDesign::Feature','BaseBridgeWedges')
    obj.Shape,obj.Label=shape,'База — параллельные правые стенки и полки 2 мм'
    for prop,kind,value in [('Source','App::PropertyLink',source),
            ('GeometrySource','App::PropertyLink',geometry_source),
            ('ReferenceSocket','App::PropertyLink',doc.getObject('Socket_'+p['reference_socket'])),
            ('RimWidth','App::PropertyLength',p['rim_width']),
            ('ChangedSockets','App::PropertyInteger',report['changed_sockets']),
            ('BOPChecked','App::PropertyBool',True)]:
        if prop not in obj.PropertiesList:obj.addProperty(kind,prop,'Bridge walls')
        setattr(obj,prop,value);obj.setEditorMode(prop,1)
    obj.recompute();body.Tip=obj;body.recompute()
    if App.GuiUp:
        for view in [body.ViewObject,obj.ViewObject]:
            view.ShapeAppearance=appearance
            for key,value in settings.items():setattr(view,key,value)
        for old in body.Group:old.Visibility=old==obj
    return report


def verify_rims(root,doc):
    """Batch classifier/ray checks on six levels of every modified ceiling."""
    from wrist_solid import compile_helper
    root=Path(root)
    report=json.loads((root/'base-bridge-wedges-report.json').read_text())
    p=report['parameters'];original=doc.getObject(p['geometry_source']).Shape
    ref=doc.getObject('Socket_'+p['reference_socket']).Placement
    m=ref.Rotation.multVec(App.Vector(1,0,0))
    records={};lines=[]
    for row in report['sockets']:
        key=row['socket'];pose=doc.getObject('Socket_'+key).Placement
        x=pose.Rotation.multVec(App.Vector(1,0,0))
        records[key]=dict(offset=row['wall_plane_offset_mm'],valid_samples=0,
                          open=[],minimum_material_mm=100.)
        for z in [-.05,-.75,-1.45,-1.55,-2.25,-2.95]:
            halfy=7 if z>=-1.5 else 7+(-z-1.5)
            for j in range(31):
                y=-halfy+.02+(2*halfy-.04)*j/30
                old=pose.multVec(App.Vector(p['right_wall_x'],y,z))
                point=old+x*((row['wall_plane_offset_mm']-m.dot(old))/m.dot(x))
                lines.append(key+' '+' '.join(str(v) for v in [y,z,*old,*point,*x]))
    with tempfile.TemporaryDirectory(prefix='bridge-rim-check-') as work:
        work=Path(work)
        original.exportBrep(str(work/'source.brep'))
        (work/'points.txt').write_text('\n'.join(lines)+'\n')
        binary=compile_helper(root,work,source='base_bridge_probe_occt.cpp')
        process=subprocess.run([str(binary),str(work/'source.brep'),
            str(root/'Reference/Base-Bridge-Wedges/BaseBridgeWedges.brep'),
            str(work/'points.txt')],capture_output=True,text=True,check=True)
    for line in process.stdout.splitlines():
        key,y,z,inside,width=line.split();row=records[key]
        row['valid_samples']+=1
        if inside=='0':row['open'].append([float(y),float(z)])
        elif float(width)>0:row['minimum_material_mm']=min(row['minimum_material_mm'],float(width))
    for key,row in records.items():
        assert row['valid_samples']>0 and not row['open'],(key,row)
        assert row['minimum_material_mm']>=p['rim_width']-1e-5,(key,row)
    (root/'base-bridge-wedges-rim-probes.json').write_text(json.dumps(records,indent=2)+'\n')
    return records
