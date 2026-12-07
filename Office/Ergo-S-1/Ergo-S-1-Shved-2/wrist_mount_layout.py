"""Recalculate C1-C4 continuation faces up to the Thumb upper plane."""
import FreeCAD as App
import Part
import json

def rebuild_wrist_layout(doc,root):
    group=doc.WristMountLayout
    reference=doc.Socket_T01
    normal=reference.Placement.Rotation.multVec(App.Vector(0,0,1));normal.normalize()
    plane_point=reference.Placement.Base
    height=normal.dot(plane_point)
    if 'PlaneReference' not in group.PropertiesList:
        group.addProperty('App::PropertyLinkGlobal','PlaneReference','Plane')
        group.addProperty('App::PropertyVector','PlanePoint','Plane')
    group.PlaneReference=reference
    group.PlanePoint=plane_point
    group.PlaneNormal=normal
    support=max((v.Point for v in doc.MainPlate.Shape.Vertexes),key=lambda p:normal.dot(p))
    group.HighestSupportPoint=support
    group.PlaneOffset=height
    half=float(doc.MainParameters.get('B5').Value)/2
    sag=float(doc.MainParameters.get('B4').Value)
    depth=float(doc.MainParameters.get('B2').Value)
    extension=float(doc.MainParameters.get('B9').Value) if str(doc.MainParameters.getContents('A9')).lstrip("'")=='EndExtension' else 0.0
    left_edge_x=float(doc.MainPlate.BuildPlaneX.Value)
    upper_tips=[];lower_tips=[];lower_records=[];upper_records=[];landing_records=[]
    for col,row in [(1,4),(2,5),(3,5),(4,5)]:
        pose=doc.getObject('Socket_C%d_R%d'%(col,row)).Placement
        direction=-pose.Rotation.multVec(App.Vector(0,1,0))
        for prefix,z,tip_list,records in [('WristContinuation_C',-depth,lower_tips,lower_records),('WristUpperContinuation_C',0.0,upper_tips,upper_records)]:
            starts=[pose.multVec(App.Vector(x,-half-extension,z)) for x in [-half,half+sag]]
            ends=[]
            for start in starts:
                distance=(height-normal.dot(start))/normal.dot(direction)
                assert distance>0,(col,prefix,distance)
                ends.append(start+direction*distance)
            face=Part.Face(Part.makePolygon([starts[0],starts[1],ends[1],ends[0],starts[0]]))
            if col==1:
                # The actual print-landing strip was flattened along global X;
                # it is a separate plane from C1. Continue that plane with its
                # own face, and clip the original C1 face at the build plane.
                outside=App.Vector(left_edge_x,starts[0].y,starts[0].z)
                original_tip=App.Vector(ends[0])
                ray_length=(height-normal.dot(starts[0]))/normal.dot(direction)
                crossing=(left_edge_x-starts[0].x)/direction.x if abs(direction.x)>1e-10 else None
                if crossing is not None and 0<crossing<ray_length:
                    meet=starts[0]+direction*crossing
                    landing_points=[outside,starts[0],meet]
                else:
                    outside_ray=App.Vector(0,direction.y,direction.z)
                    outside_tip=outside+outside_ray*((height-normal.dot(outside))/normal.dot(outside_ray))
                    landing_points=[outside,starts[0],original_tip,outside_tip]
                landing_face=Part.Face(Part.makePolygon(landing_points+[landing_points[0]]))
                assert landing_face.isValid() and landing_face.Area>1e-8
                name='WristLeftLandingUpper' if z==0.0 else 'WristLeftLandingLower'
                landing=doc.getObject(name)
                if landing is None:
                    landing=doc.addObject('Part::Feature',name)
                    group.addObject(landing)
                    landing.Visibility=True
                landing.Label='C1 — '+('upper' if z==0.0 else 'lower')+' left-landing continuation'
                landing.Shape=landing_face
                if App.GuiUp:
                    landing.ViewObject.ShapeColor=(1.0,.90,.62) if z==0.0 else (1.0,.72,.28)
                    landing.ViewObject.LineColor=(1.0,.85,.4)
                    landing.ViewObject.DisplayMode='Flat Lines'
                    landing.ViewObject.Transparency=35
                landing_records.append({'name':name,'vertices':[list(p) for p in landing_points],'area_mm2':landing_face.Area})
                clip=Part.makeBox(1000,1000,1000,App.Vector(left_edge_x,-500,-500))
                clipped=face.common(clip)
                assert clipped.isValid() and len(clipped.Faces)==1
                face=clipped.Faces[0]
                candidates=[v.Point for v in face.Vertexes if abs(normal.dot(v.Point)-height)<1e-7]
                assert len(candidates)==2
                inverse=pose.inverse()
                ends=sorted(candidates,key=lambda p:inverse.multVec(p).x)
            assert face.isValid()
            obj=doc.getObject(prefix+str(col))
            assert obj is not None
            obj.Shape=face
            tip_list.extend(ends)
            records.append({'column':col,'start_left':list(starts[0]),'start_right':list(starts[1]),'end_left':list(ends[0]),'end_right':list(ends[1]),'left_extension_length_mm':(ends[0]-starts[0]).Length,'parallel_plane_gap_mm':depth})
    outline=upper_tips+list(reversed(lower_tips))
    face=Part.Face(Part.makePolygon(outline+[outline[0]]))
    assert face.isValid() and not face.Solids
    doc.WristShelfPlane.Shape=face
    doc.WristShelfSupportPoint.Shape=Part.Vertex(plane_point)
    doc.WristShelfSupportPoint.Label='Wrist shelf datum — Thumb upper plane'
    path=root/'wrist-mount-layout.json'
    data=json.loads(path.read_text()) if path.exists() else {}
    data.update({'plane_definition':'Thumb upper seating plane','plane_reference':reference.Name,'plane_normal':list(normal),'plane_point':list(plane_point),'highest_main_plate_point':list(support),'plane_offset':height,'end_extension_mm':extension,'c1_left_edge_plane_x_mm':left_edge_x,'columns':lower_records,'upper_columns':upper_records,'left_landing_extensions':landing_records,'status':'Construction surfaces defining the filled continuation; shelf top coplanar with Thumb.','shelf_boundary':{'type':'strip between upper and lower column-plane intersections','upper_points':[list(p) for p in upper_tips],'lower_points':[list(p) for p in lower_tips],'area_mm2':face.Area}})
    path.write_text(json.dumps(data,indent=2)+'\n')
