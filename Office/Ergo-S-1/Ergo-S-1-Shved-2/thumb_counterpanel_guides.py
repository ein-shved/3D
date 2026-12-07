"""Mating-panel construction faces beneath the selected central base patch."""
import json
import FreeCAD as App
import Part


def build_guides(doc,root):
    report=json.loads((root/'original-bridge-report.json').read_text())
    source=json.loads((root/'base-thumb-original-guides.json').read_text())
    centre=App.Vector(*report['centre_world'])
    axis=App.Vector(*report['axis_world'])
    rotation=App.Rotation(App.Vector(0,0,1),axis)
    bodies_before=[doc.Body.Shape.Volume,doc.ThumbBody.Shape.Volume]
    thumb_reference=doc.ThumbMountPocket.Shape
    params=doc.getObject('ThumbCounterpanelGuideParameters')
    if params is None:
        params=doc.addObject('App::FeaturePython','ThumbCounterpanelGuideParameters')
        params.Label='Thumb mating-panel draft parameters'
    for prop,value,description in [
        ('TrialThickness',3.0,'Thickness at the screw axis to the single planar outside face; not yet a solid.'),
        ('BoreDiameter',report['bore_mm'],'Same through-bore as the base.'),
        ]:
        if prop not in params.PropertiesList:
            params.addProperty('App::PropertyLength',prop,'Draft dimensions',description)
            setattr(params,prop,value)
    if 'NominalContactGap' not in params.PropertiesList:
        params.addProperty('App::PropertyLength','NominalContactGap','Mating')
        params.NominalContactGap=0
        params.setEditorMode('NominalContactGap',1)
        params.addProperty('App::PropertyString','SelectedBoundaries','Mating')
        params.SelectedBoundaries='OriginalBridgeCountersink: Edge572 (C–L trim), Edge722 (C–D)'
    params.setExpression('BoreDiameter','OriginalBridgeParameters.BoreDiameter')
    for prop in ['NutAcrossFlats','NutHeight','NutFlatAllowance','NutAxialAllowance','MinimumNutRoof']:
        if prop in params.PropertiesList:params.removeProperty(prop)
    for name in ['ThumbCounterNutBearing','ThumbCounterNutOutline']+['ThumbCounterNutWall%d'%i for i in range(1,7)]+['ThumbCounterpanelNutSeat']:
        if doc.getObject(name) is not None:doc.removeObject(name)
    vertices={k:App.Vector(*v) for k,v in source['layers']['Lower']['vertices_world'].items()}
    # Continue selected C-D through its projections along the screw axis.
    # The upper closing face keeps its existing plane; Q is where that
    # projected line meets the lower edge of Thumb, rather than its far corner.
    reference=doc.BaseThumbGuide_Lower_ThumbEdge.Shape.Faces[0]
    reference_normal=reference.normalAt(0,0)
    thumb_pose=doc.Socket_T01.Placement
    thumb_normal=thumb_pose.Rotation.multVec(App.Vector(0,0,1))
    thumb_bottom=thumb_pose.multVec(App.Vector(0,0,-3))
    upper_c=vertices['C']-axis*(reference_normal.dot(vertices['C']-vertices['D'])/reference_normal.dot(axis))
    upper_direction=vertices['D']-upper_c
    upper_parameter=thumb_normal.dot(thumb_bottom-vertices['D'])/thumb_normal.dot(upper_direction)
    assert upper_parameter>0
    vertices['Q']=vertices['D']+upper_direction*upper_parameter
    root_direction=vertices['U']-vertices['L']
    fraction=(vertices['Q']-vertices['L']).dot(root_direction)/root_direction.dot(root_direction)
    assert 0<fraction<1
    if 'ProjectionReferenceEdge' not in params.PropertiesList:
        params.addProperty('App::PropertyLinkSub','ProjectionReferenceEdge','Mating','C-D edge projected along the screw axis to the upper closing face and outside plane.')
    reference_edges=[i+1 for i,e in enumerate(doc.OriginalBridgeCountersink.Shape.Edges)
                     if len(e.Vertexes)==2 and
                     all(any((v.Point-vertices[k]).Length<1e-6 for v in e.Vertexes) for k in ['C','D'])]
    assert len(reference_edges)==1
    params.ProjectionReferenceEdge=(doc.OriginalBridgeCountersink,['Edge%d'%reference_edges[0]])
    assert Part.Vertex(vertices['Q']).distToShape(thumb_reference)[0]<1e-6
    closing=Part.Face(Part.makePolygon([vertices[k] for k in ['J','D','Q','J']]))
    if closing.normalAt(0,0).dot(axis)>0:closing.reverse()
    assert all(Part.Vertex(v.Point).distToShape(reference)[0]<1e-6 for v in closing.Vertexes)
    originals=[doc.BaseThumbGuide_Lower_Centre1.Shape.copy(),doc.BaseThumbGuide_Lower_Centre2.Shape.copy(),closing]
    outline=[vertices[k] for k in ['L','J','Q','D','C']]
    thickness=params.TrialThickness.Value
    # Locate the actual contact surface on the screw axis. The outside is
    # one plane normal to that axis, rather than a translated faceted skin.
    intersections=[]
    for face in originals:
        normal=face.normalAt(0,0)
        height=normal.dot(face.Vertexes[0].Point-centre)/normal.dot(axis)
        point=centre+axis*height
        if Part.Vertex(point).distToShape(face)[0]<1e-6:
            intersections.append(height)
    assert intersections
    contact_height=max(intersections)
    plane_point=centre+axis*(contact_height-thickness)
    def project(point):
        return point-axis*((point-plane_point).dot(axis))
    lower_outline=[project(p) for p in outline]
    outside=Part.Face(Part.makePolygon(lower_outline+[lower_outline[0]]))
    if outside.normalAt(0,0).dot(axis)>0:outside.reverse()
    # Continue the two existing lateral boundaries until they meet the
    # underside plane of Thumb. Both intersections stay in the outside plane.
    thumb_pose=doc.Socket_T01.Placement
    thumb_normal=thumb_pose.Rotation.multVec(App.Vector(0,0,1))
    thumb_bottom=thumb_pose.multVec(App.Vector(0,0,-3))
    projected={key:project(vertices[key]) for key in ['L','Q','C','D']}
    join={}
    for end,start in [('L','C'),('Q','D')]:
        direction=projected[end]-projected[start]
        parameter=thumb_normal.dot(thumb_bottom-projected[end])/thumb_normal.dot(direction)
        assert parameter>0
        join[end]=projected[end]+direction*parameter
    extension=Part.Face(Part.makePolygon([projected['L'],join['L'],join['Q'],projected['Q'],projected['L']]))
    outside=outside.fuse(extension).removeSplitter()
    # C-D and D-Q must give the same straight projected boundary.
    boundary_direction=projected['D']-projected['C']
    assert (projected['Q']-projected['C']).cross(boundary_direction).Length/boundary_direction.Length<1e-6
    untrimmed_area=outside.Area
    # Keep the entire underside opening clear, including the latch bevel.
    # Exit profiles are 14 x 17 mm; project them along the switch axes.
    socket_tools=[]
    for i in range(1,7):
        profile=Part.Face(doc.getObject('ThumbCut_T%02d_Exit'%i).Shape.Wires[0])
        profile.translate(-thumb_normal*50)
        socket_tools.append(profile.extrude(thumb_normal*100))
    socket_clearance=Part.makeCompound(socket_tools)
    outside=outside.cut(socket_clearance).removeSplitter()
    # The first aperture can leave a disconnected-looking triangular fin
    # below its thin side rim. End the added surface flush with its end wall.
    first_socket_end_y=max(thumb_pose.inverse().multVec(v.Point).y for v in doc.ThumbCut_T01_Exit.Shape.Vertexes)
    fin_tool=Part.makeBox(500,500,500,App.Vector(-250,first_socket_end_y-500,-250))
    fin_tool.Placement=thumb_pose
    socket_trimmed_area=outside.Area
    outside=outside.cut(fin_tool).removeSplitter()
    assert outside.isValid() and len(outside.Faces)==1
    outside=outside.Faces[0]
    if outside.normalAt(0,0).dot(axis)>0:outside.reverse()
    assert outside.common(socket_clearance).Area<1e-6
    assert outside.common(thumb_reference).Area<1e-6
    join_edge=Part.makeLine(join['L'],join['Q']).cut(socket_clearance).cut(fin_tool)
    assert join_edge.Length>0
    assert all(Part.Vertex(v.Point).distToShape(thumb_reference)[0]<1e-6 for v in join_edge.Vertexes)
    local_thicknesses=[(p-plane_point).dot(axis) for p in outline]
    assert min(local_thicknesses)>0
    bore=Part.makeCylinder(params.BoreDiameter.Value/2,24,centre+axis*5,-axis)
    # These solids exist only in the calculation namespace to validate the
    # draft. The document receives individual faces and wires exclusively.
    extrusion=max(local_thicknesses)+1.
    trial=originals[0].extrude(-axis*extrusion)
    for f in originals[1:]:trial=trial.fuse(f.extrude(-axis*extrusion))
    half_space=Part.makeBox(500,500,500,App.Vector(-250,-250,0))
    half_space.Placement=App.Placement(plane_point,rotation)
    trial=trial.common(half_space).removeSplitter()
    assert trial.isValid() and len(trial.Solids)==1
    assert trial.common(doc.Body.Shape).Volume<1e-6
    assert trial.common(thumb_reference).Volume<1e-6
    cut_trial=trial.cut(bore).removeSplitter()
    assert cut_trial.isValid() and len(cut_trial.Solids)==len(cut_trial.Shells)==1

    group=doc.getObject('ThumbCounterpanelGuides')
    if group is None:
        group=doc.addObject('App::DocumentObjectGroup','ThumbCounterpanelGuides')
    group.Label='Thumb — mating panel, temporary faces'
    for prop,value in [('Contact','Zero nominal gap; lower Centre1/Centre2 plus J-D-Q, with D-Q following selected C-D projected along screw axis.'),
                       ('Construction','No solid. Outside and upper closing face bounded by continuation of projected selected C-D; socket underside openings removed.'),
                       ('Hardware','External ordinary M3 nut; plain coaxial bore only, no nut recess.')]:
        if prop not in group.PropertiesList:
            group.addProperty('App::PropertyString',prop,'Draft')
        setattr(group,prop,value)
    def subgroup(name,label):
        obj=doc.getObject(name)
        if obj is None:obj=doc.addObject('App::DocumentObjectGroup',name)
        obj.Label=label;group.addObject(obj);obj.Visibility=True
        return obj
    contact_group=subgroup('ThumbCounterpanelContact','Upper — matching base contact')
    lower_group=subgroup('ThumbCounterpanelOutside','Lower — single projected plane')
    lines=subgroup('ThumbCounterpanelLines','Boundaries and screw axis')
    def feature(name,label,shape,parent,colour,transparency=40):
        obj=doc.getObject(name)
        if obj is None:obj=doc.addObject('Part::Feature',name)
        obj.Label=label;obj.Shape=shape;parent.addObject(obj)
        assert len(obj.Shape.Solids)==0
        if obj.ViewObject is not None:
            obj.ViewObject.ShapeColor=colour
            obj.ViewObject.LineColor=tuple(c*.55 for c in colour)
            obj.ViewObject.Transparency=transparency
            obj.ViewObject.LineWidth=2.
            obj.ViewObject.DisplayMode='Flat Lines'
        obj.Visibility=True
        return obj
    drawn=[]
    for i,source_face in enumerate(originals,1):
        contact=source_face.cut(bore)
        contact.reverse()
        drawn.append(feature('ThumbCounterContact%d'%i,'Contact face %d'%i,contact,contact_group,(1.,.66,.25),55))
    for name in ['ThumbCounterOutside2','ThumbCounterOutside3']:
        if doc.getObject(name) is not None:doc.removeObject(name)
    drawn.append(feature('ThumbCounterOutside1','Outside — single planar projection',outside.cut(bore),lower_group,(.25,.84,.76),40))
    feature('ThumbCounterTopBoundary','Contact boundary — L/J/Q/D/C',Part.makePolygon(outline+[outline[0]]),lines,(1.,.6,.18),0)
    feature('ThumbCounterBottomBoundary','Outside boundary — extended and socket-trimmed',outside.OuterWire,lines,(.2,.9,.8),0)
    feature('ThumbCounterLowerJoinEdge','Outside plane — junction with Thumb underside',join_edge,lines,(.35,.95,.45),0)
    feature('ThumbCounterScrewAxis','Coaxial M3 screw axis',Part.makeLine(centre+axis,centre-axis*13),lines,(1.,.3,.3),0)
    feature('ThumbCounterRootEdge','Thumb root — existing lower edge L/Q',Part.makeLine(vertices['L'],vertices['Q']),lines,(.35,.95,.45),0)
    edge=feature('ThumbCounterClosingEdge','Upper edge — continuation of projected selected C-D',Part.makeLine(vertices['D'],vertices['Q']),lines,(1.,.5,.1),0)
    if edge.ViewObject is not None:edge.ViewObject.LineWidth=3.
    group.Visibility=True
    doc.recompute()
    assert all(abs(a-b)<1e-6 for a,b in zip(bodies_before,[doc.Body.Shape.Volume,doc.ThumbBody.Shape.Volume]))
    contact_area=sum(obj.Shape.common(doc.Body.Shape).Area for obj in contact_group.Group)
    assert contact_area>100.
    result={'representation':'open temporary faces and wires only; solids unchanged',
            'base_boundaries':params.SelectedBoundaries,'contact_source_faces':['Lower_Centre1','Lower_Centre2','Lower_ThumbEdge (partial J/D/Q, bounded by projected C-D)'],
            'nominal_contact_gap_mm':0.,'contact_area_mm2':contact_area,'trial_thickness_mm':thickness,
            'thickness_reference':'At screw axis; outside plane perpendicular to screw axis',
            'outside_plane_point_world':list(plane_point),'outside_plane_normal_world':list(axis),
            'projection_direction_world':list(-axis),
            'local_axial_thickness_range_mm':[min(local_thicknesses),max(local_thicknesses)],
            'outside_planarity_error_mm':max(abs((v.Point-plane_point).dot(axis)) for v in outside.Vertexes),
            'outside_extended_to':'Thumb underside; right side follows selected C-D projected along screw axis and continued beyond D',
            'projection_reference_edge':'OriginalBridgeCountersink.Edge%d (C-D)'%reference_edges[0],
            'projected_reference_world':[list(project(vertices[k])) for k in ['C','D']],
            'projected_reference_continuation_endpoint_world':list(join['Q']),
            'upper_reference_projection_world':[list(upper_c),list(vertices['D'])],
            'outside_area_before_socket_trim_mm2':untrimmed_area,
            'outside_area_after_socket_trim_mm2':outside.Area,
            'socket_clearance':'All six 14 x 17 mm underside exit profiles projected along Thumb switch axes',
            'socket_overlap_area_mm2':outside.common(socket_clearance).Area,
            'first_socket_end_trim_y_mm':first_socket_end_y,
            'removed_fin_surface_area_mm2':socket_trimmed_area-outside.Area,
            'underside_join_world':{k:list(p) for k,p in join.items()},
            'underside_join_remaining_length_mm':join_edge.Length,
            'bore_mm':params.BoreDiameter.Value,'axis_world':list(axis),'axis_point_world':list(centre),
            'nut':'external M3 nut; no recess and no nut geometry',
            'new_edge_world':[list(vertices[k]) for k in ['D','Q']],
            'new_face_vertices':['J','D','Q'],'thumb_root_fraction':fraction,
            'closing_edge_length_mm':(vertices['D']-vertices['Q']).Length,
            'new_point_on_thumb_distance_mm':Part.Vertex(vertices['Q']).distToShape(thumb_reference)[0],
            'temporary_face_objects':[o.Name for o in drawn],'solid_count_in_guides':sum(len(o.Shape.Solids) for o in drawn)}
    (root/'thumb-counterpanel-guides.json').write_text(json.dumps(result,indent=2)+'\n')
    return result
