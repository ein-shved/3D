"""Solid from the approved original-style guide faces, with a countersunk bore."""
import json
import math
import FreeCAD as App
import Part
import Sketcher


def build_bridge(doc, root):
    par = doc.getObject('OriginalBridgeParameters')
    if par is None:
        par = doc.addObject('App::FeaturePython','OriginalBridgeParameters')
        par.Label = 'Original transition — gap and countersunk screw'
    for prop,value in [('AssemblyGap',.3),('BoreDiameter',4.5),('HeadDiameter',8.),('HeadFlushMargin',.1)]:
        if prop not in par.PropertiesList:
            par.addProperty('App::PropertyLength',prop,'Dimensions')
            setattr(par,prop,value)
    if 'EdgeFraction' not in par.PropertiesList:
        par.addProperty('App::PropertyFloatConstraint','EdgeFraction','Position')
        par.EdgeFraction = (.5,.1,.9,.01)
        par.addProperty('App::PropertyLinkSubGlobal','ReferenceEdge','Position')
        par.ReferenceEdge = (doc.BaseThumbGuide_Upper_Centre1,['Edge2'])
        par.addProperty('App::PropertyString','Fastener','Dimensions')
        par.Fastener = 'M4, 90 degree countersunk head (original head diameter 7.5 mm)'
        par.addProperty('App::PropertyAngle','CountersinkAngle','Dimensions')
        par.CountersinkAngle = 90
    assert par.AssemblyGap.Value > 0
    thumb_before = doc.ThumbBody.Shape.Volume
    guides = json.loads((root/'base-thumb-original-guides.json').read_text())
    top = {k:App.Vector(*v) for k,v in guides['layers']['Upper']['vertices_world'].items()}
    bottom = {k:App.Vector(*v) for k,v in guides['layers']['Lower']['vertices_world'].items()}
    boundary = ['A','B','B2','C','D','E','U','J','L','R']
    face_objects = list(doc.BaseThumbGuidesUpper.Group)+list(doc.BaseThumbGuidesLower.Group)
    faces = [obj.Shape.Faces[0].copy() for obj in face_objects]

    def face(points):
        return Part.Face(Part.makePolygon(points+[points[0]]))

    for a,b in zip(boundary,boundary[1:]+boundary[:1]):
        try:
            side = face([top[a],top[b],bottom[b],bottom[a]])
        except Part.OCCError:
            # Match the existing main-plate wall diagonal exactly.
            faces.extend([face([top[a],top[b],bottom[a]]),
                          face([top[b],bottom[b],bottom[a]])])
        else:
            faces.append(side)
    shell = Part.makeShell(faces)
    shell.sewShape()
    bridge = Part.makeSolid(shell)
    if bridge.Volume < 0:
        bridge.reverse()
    assert bridge.isValid() and len(bridge.Solids) == 1
    pose = doc.Socket_T01.Placement
    inverse = pose.inverse()
    left,upper = inverse.multVec(top['L']),inverse.multVec(top['U'])
    along = upper-left
    along.normalize()
    outward = App.Vector(-along.y,along.x,0)
    edge_origin = left+outward*par.AssemblyGap.Value
    polygon = [edge_origin-along*120,edge_origin+along*120,
               edge_origin+along*120+outward*150,edge_origin-along*120+outward*150]
    polygon = [App.Vector(p.x,p.y,-100) for p in polygon]
    keep = face(polygon).extrude(App.Vector(0,0,200))
    keep.Placement = pose.multiply(keep.Placement)
    gap_offcuts = bridge.cut(keep)
    bridge = bridge.common(keep).removeSplitter()
    # The infinite clearance plane also grazes the remote A corner of the
    # main plate. Preserve its isolated micro-chip so both adjoining planes
    # merge cleanly when the bridge is joined to the original plate.
    corner_repairs = []
    for chip in gap_offcuts.Solids:
        if (chip.Volume < 1e-3
                and max(chip.BoundBox.XLength,chip.BoundBox.YLength,chip.BoundBox.ZLength) < .2
                and Part.Vertex(bottom['A']).distToShape(chip)[0] < 1e-6
                and chip.distToShape(doc.ThumbBody.Shape)[0] >= par.AssemblyGap.Value):
            corner_repairs.append(chip.Volume)
            bridge = bridge.fuse(chip).removeSplitter()
    blank_shape = doc.WristBoltPocket.Shape.fuse(bridge).removeSplitter()
    assert blank_shape.isValid() and len(blank_shape.Solids) == len(blank_shape.Shells) == 1

    blank = doc.getObject('OriginalBridgeBlank')
    if blank is None:
        blank = doc.Body.newObject('PartDesign::Feature','OriginalBridgeBlank')
        blank.addProperty('App::PropertyLinkListGlobal','GuideFaces','Construction')
        blank.addProperty('App::PropertyLinkGlobal','Parameters','Construction')
    blank.Label = 'Base — original transition with assembly gap'
    blank.BaseFeature = doc.WristBoltPocket
    blank.GuideFaces = face_objects
    blank.Parameters = par
    blank.Shape = blank_shape
    doc.recompute()
    obj,subnames = par.ReferenceEdge
    edge = obj.Shape.getElement(subnames[0])
    a,b = [v.Point for v in edge.Vertexes]
    centre = a+(b-a)*par.EdgeFraction
    n1 = doc.BaseThumbGuide_Upper_Centre1.Shape.normalAt(0,0)
    n2 = doc.BaseThumbGuide_Upper_Centre2.Shape.normalAt(0,0)
    axis = n1+n2
    axis.normalize()
    rotation = App.Rotation(App.Vector(0,0,1),axis)
    half_angle = math.radians(par.CountersinkAngle.Value/2)
    def cross_section(radius):
        high,low = [],[]
        for i in range(32):
            angle = 2*math.pi*i/32
            point = centre+rotation.multVec(App.Vector(radius*math.cos(angle),radius*math.sin(angle),0))
            intersections = Part.makeLine(point-axis*10,point+axis*4).common(blank_shape)
            if not intersections.Vertexes:
                return None,None
            distances = [(v.Point-point).dot(axis) for v in intersections.Vertexes]
            high.append(max(distances))
            low.append(min(distances))
        return high,low
    candidates = [(par.BoreDiameter.Value,par.HeadDiameter.Value)]
    if par.BoreDiameter.Value >= 4:
        candidates.append((3.4,6.1))
    fit_trials = []
    for bore,mouth in candidates:
        roof,_ = cross_section((mouth-.5)/2)
        if roof is None:
            fit_trials.append({'bore_mm':bore,'fits':False,'reason':'head lacks support'})
            continue
        head_offset = min(roof)-par.HeadFlushMargin.Value
        head_centre = centre+axis*head_offset
        cone_depth = (mouth-bore)/(2*math.tan(half_angle))
        _,neck_bottom = cross_section(bore/2+.1)
        assert neck_bottom is not None
        minimum_neck = head_offset-cone_depth-max(neck_bottom)
        ring = Part.makeCylinder(mouth/2+1.,.2,head_centre-axis*.2,-axis).cut(
            Part.makeCylinder(mouth/2+.1,.2,head_centre-axis*.2,-axis))
        missing_ring = ring.cut(blank_shape).Volume
        fits = minimum_neck >= 1. and missing_ring < 1e-5
        fit_trials.append({'bore_mm':bore,'head_diameter_mm':mouth,'minimum_neck_mm':minimum_neck,
                           'missing_support_mm3':missing_ring,'fits':fits})
        if fits:
            break
    else:
        raise ValueError('Neither permitted screw has sufficient support at the selected position.')
    par.BoreDiameter = bore
    par.HeadDiameter = mouth
    thread = 'M3' if bore < 4 else 'M4'
    par.Fastener = thread+', 90 degree countersunk head'

    def circle_sketch(name,label,offset,radius):
        sketch = doc.getObject(name)
        if sketch is None:
            sketch = doc.Body.newObject('Sketcher::SketchObject',name)
        sketch.Label = label
        while sketch.GeometryCount:
            sketch.delGeometry(sketch.GeometryCount-1)
        sketch.Placement = App.Placement(head_centre+axis*offset,rotation)
        index = sketch.addGeometry(Part.Circle(App.Vector(),App.Vector(0,0,1),radius),False)
        sketch.addConstraint(Sketcher.Constraint('Block',index))
        return sketch

    hole_sketch = circle_sketch('OriginalBridgeBoreProfile','Bridge — '+thread+' clearance bore',1,bore/2)
    pocket = doc.getObject('OriginalBridgeBore')
    if pocket is None:
        pocket = doc.Body.newObject('PartDesign::Pocket','OriginalBridgeBore')
    pocket.Label = 'Bridge — through bore %.1f mm'%bore
    pocket.BaseFeature = blank
    pocket.Profile = hole_sketch
    pocket.Type = 'ThroughAll'
    pocket.Reversed = False
    pocket.Refine = True
    sections = []
    for suffix,z,radius in [('Entry',1,mouth/2+math.tan(half_angle)),
                            ('HeadPlane',0,mouth/2),('Exit',-cone_depth,bore/2)]:
        sections.append(circle_sketch('OriginalBridgeCountersink_'+suffix,
                                      'Countersink — '+suffix,z,radius))
    countersink = doc.getObject('OriginalBridgeCountersink')
    if countersink is None:
        countersink = doc.Body.newObject('PartDesign::SubtractiveLoft','OriginalBridgeCountersink')
    countersink.Label = 'Bridge — '+thread+' countersink, 90 degrees, head %.1f mm'%mouth
    countersink.BaseFeature = pocket
    countersink.Profile = sections[0]
    countersink.Sections = sections[1:]
    countersink.Ruled = True
    countersink.Refine = True
    doc.Body.Tip = countersink
    doc.recompute()
    result = countersink.Shape
    assert result.isValid() and len(result.Solids) == len(result.Shells) == 1
    assert result.common(doc.ThumbBody.Shape).Volume < 1e-6
    # The counterpanel intentionally contacts the underside of this bridge.
    # Side clearance is measured to the original thumb plate separately.
    thumb_side_reference=doc.ThumbMountPocket.Shape
    distance = result.distToShape(thumb_side_reference)[0]
    assert distance >= par.AssemblyGap.Value-1e-5
    source_removed = doc.WristBoltPocket.Shape.cut(result).Volume
    assert source_removed < 1e-4, 'Hole must not alter existing switch seats.'
    assert abs(doc.ThumbBody.Shape.Volume-thumb_before) < 1e-6
    removed = blank_shape.Volume-result.Volume
    assert removed > 0
    for obj in [doc.WristBoltPocket,blank,hole_sketch,pocket]+sections:
        obj.Visibility = False
    doc.BaseThumbOriginalGuides.Visibility = False
    doc.Body.Visibility = True
    countersink.Visibility = True
    if countersink.ViewObject is not None:
        wn,wh = doc.WristMountLayout.PlaneNormal,doc.WristMountLayout.PlaneOffset.Value
        colours = []
        for f in result.Faces:
            cap = abs(wn.dot(f.CenterOfMass)-wh) < 1e-6 and f.normalAt(0,0).dot(wn) > 1-1e-8
            colours.append((.95,.85,.4) if cap else (.72,.79,.87))
        countersink.ViewObject.DiffuseColor = colours
        countersink.ViewObject.DisplayMode = 'Flat Lines'
    report = {'source_guides':[o.Name for o in face_objects],
              'remote_corner_repair_volumes_mm3':corner_repairs,
              'assembly_gap_mm':par.AssemblyGap.Value,'actual_minimum_gap_mm':distance,
              'whole_thumb_minimum_distance_mm':result.distToShape(doc.ThumbBody.Shape)[0],
              'reference_edge':[par.ReferenceEdge[0].Name,list(par.ReferenceEdge[1])],
              'edge_fraction':par.EdgeFraction,'centre_world':list(centre),'axis_world':list(axis),
              'axis_definition':'mean normal of the two faces adjoining selected J-C edge',
              'adjoining_face_angle_deg':math.degrees(n1.getAngle(n2)),
              'fastener':thread+' countersunk, 90 degree head','bore_mm':bore,'head_diameter_mm':mouth,
              'countersink_depth_mm':cone_depth,'head_plane_offset_from_edge_mm':head_offset,
              'minimum_countersink_neck_mm':minimum_neck,'fit_trials':fit_trials,
              'radial_material_checked_mm':1.,'missing_head_support_ring_mm3':missing_ring,
              'blank_volume_mm3':blank_shape.Volume,'final_volume_mm3':result.Volume,
              'removed_volume_mm3':removed,'solid_count':len(result.Solids),'shell_count':len(result.Shells),
              'thumb_volume_mm3':thumb_before,'removed_from_original_base_mm3':source_removed,
              'assembly_intersection_mm3':result.common(doc.ThumbBody.Shape).Volume,'sliced':False}
    return report
