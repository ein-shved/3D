"""Mating-panel construction faces beneath the selected central base patch."""
import json
import math
import FreeCAD as App
import Part


def build_guides(doc,root):
    report=json.loads((root/'original-bridge-report.json').read_text())
    source=json.loads((root/'base-thumb-original-guides.json').read_text())
    centre=App.Vector(*report['centre_world'])
    axis=App.Vector(*report['axis_world'])
    rotation=App.Rotation(App.Vector(0,0,1),axis)
    inverse=rotation.inverted()
    bodies_before=[doc.Body.Shape.Volume,doc.ThumbBody.Shape.Volume]
    params=doc.getObject('ThumbCounterpanelGuideParameters')
    if params is None:
        params=doc.addObject('App::FeaturePython','ThumbCounterpanelGuideParameters')
        params.Label='Thumb mating-panel draft parameters'
    for prop,value,description in [
        ('TrialThickness',4.2,'Draft thickness along the screw axis; not yet a solid.'),
        ('BoreDiameter',report['bore_mm'],'Same through-bore as the base.'),
        ('NutAcrossFlats',5.5,'Nominal ordinary M3 DIN 934 nut size.'),
        ('NutHeight',2.4,'Nominal ordinary M3 nut height.'),
        ('NutFlatAllowance',.3,'Total allowance across flats, not per side.'),
        ('NutAxialAllowance',.2,'Minimum additional depth behind the nut.'),
        ('MinimumNutRoof',1.2,'Material between the nut bearing plane and the upper contact surface.')]:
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
    originals=[doc.BaseThumbGuide_Lower_Centre1.Shape.copy(),doc.BaseThumbGuide_Lower_Centre2.Shape.copy()]
    vertices={k:App.Vector(*v) for k,v in source['layers']['Lower']['vertices_world'].items()}
    outline=[vertices[k] for k in ['L','J','D','C']]
    projected=[inverse.multVec(p-centre) for p in outline]
    projected=[App.Vector(p.x,p.y,0) for p in projected]
    footprint=Part.Face(Part.makePolygon(projected+[projected[0]]))
    af=params.NutAcrossFlats.Value+params.NutFlatAllowance.Value
    radius=af/math.sqrt(3)
    choices=[]
    for angle in range(60):
        points=[App.Vector(radius*math.cos(math.radians(angle)+i*math.pi/3),
                           radius*math.sin(math.radians(angle)+i*math.pi/3),0) for i in range(6)]
        if all(footprint.isInside(p,1e-6,True) for p in points):
            wall=min(Part.Vertex(p).distToShape(footprint.OuterWire)[0] for p in points)
            choices.append((wall,angle,points))
    assert choices,'The M3 nut does not fit inside the selected panel boundary.'
    wall,angle,hex_points=max(choices,key=lambda item:item[0])
    assert wall>1.
    hex_flat=Part.Face(Part.makePolygon(hex_points+[hex_points[0]]))
    heights=[]
    for f in originals:
        flat=[]
        for v in f.Vertexes:
            point=inverse.multVec(v.Point-centre)
            flat.append(App.Vector(point.x,point.y,0))
        flat_face=Part.Face(Part.makePolygon(flat+[flat[0]]))
        region=flat_face.common(hex_flat)
        n=f.normalAt(0,0)
        offset=n.dot(f.Vertexes[0].Point)
        for vertex in region.Vertexes:
            base=centre+rotation.multVec(vertex.Point)
            heights.append((offset-n.dot(base))/n.dot(axis))
    assert heights
    bearing_height=min(heights)-params.MinimumNutRoof.Value
    minimum_thickness=params.MinimumNutRoof.Value+params.NutHeight.Value+params.NutAxialAllowance.Value+max(heights)-min(heights)
    assert params.TrialThickness.Value>=minimum_thickness, ('Increase draft thickness',minimum_thickness)
    thickness=params.TrialThickness.Value
    bore=Part.makeCylinder(params.BoreDiameter.Value/2,24,centre+axis*5,-axis)
    bearing=centre+axis*bearing_height
    hex_world=[bearing+rotation.multVec(point) for point in hex_points]
    hex_face=Part.Face(Part.makePolygon(hex_world+[hex_world[0]]))
    cavity=hex_face.extrude(-axis*16)
    # These solids exist only in the calculation namespace to validate the
    # draft. The document receives individual faces and wires exclusively.
    trial=originals[0].extrude(-axis*thickness).fuse(originals[1].extrude(-axis*thickness)).removeSplitter()
    assert trial.isValid() and len(trial.Solids)==1
    assert trial.common(doc.Body.Shape).Volume<1e-6
    assert trial.common(doc.ThumbBody.Shape).Volume<1e-6
    cut_trial=trial.cut(bore.fuse(cavity)).removeSplitter()
    assert cut_trial.isValid() and len(cut_trial.Solids)==len(cut_trial.Shells)==1

    group=doc.getObject('ThumbCounterpanelGuides')
    if group is None:
        group=doc.addObject('App::DocumentObjectGroup','ThumbCounterpanelGuides')
    group.Label='Thumb — mating panel, temporary faces'
    for prop,value in [('Contact','Zero nominal gap at clamping faces; repeats lower Centre1/Centre2 of base.'),
                       ('Construction','No solid. Upper surface continues across the existing 0.3 mm side gap to the thumb bottom edge.'),
                       ('Hardware','Ordinary M3 DIN 934 hex nut, 5.5 mm AF x 2.4 mm height.')]:
        if prop not in group.PropertiesList:
            group.addProperty('App::PropertyString',prop,'Draft')
        setattr(group,prop,value)
    def subgroup(name,label):
        obj=doc.getObject(name)
        if obj is None:obj=doc.addObject('App::DocumentObjectGroup',name)
        obj.Label=label;group.addObject(obj);obj.Visibility=True
        return obj
    contact_group=subgroup('ThumbCounterpanelContact','Upper — matching base contact')
    lower_group=subgroup('ThumbCounterpanelOutside','Lower — trial thickness')
    nut_group=subgroup('ThumbCounterpanelNutSeat','M3 nut — draft seat')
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
        outside=source_face.copy()
        outside.translate(-axis*thickness)
        outside=outside.cut(cavity)
        drawn.append(feature('ThumbCounterOutside%d'%i,'Outside face %d'%i,outside,lower_group,(.25,.84,.76),40))
    floor=hex_face.cut(bore)
    assert len(floor.Faces)==1
    floor=floor.Faces[0]
    if floor.normalAt(0,0).dot(axis)>0:floor.reverse()
    drawn.append(feature('ThumbCounterNutBearing','M3 nut — flat bearing face',floor,nut_group,(.8,.55,.95),25))
    walls=[]
    for face in cavity.Faces:
        u0,u1,v0,v1=face.ParameterRange
        if abs(face.normalAt((u0+u1)/2,(v0+v1)/2).dot(axis))<1e-6:
            intersection=face.common(trial)
            if intersection.Area>1e-6:
                intersection.reverse()
                walls.append(intersection)
    assert len(walls)==6
    for i,shape in enumerate(walls,1):
        drawn.append(feature('ThumbCounterNutWall%d'%i,'M3 nut — wall %d'%i,shape,nut_group,(.8,.55,.95),60))
    nut_group.Visibility=False
    feature('ThumbCounterTopBoundary','Contact boundary — L/J/D/C',Part.makePolygon(outline+[outline[0]]),lines,(1.,.6,.18),0)
    lower_outline=[p-axis*thickness for p in outline]
    feature('ThumbCounterBottomBoundary','Outside boundary',Part.makePolygon(lower_outline+[lower_outline[0]]),lines,(.2,.9,.8),0)
    feature('ThumbCounterNutOutline','M3 hex seat — 5.8 mm across flats',Part.makePolygon(hex_world+[hex_world[0]]),lines,(.8,.4,.95),0)
    feature('ThumbCounterScrewAxis','Coaxial M3 screw axis',Part.makeLine(centre+axis,centre-axis*13),lines,(1.,.3,.3),0)
    feature('ThumbCounterRootEdge','Future thumb root — current lower edge L/J',Part.makeLine(vertices['L'],vertices['J']),lines,(.35,.95,.45),0)
    group.Visibility=True
    doc.recompute()
    assert all(abs(a-b)<1e-6 for a,b in zip(bodies_before,[doc.Body.Shape.Volume,doc.ThumbBody.Shape.Volume]))
    contact_area=sum(obj.Shape.common(doc.Body.Shape).Area for obj in contact_group.Group)
    assert contact_area>100.
    result={'representation':'open temporary faces and wires only; solids unchanged',
            'base_boundaries':params.SelectedBoundaries,'contact_source_faces':['Lower_Centre1','Lower_Centre2'],
            'nominal_contact_gap_mm':0.,'contact_area_mm2':contact_area,'trial_thickness_mm':thickness,
            'bore_mm':params.BoreDiameter.Value,'axis_world':list(axis),'axis_point_world':list(centre),
            'nut':'ordinary M3 DIN 934','nut_across_flats_mm':params.NutAcrossFlats.Value,
            'nut_height_mm':params.NutHeight.Value,'pocket_across_flats_mm':af,
            'nut_pocket_rotation_deg':angle,'minimum_projected_side_wall_mm':wall,
            'nut_bearing_axis_height_mm':bearing_height,'minimum_nut_roof_mm':params.MinimumNutRoof.Value,
            'minimum_axial_nut_space_mm':bearing_height-(max(heights)-thickness),
            'contact_axis_height_range_mm':[min(heights),max(heights)],
            'temporary_face_objects':[o.Name for o in drawn],'solid_count_in_guides':sum(len(o.Shape.Solids) for o in drawn)}
    (root/'thumb-counterpanel-guides.json').write_text(json.dumps(result,indent=2)+'\n')
    return result
