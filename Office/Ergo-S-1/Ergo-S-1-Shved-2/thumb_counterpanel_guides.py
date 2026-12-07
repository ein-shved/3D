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
        ('TrialThickness',3.0,'Draft thickness along the screw axis; not yet a solid.'),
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
    root_direction=vertices['U']-vertices['L']
    fraction=(vertices['D']-vertices['L']).dot(root_direction)/root_direction.dot(root_direction)
    assert 0<fraction<1
    vertices['Q']=vertices['L']+root_direction*fraction
    assert Part.Vertex(vertices['Q']).distToShape(doc.ThumbBody.Shape)[0]<1e-6
    closing=Part.Face(Part.makePolygon([vertices[k] for k in ['J','D','Q','J']]))
    if closing.normalAt(0,0).dot(axis)>0:closing.reverse()
    reference=doc.BaseThumbGuide_Lower_ThumbEdge.Shape.Faces[0]
    assert all(Part.Vertex(v.Point).distToShape(reference)[0]<1e-6 for v in closing.Vertexes)
    originals=[doc.BaseThumbGuide_Lower_Centre1.Shape.copy(),doc.BaseThumbGuide_Lower_Centre2.Shape.copy(),closing]
    outline=[vertices[k] for k in ['L','J','Q','D','C']]
    thickness=params.TrialThickness.Value
    bore=Part.makeCylinder(params.BoreDiameter.Value/2,24,centre+axis*5,-axis)
    # These solids exist only in the calculation namespace to validate the
    # draft. The document receives individual faces and wires exclusively.
    trial=originals[0].extrude(-axis*thickness)
    for f in originals[1:]:trial=trial.fuse(f.extrude(-axis*thickness))
    trial=trial.removeSplitter()
    assert trial.isValid() and len(trial.Solids)==1
    assert trial.common(doc.Body.Shape).Volume<1e-6
    assert trial.common(doc.ThumbBody.Shape).Volume<1e-6
    cut_trial=trial.cut(bore).removeSplitter()
    assert cut_trial.isValid() and len(cut_trial.Solids)==len(cut_trial.Shells)==1

    group=doc.getObject('ThumbCounterpanelGuides')
    if group is None:
        group=doc.addObject('App::DocumentObjectGroup','ThumbCounterpanelGuides')
    group.Label='Thumb — mating panel, temporary faces'
    for prop,value in [('Contact','Zero nominal gap; lower Centre1/Centre2 plus a new J-D-Q face closing onto the thumb.'),
                       ('Construction','No solid. Upper surface continues across the existing 0.3 mm side gap to the thumb bottom edge.'),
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
    lower_group=subgroup('ThumbCounterpanelOutside','Lower — trial thickness')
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
        outside=outside.cut(bore)
        drawn.append(feature('ThumbCounterOutside%d'%i,'Outside face %d'%i,outside,lower_group,(.25,.84,.76),40))
    feature('ThumbCounterTopBoundary','Contact boundary — L/J/Q/D/C',Part.makePolygon(outline+[outline[0]]),lines,(1.,.6,.18),0)
    lower_outline=[p-axis*thickness for p in outline]
    feature('ThumbCounterBottomBoundary','Outside boundary',Part.makePolygon(lower_outline+[lower_outline[0]]),lines,(.2,.9,.8),0)
    feature('ThumbCounterScrewAxis','Coaxial M3 screw axis',Part.makeLine(centre+axis,centre-axis*13),lines,(1.,.3,.3),0)
    feature('ThumbCounterRootEdge','Thumb root — existing lower edge L/Q',Part.makeLine(vertices['L'],vertices['Q']),lines,(.35,.95,.45),0)
    edge=feature('ThumbCounterClosingEdge','New edge — selected D to thumb Q',Part.makeLine(vertices['D'],vertices['Q']),lines,(1.,.5,.1),0)
    if edge.ViewObject is not None:edge.ViewObject.LineWidth=3.
    group.Visibility=True
    doc.recompute()
    assert all(abs(a-b)<1e-6 for a,b in zip(bodies_before,[doc.Body.Shape.Volume,doc.ThumbBody.Shape.Volume]))
    contact_area=sum(obj.Shape.common(doc.Body.Shape).Area for obj in contact_group.Group)
    assert contact_area>100.
    result={'representation':'open temporary faces and wires only; solids unchanged',
            'base_boundaries':params.SelectedBoundaries,'contact_source_faces':['Lower_Centre1','Lower_Centre2','Lower_ThumbEdge (partial J/D/Q)'],
            'nominal_contact_gap_mm':0.,'contact_area_mm2':contact_area,'trial_thickness_mm':thickness,
            'bore_mm':params.BoreDiameter.Value,'axis_world':list(axis),'axis_point_world':list(centre),
            'nut':'external M3 nut; no recess and no nut geometry',
            'new_edge_world':[list(vertices[k]) for k in ['D','Q']],
            'new_face_vertices':['J','D','Q'],'thumb_root_fraction':fraction,
            'closing_edge_length_mm':(vertices['D']-vertices['Q']).Length,
            'new_point_on_thumb_distance_mm':Part.Vertex(vertices['Q']).distToShape(doc.ThumbBody.Shape)[0],
            'temporary_face_objects':[o.Name for o in drawn],'solid_count_in_guides':sum(len(o.Shape.Solids) for o in drawn)}
    (root/'thumb-counterpanel-guides.json').write_text(json.dumps(result,indent=2)+'\n')
    return result
