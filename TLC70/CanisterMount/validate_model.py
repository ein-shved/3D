"""Digital checks, analytical screening and repeatable evidence in validation.json.
Run inside FreeCAD after build_model.py and export_drawings.py.
No pass result here is a structural approval.
"""
import FreeCAD as App, FreeCADGui as Gui, Part
import os,json,math,hashlib,itertools
ROOT=os.path.dirname(os.path.abspath(__file__))
d=App.getDocument('CanisterMount');S=d.Params
def v(k):return float(S.get(k))
def boundary_signature(edges):
    # Compare exact planar curves without boolean subtraction of coincident
    # solids, which can stall OCCT. Merge native circle seam splits by centre,
    # radius, arc length, endpoints and exact first line moments.
    def pt(p):return (round(p.x,5),round(p.y,5))
    lines=[];circles={}
    for edge in edges:
        curve=edge.Curve
        if isinstance(curve,Part.Circle):
            key=(pt(curve.Center),round(curve.Radius,5))
            group=circles.setdefault(key,[0.,0.,0.,{}]);group[0]+=edge.Length
            mid=edge.valueAt((edge.FirstParameter+edge.LastParameter)/2)
            angle=math.atan2(mid.y-curve.Center.y,mid.x-curve.Center.x)
            moment=2*curve.Radius**2*math.sin(edge.Length/curve.Radius/2)
            group[1]+=moment*math.cos(angle);group[2]+=moment*math.sin(angle)
            if abs(edge.Length-2*math.pi*curve.Radius)>1e-6:
                for vertex in edge.Vertexes:
                    p=pt(vertex.Point);group[3][p]=group[3].get(p,0)+1
        elif isinstance(curve,Part.Line):
            lines.append(('LINE',tuple(sorted(pt(vertex.Point) for vertex in edge.Vertexes))))
        else:raise RuntimeError('Unsupported profile curve: '+str(type(curve)))
    for (centre,radius),group in circles.items():
        ends=tuple(sorted(p for p,count in group[3].items() if count%2))
        lines.append(('ARC',centre,radius,round(group[0],5),round(group[1],5),round(group[2],5),ends))
    return sorted(lines)
report={'status':'FOR MANUFACTURE REV03 / geometry checked; no certified load rating','geometry':{},'fit':{},'structural_screen':{},'unresolved':[]}
report['plate_material_owner_confirmed']=json.load(open(os.path.join(ROOT,'parameters.json'),encoding='utf-8')).get('plate_material')
report['XTR_underside_reference']={
 'updated':'2026-12-05',
 'rib_thickness_mm':v('bracket_rib_thickness'),
 'recess_depth_mm':v('bracket_recess_depth'),
 'outer_wall_thickness_mm':v('bracket_wall_thickness'),
 'stock_M10_washer_OD_mm':v('mount_washer_diameter'),
 'bearing_seats_coplanar_with_rim':True,
 'cavity_clearance_above_plate_mm':v('spacer_height')+v('bracket_recess_depth'),
 'clearance_above_plate_at_ribs_mm':v('spacer_height'),
 'rib_layout':json.load(open(os.path.join(ROOT,'references','xtr_rib_layout_2026-12-05.json'),encoding='utf-8')),
 'approximate_features':'Rib angles inferred from owner outer-edge spans38-39/~34 as40/35 degree sectors. Central hub, ear profiles and web thickness remain photo approximations, not measured production geometry.'}
for name in ['UpperA','UpperB','Lower','Liner','Spacer','BracketReference']:
    o=d.getObject(name)
    report['geometry'][name]={'valid':o.Shape.isValid(),'solids':len(o.Shape.Solids),'volume_mm3':o.Shape.Volume}
report['invalid_objects']=[o.Name for o in d.Objects if 'Invalid' in o.State]
report['constrained_sketches']={o.Name:o.FullyConstrained for o in d.Objects if o.TypeId=='Sketcher::SketchObject'}
report['outer_corner_rounding']={
 'radius_mm':v('plate_corner_radius'),
 'vertical_profile_corners_only':True,
 'parts':{name:{'native_feature':name+'Outline','radius_mm':v('plate_corner_radius'),'fully_constrained':d.getObject(name+'Outline').FullyConstrained} for name in ['UpperA','UpperB','Lower']},
 'pierce_count_change':0,
 'outer_cut_length_reduction_all_five_plates_mm':5*(8-2*math.pi)*v('plate_corner_radius')}
# Positive overlap against rack / manufactured installed parts. Contacts with
# zero volume are intended bearing faces. Symbolic weld envelopes are omitted.
objects=list(d.Adapters.Group)+[d.XTRMount_A,d.XTRMount_B,d.RailMinus1,d.Rail1,d.Tube0,d.Tube1,d.Tube2]
collisions=[]
for a,b in itertools.combinations(objects,2):
    if not a.Shape.BoundBox.intersect(b.Shape.BoundBox):continue
    c=a.Shape.common(b.Shape)
    if c.Volume>1e-4:collisions.append({'a':a.Name,'b':b.Name,'volume_mm3':c.Volume})
report['unexpected_rigid_part_intersections']=collisions
# Finished hardware components, not the hidden boolean tools / blanks.
hardware=[o for o in d.Hardware.Group if o.Name.startswith(('ClampShank_','ClampHead_','ClampNut_','ClampWasher_','MountBolt_','MountHead_','MountNut_','MountWasher_')) and not o.Name.endswith(('Blank','Bore'))]
hc=[]
for a in hardware:
    for b in objects:
        if not a.Shape.BoundBox.intersect(b.Shape.BoundBox):continue
        c=a.Shape.common(b.Shape)
        if c.Volume>1e-4:hc.append({'a':a.Name,'b':b.Name,'volume_mm3':c.Volume})
report['hardware_to_rigid_part_intersections']=hc
hardware_collisions=[]
for a,b in itertools.combinations(hardware,2):
    if not a.Shape.BoundBox.intersect(b.Shape.BoundBox):continue
    volume=a.Shape.common(b.Shape).Volume
    if volume>1e-4:hardware_collisions.append({'a':a.Name,'b':b.Name,'volume_mm3':volume})
report['hardware_to_hardware_intersections']=hardware_collisions
report['fit']={
 'XTR_mount_pad_offset_from_support_rim_owner_confirmed_mm':0.0,
 'plate_to_rail_clearance_total_nominal_mm':v('rail_gap')-v('plate_width'),
 'plate_to_rail_clearance_total_after_steel_coating_mm':v('rail_gap')-v('plate_width')-2*v('coating_per_face'),
 'head_to_bracket_clearance_nominal_mm':v('head_clearance'),
 'head_clearance_assumed_coating_allowance_mm':3*v('coating_per_face'),
 'head_to_bracket_after_assumed_coatings_mm':v('head_clearance')-3*v('coating_per_face'),
 'minimum_head_clearance_target_mm':v('required_head_clearance'),
 'head_clearance_accepted':v('head_clearance')-3*v('coating_per_face')>=v('required_head_clearance'),
 'required_crown_to_rail_top_minimum_mm':v('plate_bottom')+v('plate_thickness')+v('head_height')+v('required_head_clearance')+3*v('coating_per_face')-v('tube_diameter')/2,
 'clamp_bolt_to_nominal_insulated_tube_radial_envelope_gap_mm':v('clamp_pitch')/2-v('clamp_diameter')/2-v('insulation_envelope_radius'),
 'minimum_clamp_hole_ligament_mm':min(v('edge_distance')-v('clamp_hole')/2,v('plate_width')/2-v('clamp_y_offset')-v('clamp_hole')/2),
 'clamp_Y_coordinates_relative_to_plate_centre_mm':[-v('clamp_y_offset'),v('clamp_y_offset')],
 'lower_washer_side_edge_margin_mm':v('plate_width')/2-v('clamp_y_offset')-v('clamp_washer_diameter')/2,
 'A_minimum_web_between_clamp_and_mount_holes_mm':math.hypot((v('mount_pitch')-v('clamp_pitch'))/2,v('clamp_y_offset'))-(v('clamp_hole')+v('mount_hole'))/2,
 'A_mount_spacer_to_near_clamp_head_gap_mm':min(d.Spacer_AMinus1.Shape.distToShape(o.Shape)[0] for o in hardware if o.Name.startswith('ClampHead_0_')),
 'A_mount_washer_to_near_clamp_shank_gap_mm':min(d.MountWasher_AMinus1.Shape.distToShape(o.Shape)[0] for o in hardware if o.Name.startswith('ClampShank_0_')),
 'A_mount_washer_to_silicone_pad_gap_mm':d.MountWasher_AMinus1.Shape.distToShape(d.LinerAt0_Top.Shape)[0],
 'lower_slot_end_ligament_mm':v('edge_distance')-v('lower_slot_length')/2,
 'lower_slot_size_mm':[v('clamp_hole'),v('lower_slot_length')],
 'lower_slot_adjustment_each_side_mm':v('lower_slot_allowance'),
 'lower_washer_diameter_mm':v('clamp_washer_diameter'),
 'lower_washer_coverage_beyond_farthest_slot_end_at_full_travel_mm':v('clamp_washer_diameter')/2-v('clamp_hole')/2-2*v('lower_slot_allowance'),
 'B_mount_slot_size_mm':[v('mount_hole'),v('mount_slot_length')],
 'B_adjustment_each_side_mm':v('mount_slot_allowance'),
 'B_mount_washer_transverse_bearing_each_side_mm':(v('mount_washer_diameter')-v('mount_hole'))/2,
 'A_mount_hole_end_ligament_mm':v('mount_edge_distance')-v('mount_hole')/2,
 'spacer_height_nominal_mm':v('spacer_height'),
 'clamp_thread_protrusion_below_nut_mm':-v('plate_bottom')-v('plate_thickness')-v('washer_thickness')-v('nut_height')-v('bolt_tip'),
 'M10_projection_below_mount_mm':v('mount_bolt_projection'),
 'M10_thread_protrusion_below_nut_mm':v('mount_bolt_projection')-v('spacer_height')-v('plate_thickness')-v('mount_washer_thickness')-8,
 'tube_span_nominal_mm':v('tube_pitch'),
 'tube_span_allowed_mm':[v('tube_pitch')-v('tube_pitch_tolerance'),v('tube_pitch')+v('tube_pitch_tolerance')],
 'tube_offset_per_clamp_at_worst_span_mm':v('tube_pitch_tolerance')/2,
 'tube_to_M6_surface_gap_at_worst_span_mm':(v('clamp_pitch')-v('clamp_diameter')-v('tube_diameter')-v('tube_pitch_tolerance'))/2,
 'roof_clearance_below_tube_owner_estimate_mm':v('roof_clearance_below_tube'),
 'clamp_tip_to_estimated_roof_mm':v('bolt_tip')-v('roof_z'),
 'weld_intrusion_not_checked':True,'roof_contour_not_measured':True,
 'socket_access': 'Clamp heads tightened before XTR installation; head access obstructed by installed A bracket; lower nut tool swept envelope / roof access require measurement.'}

# Native update check: a measured parameter changes a sketch, body, link and
# tube positions together, then restore it. This is a regeneration check, not
# a structural load test.
aliascell=S.getCellFromAlias('tube_pitch');original=str(S.get(aliascell))
try:
    S.set(aliascell,str(v('tube_pitch')+1));d.recompute()
    report['parameter_update_check']={'long_plate_length_at_pitch_plus_1_mm':d.UpperB.Shape.BoundBox.XLength,'tube2_x_at_pitch_plus_1_mm':d.Tube2.Base.Placement.Base.x}
finally:
    S.set(aliascell,original);d.recompute()

slotcell=S.getCellFromAlias('lower_slot_allowance');original=str(S.get(slotcell))
try:
    S.set(slotcell,str(v('lower_slot_allowance')+1));d.recompute()
    report['slot_parameter_update_check']={'slot_length_mm':v('lower_slot_length'),'native_lower_volume_mm3':d.Lower.Shape.Volume,'sketch_fully_constrained':d.LowerHolePositions.FullyConstrained}
finally:S.set(slotcell,original);d.recompute()
offsetcell=S.getCellFromAlias('bracket_offset_b');original=str(S.get(offsetcell));travel_checks=[]
try:
    for offset in (-v('mount_slot_allowance'),v('mount_slot_allowance')):
        S.set(offsetcell,str(offset));d.recompute()
        moving=[d.XTRMount_B]+[o for o in d.Adapters.Group if o.Name.startswith('Spacer_B')]+[o for o in hardware if o.Name.startswith(('MountBolt_B','MountHead_B','MountNut_B','MountWasher_B'))]
        fixed=[o for o in objects+hardware if o not in moving]
        contacts=[]
        for a1 in moving:
            for b1 in fixed:
                if not a1.Shape.BoundBox.intersect(b1.Shape.BoundBox):continue
                volume=a1.Shape.common(b1.Shape).Volume
                if volume>1e-4:contacts.append({'a':a1.Name,'b':b1.Name,'volume_mm3':volume})
        travel_checks.append({'offset_mm':offset,'bracket_centre_x_mm':d.XTRMount_B.Placement.Base.x,'intersections':contacts})
finally:S.set(offsetcell,original);d.recompute()
report['B_mount_full_travel_check']=travel_checks

# Real 270/290 mm tube spans change only installed positions. The manufactured
# long plate and its round clamp holes remain identical. Centre the plate
# between the tubes to share the pitch error equally between the two clamps.
errorcell=S.getCellFromAlias('tube_pitch_error');error_original=str(S.get(errorcell))
offset_original=str(S.get(offsetcell));span_checks=[]
cut_length=d.UpperB.Shape.BoundBox.XLength;cut_volume=d.UpperB.Shape.Volume
try:
    for error in (-v('tube_pitch_tolerance'),v('tube_pitch_tolerance')):
        S.set(errorcell,str(error))
        for offset in (-v('mount_slot_allowance'),v('mount_slot_allowance'),-error/2):
            S.set(offsetcell,str(offset));d.recompute()
            intersections=[]
            for a1,b1 in itertools.combinations(objects+hardware,2):
                if not a1.Shape.BoundBox.intersect(b1.Shape.BoundBox):continue
                volume=a1.Shape.common(b1.Shape).Volume
                if volume>1e-4:intersections.append({'a':a1.Name,'b':b1.Name,'volume_mm3':volume})
            gaps=[o.Shape.distToShape(d.getObject('Tube%d'%i).Shape)[0] for i in (1,2) for o in hardware if o.Name.startswith('ClampShank_%d_'%i)]
            span_checks.append({'actual_span_mm':v('actual_tube_span'),'plate_shift_from_nominal_mm':error/2,'bracket_slot_offset_mm':offset,'minimum_tube_to_M6_surface_gap_mm':min(gaps),'cut_length_mm':d.UpperB.Shape.BoundBox.XLength,'cut_geometry_unchanged':abs(d.UpperB.Shape.BoundBox.XLength-cut_length)<1e-7 and abs(d.UpperB.Shape.Volume-cut_volume)<1e-6,'intersections':intersections})
finally:
    S.set(errorcell,error_original);S.set(offsetcell,offset_original);d.recompute()
report['tube_pitch_tolerance_checks']=span_checks
counts={prefix:len([o for o in hardware if o.Name.startswith(prefix)]) for prefix in ('ClampShank_','ClampHead_','ClampNut_','ClampWasher_')}
assert all(count==12 for count in counts.values()),counts
report['symmetric_four_bolt_layout']={'hardware_counts':counts,'station_coordinates_mm':[[sx*v('clamp_pitch')/2,sy*v('clamp_y_offset')] for sx in (-1,1) for sy in (-1,1)],'purchased_spacer_washers':8}

m=v('loaded_mass');g=9.81;eta=v('bracket_load_fraction');L=v('actual_tube_span');p=v('mount_pitch');b=v('plate_width');t=v('plate_thickness');E=210000.0
I=b*t**3/12;Z=b*t**2/6;a=(L-p)/2;offset=v('mount_nominal_offset_b')+v('bracket_offset_b');x1=a+offset;x2=L-a+offset
rows=[]
for n in (1,3,5):
    F=m*g*n*eta;Rl=F*(L-(x1+x2)/2)/L;Rr=F-Rl;M=max(Rl*x1,Rr*(L-x2))
    C1=-(Rl*L**3/6-F/2*(L-x1)**3/6-F/2*(L-x2)**3/6)/L
    def deflection(x):return abs((Rl*x**3/6-F/2*max(0,x-x1)**3/6-F/2*max(0,x-x2)**3/6+C1*x)/(E*I))
    rows.append({'uplift_acceleration_g':n,'assumed_fraction_to_B':eta,'force_at_B_N':F,'moment_Nmm':M,'gross_bending_stress_MPa':M/Z,'stress_with_simple_slot_net_width_MPa':M/((b-v('mount_hole'))*t*t/6),'gross_midspan_deflection_mm':deflection(L/2),'gross_maximum_deflection_mm':max(deflection(i*L/2000) for i in range(2001))})
braking=[]
for ax in (1,2,3):
    force=m*g*ax;moment=force*v('cg_height');delta=moment/(v('B_centre')+offset)
    braking.append({'ax_g':ax,'horizontal_inertia_N':force,'overturning_moment_Nm':moment/1000,'reaction_transfer_N':delta,'reaction_low_N_at_1g_down':m*g/2-delta,'reaction_high_N_at_1g_down':m*g/2+delta})
report['structural_screen']={
 'model':'Simply supported upper B at tube centre lines, two equal upward point loads at XTR fasteners, positions account for bracket offset; effective width = full plate; no joint fixity credited. Sensitivity cases, NOT a design load specification.',
 'assumptions':{'mass_kg':m,'fraction_to_B':eta,'E_MPa':E,'span_mm':L,'mount_pitch_from_photo_and_nominal_M10_mm':p,'bracket_offset_B_mm':offset,'I_mm4':I,'Z_mm3':Z,'CG_height_placeholder_mm':v('cg_height')},
 'formulas':{'a':'(L-p)/2','moment_at_zero_offset':'F*a/2; nonzero offset uses max(Rleft*x1, Rright*(L-x2))','stress':'M/Z','deflection_at_zero_offset':'F*a*(3*L^2-4*a^2)/(48*E*I); arbitrary offset uses integrated point-load beam equation','overturning':'m*ax*h; reaction transfer = overturning / outer mount separation'},
 'uplift_cases':rows,'braking_sensitivity':braking,
 'not_covered':['Actual support stiffness and contact/slip','Plate stress concentration and local prying at holes','Tube ovalization, buckling, tube wall bending and weld stresses','Bolt preload, reduced head capacity, fatigue, loosening, combined tension and shear','XTR/stack extension and canister pull-through capacities','Rack/roof and vehicle dynamic load ratings','Wind and off-road shock spectrum','Simultaneous vertical, lateral and braking load combinations'],
 'conclusion':'Sensitivity calculation only; no verified design accelerations, actual CG or material grade supplied. Owner reports an earlier successful 40 kg roof tent installation on these tubes with similar steel plates, and selects the same flat 4 mm plate scheme here. No saddles or stiffeners selected. The calculation does not establish a load rating, fatigue life or required tightening torque.'}
report['unresolved']=[
 'XTR M10 confirmed. Pitch estimated as 66.71 outside span minus nominal 10 mm diameter = 56.71; owner ribs2, recess14, outer wall4 and washerOD25 recorded 2026-12-04. Rib angles, hub, ears, washer thickness and web thickness remain approximate. Overall diameter115.94 from owner photo.',
 'Tube span refined from clear gap about 255 plus OD35 to 290+/-10 mm. Canister outer/inner recess spans 500/240 => mount centre spacing about 370 mm; no further geometric measurements requested.',
 'Rail thickness 9 mm measured by owner; rail underside assumed directly on tube crown. M6 button head clearance only 0.7 mm before coatings, below the proposed 1 mm target; check selected head / compressed liner / finish stack before manufacture.',
 'Roof clearance accepted as owner estimate about 100 mm below tube; roof curvature and actual swept tool envelopes remain schematic.',
 'Tube wall / alloy, rail section / weld geometry, AISI430 mill certificate / delivery standard, fastener grade / torque / locking method.',
 'Manufacturer loads for XTR and stacked canisters / extensions; loaded CG and vehicle/rack rating.',
 'Finished coating stack, sheet isolation compression / creep and local tube contact pressure; owner-selected flat 4 mm steel scheme retained.']
# Verify contour semantics and coordinates by parsing independent DXF tokens.
dxfchecks={}
for filename in sorted(os.listdir(os.path.join(ROOT,'exports','dxf_1to1'))):
    if not filename.endswith('.dxf'):continue
    data=open(os.path.join(ROOT,'exports','dxf_1to1',filename)).read().splitlines();pairs=list(zip(data[::2],data[1::2]));entities=[];cur=None
    for code,val in pairs:
        if code=='0':
            if cur:entities.append(cur)
            cur={'type':val}
        elif cur:cur[code]=val
    if cur:entities.append(cur)
    ls=[e for e in entities if e['type']=='LINE'];cs=[e for e in entities if e['type']=='CIRCLE'];arcs=[e for e in entities if e['type']=='ARC']
    dxfchecks[filename]={'lines':len(ls),'circles':len(cs),'arcs':len(arcs),'radii_mm':[float(e['40']) for e in cs+arcs],'no_dimension_or_text_entities':not any(e['type'] in ('TEXT','MTEXT','DIMENSION') for e in entities)}
    # Independently reconstruct DXF entities and compare them against the
    # bottom planar face of the native part, including all inner contours.
    edges=[]
    for e in entities:
        if e['type']=='LINE':edges.append(Part.makeLine(App.Vector(float(e['10']),float(e['20']),0),App.Vector(float(e['11']),float(e['21']),0)))
        elif e['type']=='CIRCLE':edges.append(Part.makeCircle(float(e['40']),App.Vector(float(e['10']),float(e['20']),0)))
        elif e['type']=='ARC':
            start,end=float(e['50']),float(e['51'])
            if end<=start:end+=360
            def point(angle):
                a=math.radians(angle);return App.Vector(float(e['10'])+float(e['40'])*math.cos(a),float(e['20'])+float(e['40'])*math.sin(a),0)
            edges.append(Part.Arc(point(start),point((start+end)/2),point(end)).toShape())
    wires=[Part.Wire(group) for group in Part.sortEdges(edges)]
    assert all(w.isClosed() for w in wires),(filename,'open cutting contour')
    faces=sorted([Part.Face(w) for w in wires],key=lambda face:face.Area,reverse=True)
    area=faces[0].Area-sum(face.Area for face in faces[1:])
    partname=next(name for key,name in [('01_','UpperA'),('02_','UpperB'),('03_','Lower'),('04_','Liner'),('05_','Spacer')] if filename.startswith(key))
    native=d.getObject(partname).Shape
    # Use the drawing datum, not a tessellated cylindrical bounding box.
    # A cached cylinder box can miss its true extremum by a few micrometres.
    sizes={'UpperA':('short_length','plate_width'),'UpperB':('long_length','plate_width'),'Lower':('lower_length','plate_width'),'Liner':('isolation_pad_width','isolation_pad_length')}
    if partname!='Spacer':
        lk,wk=sizes[partname]
        for edge in edges:edge.translate(App.Vector(-v(lk)/2,-v(wk)/2,0))
    bottom=max([face for face in native.Faces if face.BoundBox.ZLength<1e-7 and abs(face.BoundBox.ZMin)<1e-7],key=lambda face:face.Area)
    matches=boundary_signature(edges)==boundary_signature(bottom.Edges)
    difference=abs(area-bottom.Area)
    dxfchecks[filename].update({'closed_contours':len(wires),'native_area_difference_mm2':difference,'exact_planar_boundary_matches':matches,'matches_native':matches and difference<1e-5})
    assert matches and difference<1e-5,(filename,'DXF differs from native planar boundary',difference)
report['cutting_dxf_check']=dxfchecks
files={}
for directory,_,filenames in os.walk(os.path.join(ROOT,'exports')):
    for filename in filenames:
        path=os.path.join(directory,filename);files[os.path.relpath(path,ROOT)]=hashlib.sha256(open(path,'rb').read()).hexdigest()
report['export_sha256']=files
path=os.path.join(ROOT,'validation.json');open(path,'w',encoding='utf-8').write(json.dumps(report,indent=2,ensure_ascii=False))
d.recompute()
if App.GuiUp:d.save()
print('Validation saved:',path)
print('rigid collisions',len(collisions),'hardware collisions',len(hc))
print('hardware pair collisions',len(hardware_collisions))
print('uplift screen',rows)
