"""One native plate on two outer tubes, four U-bolts, shared rack/mounts.

Adds a separate Body in the existing FreeCAD document; preserves old variants.
Only geometry. A catalogue envelope is not the measured canister bottom profile.
"""
from pathlib import Path
import ast, json, math, hashlib
import FreeCAD as App
import Part, Sketcher

ROOT=Path(__file__).resolve().parent
d=App.getDocument('CanisterMount')
assert not d.getObject('UnifiedTrial'),'Unified trial already exists; edit its native parameters instead of rebuilding.'
original={n:d.getObject(n).Shape.copy() for n in ('UpperA','UpperB','Lower','UpperA001','UpperB001')}
group=d.addObject('App::DocumentObjectGroup','UnifiedTrial')
group.Label='Единая пластина • 4 стремянки • крайние трубы'
S=d.addObject('Spreadsheet::Sheet','UnifiedParams');group.addObject(S)
S.Label='Единая пластина • параметры примерки'
S.set('A1','ГЕОМЕТРИЧЕСКАЯ ПРИМЕРКА / НЕ ДЛЯ РЕЗКИ')
params={
 'plate_width':'=68.85-2', 'plate_thickness':'=Params.plate_thickness',
 'plate_corner_radius':'=Params.plate_corner_radius',
 'tube_span':'=2*Params.tube_pitch', 'front_slot_allowance':'=Params.tube_pitch_tolerance',
 'clamp_pitch':'44', 'clamp_hole':'9', 'clamp_y_offset':'25',
 'edge_distance':'15', 'mount_hole':'=Params.mount_hole',
 'mount_pitch':'=Params.mount_pitch', 'mount_slot_allowance':'=Params.mount_slot_allowance',
 'mount_spacing':'=Params.canister_mount_spacing',
 'left_extent':'=Params.short_length/2',
 'right_extent':'=tube_span+clamp_pitch/2+front_slot_allowance+edge_distance',
 'plate_length':'=left_extent+right_extent',
 'plate_centre':'=(right_extent-left_extent)/2',
 'rear_hole_centre':'=-plate_centre',
 'front_hole_centre':'=tube_span-plate_centre',
 'front_mount_centre':'=mount_spacing-plate_centre',
 'canister_length':'750','canister_width':'350',
 'end_overhang':'=(canister_length-mount_spacing)/2',
 'canister_front':'=mount_spacing+end_overhang',
 'canister_rear':'=-end_overhang',
 'front_left_nut_centre':'=tube_span-clamp_pitch/2',
 'plate_bottom':'=Params.plate_bottom', 'plate_top':'=Params.plate_top',
 'canister_bottom':'=Params.rail_top',
 'middle_tube_x':'=Params.tube_pitch'}
for row,(name,value) in enumerate(params.items(),3):
 S.set('A'+str(row),name);S.set('B'+str(row),value);S.setAlias('B'+str(row),name)
 S.set('C'+str(row),'Manufacturer catalogue; symmetry per owner; bottom outline approximate' if name.startswith('canister_') else 'Geometry trial / derived')
S.setColumnWidth('A',220);S.setColumnWidth('B',170);S.setColumnWidth('C',300)
d.recompute()
V=App.Vector
def value(alias):return float(S.get(alias))
def expr(o,prop,text):o.setExpression(prop,text)
# Reuse the project's native fully constrained sketch constructors.
src=(ROOT/'build_model.py').read_text()
tree=ast.parse(src)
for node in tree.body:
 if isinstance(node,ast.FunctionDef) and node.name in ('rounded_rect_sketch','hole_sketch','add_slots'):
  code=ast.get_source_segment(src,node).replace('Params.','UnifiedParams.')
  exec(compile(code,'native_sketch_helpers','exec'),globals())
body=d.addObject('PartDesign::Body','UnifiedPlate');group.addObject(body)
body.Label='Единая пластина • 673.36×66.85×4 • 4 стремянки'
outline=rounded_rect_sketch(body,'UnifiedOutline','plate_length','plate_width')
pad=body.newObject('PartDesign::Pad','UnifiedPad');pad.Profile=outline
expr(pad,'Length','UnifiedParams.plate_thickness');d.recompute()
# Rear U-bolt holes and M10 holes are round. Front U-bolts slide together
# in four29x9 slots to accommodate the existing outer tube position allowance.
rounds=[]
for sx in (-1,1):
 for sy in (-1,1):
  rounds.append(('%d*UnifiedParams.clamp_pitch/2-UnifiedParams.plate_centre'%sx,
                 'UnifiedParams.clamp_hole','%d*UnifiedParams.clamp_y_offset'%sy))
for sx in (-1,1):
 rounds.append(('%d*UnifiedParams.mount_pitch/2-UnifiedParams.plate_centre'%sx,
                'UnifiedParams.mount_hole'))
holes=hole_sketch(body,'UnifiedHoles',rounds,'UnifiedParams.plate_thickness')
add_slots(holes,'clamp_pitch','clamp_hole','front_slot_allowance','clamp_y_offset','front_hole_centre')
add_slots(holes,'mount_pitch','mount_hole','mount_slot_allowance',None,'front_mount_centre')
pocket=body.newObject('PartDesign::Pocket','UnifiedThroughHoles');pocket.Profile=holes
expr(pocket,'Length','UnifiedParams.plate_thickness')
expr(body,'Placement.Base.x','UnifiedParams.plate_centre')
expr(body,'Placement.Base.z','UnifiedParams.plate_bottom')
body.addProperty('App::PropertyString','DesignStatus','Documentation')
body.DesignStatus='Separate geometry trial: only two outer tubes clamped, four KERN M8x36 U-bolts total; middle tube not clamped. Canister bottom coplanar with XTR lower plane. Catalogue750 length causes front nut/canister overlap. No strength calculation; previous plate bodies and cutting DXFs preserved.'
d.recompute()
assert body.Shape.isValid() and len(body.Shape.Solids)==1
assert outline.FullyConstrained and holes.FullyConstrained
hardware=d.addObject('App::DocumentObjectGroup','UnifiedHardware');group.addObject(hardware)
hardware.Label='4 стремянки М8 • средняя труба без крепежа'
links=[]
for source in d.KERN_Ubolts.Group:
 if not source.Name.startswith(('KERN_Ubolt_','KERN_Nut_','KERN_Washer_')):continue
 if not any('_%d_'%i in source.Name for i in (0,2)):continue
 o=d.addObject('App::Link','Unified_'+source.Name);o.setLink(source);hardware.addObject(o)
 o.Placement=source.Placement
 if '_2_' in source.Name:
  expr(o,'Placement.Base.x',str(source.Placement.Base.x)+'+Params.tube_pitch_error')
 links.append(o)
assert len(links)==20,len(links)
# A2mm slab represents ONLY the lower clearance surface, not wall thickness.
# Pockets are deliberately generous visual exclusions around the known mounts;
# the front edge check is far outside them and independent of pocket details.
env=d.addObject('Part::Box','UnifiedCanisterSlab');group.addObject(env)
for prop,formula in [('Length','UnifiedParams.canister_length'),('Width','UnifiedParams.canister_width'),
                     ('Height','2'),('Placement.Base.x','UnifiedParams.canister_rear'),
                     ('Placement.Base.y','-UnifiedParams.canister_width/2'),
                     ('Placement.Base.z','UnifiedParams.canister_bottom')]:expr(env,prop,formula)
pockets=[]
for i,xc in enumerate(('0','UnifiedParams.mount_spacing')):
 o=d.addObject('Part::Cylinder','UnifiedCanisterPocket%d'%i);group.addObject(o)
 o.Radius=70;o.Height=4;expr(o,'Placement.Base.x',xc)
 expr(o,'Placement.Base.z','UnifiedParams.canister_bottom-1');pockets.append(o)
tool=d.addObject('Part::MultiFuse','UnifiedCanisterPockets');group.addObject(tool);tool.Shapes=pockets
envelope=d.addObject('Part::Cut','UnifiedCanisterBottom');group.addObject(envelope)
envelope.Base=env;envelope.Tool=tool
envelope.Label='Условный низ канистры 750×350 • карманы схематично'
envelope.addProperty('App::PropertyString','GeometryNote','Documentation')
envelope.GeometryNote='Owner: bottom flush with XTR lower plane; equal end overhang. Manufacturer750x100x350. This2mm slab is only a clearance envelope, not exact bottom wall or recess geometry; excludes radius70 around each mount for visualization only.'
d.recompute()
assert envelope.Shape.isValid()
clashes=[]
for o in links:
 vol=o.Shape.common(envelope.Shape).Volume
 if vol>1e-4:clashes.append({'part':o.Name,'canister_overlap_mm3':vol})
nuts=[o for o in links if o.Name.startswith('Unified_KERN_Nut_2_')]
front_min=min(v.Point.x for o in nuts for v in o.Shape.Vertexes)
clearance=front_min-value('canister_front')
# Check hardware vs shared rack, new plate and unchanged XTR poses.
rigid=[body,d.XTRMount_A,d.XTRMount_B,d.Tube0,d.Tube1,d.Tube2,d.RailMinus1,d.Rail1]
rigid_clashes=[]
for a in links:
 for b in rigid:
  if not a.Shape.BoundBox.intersect(b.Shape.BoundBox):continue
  vol=a.Shape.common(b.Shape).Volume
  if vol>1e-4:rigid_clashes.append({'part':a.Name,'other':b.Name,'overlap_mm3':vol})
assert not rigid_clashes,rigid_clashes
for n,old in original.items():
 cur=d.getObject(n).Shape
 assert abs(old.Volume-cur.Volume)<1e-5 and abs(old.Area-cur.Area)<1e-5,n
report={'status':'DIMENSIONAL TRIAL; FRONT CANISTER ENVELOPE COLLISION AT750mm',
 'document':'CanisterMount.FCStd','group':group.Name,'body':body.Name,
 'plate_mm':{'length':value('plate_length'),'width':value('plate_width'),'thickness':value('plate_thickness'),
             'corner_radius':value('plate_corner_radius'),'rear_limit':-value('left_extent'),'front_limit':value('right_extent')},
 'clamped_tube_centres_mm':[0,value('tube_span')],'middle_tube_clamped':False,
 'Ubolts':4,'thread_ends':8,'rear_holes_mm':9,'front_slots_mm':[9,29],
 'mount_centres_mm':[0,value('mount_spacing')],
 'canister':{'source':'https://samaratara.ru/catalog/ekspeditsionnye-tovary/kanistry-ekstrim/665/',
             'overall_dimensions_mm':[750,100,350],'equal_end_overhang_owner_assumption':True,
             'derived_overhang_mm':value('end_overhang'),'front_edge_x_mm':value('canister_front'),
             'bottom_z_mm':value('canister_bottom'),'exact_bottom_outline_known':False},
 'front_nut_min_x_mm':front_min,'front_nut_to_canister_signed_gap_mm':clearance,
 'canister_envelope_intersections':clashes,'hardware_rigid_intersections':rigid_clashes,
 'tube_position_sensitivity': [{'outer_tube_shift_mm':delta,'front_nut_signed_gap_mm':clearance+delta} for delta in (-10,0,10)],
 'alternative730mm_envelope_signed_gap_mm':clearance+10,
 'limitations':['750 is the manufacturer overall dimension; actual bottom can be shorter near handles/spout/rounded ends.',
                'Radius70 mount clearances in the slab are schematic; the front nut collision is outside these exclusions.',
                'Rear nut/rib clearance0.36 from previous trial, nut orientation and actual included washer dimensions still unverified.',
                'KERN inner36 around tube35 leaves0.5radial room; full uncompressed1mm sleeve does not fit.',
                'Outer-tube tolerance modeled as +/-10mm consistent with existing assembly; independent +/-10 per bay could accumulate +/-20 and is not covered by these slots.',
                'No load/deflection calculation. Existing release and all previous plate bodies/DXFs retained.']}
(ROOT/'references/unified_plate_fit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
if App.GuiUp:
 for g in (d.Rack,d.Adapters,d.Hardware,d.BracketReferences,d.M8Trial,group,hardware):g.Visibility=True
 for o in d.Objects:
  if o.ViewObject and o.TypeId!='App::DocumentObjectGroup':o.Visibility=False
 for o in d.Rack.Group:
  if o.Name in ('Tube0','Tube1','Tube2','RailMinus1','Rail1'):o.Visibility=True
 for b in (d.UpperA,d.UpperB,d.Lower)+tuple(d.M8PlateBodies.Group):
  b.Tip.Visibility=True;b.Visibility=False
 for o in d.Hardware.Group:
  if o.Name.startswith(('MountBolt_','MountHead_','MountNut_','MountWasher_')) and not o.Name.endswith(('Blank','Bore')):o.Visibility=True
 for o in d.Adapters.Group:
  if o.Name.startswith('Spacer_') or o.Name in ('LinerAt0_Top','LinerAt2_Top'):o.Visibility=True
 d.XTRMount_A.Visibility=True;d.XTRMount_B.Visibility=True
 for o in links:o.Visibility=True
 outline.Visibility=False;pad.Visibility=False;holes.Visibility=False
 body.Visibility=True;pocket.Visibility=True
 pocket.ViewObject.ShapeColor=(.95,.52,.12)
 for o in [env,tool]+pockets:o.Visibility=False
 envelope.Visibility=True;envelope.ViewObject.ShapeColor=(.85,.16,.15);envelope.ViewObject.Transparency=85
 App.setActiveDocument(d.Name)
 import FreeCADGui as Gui
 Gui.Selection.clearSelection();Gui.activeDocument().activeView().viewIsometric();Gui.activeDocument().activeView().fitAll();Gui.updateGui()
 d.save()
print('Unified native plate:',report['plate_mm'])
print('Nut signed clearance to750 envelope:',clearance,'mm; collisions:',clashes)
print('Old plates preserved; four U-bolts only; no load calculation')
# Latest V2 also includes the owner's original four-M6 middle clamp.
if App.GuiUp:
 middle_path=ROOT/'add_middle_M6_clamp.py'
 exec(compile(middle_path.read_text(),str(middle_path),'exec'),
      {'__file__':str(middle_path),'__name__':'__main__'})
