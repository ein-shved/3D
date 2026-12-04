"""Add the original four-M6 middle clamp to the unified native plate.

Original lower plate and all older plate bodies remain unchanged.
Run once in the existing FreeCAD document; further edits use native parameters.
"""
from pathlib import Path
import ast,json,math
import FreeCAD as App
import Part,Sketcher

ROOT=Path(__file__).resolve().parent
d=App.getDocument('CanisterMount');S=d.UnifiedParams
assert not d.getObject('UnifiedMiddleClamp'),'Middle clamp already added.'
old={n:d.getObject(n).Shape.copy() for n in ('UpperA','UpperB','Lower','UpperA001','UpperB001')}
# Remove the one small centre hole, including its native sketch constraints.
sk=d.UnifiedHoles
for i in reversed(range(sk.GeometryCount)):
 geo=sk.Geometry[i]
 if isinstance(geo,Part.Circle) and abs(geo.Center.x-(float(S.get('middle_tube_x'))-float(S.get('plate_centre'))))<1e-5 and abs(geo.Center.y)<1e-5:
  sk.delGeometry(i)
try:cell=S.getCellFromAlias('middle_hole_diameter')
except Exception:cell=None
if cell:
 S.setAlias(cell,'');S.set(cell,'')
 S.set('A'+cell[1:],'');S.set('C'+cell[1:],'')
params=[('middle_clamp_pitch','=Params.clamp_pitch'),
        ('middle_clamp_y_offset','=Params.clamp_y_offset'),
        ('middle_clamp_hole','=Params.clamp_hole'),
        ('middle_slot_allowance','=Params.lower_slot_allowance'),
        ('middle_clamp_centre','=middle_tube_x-plate_centre')]
for row,(name,val) in enumerate(params,48):
 S.set('A'+str(row),name);S.set('B'+str(row),val);S.setAlias('B'+str(row),name)
 S.set('C'+str(row),'Original M6 clamp / unchanged lower plate and slot travel')
d.recompute()
V=App.Vector
def value(alias):return float(S.get(alias))
def expr(o,prop,text):o.setExpression(prop,text)
src=(ROOT/'build_model.py').read_text();tree=ast.parse(src)
node=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='add_slots')
code=ast.get_source_segment(src,node).replace('Params.','UnifiedParams.')
exec(compile(code,'native_slot_helper','exec'),globals())
add_slots(sk,'middle_clamp_pitch','middle_clamp_hole','middle_slot_allowance',
          'middle_clamp_y_offset','middle_clamp_centre')
group=d.addObject('App::DocumentObjectGroup','UnifiedMiddleClamp');d.UnifiedTrial.addObject(group)
group.Label='Средняя труба • 4 М6×60 + прежняя ответная пластина'
def linked(source,name):
 o=d.addObject('App::Link',name);o.setLink(source);group.addObject(o)
 o.Placement=source.Placement;return o
lower=d.addObject('App::Link','UnifiedMiddleLower');lower.setLink(d.Lower);group.addObject(lower)
lower.Placement=d.InstalledLower1.Placement
lower.Label='Прежняя ответная пластина • 86×64×4 • пазы6.6×10.6'
hardware=[]
for source in d.Hardware.Group:
 if source.Name.startswith(('ClampShank_1_','ClampHead_1_','ClampWasher_1_','ClampNut_1_')) and not source.Name.endswith(('Blank','Bore')):
  hardware.append(linked(source,'UnifiedMiddle_'+source.Name))
assert len(hardware)==16,len(hardware)
liners=[]
for suffix in ('Top','Bottom'):
 o=d.addObject('App::Link','UnifiedMiddleLiner'+suffix);o.setLink(d.Liner)
 o.Placement=d.getObject('LinerAt1_'+suffix).Placement;group.addObject(o);liners.append(o)
d.recompute()
assert sk.FullyConstrained and d.UnifiedPlate.Shape.isValid() and len(d.UnifiedPlate.Shape.Solids)==1
flat_faces=[f for f in d.UnifiedPlate.Shape.Faces if f.BoundBox.ZLength<1e-7]
assert len(max(flat_faces,key=lambda f:f.Area).Wires)==17 #Outline plus16 holes
for n,original in old.items():
 cur=d.getObject(n).Shape
 assert abs(original.Volume-cur.Volume)<1e-5 and abs(original.Area-cur.Area)<1e-5,n
rigid=[d.UnifiedPlate,lower,d.Tube0,d.Tube1,d.Tube2,d.RailMinus1,d.Rail1,d.XTRMount_A,d.XTRMount_B]
clashes=[]
for a in hardware:
 for b in rigid:
  if not a.Shape.BoundBox.intersect(b.Shape.BoundBox):continue
  volume=a.Shape.common(b.Shape).Volume
  if volume>1e-4:clashes.append({'a':a.Name,'b':b.Name,'overlap_mm3':volume})
assert not clashes,clashes
heads=[o for o in hardware if 'ClampHead_' in o.Name]
head_top=max(o.Shape.BoundBox.ZMax for o in heads)
head_gap=float(d.Params.get('rail_top'))-head_top
assert head_gap>0
# Confirm the newly requested slots are four closed capsule profiles, no rivet.
assert sk.GeometryCount==46,sk.GeometryCount
for x in (value('middle_tube_x')-28,value('middle_tube_x')+28):
 for y in (-20,20):
  test=App.Vector(x,y,float(d.Params.get('plate_bottom'))+2)
  assert not d.UnifiedPlate.Shape.isInside(test,1e-6,False)
assert d.UnifiedPlate.Shape.isInside(App.Vector(value('middle_tube_x'),0,float(d.Params.get('plate_bottom'))+2),1e-6,False)
d.UnifiedPlate.Label='Единая пластина • 4 стремянки + средний зажим4М6 • V2'
d.UnifiedPlate.DesignStatus='V2 geometry: four KERN M8 U-bolts on outer tubes; original four M6x60 ISO7380 low heads and original lower plate on middle tube. Four6.6x10.6 middle slots at56x40; no centre rivet hole. Lower unchanged86x64x4. Head/body gap0.7 nominal. Conditional previous strength results do not establish failure order of XTR/rack/updated assembly.'
d.UnifiedHardware.Label='Крайние трубы • 4 стремянки М8'
report_path=ROOT/'references/unified_plate_fit.json';report=json.loads(report_path.read_text())
report['status']='V2 GEOMETRY / four outer U-bolts plus real middle four-M6 clamp'
report['middle_tube_clamped']=True
report['clamped_tube_centres_mm']=[0,value('middle_tube_x'),value('tube_span')]
report.pop('middle_tube_hole',None)
report['middle_M6_clamp']={'quantity':4,'bolts':'M6x60 ISO7380 low head, original selected product',
 'pattern_XY_mm':[56,40],'upper_slots_mm':[6.6,10.6],'upper_slot_direction':'X',
 'lower_original_unchanged':True,'lower_master':'Lower','lower_plate_mm':[86,64,4],
 'lower_slots_mm':[6.6,10.6],'centre_rivet_hole_removed':True,
 'head_top_z_mm':head_top,'clearance_to_canister_body_lower_plane_mm':head_gap,
 'nominal_bolt_to_tube_side_gap_mm':(56-6-35)/2,'hardware_rigid_intersections':clashes}
report['cutting_profiles_v2']={'folder':'exports/dxf_v2','one_unified_plate':1,'original_lower_plate':1}
report['limitations'].append('V2 adds a real middle M6 clamp and removes rivet hole. Previous two-station first-yield analysis is superseded; no ranking of whole-assembly failure mechanisms established.')
report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2))
if App.GuiUp:
 group.Visibility=True
 for b in (d.Lower,d.Liner):
  b.Visibility=False;b.Tip.Visibility=True
 for o in hardware+[lower]+liners:o.Visibility=True
 d.UnifiedPlate.Visibility=True;d.UnifiedThroughHoles.Visibility=True;sk.Visibility=False
 d.UnifiedOutline.Visibility=False;d.UnifiedPad.Visibility=False
 App.setActiveDocument(d.Name)
 import FreeCADGui as Gui
 Gui.Selection.clearSelection();Gui.activeDocument().activeView().viewIsometric();Gui.activeDocument().activeView().fitAll();Gui.updateGui()
 d.save()
print('V2 middle clamp:4 M6, slots6.6x10.6; original lower unchanged; centre rivet hole removed')
print('M6 head gap:',head_gap,'mm; intersections:',clashes)
