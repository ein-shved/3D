"""Conditional handle clearance in the one-plate trial; no measured handle dims.

Photographs show an inset handle. Its exact bottom profile is unknown.
Keep the earlier flat750mm envelope check as a conservative comparison.
"""
from pathlib import Path
import json
import FreeCAD as App

ROOT=Path(__file__).resolve().parent
d=App.getDocument('CanisterMount');s=d.UnifiedParams;g=d.UnifiedTrial
assert not d.getObject('UnifiedHandleFrame')
for row,name,val in [(40,'handle_zone_length',70),(41,'handle_span',150),
                     (42,'handle_bar',15),(43,'handle_lift_trial',10)]:
 s.set('A'+str(row),name);s.set('B'+str(row),str(val));s.setAlias('B'+str(row),name)
 s.set('C'+str(row),'ILLUSTRATIVE ONLY / not measured;10mm lift is a fit scenario')
d.recompute()
def expr(o,prop,text):o.setExpression(prop,text)
# Main lower plane stops at the illustrative root of the end handle.
expr(d.UnifiedCanisterSlab,'Length','UnifiedParams.canister_length-UnifiedParams.handle_zone_length')
pieces=[]
def box(name,L,W,X,Y):
 o=d.addObject('Part::Box',name);g.addObject(o)
 for prop,val in [('Length',L),('Width',W),('Height','2'),('Placement.Base.x',X),
                  ('Placement.Base.y',Y),('Placement.Base.z','UnifiedParams.canister_bottom+UnifiedParams.handle_lift_trial')]:expr(o,prop,val)
 pieces.append(o);return o
box('UnifiedHandleGrip','UnifiedParams.handle_bar','UnifiedParams.handle_span',
    'UnifiedParams.canister_front-UnifiedParams.handle_bar','-UnifiedParams.handle_span/2')
for side in (-1,1):
 box('UnifiedHandleArm'+str(side).replace('-','Minus'),
     'UnifiedParams.handle_zone_length-UnifiedParams.handle_bar','UnifiedParams.handle_bar',
     'UnifiedParams.canister_front-UnifiedParams.handle_zone_length',
     '-UnifiedParams.handle_span/2' if side<0 else 'UnifiedParams.handle_span/2-UnifiedParams.handle_bar')
frame=d.addObject('Part::MultiFuse','UnifiedHandleFrame');g.addObject(frame)
frame.Shapes=pieces;frame.Refine=True
frame.Label='Ручка • УСЛОВНО выше дна на10 мм • размеры не измерены'
frame.addProperty('App::PropertyString','GeometryNote','Documentation')
frame.GeometryNote='Illustrative70mm end zone, span150, bars15 and underside lift10; NONE are owner measurements. Manufacturer side photographs show thinner inset handle. Required clearance for current shortened studs: lift>7.5mm; target8.5 for1mm gap. This is a feasibility illustration, not confirmed physical fit.'
d.UnifiedCanisterBottom.Label='Условная нижняя поверхность корпуса • форма дна приближена'
d.UnifiedCanisterBottom.GeometryNote='Catalogue750x100x350, equal end overhang190 per owner symmetry. Main body/handle boundary70mm from front is illustrative.2mm slab is only a lower-surface envelope. Mount recesses radius70 schematic. No exact bottom moulding or handle dimensions claimed.'
d.UnifiedPlate.DesignStatus='One native plate on two outer tubes, four KERN M8x36 U-bolts, middle tube not clamped. Handle is inset per owner/photo; actual dimensions unknown. Conditional10mm handle lift clears current studs by2.5mm. Requires actual lift>7.5mm;1mm clearance at8.5mm. No structural assessment or cutting release.'
d.recompute()
assert frame.Shape.isValid() and len(frame.Shape.Solids)==1
report_path=ROOT/'references/unified_plate_fit.json'
report=json.loads(report_path.read_text())
report['initial_rectangular_envelope']={
 'signed_plan_gap_mm':report['front_nut_to_canister_signed_gap_mm'],
 'intersections':report['canister_envelope_intersections'],
 'scope':'Conservative rectangular750x350 lower plane; superseded near handle, not proof of actual canister collision.'}
links=list(d.UnifiedHardware.Group)
clashes=[]
for o in links:
 for other in (d.UnifiedCanisterBottom,frame):
  vol=o.Shape.common(other.Shape).Volume
  if vol>1e-4:clashes.append({'part':o.Name,'other':other.Name,'overlap_mm3':vol})
assert not clashes,clashes
front=[o for o in links if '_2_' in o.Name]
bottom=float(s.get('canister_bottom'))
required=max(o.Shape.BoundBox.ZMax for o in front)-bottom
nut_required=max(o.Shape.BoundBox.ZMax for o in front if '_Nut_' in o.Name)-bottom
report['status']='CONDITIONAL GEOMETRIC FIT WITH ILLUSTRATIVE INSET HANDLE / actual handle dimensions unknown'
report['handle_trial']={
 'side_photo_source':'https://samaratara.ru/upload/iblock/b76/spd6ljtq8phs4k3biz27lpc71hyqeptp.jpg',
 'owner_observation':'Handle thinner than body, mounting bracket fully recessed; body lower plane flush with XTR lower plane.',
 'dimensions_are_illustrative_not_measured':True,
 'front_zone_length_mm':float(s.get('handle_zone_length')),
 'span_mm':float(s.get('handle_span')),'bar_mm':float(s.get('handle_bar')),
 'assumed_lift_mm':float(s.get('handle_lift_trial')),
 'required_lift_above_body_bottom_for_studs_mm':required,
 'required_lift_above_body_bottom_for_nuts_mm':nut_required,
 'required_lift_for1mm_stud_clearance_mm':required+1,
 'stud_vertical_clearance_in10mm_trial_mm':float(s.get('handle_lift_trial'))-required,
 'hardware_intersections_in_trial':clashes,
 'scope':'Applies only where each hardware footprint is inside the raised handle region or outside the canister. Handle roots/shoulders require the actual contour.'}
report['canister_envelope_intersections']=clashes
report['limitations'].append('New handle region is an illustrative contour, not a measured CAD model. No guaranteed fit until actual underside clearance/shoulder location established. The earlier8.8mm plan overlap can occur under the thinner handle without3D collision.')
report_path.write_text(json.dumps(report,ensure_ascii=False,indent=2))
if App.GuiUp:
 for o in pieces:o.Visibility=False
 frame.Visibility=True;frame.ViewObject.ShapeColor=(.83,.17,.15);frame.ViewObject.Transparency=55
 d.UnifiedCanisterBottom.ViewObject.Transparency=85
 d.UnifiedPlate.Visibility=True;d.UnifiedThroughHoles.Visibility=True
 d.save()
print('Handle lift required: studs',required,'nuts',nut_required,'mm; illustrative10mm lift gap',10-required)
print('Four U-bolts, no middle clamp; trial intersections:',clashes)
