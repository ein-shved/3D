"""Separate dimensional trial of KERN RKU00080362010. No load calculation.

Run with FreeCAD. Reads the released assembly and writes only variants/KERN_M8x36.
Uses the owner's linked product drawing: ID36, height68, M8, thread length40.
Native torus/cylinders/booleans and the copied editable plate sketches persist.
"""
from pathlib import Path
import json, math, hashlib
import FreeCAD as App
import Part

ROOT = Path(__file__).resolve().parent
OUT = ROOT/'variants/KERN_M8x36'
OUT.mkdir(parents=True, exist_ok=True)
baseline = ROOT/'CanisterMount.FCStd'
baseline_hash = hashlib.sha256(baseline.read_bytes()).hexdigest()
d = App.openDocument(str(baseline))
d.Label = 'TLC70 • примерка КЕРН M8×36 • НЕ ДЛЯ РЕЗКИ'
for name in [o.Name for o in d.Objects if o.TypeId.startswith('TechDraw::')]:
    if d.getObject(name):d.removeObject(name)
s = d.Params
def set_param(alias, value):
    s.set(s.getCellFromAlias(alias), str(value))
for alias, value in {'clamp_pitch':44, 'clamp_y_offset':25, 'clamp_hole':9,
                     'clamp_diameter':8, 'plate_width':66.85}.items():
    set_param(alias, value)
for row, alias, value in [(132,'ubolt_trim',8), (133,'ubolt_original_height',68),
                          (134,'ubolt_inner_diameter',36), (135,'ubolt_thread_length',40)]:
    s.set('A'+str(row),alias);s.set('B'+str(row),str(value));s.setAlias('B'+str(row),alias)
    s.set('C'+str(row),'KERN product drawing; trim8 is a trial machining proposal' if alias=='ubolt_trim' else 'KERN product drawing')
s.set('A1','ПРИМЕРКА КЕРН M8×36 / НЕ ДЛЯ РЕЗКИ')
d.recompute()
for o in d.Objects:
    if o.TypeId=='Sketcher::SketchObject':o.Label=o.Label.replace('M6','M8')
    if o.Name.startswith(('Clamp','ButtonHead_','Socket_','InstalledLower','LinerAt')) and not o.Name.endswith('_Top'):
        if o.ViewObject:o.ViewObject.Visibility=False
d.UpperA.Label='A • новая копия под М8 • 92.71×66.85×4'
d.UpperB.Label='B • новая копия под М8 • 364×66.85×4'
for ob in (d.UpperA,d.UpperB):
    ob.DesignStatus='DIMENSIONAL TRIAL ONLY. Copy from REV03; M8 pitch44, rows50, holes9, width66.85; no load calculation or manufacturing release. B tube tolerance +/-10 still requires slots or measurement.'
group = d.addObject('App::DocumentObjectGroup','KERN_Ubolts')
group.Label='КЕРН M8×36 • 6 скоб / 12 концов • укоротить на 8 мм'
def add(kind, name):
    o=d.addObject(kind,name);group.addObject(o);return o
def expr(o, prop, value):o.setExpression(prop,value)
def cyl(name, radius, height, x, y, z):
    o=add('Part::Cylinder',name)
    for prop,val in [('Radius',radius),('Height',height),('Placement.Base.x',x),
                     ('Placement.Base.y',y),('Placement.Base.z',z)]:expr(o,prop,str(val))
    return o
def cut(name, base, tool):
    o=add('Part::Cut',name);o.Base=base;o.Tool=tool;o.Refine=True
    return o
bolts=[];nuts=[];washers=[];tools=[]
for station in range(3):
    cx='%d*Params.tube_pitch'%station
    for sy in (-1,1):
        tag='%d_%s'%(station,'MinusY' if sy<0 else 'PlusY')
        cy='%d*Params.clamp_y_offset'%sy
        crown=add('Part::Torus','KERN_Crown_'+tag)
        crown.Radius1=22;crown.Radius2=4;crown.Angle1=-180;crown.Angle2=180;crown.Angle3=180
        crown.Placement.Rotation=App.Rotation(App.Vector(1,0,0),-90)
        expr(crown,'Placement.Base.x',cx);expr(crown,'Placement.Base.y',cy)
        legs=[]
        for sx in (-1,1):
            x=cx+'+%d*Params.clamp_pitch/2'%sx
            leg=cyl('KERN_Leg_'+tag+str(sx),4,
                    'Params.ubolt_original_height-26-Params.ubolt_trim',x,cy,0)
            legs.append(leg)
            washer=cyl('KERN_WasherBlank_'+tag+str(sx),8,1.6,x,cy,'Params.plate_top')
            bore=cyl('KERN_WasherBore_'+tag+str(sx),4.2,3.6,x,cy,'Params.plate_top-1')
            washers.append(cut('KERN_Washer_'+tag+str(sx),washer,bore));tools += [washer,bore]
            prism=add('Part::Prism','KERN_NutBlank_'+tag+str(sx));prism.Polygon=6
            prism.Circumradius=13/math.sqrt(3);prism.Height=6.5
            prism.Placement.Rotation=App.Rotation(App.Vector(0,0,1),math.degrees(math.atan2(sy*math.sin(math.radians(35)),sx*math.cos(math.radians(35)))))
            expr(prism,'Placement.Base.x',x);expr(prism,'Placement.Base.y',cy)
            expr(prism,'Placement.Base.z','Params.plate_top+1.6')
            bore=cyl('KERN_NutBore_'+tag+str(sx),4.3,8.5,x,cy,'Params.plate_top+0.6')
            nuts.append(cut('KERN_Nut_'+tag+str(sx),prism,bore));tools += [prism,bore]
        bolt=add('Part::MultiFuse','KERN_Ubolt_'+tag);bolt.Shapes=[crown]+legs;bolt.Refine=True
        bolt.Label='КЕРН M8×36 • высота после подрезки 60 мм';bolts.append(bolt);tools += [crown]+legs
d.recompute()
for o in tools:
    if o.ViewObject:o.ViewObject.Visibility=False
for o in bolts+nuts+washers:
    if o.ViewObject:
        o.ViewObject.Visibility=True
        o.ViewObject.ShapeColor=(.72,.73,.77) if o in bolts else ((.86,.22,.12) if o in nuts else (.95,.65,.18))
    assert o.Shape.isValid() and len(o.Shape.Solids)==1,o.Name
for o in (d.UpperA,d.UpperB):
    assert o.Shape.isValid() and len(o.Shape.Solids)==1,o.Name
fits=[]
rigid=[d.XTRMount_A,d.XTRMount_B,d.InstalledUpperA,d.InstalledUpperB,d.Tube0,d.Tube1,d.Tube2,d.RailMinus1,d.Rail1]
for hardware in bolts+nuts+washers:
    for other in rigid:
        if not hardware.Shape.BoundBox.intersect(other.Shape.BoundBox):continue
        vol=hardware.Shape.common(other.Shape).Volume
        if vol>1e-4:fits.append({'part':hardware.Name,'other':other.Name,'overlap_mm3':vol})
gaps=[{'nut':o.Name,'gap_to_XTR_A_mm':o.Shape.distToShape(d.XTRMount_A.Shape)[0]} for o in nuts if o.Name.startswith('KERN_Nut_0_')]
stock=[]
for o in bolts:
    shape=o.Shape.copy()
    # Additional8 mm stock at each stud end, before the proposed trimming.
    bb=shape.BoundBox
    for x in (bb.XMin+4,bb.XMax-4):
        extra=Part.makeCylinder(4,8,App.Vector(x,(bb.YMin+bb.YMax)/2,34))
        for body in (d.XTRMount_A,d.XTRMount_B):
            vol=extra.common(body.Shape).Volume
            if vol>1e-4:stock.append({'bolt':o.Name,'XTR':body.Name,'overlap_mm3':vol})
report={'status':'DIMENSIONAL TRIAL ONLY / no load calculation','product':'KERN RKU00080362010',
        'url':'https://www.vseinstrumenti.ru/product/homut-u-obraznyj-kern-komplekt-gost-24137-80-m8h36-2-gajki-2shajby-otsinkovannyj-10-komplektov-rku00080362010-21096272/',
        'drawing_url':'https://cdn.vseinstrumenti.ru/images/goods/krepezh/metizy/21096272/560x504/207052334.jpg',
        'drawing_dimensions_mm':{'inner_diameter':36,'overall_height':68,'thread_length':40,'thread_major_diameter':8,'derived_leg_centres':44,'derived_outer_width':52},
        'trial_dimensions_mm':{'plate_width':66.85,'previous_width_preserved':64,'side_gap_to_rails':1,'ubolt_rows':50,'holes':9,'trim_each_end':8,'nut_AF':13,'nut_height_assumed':6.5,'washer_OD_assumed':16,'washer_thickness_assumed':1.6,'washer_edge_margin':.425,'hole_edge_ligament':3.925},
        'hardware_to_rigid_intersections':fits,'nut_clearance_A':gaps,'untrimmed_stud_collisions':stock,
        'limitations':['XTR ribs updated to owner38-39/~34 spans; local profile and angles remain inferred.',
                       'Nut rotation optimized at35deg; actual tightened orientation and wrench envelope not established.',
                       'ID36 around OD35 leaves0.5 radial room; a full uncompressed1mm sleeve does not fit. No bottom flat liner used in this variant.',
                       'Widths64 and66.85 are separate designs. Existing released plates and DXFs unchanged.',
                       'B holes shown round for nominal290 tube spacing; +/-10 pipe pitch requires slots or actual measurement before cutting.',
                       'Stock washer/nut dimensions not specified by product drawing; conventional M8 dimensions assumed. No loads calculated.']}
(OUT/'fit_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
assert all(x['gap_to_XTR_A_mm']>0 for x in gaps),gaps
d.recompute();d.saveAs(str(OUT/'KERN_M8x36_nominal_interference.FCStd'))
# A second, explicitly conditional pose uses5 mm of the existing M10 slots.
# This changes mount centre spacing370->375, and must fit the actual canister.
set_param('bracket_offset_b',5);d.recompute()
shifted=[]
for hardware in bolts+nuts+washers:
    for other in rigid:
        if not hardware.Shape.BoundBox.intersect(other.Shape.BoundBox):continue
        vol=hardware.Shape.common(other.Shape).Volume
        if vol>1e-4:shifted.append({'part':hardware.Name,'other':other.Name,'overlap_mm3':vol})
report['shifted_B_trial']={'shift_B_mm':5,'mount_centre_spacing_mm':375,
                          'owner_estimated_spacing_mm':370,
                          'hardware_to_rigid_intersections':shifted,
                          'needs_actual_canister_fit':True}
report['baseline_sha256']=baseline_hash
report['limitations'].append('At370 mm mount separation two B nuts overlap the XTR rim. Conditional375 mm pose is not a verified fit of the canister recesses.')
(OUT/'fit_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
assert not shifted,shifted
d.Label='TLC70 • КЕРН M8×36 • B+5 мм / условная примерка'
d.recompute();d.saveAs(str(OUT/'KERN_M8x36_B_plus5_fit.FCStd'))
assert hashlib.sha256(baseline.read_bytes()).hexdigest()==baseline_hash
print(json.dumps(report,ensure_ascii=False))
