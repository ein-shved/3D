"""Run in FreeCAD GUI Python console or through FreeCAD MCP. No external modules.

Native spreadsheet, constrained sketches, Pads/Pockets and App::Links persist
without this script. Re-run to refresh drawings/exports after parameters.json edits.
Only this project's CanisterMount document is replaced (save edits first).
"""
import os, json, math
import FreeCAD as App
import FreeCADGui as Gui
import Part, Sketcher, Import

ROOT = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(ROOT, 'parameters.json'), encoding='utf-8'))
V = App.Vector
if 'CanisterMount' in App.listDocuments():
    App.closeDocument('CanisterMount')
d = App.newDocument('CanisterMount')
d.Label = 'TLC70 • крепления канистр • РЕВ.03'
S = d.addObject('Spreadsheet::Sheet', 'Params')
S.Label = 'Параметры — жёлтые значения требуют замера'
S.set('A1', 'ДЛЯ ИЗГОТОВЛЕНИЯ / РЕВ.03')
S.set('A2', 'Parameter'); S.set('B2', 'Value (mm unless stated)'); S.set('C2', 'Source / status')
measured = {'tube_diameter', 'rail_width', 'rail_gap','rail_height','canister_mount_outer_span','canister_mount_inner_span','mount_outer_span','bracket_diameter','mount_bolt_diameter','mount_bolt_projection'}
design = {'plate_thickness','plate_width','clamp_pitch','clamp_hole','edge_distance',
          'isolation_pad_width','isolation_pad_length','liner_thickness',
          'spacer_diameter','washer_thickness','nut_height','coating_per_face',
          'required_head_clearance','minimum_roof_clearance'}
row = 3
for key,val in P.items():
    if not isinstance(val, (int, float)): continue
    S.set('A'+str(row), key)
    S.set('B'+str(row), str(val)); S.setAlias('B'+str(row), key)
    source = 'PHOTO / OWNER INPUT' if key in measured else ('DESIGN PROPOSAL' if key in design else 'PROVISIONAL — measure / select')
    if key=='tube_pitch':source='OWNER: clear gap about 255 + tube OD35 = 290; allowed +/-10 mm'
    if key=='tube_pitch_tolerance':source='OWNER: +/-10 mm measurement allowance'
    if key=='tube_pitch_error':source='FIT SCENARIO within +/- tube_pitch_tolerance; cutting profiles stay fixed'
    if key=='roof_clearance_below_tube':source='OWNER ESTIMATE: about 100 mm below tube'
    S.set('C'+str(row), source)
    S.setBackground('B'+str(row), (0.85,0.95,1.0) if key in measured else (1.0,0.92,0.65))
    row += 1
derived = {
 'canister_mount_spacing': '=(canister_mount_outer_span + canister_mount_inner_span) / 2',
 'canister_recess_diameter': '=(canister_mount_outer_span - canister_mount_inner_span) / 2',
 'mount_nominal_offset_b': '=canister_mount_spacing - 1.5 * tube_pitch',
 'mount_pitch': '=mount_outer_span - mount_bolt_diameter',
 'short_length': '=mount_pitch + 2 * mount_edge_distance',
 'lower_length': '=clamp_pitch + 2 * edge_distance',
 'lower_slot_length': '=clamp_hole + 2 * lower_slot_allowance',
 'mount_slot_length': '=mount_hole + 2 * mount_slot_allowance',
 'long_length': '=tube_pitch + clamp_pitch + 2 * edge_distance',
 'rail_top': '=tube_diameter / 2 + rail_height',
 'plate_bottom': '=tube_diameter / 2 + liner_thickness',
 'plate_top': '=plate_bottom + plate_thickness',
 'spacer_height': '=rail_top - plate_top',
 'head_clearance': '=rail_top - plate_top - head_height',
 'tube_inner_radius': '=tube_diameter / 2 - tube_wall',
 'insulation_envelope_radius': '=tube_diameter / 2 + liner_thickness',
 'bracket_span': '=rail_gap + 2 * rail_width',
 'actual_tube_span': '=tube_pitch + tube_pitch_error',
 'B_centre': '=1.5 * tube_pitch + tube_pitch_error / 2',
 'B_mount_centre': '=B_centre + mount_nominal_offset_b + bracket_offset_b',
 'rack_length': '=2 * tube_pitch + 240',
 'rack_start': '=-120',
 'bolt_tip': '=plate_top - bolt_length',
 'roof_z': '=-tube_diameter / 2 - roof_clearance_below_tube'
}
for key,formula in derived.items():
    S.set('A'+str(row),key); S.set('B'+str(row),formula); S.setAlias('B'+str(row),key)
    S.set('C'+str(row),'DERIVED'); S.setBackground('B'+str(row),(0.85,1.0,0.85)); row+=1
S.setColumnWidth('A',220); S.setColumnWidth('B',190); S.setColumnWidth('C',280)
d.recompute()
def value(alias): return float(S.get(alias))
def expr(obj,prop,text): obj.setExpression(prop,text)
def meta(obj, text, material='Steel grade TBD'):
    obj.addProperty('App::PropertyString','DesignStatus','Documentation'); obj.DesignStatus=text
    obj.addProperty('App::PropertyString','MaterialNote','Documentation'); obj.MaterialNote=material
def group(name,label):
    g=d.addObject('App::DocumentObjectGroup',name);g.Label=label;return g
masters=group('ManufacturedParts','01 • Детали / исходные профили')
rack=group('Rack','02 • Багажник / измеренное и условное окружение')
assembly=group('Adapters','03 • Сборка адаптеров')
hardware=group('Hardware','04 • Крепёж / условно M6 и M10')
references=group('BracketReferences','05 • Кронштейны / только условные габариты')
drawings=group('Drawings','06 • Чертежи / РЕВ.03')

def rect_sketch(body,name,L,W):
    sk=body.newObject('Sketcher::SketchObject',name)
    l,w=value(L),value(W)
    pts=[(-l/2,-w/2),(l/2,-w/2),(l/2,w/2),(-l/2,w/2)]
    for i in range(4):
        a,b=pts[i],pts[(i+1)%4]
        sk.addGeometry(Part.LineSegment(V(*a,0),V(*b,0)),False)
    for i in range(4): sk.addConstraint(Sketcher.Constraint('Coincident',i,2,(i+1)%4,1))
    for i in (0,2): sk.addConstraint(Sketcher.Constraint('Horizontal',i))
    for i in (1,3): sk.addConstraint(Sketcher.Constraint('Vertical',i))
    for c,expression in [
        (Sketcher.Constraint('Distance',0,l),'Params.'+L),
        (Sketcher.Constraint('Distance',1,w),'Params.'+W),
        (Sketcher.Constraint('DistanceX',0,1,-l/2),'-Params.'+L+'/2'),
        (Sketcher.Constraint('DistanceY',0,1,-w/2),'-Params.'+W+'/2')]:
        idx=sk.addConstraint(c);expr(sk,'Constraints[%d]'%idx,expression)
    return sk

def rounded_rect_sketch(body,name,L,W):
    # Put R5 directly in the 2D cutting sketch. This avoids dress-up edge
    # references changing when hole positions or the plate length change.
    sk=body.newObject('Sketcher::SketchObject',name)
    l,w,r=value(L),value(W),value('plate_corner_radius')
    items=[
        Part.LineSegment(V(-l/2+r,-w/2,0),V(l/2-r,-w/2,0)),
        Part.ArcOfCircle(Part.Circle(V(l/2-r,-w/2+r,0),V(0,0,1),r),-math.pi/2,0),
        Part.LineSegment(V(l/2,-w/2+r,0),V(l/2,w/2-r,0)),
        Part.ArcOfCircle(Part.Circle(V(l/2-r,w/2-r,0),V(0,0,1),r),0,math.pi/2),
        Part.LineSegment(V(l/2-r,w/2,0),V(-l/2+r,w/2,0)),
        Part.ArcOfCircle(Part.Circle(V(-l/2+r,w/2-r,0),V(0,0,1),r),math.pi/2,math.pi),
        Part.LineSegment(V(-l/2,w/2-r,0),V(-l/2,-w/2+r,0)),
        Part.ArcOfCircle(Part.Circle(V(-l/2+r,-w/2+r,0),V(0,0,1),r),math.pi,3*math.pi/2)]
    for item in items:sk.addGeometry(item,False)
    for i in range(8):sk.addConstraint(Sketcher.Constraint('Tangent',i,2,(i+1)%8,1))
    for i in (0,4):sk.addConstraint(Sketcher.Constraint('Horizontal',i))
    for i in (2,6):sk.addConstraint(Sketcher.Constraint('Vertical',i))
    for i in (3,5,7):sk.addConstraint(Sketcher.Constraint('Equal',1,i))
    for constraint,formula in [
        (Sketcher.Constraint('Radius',1,r),'Params.plate_corner_radius'),
        (Sketcher.Constraint('Distance',0,l-2*r),'Params.'+L+'-2*Params.plate_corner_radius'),
        (Sketcher.Constraint('Distance',2,w-2*r),'Params.'+W+'-2*Params.plate_corner_radius'),
        (Sketcher.Constraint('DistanceX',0,1,-l/2+r),'-Params.'+L+'/2+Params.plate_corner_radius'),
        (Sketcher.Constraint('DistanceY',0,1,-w/2),'-Params.'+W+'/2')]:
        n=sk.addConstraint(constraint);expr(sk,'Constraints[%d]'%n,formula)
    return sk

def hole_sketch(body,name,holes,z):
    sk=body.newObject('Sketcher::SketchObject',name)
    expr(sk,'Placement.Base.z',z)
    for i,hole in enumerate(holes):
        x,diam=hole[:2];y=hole[2] if len(hole)>2 else '0'
        # Expressions evaluated by FreeCAD; initial approximate position is irrelevant.
        sk.addGeometry(Part.Circle(V(i*10+1,0,0),V(0,0,1),3),False)
        n=sk.addConstraint(Sketcher.Constraint('DistanceX',i,3,float(i*10+1)))
        expr(sk,'Constraints[%d]'%n,x)
        n=sk.addConstraint(Sketcher.Constraint('DistanceY',i,3,0.0 if y=='0' else 1.0))
        if y!='0':expr(sk,'Constraints[%d]'%n,y)
        n=sk.addConstraint(Sketcher.Constraint('Diameter',i,6.0));expr(sk,'Constraints[%d]'%n,diam)
    return sk

def add_slots(sk,pitch='clamp_pitch',width='clamp_hole',allowance='lower_slot_allowance',yoffset='clamp_y_offset',xoffset=None):
    r=value(width)/2;t=value(allowance)
    signs=[(sx,sy) for sx in (-1,1) for sy in (-1,1)] if yoffset else [(sx,0) for sx in (-1,1)]
    for sign,ysign in signs:
        c=sign*value(pitch)/2+(value(xoffset) if xoffset else 0);cy=ysign*value(yoffset) if yoffset else 0;k=sk.GeometryCount
        sk.addGeometry(Part.LineSegment(V(c-t,cy-r,0),V(c+t,cy-r,0)),False)
        sk.addGeometry(Part.ArcOfCircle(Part.Circle(V(c+t,cy,0),V(0,0,1),r),-math.pi/2,math.pi/2),False)
        sk.addGeometry(Part.LineSegment(V(c+t,cy+r,0),V(c-t,cy+r,0)),False)
        sk.addGeometry(Part.ArcOfCircle(Part.Circle(V(c-t,cy,0),V(0,0,1),r),math.pi/2,3*math.pi/2),False)
        for i in range(4):sk.addConstraint(Sketcher.Constraint('Tangent',k+i,2,k+(i+1)%4,1))
        sk.addConstraint(Sketcher.Constraint('Horizontal',k))
        sk.addConstraint(Sketcher.Constraint('Equal',k+1,k+3))
        for constraint,formula in [
            (Sketcher.Constraint('Distance',k,2*t),'2*Params.'+allowance),
            (Sketcher.Constraint('Diameter',k+1,2*r),'Params.'+width),
            (Sketcher.Constraint('DistanceX',k+1,3,c+t),'%d*Params.%s/2+Params.%s'%(sign,pitch,allowance)+('+Params.'+xoffset if xoffset else ''))]:
            n=sk.addConstraint(constraint);expr(sk,'Constraints[%d]'%n,formula)
        n=sk.addConstraint(Sketcher.Constraint('DistanceY',k+1,3,cy))
        if yoffset:expr(sk,'Constraints[%d]'%n,'%d*Params.%s'%(ysign,yoffset))
    return sk

def lower_slot_sketch(body,name,z):
    sk=body.newObject('Sketcher::SketchObject',name);expr(sk,'Placement.Base.z',z)
    return add_slots(sk)

def plate(name,label,L,holes):
    b=d.addObject('PartDesign::Body',name);b.Label=label;masters.addObject(b)
    sk=rounded_rect_sketch(b,name+'Outline',L,'plate_width')
    pad=b.newObject('PartDesign::Pad',name+'Pad');pad.Profile=sk;expr(pad,'Length','Params.plate_thickness');d.recompute()
    hs=lower_slot_sketch(b,name+'HolePositions','Params.plate_thickness') if name=='Lower' else hole_sketch(b,name+'HolePositions',holes[:-2] if name=='UpperB' else holes,'Params.plate_thickness')
    if name=='UpperB':add_slots(hs,'mount_pitch','mount_hole','mount_slot_allowance',None,'mount_nominal_offset_b')
    pocket=b.newObject('PartDesign::Pocket',name+'ThroughHoles');pocket.Profile=hs
    expr(pocket,'Length','Params.plate_thickness');d.recompute()
    sk.Visibility=False;pad.Visibility=False;hs.Visibility=False;b.Visibility=False
    pocket.ViewObject.ShapeColor=(0.30,0.47,0.65)
    meta(b,'FOR MANUFACTURE REV03: width 64 mm, 1 mm additional clearance each side; 4 M6 per tube, symmetric 56x40 rectangle; 4 mm; R5 outline, no face chamfer; lower slots +/-2 X; Upper B XTR slots +/-10 X; NO COUNTERSINK. Axial M6 screen conditional; analytical limitations retained; no certified load rating.',P['plate_material'])
    return b,sk,hs

assert P['clamp_bolts_per_tube']==4
clamps=[('%d*Params.clamp_pitch/2'%sx,'Params.clamp_hole','%d*Params.clamp_y_offset'%sy) for sx in (-1,1) for sy in (-1,1)]
mounts=[('-Params.mount_pitch/2','Params.mount_hole'),('Params.mount_pitch/2','Params.mount_hole')]
short,shortsk,shorths=plate('UpperA','A • Верхняя короткая • 1 шт.','short_length',clamps+mounts)
longholes=[]
for station in (-1,1):
    for side in (-1,1):
        for yside in (-1,1):
            longholes.append(('%d*Params.tube_pitch/2 + %d*Params.clamp_pitch/2'%(station,side),'Params.clamp_hole','%d*Params.clamp_y_offset'%yside))
long,longsk,longhs=plate('UpperB','B • Верхняя длинная • 1 шт.','long_length',longholes+mounts)
lower,lowersk,lowerhs=plate('Lower','C • Нижняя прижимная • 3 шт.','lower_length',clamps)

def link(obj,name,g,xyz=('0','0','0'),rotation=None):
    a=d.addObject('App::Link',name);a.setLink(obj);g.addObject(a)
    if rotation:a.Placement.Rotation=rotation
    for axis,formula in zip('xyz',xyz): expr(a,'Placement.Base.'+axis,formula)
    a.Visibility=True
    return a
A=link(short,'InstalledUpperA',assembly,('0','0','Params.plate_bottom'))
B=link(long,'InstalledUpperB',assembly,('Params.B_centre','0','Params.plate_bottom'))
def clamp_station_x(i):
    return '%d*Params.tube_pitch'%i+(' + Params.tube_pitch_error/2' if i else '')
def tube_station_x(i):
    return '%d*Params.tube_pitch'%i+(' + Params.tube_pitch_error' if i==2 else '')
bottoms=[]
for i in range(3):
    bottoms.append(link(lower,'InstalledLower%d'%i,assembly,(clamp_station_x(i),'0','-Params.plate_bottom-Params.plate_thickness')))

def box(name,g,l,w,h,x,y,z,color=(0.7,0.72,0.74)):
    ob=d.addObject('Part::Box',name);g.addObject(ob)
    for prop,f in [('Length',l),('Width',w),('Height',h),('Placement.Base.x',x),('Placement.Base.y',y),('Placement.Base.z',z)]:expr(ob,prop,f)
    ob.ViewObject.ShapeColor=color;return ob
def cylinder(name,g,r,h,x,y,z,color=(0.7,0.72,0.74),axis=None):
    ob=d.addObject('Part::Cylinder',name);g.addObject(ob)
    if axis:ob.Placement.Rotation=App.Rotation(V(0,0,1),V(*axis))
    for prop,f in [('Radius',r),('Height',h),('Placement.Base.x',x),('Placement.Base.y',y),('Placement.Base.z',z)]:expr(ob,prop,f)
    ob.ViewObject.ShapeColor=color;return ob
def cut(name,g,base,tool,color):
    ob=d.addObject('Part::Cut',name);g.addObject(ob);ob.Base=base;ob.Tool=tool
    base.Visibility=False;tool.Visibility=False;ob.ViewObject.ShapeColor=color;return ob

def ring(name,g,ro,ri,h,x,y,z,color=(0.6,0.6,0.65)):
    out=cylinder(name+'Blank',g,ro,h,x,y,z,color)
    bore=cylinder(name+'Bore',g,ri,'('+h+')+2',x,y,'('+z+')-1',color)
    return cut(name,g,out,bore,color)

def hexnut(name,g,across_flats,ri,h,x,z):
    blank=d.addObject('Part::Prism',name+'Blank');g.addObject(blank);blank.Polygon=6
    blank.Circumradius=across_flats/math.sqrt(3);expr(blank,'Height',h)
    expr(blank,'Placement.Base.x',x);expr(blank,'Placement.Base.z',z)
    bore=cylinder(name+'Bore',g,ri,'('+h+')+2',x,'0','('+z+')-1')
    return cut(name,g,blank,bore,(0.5,0.51,0.55))

for j in (-1,1):
    y='Params.rail_gap/2' if j==1 else '-Params.rail_gap/2-Params.rail_width'
    ob=box('Rail'+str(j).replace('-','Minus'),rack,'Params.rack_length','Params.rail_width','Params.rail_height','Params.rack_start',y,'Params.tube_diameter/2')
    ob.Label='Рейка: 46.45 × 9 мм';meta(ob,'Width photo 46.45; thickness 9 confirmed by owner. Underside placed directly on tube crown; weld shape schematic.','Aluminium, grade TBD')
tubes=[]
for i in range(3):
    x=tube_station_x(i)
    outer=cylinder('TubeOuter%d'%i,rack,'Params.tube_diameter/2','Params.bracket_span+100',x,'-Params.bracket_span/2-50','0',axis=(0,1,0))
    inner=cylinder('TubeBore%d'%i,rack,'Params.tube_inner_radius','Params.bracket_span+102',x,'-Params.bracket_span/2-51','0',axis=(0,1,0))
    ob=cut('Tube%d'%i,rack,outer,inner,(0.68,0.70,0.73));tubes.append(ob)
    ob.Label='Труба Ø35; стенка УСЛОВНО 2 мм';meta(ob,'OD photo 35; pitch 290+/-10 accepted; wall 2 mm PLACEHOLDER','Aluminium, grade TBD')
    for j in (-1,1):
        ry='Params.rail_gap/2' if j==1 else '-Params.rail_gap/2-Params.rail_width'
        for side in (-1,1):
            seam=box('WeldEnvelope%d_%s_%s'%(i,j,side),rack,'4','Params.rail_width','4',x+'+%d*8-2'%side,ry,'Params.tube_diameter/2-2',(0.55,0.57,0.59))
            seam.Label='Сварной шов / условная зона';meta(seam,'Symbolic weld envelope only; measure actual intrusion before fitting adapters','Existing aluminium weld')

# Basic owner-selected variant: flat plates and cut sheet isolation only.
# No custom machined saddles. Liner shown uncompressed; tangential contact
# with the tube is not a contact-pressure / tube-ovalization solution.
liner=d.addObject('PartDesign::Body','Liner');masters.addObject(liner)
linprofile=rect_sketch(liner,'LinerOutline','isolation_pad_width','isolation_pad_length')
linpad=liner.newObject('PartDesign::Pad','LinerPad');linpad.Profile=linprofile;expr(linpad,'Length','Params.liner_thickness');d.recompute()
linprofile.Visibility=False;linpad.ViewObject.ShapeColor=(0.22,0.35,0.24)
liner.Label='D • Листовой силикон %g×%g×%g • 6 шт.'%(value('isolation_pad_width'),value('isolation_pad_length'),value('liner_thickness'))
meta(liner,'Flat cut solid silicone sheet 1 mm; URT 21023 reference, -60 C minimum per supplier. No adhesive required. Compressed thickness per actual sheet.','Solid silicone rubber 1 mm, approximately 60 Shore A preferred; NOT foam, not thermal paste pads')
for i in range(3):
    for side in (1,-1):
        rot=App.Rotation(V(1,0,0),180) if side==-1 else None
        for master,prefix in [(liner,'Liner')]:
            link(master,prefix+'At%d_%s'%(i,'Top' if side==1 else 'Bottom'),assembly,(tube_station_x(i),'0','%d*Params.tube_diameter/2'%side),rot)
liner.Visibility=False

spacer_washers=[ring('SpacerWasher%d'%i,masters,'Params.spacer_diameter/2','Params.mount_hole/2','2','0','0',str(2*i)) for i in range(2)]
spacer=d.addObject('Part::Compound','Spacer');masters.addObject(spacer);spacer.Links=spacer_washers
for ob in spacer_washers:ob.Visibility=False
spacer.Label='F • 2 шайбы M10 DIN125 по 2 мм • 4 стопки'
meta(spacer,'Purchased M10 flat washers, OD20, bore11 per selected card, 2 mm thick; 2 per M10, 8 total. Actual finished gap must match 4 mm stack; do not pull bracket down or lift it off rails.','Stainless steel A2, DIN125 washers')

brblank=cylinder('BracketBlank',masters,'Params.bracket_diameter/2','Params.bracket_thickness','0','0','0',(0.13,0.14,0.16))
brholes=[]
for j in (-1,1):
    brholes.append(cylinder('BracketHole'+str(j).replace('-','Minus'),masters,'Params.mount_hole/2','Params.bracket_thickness+2','%d*Params.mount_pitch/2'%j,'0','-1'))
brtool=d.addObject('Part::MultiFuse','BracketHoleTools');masters.addObject(brtool);brtool.Shapes=brholes
bracket=cut('BracketReference',masters,brblank,brtool,(0.12,0.13,0.15))
for ob in brholes:ob.Visibility=False
meta(bracket,'Reference envelope only: photo overall diameter 115.94; M10 confirmed; bolt outside span 66.71 => pitch 56.71 using nominal 10 mm diameter. Support pads coplanar with rim: owner confirmed. Thickness 5 and recesses NOT measured.','Purchased XTR-MOUNT — outer scale updated from owner photo, detail simplified')
for n,centre in [('A','0'),('B','Params.B_mount_centre')]:
    br=link(bracket,'XTRMount_'+n,references,(centre,'0','Params.rail_top'));br.Label='XTR-MOUNT '+n+' • УСЛОВНЫЙ ГАБАРИТ'
    stem=cylinder('Spindle_'+n,references,'10','65',centre,'0','Params.rail_top+Params.bracket_thickness',(0.1,0.1,0.12))
    meta(stem,'Visual marker ONLY; spindle / extension geometry and height unknown','Purchased assembly')
    for j in (-1,1):
        x='('+centre+')+%d*Params.mount_pitch/2'%j
        link(spacer,'Spacer_'+n+str(j).replace('-','Minus'),assembly,(x,'0','Params.plate_top'))
        sh=cylinder('MountBolt_'+n+str(j).replace('-','Minus'),hardware,'Params.mount_bolt_diameter/2','Params.bracket_thickness+Params.mount_bolt_projection',x,'0','Params.rail_top-Params.mount_bolt_projection',(0.6,0.6,0.64))
        head=cylinder('MountHead_'+n+str(j).replace('-','Minus'),hardware,'8','6',x,'0','Params.rail_top+Params.bracket_thickness',(0.6,0.6,0.64))
        meta(head,'M10 envelope ONLY — original XTR interface must be measured and retained')
        ring('MountWasher_'+n+str(j).replace('-','Minus'),hardware,'Params.mount_washer_diameter/2','5.25','Params.mount_washer_thickness',x,'0','Params.plate_bottom-Params.mount_washer_thickness')
        hexnut('MountNut_'+n+str(j).replace('-','Minus'),hardware,17,'5','8',x,'Params.plate_bottom-Params.mount_washer_thickness-8')
spacer.Visibility=False;bracket.Visibility=False

# Button heads are conservative cylindrical envelopes, hex socket shown; no threads.
for i in range(3):
    for j,ysign in [(sx,sy) for sx in (-1,1) for sy in (-1,1)]:
        tag='%d_%s_%s'%(i,'L' if j==-1 else 'R','MinusY' if ysign==-1 else 'PlusY');x=clamp_station_x(i)+' + %d*Params.clamp_pitch/2'%j;y='%d*Params.clamp_y_offset'%ysign
        sh=cylinder('ClampShank_'+tag,hardware,'Params.clamp_diameter/2','Params.bolt_length',x,y,'Params.bolt_tip',(0.66,0.67,0.71))
        hd=cylinder('ButtonHead_'+tag,hardware,'Params.head_diameter/2','Params.head_height',x,y,'Params.plate_top',(0.7,0.71,0.75))
        # Hex socket is only a visual cut in the head envelope, not a strength model.
        hexobj=d.addObject('Part::Prism','Socket_'+tag);hardware.addObject(hexobj);hexobj.Polygon=6;hexobj.Circumradius=4/math.sqrt(3);hexobj.Height=2.2
        expr(hexobj,'Placement.Base.x',x);expr(hexobj,'Placement.Base.y',y);expr(hexobj,'Placement.Base.z','Params.plate_top+Params.head_height-2')
        head=cut('ClampHead_'+tag,hardware,hd,hexobj,(0.7,0.71,0.75));meta(head,'M6 ISO 7380-1 provisional; head envelope Ø10.5 x 3.3. No countersink. Tighten before bracket installation.')
        washer=ring('ClampWasher_'+tag,hardware,'Params.clamp_washer_diameter/2','Params.clamp_washer_bore/2','Params.washer_thickness',x,y,'-Params.plate_bottom-Params.plate_thickness-Params.washer_thickness')
        nut=hexnut('ClampNut_'+tag,hardware,10,'3','Params.nut_height',x,'-Params.plate_bottom-Params.plate_thickness-Params.washer_thickness-Params.nut_height')
        expr(nut.Base,'Placement.Base.y',y);expr(nut.Tool,'Placement.Base.y',y)
        meta(nut,'M6 locking nut envelope; nut locking method / grade / torque / engagement TBD')

roof=box('RoofKeepout',rack,'Params.rack_length','Params.bracket_span+120','2','Params.rack_start','-Params.bracket_span/2-60','Params.roof_z-2',(0.65,0.25,0.24))
roof.Label='Крыша / около 100 мм ниже трубы';roof.ViewObject.Transparency=80
meta(roof,'Owner estimate: about 100 mm from tube bottom to roof; roof curvature is schematic.','Vehicle roof keepout')
# Dashed outline in drawing will mark unused central position; no fictitious canister geometry.
d.recompute()
for ob in [short,long,lower,liner,spacer,bracket]:ob.Visibility=False
capture_path=os.path.join(ROOT,'capture_views.py')
exec(compile(open(capture_path,encoding='utf-8').read(),capture_path,'exec'),{'__file__':capture_path,'__name__':'__main__'})
os.makedirs(os.path.join(ROOT,'exports'),exist_ok=True)
Import.export([A,B]+bottoms+[ob for ob in assembly.Group if ob.Name.startswith(('SaddleAt','LinerAt','Spacer_'))]+tubes+[ob for ob in rack.Group if ob.Name.startswith('Rail')],os.path.join(ROOT,'exports','CanisterMount.step'))
d.recompute();d.saveAs(os.path.join(ROOT,'CanisterMount.FCStd'))
print('Created',len(d.Objects),'native objects; file:',d.FileName)
print('Head clearance raw =',value('head_clearance'),'mm; required >=',P['required_head_clearance'])
