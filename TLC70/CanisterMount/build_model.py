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
d.Label = 'TLC70 • крепления канистр • ЭСКИЗ'
S = d.addObject('Spreadsheet::Sheet', 'Params')
S.Label = 'Параметры — жёлтые значения требуют замера'
S.set('A1', 'DRAFT / НЕ ДЛЯ ИЗГОТОВЛЕНИЯ')
S.set('A2', 'Parameter'); S.set('B2', 'Value (mm unless stated)'); S.set('C2', 'Source / status')
measured = {'tube_diameter', 'rail_width', 'rail_gap'}
design = {'plate_thickness','plate_width','clamp_pitch','clamp_hole','edge_distance',
          'saddle_half_width','saddle_length','saddle_plane','liner_thickness',
          'spacer_diameter','washer_thickness','nut_height','coating_per_face',
          'required_head_clearance','minimum_roof_clearance'}
row = 3
for key,val in P.items():
    if not isinstance(val, (int, float)): continue
    S.set('A'+str(row), key)
    S.set('B'+str(row), str(val)); S.setAlias('B'+str(row), key)
    source = 'PHOTO — verify on rack' if key in measured else ('DESIGN PROPOSAL' if key in design else 'PROVISIONAL — measure / select')
    S.set('C'+str(row), source)
    S.setBackground('B'+str(row), (0.85,0.95,1.0) if key in measured else (1.0,0.92,0.65))
    row += 1
derived = {
 'short_length': '=mount_pitch + 2 * edge_distance',
 'lower_length': '=clamp_pitch + 2 * edge_distance',
 'long_length': '=tube_pitch + clamp_pitch + 2 * edge_distance',
 'rail_top': '=tube_diameter / 2 + rail_height',
 'plate_top': '=saddle_plane + plate_thickness',
 'spacer_height': '=rail_top - plate_top',
 'head_clearance': '=rail_top - plate_top - head_height',
 'tube_inner_radius': '=tube_diameter / 2 - tube_wall',
 'saddle_radius': '=tube_diameter / 2 + liner_thickness',
 'bracket_span': '=rail_gap + 2 * rail_width',
 'B_centre': '=1.5 * tube_pitch',
 'rack_length': '=2 * tube_pitch + 240',
 'rack_start': '=-120',
 'bolt_tip': '=plate_top - bolt_length'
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
drawings=group('Drawings','06 • Чертежи / DRAFT')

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

def hole_sketch(body,name,holes,z):
    sk=body.newObject('Sketcher::SketchObject',name)
    expr(sk,'Placement.Base.z',z)
    for i,(x,diam) in enumerate(holes):
        # Expressions evaluated by FreeCAD; initial approximate position is irrelevant.
        sk.addGeometry(Part.Circle(V(i*10+1,0,0),V(0,0,1),3),False)
        n=sk.addConstraint(Sketcher.Constraint('DistanceX',i,3,float(i*10+1)))
        expr(sk,'Constraints[%d]'%n,x)
        sk.addConstraint(Sketcher.Constraint('DistanceY',i,3,0.0))
        n=sk.addConstraint(Sketcher.Constraint('Diameter',i,6.0));expr(sk,'Constraints[%d]'%n,diam)
    return sk

def plate(name,label,L,holes):
    b=d.addObject('PartDesign::Body',name);b.Label=label;masters.addObject(b)
    sk=rect_sketch(b,name+'Outline',L,'plate_width')
    pad=b.newObject('PartDesign::Pad',name+'Pad');pad.Profile=sk;expr(pad,'Length','Params.plate_thickness');d.recompute()
    hs=hole_sketch(b,name+'HolePositions',holes,'Params.plate_thickness')
    pocket=b.newObject('PartDesign::Pocket',name+'ThroughHoles');pocket.Profile=hs
    expr(pocket,'Length','Params.plate_thickness');d.recompute()
    sk.Visibility=False;pad.Visibility=False;hs.Visibility=False;b.Visibility=False
    pocket.ViewObject.ShapeColor=(0.30,0.47,0.65)
    meta(b,'DRAFT: 4 mm; plain through holes; NO COUNTERSINK. Grade / strength / hardware TBD.')
    return b,sk,hs

clamps=[('-Params.clamp_pitch/2','Params.clamp_hole'),('Params.clamp_pitch/2','Params.clamp_hole')]
mounts=[('-Params.mount_pitch/2','Params.mount_hole'),('Params.mount_pitch/2','Params.mount_hole')]
short,shortsk,shorths=plate('UpperA','A • Верхняя короткая • 1 шт.','short_length',clamps+mounts)
longholes=[]
for station in (-1,1):
    for side in (-1,1):
        longholes.append(('%d*Params.tube_pitch/2 + %d*Params.clamp_pitch/2'%(station,side),'Params.clamp_hole'))
long,longsk,longhs=plate('UpperB','B • Верхняя длинная • 1 шт.','long_length',longholes+mounts)
lower,lowersk,lowerhs=plate('Lower','C • Нижняя прижимная • 3 шт.','lower_length',clamps)

def link(obj,name,g,xyz=('0','0','0'),rotation=None):
    a=d.addObject('App::Link',name);a.setLink(obj);g.addObject(a)
    if rotation:a.Placement.Rotation=rotation
    for axis,formula in zip('xyz',xyz): expr(a,'Placement.Base.'+axis,formula)
    a.Visibility=True
    return a
A=link(short,'InstalledUpperA',assembly,('0','0','Params.saddle_plane'))
B=link(long,'InstalledUpperB',assembly,('Params.B_centre','0','Params.saddle_plane'))
bottoms=[]
for i in range(3):
    bottoms.append(link(lower,'InstalledLower%d'%i,assembly,('%d*Params.tube_pitch'%i,'0','-Params.saddle_plane-Params.plate_thickness')))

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
    ob.Label='Рейка: 46.45; высота УСЛОВНО 12 мм';meta(ob,'Reference only; rail section / underside / welds NOT measured','Aluminium, grade TBD')
tubes=[]
for i in range(3):
    x='%d*Params.tube_pitch'%i
    outer=cylinder('TubeOuter%d'%i,rack,'Params.tube_diameter/2','Params.bracket_span+100',x,'-Params.bracket_span/2-50','0',axis=(0,1,0))
    inner=cylinder('TubeBore%d'%i,rack,'Params.tube_inner_radius','Params.bracket_span+102',x,'-Params.bracket_span/2-51','0',axis=(0,1,0))
    ob=cut('Tube%d'%i,rack,outer,inner,(0.68,0.70,0.73));tubes.append(ob)
    ob.Label='Труба Ø35; стенка УСЛОВНО 2 мм';meta(ob,'OD photo 35; pitch ~280; wall 2 mm PLACEHOLDER','Aluminium, grade TBD')
    for j in (-1,1):
        ry='Params.rail_gap/2' if j==1 else '-Params.rail_gap/2-Params.rail_width'
        for side in (-1,1):
            seam=box('WeldEnvelope%d_%s_%s'%(i,j,side),rack,'4','Params.rail_width','4',x+'+%d*8-2'%side,ry,'Params.tube_diameter/2-2',(0.55,0.57,0.59))
            seam.Label='Сварной шов / условная зона';meta(seam,'Symbolic weld envelope only; measure actual intrusion before fitting adapters','Existing aluminium weld')

# Native boolean saddle / rigid isolation shell master, both editable.
blank=box('SaddleBlank',masters,'2*Params.saddle_half_width','Params.saddle_length','Params.saddle_plane','-Params.saddle_half_width','-Params.saddle_length/2','0')
bore=cylinder('SaddleBore',masters,'Params.saddle_radius','Params.saddle_length+2','0','-Params.saddle_length/2-1','0',axis=(0,1,0))
saddle=cut('Saddle',masters,blank,bore,(0.38,0.43,0.50));saddle.Label='D • Седло R18.5 / 60 • 6 шт.'
meta(saddle,'DRAFT machined load-spreading saddle; not a flat 4 mm plate. Radius / strength / preload TBD.')
linblank=box('LinerBlank',masters,'2*Params.saddle_half_width','Params.saddle_length','Params.saddle_plane','-Params.saddle_half_width','-Params.saddle_length/2','0')
linouter=cylinder('LinerOuter',masters,'Params.saddle_radius','Params.saddle_length','0','-Params.saddle_length/2','0',axis=(0,1,0))
common=d.addObject('Part::Common','LinerEnvelope');masters.addObject(common);common.Base=linblank;common.Tool=linouter
linbore=cylinder('LinerBore',masters,'Params.tube_diameter/2','Params.saddle_length+2','0','-Params.saddle_length/2-1','0',axis=(0,1,0))
liner=cut('Liner',masters,common,linbore,(0.22,0.35,0.24));liner.Label='E • Изолирующее седло 1 мм • 6 шт.'
linblank.Visibility=False;linouter.Visibility=False
meta(liner,'DRAFT rigid insulating liner e.g. machined G10; creep / crushing / wet durability not verified','Rigid nonconductive material TBD; no soft rubber in preload path')
for i in range(3):
    for side in (1,-1):
        rot=App.Rotation(V(1,0,0),180) if side==-1 else None
        for master,prefix in [(saddle,'Saddle'),(liner,'Liner')]:
            link(master,prefix+'At%d_%s'%(i,'Top' if side==1 else 'Bottom'),assembly,('%d*Params.tube_pitch'%i,'0','0'),rot)
saddle.Visibility=False;liner.Visibility=False

spouter=cylinder('SpacerOuter',masters,'Params.spacer_diameter/2','Params.spacer_height','0','0','0')
spbore=cylinder('SpacerBore',masters,'Params.mount_hole/2','Params.spacer_height+2','0','0','-1')
spacer=cut('Spacer',masters,spouter,spbore,(0.55,0.47,0.28));spacer.Label='F • Жёсткая проставка • 4 шт.'
meta(spacer,'Height measured individually AFTER coatings; provisional 3.5 mm. Never pull bracket down to plate.')

brblank=box('BracketBlank',masters,'Params.bracket_length','Params.bracket_span','Params.bracket_thickness','-Params.bracket_length/2','-Params.bracket_span/2','0',(0.13,0.14,0.16))
brholes=[]
for j in (-1,1):
    brholes.append(cylinder('BracketHole'+str(j).replace('-','Minus'),masters,'Params.mount_hole/2','Params.bracket_thickness+2','%d*Params.mount_pitch/2'%j,'0','-1'))
brtool=d.addObject('Part::MultiFuse','BracketHoleTools');masters.addObject(brtool);brtool.Shapes=brholes
bracket=cut('BracketReference',masters,brblank,brtool,(0.12,0.13,0.15))
for ob in brholes:ob.Visibility=False
meta(bracket,'NOT a copy of XTR-MOUNT. Footprint, hole diameter / pitch and recesses are placeholders. Do not fabricate.','Purchased XTR-MOUNT — geometry awaits measurement')
for n,centre in [('A','0'),('B','Params.B_centre')]:
    br=link(bracket,'XTRMount_'+n,references,(centre,'0','Params.rail_top'));br.Label='XTR-MOUNT '+n+' • УСЛОВНЫЙ ГАБАРИТ'
    stem=cylinder('Spindle_'+n,references,'10','65',centre,'0','Params.rail_top+Params.bracket_thickness',(0.1,0.1,0.12))
    meta(stem,'Visual marker ONLY; spindle / extension geometry and height unknown','Purchased assembly')
    for j in (-1,1):
        x='('+centre+')+%d*Params.mount_pitch/2'%j
        link(spacer,'Spacer_'+n+str(j).replace('-','Minus'),assembly,(x,'0','Params.plate_top'))
        sh=cylinder('MountBolt_'+n+str(j).replace('-','Minus'),hardware,'5','30',x,'0','Params.rail_top+Params.bracket_thickness-30',(0.6,0.6,0.64))
        head=cylinder('MountHead_'+n+str(j).replace('-','Minus'),hardware,'8','6',x,'0','Params.rail_top+Params.bracket_thickness',(0.6,0.6,0.64))
        meta(head,'M10 envelope ONLY — original XTR interface must be measured and retained')
        ring('MountWasher_'+n+str(j).replace('-','Minus'),hardware,'10','5.25','Params.washer_thickness',x,'0','Params.saddle_plane-Params.washer_thickness')
        hexnut('MountNut_'+n+str(j).replace('-','Minus'),hardware,17,'5','8',x,'Params.saddle_plane-Params.washer_thickness-8')
spacer.Visibility=False;bracket.Visibility=False

# Button heads are conservative cylindrical envelopes, hex socket shown; no threads.
for i in range(3):
    for j in (-1,1):
        tag='%d_%s'%(i,'L' if j==-1 else 'R');x='%d*Params.tube_pitch + %d*Params.clamp_pitch/2'%(i,j)
        sh=cylinder('ClampShank_'+tag,hardware,'Params.clamp_diameter/2','Params.bolt_length',x,'0','Params.bolt_tip',(0.66,0.67,0.71))
        hd=cylinder('ButtonHead_'+tag,hardware,'Params.head_diameter/2','Params.head_height',x,'0','Params.plate_top',(0.7,0.71,0.75))
        # Hex socket is only a visual cut in the head envelope, not a strength model.
        hexobj=d.addObject('Part::Prism','Socket_'+tag);hardware.addObject(hexobj);hexobj.Polygon=6;hexobj.Circumradius=4/math.sqrt(3);hexobj.Height=2.2
        expr(hexobj,'Placement.Base.x',x);expr(hexobj,'Placement.Base.z','Params.plate_top+Params.head_height-2')
        head=cut('ClampHead_'+tag,hardware,hd,hexobj,(0.7,0.71,0.75));meta(head,'M6 ISO 7380-1 provisional; head envelope Ø10.5 x 3.3. No countersink. Tighten before bracket installation.')
        washer=ring('ClampWasher_'+tag,hardware,'6','3.3','Params.washer_thickness',x,'0','-Params.saddle_plane-Params.plate_thickness-Params.washer_thickness')
        nut=hexnut('ClampNut_'+tag,hardware,10,'3','Params.nut_height',x,'-Params.saddle_plane-Params.plate_thickness-Params.washer_thickness-Params.nut_height')
        meta(nut,'M6 locking nut envelope; nut locking method / grade / torque / engagement TBD')

roof=box('RoofKeepout',rack,'Params.rack_length','Params.bracket_span+120','2','Params.rack_start','-Params.bracket_span/2-60','Params.roof_z-2',(0.65,0.25,0.24))
roof.Label='Крыша / УСЛОВНАЯ плоскость, НЕ замер';roof.ViewObject.Transparency=80
meta(roof,'Reference plane ONLY, roof contour and clearance unknown','Vehicle roof keepout')
# Dashed outline in drawing will mark unused central position; no fictitious canister geometry.
d.recompute()
for ob in [short,long,lower,saddle,liner,spacer,bracket]:ob.Visibility=False
Gui.activeDocument().activeView().viewAxonometric();Gui.activeDocument().activeView().fitAll()
Gui.activeDocument().activeView().setAnimationEnabled(False) if hasattr(Gui.activeDocument().activeView(),'setAnimationEnabled') else None
Gui.activeDocument().activeView().saveImage(os.path.join(ROOT,'assembly.png'),1800,1000,'White')
os.makedirs(os.path.join(ROOT,'exports'),exist_ok=True)
Import.export([A,B]+bottoms+[ob for ob in assembly.Group if ob.Name.startswith(('SaddleAt','LinerAt','Spacer_'))]+tubes+[ob for ob in rack.Group if ob.Name.startswith('Rail')],os.path.join(ROOT,'exports','CanisterMount_DRAFT.step'))
d.recompute();d.saveAs(os.path.join(ROOT,'CanisterMount.FCStd'))
print('Created',len(d.Objects),'native objects; file:',d.FileName)
print('Head clearance raw =',value('head_clearance'),'mm; required >=',P['required_head_clearance'])
